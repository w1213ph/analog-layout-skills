"""Unified, PDK-Calibrated Device Semantics & Parameter Normalization Layer.

Single source of truth consumed by Engine 3 (`topology_analyzer`), Engine 4
(`floorplan_solver`), `auto_synthesizer`, `physical_audit`, and `project_verifier`
so MOS effective width (`W_eff`), passive polarity/terminals (`PLUS/MINUS`),
resistor series/parallel expansion (`s` vs `m`), MIM plate layers, and BJT
terminals (`C/B/E`) NEVER diverge across modules.

Calibrated directly against live Foundry OA CDF semantics:
  * Commercial MOS PCells (e.g. `n18_ckt`, `p18_ckt`):
      - `fw` (Finger Width) -> per-finger width; `W_eff = fw * nf * m`
      - `w`  (Total Width)  -> total width per instance when `nf` is given (`fw = w / nf`,
        `W_eff = w * m`); when `nf` is omitted (`nf=1`), `fw = w`, `W_eff = w * m`.
      - `m`  (Multiplier)   -> parallel unit count.
  * Commercial Resistor PCells (e.g. `rpposab_ckt`):
      - `m` / `mr`          -> parallel multiplier (`R_tot = R_unit / m`)
      - `s` / `segments`    -> series segments (`R_tot = R_unit * s`)
      - `X` subcircuit 2-pin/3-pin terminals (`P0, P1[, P2]`) -> `PLUS`, `MINUS` (and optional `B`).
  * Commercial MIM Capacitor PCells (e.g. `mim2_ckt`):
      - `w`/`wr`, `l`/`lr`, `m`/`mr` -> `area_total = w * l * m`
      - `X` subcircuit 2-pin terminals (`P0, P1`) -> `PLUS`, `MINUS`; physical access
        layers read from `PDKProfile.devices["mim_cap"]` (never hardcoded!).
  * Commercial BJT PCells (e.g. `pnp18`, `pnp18_mis_ckt`, `pnp_v`):
      - 3-pin `(C, B, E)` mapping (supports both `Q` primitive and `X` subcircuit),
        `m` / `area` -> exact parallel emitter unit count.
  * Fail-closed on unsupported models or missing required terminals: NEVER fabricate
    empty nets or silently drop devices!
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .pdk import PDKProfile
from .plan_checker import FlattenedDevice, ParsedCircuit


_PMOS_RE = re.compile(r"^(?:p(?:ch|mos|fet|18|33|25|50|ld|hv)|sky130_fd_pr__pfet)", re.I)
_NMOS_RE = re.compile(r"^(?:n(?:ch|mos|fet|18|33|25|50|ld|hv)|sky130_fd_pr__nfet)", re.I)
_RES_RE = re.compile(r"(?:^r(?:pp|np|nd|pd|nw|poly|diff|m1|hi|es)|_res\b|res_|rpoly|rpposab)", re.I)
_CAP_RE = re.compile(r"(?:mim|mom|cmim|cap_|_cap\b|^c(?:mim|mom|ap))", re.I)
_BJT_RE = re.compile(r"(?:^pnp|^npn|vpnp|lpnp|bjt)", re.I)
_DIO_RE = re.compile(r"(?:^dio|ndio|pdio|diode)", re.I)


@dataclass
class NormalizedDevice:
    inst_path: str
    kind: str  # nmos | pmos | resistor | mim_cap | bjt | diode
    model: str
    terminals: Dict[str, str]
    is_dummy: bool
    # Normalized physical parameters (exact per-kind fields)
    fw_um: float = 0.0
    l_um: float = 0.0
    nf: int = 1
    m_parallel: int = 1
    s_series: int = 1
    w_eff_um: float = 0.0       # MOS total effective width = fw_um * nf * m_parallel
    unit_w_um: float = 0.0      # Passive/BJT unit width
    unit_l_um: float = 0.0      # Passive/BJT unit length
    unit_count: int = 1         # Exact physical unit count = m_parallel * s_series
    area_um2: float = 0.0       # Capacitor / BJT total effective area
    squares: float = 0.0        # Resistor effective squares (s/m * L/W)
    terminal_layers: Dict[str, str] = field(default_factory=dict)
    raw_params: Dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _to_um(val: float) -> float:
    return val * 1e6 if (0.0 < val < 1e-3) else val


def _extract_explicit_param(params: Dict[str, float], keys: Sequence[str]) -> Tuple[Optional[str], Optional[float]]:
    """Return `(matched_key, raw_value)` using strict key membership (NEVER `or`, which treats 0.0 as missing!)."""
    for k in keys:
        if k in params:
            return k, params[k]
    return None, None


def _validate_positive_dim(
    params: Dict[str, float],
    keys: Sequence[str],
    inst_path: str,
    model: str,
    dim_label: str,
    src_hint: str,
) -> Tuple[Optional[float], Optional[str]]:
    k, raw = _extract_explicit_param(params, keys)
    if k is None or raw is None:
        return None, None
    try:
        fv = float(raw)
    except (TypeError, ValueError):
        return None, f"INVALID_DEVICE_PARAM: '{inst_path}' ({model}) non-numeric {dim_label} '{k}={raw}'{src_hint}"
    if not math.isfinite(fv) or fv <= 0.0:
        return None, f"INVALID_DEVICE_PARAM: '{inst_path}' ({model}) {dim_label} '{k}={fv}' must be finite and > 0{src_hint}"
    return fv, None


def _validate_positive_int(
    params: Dict[str, float],
    keys: Sequence[str],
    default: int,
    inst_path: str,
    model: str,
    param_label: str,
    src_hint: str,
) -> Tuple[int, Optional[str]]:
    k, raw = _extract_explicit_param(params, keys)
    if k is None or raw is None:
        return default, None
    try:
        fv = float(raw)
    except (TypeError, ValueError):
        return 0, f"INVALID_DEVICE_PARAM: '{inst_path}' ({model}) non-numeric {param_label} '{k}={raw}'{src_hint}"
    if not math.isfinite(fv) or fv <= 0.0 or abs(fv - round(fv)) > 1e-6:
        return 0, f"INVALID_DEVICE_PARAM: '{inst_path}' ({model}) {param_label} '{k}={fv}' must be a positive integer{src_hint}"
    return int(round(fv)), None


def classify_device_kind(dev: FlattenedDevice, pdk: Optional[PDKProfile] = None) -> Optional[str]:
    """Determine canonical physical device kind from prefix, model, and optional PDK profile."""
    pfx = dev.prefix.upper()
    m = dev.model.lower()

    # 1. Explicit PDK device cell-name match first (highest authority!)
    if pdk is not None:
        for k, dspec in pdk.devices.items():
            vcell = str(dspec.get("virtuoso_cell", "")).lower()
            aliases = [str(a).lower() for a in dspec.get("model_aliases", [])]
            if m and (m == vcell or m in aliases):
                if k.endswith("pmos"):
                    return "pmos"
                if k.endswith("nmos"):
                    return "nmos"
                if k in ("resistor", "res"):
                    return "resistor"
                if k in ("mim_cap", "cap"):
                    return "mim_cap"
                if k in ("bjt", "pnp", "npn"):
                    return "bjt"

    # 2. Standard SPICE prefix & model conventions
    if pfx == "R" or _RES_RE.search(m):
        return "resistor"
    if pfx == "C" or _CAP_RE.search(m):
        return "mim_cap"
    if pfx == "Q" or _BJT_RE.search(m):
        return "bjt"
    if pfx == "D" or _DIO_RE.search(m):
        return "diode"
    if pfx == "M" or (pfx == "X" and len(dev.terminals) == 4 and (_PMOS_RE.search(m) or _NMOS_RE.search(m) or "mos" in m or "fet" in m)):
        if _PMOS_RE.search(m) or "pmos" in m or "pfet" in m or "pch" in m:
            return "pmos"
        if _NMOS_RE.search(m) or "nmos" in m or "nfet" in m or "nch" in m:
            return "nmos"
        return "pmos" if m.startswith("p") else "nmos"
    return None


def _extract_mos_terminals(dev: FlattenedDevice) -> Optional[Dict[str, str]]:
    t = dev.terminals
    if all(k in t for k in ("D", "G", "S", "B")):
        return {"D": t["D"], "G": t["G"], "S": t["S"], "B": t["B"]}
    if all(k in t for k in ("P0", "P1", "P2", "P3")):
        return {"D": t["P0"], "G": t["P1"], "S": t["P2"], "B": t["P3"]}
    return None


def _extract_two_port_terminals(dev: FlattenedDevice) -> Optional[Dict[str, str]]:
    t = dev.terminals
    if "PLUS" in t and "MINUS" in t:
        out = {"PLUS": t["PLUS"], "MINUS": t["MINUS"]}
        if "B" in t:
            out["B"] = t["B"]
        return out
    if "P0" in t and "P1" in t:
        out = {"PLUS": t["P0"], "MINUS": t["P1"]}
        if "P2" in t:
            out["B"] = t["P2"]
        return out
    return None


def _extract_bjt_terminals(dev: FlattenedDevice) -> Optional[Dict[str, str]]:
    t = dev.terminals
    if all(k in t for k in ("C", "B", "E")):
        return {"C": t["C"], "B": t["B"], "E": t["E"]}
    if all(k in t for k in ("P0", "P1", "P2")):
        return {"C": t["P0"], "B": t["P1"], "E": t["P2"]}
    return None


def normalize_mos_params(
    params: Dict[str, float],
    pdk: Optional[PDKProfile] = None,
    flavor: str = "nmos",
) -> Tuple[float, float, int, int, float]:
    """Single canonical MOS dimension formula -> `(fw_um, l_um, nf, m_parallel, w_eff_um)`.

    Strictly follows PDK CDF convention (`w_is_total_width`, True for SMIC18MMRF & SKY130):
      * If `fw`/`wf` is present: `fw_um = fw`, `w_eff_um = fw * nf * m`.
      * Else (`w` is present):
          - When `nf` is explicitly specified (`nf > 1`) and `w_is_total_width=True`:
              `w` is Total Width per instance -> `fw_um = w / nf`, `w_eff_um = w * m`.
          - When `nf` is omitted (`nf == 1`):
              `fw_um = w`, `w_eff_um = w * m`.
      * NEVER silently folds `m` into `nf` inside the electrical semantics layer!
        (Layout generators may optionally refinger while preserving exact `w_eff_um`.)
    """
    dspec = pdk.devices.get(flavor, {}) if pdk is not None else {}
    w_is_total = bool(dspec.get("w_is_total_width", True))

    _, raw_l = _extract_explicit_param(params, ("l", "lr"))
    if raw_l is None:
        raw_l = 0.5e-6
    l_um = round(_to_um(float(raw_l)), 4)

    _, raw_nf = _extract_explicit_param(params, ("nf", "fingers"))
    nf = int(round(float(raw_nf))) if raw_nf is not None else 1
    _, raw_m = _extract_explicit_param(params, ("m", "mr"))
    m = int(round(float(raw_m))) if raw_m is not None else 1

    fw_k, raw_fw = _extract_explicit_param(params, ("fw", "wf"))
    if fw_k is not None and raw_fw is not None:
        fw_um = _to_um(float(raw_fw))
        w_eff = fw_um * nf * m if (nf > 0 and m > 0 and fw_um > 0) else 0.0
    else:
        _, raw_w = _extract_explicit_param(params, ("w",))
        w_um = _to_um(float(raw_w if raw_w is not None else 1e-6))
        if raw_nf is not None and nf > 1 and w_is_total:
            fw_um = w_um / float(nf)
            w_eff = w_um * m if (m > 0 and w_um > 0) else 0.0
        else:
            fw_um = w_um
            w_eff = fw_um * nf * m if (nf > 0 and m > 0 and fw_um > 0) else 0.0

    return round(fw_um, 4), round(l_um, 4), nf, m, round(w_eff, 4)


def normalize_device(dev: FlattenedDevice, pdk: Optional[PDKProfile] = None) -> Tuple[Optional[NormalizedDevice], Optional[str]]:
    """Normalize one `FlattenedDevice`. Returns `(NormalizedDevice, None)` or `(None, reason)`."""
    src_hint = f" | line='{dev.source_line}'" if getattr(dev, "source_line", "") else ""
    kind = classify_device_kind(dev, pdk)
    if kind is None:
        return None, f"UNSUPPORTED_DEVICE_MODEL: '{dev.inst_path}' (prefix={dev.prefix}, model={dev.model}){src_hint}"

    # Strict parameter evaluation guard: NEVER silently default unresolved expressions like w={W_IN}
    # OR unsupported/invalid hierarchical subcircuit call parameters!
    unparsed = getattr(dev, "unparsed_params", None) or {}
    subckt_errs = {k: v for k, v in unparsed.items() if str(k).startswith("subckt_")}
    if subckt_errs:
        return None, f"UNSUPPORTED_SUBCKT_PARAM: '{dev.inst_path}' ({dev.model}) inherited invalid/unsupported subcircuit parameter(s) {subckt_errs}{src_hint}"
    crit_unparsed = {
        k: v for k, v in unparsed.items()
        if k in ("w", "fw", "wf", "l", "lr", "nf", "fingers", "m", "mr", "s", "seg", "segments", "segw", "segl", "wr", "area", "r", "c", "val", "value")
    }
    if crit_unparsed:
        return None, f"UNRESOLVED_DEVICE_PARAM: '{dev.inst_path}' ({dev.model}) has unevaluated parameter(s) {crit_unparsed}{src_hint}"

    if kind in ("nmos", "pmos"):
        terms = _extract_mos_terminals(dev)
        if not terms or any(not v for v in terms.values()):
            return None, f"MISSING_MOS_TERMINALS: '{dev.inst_path}' ({dev.model}) terminals={dev.terminals}{src_hint}"
        has_w = any(k in dev.params for k in ("w", "fw", "wf"))
        has_l = any(k in dev.params for k in ("l", "lr"))
        if not has_w or not has_l:
            return None, f"MISSING_MOS_DIMENSIONS: '{dev.inst_path}' ({dev.model}) requires explicit numeric w/fw and l (got params={dev.params}){src_hint}"
        _, w_err = _validate_positive_dim(dev.params, ("fw", "wf", "w"), dev.inst_path, dev.model, "width", src_hint)
        if w_err:
            return None, w_err
        _, l_err = _validate_positive_dim(dev.params, ("l", "lr"), dev.inst_path, dev.model, "length", src_hint)
        if l_err:
            return None, l_err
        nf_chk, nf_err = _validate_positive_int(dev.params, ("nf", "fingers"), 1, dev.inst_path, dev.model, "nf", src_hint)
        if nf_err:
            return None, nf_err
        m_chk, m_err = _validate_positive_int(dev.params, ("m", "mr"), 1, dev.inst_path, dev.model, "m", src_hint)
        if m_err:
            return None, m_err
        fw_um, l_um, nf, m, w_eff = normalize_mos_params(dev.params, pdk=pdk, flavor=kind)
        if fw_um <= 0.0 or l_um <= 0.0 or w_eff <= 0.0 or nf != nf_chk or m != m_chk:
            return None, f"INVALID_MOS_DIMENSIONS: '{dev.inst_path}' ({dev.model}) invalid fw={fw_um}, l={l_um}, nf={nf}, m={m}{src_hint}"
        is_dum = len(set(terms.values())) == 1
        return (
            NormalizedDevice(
                inst_path=dev.inst_path,
                kind=kind,
                model=dev.model,
                terminals=terms,
                is_dummy=is_dum,
                fw_um=fw_um,
                l_um=l_um,
                nf=nf,
                m_parallel=m,
                s_series=1,
                w_eff_um=w_eff,
                unit_count=m,
                terminal_layers={"D": "M1", "G": "M1", "S": "M1"},
                raw_params=dict(dev.params),
            ),
            None,
        )

    if kind == "resistor":
        terms = _extract_two_port_terminals(dev)
        if not terms or not terms.get("PLUS") or not terms.get("MINUS"):
            return None, f"MISSING_RESISTOR_TERMINALS: '{dev.inst_path}' ({dev.model}) terminals={dev.terminals}{src_hint}"
        rw_k, rw = _extract_explicit_param(dev.params, ("w", "segw"))
        rl_k, rl = _extract_explicit_param(dev.params, ("l", "segl"))
        if rw_k is None or rl_k is None:
            return None, (
                f"UNSUPPORTED_VALUE_ONLY_RESISTOR: '{dev.inst_path}' (model={dev.model}) lacks explicit physical w/l "
                f"geometry (refusing silent 2x10um fallback!){src_hint}"
            )
        rw_v, rw_err = _validate_positive_dim(dev.params, ("w", "segw"), dev.inst_path, dev.model, "width", src_hint)
        if rw_err or rw_v is None:
            return None, rw_err
        rl_v, rl_err = _validate_positive_dim(dev.params, ("l", "segl"), dev.inst_path, dev.model, "length", src_hint)
        if rl_err or rl_v is None:
            return None, rl_err
        m_par, m_err = _validate_positive_int(dev.params, ("m", "mr"), 1, dev.inst_path, dev.model, "m", src_hint)
        if m_err:
            return None, m_err
        s_ser, s_err = _validate_positive_int(dev.params, ("s", "segments", "seg"), 1, dev.inst_path, dev.model, "s", src_hint)
        if s_err:
            return None, s_err
        w_um = round(_to_um(float(rw_v)), 4)
        l_um = round(_to_um(float(rl_v)), 4)
        unit_cnt = m_par * s_ser
        sq_unit = l_um / max(w_um, 1e-4)
        # Parallel m divides squares, series s multiplies squares!
        eff_sq = sq_unit * (float(s_ser) / float(m_par))
        is_dum = (terms["PLUS"] == terms["MINUS"])
        dspec = pdk.devices.get("resistor", {}) if pdk is not None else {}
        tlyrs = dict(dspec.get("terminal_layers", {"PLUS": "M1", "MINUS": "M1"}))
        return (
            NormalizedDevice(
                inst_path=dev.inst_path,
                kind="resistor",
                model=dev.model,
                terminals=terms,
                is_dummy=is_dum,
                unit_w_um=w_um,
                unit_l_um=l_um,
                l_um=l_um,
                m_parallel=m_par,
                s_series=s_ser,
                unit_count=unit_cnt,
                squares=round(eff_sq, 4),
                terminal_layers=tlyrs,
                raw_params=dict(dev.params),
            ),
            None,
        )

    if kind == "mim_cap":
        terms = _extract_two_port_terminals(dev)
        if not terms or not terms.get("PLUS") or not terms.get("MINUS"):
            return None, f"MISSING_CAPACITOR_TERMINALS: '{dev.inst_path}' ({dev.model}) terminals={dev.terminals}{src_hint}"
        cw_k, _ = _extract_explicit_param(dev.params, ("w", "wr"))
        cl_k, _ = _extract_explicit_param(dev.params, ("l", "lr"))
        if cw_k is None or cl_k is None:
            return None, (
                f"UNSUPPORTED_VALUE_ONLY_CAPACITOR: '{dev.inst_path}' (model={dev.model}) lacks explicit physical w/l "
                f"geometry (refusing silent 8x8um fallback!){src_hint}"
            )
        cw_v, cw_err = _validate_positive_dim(dev.params, ("w", "wr"), dev.inst_path, dev.model, "width", src_hint)
        if cw_err or cw_v is None:
            return None, cw_err
        cl_v, cl_err = _validate_positive_dim(dev.params, ("l", "lr"), dev.inst_path, dev.model, "length", src_hint)
        if cl_err or cl_v is None:
            return None, cl_err
        m_par, m_err = _validate_positive_int(dev.params, ("m", "mr"), 1, dev.inst_path, dev.model, "m", src_hint)
        if m_err:
            return None, m_err
        w_um = round(_to_um(float(cw_v)), 4)
        l_um = round(_to_um(float(cl_v)), 4)
        is_dum = (terms["PLUS"] == terms["MINUS"])
        dspec = pdk.devices.get("mim_cap", {}) if pdk is not None else {}
        top_l = str(dspec.get("top_plate_layer", "M6" if (pdk and "M6" in pdk.layers) else "M5"))
        bot_l = str(dspec.get("bottom_plate_layer", "M5" if (pdk and "M5" in pdk.layers) else "M4"))
        tlyrs = dict(dspec.get("terminal_layers", {"PLUS": top_l, "MINUS": bot_l}))
        return (
            NormalizedDevice(
                inst_path=dev.inst_path,
                kind="mim_cap",
                model=dev.model,
                terminals=terms,
                is_dummy=is_dum,
                unit_w_um=w_um,
                unit_l_um=l_um,
                m_parallel=m_par,
                s_series=1,
                unit_count=m_par,
                area_um2=round(w_um * l_um * m_par, 4),
                terminal_layers=tlyrs,
                raw_params=dict(dev.params),
            ),
            None,
        )

    if kind == "bjt":
        terms = _extract_bjt_terminals(dev)
        if not terms or any(not v for v in terms.values()):
            return None, f"MISSING_BJT_TERMINALS: '{dev.inst_path}' ({dev.model}) terminals={dev.terminals}"
        m_par, m_err = _validate_positive_int(dev.params, ("m", "area"), 1, dev.inst_path, dev.model, "m/area", src_hint)
        if m_err:
            return None, m_err
        dspec = pdk.devices.get("bjt", {}) if pdk is not None else {}
        qw = float(dspec.get("default_unit_w_um", 7.2))
        qh = float(dspec.get("default_unit_h_um", 7.2))
        is_dum = len(set(terms.values())) == 1
        tlyrs = dict(dspec.get("terminal_layers", {"E": "M1", "B": "M1", "C": "M1"}))
        return (
            NormalizedDevice(
                inst_path=dev.inst_path,
                kind="bjt",
                model=dev.model,
                terminals=terms,
                is_dummy=is_dum,
                unit_w_um=qw,
                unit_l_um=qh,
                m_parallel=m_par,
                s_series=1,
                unit_count=m_par,
                area_um2=round(qw * qh * m_par, 4),
                terminal_layers=tlyrs,
                raw_params=dict(dev.params),
            ),
            None,
        )

    if kind == "diode":
        terms = _extract_two_port_terminals(dev)
        if not terms or not terms.get("PLUS") or not terms.get("MINUS"):
            return None, f"MISSING_DIODE_TERMINALS: '{dev.inst_path}' ({dev.model})"
        m_par, m_err = _validate_positive_int(dev.params, ("m",), 1, dev.inst_path, dev.model, "m", src_hint)
        if m_err:
            return None, m_err
        return (
            NormalizedDevice(
                inst_path=dev.inst_path,
                kind="diode",
                model=dev.model,
                terminals=terms,
                is_dummy=(terms["PLUS"] == terms["MINUS"]),
                m_parallel=m_par,
                unit_count=m_par,
                terminal_layers={"PLUS": "M1", "MINUS": "M1"},
                raw_params=dict(dev.params),
            ),
            None,
        )

    return None, f"UNSUPPORTED_DEVICE_KIND: '{dev.inst_path}' ({kind})"


def normalize_circuit(
    circuit: ParsedCircuit,
    pdk: Optional[PDKProfile] = None,
) -> Tuple[List[NormalizedDevice], List[str]]:
    """Normalize ALL devices in `ParsedCircuit`. Returns `(devices, unsupported_errors)`."""
    out: List[NormalizedDevice] = []
    errors: List[str] = []
    for d in circuit.devices:
        nd, err = normalize_device(d, pdk=pdk)
        if err:
            errors.append(err)
        elif nd is not None:
            out.append(nd)
    return out, errors
