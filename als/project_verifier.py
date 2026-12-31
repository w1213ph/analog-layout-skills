"""Unified Engineering-Mode End-to-End Project Verifier (CDL <-> Intent <-> Plan <-> Layout IR <-> GDS).

Closes ALL cross-artifact loopholes by binding the authoritative CDL schematic, read-only project intent,
pre-layout plan, LayoutCell IR, binary GDSII, and real on-disk external signoff reports in one audit:
1. Plan Gate (P0-P3): verifies `plan.json` against `source.cdl` + `intent.json`.
2. Schematic <-> IR Topology & Dimensional Equivalence:
   - Top-level port equality
   - Per-terminal-topology grouping (MOS: `(kind, G, B, {D, S})`, MIM: `(kind, {TOP, BOT})`, RES: `(kind, {PLUS, MINUS})`)
   - Exact effective MOS width conservation `W_eff = sum(w_f * nf * m)`, exact channel length `L`, MIM area, and resistor squares!
3. Constraint Completeness: ensures EVERY required matching group, budgeted net, and diff pair from `plan`/`intent`
   is populated (and not weakened or cleared) inside `LayoutCell` IR.
4. Full 6-Gate + 3-Tier Verification (`require_constraints=True`, on-disk cryptographic evidence re-parsing).
5. Separate Single-File GDS Integrity (absolute off-grid == 0) + Flat IR-vs-GDS Equivalence XOR check (or LVS-bound native PCell mode).
6. Explicit `--require-level` (`internal | physical | tapeout`) with deterministic automation exit codes (0..5).
"""

from __future__ import annotations

import json
import math
import tempfile
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .gds_diff import diff_gds_files, inspect_gds_integrity
from .gds_writer import write_gds
from .device_semantics import normalize_circuit, normalize_mos_params
from .ir import LayoutCell
from .pdk import load_pdk
from .plan_checker import parse_cdl_subckt, verify_plan_against_cdl
from .verifier import verify_layout

EXIT_OK = 0
EXIT_VIOLATION = 1
EXIT_INPUT_ERROR = 2
EXIT_NOT_RUN = 3
EXIT_STALE_OR_MISMATCH = 4
EXIT_EXTERNAL_TOOL_FAIL = 5

_LEVEL_RANK = {
    "FAIL": 0,
    "INTERNAL_CHECK_PASS": 1,
    "PHYSICAL_VERIFICATION_PASS": 2,
    "TAPEOUT_READY": 3,
}
_REQ_TO_RANK = {
    "internal": 1,
    "physical": 2,
    "tapeout": 3,
}


def _classify_cdl_kind(prefix: str, model: str) -> str:
    m = model.lower()
    if prefix == "M":
        return "pmos" if m.startswith("p") else "nmos"
    if prefix == "Q" or any(k in m for k in ("pnp", "npn", "bjt")):
        return "bjt"
    if prefix == "C" or "mim" in m or "cap" in m:
        return "mim_cap"
    if prefix == "R" or "res" in m or m.startswith("rpp") or m.startswith("rnp"):
        return "resistor"
    return prefix.lower()


_FLAVOR_TOKENS = (
    "ulvt", "hvt", "lvt", "zvt", "native", "nat",
    "3v3", "33", "5v", "50", "2v5", "25", "hv", "ldmos", "dd", "ed", "io",
    "dnw", "rf", "iso",
)
_ASYM_SD_TOKENS = {"hv", "ldmos", "dd", "ed"}


def _extract_model_flavor(model_name: str, kind_hint: str = "") -> str:
    """Extract threshold, voltage-class, RF, and isolation flavor tags so nfet != nfet_hvt and 1.8V != 3.3V!"""
    s = f"{model_name}_{kind_hint}".lower()
    parts = [p for p in __import__("re").split(r"[^a-z0-9]+", s) if p]
    tags = set()
    for tok in _FLAVOR_TOKENS:
        if tok in parts:
            tags.add("nat" if tok == "native" else ("33" if tok == "3v3" else ("50" if tok == "5v" else ("25" if tok == "2v5" else tok))))
    # Also catch glued suffix like n33_ckt / p33_ckt / n50 / n18hv
    if __import__("re").search(r"[np]33(?:_|$)", s):
        tags.add("33")
    if __import__("re").search(r"[np]50(?:_|$)", s):
        tags.add("50")
    if __import__("re").search(r"(?:^|_)hv(?:_|$)|ldmos", s):
        tags.add("hv")
    return "+".join(sorted(tags))


def _topo_key_cdl(
    kind: str,
    terms: Dict[str, str],
    flavor: str,
    l_key: float,
    asym_sd: bool = False,
    strict_cap_pol: bool = False,
) -> Tuple[Any, ...]:
    if kind in ("nmos", "pmos"):
        d = terms.get("D", "")
        s = terms.get("S", "")
        g = terms.get("G", "")
        b = terms.get("B", "")
        ds = (d, s) if asym_sd else tuple(sorted((d, s)))
        return (kind, flavor, l_key, g, b, ds)
    if kind == "mim_cap":
        if "TOP" in terms or "BOT" in terms:
            t, bt = terms.get("TOP", ""), terms.get("BOT", "")
        elif "PLUS" in terms or "MINUS" in terms:
            t, bt = terms.get("PLUS", ""), terms.get("MINUS", "")
        elif "P0" in terms:
            t, bt = terms.get("P0", ""), terms.get("P1", "")
        else:
            t, bt = terms.get("P1", ""), terms.get("P2", "")
        return (kind, flavor, (t, bt) if strict_cap_pol else tuple(sorted((t, bt))))
    if kind == "resistor":
        if "PLUS" in terms or "MINUS" in terms:
            p1, p2 = terms.get("PLUS", ""), terms.get("MINUS", "")
        elif "P0" in terms:
            p1, p2 = terms.get("P0", ""), terms.get("P1", "")
        else:
            p1, p2 = terms.get("P1", ""), terms.get("P2", "")
        return (kind, flavor, tuple(sorted((p1, p2))))
    if kind == "bjt":
        # STRICT ordered (E, B, C) terminal roles — NEVER sort across E/B/C!
        e = terms.get("E", terms.get("P2", ""))
        b = terms.get("B", terms.get("P1", ""))
        c = terms.get("C", terms.get("P0", ""))
        return (kind, flavor, (e, b, c))
    return (kind, flavor, tuple(sorted(terms.items())))


def _topo_key_ir(
    kind: str,
    nets: Dict[str, str],
    flavor: str,
    l_key: float,
    asym_sd: bool = False,
    strict_cap_pol: bool = False,
) -> Tuple[Any, ...]:
    if kind in ("nmos", "pmos"):
        d = nets.get("D", "")
        s = nets.get("S", "")
        g = nets.get("G", "")
        b = nets.get("B", "")
        ds = (d, s) if asym_sd else tuple(sorted((d, s)))
        return (kind, flavor, l_key, g, b, ds)
    if kind == "mim_cap":
        t = nets.get("TOP") or nets.get("PLUS") or ""
        bt = nets.get("BOT") or nets.get("MINUS") or ""
        return (kind, flavor, (t, bt) if strict_cap_pol else tuple(sorted((t, bt))))
    if kind == "resistor":
        return (kind, flavor, tuple(sorted((nets.get("PLUS", ""), nets.get("MINUS", "")))))
    if kind == "bjt":
        # STRICT ordered (E, B, C) terminal roles — swapping E and B MUST produce a distinct key!
        return (kind, flavor, (nets.get("E", ""), nets.get("B", ""), nets.get("C", "")))
    return (kind, flavor, tuple(sorted(nets.items())))


def verify_schematic_ir_equivalence(
    source_cdl: str | Path,
    top_cell: str,
    cell: LayoutCell,
    pdk: Any,
    intent: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Independently verify CDL <-> LayoutCell IR equivalence (ports, active topology/models/dimensions,
    explicit CDL dummies, and MOS refingering conservation). Shared by `verify_project` AND
    `scripts/auto_synthesize.py --mode engineering` even when `--plan` is omitted!"""
    intent_d = intent or {}
    errors: List[str] = []

    circuit = parse_cdl_subckt(source_cdl, top_cell, x_mos_models=intent_d.get("x_mos", ()))
    norm_cdl, unsupported_cdl_errs = normalize_circuit(circuit, pdk)
    for uerr in unsupported_cdl_errs:
        errors.append(f"UNSUPPORTED_CDL_DEVICE: {uerr}")

    ir_ports = sorted({p.name for p in cell.pins})
    cdl_ports = sorted(circuit.ports)
    if ir_ports != cdl_ports:
        errors.append(f"SCHEMATIC_IR_PORT_MISMATCH: IR ports {ir_ports} != CDL ports {cdl_ports}")
    if cell.expected_ports:
        exp_ports = sorted(cell.expected_ports)
        if exp_ports != cdl_ports:
            errors.append(f"EXPECTED_PORT_MISMATCH: cell.expected_ports {exp_ports} != CDL ports {cdl_ports}")

    model_map = {str(k).lower(): str(v).lower() for k, v in intent_d.get("model_map", {}).items()}
    asym_models = {str(m).lower() for m in intent_d.get("asymmetric_sd_models", [])}
    strict_cap_pol = bool(intent_d.get("strict_cap_polarity", False))

    cdl_groups: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "area_um2": 0.0, "res_cond_inv_sq": 0.0, "models": set(), "insts": [], "mos_specs": []}
    )
    cdl_dummies: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "models": set(), "insts": [], "mos_specs": []}
    )
    cdl_dev_tkey: Dict[str, Tuple[Any, ...]] = {}
    cdl_dev_weff: Dict[str, float] = {}
    active_cdl_count = 0
    dummy_cdl_count = 0
    for d in circuit.devices:
        k = _classify_cdl_kind(d.prefix, d.model)
        m_low = d.model.lower()
        mapped_m = model_map.get(m_low, m_low)
        flavor = _extract_model_flavor(mapped_m)
        if k in ("nmos", "pmos"):
            fw_um_c, l_um, nf_c, m_c, mos_weff = normalize_mos_params(d.params, pdk=pdk, flavor=k)
            w_um = mos_weff
            m_val = 1.0
        else:
            fw_um_c, nf_c, m_c = 0.0, 1, 1
            m_val = float(d.params.get("m", d.params.get("mr", 1.0)))
            w_um = float(d.params.get("w", d.params.get("wr", 0.0))) * 1e6
            l_um = float(d.params.get("l", d.params.get("lr", 0.0))) * 1e6
            mos_weff = 0.0
        l_key = round(l_um, 4) if (k in ("nmos", "pmos") and l_um > 0) else 0.0
        if len(set(d.terminals.values())) <= 1:
            dummy_cdl_count += 1
            tie_net = next(iter(set(d.terminals.values())), "")
            dkey = (k, flavor, l_key, tie_net)
            dg = cdl_dummies[dkey]
            dg["count"] += 1
            dg["models"].add(mapped_m)
            dg["insts"].append(d.inst_path)
            if k in ("nmos", "pmos"):
                dg["weff_um"] += mos_weff
                dg["mos_specs"].append((round(fw_um_c, 4), round(l_um, 4), nf_c, m_c))
            continue
        active_cdl_count += 1
        asym_sd = (m_low in asym_models) or bool(set(flavor.split("+")) & _ASYM_SD_TOKENS)
        tkey = _topo_key_cdl(k, d.terminals, flavor, l_key, asym_sd=asym_sd, strict_cap_pol=strict_cap_pol)
        cdl_dev_tkey[d.inst_path] = tkey
        cdl_dev_weff[d.inst_path] = mos_weff
        g = cdl_groups[tkey]
        g["count"] += 1
        g["models"].add(mapped_m)
        g["insts"].append(d.inst_path)
        if k in ("nmos", "pmos"):
            g["weff_um"] += mos_weff
            g["mos_specs"].append((round(fw_um_c, 4), round(l_um, 4), nf_c, m_c))
        elif k == "mim_cap":
            g["area_um2"] += w_um * l_um * m_val
        elif k == "resistor" and w_um > 0 and l_um > 0:
            s_val = max(float(d.params.get("s", d.params.get("segments", 1.0))), 1e-6)
            # All instances in the same terminal-pair bucket share (PLUS, MINUS) in parallel -> conductances add!
            g["res_cond_inv_sq"] += (max(m_val, 1e-6) * w_um) / (l_um * s_val)
        elif k == "bjt":
            g["area_um2"] += float(d.params.get("area", 1.0)) * m_val

    ir_groups: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "area_um2": 0.0, "res_cond_inv_sq": 0.0, "models": set(), "insts": [], "mos_specs": []}
    )
    ir_dummies: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "models": set(), "insts": [], "mos_specs": []}
    )
    ir_dev_tkey: Dict[str, Tuple[Any, ...]] = {}
    active_ir_count = 0
    dummy_ir_count = 0
    for dev in cell.devices:
        raw_k = dev.kind.replace("dummy_", "")
        k = "resistor" if raw_k == "res" else ("nmos" if raw_k.endswith("nmos") else ("pmos" if raw_k.endswith("pmos") else raw_k))
        dspec_ir = pdk.devices.get(raw_k, pdk.devices.get(k, {}))
        ir_model = str(dev.params.get("model") or dspec_ir.get("virtuoso_cell", raw_k)).lower()
        flavor = _extract_model_flavor(ir_model, kind_hint=raw_k)
        m_val = float(dev.params.get("m", 1.0))
        lv = float(dev.params.get("l_um", 0.0))
        l_key = round(lv, 4) if (k in ("nmos", "pmos") and lv > 0) else 0.0
        if dev.is_dummy:
            dummy_ir_count += 1
            tie_net = dev.nets.get("B") or dev.nets.get("S") or next(iter(dev.nets.values()), "")
            dkey = (k, flavor, l_key, tie_net)
            dg = ir_dummies[dkey]
            dg["count"] += 1
            dg["models"].add(ir_model)
            dg["insts"].append(dev.name)
            if k in ("nmos", "pmos"):
                fw = float(dev.params.get("fw_um", 0.0))
                nf = float(dev.params.get("nf", 1.0))
                dg["weff_um"] += fw * nf * m_val
                dg["mos_specs"].append((round(fw, 4), round(lv, 4), int(round(nf)), int(round(m_val))))
            continue
        active_ir_count += 1
        asym_sd = (ir_model in asym_models) or bool(set(flavor.split("+")) & _ASYM_SD_TOKENS)
        tkey = _topo_key_ir(k, dev.nets, flavor, l_key, asym_sd=asym_sd, strict_cap_pol=strict_cap_pol)
        ir_dev_tkey[dev.name] = tkey
        g = ir_groups[tkey]
        g["count"] += 1
        g["models"].add(ir_model)
        g["insts"].append(dev.name)
        if k in ("nmos", "pmos"):
            fw = float(dev.params.get("fw_um", 0.0))
            nf = float(dev.params.get("nf", 1.0))
            g["weff_um"] += fw * nf * m_val
            g["mos_specs"].append((round(fw, 4), round(lv, 4), int(round(nf)), int(round(m_val))))
        elif k == "mim_cap":
            wu = float(dev.params.get("w_um", 0.0))
            lu = float(dev.params.get("l_um", 0.0))
            g["area_um2"] += wu * lu * m_val
        elif k == "resistor":
            wu = float(dev.params.get("w_um", 0.0))
            lu = float(dev.params.get("seg_l_um", dev.params.get("l_um", 0.0)))
            segs = max(float(dev.params.get("segments", 1.0)), 1e-6)
            if wu > 0 and lu > 0:
                g["res_cond_inv_sq"] += (max(m_val, 1e-6) * wu) / (lu * segs)
        elif k == "bjt":
            g["area_um2"] += float(dev.params.get("area", 1.0)) * m_val

    # Strict Dummy Reconciliation: if CDL explicitly declares shorted dummies, IR dummy count & W_eff MUST match 1:1!
    dummy_mode = "explicit_cdl_dummies_reconciled" if dummy_cdl_count > 0 else "layout_only_dummies_lvs_filtered"
    if dummy_cdl_count > 0:
        for dkey in sorted(set(cdl_dummies.keys()) | set(ir_dummies.keys()), key=str):
            cd_g = cdl_dummies.get(dkey)
            ir_g = ir_dummies.get(dkey)
            if cd_g is None or ir_g is None:
                errors.append(
                    f"SCHEMATIC_IR_DUMMY_MISMATCH: dummy group (kind,flavor,L,tie)={dkey} "
                    f"CDL={cd_g['count'] if cd_g else 0} vs IR={ir_g['count'] if ir_g else 0}"
                )
            elif cd_g["count"] != ir_g["count"]:
                errors.append(
                    f"SCHEMATIC_IR_DUMMY_COUNT_MISMATCH({dkey}): CDL dummy count={cd_g['count']} != IR dummy count={ir_g['count']}"
                )
            elif dkey[0] in ("nmos", "pmos") and cd_g["weff_um"] > 0 and abs(ir_g["weff_um"] - cd_g["weff_um"]) / cd_g["weff_um"] > 0.01:
                errors.append(
                    f"SCHEMATIC_IR_DUMMY_DIM_MISMATCH({dkey}): IR dummy W_eff={ir_g['weff_um']:.3f}um != CDL dummy W_eff={cd_g['weff_um']:.3f}um"
                )
    device_reconciliation = {
        "dummy_mode": dummy_mode,
        "active_cdl_count": active_cdl_count,
        "active_ir_count": active_ir_count,
        "dummy_cdl_count": dummy_cdl_count,
        "dummy_ir_count": dummy_ir_count,
        "total_physical_cdl_count": active_cdl_count + dummy_cdl_count,
        "total_physical_ir_count": active_ir_count + dummy_ir_count,
    }

    refingering_audit: List[Dict[str, Any]] = []
    for tkey in sorted(set(cdl_groups.keys()) | set(ir_groups.keys()), key=str):
        cg = cdl_groups.get(tkey)
        ig = ir_groups.get(tkey)
        if cg is None or ig is None:
            errors.append(
                f"SCHEMATIC_IR_MODEL_OR_TOPOLOGY_MISMATCH: branch (kind,flavor,L,nets)={tkey} missing in {'CDL' if cg is None else 'Layout IR'}"
            )
            continue
        kind = tkey[0]
        if model_map and not (cg["models"] & ig["models"]):
            errors.append(f"SCHEMATIC_IR_MODEL_MISMATCH({tkey}): CDL mapped models {sorted(cg['models'])} != IR models {sorted(ig['models'])}")
        if kind in ("nmos", "pmos"):
            weff_ok = True
            if cg["weff_um"] > 0 and abs(ig["weff_um"] - cg["weff_um"]) / cg["weff_um"] > 0.01:
                weff_ok = False
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR W_eff={ig['weff_um']:.3f}um != CDL W_eff={cg['weff_um']:.3f}um"
                )
            cdl_sig_set = sorted(set(cg["mos_specs"]))
            ir_sig_set = sorted(set(ig["mos_specs"]))
            cdl_total_units = sum(sp[3] for sp in cg["mos_specs"])
            ir_total_units = sum(sp[3] for sp in ig["mos_specs"])
            refingered = (cdl_total_units != ir_total_units) or ({(s[0], s[2]) for s in cdl_sig_set} != {(s[0], s[2]) for s in ir_sig_set})
            refingering_audit.append(
                {
                    "cdl_insts": sorted(cg["insts"]),
                    "kind": kind,
                    "l_um": tkey[2],
                    "cdl_weff_um": round(cg["weff_um"], 4),
                    "ir_weff_um": round(ig["weff_um"], 4),
                    "cdl_units_fw_nf_m": cdl_sig_set,
                    "ir_units_fw_nf_m": ir_sig_set,
                    "ir_physical_units": ir_total_units,
                    "refingered": refingered,
                    "weff_preserved": weff_ok,
                }
            )
        elif kind == "mim_cap":
            if cg["area_um2"] > 0 and abs(ig["area_um2"] - cg["area_um2"]) / cg["area_um2"] > 0.01:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR MIM area={ig['area_um2']:.3f}um2 != CDL area={cg['area_um2']:.3f}um2"
                )
        elif kind == "resistor":
            cdl_sq = (1.0 / cg["res_cond_inv_sq"]) if cg["res_cond_inv_sq"] > 0 else 0.0
            ir_sq = (1.0 / ig["res_cond_inv_sq"]) if ig["res_cond_inv_sq"] > 0 else 0.0
            if cdl_sq > 0 and abs(ir_sq - cdl_sq) / cdl_sq > 0.02:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR resistor squares={ir_sq:.3f} != CDL squares={cdl_sq:.3f}"
                )
        elif kind == "bjt":
            if cg["area_um2"] > 0 and abs(ig["area_um2"] - cg["area_um2"]) / cg["area_um2"] > 0.01:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR BJT effective units/area={ig['area_um2']:.3f} != CDL {cg['area_um2']:.3f}"
                )

    return {
        "status": "PASS" if not errors else "FAIL",
        "errors": errors,
        "circuit": circuit,
        "norm_cdl": norm_cdl,
        "cdl_ports": cdl_ports,
        "ir_ports": ir_ports,
        "device_reconciliation": device_reconciliation,
        "refingering_audit": refingering_audit,
        "cdl_dev_tkey": cdl_dev_tkey,
        "cdl_dev_weff": cdl_dev_weff,
        "ir_dev_tkey": ir_dev_tkey,
    }


def _transform_grid(grid: List[str], transform: str) -> Optional[List[str]]:
    """Apply a symmetry transform to a 2D symbol grid (list of equal-length row strings)."""
    if not grid:
        return []
    if transform == "identity":
        return list(grid)
    if transform == "flip_x":
        return [r[::-1] for r in grid]
    if transform == "flip_y":
        return list(reversed(grid))
    if transform == "rot180":
        return [r[::-1] for r in reversed(grid)]
    if transform in ("rot90", "rot270"):
        if len({len(r) for r in grid}) != 1:
            return None
        nrows, ncols = len(grid), len(grid[0])
        if transform == "rot90":
            return ["".join(grid[nrows - 1 - r][c] for r in range(nrows)) for c in range(ncols)]
        return ["".join(grid[r][ncols - 1 - c] for r in range(nrows)) for c in range(ncols)]
    return None


def verify_project(
    source_cdl: str | Path,
    top_cell: str,
    plan_path: str | Path,
    layout_path: str | Path,
    pdk_path: str | Path,
    intent_path: Optional[str | Path] = None,
    gds_path: Optional[str | Path] = None,
    preview_path: Optional[str | Path] = None,
    external_signoff_path: Optional[str | Path] = None,
    review_signoff_path: Optional[str | Path] = None,
    mode: str = "engineering",
    require_level: str = "internal",
    gds_mode: str = "flat",  # "flat" | "native_pcell"
    branch_currents_mA: Optional[Dict[str, float]] = None,
    current_source: str = "ESTIMATED",
) -> Dict[str, Any]:
    """Run unified end-to-end verification across CDL, Intent, Plan, Layout IR, GDS, and on-disk signoff reports."""
    if mode not in ("engineering", "precheck"):
        raise ValueError(f"Unsupported mode '{mode}' (expected 'engineering' or 'precheck')")
    if require_level not in _REQ_TO_RANK:
        raise ValueError(f"Unsupported require_level '{require_level}' (expected internal|physical|tapeout)")
    if gds_mode not in ("flat", "native_pcell"):
        raise ValueError(f"Unsupported gds_mode '{gds_mode}' (expected flat|native_pcell)")

    plan = json.loads(Path(plan_path).read_text(encoding="utf-8-sig"))
    intent = json.loads(Path(intent_path).read_text(encoding="utf-8-sig")) if intent_path else {}
    pdk = load_pdk(pdk_path)
    cell = LayoutCell.load_json(layout_path)

    errors: List[str] = []
    stale_flags: List[str] = []
    ext_tool_failures: List[str] = []

    # 1. Authoritative CDL <-> Plan Gate (P0-P3)
    plan_res = verify_plan_against_cdl(plan_path, source_cdl, top_cell, intent_path=intent_path)
    if plan_res["status"] != "PASS":
        errors.append(f"PLAN_GATE_BLOCKED: first_blocked_gate={plan_res['first_blocked_gate']}")
        if any("SHA-256 mismatch" in m for m in plan_res["gates"].get("P0_circuit", [])):
            stale_flags.append("STALE_PLAN_CDL_SHA")

    # 2. Schematic <-> IR Port, Device Support, Topology, Effective-Dimension, Dummy & Refingering Equivalence
    eq_res = verify_schematic_ir_equivalence(source_cdl, top_cell, cell, pdk, intent=intent)
    errors.extend(eq_res["errors"])
    circuit = eq_res["circuit"]
    device_reconciliation = eq_res["device_reconciliation"]
    refingering_audit = eq_res["refingering_audit"]
    cdl_dev_tkey = eq_res["cdl_dev_tkey"]
    ir_dev_tkey = eq_res["ir_dev_tkey"]

    # 3. Constraint Completeness + Independent Plan-to-Physical Matching Audit (NO name-only bypass!)
    # Match each required plan matching group by exact name OR by exact electrical member coverage,
    # then independently re-verify centroid, 2nd-order moments (rmsR / cov_xy), orientation, WPE,
    # active member traceability, and plan-matrix dimensionality directly on cell.devices!
    ir_mg_by_name = {mg.name: mg for mg in cell.matching_groups}
    dev_by_name = {d.name: d for d in cell.devices}
    ir_mg_member_pairs: List[Tuple[Any, Set[str]]] = []
    for mg in cell.matching_groups:
        mset: Set[str] = set()
        for ulist in mg.members.values():
            for un in ulist:
                d_ir = dev_by_name.get(un)
                if d_ir and d_ir.member:
                    mset.add(d_ir.member)
                mset.add(un)
        ir_mg_member_pairs.append((mg, mset))

    plan_limits = plan.get("limits", {}) if isinstance(plan.get("limits"), dict) else {}
    intent_limits = intent.get("limits", {}) if isinstance(intent.get("limits"), dict) else {}
    matching_audit: List[Dict[str, Any]] = []
    missing_mgs: List[str] = []

    def _norm_limit_min(*vals: Any) -> Optional[float]:
        nums = [float(v) for v in vals if v is not None and not isinstance(v, bool)]
        return min(nums) if nums else None

    for mg_p in plan.get("match_groups", []):
        mname = mg_p.get("name")
        if not mname:
            continue
        ir_mg = ir_mg_by_name.get(mname)
        req_mems = set(mg_p.get("members") or [])
        if ir_mg is None and req_mems:
            for cand_mg, ms in ir_mg_member_pairs:
                if req_mems.issubset(ms):
                    ir_mg = cand_mg
                    break
        if ir_mg is None:
            missing_mgs.append(mname)
            continue

        # Resolve effective strict limits from intent + plan + matching group
        req_cerr = _norm_limit_min(
            intent_limits.get("max_centroid_um"),
            plan_limits.get("max_centroid_um"),
            mg_p.get("max_centroid_um"),
            mg_p.get("max_centroid_err_um"),
            pdk.reliability.get("max_centroid_err_um", 0.15),
        )
        req_rms = _norm_limit_min(
            intent_limits.get("max_rms_ratio"),
            mg_p.get("max_rms_ratio"),
        )
        explicit_1d_waiver = (
            req_rms is None
            and mg_p.get("second_order_applicability") in ("NOT_APPLICABLE", "NOT_CHECKED")
            and bool(str(mg_p.get("second_order_waiver_reason", "")).strip())
            and len(mg_p.get("rows") or []) <= 1
        )
        if req_rms is None and not explicit_1d_waiver:
            req_rms = _norm_limit_min(plan_limits.get("max_rms_ratio"))
        req_cov = _norm_limit_min(
            intent_limits.get("max_cov_xy_delta_um2"),
            plan_limits.get("max_cov_xy_delta_um2"),
            mg_p.get("max_cov_xy_delta_um2"),
        )
        req_same_orient = bool(mg_p.get("require_same_orientation", True))

        # Check that IR did not loosen an explicit plan constraint
        if req_rms is not None and ir_mg.max_rms_ratio is not None and ir_mg.max_rms_ratio > req_rms + 1e-6:
            errors.append(f"WEAKENED_IR_MATCH_LIMIT({mname}.max_rms_ratio): IR={ir_mg.max_rms_ratio} > plan={req_rms}")
        if req_cov is not None and ir_mg.max_cov_xy_delta_um2 is not None and ir_mg.max_cov_xy_delta_um2 > req_cov + 1e-6:
            errors.append(f"WEAKENED_IR_MATCH_LIMIT({mname}.max_cov_xy_delta_um2): IR={ir_mg.max_cov_xy_delta_um2} > plan={req_cov}")

        # Independent source-backed member identity reconstruction (NEVER trust ir_mg.members keys alone!):
        # Resolve each active IR device to its authoritative CDL member via electrical topology + member label.
        req_mems_list = list(mg_p.get("members") or [])
        plan_rows = mg_p.get("rows") or []
        plan_smap = mg_p.get("symbol_map") or {}
        matching_mode = "exact_unit_grid" if mg_p.get("exact_unit_grid") else "statistical_moments_only"
        if not req_mems_list and plan_smap:
            req_mems_list = list(plan_smap.values())
        req_mems_set = set(req_mems_list)
        rev_smap: Dict[str, str] = {str(v): str(k) for k, v in plan_smap.items()}
        req_tkey_to_mems: Dict[Tuple[Any, ...], List[str]] = defaultdict(list)
        for rm in req_mems_list:
            tk_r = cdl_dev_tkey.get(rm)
            if tk_r is not None:
                req_tkey_to_mems[tk_r].append(rm)

        def _resolve_src_member(dev_obj: Any) -> Optional[str]:
            tk_d = ir_dev_tkey.get(dev_obj.name)
            cands = req_tkey_to_mems.get(tk_d, []) if tk_d is not None else []
            if len(cands) == 1:
                return cands[0]
            if dev_obj.member in req_mems_set:
                if not cands or dev_obj.member in cands:
                    return dev_obj.member
            if f"X{dev_obj.member}" in req_mems_set:
                cand_x = f"X{dev_obj.member}"
                if not cands or cand_x in cands:
                    return cand_x
            if dev_obj.name in req_mems_set:
                return dev_obj.name
            return None

        mg_errs: List[str] = []
        active_devs_mg: List[Any] = []
        seen_ir_dev_names: Set[str] = set()
        ir_bucket_to_src: Dict[str, Set[str]] = {}
        src_reconstructed_buckets: Dict[str, List[Any]] = defaultdict(list)

        if len(ir_mg.members) < max(2, len(req_mems_set)):
            mg_errs.append(
                f"PLAN_MATCH_INSUFFICIENT_MEMBERS({mname}): IR group '{ir_mg.name}' has {len(ir_mg.members)} member bucket(s), "
                f"but requires >= {max(2, len(req_mems_set))} distinct source members ({sorted(req_mems_set)})"
            )

        for mem_k, dnames in ir_mg.members.items():
            insts = [dev_by_name[dn] for dn in dnames if dn in dev_by_name and not dev_by_name[dn].is_dummy]
            if not insts:
                mg_errs.append(f"PLAN_MATCH_EMPTY_MEMBER({mname}.{mem_k}): 0 active physical units found in IR")
                continue
            found_src_mems: Set[str] = set()
            for inst_d in insts:
                if inst_d.name not in seen_ir_dev_names:
                    active_devs_mg.append(inst_d)
                    seen_ir_dev_names.add(inst_d.name)
                if req_mems_set:
                    rm_resolved = _resolve_src_member(inst_d)
                    if rm_resolved is None:
                        mg_errs.append(
                            f"PLAN_MATCH_FOREIGN_DEVICE({mname}.{mem_k}): active unit '{inst_d.name}' (member={inst_d.member!r}) "
                            f"does not match any required source member in {sorted(req_mems_set)}"
                        )
                    else:
                        found_src_mems.add(rm_resolved)
                        src_reconstructed_buckets[rm_resolved].append(inst_d)
                else:
                    src_reconstructed_buckets[mem_k].append(inst_d)
            ir_bucket_to_src[mem_k] = found_src_mems
            if len(found_src_mems) > 1:
                mg_errs.append(
                    f"PLAN_MATCH_MERGED_MEMBERS({mname}.{mem_k}): single IR member bucket merges distinct source CDL members {sorted(found_src_mems)}"
                )

        if req_mems_set:
            missing_src_mems = sorted(req_mems_set - set(src_reconstructed_buckets.keys()))
            if missing_src_mems:
                mg_errs.append(
                    f"PLAN_MATCH_MISSING_SOURCE_MEMBERS({mname}): required CDL member(s) {missing_src_mems} have 0 active units in IR group '{ir_mg.name}'"
                )

        # Compute 1st/2nd-order moments independently on source-reconstructed member buckets!
        member_centroids: Dict[str, Tuple[float, float]] = {}
        member_moments: Dict[str, Tuple[float, float, float]] = {}
        member_unit_counts: Dict[str, int] = {}
        for mem_k, insts in src_reconstructed_buckets.items():
            member_unit_counts[mem_k] = len(insts)
            if not insts:
                continue
            cx = sum(i.cx for i in insts) / len(insts)
            cy = sum(i.cy for i in insts) / len(insts)
            rms_x = math.sqrt(sum((i.cx - cx) ** 2 for i in insts) / len(insts))
            rms_y = math.sqrt(sum((i.cy - cy) ** 2 for i in insts) / len(insts))
            cov_xy = sum((i.cx - cx) * (i.cy - cy) for i in insts) / len(insts)
            member_centroids[mem_k] = (cx, cy)
            member_moments[mem_k] = (rms_x, rms_y, cov_xy)

        keys_m = list(member_centroids.keys())
        worst_dx, worst_dy = 0.0, 0.0
        worst_rms_ratio = 1.0
        worst_cov_diff = 0.0
        if len(keys_m) < 2:
            mg_errs.append(
                f"PLAN_MATCH_SINGLE_MEMBER_INVALID({mname}): only {len(keys_m)} distinct source member(s) reconstructed (< 2 required; cannot pass RMS=1.0)"
            )
            worst_rms_ratio = float("inf")
        else:
            for ii in range(len(keys_m)):
                for jj in range(ii + 1, len(keys_m)):
                    ki, kj = keys_m[ii], keys_m[jj]
                    worst_dx = max(worst_dx, abs(member_centroids[ki][0] - member_centroids[kj][0]))
                    worst_dy = max(worst_dy, abs(member_centroids[ki][1] - member_centroids[kj][1]))
                    rxi, ryi, cxyi = member_moments[ki]
                    rxj, ryj, cxyj = member_moments[kj]
                    for ra, rb in ((rxi, rxj), (ryi, ryj)):
                        if ra <= 1e-6 and rb <= 1e-6:
                            ratio = 1.0
                        elif min(ra, rb) <= 1e-6:
                            ratio = float("inf")
                        else:
                            ratio = max(ra, rb) / min(ra, rb)
                        worst_rms_ratio = max(worst_rms_ratio, ratio)
                    worst_cov_diff = max(worst_cov_diff, abs(cxyi - cxyj))

        rms_txt = "inf" if math.isinf(worst_rms_ratio) else f"{worst_rms_ratio:.3f}"
        if len(keys_m) >= 2:
            if req_cerr is not None and (worst_dx > req_cerr + 1e-6 or worst_dy > req_cerr + 1e-6):
                mg_errs.append(
                    f"PLAN_MATCH_CENTROID_MISMATCH({mname}): physical dX={worst_dx:.3f}um, dY={worst_dy:.3f}um > plan limit {req_cerr:.3f}um"
                )
            if req_rms is not None and worst_rms_ratio > req_rms + 1e-6:
                mg_errs.append(
                    f"PLAN_MATCH_SECOND_ORDER_MISMATCH({mname}): physical rmsR={rms_txt} > plan max_rms_ratio={req_rms:.2f}"
                )
            if req_cov is not None and worst_cov_diff > req_cov + 1e-6:
                mg_errs.append(
                    f"PLAN_MATCH_COV_XY_MISMATCH({mname}): physical cov_xy_delta={worst_cov_diff:.3f}um2 > plan limit {req_cov:.3f}um2"
                )

        # Orientation & PMOS WPE physical verification (computed on source-reconstructed members!)
        orients = sorted({d.orientation for d in active_devs_mg})
        if req_same_orient and len(orients) > 1:
            mg_errs.append(f"PLAN_MATCH_ORIENTATION_MISMATCH({mname}): active units mix orientations {orients}")
        pmos_act = [d for d in active_devs_mg if d.kind in ("pmos", "rf_pmos")]
        wpe_delta_um: Optional[float] = None
        if pmos_act:
            if not ir_mg.require_wpe_symmetry or not ir_mg.well_bbox:
                mg_errs.append(f"PLAN_MATCH_WPE_NOT_ENABLED({mname}): PMOS matching group lacks require_wpe_symmetry or enclosing well_bbox")
            else:
                wb_x0, wb_y0, wb_x1, wb_y1 = [float(v) for v in ir_mg.well_bbox]
                mem_wpe = {}
                for mem_k, insts_w in src_reconstructed_buckets.items():
                    ds = [
                        min(d_w.x0 - wb_x0, wb_x1 - d_w.x1, d_w.y0 - wb_y0, wb_y1 - d_w.y1)
                        for d_w in insts_w if not d_w.is_dummy
                    ]
                    if ds:
                        mem_wpe[mem_k] = sum(ds) / len(ds)
                if len(mem_wpe) >= 2:
                    wpe_delta_um = max(mem_wpe.values()) - min(mem_wpe.values())
                    max_wpe_lim = float(pdk.reliability.get("max_wpe_delta_um", 0.35))
                    if wpe_delta_um > max_wpe_lim + 1e-6:
                        mg_errs.append(
                            f"PLAN_MATCH_WPE_ASYMMETRY({mname}): physical WPE delta={wpe_delta_um:.3f}um > {max_wpe_lim:.3f}um"
                        )

        # Plan matrix traceability: cluster physical active units into 2D rows & columns!
        phys_row_clusters: List[List[Any]] = []
        for d in sorted(active_devs_mg, key=lambda x: x.cy):
            if not phys_row_clusters or abs(d.cy - phys_row_clusters[-1][0].cy) > 0.50:
                phys_row_clusters.append([d])
            else:
                phys_row_clusters[-1].append(d)
        phys_row_cnt = len(phys_row_clusters)
        plan_row_cnt = len(plan_rows)
        if plan_row_cnt >= 2 and phys_row_cnt < 2 and req_rms is not None and worst_rms_ratio > req_rms + 1e-6:
            mg_errs.append(
                f"PLAN_MATRIX_TRACEABILITY_MISMATCH({mname}): plan declares {plan_row_cnt}-row 2D matrix, but physical layout has only {phys_row_cnt} row(s)"
            )

        # Exact-unit-grid slot-by-slot positional verification (distinguished explicitly from statistical_moments_only!)
        phys_unit_grid: Optional[List[str]] = None
        exp_plan_grid: Optional[List[str]] = None
        matched_grid_transform: Optional[str] = None
        if matching_mode == "exact_unit_grid" and plan_rows:
            exp_plan_grid = [
                "".join(ch for ch in str(rstr) if (not plan_smap or ch in plan_smap))
                for rstr in plan_rows
            ]
            plan_slots = sum(len(r) for r in exp_plan_grid)
            if phys_row_cnt != plan_row_cnt:
                mg_errs.append(
                    f"PLAN_MATRIX_ROW_COUNT_MISMATCH({mname}): plan rows={plan_row_cnt} != physical rows={phys_row_cnt}"
                )
            if len(active_devs_mg) != plan_slots:
                mg_errs.append(
                    f"PLAN_MATRIX_UNIT_COUNT_MISMATCH({mname}): plan active slots={plan_slots} != physical units={len(active_devs_mg)}"
                )
            if plan_smap and phys_row_cnt == plan_row_cnt and len(active_devs_mg) == plan_slots:
                built_rows: List[str] = []
                unmapped_grid_devs: List[str] = []
                for rc in phys_row_clusters:
                    rc_sorted = sorted(rc, key=lambda x: x.cx)
                    row_chars: List[str] = []
                    for d_cell in rc_sorted:
                        src_m = _resolve_src_member(d_cell)
                        sym_c = rev_smap.get(src_m, "") if src_m else ""
                        if not sym_c:
                            unmapped_grid_devs.append(d_cell.name)
                            row_chars.append("?")
                        else:
                            row_chars.append(sym_c)
                    built_rows.append("".join(row_chars))
                phys_unit_grid = built_rows
                if unmapped_grid_devs:
                    mg_errs.append(
                        f"PLAN_EXACT_UNIT_GRID_UNMAPPED({mname}): cannot map physical unit(s) {unmapped_grid_devs[:6]} to plan symbol_map {plan_smap}"
                    )
                else:
                    allowed_xfs = list(mg_p.get("allowed_grid_transforms") or ["identity", "flip_x", "flip_y", "rot180"])
                    for xf in allowed_xfs:
                        cand_g = _transform_grid(exp_plan_grid, str(xf))
                        if cand_g is not None and phys_unit_grid == cand_g:
                            matched_grid_transform = str(xf)
                            break
                    if matched_grid_transform is None:
                        mg_errs.append(
                            f"PLAN_EXACT_UNIT_GRID_MISMATCH({mname}): physical 2D unit grid {phys_unit_grid} "
                            f"does not match plan exact_unit_grid {exp_plan_grid} under allowed transforms {allowed_xfs}"
                        )

        errors.extend(mg_errs)
        matching_audit.append(
            {
                "name": mname,
                "ir_group": ir_mg.name,
                "matching_mode": matching_mode,
                "status": "FAIL" if mg_errs else "PASS",
                "active_units": member_unit_counts,
                "phys_rows": phys_row_cnt,
                "plan_rows": plan_row_cnt,
                "physical_unit_grid": phys_unit_grid,
                "expected_plan_grid": exp_plan_grid,
                "matched_grid_transform": matched_grid_transform,
                "orientations": orients,
                "dX_um": round(worst_dx, 4),
                "dY_um": round(worst_dy, 4),
                "rms_ratio": None if math.isinf(worst_rms_ratio) else round(worst_rms_ratio, 4),
                "rms_ratio_text": rms_txt,
                "plan_max_rms_ratio": req_rms,
                "cov_xy_delta_um2": round(worst_cov_diff, 4),
                "plan_max_cov_xy_delta_um2": req_cov,
                "wpe_delta_um": round(wpe_delta_um, 4) if wpe_delta_um is not None else None,
                "errors": mg_errs,
            }
        )

    missing_mgs.sort()
    if missing_mgs:
        errors.append(f"MISSING_IR_MATCHING_GROUPS: {missing_mgs} required by plan.json but absent from LayoutCell IR")

    # M1.3: Per-Net Actual Metal / Pin / Via Layer Enforcement against plan.json allowed_layers!
    _ROUTING_METALS = {"LI1", "M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9"}
    _DEFAULT_VIA_ENDPOINTS: Dict[str, Tuple[str, ...]] = {
        "CONT": ("M1",), "LICON": ("M1",), "MCON": ("M1",),
        "V1": ("M1", "M2"), "VIA1": ("M1", "M2"),
        "V2": ("M2", "M3"), "VIA2": ("M2", "M3"),
        "V3": ("M3", "M4"), "VIA3": ("M3", "M4"),
        "V4": ("M4", "M5"), "VIA4": ("M4", "M5"),
        "V5": ("M5", "M6"), "VIA5": ("M5", "M6"),
        "V6": ("M6", "M7"), "VIA6": ("M6", "M7"),
    }

    def _via_metal_endpoints(vlayer: str) -> Tuple[str, ...]:
        vl = vlayer.upper()
        vspec = pdk.vias.get(vlayer) or pdk.vias.get(vl) or {}
        bot = str(vspec.get("bot_layer", "")).upper()
        top = str(vspec.get("top_layer", "")).upper()
        ends = tuple(l for l in (bot, top) if l in _ROUTING_METALS)
        return ends if ends else _DEFAULT_VIA_ENDPOINTS.get(vl, ())

    for net, ninfo in sorted(plan.get("nets", {}).items()):
        allowed_raw = ninfo.get("allowed_layers") or []
        allowed_m = {str(l).upper() for l in allowed_raw if str(l).upper() in _ROUTING_METALS}
        if not allowed_m:
            continue
        # LI1 is local contact interconnect below M1 (and maps to M1 GDS in single-contact PDKs like SMIC18)
        eff_allowed_m = allowed_m | ({"LI1"} if "M1" in allowed_m else set())
        used_metals: Set[str] = set()
        bad_metals: Set[str] = set()
        bad_vias: Set[str] = set()
        for r in cell.rects:
            if r.net == net:
                rl = r.layer.upper()
                if rl in _ROUTING_METALS:
                    used_metals.add(rl)
                    if rl not in eff_allowed_m:
                        bad_metals.add(rl)
        for p_pin in cell.pins:
            if p_pin.name == net:
                pl = p_pin.layer.upper()
                if pl in _ROUTING_METALS:
                    used_metals.add(pl)
                    if pl not in eff_allowed_m:
                        bad_metals.add(pl)
        for v_arr in cell.vias:
            if v_arr.net == net:
                v_ends = _via_metal_endpoints(v_arr.via_type)
                disallowed_ends = [l for l in v_ends if l not in eff_allowed_m]
                if disallowed_ends:
                    bad_vias.add(f"{v_arr.via_type}({'/'.join(v_ends)})")
                    bad_metals.update(disallowed_ends)
        if bad_metals or bad_vias:
            errors.append(
                f"PLAN_ALLOWED_LAYERS_VIOLATION({net}): allowed={sorted(allowed_m)}, "
                f"disallowed_metal={sorted(bad_metals)}, disallowed_vias={sorted(bad_vias)}"
            )

    req_budgets: Dict[str, Dict[str, float]] = {}
    for net, ninfo in plan.get("nets", {}).items():
        if ninfo.get("class") in ("sensitive", "bias"):
            b = {}
            if ninfo.get("max_r_ohm") is not None:
                b["max_r_ohm"] = float(ninfo["max_r_ohm"])
            if ninfo.get("max_c_total_fF") is not None:
                b["max_c_total_fF"] = float(ninfo["max_c_total_fF"])
            if b:
                req_budgets[net] = b
    for net, bspec in intent.get("budgets", {}).items():
        req_budgets.setdefault(net, {}).update({k: float(v) for k, v in bspec.items()})

    ir_budget_map = {nb.net: nb for nb in cell.net_budgets}
    for net, req in sorted(req_budgets.items()):
        if net not in ir_budget_map:
            errors.append(f"MISSING_IR_NET_BUDGET: net '{net}' required by plan/intent is absent from cell.net_budgets")
            continue
        nb = ir_budget_map[net]
        if "max_r_ohm" in req:
            if nb.max_r_ohm is None or nb.max_r_ohm > req["max_r_ohm"] + 1e-9:
                errors.append(f"WEAKENED_IR_BUDGET({net}.max_r_ohm): IR={nb.max_r_ohm} > required={req['max_r_ohm']}")
        if "max_c_total_fF" in req:
            if nb.max_c_total_fF is None or nb.max_c_total_fF > req["max_c_total_fF"] + 1e-9:
                errors.append(f"WEAKENED_IR_BUDGET({net}.max_c_total_fF): IR={nb.max_c_total_fF} > required={req['max_c_total_fF']}")

    req_diff_pairs = [tuple(dp) for dp in intent.get("diff_pairs", [])]
    ir_diff_pairs = {(dp.net_p, dp.net_n) for dp in cell.diff_pairs} | {(dp.net_n, dp.net_p) for dp in cell.diff_pairs}
    for dp in req_diff_pairs:
        if dp not in ir_diff_pairs:
            errors.append(f"MISSING_IR_DIFF_PAIR: {list(dp)} required by intent.json but absent from cell.diff_pairs")

    # 4. Full 6-Gate + 3-Tier Layout Verification (with real on-disk evidence verification!)
    ext_path = Path(external_signoff_path) if external_signoff_path else None
    ext_data = json.loads(ext_path.read_text(encoding="utf-8")) if ext_path else None
    rev_data = json.loads(Path(review_signoff_path).read_text(encoding="utf-8")) if review_signoff_path else None

    if ext_data and ext_data.get("bound_cdl_sha256") and ext_data["bound_cdl_sha256"] != circuit.cdl_sha256:
        stale_flags.append("STALE_EXTERNAL_CDL_SHA")
        errors.append("STALE_EXTERNAL_CDL_SHA: external signoff bound_cdl_sha256 != current CDL SHA-256")

    # Strict: NEVER infer review PASS from mere key presence — require explicit status=='PASS'
    vis_status = "PASS" if (isinstance(rev_data, dict) and isinstance(rev_data.get("visual_review"), dict) and rev_data["visual_review"].get("status") == "PASS") else "NOT RUN"
    hum_status = "PASS" if (isinstance(rev_data, dict) and isinstance(rev_data.get("human_approval"), dict) and rev_data["human_approval"].get("status") == "PASS") else "NOT RUN"

    rep = verify_layout(
        cell,
        pdk,
        visual_preview_path=str(preview_path or ""),
        gds_path=str(gds_path or ""),
        external_signoff_override=ext_data,
        visual_review_status=vis_status,
        human_approval_status=hum_status,
        review_signoff_evidence=rev_data,
        require_constraints=(mode == "engineering"),
        evidence_base_dir=ext_path.parent if ext_path else None,
        postsim_requirements=intent.get("postsim_requirements"),
        expected_source_top_cell=top_cell,
        branch_currents_mA=branch_currents_mA,
        current_source=current_source,
    )
    g6_codes = {v.code for v in rep.gates["gate6_artifacts"].violations}
    if "STALE_EXTERNAL_SIGNOFF" in g6_codes or "MISSING_GDS_SIGNOFF_BINDING" in g6_codes:
        stale_flags.append("STALE_OR_UNBOUND_EXTERNAL_SIGNOFF")
    if "EXTERNAL_SIGNOFF_FAILED" in g6_codes:
        ext_tool_failures.append("EXTERNAL_SIGNOFF_FAILED")
    if rep.verification_level == "FAIL":
        detail_msgs = [
            f"{v.code}: {v.message}"
            for g in rep.gates.values()
            for v in g.violations
            if v.severity in ("CRITICAL", "HIGH", "ERROR")
        ][:4]
        suffix = f" | {'; '.join(detail_msgs)}" if detail_msgs else ""
        errors.append(f"LAYOUT_6GATE_FAIL: verify_layout returned FAIL (g6={sorted(g6_codes)}){suffix}")

    # 5. Separated GDS Integrity (ABSOLUTE off-grid == 0) + GDS <-> IR Equivalence!
    gds_integrity: Optional[Dict[str, Any]] = None
    gds_equiv: Optional[Dict[str, Any]] = None
    if gds_path:
        gds_top = (
            str(ext_data["top_cell"])
            if (gds_mode == "native_pcell" and isinstance(ext_data, dict) and ext_data.get("top_cell"))
            else cell.name
        )
        gds_integrity = inspect_gds_integrity(gds_path, top_cell=gds_top, mfg_grid_um=pdk.mfg_grid_um)
        if gds_integrity["status"] != "PASS":
            errors.append(f"GDS_INTEGRITY_FAIL: {gds_integrity['reason']}")
        elif gds_mode == "flat":
            with tempfile.TemporaryDirectory() as td:
                ref_gds = Path(td) / f"{cell.name}_ref.gds"
                write_gds(cell, pdk, ref_gds)
                ref_int = inspect_gds_integrity(ref_gds, top_cell=cell.name, mfg_grid_um=pdk.mfg_grid_um)
                all_lyrs = sorted(set(ref_int["layers"].keys()) | set(gds_integrity["layers"].keys()))
                gds_equiv = diff_gds_files(
                    ref_gds, gds_path, top_cell=cell.name, mfg_grid_um=pdk.mfg_grid_um, freeze_layers=all_lyrs
                )
                if gds_equiv["status"] != "PASS":
                    if gds_equiv.get("text_violations"):
                        errors.append(
                            f"GDS_TEXT_LABEL_MISMATCH: delivered GDS TEXT labels differ from Layout IR ({gds_equiv['text_violations'][:4]})"
                        )
                    if gds_equiv.get("changed_layers"):
                        errors.append(
                            f"GDS_IR_EQUIVALENCE_MISMATCH: delivered GDS differs from Layout IR on layers {gds_equiv['changed_layers']}"
                        )
        else:
            # Native PCell GDS cannot be compared polygon-for-polygon against Python flat preview; require real Foundry LVS PASS!
            lvs_ok = rep.external_signoff.get("Foundry LVS (Netgen / Calibre)") == "PASS"
            gds_equiv = {"mode": "native_pcell", "foundry_lvs_verified": lvs_ok}
            if require_level in ("physical", "tapeout") and not lvs_ok:
                errors.append("NATIVE_PCELL_GDS_REQUIRES_FOUNDRY_LVS_PASS")
    elif require_level in ("physical", "tapeout"):
        errors.append(f"MISSING_GDS_FOR_{require_level.upper()}_SIGNOFF")

    overall_status = "FAIL" if errors else rep.verification_level
    req_rank = _REQ_TO_RANK[require_level]
    actual_rank = _LEVEL_RANK.get(overall_status, 0)

    # Deterministic exit code mapping for multi-Agent automation!
    if ext_tool_failures:
        exit_code = EXIT_EXTERNAL_TOOL_FAIL
    elif stale_flags:
        exit_code = EXIT_STALE_OR_MISMATCH
    elif errors:
        exit_code = EXIT_VIOLATION
    elif actual_rank < req_rank:
        exit_code = EXIT_NOT_RUN
    else:
        exit_code = EXIT_OK

    return {
        "mode": mode,
        "require_level": require_level,
        "exit_code": exit_code,
        "status": overall_status,
        "layout_verification_level": rep.verification_level,
        "layout_sha256": rep.layout_sha256,
        "cdl_sha256": circuit.cdl_sha256,
        "plan_status": plan_res["status"],
        "device_reconciliation": device_reconciliation,
        "refingering_audit": refingering_audit,
        "matching_audit": matching_audit,
        "errors": errors,
        "plan_report": plan_res,
        "layout_gates": {k: {"status": g.status, "violations": len(g.violations)} for k, g in rep.gates.items()},
        "external_signoff": rep.external_signoff,
        "gds_integrity": {k: v for k, v in gds_integrity.items() if k != "layers"} if gds_integrity else None,
        "gds_equivalence": {k: v for k, v in gds_equiv.items() if k != "layers"} if gds_equiv else None,
    }
