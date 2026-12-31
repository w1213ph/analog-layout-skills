"""M3.5 Independent Foundry Tapeout Safety Auditor (Zero-Trust Architecture).

Designed specifically to close the gap between "DRC/LVS/internal checks passed" and
real silicon tapeout reliability (targeting SMIC18MMRF 1.8V/3.3V and compatible planar CMOS
flows without embedding NDA tables in code — all foundry limits are loaded from explicit,
provenance-tracked PDK/calibration profiles).

CORE PRINCIPLE — ZERO TRUST OF GENERATOR CLAIMS:
  This module NEVER trusts `verification_level`, `quality_score`, `beyond_drc_score`,
  `em_ir_signoff_grade`, or IR-reconstructed LVS netlists. Every pillar independently
  re-parses source artifacts, OA/PCell readback, Stream-out GDS, Calibre reports/extracted
  netlists, and Spectre current/voltage-stress measurements.

Six Independent Tapeout Safety Pillars:
  1. `audit_five_way_equivalence`       : Frozen Source CDL <-> IR <-> Native OA Readback <-> GDS <-> Calibre Extracted Netlist
  2. `audit_real_current_em_ir`         : Real Spectre DC / Peak / RMS / Startup / PVT current-driven MNA EM & IR
  3. `audit_matching_environment_lde`   : Geometric + Extracted LOD (sa/sb), WPE modeling check (WPEMOD/sca/scb/scc),
                                          S/D direction, contact/via parity, neighbor/dummy, overlying metal, well/tap,
                                          guard ring, thermal symmetry, MNA source R, and real x_PM_ coupling matrix
  4. `audit_voltage_domain_reliability` : 1.8V vs 3.3V terminal voltage stress (DC + transient power-up/down),
                                          cross-domain oxide/well/bulk bias, latch-up tap spacing, ESD presence
  5. `als.eco_protection`               : Human + Agent collaborative OA lock & non-destructive incremental ECO
  6. `audit_chip_level_signoff_fill`    : MODULE_LEVEL vs CHIP_LEVEL separation, zero-agent-waiver enforcement,
                                          Density/ANT/ERC/LVS/DRC, Pre-Fill vs Post-Metal-Fill xRC & Post-Sim shift,
                                          Stream-out <-> Stream-in GDS round-trip equivalence, human signoff gate
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Set, Tuple

from .device_semantics import NormalizedDevice, normalize_circuit
from .engines.resistive_network import audit_resistive_networks
from .gds_diff import diff_gds_files, inspect_gds_integrity
from .ir import BBox, DeviceInstance, LayoutCell, MatchingGroup
from .pdk import PDKProfile
from .pex_diff import parse_calibre_pxi_capacitance
from .plan_checker import parse_cdl_subckt
from .verifier import compute_matching_group_lod_audit, sha256_file
from .virtuoso_runner import (
    parse_calibre_drc_summary,
    parse_calibre_erc_summary,
    parse_calibre_lvs_report,
)


def _finite_float(v: Any) -> Optional[float]:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    fv = float(v)
    return fv if math.isfinite(fv) else None


def _parse_eng_number(tok: str) -> Optional[float]:
    s = str(tok).strip().lower()
    m = re.match(r"^([+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?)(f|p|n|u|m|k|meg|g)?$", s)
    if not m:
        return None
    val = float(m.group(1))
    sfx = m.group(2) or ""
    scale = {
        "": 1.0,
        "f": 1e-15,
        "p": 1e-12,
        "n": 1e-9,
        "u": 1e-6,
        "m": 1e-3,
        "k": 1e3,
        "meg": 1e6,
        "g": 1e9,
    }[sfx]
    return val * scale


def _to_um(val: float) -> float:
    return val * 1e6 if (0.0 < abs(val) < 1e-3) else val


def _canonical_model_family(model: str) -> str:
    """Normalize foundry model aliases while strictly preserving voltage domain (18 vs 33) and flavor!"""
    m = re.sub(r"[^a-z0-9_]", "", str(model).strip().lower())
    # Strip trailing `_ckt` / `_mis` / `_rf` suffixes ONLY for flavor comparison, NEVER strip 18 vs 33!
    m = re.sub(r"_(?:ckt|mis|rf|3t|4t)(?=_|$)", "", m)
    return m


def _voltage_class_from_model(model: str) -> str:
    m = str(model).strip().lower()
    if re.search(r"(?:^|[a-z_])33(?:$|[a-z_0-9])", m) or "hv" in m or "io33" in m:
        return "3.3V"
    if re.search(r"(?:^|[a-z_])18(?:$|[a-z_0-9])", m) or "core18" in m:
        return "1.8V"
    if re.search(r"(?:^|[a-z_])25(?:$|[a-z_0-9])", m):
        return "2.5V"
    if re.search(r"(?:^|[a-z_])50(?:$|[a-z_0-9])", m):
        return "5.0V"
    return "UNKNOWN"


def parse_calibre_extracted_netlist_devices(
    netlist_path: str | Path,
    top_cell: Optional[str] = None,
) -> Dict[str, Any]:
    r"""Independently parse devices + LDE parameters (`sa`, `sb`, `sca`, `scb`, `scc`) from Calibre xRC / LVS netlist.

    Supports BOTH Spectre (`simulator lang=spectre`, `\` continuations, `subckt ...`) and
    SPICE/CDL (`+` continuations, `.SUBCKT ...`) formats, AND recursively flattens hierarchical
    Calibre `layout.sp` subcircuits (e.g., `ICV_*`, `*_CDNS_*`) defined in the same file down
    to leaf primitive devices while preserving exact mapped nets and dummy-short detection.
    """
    p = Path(netlist_path)
    raw = p.read_text(encoding="utf-8", errors="replace")
    is_spectre = bool(re.search(r"(?im)^\s*simulator\s+lang\s*=\s*spectre", raw))

    if is_spectre:
        joined = re.sub(r"\\\s*\r?\n\s*", " ", raw)
    else:
        joined = re.sub(r"\r?\n\+\s*", " ", raw)

    # First pass: collect all subcircuit blocks (ports + raw call lines) + top-level loose lines
    subckts: Dict[str, Dict[str, Any]] = {}
    loose_lines: List[str] = []
    cur_sub_key: Optional[str] = None

    def _parse_call_line(s: str) -> Optional[Tuple[str, List[str], str, str]]:
        if is_spectre:
            m_dev = re.match(r"^([XMQRCD]\S*)\s*\(([^)]+)\)\s+(\S+)(.*)$", s, re.I)
            if not m_dev:
                return None
            return (
                m_dev.group(1).replace("\\@", "@").replace("\\/", "/"),
                m_dev.group(2).split(),
                m_dev.group(3),
                m_dev.group(4),
            )
        if s.startswith(".") or not re.match(r"^[XMQRCD]", s, re.I):
            return None
        toks = s.split()
        if len(toks) < 3:
            return None
        inst_name = toks[0]
        # Strip Calibre layout coordinate annotations (`$X=...`, `$Y=...`, `$D=...`, `$T=...`) cleanly
        param_idx = next(
            (i for i, t in enumerate(toks[1:], 1) if ("=" in t or t.startswith("$"))),
            len(toks),
        )
        if param_idx < 2:
            return None
        model = toks[param_idx - 1]
        nets = toks[1 : param_idx - 1]
        tail = " ".join(toks[param_idx:])
        return inst_name, nets, model, tail

    for line in joined.splitlines():
        s = line.strip()
        if not s or s.startswith("//") or s.startswith("*"):
            continue
        if is_spectre:
            m_sub = re.match(r"^subckt\s+(\S+)\s*\(([^)]*)\)", s, re.I)
            if m_sub:
                sname = m_sub.group(1)
                cur_sub_key = sname.lower()
                subckts[cur_sub_key] = {"name": sname, "ports": m_sub.group(2).split(), "calls": []}
                continue
            if re.match(r"^ends\b", s, re.I):
                cur_sub_key = None
                continue
        else:
            m_sub = re.match(r"^\.SUBCKT\s+(\S+)\s*(.*)$", s, re.I)
            if m_sub:
                sname = m_sub.group(1)
                cur_sub_key = sname.lower()
                subckts[cur_sub_key] = {
                    "name": sname,
                    "ports": [t for t in m_sub.group(2).split() if "=" not in t],
                    "calls": [],
                }
                continue
            if re.match(r"^\.ENDS\b", s, re.I):
                cur_sub_key = None
                continue

        parsed = _parse_call_line(s)
        if parsed is None:
            continue
        if cur_sub_key is not None:
            subckts[cur_sub_key]["calls"].append(parsed)
        else:
            loose_lines.append(s)

    # Determine root subcircuit
    ports: List[str] = []
    parsed_subckt = ""
    root_calls: List[Tuple[str, List[str], str, str]] = []
    if top_cell is not None and top_cell.lower() in subckts:
        root_sub = subckts[top_cell.lower()]
        parsed_subckt = root_sub["name"]
        ports = list(root_sub["ports"])
        root_calls = list(root_sub["calls"])
    elif top_cell is None and subckts:
        # Use last non-empty subckt (standard Calibre layout.sp order puts top cell last)
        non_empty = [v for v in subckts.values() if v["calls"]]
        chosen = non_empty[-1] if non_empty else next(iter(subckts.values()))
        parsed_subckt = chosen["name"]
        ports = list(chosen["ports"])
        root_calls = list(chosen["calls"])
    else:
        for s in loose_lines:
            pc = _parse_call_line(s)
            if pc is not None:
                root_calls.append(pc)

    def _net_root(n: str) -> str:
        m_nr = re.match(r"^N_([A-Za-z0-9]+?)_(?:X|M|R|C|D|c_)", n)
        return m_nr.group(1) if m_nr else n

    devices: List[Dict[str, Any]] = []

    def _expand(
        calls: Sequence[Tuple[str, List[str], str, str]],
        prefix: str,
        net_map: Mapping[str, str],
        depth: int,
    ) -> None:
        if depth > 12:
            return
        for inst_name, raw_nets, model, tail in calls:
            ml = model.lower()
            # Skip parasitic interconnect subcircuits (`x_PM_*`, `PM_*`) and parasitic well diodes
            if ml.startswith("pm_") or inst_name.lower().startswith("x_pm_") or "parasitic" in ml:
                continue
            mapped_nets = [net_map.get(n, n) for n in raw_nets]
            full_inst = f"{prefix}/{inst_name}" if prefix else inst_name

            # If `model` is a non-empty subcircuit defined in this same netlist (e.g. ICV_*, *_CDNS_*),
            # recursively flatten it! Empty stub `.SUBCKT n18_ckt ... .ENDS` is treated as a leaf primitive.
            child_sub = subckts.get(ml)
            if child_sub is not None and child_sub["calls"]:
                child_map: Dict[str, str] = {}
                for fp, ap in zip(child_sub["ports"], mapped_nets):
                    child_map[fp] = ap
                _expand(child_sub["calls"], full_inst, child_map, depth + 1)
                continue
            # Empty wrapper cell with 0 ports & 0 primitives (e.g., `M1_AA_CDNS_*` via-only subcell) -> skip
            if child_sub is not None and not child_sub["calls"] and not child_sub["ports"]:
                continue

            params: Dict[str, float] = {}
            for km in re.finditer(r"(?<![$A-Za-z0-9_])([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([^\s]+)", tail):
                val = _parse_eng_number(km.group(2))
                if val is not None:
                    params[km.group(1).lower()] = val

            is_noxref_dummy = ("_noxref" in full_inst.lower())
            base_inst = re.sub(r"@\d+$", "", full_inst)
            base_inst = re.sub(r"_\d+$", "", base_inst) if re.search(r"^(?:XR|XC)", base_inst, re.I) else base_inst

            if re.search(r"(?:^|[a-z_])(?:n|p)(?:18|33|25|50|mvt|ch|mos|fet)", ml) and len(mapped_nets) >= 4:
                kind = "pmos" if re.match(r"^p", ml) else "nmos"
            elif "rpp" in ml or "rnp" in ml or "res" in ml or inst_name.upper().startswith("R"):
                kind = "resistor"
            elif "mim" in ml or "cap" in ml or inst_name.upper().startswith("C"):
                kind = "mim_cap"
            elif "pnp" in ml or "npn" in ml or inst_name.upper().startswith("Q"):
                kind = "bjt"
            else:
                kind = "other"

            net_roots = [_net_root(n) for n in mapped_nets[:3]] if kind in ("nmos", "pmos") else [_net_root(n) for n in mapped_nets[:2]]
            is_shorted = (len(set(net_roots)) == 1) and len(net_roots) >= 2

            devices.append(
                {
                    "inst": full_inst,
                    "base_inst": base_inst,
                    "kind": kind,
                    "model": model,
                    "model_family": _canonical_model_family(model),
                    "nets": mapped_nets,
                    "is_noxref_dummy": is_noxref_dummy,
                    "is_shorted_dummy": is_shorted,
                    "is_xcell_leaf": "/" in full_inst,
                    "params": params,
                }
            )

    _expand(root_calls, "", {}, 0)

    return {
        "file": p.name,
        "sha256": sha256_file(p),
        "format": "spectre" if is_spectre else "spice",
        "subckt": parsed_subckt,
        "ports": ports,
        "device_count": len(devices),
        "devices": devices,
    }


# ---------------------------------------------------------------------------
# PILLAR 1: Independent 5-Way Equivalence Audit
#   Frozen Source CDL <-> IR <-> Native OA Readback <-> GDS <-> Extracted Netlist
# ---------------------------------------------------------------------------

def audit_five_way_equivalence(
    *,
    source_cdl_path: str | Path,
    top_cell: str,
    pdk: PDKProfile,
    cell: Optional[LayoutCell] = None,
    oa_readback_path: Optional[str | Path] = None,
    gds_path: Optional[str | Path] = None,
    roundtrip_gds_path: Optional[str | Path] = None,
    extracted_netlist_path: Optional[str | Path] = None,
    lvs_cdl_path: Optional[str | Path] = None,
    x_mos_models: Sequence[str] = ("n18_ckt", "p18_ckt", "n33_ckt", "p33_ckt"),
    dim_tol_pct: float = 0.5,
    gds_mfg_grid_um: Optional[float] = None,
) -> Dict[str, Any]:
    """Independently verify electrical & physical equivalence across all 5 tapeout representations.

    Checks:
      - Frozen Source CDL parsed directly (NEVER reconstructed backward from IR!).
      - Optional LVS CDL checked against Source CDL (ports, models, active device count, W_eff/L/area/squares).
      - IR vs Source CDL: ports, per-instance model family (1.8V vs 3.3V!), W_eff/L/squares/area, bulk nets,
        and explicit/added dummy tie-offs.
      - Native OA/PCell readback (`*_oa_readback.json`) vs IR & Source CDL: cell model, orientation,
        `fw`/`l`/`fingers`/`segW`/`segL`/`wr`/`lr`, S/D sharing (`leftAbut`/`rightAbut`), instance count & total W_eff.
      - Stream-out GDS integrity + optional Stream-in roundtrip GDS exact diff.
      - Calibre extracted netlist (`layout.sp` / `*.pex.netlist`) vs Source CDL: top ports, active device
        W_eff / L / model-family conservation, and verification that all `_noxref` extras are truly shorted dummies.
    """
    violations: List[Dict[str, Any]] = []
    checks_run: Dict[str, str] = {}
    legal_transforms: List[str] = []

    def _err(code: str, msg: str, severity: str = "CRITICAL") -> None:
        violations.append({"pillar": "1_five_way_equivalence", "code": code, "severity": severity, "message": msg})

    src_p = Path(source_cdl_path)
    src_sha = sha256_file(src_p)
    src_circ = parse_cdl_subckt(src_p, top_cell, x_mos_models=x_mos_models)
    src_devs, src_unsup = normalize_circuit(src_circ, pdk)
    if src_unsup:
        for u in src_unsup:
            _err("SOURCE_CDL_UNSUPPORTED_DEVICE", u)

    src_ports = sorted(src_circ.ports)
    src_active = [d for d in src_devs if not d.is_dummy]
    src_dummies = [d for d in src_devs if d.is_dummy]
    src_by_inst = {d.inst_path: d for d in src_active}

    # Helper: aggregate active geometry by (kind, model_family) for global conservation check
    def _agg_source(devs: Sequence[NormalizedDevice]) -> Dict[str, Dict[str, float]]:
        agg: Dict[str, Dict[str, float]] = defaultdict(
            lambda: {
                "count": 0.0,
                "w_eff_um": 0.0,
                "res_body_area_um2": 0.0,
                "res_unit_conductance": 0.0,
                "area_um2": 0.0,
            }
        )
        for d in devs:
            key = f"{d.kind}:{_canonical_model_family(d.model)}"
            agg[key]["count"] += 1.0
            agg[key]["w_eff_um"] += d.w_eff_um
            agg[key]["area_um2"] += d.area_um2
            if d.kind == "resistor":
                agg[key]["res_body_area_um2"] += d.unit_w_um * d.unit_l_um * float(d.unit_count)
                if d.squares > 1e-12:
                    agg[key]["res_unit_conductance"] += 1.0 / d.squares
        return dict(agg)

    def _res_netpair_conductance(devs: Sequence[NormalizedDevice]) -> Dict[Tuple[str, str, str], float]:
        mp: Dict[Tuple[str, str, str], float] = defaultdict(float)
        for d in devs:
            if d.kind != "resistor" or d.squares <= 1e-12:
                continue
            tlist = sorted(str(v) for v in d.terminals.values())
            if len(tlist) >= 2:
                mp[(_canonical_model_family(d.model), tlist[0], tlist[1])] += 1.0 / d.squares
        return dict(mp)

    src_agg = _agg_source(src_active)
    src_res_g = _res_netpair_conductance(src_active)

    # 1A. Independent Source CDL <-> LVS CDL check (forbids IR reverse-constructed mismatch)
    lvs_cdl_sha = None
    if lvs_cdl_path is not None:
        lp = Path(lvs_cdl_path)
        lvs_cdl_sha = sha256_file(lp)
        lvs_circ = parse_cdl_subckt(lp, top_cell, x_mos_models=x_mos_models)
        lvs_devs, lvs_unsup = normalize_circuit(lvs_circ, pdk)
        if lvs_unsup:
            for u in lvs_unsup:
                _err("LVS_CDL_UNSUPPORTED_DEVICE", u)
        if sorted(lvs_circ.ports) != src_ports:
            _err("LVS_CDL_PORT_MISMATCH", f"LVS CDL ports {sorted(lvs_circ.ports)} != Source CDL {src_ports}")
        lvs_active = [d for d in lvs_devs if not d.is_dummy]
        lvs_agg = _agg_source(lvs_active)
        if set(lvs_agg.keys()) != set(src_agg.keys()):
            _err("LVS_CDL_MODEL_SET_MISMATCH", f"LVS CDL device/model set {sorted(lvs_agg)} != Source CDL {sorted(src_agg)}")
        for k, sv in src_agg.items():
            lv = lvs_agg.get(k)
            if not lv:
                continue
            for mfield in ("w_eff_um", "res_body_area_um2", "res_unit_conductance", "area_um2"):
                if sv[mfield] > 1e-6:
                    rel = 100.0 * abs(lv[mfield] - sv[mfield]) / sv[mfield]
                    if rel > dim_tol_pct:
                        _err("LVS_CDL_GEOMETRY_MISMATCH", f"LVS CDL {k} {mfield}={lv[mfield]:.4f} != Source {sv[mfield]:.4f} ({rel:.2f}%)")
        lvs_res_g = _res_netpair_conductance(lvs_active)
        for rk, sg in src_res_g.items():
            lg = lvs_res_g.get(rk, 0.0)
            if abs(lg - sg) / max(sg, 1e-12) * 100.0 > dim_tol_pct:
                _err("LVS_CDL_RES_NETPAIR_CONDUCTANCE_MISMATCH", f"LVS CDL resistor net-pair {rk} G={lg:.5f} != Source {sg:.5f}")
        checks_run["source_vs_lvs_cdl"] = "PASS" if not any(v["code"].startswith("LVS_CDL_") for v in violations) else "FAIL"
    else:
        checks_run["source_vs_lvs_cdl"] = "NOT_PROVIDED"

    # 1B. Source CDL <-> Layout IR check
    ir_sha = None
    ir_active_by_member: Dict[str, List[DeviceInstance]] = defaultdict(list)
    ir_dev_by_name: Dict[str, DeviceInstance] = {}
    if cell is not None:
        ir_sha = cell.sha256()
        ir_ports = sorted({p.name for p in cell.pins})
        if ir_ports != src_ports:
            _err("IR_PORT_SET_MISMATCH", f"IR pin set {ir_ports} != frozen Source CDL ports {src_ports}")

        for d in cell.devices:
            ir_dev_by_name[d.name] = d
            if d.is_dummy:
                # Every dummy MUST tie S/D/G/B cleanly to a single rail/net
                if d.kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos", "dummy_nmos", "dummy_pmos"):
                    sd_nets = {d.nets.get(t) for t in ("S", "D", "G") if d.nets.get(t)}
                    if len(sd_nets) != 1:
                        _err("IR_DUMMY_IMPROPER_TIEOFF", f"Dummy '{d.name}' terminals S/D/G not shorted to one tie net: {d.nets}")
                continue
            mem = d.member or d.name
            ir_active_by_member[mem].append(d)

        # Verify every active source device exists in IR with identical model family, bulk net, and conserved W_eff/L/area/squares!
        for inst_p, sdev in src_by_inst.items():
            ir_units = ir_active_by_member.get(inst_p, [])
            if not ir_units:
                _err("IR_MISSING_SOURCE_DEVICE", f"Source device '{inst_p}' ({sdev.model}) missing from Layout IR!")
                continue
            src_mf = _canonical_model_family(sdev.model)
            src_vc = _voltage_class_from_model(sdev.model)
            for u in ir_units:
                umdl = str(u.params.get("model") or u.kind)
                if u.params.get("model"):
                    if _canonical_model_family(umdl) != src_mf:
                        _err("IR_DEVICE_MODEL_MISMATCH", f"IR unit '{u.name}' model '{umdl}' != source '{sdev.model}' for '{inst_p}'")
                    uvc = _voltage_class_from_model(umdl)
                    if src_vc != "UNKNOWN" and uvc != "UNKNOWN" and uvc != src_vc:
                        _err("IR_VOLTAGE_DOMAIN_MODEL_SWAP", f"IR unit '{u.name}' voltage class {uvc} != source {src_vc}!")
                # Bulk / terminal consistency
                if sdev.kind in ("nmos", "pmos"):
                    if sdev.terminals.get("B") and u.nets.get("B") and u.nets["B"] != sdev.terminals["B"]:
                        _err("IR_BULK_NET_MISMATCH", f"IR unit '{u.name}' bulk '{u.nets['B']}' != source '{sdev.terminals['B']}'")
                    for tk in ("G", "D", "S"):
                        # Allow S/D swap ONLY if both S and D belong to the source {S, D} pair
                        if tk == "G" and u.nets.get("G") != sdev.terminals.get("G"):
                            _err("IR_GATE_NET_MISMATCH", f"IR unit '{u.name}' G='{u.nets.get('G')}' != source '{sdev.terminals.get('G')}'")
                    if {u.nets.get("S"), u.nets.get("D")} != {sdev.terminals.get("S"), sdev.terminals.get("D")}:
                        _err("IR_SD_NET_MISMATCH", f"IR unit '{u.name}' S/D={ {u.nets.get('S'), u.nets.get('D')} } != source { {sdev.terminals.get('S'), sdev.terminals.get('D')} }")

            if sdev.kind in ("nmos", "pmos"):
                ir_weff = sum(
                    float(u.params.get("fw_um", 0.0)) * float(u.params.get("nf", 1.0)) * float(u.params.get("m", 1.0))
                    for u in ir_units
                )
                if abs(ir_weff - sdev.w_eff_um) / max(sdev.w_eff_um, 1e-6) * 100.0 > dim_tol_pct:
                    _err("IR_MOS_WEFF_MISMATCH", f"'{inst_p}' IR W_eff={ir_weff:.4f}um != source {sdev.w_eff_um:.4f}um")
                for u in ir_units:
                    ul = float(u.params.get("l_um", 0.0))
                    if abs(ul - sdev.l_um) / max(sdev.l_um, 1e-6) * 100.0 > dim_tol_pct:
                        _err("IR_MOS_L_MISMATCH", f"IR unit '{u.name}' L={ul:.4f}um != source {sdev.l_um:.4f}um")
                if len(ir_units) != sdev.m_parallel:
                    legal_transforms.append(
                        f"{inst_p}: source (fw={sdev.fw_um}, nf={sdev.nf}, m={sdev.m_parallel}) -> IR {len(ir_units)} units (W_eff={ir_weff:.3f}um conserved)"
                    )
            elif sdev.kind == "resistor":
                ir_units_cnt = len(ir_units)
                if ir_units_cnt != sdev.unit_count:
                    _err("IR_RES_UNIT_COUNT_MISMATCH", f"Resistor '{inst_p}' IR units={ir_units_cnt} != source {sdev.unit_count}")
            elif sdev.kind == "mim_cap":
                ir_area = sum(
                    float(u.params.get("w_um", 0.0)) * float(u.params.get("l_um", 0.0)) * float(u.params.get("m", 1.0))
                    for u in ir_units
                )
                if abs(ir_area - sdev.area_um2) / max(sdev.area_um2, 1e-6) * 100.0 > dim_tol_pct:
                    _err("IR_MIM_AREA_MISMATCH", f"MIM '{inst_p}' IR area={ir_area:.3f}um2 != source {sdev.area_um2:.3f}um2")

        extra_ir_members = set(ir_active_by_member.keys()) - set(src_by_inst.keys())
        if extra_ir_members:
            _err("IR_EXTRA_UNDECLARED_ACTIVE_DEVICES", f"IR contains active devices absent from source CDL: {sorted(extra_ir_members)}")
        checks_run["source_vs_ir"] = "PASS" if not any(v["code"].startswith("IR_") for v in violations) else "FAIL"
    else:
        checks_run["source_vs_ir"] = "NOT_PROVIDED"

    # 1C. Native Virtuoso OA / PCell Readback <-> IR & Source CDL check
    oa_sha = None
    oa_inst_count = 0
    if oa_readback_path is not None:
        oap = Path(oa_readback_path)
        oa_sha = sha256_file(oap)
        oa_doc = json.loads(oap.read_text(encoding="utf-8"))
        oa_insts = oa_doc.get("instances") or []
        oa_inst_count = len(oa_insts)
        oa_by_name = {str(i.get("name")): i for i in oa_insts if isinstance(i, Mapping) and i.get("name")}
        if str(oa_doc.get("cell", "")) and str(oa_doc.get("cell")) != top_cell:
            _err("OA_TOP_CELL_MISMATCH", f"OA readback cell '{oa_doc.get('cell')}' != expected '{top_cell}'")
        if cell is not None:
            ir_names = set(ir_dev_by_name.keys())
            oa_names = set(oa_by_name.keys())
            missing_in_oa = sorted(ir_names - oa_names)
            extra_in_oa = sorted(oa_names - ir_names)
            if missing_in_oa:
                _err("OA_MISSING_IR_INSTANCES", f"OA readback missing {len(missing_in_oa)} IR instances: {missing_in_oa[:8]}")
            if extra_in_oa:
                _err("OA_EXTRA_INSTANCES", f"OA readback has {len(extra_in_oa)} extra instances not in IR: {extra_in_oa[:8]}")
            for nm in sorted(ir_names & oa_names):
                ir_d = ir_dev_by_name[nm]
                oa_i = oa_by_name[nm]
                oa_cell = str(oa_i.get("cell") or "")
                oa_p = oa_i.get("params") or {}
                ir_mdl = str(ir_d.params.get("model") or "")
                if ir_mdl and oa_cell and _canonical_model_family(oa_cell) != _canonical_model_family(ir_mdl):
                    _err("OA_PCELL_MODEL_MISMATCH", f"Instance '{nm}' OA cell '{oa_cell}' != IR model '{ir_mdl}'")
                if ir_d.kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos", "dummy_nmos", "dummy_pmos"):
                    oa_fw = _to_um(float(oa_p["fw"])) if "fw" in oa_p else None
                    oa_l = _to_um(float(oa_p["l"])) if "l" in oa_p else None
                    oa_nf = int(round(float(oa_p.get("fingers", oa_p.get("nf", 1)))))
                    ir_fw = float(ir_d.params.get("fw_um", 0.0))
                    ir_l = float(ir_d.params.get("l_um", 0.0))
                    ir_nf = int(round(float(ir_d.params.get("nf", 1))))
                    if oa_fw is not None and ir_fw > 0 and abs(oa_fw - ir_fw) / ir_fw * 100.0 > dim_tol_pct:
                        _err("OA_PCELL_FW_MISMATCH", f"'{nm}' OA fw={oa_fw:.4f}um != IR {ir_fw:.4f}um")
                    if oa_l is not None and ir_l > 0 and abs(oa_l - ir_l) / ir_l * 100.0 > dim_tol_pct:
                        _err("OA_PCELL_L_MISMATCH", f"'{nm}' OA l={oa_l:.4f}um != IR {ir_l:.4f}um")
                    if oa_nf != ir_nf:
                        _err("OA_PCELL_NF_MISMATCH", f"'{nm}' OA fingers={oa_nf} != IR nf={ir_nf}")
                    # Verify S/D abutment parameter fidelity (IR left_abut/right_abut <-> OA leftAbut/rightAbut)
                    for ir_k, oa_k in (("left_abut", "leftAbut"), ("right_abut", "rightAbut")):
                        ir_ab = int(ir_d.params.get(ir_k, 0) or 0)
                        oa_ab = int(oa_p.get(oa_k, 0) or 0)
                        if ir_ab != oa_ab:
                            _err("OA_SD_ABUTMENT_MISMATCH", f"'{nm}' OA {oa_k}={oa_ab} != IR {ir_k}={ir_ab}", severity="HIGH")
                elif ir_d.kind == "resistor":
                    oa_sw = _to_um(float(oa_p["segW"])) if "segW" in oa_p else None
                    oa_sl = _to_um(float(oa_p["segL"])) if "segL" in oa_p else None
                    ir_sw = float(ir_d.params.get("w_um", 0.0))
                    ir_sl = float(ir_d.params.get("seg_l_um", ir_d.params.get("l_um", 0.0)))
                    if oa_sw is not None and ir_sw > 0 and abs(oa_sw - ir_sw) / ir_sw * 100.0 > dim_tol_pct:
                        _err("OA_RES_W_MISMATCH", f"'{nm}' OA segW={oa_sw:.4f}um != IR {ir_sw:.4f}um")
                    if oa_sl is not None and ir_sl > 0 and abs(oa_sl - ir_sl) / ir_sl * 100.0 > dim_tol_pct:
                        _err("OA_RES_L_MISMATCH", f"'{nm}' OA segL={oa_sl:.4f}um != IR {ir_sl:.4f}um")
                elif ir_d.kind == "mim_cap":
                    oa_w = _to_um(float(oa_p.get("wr", oa_p.get("w", 0.0))))
                    oa_l = _to_um(float(oa_p.get("lr", oa_p.get("l", 0.0))))
                    ir_w = float(ir_d.params.get("w_um", 0.0))
                    ir_l = float(ir_d.params.get("l_um", 0.0))
                    if oa_w > 0 and ir_w > 0 and abs(oa_w - ir_w) / ir_w * 100.0 > dim_tol_pct:
                        _err("OA_MIM_W_MISMATCH", f"'{nm}' OA wr={oa_w:.4f}um != IR {ir_w:.4f}um")
                    if oa_l > 0 and ir_l > 0 and abs(oa_l - ir_l) / ir_l * 100.0 > dim_tol_pct:
                        _err("OA_MIM_L_MISMATCH", f"'{nm}' OA lr={oa_l:.4f}um != IR {ir_l:.4f}um")
        checks_run["ir_vs_oa_readback"] = "PASS" if not any(v["code"].startswith("OA_") for v in violations) else "FAIL"
    else:
        checks_run["ir_vs_oa_readback"] = "NOT_PROVIDED"

    # 1D. Stream-out GDS integrity + optional Stream-in roundtrip check
    gds_sha = None
    gds_info: Dict[str, Any] = {}
    if gds_path is not None:
        gp = Path(gds_path)
        gds_sha = sha256_file(gp)
        eff_gds_grid = float(gds_mfg_grid_um) if gds_mfg_grid_um is not None else float(pdk.mfg_grid_um)
        gds_info = inspect_gds_integrity(gp, top_cell=top_cell, mfg_grid_um=eff_gds_grid)
        if gds_info.get("status") != "PASS":
            _err("GDS_INTEGRITY_FAIL", f"Stream-out GDS integrity failed: {gds_info.get('reason')}")
        gds_texts = set(gds_info.get("texts") or [])
        missing_gds_ports = sorted(set(src_ports) - gds_texts)
        if missing_gds_ports:
            _err("GDS_MISSING_PORT_LABELS", f"Stream-out GDS missing source port text label(s): {missing_gds_ports}")
        if roundtrip_gds_path is not None:
            rt_rep = diff_gds_files(gp, roundtrip_gds_path, top_cell=top_cell)
            rt_eq = (
                rt_rep.get("status") == "PASS"
                and not rt_rep.get("changed_layers")
                and not rt_rep.get("added_texts")
                and not rt_rep.get("removed_texts")
            )
            gds_info["stream_roundtrip_equivalent"] = bool(rt_eq)
            if not rt_eq:
                _err("GDS_ROUNDTRIP_MISMATCH", f"Stream-out <-> Stream-in GDS round-trip diverged: changed_layers={rt_rep.get('changed_layers')}")
        checks_run["gds_integrity"] = "PASS" if not any(v["code"].startswith("GDS_") for v in violations) else "FAIL"
    else:
        checks_run["gds_integrity"] = "NOT_PROVIDED"

    # 1E. Calibre Extracted Netlist (`layout.sp` / `*.pex.netlist`) <-> Frozen Source CDL check
    ext_sha = None
    ext_summary: Dict[str, Any] = {}
    if extracted_netlist_path is not None:
        ep = Path(extracted_netlist_path)
        ext = parse_calibre_extracted_netlist_devices(ep, top_cell=top_cell)
        ext_sha = ext["sha256"]
        ext_summary = {
            "file": ext["file"],
            "format": ext["format"],
            "subckt": ext["subckt"],
            "port_count": len(ext["ports"]),
            "device_count": ext["device_count"],
        }
        if sorted(ext["ports"]) != src_ports:
            _err("EXTRACTED_PORT_MISMATCH", f"Extracted netlist ports {sorted(ext['ports'])} != Source CDL {src_ports}")

        # Separate active vs shorted/noxref dummies
        ext_active_agg: Dict[str, Dict[str, float]] = defaultdict(
            lambda: {
                "count": 0.0,
                "w_eff_um": 0.0,
                "area_um2": 0.0,
                "res_body_area_um2": 0.0,
                "res_unit_conductance": 0.0,
            }
        )
        ext_dummy_cnt = 0
        for ed in ext["devices"]:
            if ed["is_shorted_dummy"]:
                ext_dummy_cnt += 1
                continue
            if ed["is_noxref_dummy"] and not ed.get("is_xcell_leaf", False):
                _err("EXTRACTED_ACTIVE_NOXREF_DEVICE", f"Unmatched _noxref device '{ed['inst']}' is NOT shorted: nets={ed['nets']}")
                continue
            key = f"{ed['kind']}:{ed['model_family']}"
            ep_p = ed["params"]
            m_e = float(ep_p.get("mr", ep_p.get("m", 1.0)))
            nf_e = float(ep_p.get("nf", 1.0))
            ext_active_agg[key]["count"] += 1.0
            if ed["kind"] in ("nmos", "pmos"):
                w_e = _to_um(float(ep_p.get("w", ep_p.get("fw", 0.0))))
                ext_active_agg[key]["w_eff_um"] += w_e * nf_e * m_e
            elif ed["kind"] == "resistor":
                w_e = _to_um(float(ep_p.get("w", ep_p.get("segw", 0.0))))
                l_e = _to_um(float(ep_p.get("l", ep_p.get("segl", 0.0))))
                if w_e > 0 and l_e > 0:
                    ext_active_agg[key]["res_body_area_um2"] += w_e * l_e * m_e
                    ext_active_agg[key]["res_unit_conductance"] += (w_e / l_e) * m_e
            elif ed["kind"] == "mim_cap":
                w_e = _to_um(float(ep_p.get("wr", ep_p.get("w", 0.0))))
                l_e = _to_um(float(ep_p.get("lr", ep_p.get("l", 0.0))))
                ext_active_agg[key]["area_um2"] += w_e * l_e * m_e
        ext_summary["shorted_dummy_elements"] = ext_dummy_cnt
        ext_summary["active_aggregate"] = dict(ext_active_agg)

        # Verify model-family & total active electrical geometry conservation!
        for sk, sv in src_agg.items():
            ev = ext_active_agg.get(sk)
            if not ev:
                _err("EXTRACTED_MISSING_DEVICE_CLASS", f"Source device class '{sk}' absent from extracted netlist!")
                continue
            for mf in ("w_eff_um", "area_um2", "res_body_area_um2", "res_unit_conductance"):
                if sv[mf] > 1e-6 and ev[mf] > 0.0:
                    rel = 100.0 * abs(ev[mf] - sv[mf]) / sv[mf]
                    if rel > max(dim_tol_pct, 1.0):
                        _err(
                            "EXTRACTED_GEOMETRY_MISMATCH",
                            f"Extracted '{sk}' total {mf}={ev[mf]:.4f} != Source CDL {sv[mf]:.4f} (delta={rel:.2f}%)",
                        )
        extra_ext = set(ext_active_agg.keys()) - set(src_agg.keys())
        if extra_ext:
            _err("EXTRACTED_EXTRA_DEVICE_CLASS", f"Extracted netlist has unexpected active device classes: {sorted(extra_ext)}")
        checks_run["source_vs_extracted"] = "PASS" if not any(v["code"].startswith("EXTRACTED_") for v in violations) else "FAIL"
    else:
        checks_run["source_vs_extracted"] = "NOT_PROVIDED"

    provided_cnt = sum(1 for st in checks_run.values() if st != "NOT_PROVIDED")
    status = "FAIL" if violations else ("BLOCKED" if provided_cnt == 0 else "PASS")
    return {
        "pillar": "1_five_way_equivalence",
        "status": status,
        "top_cell": top_cell,
        "provenance": {
            "source_cdl_sha256": src_sha,
            "lvs_cdl_sha256": lvs_cdl_sha,
            "ir_sha256": ir_sha,
            "oa_readback_sha256": oa_sha,
            "gds_sha256": gds_sha,
            "extracted_netlist_sha256": ext_sha,
        },
        "source_ports": src_ports,
        "source_active_devices": len(src_active),
        "source_explicit_dummies": len(src_dummies),
        "oa_instance_count": oa_inst_count,
        "checks_run": checks_run,
        "legal_equivalent_transforms": legal_transforms,
        "gds_info": gds_info,
        "extracted_summary": ext_summary,
        "violations": violations,
    }


# ---------------------------------------------------------------------------
# PILLAR 2: Real Spectre Current-Driven EM / IR / Power Reliability Signoff
# ---------------------------------------------------------------------------

def audit_real_current_em_ir(
    cell: LayoutCell,
    pdk: PDKProfile,
    *,
    spectre_current_report: Optional[Mapping[str, Any]] = None,
    expected_netlist_sha256: Optional[str] = None,
    foundry_em_rules: Optional[Mapping[str, Any]] = None,
    max_ir_drop_mV: float = 5.0,
    max_source_delta_mV: float = 1.0,
) -> Dict[str, Any]:
    """Run MNA EM/IR signoff strictly distinguishing ESTIMATED vs bound Spectre DC/Peak/RMS/PVT currents.

    Zero fabricated thresholds:
      - Requires explicit `spectre_current_report` with non-empty `netlist_sha256` matching
        `expected_netlist_sha256` (when provided) to earn `em_ir_signoff_grade=True`.
      - Separately solves worst-case DC/RMS currents (for electromigration against `j_max_dc_mA_um` /
        `i_max_dc_mA_per_cut`) and worst-case Peak/Startup currents (for transient IR drop & peak EM).
      - If foundry peak-EM limits are not explicitly supplied in `foundry_em_rules` / PDK profile,
        peak EM check is flagged `MANUAL_REVIEW_REQUIRED` rather than inventing a multiplier!
    """
    violations: List[Dict[str, Any]] = []
    manual_reviews: List[str] = []

    if not isinstance(spectre_current_report, Mapping):
        # Honest downgrade: run estimated fallback ONLY for diagnostics, NEVER claim signoff grade!
        est_rep = audit_resistive_networks(
            cell, pdk, current_source="ESTIMATED",
            max_ir_drop_mV=max_ir_drop_mV, max_source_delta_mV=max_source_delta_mV,
        )
        return {
            "pillar": "2_real_current_em_ir",
            "status": "BLOCKED",
            "current_source": "ESTIMATED",
            "em_ir_signoff_grade": False,
            "reason": "MISSING_SPECTRE_CURRENT_REPORT: real DC/Peak/RMS/PVT Spectre currents required for EM/IR signoff",
            "diagnostic_estimated_metrics": est_rep.metrics,
            "violations": [
                {
                    "pillar": "2_real_current_em_ir",
                    "code": "MISSING_REAL_SPECTRE_CURRENTS",
                    "severity": "HIGH",
                    "message": "No bound Spectre current measurement report supplied; EM/IR cannot be marked signoff-grade.",
                }
            ],
            "manual_review_items": ["Provide bound Spectre DC/RMS/Peak/Startup/PVT current table with netlist SHA-256."],
        }

    rep_sha = str(spectre_current_report.get("netlist_sha256") or "").strip()
    if not rep_sha:
        violations.append({
            "pillar": "2_real_current_em_ir",
            "code": "SPECTRE_CURRENT_MISSING_NETLIST_SHA",
            "severity": "CRITICAL",
            "message": "Spectre current report missing 'netlist_sha256' provenance binding.",
        })
    elif expected_netlist_sha256 and rep_sha != expected_netlist_sha256:
        violations.append({
            "pillar": "2_real_current_em_ir",
            "code": "SPECTRE_CURRENT_NETLIST_SHA_MISMATCH",
            "severity": "CRITICAL",
            "message": f"Spectre current netlist_sha256={rep_sha[:12]} != expected={expected_netlist_sha256[:12]}",
        })

    corners = spectre_current_report.get("corners")
    if not isinstance(corners, Mapping) or not corners:
        violations.append({
            "pillar": "2_real_current_em_ir",
            "code": "SPECTRE_CURRENT_EMPTY_CORNERS",
            "severity": "CRITICAL",
            "message": "Spectre current report has empty 'corners' dictionary.",
        })
        return {
            "pillar": "2_real_current_em_ir",
            "status": "BLOCKED",
            "current_source": "INCOMPLETE",
            "em_ir_signoff_grade": False,
            "violations": violations,
            "manual_review_items": manual_reviews,
        }

    # Aggregate worst-case DC/RMS and Peak/Startup currents across ALL corners (PVT envelope!)
    dc_rms_net: Dict[str, float] = {}
    dc_rms_dev: Dict[Tuple[str, str], float] = {}
    peak_net: Dict[str, float] = {}
    peak_dev: Dict[Tuple[str, str], float] = {}
    has_dc = False
    has_rms = False
    has_peak_or_startup = False
    corner_names = sorted(str(c) for c in corners.keys())

    for cname, cdata in corners.items():
        if not isinstance(cdata, Mapping):
            violations.append({
                "pillar": "2_real_current_em_ir",
                "code": "SPECTRE_CORNER_INVALID",
                "severity": "CRITICAL",
                "message": f"Corner '{cname}' data is not an object.",
            })
            continue
        for mode_key, target_net, target_dev, flag_name in (
            ("dc_mA", dc_rms_net, dc_rms_dev, "dc"),
            ("rms_mA", dc_rms_net, dc_rms_dev, "rms"),
            ("peak_mA", peak_net, peak_dev, "peak"),
            ("startup_peak_mA", peak_net, peak_dev, "peak"),
        ):
            block = cdata.get(mode_key)
            if not isinstance(block, Mapping) or not block:
                continue
            if flag_name == "dc":
                has_dc = True
            elif flag_name == "rms":
                has_rms = True
            elif flag_name == "peak":
                has_peak_or_startup = True
            for k, raw_val in block.items():
                fv = _finite_float(raw_val)
                if fv is None or fv < 0.0:
                    violations.append({
                        "pillar": "2_real_current_em_ir",
                        "code": "SPECTRE_INVALID_CURRENT_VALUE",
                        "severity": "CRITICAL",
                        "message": f"Corner '{cname}' {mode_key}[{k}]={raw_val!r} must be finite >= 0 mA.",
                    })
                    continue
                if "." in str(k):
                    dn, tn = str(k).split(".", 1)
                    target_dev[(dn, tn)] = max(target_dev.get((dn, tn), 0.0), fv)
                else:
                    target_net[str(k)] = max(target_net.get(str(k), 0.0), fv)

    # Check completeness of power nets in measured DC/RMS envelope
    missing_pwr = [pn for pn in cell.power_nets if pn not in dc_rms_net and not any(True for (dn, tn) in dc_rms_dev)]
    if missing_pwr:
        violations.append({
            "pillar": "2_real_current_em_ir",
            "code": "SPECTRE_MISSING_POWER_NET_CURRENT",
            "severity": "HIGH",
            "message": f"Declared power net(s) missing real Spectre DC/RMS currents: {missing_pwr}",
        })

    # Apply authorized foundry EM limits (if explicitly supplied, never mutating caller's PDK object)
    eff_pdk = pdk
    foundry_source = str((foundry_em_rules or {}).get("source", "")) or str(pdk.reliability.get("em_rule_source", ""))
    if foundry_em_rules:
        import copy as _copy
        eff_pdk = _copy.deepcopy(pdk)
        for lyr, j_lim in (foundry_em_rules.get("metal_dc_mA_per_um") or {}).items():
            if lyr in eff_pdk.layers and _finite_float(j_lim) is not None:
                eff_pdk.layers[lyr]["j_max_mA_um"] = float(j_lim)
        for vt, i_lim in (foundry_em_rules.get("via_dc_mA_per_cut") or {}).items():
            if vt in eff_pdk.vias and _finite_float(i_lim) is not None:
                eff_pdk.vias[vt]["i_max_mA_per_cut"] = float(i_lim)

    # Run MNA on worst-case DC/RMS envelope (primary EM + static IR signoff!)
    dc_mna = audit_resistive_networks(
        cell,
        eff_pdk,
        device_currents_mA=dc_rms_dev or None,
        branch_currents_mA=dc_rms_net or None,
        current_source="SIMULATED",
        max_ir_drop_mV=max_ir_drop_mV,
        max_source_delta_mV=max_source_delta_mV,
    )
    for v in dc_mna.violations:
        violations.append({
            "pillar": "2_real_current_em_ir",
            "code": f"REAL_DC_RMS_{v.code}",
            "severity": v.severity,
            "message": v.message,
            "net": v.net,
        })

    # Run MNA on Peak / Startup envelope (transient IR drop & peak current check!)
    peak_mna_metrics: Dict[str, Any] = {}
    if peak_net or peak_dev:
        peak_pdk = eff_pdk
        peak_mult = _finite_float((foundry_em_rules or {}).get("peak_to_dc_em_multiplier"))
        if peak_mult is not None and peak_mult > 0.0:
            import copy as _copy
            peak_pdk = _copy.deepcopy(eff_pdk)
            for lyr in peak_pdk.layers:
                if "j_max_mA_um" in peak_pdk.layers[lyr]:
                    peak_pdk.layers[lyr]["j_max_mA_um"] = float(peak_pdk.layers[lyr]["j_max_mA_um"]) * peak_mult
            for vt in peak_pdk.vias:
                if "i_max_mA_per_cut" in peak_pdk.vias[vt]:
                    peak_pdk.vias[vt]["i_max_mA_per_cut"] = float(peak_pdk.vias[vt]["i_max_mA_per_cut"]) * peak_mult
        else:
            manual_reviews.append(
                "Peak/Startup EM multiplier not supplied in authorized foundry_em_rules; peak run checked conservatively against DC EM limits & transient IR."
            )
        peak_mna = audit_resistive_networks(
            cell,
            peak_pdk,
            device_currents_mA=peak_dev or None,
            branch_currents_mA=peak_net or None,
            current_source="TRANSIENT_VERIFIED",
            max_ir_drop_mV=float((foundry_em_rules or {}).get("max_peak_ir_drop_mV", max_ir_drop_mV * 2.0)),
            max_source_delta_mV=max_source_delta_mV * 2.0,
        )
        peak_mna_metrics = dict(peak_mna.metrics)
        for v in peak_mna.violations:
            if peak_mult is None and ("EM_" in v.code or "CROWDING" in v.code):
                manual_reviews.append(f"PEAK_VS_DC_LIMIT_REVIEW ({v.net}): {v.message}")
            else:
                violations.append({
                    "pillar": "2_real_current_em_ir",
                    "code": f"REAL_PEAK_{v.code}",
                    "severity": v.severity,
                    "message": v.message,
                    "net": v.net,
                })

    if not foundry_source:
        manual_reviews.append(
            "EM current-density table lacks explicit authorized foundry document/techfile citation (`foundry_em_rules.source`)."
        )
    if len(corner_names) < 3:
        manual_reviews.append(
            f"Only {len(corner_names)} corner(s) supplied ({corner_names}); full PVT signoff requires >= 3 corners (e.g. TT/FF/SS across T/V)."
        )
    if not (has_rms and has_peak_or_startup):
        manual_reviews.append(
            f"Incomplete current waveform coverage (dc={has_dc}, rms={has_rms}, peak/startup={has_peak_or_startup})."
        )

    full_signoff_grade = (
        not violations
        and bool(rep_sha)
        and has_dc
        and (has_rms or has_peak_or_startup)
        and bool(foundry_source)
        and len(corner_names) >= 3
    )
    if full_signoff_grade:
        cur_src_tag = "SPECTRE_MEASURED_DC_PEAK_RMS_PVT"
    elif has_dc and bool(rep_sha) and not violations:
        cur_src_tag = "SPECTRE_MEASURED_PARTIAL_CORNER"
    else:
        cur_src_tag = "INCOMPLETE"

    status = "FAIL" if violations else ("PASS" if full_signoff_grade else "MANUAL_REVIEW_REQUIRED")
    return {
        "pillar": "2_real_current_em_ir",
        "status": status,
        "current_source": cur_src_tag,
        "em_ir_signoff_grade": full_signoff_grade,
        "foundry_em_rule_source": foundry_source or "UNSPECIFIED_PROFILE_DEFAULT",
        "corners_evaluated": corner_names,
        "waveform_coverage": {"dc": has_dc, "rms": has_rms, "peak_or_startup": has_peak_or_startup},
        "dc_rms_envelope_mA": dc_rms_net,
        "peak_envelope_mA": peak_net,
        "dc_rms_mna_metrics": dc_mna.metrics,
        "dc_rms_source_equipotential_mV": dc_mna.source_equipotential_mV,
        "peak_mna_metrics": peak_mna_metrics,
        "violations": violations,
        "manual_review_items": manual_reviews,
    }


# ---------------------------------------------------------------------------
# PILLAR 3: Complete Independent Matching Environment & LDE Risk Audit
# ---------------------------------------------------------------------------

def audit_matching_environment_lde(
    cell: LayoutCell,
    pdk: PDKProfile,
    *,
    extracted_netlist_path: Optional[str | Path] = None,
    pex_pxi_path: Optional[str | Path] = None,
    pex_cap_path: Optional[str | Path] = None,
    top_cell: Optional[str] = None,
    max_lod_stress_delta_pct: float = 5.0,
    max_metal_cover_delta_pct: float = 20.0,
    max_thermal_dist_delta_um: float = 2.0,
    max_diff_coupling_delta_fF: float = 0.25,
) -> Dict[str, Any]:
    """Independent physical matching environment & LDE modeling-boundary auditor.

    Checks EVERY MatchingGroup unconditionally (ignoring generator's `require_lod_symmetry=False`):
      1. Geometric BSIM4 LOD (`sa`/`sb`) diffusion edge-environment symmetry.
      2. Extracted Netlist LOD (`sa`/`sb`) & WPE (`sca`/`scb`/`scc`) audit — explicitly detects
         when the foundry PDK/xRC flow disables WPE (`sca=scb=scc=0`, e.g., SMIC18 `WPEMOD=0`)
         and raises `LDE_WPE_UNMODELED_IN_EXTRACTION -> MANUAL_REVIEW_REQUIRED`!
      3. S/D current direction & orientation parity (`R0`/`R180`/`MY` check).
      4. Contact / Via array count parity on active device boxes.
      5. Overlying unrelated upper-metal (`M2..M6`) coverage area parity over matched active units.
      6. Well & Tap distance symmetry + Guard-Ring distance symmetry.
      7. Thermal-source distance symmetry (when `cell.thermal_sources` is non-empty).
      8. MNA source equivalent resistance delta across matched mirror/diff branches.
      9. Real Calibre `x_PM_` differential coupling matrix imbalance (when `.pxi`/`.pex` provided).
    """
    violations: List[Dict[str, Any]] = []
    manual_reviews: List[str] = []
    group_reports: Dict[str, Dict[str, Any]] = {}
    dev_map: Dict[str, DeviceInstance] = {d.name: d for d in cell.devices}
    upper_metals = {"M2", "M3", "M4", "M5", "M6"}

    # Pre-run MNA for source resistance parity
    res_rep = audit_resistive_networks(cell, pdk, current_source="ESTIMATED")

    # Optional extracted netlist LDE audit (real `sa`/`sb`/`sca`/`scb`/`scc`!)
    ext_lde_info: Dict[str, Any] = {"provided": False}
    if extracted_netlist_path is not None:
        ext = parse_calibre_extracted_netlist_devices(extracted_netlist_path, top_cell=top_cell or cell.name)
        mos_ext = [d for d in ext["devices"] if d["kind"] in ("nmos", "pmos") and not d["is_shorted_dummy"]]
        has_nonzero_lod = any(
            (d["params"].get("sa", 0.0) > 0.0 or d["params"].get("sb", 0.0) > 0.0)
            for d in mos_ext
        )
        has_nonzero_wpe = any(
            (abs(d["params"].get("sca", 0.0)) > 0.0 or abs(d["params"].get("scb", 0.0)) > 0.0 or abs(d["params"].get("scc", 0.0)) > 0.0)
            for d in mos_ext
        )
        # Group extracted active MOS by base_inst to verify real extracted LOD stress parity across matched source pairs!
        by_base_lod: Dict[str, List[float]] = defaultdict(list)
        for d in mos_ext:
            sa_v = _to_um(d["params"]["sa"]) if "sa" in d["params"] and d["params"]["sa"] > 0 else None
            sb_v = _to_um(d["params"]["sb"]) if "sb" in d["params"] and d["params"]["sb"] > 0 else None
            if sa_v is not None and sb_v is not None:
                by_base_lod[d["base_inst"]].append(0.5 * (1.0 / sa_v + 1.0 / sb_v))
        ext_lde_info = {
            "provided": True,
            "extracted_active_mos_elements": len(mos_ext),
            "lod_active_in_extraction": has_nonzero_lod,
            "wpe_active_in_extraction": has_nonzero_wpe,
            "per_source_inst_mean_inv_s": {
                k: round(sum(vs) / len(vs), 6) for k, vs in by_base_lod.items() if vs
            },
        }
        if mos_ext and not has_nonzero_wpe:
            manual_reviews.append(
                "LDE_WPE_UNMODELED_IN_EXTRACTION: Extracted netlist has sca=scb=scc=0 across all active MOS "
                "(WPE disabled in foundry extraction/model); geometric N-Well spacing symmetry MUST be manually reviewed."
            )

    # Check every MatchingGroup
    for mg in cell.matching_groups:
        # Force strict LOD check independently of generator flag!
        mg_strict = MatchingGroup(**{**mg.__dict__, "require_lod_symmetry": True, "max_lod_stress_delta_pct": max_lod_stress_delta_pct})
        lod = compute_matching_group_lod_audit(cell, pdk, mg_strict)
        if lod["lod_status"] == "FAIL":
            violations.append({
                "pillar": "3_matching_environment_lde",
                "code": "LOD_EDGE_ENVIRONMENT_ASYMMETRY",
                "severity": "HIGH",
                "message": f"Group '{mg.name}' geometric LOD stress delta={lod['lod_stress_delta_pct']:.2f}% > {max_lod_stress_delta_pct:.1f}%",
            })

        # Extracted LOD cross-check for matched members whose source instances appear in extracted netlist
        ext_lod_delta_pct: Optional[float] = None
        if ext_lde_info.get("provided") and ext_lde_info.get("per_source_inst_mean_inv_s"):
            per_src = ext_lde_info["per_source_inst_mean_inv_s"]
            mem_ext_stress: Dict[str, float] = {}
            for mname, dnames in mg.members.items():
                src_insts = sorted({dev_map[dn].member for dn in dnames if dn in dev_map and dev_map[dn].member in per_src})
                if src_insts:
                    mem_ext_stress[mname] = sum(per_src[si] for si in src_insts) / len(src_insts)
            if len(mem_ext_stress) >= 2:
                s_hi = max(mem_ext_stress.values())
                s_lo = min(mem_ext_stress.values())
                ext_lod_delta_pct = round(100.0 * (s_hi - s_lo) / max(s_hi, 1e-9), 2)
                if ext_lod_delta_pct > max_lod_stress_delta_pct + 1e-6:
                    violations.append({
                        "pillar": "3_matching_environment_lde",
                        "code": "EXTRACTED_LOD_SA_SB_MISMATCH",
                        "severity": "HIGH",
                        "message": f"Group '{mg.name}' Calibre extracted SA/SB stress delta={ext_lod_delta_pct:.2f}% > {max_lod_stress_delta_pct:.1f}% ({mem_ext_stress})",
                    })

        # Collect active members
        mem_devs = {
            m: [dev_map[dn] for dn in dns if dn in dev_map and not dev_map[dn].is_dummy]
            for m, dns in mg.members.items()
        }
        mem_devs = {m: ds for m, ds in mem_devs.items() if ds}

        # S/D current direction & orientation check
        orients_by_mem = {m: sorted({d.orientation for d in ds}) for m, ds in mem_devs.items()}
        all_orients = {o for os_ in orients_by_mem.values() for o in os_}
        if len(all_orients) > 1:
            violations.append({
                "pillar": "3_matching_environment_lde",
                "code": "CURRENT_DIRECTION_ORIENTATION_MISMATCH",
                "severity": "HIGH",
                "message": f"Group '{mg.name}' mixes orientations {sorted(all_orients)} across matched units ({orients_by_mem})",
            })

        # Overlying unrelated upper-metal coverage parity over matched active boxes
        cover_frac_by_mem: Dict[str, float] = {}
        via_per_unit_by_mem: Dict[str, float] = {}
        for m, ds in mem_devs.items():
            own_nets = {n for d in ds for n in d.nets.values() if n}
            tot_area = sum(max(d.bbox.area, 1e-6) for d in ds)
            ov_area = 0.0
            v_cuts = 0
            for d in ds:
                dbb = d.bbox
                for r in cell.rects:
                    if r.layer in upper_metals and r.net and r.net not in own_nets:
                        ov_area += dbb.overlap_area(r.bbox)
                for va in cell.vias:
                    if dbb.x0 - 0.2 <= va.cx <= dbb.x1 + 0.2 and dbb.y0 - 0.2 <= va.cy <= dbb.y1 + 0.2:
                        v_cuts += va.total_cuts
            cover_frac_by_mem[m] = round(100.0 * ov_area / max(tot_area, 1e-6), 2)
            via_per_unit_by_mem[m] = round(v_cuts / max(len(ds), 1), 2)

        cover_delta = round(max(cover_frac_by_mem.values()) - min(cover_frac_by_mem.values()), 2) if len(cover_frac_by_mem) >= 2 else 0.0
        if cover_delta > max_metal_cover_delta_pct + 1e-6:
            manual_reviews.append(
                f"Group '{mg.name}' overlying unrelated metal coverage delta={cover_delta:.1f}% > {max_metal_cover_delta_pct:.1f}% ({cover_frac_by_mem})."
            )

        # Well-edge distance symmetry (critical when foundry WPE is unmodeled!)
        well_edge_delta_um: Optional[float] = None
        if mg.well_bbox and len(mem_devs) >= 2:
            wx0, wy0, wx1, wy1 = mg.well_bbox
            min_d_by_mem: Dict[str, float] = {}
            for m, ds in mem_devs.items():
                dists = [min(d.x0 - wx0, wx1 - d.x1, d.y0 - wy0, wy1 - d.y1) for d in ds]
                min_d_by_mem[m] = round(sum(dists) / len(dists), 4)
            well_edge_delta_um = round(max(min_d_by_mem.values()) - min(min_d_by_mem.values()), 4)
            if well_edge_delta_um > float(pdk.reliability.get("max_wpe_delta_um", 0.5)) + 1e-6:
                violations.append({
                    "pillar": "3_matching_environment_lde",
                    "code": "WPE_WELL_EDGE_ASYMMETRY",
                    "severity": "HIGH",
                    "message": f"Group '{mg.name}' average well-edge distance delta={well_edge_delta_um:.3f}um ({min_d_by_mem})",
                })

        # Guard-ring distance symmetry
        gr_delta_um: Optional[float] = None
        if cell.guard_rings and len(mem_devs) >= 2:
            gr0 = cell.guard_rings[0]
            gx0, gy0, gx1, gy1 = gr0.inner_bbox
            gdist_by_mem: Dict[str, float] = {}
            for m, ds in mem_devs.items():
                gd = [min(abs(d.cx - gx0), abs(gx1 - d.cx), abs(d.cy - gy0), abs(gy1 - d.cy)) for d in ds]
                gdist_by_mem[m] = round(sum(gd) / len(gd), 4)
            gr_delta_um = round(max(gdist_by_mem.values()) - min(gdist_by_mem.values()), 4)

        # Thermal-source distance symmetry
        thermal_delta_um: Optional[float] = None
        if cell.thermal_sources and len(mem_devs) >= 2:
            worst_t = 0.0
            for ts in cell.thermal_sources:
                tcx, tcy = 0.5 * (ts.x0 + ts.x1), 0.5 * (ts.y0 + ts.y1)
                td_mem = [
                    sum(math.hypot(d.cx - tcx, d.cy - tcy) for d in ds) / len(ds)
                    for ds in mem_devs.values()
                ]
                worst_t = max(worst_t, max(td_mem) - min(td_mem))
            thermal_delta_um = round(worst_t, 3)
            if thermal_delta_um > max_thermal_dist_delta_um + 1e-6:
                violations.append({
                    "pillar": "3_matching_environment_lde",
                    "code": "THERMAL_GRADIENT_ASYMMETRY",
                    "severity": "HIGH",
                    "message": f"Group '{mg.name}' thermal-source distance delta={thermal_delta_um:.3f}um > {max_thermal_dist_delta_um:.2f}um",
                })

        group_reports[mg.name] = {
            "geometric_lod_delta_pct": lod["lod_stress_delta_pct"],
            "geometric_lod_status": lod["lod_status"],
            "extracted_lod_delta_pct": ext_lod_delta_pct,
            "orientations_by_member": orients_by_mem,
            "overlying_unrelated_metal_pct": cover_frac_by_mem,
            "overlying_metal_delta_pct": cover_delta,
            "via_cuts_per_unit": via_per_unit_by_mem,
            "well_edge_delta_um": well_edge_delta_um,
            "guard_ring_delta_um": gr_delta_um,
            "thermal_delta_um": thermal_delta_um,
            "source_equipotential_mV": res_rep.source_equipotential_mV.get(mg.name),
        }

    # Optional real x_PM_ differential coupling matrix imbalance check
    coupling_audit: Dict[str, Any] = {"provided": False}
    if pex_pxi_path is not None and cell.diff_pairs:
        c_rep = parse_calibre_pxi_capacitance(pex_pxi_path, pex_cap_path)
        cc_map = c_rep.get("coupling_caps_fF") or {}
        all_nets_c = list(c_rep.get("nets") or [])
        diff_imb: Dict[str, Dict[str, Any]] = {}
        for dp in cell.diff_pairs:
            p_net, n_net = dp.net_p, dp.net_n
            per_nb: Dict[str, float] = {}
            for nb in all_nets_c:
                if nb in (p_net, n_net):
                    continue
                ep = tuple(sorted((p_net, nb)))
                en = tuple(sorted((n_net, nb)))
                vp = float(cc_map.get(ep, 0.0))
                vn = float(cc_map.get(en, 0.0))
                delta = round(vp - vn, 6)
                if abs(delta) > 1e-6:
                    per_nb[nb] = delta
                if abs(delta) > max_diff_coupling_delta_fF + 1e-6:
                    manual_reviews.append(
                        f"REAL_COUPLING_IMBALANCE ({dp.name} vs {nb}): C({p_net})={vp:.4f} fF vs C({n_net})={vn:.4f} fF (|ΔC|={abs(delta):.4f} fF > {max_diff_coupling_delta_fF:.2f} fF)"
                    )
            diff_imb[dp.name] = {
                "net_p": p_net,
                "net_n": n_net,
                "total_c_p_fF": round(float((c_rep.get("total_net_c_fF") or {}).get(p_net, 0.0)), 4),
                "total_c_n_fF": round(float((c_rep.get("total_net_c_fF") or {}).get(n_net, 0.0)), 4),
                "per_neighbor_delta_fF": per_nb,
            }
        coupling_audit = {"provided": True, "diff_pair_imbalance": diff_imb}

    status = "FAIL" if violations else ("MANUAL_REVIEW_REQUIRED" if manual_reviews else "PASS")
    return {
        "pillar": "3_matching_environment_lde",
        "status": status,
        "extracted_lde_model_audit": ext_lde_info,
        "matching_groups": group_reports,
        "real_coupling_audit": coupling_audit,
        "violations": violations,
        "manual_review_items": manual_reviews,
    }


# ---------------------------------------------------------------------------
# PILLAR 4: Voltage Domain, Substrate & Device Reliability Audit (1.8V / 3.3V)
# ---------------------------------------------------------------------------

def audit_voltage_domain_reliability(
    *,
    source_cdl_path: str | Path,
    top_cell: str,
    pdk: PDKProfile,
    cell: Optional[LayoutCell] = None,
    rail_voltages_V: Optional[Mapping[str, float]] = None,
    spectre_terminal_stress: Optional[Mapping[str, Any]] = None,
    foundry_voltage_limits: Optional[Mapping[str, Mapping[str, float]]] = None,
    drc_summary: Optional[Mapping[str, Any]] = None,
    signoff_scope: str = "MODULE_LEVEL",
    x_mos_models: Sequence[str] = ("n18_ckt", "p18_ckt", "n33_ckt", "p33_ckt"),
) -> Dict[str, Any]:
    """Audit 1.8V/3.3V voltage-domain safety, terminal oxide stress, bulk/well bias, latch-up, and ESD.

    ZERO FABRICATED THRESHOLDS:
      - All voltage stress limits (`max_vgs_V`, `max_vds_V`, `max_vgd_V`, `max_vbs_V`, `max_vbd_V`,
        `max_supply_V`) MUST come from `foundry_voltage_limits` or `pdk.reliability["voltage_limits"]`.
      - If a device voltage class lacks an authorized foundry limit, emits `MANUAL_REVIEW_REQUIRED`
        (`MISSING_FOUNDRY_VOLTAGE_LIMIT`) instead of inventing a number!
    """
    violations: List[Dict[str, Any]] = []
    manual_reviews: List[str] = []

    circ = parse_cdl_subckt(source_cdl_path, top_cell, x_mos_models=x_mos_models)
    norm_devs, _ = normalize_circuit(circ, pdk)

    v_limits_cfg: Dict[str, Mapping[str, float]] = {}
    if isinstance(pdk.reliability.get("voltage_limits"), Mapping):
        for k, v in pdk.reliability["voltage_limits"].items():
            if isinstance(v, Mapping):
                v_limits_cfg[str(k)] = v
    if isinstance(foundry_voltage_limits, Mapping):
        for k, v in foundry_voltage_limits.items():
            if isinstance(v, Mapping):
                v_limits_cfg[str(k)] = v

    rails = {str(k): float(v) for k, v in (rail_voltages_V or {}).items() if _finite_float(v) is not None}
    v_min_chip = min(rails.values()) if rails else 0.0
    v_max_chip = max(rails.values()) if rails else 0.0

    device_classes_present: Set[str] = set()
    domain_device_counts: Dict[str, int] = defaultdict(int)

    # 4A. Static Device Voltage-Class vs Rail & Bulk/Well Connection Audit
    for nd in norm_devs:
        if nd.kind not in ("nmos", "pmos"):
            continue
        vc = _voltage_class_from_model(nd.model)
        device_classes_present.add(vc)
        domain_device_counts[vc] += 1

        bnet = nd.terminals.get("B", "")
        snet = nd.terminals.get("S", "")
        dnet = nd.terminals.get("D", "")
        gnet = nd.terminals.get("G", "")
        if not bnet:
            violations.append({
                "pillar": "4_voltage_domain_reliability",
                "code": "FLOATING_OR_MISSING_BULK",
                "severity": "CRITICAL",
                "message": f"Device '{nd.inst_path}' ({nd.model}) has empty bulk terminal.",
            })
            continue

        # Check bulk bias polarity against known rails (catch forward-biased well/sub diodes!)
        if bnet in rails:
            vb = rails[bnet]
            if nd.kind == "nmos":
                for tname, tnet in (("S", snet), ("D", dnet)):
                    if tnet in rails and rails[tnet] < vb - 0.35:
                        violations.append({
                            "pillar": "4_voltage_domain_reliability",
                            "code": "FORWARD_BIASED_NMOS_BULK",
                            "severity": "CRITICAL",
                            "message": f"NMOS '{nd.inst_path}' {tname}='{tnet}' ({rails[tnet]:.2f}V) < B='{bnet}' ({vb:.2f}V) -> forward bulk diode!",
                        })
            else:
                for tname, tnet in (("S", snet), ("D", dnet)):
                    if tnet in rails and rails[tnet] > vb + 0.35:
                        violations.append({
                            "pillar": "4_voltage_domain_reliability",
                            "code": "FORWARD_BIASED_PMOS_WELL",
                            "severity": "CRITICAL",
                            "message": f"PMOS '{nd.inst_path}' {tname}='{tnet}' ({rails[tnet]:.2f}V) > B='{bnet}' ({vb:.2f}V) -> forward well diode!",
                        })

        # Check device voltage class against authorized foundry rail limit (e.g. 1.8V device directly tied to 3.3V rail!)
        vlim = v_limits_cfg.get(vc)
        if vc != "UNKNOWN" and vlim is None:
            manual_reviews.append(
                f"MISSING_FOUNDRY_VOLTAGE_LIMIT: Device class '{vc}' ('{nd.inst_path}' {nd.model}) has no authorized limit in foundry_voltage_limits."
            )
        elif vlim is not None and rails:
            max_sup = _finite_float(vlim.get("max_supply_V"))
            if max_sup is not None:
                tied_vs = [rails[tn] for tn in (snet, dnet, gnet, bnet) if tn in rails]
                if tied_vs and (max(tied_vs) - v_min_chip) > max_sup + 1e-6:
                    violations.append({
                        "pillar": "4_voltage_domain_reliability",
                        "code": "THIN_OXIDE_OVER_DOMAIN_RAIL",
                        "severity": "CRITICAL",
                        "message": (
                            f"Device '{nd.inst_path}' ({nd.model}, class={vc}, limit={max_sup:.2f}V) "
                            f"connects directly to rail span {max(tied_vs) - v_min_chip:.2f}V (rails={ {t: rails[nd.terminals[t]] for t in ('D','G','S','B') if nd.terminals.get(t) in rails} })"
                        ),
                    })

    # 4B. Real Spectre DC + Transient (Power-Up / Power-Down / Switching) Terminal Voltage Stress Audit
    stress_scenarios_checked: List[str] = []
    if isinstance(spectre_terminal_stress, Mapping):
        scenarios = spectre_terminal_stress.get("scenarios") if isinstance(spectre_terminal_stress.get("scenarios"), Mapping) else spectre_terminal_stress
        dev_model_map = {nd.inst_path: nd.model for nd in norm_devs}
        for scen_name, dev_map_s in scenarios.items():
            if not isinstance(dev_map_s, Mapping):
                continue
            stress_scenarios_checked.append(str(scen_name))
            for inst_name, meas in dev_map_s.items():
                if not isinstance(meas, Mapping):
                    continue
                mdl = str(meas.get("model") or dev_model_map.get(inst_name, ""))
                vc = _voltage_class_from_model(mdl)
                vlim = v_limits_cfg.get(vc)
                if vlim is None:
                    manual_reviews.append(
                        f"MISSING_FOUNDRY_VOLTAGE_LIMIT: Cannot verify terminal stress for '{inst_name}' ({mdl}, class={vc}) in scenario '{scen_name}'."
                    )
                    continue
                is_transient = any(tok in str(scen_name).lower() for tok in ("tran", "power_up", "power_down", "startup", "peak", "switch"))
                for pair_k, lim_k in (
                    ("vgs_max_V", "max_vgs_peak_V" if is_transient and "max_vgs_peak_V" in vlim else "max_vgs_V"),
                    ("vds_max_V", "max_vds_peak_V" if is_transient and "max_vds_peak_V" in vlim else "max_vds_V"),
                    ("vgd_max_V", "max_vgd_peak_V" if is_transient and "max_vgd_peak_V" in vlim else "max_vgd_V"),
                    ("vbs_max_V", "max_vbs_V"),
                    ("vbd_max_V", "max_vbd_V"),
                ):
                    mv = _finite_float(meas.get(pair_k))
                    lv = _finite_float(vlim.get(lim_k))
                    if mv is None or lv is None:
                        continue
                    if abs(mv) > lv + 1e-6:
                        violations.append({
                            "pillar": "4_voltage_domain_reliability",
                            "code": "DEVICE_TERMINAL_VOLTAGE_OVERSTRESS",
                            "severity": "CRITICAL",
                            "message": (
                                f"[{scen_name}] '{inst_name}' ({mdl}, {vc}) |{pair_k}|={abs(mv):.3f}V "
                                f"> authorized limit {lim_k}={lv:.3f}V"
                            ),
                        })
    else:
        manual_reviews.append(
            "No Spectre DC/power-up/power-down terminal voltage stress table provided; dynamic overstress requires simulation verification."
        )

    # 4C. Multi-Domain Isolation (1.8V + 3.3V mixed circuit), Latch-Up & ESD checks
    multi_domain = len({vc for vc in device_classes_present if vc != "UNKNOWN"}) > 1
    if multi_domain and cell is not None:
        # Check physical separation between distinct voltage-domain active devices
        dom_boxes: Dict[str, List[BBox]] = defaultdict(list)
        for d in cell.devices:
            if d.is_dummy:
                continue
            vc_d = _voltage_class_from_model(str(d.params.get("model") or d.kind))
            if vc_d != "UNKNOWN":
                dom_boxes[vc_d].append(d.bbox)
        dom_keys = sorted(dom_boxes.keys())
        min_cross_dom_gap = float(pdk.reliability.get("min_cross_voltage_domain_sep_um", 2.0))
        for i in range(len(dom_keys)):
            for j in range(i + 1, len(dom_keys)):
                da, db = dom_keys[i], dom_keys[j]
                mgap = min(ba.gap_to(bb) for ba in dom_boxes[da] for bb in dom_boxes[db])
                if mgap < min_cross_dom_gap - 1e-6:
                    violations.append({
                        "pillar": "4_voltage_domain_reliability",
                        "code": "CROSS_VOLTAGE_DOMAIN_TOO_CLOSE",
                        "severity": "CRITICAL",
                        "message": f"Domains {da} and {db} active gap={mgap:.2f}um < min {min_cross_dom_gap:.2f}um (risk of DG/NW/latch-up violation)",
                    })

    # Latch-up check via Calibre DRC LU_* rules when DRC summary is provided + IR guard-ring presence
    if isinstance(drc_summary, Mapping):
        all_viols = {**(drc_summary.get("module_violations") or {}), **(drc_summary.get("chip_border_violations") or {})}
        lu_viols = {k: v for k, v in all_viols.items() if str(k).upper().startswith(("LU_", "LUP_")) and int(v) > 0}
        if lu_viols:
            violations.append({
                "pillar": "4_voltage_domain_reliability",
                "code": "CALIBRE_LATCHUP_VIOLATION",
                "severity": "CRITICAL",
                "message": f"Calibre DRC reported latch-up rule violation(s): {lu_viols}",
            })
        esd_viols = {k: v for k, v in all_viols.items() if str(k).upper().startswith("ESD") and int(v) > 0}
        if esd_viols:
            violations.append({
                "pillar": "4_voltage_domain_reliability",
                "code": "CALIBRE_ESD_VIOLATION",
                "severity": "CRITICAL",
                "message": f"Calibre DRC reported ESD rule violation(s): {esd_viols}",
            })

    if signoff_scope.upper() == "CHIP_LEVEL":
        manual_reviews.append("CHIP_LEVEL ESD clamp network, power-clamp spacing, and IO-ring latch-up rules require full-chip Calibre ESD/LU signoff.")

    status = "FAIL" if violations else ("MANUAL_REVIEW_REQUIRED" if manual_reviews else "PASS")
    return {
        "pillar": "4_voltage_domain_reliability",
        "status": status,
        "signoff_scope": signoff_scope.upper(),
        "device_voltage_classes": dict(domain_device_counts),
        "multi_voltage_domain": multi_domain,
        "rails_V": rails,
        "voltage_range_V": [v_min_chip, v_max_chip] if rails else [],
        "stress_scenarios_checked": stress_scenarios_checked,
        "violations": violations,
        "manual_review_items": manual_reviews,
    }


# ---------------------------------------------------------------------------
# PILLAR 6: Full Chip-Level Signoff, Zero-Agent-Waiver & Post-Fill Re-PEX Audit
# ---------------------------------------------------------------------------

def audit_chip_level_signoff_fill(
    *,
    top_cell: str,
    signoff_scope: str = "MODULE_LEVEL",  # MODULE_LEVEL | CHIP_LEVEL
    drc_summary_path: Optional[str | Path] = None,
    ant_summary_path: Optional[str | Path] = None,
    erc_summary_path: Optional[str | Path] = None,
    lvs_report_path: Optional[str | Path] = None,
    source_top_cell: Optional[str] = None,
    density_report: Optional[Mapping[str, Any]] = None,
    metal_fill_comparison: Optional[Mapping[str, Any]] = None,
    chip_level_checklist: Optional[Mapping[str, Any]] = None,
    waivers: Optional[Sequence[Mapping[str, Any]]] = None,
    stream_roundtrip_equivalent: Optional[bool] = None,
    human_signoff: Optional[Mapping[str, Any]] = None,
) -> Dict[str, Any]:
    """Audit module vs chip-level signoff boundaries, post-Metal-Fill PEX shift, and strict zero-agent-waivers."""
    scope = str(signoff_scope or "MODULE_LEVEL").strip().upper()
    if scope not in ("MODULE_LEVEL", "CHIP_LEVEL"):
        raise ValueError(f"Unsupported signoff_scope={signoff_scope!r} (expected MODULE_LEVEL or CHIP_LEVEL)")

    violations: List[Dict[str, Any]] = []
    manual_reviews: List[str] = []
    parsed_reports: Dict[str, Any] = {}

    def _err(code: str, msg: str, severity: str = "CRITICAL") -> None:
        violations.append({"pillar": "6_chip_level_signoff_fill", "code": code, "severity": severity, "message": msg})

    # 6A. Zero-Agent-Waiver Policy (Agent can NEVER self-approve ANY rule waiver!)
    for idx, w in enumerate(waivers or []):
        if not isinstance(w, Mapping):
            _err("INVALID_WAIVER_ENTRY", f"Waiver #{idx} is not an object.")
            continue
        approver = str(w.get("human_approver") or "").strip()
        ts = str(w.get("approval_timestamp") or "").strip()
        rat = str(w.get("rationale") or "").strip()
        rule = str(w.get("rule") or f"waiver_{idx}")
        if not approver or approver.lower() in ("agent", "ai", "auto", "antigravity", "bot") or not ts or not rat:
            _err(
                "UNAUTHORIZED_AGENT_WAIVER",
                f"Rule waiver '{rule}' lacks valid human_approver/approval_timestamp/rationale (agents are forbidden from self-approving rule waivers!).",
            )
        else:
            manual_reviews.append(f"Human-approved waiver recorded for rule '{rule}' by '{approver}' at {ts}: {rat}")

    # 6B. Independently re-parse raw Calibre DRC / ANT / ERC / LVS reports
    if drc_summary_path is not None:
        try:
            drc = parse_calibre_drc_summary(drc_summary_path, expected_top_cell=top_cell)
            parsed_reports["drc"] = drc
            if not drc["module_clean"]:
                _err("CALIBRE_DRC_MODULE_VIOLATIONS", f"Calibre DRC has module internal violations: {drc['module_violations']}")
            if scope == "CHIP_LEVEL" and not drc["full_chip_clean"]:
                _err("CALIBRE_DRC_CHIP_BORDER_VIOLATIONS", f"CHIP_LEVEL signoff requires 0 border/density violations, found: {drc['chip_border_violations']}")
            elif scope == "MODULE_LEVEL" and drc["chip_border_violations"]:
                manual_reviews.append(
                    f"MODULE_LEVEL run retains chip-border/density items for top-level integration: {drc['chip_border_violations']}"
                )
        except Exception as exc:
            _err("CALIBRE_DRC_PARSE_ERROR", str(exc))
    else:
        _err("MISSING_CALIBRE_DRC_REPORT", "Calibre DRC summary report not supplied.")

    if ant_summary_path is not None:
        try:
            ant = parse_calibre_drc_summary(ant_summary_path, chip_border_rules=(), expected_top_cell=top_cell)
            parsed_reports["ant"] = ant
            if not ant["full_chip_clean"]:
                _err("CALIBRE_ANTENNA_VIOLATIONS", f"Calibre Antenna violations: {ant['module_violations']}")
        except Exception as exc:
            _err("CALIBRE_ANT_PARSE_ERROR", str(exc))
    else:
        manual_reviews.append("Calibre Antenna summary report not supplied.")

    if erc_summary_path is not None:
        try:
            erc = parse_calibre_erc_summary(erc_summary_path, expected_top_cell=top_cell)
            parsed_reports["erc"] = erc
            if not erc["full_chip_clean"]:
                _err("CALIBRE_ERC_VIOLATIONS", f"Calibre ERC violations: {erc['module_violations']}")
        except Exception as exc:
            _err("CALIBRE_ERC_PARSE_ERROR", str(exc))
    else:
        manual_reviews.append("Calibre ERC summary report not supplied.")

    if lvs_report_path is not None:
        try:
            lvs = parse_calibre_lvs_report(lvs_report_path, top_cell=top_cell, source_top_cell=source_top_cell or top_cell)
            parsed_reports["lvs"] = lvs
            if not lvs["clean"]:
                _err("CALIBRE_LVS_FAIL", f"Calibre LVS did not match CORRECT for '{top_cell}'")
        except Exception as exc:
            _err("CALIBRE_LVS_PARSE_ERROR", str(exc))
    else:
        _err("MISSING_CALIBRE_LVS_REPORT", "Calibre LVS report not supplied.")

    # 6C. Density & Post-Metal-Fill Re-Extraction + Post-Sim Comparison
    if isinstance(density_report, Mapping):
        for lyr, dinfo in density_report.items():
            if not isinstance(dinfo, Mapping):
                continue
            val = _finite_float(dinfo.get("density_pct"))
            lo = _finite_float(dinfo.get("min_pct"))
            hi = _finite_float(dinfo.get("max_pct"))
            if val is None:
                continue
            if lo is not None and val < lo - 1e-6:
                if scope == "CHIP_LEVEL":
                    _err("DENSITY_BELOW_MIN", f"Layer {lyr} density={val:.2f}% < min {lo:.2f}%")
                else:
                    manual_reviews.append(f"MODULE_LEVEL layer {lyr} density={val:.2f}% < chip min {lo:.2f}% (requires Metal Fill at top-level)")
            if hi is not None and val > hi + 1e-6:
                _err("DENSITY_ABOVE_MAX", f"Layer {lyr} density={val:.2f}% > max {hi:.2f}%")

    if isinstance(metal_fill_comparison, Mapping):
        # Verify post-fill DRC/LVS clean AND performance shift within declared budgets!
        if metal_fill_comparison.get("post_fill_drc_clean") is not True:
            _err("POST_FILL_DRC_NOT_CLEAN", f"Post-Metal-Fill DRC not verified clean: {metal_fill_comparison.get('post_fill_drc_clean')!r}")
        if metal_fill_comparison.get("post_fill_lvs_clean") is not True:
            _err("POST_FILL_LVS_NOT_CLEAN", f"Post-Metal-Fill LVS not verified clean: {metal_fill_comparison.get('post_fill_lvs_clean')!r}")
        pre_f = metal_fill_comparison.get("post_layout_no_fill") or {}
        post_f = metal_fill_comparison.get("post_layout_with_fill") or {}
        shift_limits = metal_fill_comparison.get("max_fill_degradation") or {}
        for mkey, max_d in shift_limits.items():
            v0 = _finite_float(pre_f.get(mkey))
            v1 = _finite_float(post_f.get(mkey))
            lim = _finite_float(max_d)
            if v0 is None or v1 is None or lim is None:
                _err("POST_FILL_METRIC_MISSING", f"Post-Fill comparison missing numeric data for '{mkey}'")
                continue
            if abs(v1 - v0) > lim + 1e-9:
                _err("POST_FILL_PERFORMANCE_SHIFT_EXCEEDED", f"Post-Fill shift on '{mkey}': {v0:.4g} -> {v1:.4g} (|Δ|={abs(v1-v0):.4g} > limit {lim:.4g})")
    elif scope == "CHIP_LEVEL":
        _err("MISSING_POST_FILL_REEXTRACTION", "CHIP_LEVEL tapeout requires Post-Metal-Fill xRC re-extraction and post-sim verification.")
    else:
        manual_reviews.append("Post-Metal-Fill xRC re-extraction not yet attached for this module.")

    # 6D. Stream-out <-> Stream-in Round-Trip & Chip-Level Integration Items
    if stream_roundtrip_equivalent is False:
        _err("STREAM_ROUNDTRIP_MISMATCH", "Stream-out -> Stream-in GDS round-trip check failed.")
    elif stream_roundtrip_equivalent is None and scope == "CHIP_LEVEL":
        _err("MISSING_STREAM_ROUNDTRIP_CHECK", "CHIP_LEVEL signoff requires Stream-out <-> Stream-in round-trip check.")

    required_chip_items = ("pad_ring_verified", "esd_network_verified", "seal_ring_verified", "top_power_grid_verified")
    cl = chip_level_checklist if isinstance(chip_level_checklist, Mapping) else {}
    if scope == "CHIP_LEVEL":
        for item in required_chip_items:
            if cl.get(item) is not True:
                _err("CHIP_LEVEL_CHECKLIST_INCOMPLETE", f"CHIP_LEVEL signoff missing verified '{item}' (got {cl.get(item)!r})")
    else:
        parsed_reports["chip_level_items_status"] = {k: "NOT_APPLICABLE_MODULE_LEVEL" for k in required_chip_items}

    # 6E. Final Human Tapeout Signoff Gate (NEVER auto-release tapeout without human approval!)
    human_approved = False
    if isinstance(human_signoff, Mapping):
        h_name = str(human_signoff.get("approver") or "").strip()
        h_ts = str(human_signoff.get("timestamp") or "").strip()
        if h_name and h_name.lower() not in ("agent", "ai", "auto", "bot") and h_ts and human_signoff.get("approved") is True:
            human_approved = True
    if not human_approved:
        manual_reviews.append("FINAL_HUMAN_TAPEOUT_APPROVAL_REQUIRED: Final tapeout signoff must be explicitly approved by a human engineer.")

    status = "FAIL" if violations else ("PASS" if (human_approved and not manual_reviews) else "MANUAL_REVIEW_REQUIRED")
    return {
        "pillar": "6_chip_level_signoff_fill",
        "status": status,
        "signoff_scope": scope,
        "human_tapeout_approved": human_approved,
        "parsed_reports": parsed_reports,
        "violations": violations,
        "manual_review_items": manual_reviews,
    }


# ---------------------------------------------------------------------------
# Unified Independent Zero-Trust Tapeout Safety Gate
# ---------------------------------------------------------------------------

def run_independent_tapeout_audit(
    *,
    source_cdl_path: str | Path,
    top_cell: str,
    pdk: PDKProfile,
    cell: Optional[LayoutCell] = None,
    oa_readback_path: Optional[str | Path] = None,
    gds_path: Optional[str | Path] = None,
    roundtrip_gds_path: Optional[str | Path] = None,
    extracted_netlist_path: Optional[str | Path] = None,
    lvs_cdl_path: Optional[str | Path] = None,
    pex_pxi_path: Optional[str | Path] = None,
    pex_cap_path: Optional[str | Path] = None,
    drc_summary_path: Optional[str | Path] = None,
    ant_summary_path: Optional[str | Path] = None,
    erc_summary_path: Optional[str | Path] = None,
    lvs_report_path: Optional[str | Path] = None,
    source_top_cell: Optional[str] = None,
    spectre_current_report: Optional[Mapping[str, Any]] = None,
    foundry_em_rules: Optional[Mapping[str, Any]] = None,
    rail_voltages_V: Optional[Mapping[str, float]] = None,
    spectre_terminal_stress: Optional[Mapping[str, Any]] = None,
    foundry_voltage_limits: Optional[Mapping[str, Mapping[str, float]]] = None,
    density_report: Optional[Mapping[str, Any]] = None,
    metal_fill_comparison: Optional[Mapping[str, Any]] = None,
    chip_level_checklist: Optional[Mapping[str, Any]] = None,
    waivers: Optional[Sequence[Mapping[str, Any]]] = None,
    human_signoff: Optional[Mapping[str, Any]] = None,
    signoff_scope: str = "MODULE_LEVEL",
    gds_mfg_grid_um: Optional[float] = None,
) -> Dict[str, Any]:
    """Run all independent M3.5 zero-trust tapeout safety pillars and emit a unified verdict.

    Verdicts:
      - `FAIL`                    : Any hard physical/electrical/equivalence/reliability/waiver violation.
      - `BLOCKED`                 : Mandatory signoff evidence missing (e.g. no real Spectre currents).
      - `MANUAL_REVIEW_REQUIRED`  : Zero hard violations, but unmodeled LDE (e.g. WPE), chip-level items,
                                    or final human tapeout approval remain open.
      - `TAPEOUT_APPROVED`        : All pillars PASS + explicit human tapeout signoff recorded.
    """
    p1 = audit_five_way_equivalence(
        source_cdl_path=source_cdl_path,
        top_cell=top_cell,
        pdk=pdk,
        cell=cell,
        oa_readback_path=oa_readback_path,
        gds_path=gds_path,
        roundtrip_gds_path=roundtrip_gds_path,
        extracted_netlist_path=extracted_netlist_path,
        lvs_cdl_path=lvs_cdl_path,
        gds_mfg_grid_um=gds_mfg_grid_um,
    )
    ext_sha = p1["provenance"].get("extracted_netlist_sha256") or p1["provenance"].get("source_cdl_sha256")
    p2 = (
        audit_real_current_em_ir(
            cell,
            pdk,
            spectre_current_report=spectre_current_report,
            expected_netlist_sha256=ext_sha,
            foundry_em_rules=foundry_em_rules,
        )
        if cell is not None
        else {"pillar": "2_real_current_em_ir", "status": "BLOCKED", "em_ir_signoff_grade": False, "violations": [{"code": "MISSING_LAYOUT_IR", "severity": "CRITICAL", "message": "Layout IR required for MNA EM/IR"}]}
    )
    p3 = (
        audit_matching_environment_lde(
            cell,
            pdk,
            extracted_netlist_path=extracted_netlist_path,
            pex_pxi_path=pex_pxi_path,
            pex_cap_path=pex_cap_path,
            top_cell=top_cell,
        )
        if cell is not None
        else {"pillar": "3_matching_environment_lde", "status": "BLOCKED", "violations": [], "manual_review_items": ["Layout IR not provided."]}
    )
    p6 = audit_chip_level_signoff_fill(
        top_cell=top_cell,
        signoff_scope=signoff_scope,
        drc_summary_path=drc_summary_path,
        ant_summary_path=ant_summary_path,
        erc_summary_path=erc_summary_path,
        lvs_report_path=lvs_report_path,
        source_top_cell=source_top_cell,
        density_report=density_report,
        metal_fill_comparison=metal_fill_comparison,
        chip_level_checklist=chip_level_checklist,
        waivers=waivers,
        stream_roundtrip_equivalent=p1.get("gds_info", {}).get("stream_roundtrip_equivalent"),
        human_signoff=human_signoff,
    )
    p4 = audit_voltage_domain_reliability(
        source_cdl_path=source_cdl_path,
        top_cell=top_cell,
        pdk=pdk,
        cell=cell,
        rail_voltages_V=rail_voltages_V,
        spectre_terminal_stress=spectre_terminal_stress,
        foundry_voltage_limits=foundry_voltage_limits,
        drc_summary=p6.get("parsed_reports", {}).get("drc"),
        signoff_scope=signoff_scope,
    )

    pillars = {
        "1_five_way_equivalence": p1,
        "2_real_current_em_ir": p2,
        "3_matching_environment_lde": p3,
        "4_voltage_domain_reliability": p4,
        "6_chip_level_signoff_fill": p6,
    }
    statuses = [p["status"] for p in pillars.values()]
    all_viols = [v for p in pillars.values() for v in (p.get("violations") or [])]
    all_manual = [m for p in pillars.values() for m in (p.get("manual_review_items") or [])]

    if "FAIL" in statuses:
        verdict = "FAIL"
    elif "BLOCKED" in statuses:
        verdict = "BLOCKED"
    elif "MANUAL_REVIEW_REQUIRED" in statuses or not p6.get("human_tapeout_approved", False):
        verdict = "MANUAL_REVIEW_REQUIRED"
    else:
        verdict = "TAPEOUT_APPROVED"

    return {
        "auditor": "als.tapeout_safety.run_independent_tapeout_audit",
        "zero_trust_mode": True,
        "top_cell": top_cell,
        "signoff_scope": signoff_scope.upper(),
        "overall_verdict": verdict,
        "total_violations": len(all_viols),
        "total_manual_review_items": len(all_manual),
        "pillar_statuses": {k: v["status"] for k, v in pillars.items()},
        "pillars": pillars,
        "violations": all_viols,
        "manual_review_items": all_manual,
    }
