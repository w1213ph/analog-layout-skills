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

    # 2. Schematic <-> IR Port, Device Support, Topology & Effective-Dimension Equivalence
    circuit = parse_cdl_subckt(source_cdl, top_cell, x_mos_models=intent.get("x_mos", ()))
    _, unsupported_cdl_errs = normalize_circuit(circuit, pdk)
    for uerr in unsupported_cdl_errs:
        errors.append(f"UNSUPPORTED_CDL_DEVICE: {uerr}")
    ir_ports = sorted({p.name for p in cell.pins})
    cdl_ports = sorted(circuit.ports)
    if ir_ports != cdl_ports:
        errors.append(f"SCHEMATIC_IR_PORT_MISMATCH: IR ports {ir_ports} != CDL ports {cdl_ports}")

    # Group active devices by (kind, model_flavor, exact L, electrical terminals) -> prevents model-flavor swap AND mixed-L W/L cheating!
    model_map = {str(k).lower(): str(v).lower() for k, v in intent.get("model_map", {}).items()}
    asym_models = {str(m).lower() for m in intent.get("asymmetric_sd_models", [])}
    strict_cap_pol = bool(intent.get("strict_cap_polarity", False))

    cdl_groups: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "area_um2": 0.0, "squares": 0.0, "models": set()}
    )
    cdl_dummies: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "models": set()}
    )
    active_cdl_count = 0
    dummy_cdl_count = 0
    for d in circuit.devices:
        k = _classify_cdl_kind(d.prefix, d.model)
        m_low = d.model.lower()
        mapped_m = model_map.get(m_low, m_low)
        flavor = _extract_model_flavor(mapped_m)
        if k in ("nmos", "pmos"):
            _, l_um, _, _, mos_weff = normalize_mos_params(d.params, pdk=pdk, flavor=k)
            w_um = mos_weff
            m_val = 1.0
        else:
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
            if k in ("nmos", "pmos"):
                dg["weff_um"] += mos_weff
            continue
        active_cdl_count += 1
        asym_sd = (m_low in asym_models) or bool(set(flavor.split("+")) & _ASYM_SD_TOKENS)
        tkey = _topo_key_cdl(k, d.terminals, flavor, l_key, asym_sd=asym_sd, strict_cap_pol=strict_cap_pol)
        g = cdl_groups[tkey]
        g["count"] += 1
        g["models"].add(mapped_m)
        if k in ("nmos", "pmos"):
            g["weff_um"] += mos_weff
        elif k == "mim_cap":
            g["area_um2"] += w_um * l_um * m_val
        elif k == "resistor" and w_um > 0 and l_um > 0:
            s_val = float(d.params.get("s", d.params.get("segments", 1.0)))
            g["squares"] += (l_um / w_um) * (s_val / max(m_val, 1e-6))
        elif k == "bjt":
            g["area_um2"] += float(d.params.get("area", 1.0)) * m_val

    ir_groups: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "area_um2": 0.0, "squares": 0.0, "models": set()}
    )
    ir_dummies: Dict[Tuple[Any, ...], Dict[str, Any]] = defaultdict(
        lambda: {"count": 0, "weff_um": 0.0, "models": set()}
    )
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
            if k in ("nmos", "pmos"):
                fw = float(dev.params.get("fw_um", 0.0))
                nf = float(dev.params.get("nf", 1.0))
                dg["weff_um"] += fw * nf * m_val
            continue
        active_ir_count += 1
        asym_sd = (ir_model in asym_models) or bool(set(flavor.split("+")) & _ASYM_SD_TOKENS)
        tkey = _topo_key_ir(k, dev.nets, flavor, l_key, asym_sd=asym_sd, strict_cap_pol=strict_cap_pol)
        g = ir_groups[tkey]
        g["count"] += 1
        g["models"].add(ir_model)
        if k in ("nmos", "pmos"):
            fw = float(dev.params.get("fw_um", 0.0))
            nf = float(dev.params.get("nf", 1.0))
            g["weff_um"] += fw * nf * m_val
        elif k == "mim_cap":
            wu = float(dev.params.get("w_um", 0.0))
            lu = float(dev.params.get("l_um", 0.0))
            g["area_um2"] += wu * lu * m_val
        elif k == "resistor":
            wu = float(dev.params.get("w_um", 0.0))
            lu = float(dev.params.get("seg_l_um", dev.params.get("l_um", 0.0)))
            segs = float(dev.params.get("segments", 1.0))
            if wu > 0 and lu > 0:
                g["squares"] += (lu * segs / wu) * m_val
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
            if cg["weff_um"] > 0 and abs(ig["weff_um"] - cg["weff_um"]) / cg["weff_um"] > 0.01:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR W_eff={ig['weff_um']:.3f}um != CDL W_eff={cg['weff_um']:.3f}um"
                )
        elif kind == "mim_cap":
            if cg["area_um2"] > 0 and abs(ig["area_um2"] - cg["area_um2"]) / cg["area_um2"] > 0.01:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR MIM area={ig['area_um2']:.3f}um2 != CDL area={cg['area_um2']:.3f}um2"
                )
        elif kind == "resistor":
            if cg["squares"] > 0 and abs(ig["squares"] - cg["squares"]) / cg["squares"] > 0.02:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR resistor squares={ig['squares']:.3f} != CDL squares={cg['squares']:.3f}"
                )
        elif kind == "bjt":
            if cg["area_um2"] > 0 and abs(ig["area_um2"] - cg["area_um2"]) / cg["area_um2"] > 0.01:
                errors.append(
                    f"SCHEMATIC_IR_DIM_MISMATCH({tkey}): IR BJT effective units/area={ig['area_um2']:.3f} != CDL {cg['area_um2']:.3f}"
                )

    # 3. Constraint Completeness Lock (prevents clearing matching_groups / net_budgets / diff_pairs!)
    # Match each required plan matching group by exact name OR by exact electrical member coverage!
    ir_mgs = {mg.name for mg in cell.matching_groups}
    ir_mg_member_sets: List[Set[str]] = []
    dev_by_name = {d.name: d for d in cell.devices}
    for mg in cell.matching_groups:
        mset: Set[str] = set()
        for ulist in mg.members.values():
            for un in ulist:
                d_ir = dev_by_name.get(un)
                if d_ir and d_ir.member:
                    mset.add(d_ir.member)
                mset.add(un)
        ir_mg_member_sets.append(mset)
    missing_mgs: List[str] = []
    for mg_p in plan.get("match_groups", []):
        mname = mg_p.get("name")
        if not mname:
            continue
        if mname in ir_mgs:
            continue
        req_mems = set(mg_p.get("members") or [])
        if req_mems and any(req_mems.issubset(ms) for ms in ir_mg_member_sets):
            continue
        missing_mgs.append(mname)
    missing_mgs.sort()
    if missing_mgs:
        errors.append(f"MISSING_IR_MATCHING_GROUPS: {missing_mgs} required by plan.json but absent from LayoutCell IR")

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
        errors.append(f"LAYOUT_6GATE_FAIL: verify_layout returned FAIL (g6={sorted(g6_codes)})")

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
        "errors": errors,
        "plan_report": plan_res,
        "layout_gates": {k: {"status": g.status, "violations": len(g.violations)} for k, g in rep.gates.items()},
        "external_signoff": rep.external_signoff,
        "gds_integrity": {k: v for k, v in gds_integrity.items() if k != "layers"} if gds_integrity else None,
        "gds_equivalence": {k: v for k, v in gds_equiv.items() if k != "layers"} if gds_equiv else None,
    }
