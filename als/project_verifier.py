"""Unified Engineering-Mode End-to-End Project Verifier (CDL <-> Intent <-> Plan <-> Layout IR <-> GDS).

Closes the "empty constraint = 100/100 PASS" loophole by binding the authoritative CDL schematic,
read-only project intent, pre-layout plan, LayoutCell IR, and binary GDSII together in one command:
1. Plan Gate (P0-P3): verifies `plan.json` against `source.cdl` + `intent.json`.
2. Schematic <-> IR Equivalence: checks top-level ports and active device-type counts & total widths/units.
3. Constraint Completeness: ensures EVERY required matching group and budgeted net from `plan.json`/`intent.json`
   is actually populated (and NOT weakened or cleared!) inside `LayoutCell` IR before running 6-Gate verification.
4. Full 6-Gate + 3-Tier Verification (`require_constraints=True`) + GDS binary/off-grid check.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List, Optional

from .gds_diff import diff_gds_files
from .ir import LayoutCell
from .pdk import load_pdk
from .plan_checker import parse_cdl_subckt, verify_plan_against_cdl
from .verifier import verify_layout


def _classify_cdl_kind(prefix: str, model: str) -> str:
    m = model.lower()
    if prefix == "M":
        return "pmos" if m.startswith("p") else "nmos"
    if prefix == "C" or "mim" in m or "cap" in m:
        return "mim_cap"
    if prefix == "R" or "res" in m or m.startswith("rpp") or m.startswith("rnp"):
        return "resistor"
    return prefix.lower()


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
) -> Dict[str, Any]:
    """Run unified end-to-end verification across CDL, Intent, Plan, Layout IR, and GDS."""
    if mode not in ("engineering", "precheck"):
        raise ValueError(f"Unsupported mode '{mode}' (expected 'engineering' or 'precheck')")

    plan = json.loads(Path(plan_path).read_text(encoding="utf-8-sig"))
    intent = json.loads(Path(intent_path).read_text(encoding="utf-8-sig")) if intent_path else {}
    pdk = load_pdk(pdk_path)
    cell = LayoutCell.load_json(layout_path)

    errors: List[str] = []

    # 1. Authoritative CDL <-> Plan Gate (P0-P3)
    plan_res = verify_plan_against_cdl(plan_path, source_cdl, top_cell, intent_path=intent_path)
    if plan_res["status"] != "PASS":
        errors.append(f"PLAN_GATE_BLOCKED: first_blocked_gate={plan_res['first_blocked_gate']}")

    # 2. Schematic <-> IR Port & Active Device Conservation
    circuit = parse_cdl_subckt(source_cdl, top_cell, x_mos_models=intent.get("x_mos", ()))
    ir_ports = sorted({p.name for p in cell.pins})
    cdl_ports = sorted(circuit.ports)
    if ir_ports != cdl_ports:
        errors.append(f"SCHEMATIC_IR_PORT_MISMATCH: IR ports {ir_ports} != CDL ports {cdl_ports}")

    # Count active devices & effective total multiplier/width per kind in CDL vs IR
    cdl_active_units: Dict[str, int] = {}
    cdl_active_insts: Dict[str, int] = {}
    for d in circuit.devices:
        # Skip explicitly shorted dummy devices in CDL (all terminals tied to same supply net)
        if len(set(d.terminals.values())) <= 1:
            continue
        k = _classify_cdl_kind(d.prefix, d.model)
        cdl_active_insts[k] = cdl_active_insts.get(k, 0) + 1
        cdl_active_units[k] = cdl_active_units.get(k, 0) + max(1, int(round(d.params.get("m", 1.0))))

    ir_active_insts: Dict[str, int] = {}
    ir_active_units: Dict[str, int] = {}
    for dev in cell.devices:
        if dev.is_dummy:
            continue
        k = dev.kind.replace("dummy_", "")
        if k == "res":
            k = "resistor"
        ir_active_insts[k] = ir_active_insts.get(k, 0) + 1
        ir_active_units[k] = ir_active_units.get(k, 0) + max(1, int(round(float(dev.params.get("m", 1)))))

    for k in sorted(set(cdl_active_insts.keys()) | set(ir_active_insts.keys())):
        ci, cu = cdl_active_insts.get(k, 0), cdl_active_units.get(k, 0)
        ii, iu = ir_active_insts.get(k, 0), ir_active_units.get(k, 0)
        # Allow unit-split representation in IR (e.g. m=2 in CDL placed as 2 unit instances in IR -> ii == cu),
        # or 1:1 instance match (ii == ci and iu == cu). Reject any non-conserving mismatch!
        if not ((ii == ci and iu == cu) or (iu == cu) or (ii == cu)):
            errors.append(
                f"SCHEMATIC_IR_DEVICE_MISMATCH({k}): IR has insts={ii}/units={iu}, CDL expects insts={ci}/units={cu}"
            )

    # 3. Constraint Completeness Lock (prevents clearing matching_groups / net_budgets / diff_pairs!)
    req_mgs = {mg["name"] for mg in plan.get("match_groups", []) if "name" in mg}
    ir_mgs = {mg.name for mg in cell.matching_groups}
    missing_mgs = sorted(req_mgs - ir_mgs)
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

    # 4. Full 6-Gate + 3-Tier Layout Verification
    ext_data = json.loads(Path(external_signoff_path).read_text(encoding="utf-8")) if external_signoff_path else None
    rev_data = json.loads(Path(review_signoff_path).read_text(encoding="utf-8")) if review_signoff_path else None
    rep = verify_layout(
        cell,
        pdk,
        visual_preview_path=str(preview_path or ""),
        gds_path=str(gds_path or ""),
        external_signoff_override=ext_data,
        visual_review_status="PASS" if (rev_data and "visual_review" in rev_data) else "NOT RUN",
        human_approval_status="PASS" if (rev_data and "human_approval" in rev_data) else "NOT RUN",
        review_signoff_evidence=rev_data,
        require_constraints=(mode == "engineering"),
    )
    if rep.verification_level == "FAIL":
        errors.append("LAYOUT_6GATE_FAIL: verify_layout returned FAIL")

    # 5. Binary GDS Grid & Self-Integrity Check (when GDS supplied)
    gds_check: Optional[Dict[str, Any]] = None
    if gds_path:
        gds_check = diff_gds_files(gds_path, gds_path, top_cell=cell.name, mfg_grid_um=pdk.mfg_grid_um)
        if gds_check["status"] != "PASS":
            errors.append("GDS_INTEGRITY_FAIL: binary GDS failed self-check or grid verification")

    overall_status = "FAIL" if errors else rep.verification_level
    return {
        "mode": mode,
        "status": overall_status,
        "layout_verification_level": rep.verification_level,
        "layout_sha256": rep.layout_sha256,
        "cdl_sha256": circuit.cdl_sha256,
        "plan_status": plan_res["status"],
        "errors": errors,
        "plan_report": plan_res,
        "layout_gates": {k: {"status": g.status, "violations": len(g.violations)} for k, g in rep.gates.items()},
        "external_signoff": rep.external_signoff,
        "gds_check": {k: v for k, v in gds_check.items() if k != "layers"} if gds_check else None,
    }
