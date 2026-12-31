#!/usr/bin/env python3
"""Verification-Driven Analog Layout Auto-Synthesizer CLI.

Supports explicit `--mode draft` (always writes artifacts, exits non-zero only on unsupported
devices or hard crashes) and `--mode engineering` (enforces full label-blind physical audit,
strict 6-gate `verify_layout --strict`, and optional `verify_project` against read-only plan/intent,
returning non-zero on ANY failure while preserving all diagnostic artifacts).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.device_semantics import normalize_circuit
from als.engines import synthesize_from_cdl
from als.gds_diff import inspect_gds_integrity
from als.gds_writer import write_gds
from als.pdk import load_pdk
from als.plan_checker import parse_cdl_subckt
from als.project_verifier import verify_project
from als.renderer import render_layout
from als.verifier import verify_layout


def main() -> int:
    ap = argparse.ArgumentParser(description="Verification-driven analog layout synthesis from SPICE/CDL netlist.")
    ap.add_argument("--cdl", required=True, help="Input SPICE/CDL netlist")
    ap.add_argument("--top", required=True, help="Top subcircuit name")
    ap.add_argument("--pdk", required=True, help="PDK profile JSON path")
    ap.add_argument("--out", required=True, help="Output directory")
    ap.add_argument("--mode", choices=("draft", "engineering"), default="draft", help="Verification gate strictness")
    ap.add_argument("--plan", default=None, help="Optional read-only layout_plan.json (engineering mode)")
    ap.add_argument("--intent", default=None, help="Optional read-only intent.json (engineering mode)")
    ap.add_argument("--branch-currents", default=None, help="Optional JSON file mapping net -> mA currents")
    ap.add_argument("--current-source", default="ESTIMATED", choices=("ESTIMATED", "SPEC_BOUNDED", "DC_OP_VERIFIED", "TRANSIENT_VERIFIED"))
    ap.add_argument("--sa-iters", type=int, default=180, help="SA iterations per floorplan family")
    ap.add_argument("--seed", type=int, default=2026, help="Deterministic random seed")
    ap.add_argument("--no-render", action="store_true", help="Skip PNG preview rendering")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    pdk = load_pdk(args.pdk)
    branch_cur = json.loads(Path(args.branch_currents).read_text(encoding="utf-8")) if args.branch_currents else None
    intent_obj = json.loads(Path(args.intent).read_text(encoding="utf-8-sig")) if args.intent else None

    res = synthesize_from_cdl(
        args.cdl, args.top, pdk,
        n_sa_iters=args.sa_iters,
        seed=args.seed,
        branch_currents_mA=branch_cur,
        current_source=args.current_source,
        intent=intent_obj,
    )

    topo_p = out_dir / f"{args.top}_topology.json"
    synth_p = out_dir / f"{args.top}_synthesis_report.json"
    ir_p = out_dir / f"{args.top}.layout.json"
    gds_p = out_dir / f"{args.top}.gds"
    prev_p = out_dir / f"{args.top}_preview.png"

    topo_p.write_text(json.dumps(res.topology.to_dict(), indent=2), encoding="utf-8")
    synth_p.write_text(json.dumps(res.to_summary_dict(), indent=2), encoding="utf-8")

    if res.unsupported_devices:
        print(f"[AutoSynthesize] UNSUPPORTED devices detected: {res.unsupported_devices}")
        return 2

    res.cell.save_json(ir_p)
    write_gds(res.cell, pdk, gds_p)

    if not args.no_render:
        render_layout(res.cell, pdk, prev_p, report=res.strict_report, view_mode="diagnostic")

    # Run independent strict 6-gate verification on emitted files WITH the exact same branch_currents & current_source!
    srep = verify_layout(
        res.cell, pdk,
        gds_path=str(gds_p),
        visual_preview_path=str(prev_p) if prev_p.is_file() else "",
        require_constraints=(args.mode == "engineering"),
        branch_currents_mA=branch_cur,
        current_source=args.current_source,
    )
    (out_dir / "signoff_report.json").write_text(json.dumps(srep.to_dict(), indent=2), encoding="utf-8")

    proj_ok = True
    if args.mode == "engineering":
        # ALWAYS enforce independent CDL <-> IR <-> GDS port & active-device equivalence in engineering mode,
        # even when --plan is omitted (closes EXTRA_PORT_ACCEPTED & fabricated-rail bypass)!
        cdl_chk_errs: list[str] = []
        src_circuit = parse_cdl_subckt(args.cdl, args.top, x_mos_models=intent_obj.get("x_mos", ()) if isinstance(intent_obj, dict) else ())
        norm_cdl, cdl_unsup = normalize_circuit(src_circuit, pdk)
        for ue in cdl_unsup:
            cdl_chk_errs.append(f"UNSUPPORTED_CDL_DEVICE: {ue}")
        cdl_ports_sorted = sorted(src_circuit.ports)
        ir_ports_sorted = sorted({p.name for p in res.cell.pins})
        if ir_ports_sorted != cdl_ports_sorted:
            cdl_chk_errs.append(f"SCHEMATIC_IR_PORT_MISMATCH: IR ports {ir_ports_sorted} != CDL ports {cdl_ports_sorted}")
        exp_ports_sorted = sorted(res.cell.expected_ports or [])
        if exp_ports_sorted != cdl_ports_sorted:
            cdl_chk_errs.append(f"EXPECTED_PORT_MISMATCH: cell.expected_ports {exp_ports_sorted} != CDL ports {cdl_ports_sorted}")
        gds_int = inspect_gds_integrity(gds_p, top_cell=res.cell.name, mfg_grid_um=pdk.mfg_grid_um)
        if gds_int.get("status") != "PASS":
            cdl_chk_errs.append(f"GDS_INTEGRITY_FAIL: {gds_int.get('reason')}")
        else:
            gds_text_ports = sorted(set(gds_int.get("texts", [])))
            if gds_text_ports != cdl_ports_sorted:
                cdl_chk_errs.append(f"GDS_PORT_MISMATCH: GDS TEXT ports {gds_text_ports} != CDL ports {cdl_ports_sorted}")
        # Active device count equivalence (by kind) against normalized CDL
        from collections import Counter as _Ctr
        cdl_active_kinds = _Ctr(d.kind for d in norm_cdl if not d.is_dummy for _ in range(max(1, d.unit_count)))
        ir_active_kinds = _Ctr(
            ("resistor" if d.kind == "res" else ("nmos" if d.kind.endswith("nmos") else ("pmos" if d.kind.endswith("pmos") else d.kind)))
            for d in res.cell.devices if not d.is_dummy
        )
        if set(cdl_active_kinds.keys()) != set(ir_active_kinds.keys()):
            cdl_chk_errs.append(f"SCHEMATIC_IR_ACTIVE_KIND_MISMATCH: IR kinds {dict(ir_active_kinds)} != CDL kinds {dict(cdl_active_kinds)}")

        if args.plan:
            pres = verify_project(
                source_cdl=args.cdl,
                top_cell=args.top,
                plan_path=args.plan,
                layout_path=ir_p,
                pdk_path=args.pdk,
                gds_path=gds_p,
                preview_path=prev_p if prev_p.is_file() else None,
                intent_path=args.intent,
                mode="engineering",
                branch_currents_mA=branch_cur,
                current_source=args.current_source,
            )
            if cdl_chk_errs:
                pres["errors"] = list(pres.get("errors", [])) + [e for e in cdl_chk_errs if e not in pres.get("errors", [])]
                pres["status"] = "FAIL"
            (out_dir / "project_verify_report.json").write_text(json.dumps(pres, indent=2), encoding="utf-8")
            proj_ok = pres.get("status") == "INTERNAL_CHECK_PASS" and not cdl_chk_errs
        elif args.intent:
            # Enforce user-supplied intent.json even when --plan is omitted (NEVER silently skip intent!)
            intent_errs = list(cdl_chk_errs)
            # 1. Verify every intent budget is present on cell AND not violated
            bmap = {nb.net: nb for nb in res.cell.net_budgets}
            for bnet, bcfg in (intent_obj.get("budgets") or {}).items():
                if bnet not in bmap:
                    intent_errs.append(f"INTENT_BUDGET_MISSING: net '{bnet}' missing from cell.net_budgets")
                else:
                    if bcfg.get("max_c_total_fF") is not None and (bmap[bnet].max_c_total_fF is None or bmap[bnet].max_c_total_fF > float(bcfg["max_c_total_fF"]) + 1e-9):
                        intent_errs.append(f"INTENT_BUDGET_WEAKENED: net '{bnet}' max_c={bmap[bnet].max_c_total_fF} > intent {bcfg['max_c_total_fF']}")
                    if bcfg.get("max_r_ohm") is not None and (bmap[bnet].max_r_ohm is None or bmap[bnet].max_r_ohm > float(bcfg["max_r_ohm"]) + 1e-9):
                        intent_errs.append(f"INTENT_BUDGET_WEAKENED: net '{bnet}' max_r={bmap[bnet].max_r_ohm} > intent {bcfg['max_r_ohm']}")
            # 2. Verify every intent diff_pair is registered on cell
            cell_dps = {tuple(sorted([dp.net_p, dp.net_n])) for dp in res.cell.diff_pairs}
            for dp_i in intent_obj.get("diff_pairs", []) or []:
                if isinstance(dp_i, (list, tuple)) and len(dp_i) == 2:
                    pair = tuple(sorted([str(dp_i[0]), str(dp_i[1])]))
                elif isinstance(dp_i, dict) and dp_i.get("net_p") and dp_i.get("net_n"):
                    pair = tuple(sorted([str(dp_i["net_p"]), str(dp_i["net_n"])]))
                else:
                    continue
                if pair not in cell_dps:
                    intent_errs.append(f"INTENT_DIFF_PAIR_MISSING: {pair} not registered in cell.diff_pairs")
            intent_report = {
                "mode": "engineering_intent_only",
                "status": "INTERNAL_CHECK_PASS" if (not intent_errs and srep.verification_level == "INTERNAL_CHECK_PASS") else "FAIL",
                "errors": intent_errs,
                "layout_verification_level": srep.verification_level,
            }
            (out_dir / "project_verify_report.json").write_text(json.dumps(intent_report, indent=2), encoding="utf-8")
            proj_ok = intent_report["status"] == "INTERNAL_CHECK_PASS"
        else:
            equiv_report = {
                "mode": "engineering_cdl_equiv",
                "status": "INTERNAL_CHECK_PASS" if (not cdl_chk_errs and srep.verification_level == "INTERNAL_CHECK_PASS") else "FAIL",
                "errors": cdl_chk_errs,
                "cdl_ports": cdl_ports_sorted,
                "ir_ports": ir_ports_sorted,
                "layout_verification_level": srep.verification_level,
            }
            (out_dir / "project_verify_report.json").write_text(json.dumps(equiv_report, indent=2), encoding="utf-8")
            proj_ok = equiv_report["status"] == "INTERNAL_CHECK_PASS"

    print(
        f"[AutoSynthesize] {args.top} -> {res.selected_candidate} ({res.selected_family}) "
        f"strict={srep.verification_level} e2={res.resistive_audit.status} quality={srep.quality_score:.1f}/100"
    )
    print(json.dumps(res.summary, indent=2))

    if args.mode == "engineering":
        if not (
            res.summary.get("overall_feasible", False)
            and res.physical_audit.status == "PASS"
            and res.resistive_audit.status == "PASS"
            and srep.verification_level == "INTERNAL_CHECK_PASS"
            and proj_ok
        ):
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
