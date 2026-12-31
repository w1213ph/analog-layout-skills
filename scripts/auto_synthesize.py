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

from als.engines import synthesize_from_cdl
from als.gds_diff import inspect_gds_integrity
from als.gds_writer import write_gds
from als.pdk import load_pdk
from als.project_verifier import verify_project, verify_schematic_ir_equivalence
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
    ap.add_argument(
        "--strategy-preset",
        choices=("auto", "off"),
        default="auto",
        help="Default optimization strategy preset when not overridden by CLI/plan/intent (default: auto)",
    )
    ap.add_argument(
        "--merge-implants",
        choices=("on", "off", "auto"),
        default=None,
        help="Override SN/SP contiguous implant merging (CLI > plan > intent > preset)",
    )
    ap.add_argument(
        "--share-diff-common-source",
        choices=("on", "off", "auto"),
        default=None,
        help="Override differential-pair common-source diffusion abutment (CLI > plan > intent > preset)",
    )
    ap.add_argument(
        "--cleanup-routing",
        choices=("on", "off", "auto"),
        default=None,
        help="Override post-route collinear/fragment/duplicate-via cleanup (CLI > plan > intent > preset)",
    )
    ap.add_argument(
        "--avoid-aggressor-overflight",
        choices=("on", "off", "auto"),
        default=None,
        help="Override aggressor cross-layer overflight avoidance routing (CLI > plan > intent > preset)",
    )
    ap.add_argument(
        "--lod-strategy",
        choices=("baseline_1d", "2d_quad", "extended_dummy", "isolated_od", "auto"),
        default="baseline_1d",
        help="Matched MOS BSIM4 LOD (SA/SB) edge-environment mitigation strategy (default: baseline_1d)",
    )
    ap.add_argument(
        "--export-pareto-dir",
        default=None,
        help="Optional directory to export ALL physically distinct Pareto-optimal candidates (IR, GDS, metrics) for real PEX/post-sim selection",
    )
    ap.add_argument("--no-render", action="store_true", help="Skip PNG preview rendering")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    pdk = load_pdk(args.pdk)
    branch_cur = json.loads(Path(args.branch_currents).read_text(encoding="utf-8")) if args.branch_currents else None
    intent_obj = json.loads(Path(args.intent).read_text(encoding="utf-8-sig")) if args.intent else None
    plan_obj = json.loads(Path(args.plan).read_text(encoding="utf-8-sig")) if args.plan else None

    res = synthesize_from_cdl(
        args.cdl, args.top, pdk,
        n_sa_iters=args.sa_iters,
        seed=args.seed,
        branch_currents_mA=branch_cur,
        current_source=args.current_source,
        intent=intent_obj,
        plan=plan_obj,
        strategy_preset=args.strategy_preset,
        merge_implants=args.merge_implants,
        share_diff_common_source=args.share_diff_common_source,
        cleanup_routing=args.cleanup_routing,
        avoid_aggressor_overflight=args.avoid_aggressor_overflight,
        lod_strategy=args.lod_strategy,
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

    if args.export_pareto_dir and res.pareto_candidate_cells:
        pdir = Path(args.export_pareto_dir)
        pdir.mkdir(parents=True, exist_ok=True)
        p_manifest = []
        ev_by_name = {e.name: e for e in res.candidate_evaluations}
        for cname, c_cell in res.pareto_candidate_cells.items():
            safe_c = "".join(ch if (ch.isalnum() or ch in ("_", "-")) else "_" for ch in cname)
            cdir = pdir / safe_c
            cdir.mkdir(parents=True, exist_ok=True)
            c_ir = cdir / f"{args.top}.layout.json"
            c_gds = cdir / f"{args.top}.gds"
            c_cell.save_json(c_ir)
            write_gds(c_cell, pdk, c_gds)
            ev_c = ev_by_name.get(cname)
            c_meta = ev_c.to_dict() if ev_c else {"name": cname}
            c_meta["layout_json"] = str(c_ir.resolve())
            c_meta["gds"] = str(c_gds.resolve())
            (cdir / "candidate_metrics.json").write_text(json.dumps(c_meta, indent=2) + "\n", encoding="utf-8")
            p_manifest.append(c_meta)
        (pdir / "pareto_frontier_manifest.json").write_text(
            json.dumps(
                {
                    "top_cell": args.top,
                    "selected_default_winner": res.selected_candidate,
                    "pareto_frontier": res.summary.get("pareto_frontier", {}),
                    "exported_candidates": p_manifest,
                },
                indent=2,
            ) + "\n",
            encoding="utf-8",
        )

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
        # ALWAYS enforce full independent CDL <-> IR <-> GDS equivalence in engineering mode,
        # even when --plan is omitted: ports, active topology/models/dimensions, explicit CDL dummies,
        # refingering conservation, and honest reporting of checked vs unchecked constraint scopes!
        eq_res = verify_schematic_ir_equivalence(args.cdl, args.top, res.cell, pdk, intent=intent_obj)
        cdl_chk_errs: list[str] = list(eq_res["errors"])
        cdl_ports_sorted = eq_res["cdl_ports"]
        ir_ports_sorted = eq_res["ir_ports"]
        gds_int = inspect_gds_integrity(gds_p, top_cell=res.cell.name, mfg_grid_um=pdk.mfg_grid_um)
        if gds_int.get("status") != "PASS":
            cdl_chk_errs.append(f"GDS_INTEGRITY_FAIL: {gds_int.get('reason')}")
        else:
            gds_text_ports = sorted(set(gds_int.get("texts", [])))
            if gds_text_ports != cdl_ports_sorted:
                cdl_chk_errs.append(f"GDS_PORT_MISMATCH: GDS TEXT ports {gds_text_ports} != CDL ports {cdl_ports_sorted}")

        checked_scopes = [
            "cdl_ports",
            "gds_integrity_and_ports",
            "active_topology_models_and_dimensions",
            "explicit_cdl_dummies",
            "refingering_equivalence",
            "6_gate_internal_layout",
        ]
        if args.intent:
            checked_scopes.append("frozen_intent_budgets_diff_pairs_limits")
        if args.plan:
            checked_scopes.append("frozen_plan_P0_P3_matching_and_layers")
        unchecked_without_plan = (
            []
            if args.plan
            else ["plan_allowed_layers", "plan_exact_unit_grid", "plan_matching_groups", "plan_floorplan_alternatives"]
        )
        constraint_scope_audit = {
            "plan_supplied": bool(args.plan),
            "intent_supplied": bool(args.intent),
            "checked_scopes": checked_scopes,
            "unchecked_without_plan": unchecked_without_plan,
        }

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
            pres["constraint_scope_audit"] = constraint_scope_audit
            (out_dir / "project_verify_report.json").write_text(json.dumps(pres, indent=2), encoding="utf-8")
            proj_ok = pres.get("status") == "INTERNAL_CHECK_PASS" and not cdl_chk_errs
        elif args.intent:
            # Enforce user-supplied intent.json + full CDL/dummy/refingering equivalence even when --plan is omitted!
            intent_errs = list(cdl_chk_errs)
            # 1. Verify every intent budget is present on cell AND not weakened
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
            # 3. Verify any frozen intent.limits matching limits (max_centroid_um, max_rms_ratio, max_cov_xy_delta_um2)
            ilims = intent_obj.get("limits") or {}
            g4_audits = srep.gates["gate4_beyond_drc"].metrics.get("matching_group_audits", [])
            if ilims.get("max_rms_ratio") is not None:
                lim_r = float(ilims["max_rms_ratio"])
                for ma in g4_audits:
                    rr = ma.get("rms_ratio")
                    if rr is None or float(rr) > lim_r + 1e-6:
                        intent_errs.append(f"INTENT_MATCH_RMS_VIOLATION({ma['name']}): rmsR={ma.get('rms_ratio_text')} > intent limit {lim_r:.2f}")
            if ilims.get("max_centroid_um") is not None:
                lim_c = float(ilims["max_centroid_um"])
                for ma in g4_audits:
                    dx, dy = ma.get("centroid_dx_um"), ma.get("centroid_dy_um")
                    if dx is None or dy is None or float(dx) > lim_c + 1e-6 or float(dy) > lim_c + 1e-6:
                        intent_errs.append(f"INTENT_MATCH_CENTROID_VIOLATION({ma['name']}): dX={dx}, dY={dy} > intent limit {lim_c:.3f}")
            intent_report = {
                "mode": "engineering_intent_only",
                "status": "INTERNAL_CHECK_PASS" if (not intent_errs and srep.verification_level == "INTERNAL_CHECK_PASS") else "FAIL",
                "errors": intent_errs,
                "cdl_ports": cdl_ports_sorted,
                "ir_ports": ir_ports_sorted,
                "device_reconciliation": eq_res["device_reconciliation"],
                "refingering_audit": eq_res["refingering_audit"],
                "constraint_scope_audit": constraint_scope_audit,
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
                "device_reconciliation": eq_res["device_reconciliation"],
                "refingering_audit": eq_res["refingering_audit"],
                "constraint_scope_audit": constraint_scope_audit,
                "layout_verification_level": srep.verification_level,
            }
            (out_dir / "project_verify_report.json").write_text(json.dumps(equiv_report, indent=2), encoding="utf-8")
            proj_ok = equiv_report["status"] == "INTERNAL_CHECK_PASS"

    strat_eff = res.summary.get("optimization_strategy", {}).get("effective", {})
    print(
        f"[AutoSynthesize] {args.top} -> {res.selected_candidate} ({res.selected_family}) "
        f"strict={srep.verification_level} e2={res.resistive_audit.status} quality={srep.quality_score:.1f}/100 "
        f"strategy={strat_eff}"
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
