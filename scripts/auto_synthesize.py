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
from als.gds_writer import write_gds
from als.pdk import load_pdk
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

    res = synthesize_from_cdl(
        args.cdl, args.top, pdk,
        n_sa_iters=args.sa_iters,
        seed=args.seed,
        branch_currents_mA=branch_cur,
        current_source=args.current_source,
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

    # Run independent strict 6-gate verification on emitted files!
    srep = verify_layout(
        res.cell, pdk,
        gds_path=str(gds_p),
        visual_preview_path=str(prev_p) if prev_p.is_file() else "",
    )
    (out_dir / "signoff_report.json").write_text(json.dumps(srep.to_dict(), indent=2), encoding="utf-8")

    proj_ok = True
    if args.mode == "engineering" and args.plan:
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
        )
        (out_dir / "project_verify_report.json").write_text(json.dumps(pres, indent=2), encoding="utf-8")
        proj_ok = pres.get("status") == "INTERNAL_CHECK_PASS"

    print(
        f"[AutoSynthesize] {args.top} -> {res.selected_candidate} ({res.selected_family}) "
        f"strict={srep.verification_level} quality={srep.quality_score:.1f}/100"
    )
    print(json.dumps(res.summary, indent=2))

    if args.mode == "engineering":
        if not (res.physical_audit.status == "PASS" and srep.verification_level == "INTERNAL_CHECK_PASS" and proj_ok):
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
