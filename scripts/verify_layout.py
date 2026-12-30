#!/usr/bin/env python3
"""CLI runner for the 6-Gate 3-Tier Analog Layout Verification Engine."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.ir import LayoutCell
from als.pdk import load_pdk
from als.verifier import verify_layout, verify_report_freshness


def main() -> int:
    ap = argparse.ArgumentParser(description="Run 6-Gate 3-Tier verification on a LayoutCell JSON.")
    ap.add_argument("--layout", required=True, help="Path to *.layout.json")
    ap.add_argument("--pdk", required=True, help="Path to PDK profile JSON")
    ap.add_argument("--out-json", default="", help="Optional output signoff_report.json path")
    ap.add_argument("--out-md", default="", help="Optional output signoff_report.md path")
    ap.add_argument("--preview", default="", help="Rendered preview PNG/SVG path (verified on disk + SHA-256 bound)")
    ap.add_argument("--gds", default="", help="Optional exported GDSII path (verified on disk + SHA-256 bound)")
    ap.add_argument("--external-signoff", default="", help="Optional JSON ledger of external Foundry DRC/LVS/ERC/PEX results (requires SHA-256 evidence)")
    ap.add_argument("--review-signoff", default="", help="Optional JSON file containing SHA-256-bound visual_review & human_approval signoff records")
    ap.add_argument("--visual-review", default="NOT RUN", choices=["PASS", "FAIL", "NOT RUN", "BLOCKED", "N/A"])
    ap.add_argument("--human-approval", default="NOT RUN", choices=["PASS", "FAIL", "NOT RUN", "BLOCKED", "N/A"])
    ap.add_argument("--require-constraints", action="store_true", help="Fail multi-device cells that have 0 matching/diff/budget constraints")
    ap.add_argument("--check-freshness", default="", help="Verify an existing signoff_report.json is not stale vs current IR/GDS/preview")
    ap.add_argument("--strict", action="store_true", help="Exit non-zero unless >= INTERNAL_CHECK_PASS")
    ap.add_argument("--require-physical-signoff", action="store_true", help="Exit non-zero unless >= PHYSICAL_VERIFICATION_PASS")
    ap.add_argument("--require-tapeout-ready", action="store_true", help="Exit non-zero unless == TAPEOUT_READY")
    args = ap.parse_args()

    if args.check_freshness:
        ok, errs = verify_report_freshness(
            args.check_freshness,
            args.layout,
            gds_path=args.gds or None,
            preview_path=args.preview or None,
        )
        if not ok:
            print(f"[ALS] Freshness FAILED for {args.check_freshness}:")
            for e in errs:
                print(f"  - {e}")
            return 1
        rep_json = json.loads(Path(args.check_freshness).read_text(encoding="utf-8"))
        rep_lvl = str(rep_json.get("verification_level", "FAIL"))
        if args.require_tapeout_ready and rep_lvl != "TAPEOUT_READY":
            print(f"[ALS][BLOCKED] Fresh report has level='{rep_lvl}' != TAPEOUT_READY.")
            return 1
        if args.require_physical_signoff and rep_lvl not in ("PHYSICAL_VERIFICATION_PASS", "TAPEOUT_READY"):
            print(f"[ALS][BLOCKED] Fresh report has level='{rep_lvl}' < PHYSICAL_VERIFICATION_PASS.")
            return 1
        if args.strict and rep_lvl == "FAIL":
            print("[ALS][BLOCKED] Fresh report has level='FAIL'.")
            return 1
        print(f"[ALS] Freshness OK ({rep_lvl}): {args.check_freshness} matches current artifacts.")
        return 0

    pdk = load_pdk(args.pdk)
    cell = LayoutCell.load_json(args.layout)
    ext_path = Path(args.external_signoff) if args.external_signoff else None
    ext_data = json.loads(ext_path.read_text(encoding="utf-8")) if ext_path else None
    rev_data = json.loads(Path(args.review_signoff).read_text(encoding="utf-8")) if args.review_signoff else None

    report = verify_layout(
        cell,
        pdk,
        visual_preview_path=args.preview,
        gds_path=args.gds,
        external_signoff_override=ext_data,
        visual_review_status=args.visual_review,
        human_approval_status=args.human_approval,
        review_signoff_evidence=rev_data,
        require_constraints=args.require_constraints,
        evidence_base_dir=ext_path.parent if ext_path else None,
    )

    out_dir = Path(args.layout).parent
    json_path = Path(args.out_json) if args.out_json else (out_dir / "signoff_report.json")
    md_path = Path(args.out_md) if args.out_md else (out_dir / "signoff_report.md")
    report.save_json(json_path)
    report.save_markdown(md_path)

    print(f"[ALS] Cell: {report.cell_name} | PDK: {report.pdk_name} | SHA: {report.layout_sha256[:12]}")
    print(
        f"[ALS] Verification Level: {report.verification_level} | "
        f"Quality: {report.quality_score:.1f}/100 | "
        f"Internal Risk Pre-Screen: {report.beyond_drc_score:.1f}/100"
    )
    if report.quality_breakdown:
        for qk, qv in report.quality_breakdown.items():
            print(f"  * {qk:34s}: {qv['score']:5.1f}/{qv['max_score']:4.0f}  ({qv['detail']})")
    for gkey, gr in report.gates.items():
        print(f"  - {gr.name:36s}: {gr.status:8s} (violations={len(gr.violations)})")
    print(f"[ALS] External Signoff: {report.external_signoff}")
    print(f"[ALS] Reports saved: {json_path} & {md_path}")

    if args.require_tapeout_ready and report.verification_level != "TAPEOUT_READY":
        print("[ALS][BLOCKED] --require-tapeout-ready failed: external signoff / review incomplete.")
        return 1
    if args.require_physical_signoff and report.verification_level not in ("PHYSICAL_VERIFICATION_PASS", "TAPEOUT_READY"):
        print("[ALS][BLOCKED] --require-physical-signoff failed: Foundry DRC/LVS not verified PASS.")
        return 1
    if args.strict and report.verification_level == "FAIL":
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
