#!/usr/bin/env python3
"""CLI: Unified Engineering-Mode Project Verifier (CDL <-> Intent <-> Plan <-> Layout IR <-> GDS).

Exit codes (for reliable multi-Agent & CI orchestration):
  0: Target --require-level achieved with 0 violations
  1: Verification found actual geometric/topological/constraint violations
  2: Invalid input file, path, or CLI configuration
  3: Required signoff stage not yet executed (NOT RUN / BLOCKED below --require-level)
  4: Stale or mismatched artifact/CDL/signoff hash
  5: External Foundry EDA tool reported FAIL
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.project_verifier import EXIT_INPUT_ERROR, verify_project


def main() -> int:
    ap = argparse.ArgumentParser(description="End-to-end engineering verifier binding CDL, Intent, Plan, Layout IR, and GDS.")
    ap.add_argument("--source", required=True, help="Authoritative CDL/SPICE netlist path")
    ap.add_argument("--top", required=True, help="Top .SUBCKT cell name in CDL")
    ap.add_argument("--plan", required=True, help="Approved layout_plan.json path")
    ap.add_argument("--layout", required=True, help="LayoutCell JSON path")
    ap.add_argument("--pdk", required=True, help="PDK profile JSON path")
    ap.add_argument("--intent", default=None, help="Optional read-only project intent JSON")
    ap.add_argument("--gds", default=None, help="Optional exported GDSII path")
    ap.add_argument("--gds-mode", default="flat", choices=["flat", "native_pcell"])
    ap.add_argument("--preview", default=None, help="Optional rendered preview PNG/SVG path")
    ap.add_argument("--external-signoff", default=None, help="Optional SHA-256-bound external_signoff.json")
    ap.add_argument("--review-signoff", default=None, help="Optional SHA-256-bound review_signoff.json")
    ap.add_argument("--mode", default="engineering", choices=["engineering", "precheck"])
    ap.add_argument("--require-level", default="internal", choices=["internal", "physical", "tapeout"])
    ap.add_argument("--out", default=None, help="Optional output JSON report path")
    args = ap.parse_args()

    try:
        res = verify_project(
            source_cdl=args.source,
            top_cell=args.top,
            plan_path=args.plan,
            layout_path=args.layout,
            pdk_path=args.pdk,
            intent_path=args.intent,
            gds_path=args.gds,
            preview_path=args.preview,
            external_signoff_path=args.external_signoff,
            review_signoff_path=args.review_signoff,
            mode=args.mode,
            require_level=args.require_level,
            gds_mode=args.gds_mode,
        )
    except (FileNotFoundError, ValueError, json.JSONDecodeError) as exc:
        print(json.dumps({"status": "INPUT_ERROR", "exit_code": EXIT_INPUT_ERROR, "error": str(exc)}, indent=2))
        return EXIT_INPUT_ERROR

    if args.out:
        op = Path(args.out)
        op.parent.mkdir(parents=True, exist_ok=True)
        op.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")

    print(json.dumps({k: v for k, v in res.items() if k != "plan_report"}, indent=2))
    return int(res["exit_code"])


if __name__ == "__main__":
    raise SystemExit(main())
