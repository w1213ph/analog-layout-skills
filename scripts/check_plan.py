#!/usr/bin/env python3
"""CLI: Independent CDL/SPICE Netlist -> Pre-Layout Plan Gate (P0-P3)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.plan_checker import init_plan_draft, verify_plan_against_cdl


def main() -> int:
    ap = argparse.ArgumentParser(description="Generate or audit a pre-layout plan against an authoritative CDL netlist.")
    ap.add_argument("--cdl", required=True, help="Authoritative SPICE/CDL netlist path")
    ap.add_argument("--top", required=True, help="Top .SUBCKT cell name")
    ap.add_argument("--intent", default=None, help="Optional independent project intent JSON")
    ap.add_argument("--init", action="store_true", help="Initialize a draft layout_plan.json from CDL")
    ap.add_argument("--plan", default=None, help="Existing layout_plan.json to verify (when not using --init)")
    ap.add_argument("--out", default=None, help="Output file (for --init) or report JSON path")
    args = ap.parse_args()

    if args.init:
        intent = json.loads(Path(args.intent).read_text(encoding="utf-8-sig")) if args.intent else None
        draft = init_plan_draft(args.cdl, args.top, intent=intent, x_mos_models=(intent or {}).get("x_mos", ()))
        out_p = Path(args.out or "layout_plan.json")
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(draft, indent=2) + "\n", encoding="utf-8")
        print(f"[ALS] Initialized layout plan draft: {out_p} (cdl_sha256={draft['source']['cdl_sha256'][:12]})")
        return 0

    if not args.plan:
        ap.error("Provide --plan <layout_plan.json> or use --init")

    res = verify_plan_against_cdl(args.plan, args.cdl, args.top, intent_path=args.intent)
    if args.out:
        op = Path(args.out)
        op.parent.mkdir(parents=True, exist_ok=True)
        op.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=2))
    return 0 if res["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
