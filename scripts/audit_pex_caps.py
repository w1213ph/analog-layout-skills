#!/usr/bin/env python3
"""CLI: Compare baseline vs candidate PEX capacitance matrices (single-ended + differential neighbors + cross-pair)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.pex_diff import audit_pex_capacitance


def main() -> int:
    ap = argparse.ArgumentParser(description="Differential PEX capacitance matrix auditor.")
    ap.add_argument("--old", required=True, help="Baseline PEX capacitance CSV or SPICE .pex/.pxi")
    ap.add_argument("--new", required=True, help="Candidate PEX capacitance CSV or SPICE .pex/.pxi")
    ap.add_argument("--pair", action="append", nargs=2, default=[], metavar=("NET_P", "NET_N"), help="Differential pair nets (repeatable)")
    ap.add_argument("--out", required=True, help="Output directory for CSV tables and pex_cap_audit.json")
    ap.add_argument("--max-single-delta-fF", type=float, default=None, help="Optional max |delta C| budget (fF)")
    ap.add_argument("--max-diff-delta-fF", type=float, default=None, help="Optional max |dD| imbalance budget (fF)")
    ap.add_argument("--top-subckt", default=None, help="Select a specific flat .SUBCKT scope from SPICE PEX")
    ap.add_argument("--scope-subckts", action="store_true", help="Prefix multi-subckt local nodes as <SUBCKT>.<net>")
    args = ap.parse_args()

    res = audit_pex_capacitance(
        old_path=args.old,
        new_path=args.new,
        diff_pairs=[tuple(p) for p in args.pair],
        out_dir=args.out,
        max_single_delta_fF=args.max_single_delta_fF,
        max_diff_imbalance_delta_fF=args.max_diff_delta_fF,
        top_subckt=args.top_subckt,
        scope_subckts=args.scope_subckts,
    )
    print(json.dumps(res, indent=2))
    return 1 if res["status"] == "HOLD" else 0


if __name__ == "__main__":
    raise SystemExit(main())
