#!/usr/bin/env python3
"""Generate per-net layout parasitic budgets from pre-layout sensitivity JSON."""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.sensitivity import derive_budgets_from_sensitivity, load_sensitivity_file


def main() -> int:
    ap = argparse.ArgumentParser(description="Derive CriticalNetBudget JSON from pre-layout sensitivity table.")
    ap.add_argument("--input", required=True, help="Input sensitivity JSON file")
    ap.add_argument("--out", required=True, help="Output budget JSON path")
    ap.add_argument("--safety-factor", type=float, default=0.50, help="Margin sharing safety factor (default 0.50)")
    args = ap.parse_args()

    margins, sens = load_sensitivity_file(args.input)
    budgets = derive_budgets_from_sensitivity(margins, sens, safety_factor=args.safety_factor)
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps([asdict(b) for b in budgets], indent=2), encoding="utf-8")
    print(f"[ALS] Derived {len(budgets)} sensitivity-driven net budgets -> {out_p}")
    for b in budgets:
        print(
            f"  - {b.net:12s} ({b.role:6s}): maxC={b.max_c_total_fF}fF, maxR={b.max_r_ohm}ohm, "
            f"maxCc={b.max_c_coup_fF}fF, shield={b.require_shielded}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
