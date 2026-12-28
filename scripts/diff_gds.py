#!/usr/bin/env python3
"""CLI: Two-GDS Mask Diff with Frozen-Layer & Edit-Window Enforcement + Hierarchical Array Auditor."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_diff import diff_gds_files


def main() -> int:
    ap = argparse.ArgumentParser(description="Compare two binary GDSII files with frozen-layer and edit-window checks.")
    ap.add_argument("--old", required=True, help="Baseline GDSII path")
    ap.add_argument("--new", required=True, help="Candidate GDSII path")
    ap.add_argument("--top", required=True, help="Top cell name in candidate GDS")
    ap.add_argument("--old-top", default=None, help="Optional top cell name in baseline GDS")
    ap.add_argument("--grid-um", type=float, default=0.005, help="Manufacturing grid in um (default 0.005)")
    ap.add_argument("--freeze", action="append", default=[], help="Frozen layer/datatype (e.g. 61/0), repeatable")
    ap.add_argument("--allow-window", action="append", default=[], metavar="L/D[@x0,y0,x1,y1]", help="Allowed edit layer or um box, repeatable; 'none' freezes all")
    ap.add_argument("--out", default=None, help="Optional output directory for gds_diff.json")
    args = ap.parse_args()

    res = diff_gds_files(
        old_gds=args.old,
        new_gds=args.new,
        top_cell=args.top,
        old_top_cell=args.old_top,
        mfg_grid_um=args.grid_um,
        freeze_layers=args.freeze,
        allow_windows=args.allow_window,
        out_dir=args.out,
    )
    print(json.dumps({k: v for k, v in res.items() if k != "layers"}, indent=2))
    return 0 if res["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
