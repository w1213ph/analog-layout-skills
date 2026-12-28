#!/usr/bin/env python3
"""Initialize a tapeout-disciplined layout workspace with the 5 mandatory pre-layout docs."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.templates import scaffold_layout_task


def main() -> int:
    ap = argparse.ArgumentParser(description="Create a new analog-layout-skills task workspace.")
    ap.add_argument("--cell", required=True, help="Target layout cell name (e.g. ota_core)")
    ap.add_argument("--pdk", default="sky130A_public", help="Target PDK profile name")
    ap.add_argument("--dir", required=True, help="Workspace output directory")
    args = ap.parse_args()

    ws = scaffold_layout_task(args.dir, cell_name=args.cell, pdk_name=args.pdk)
    print(f"[ALS] Initialized tapeout planning workspace at: {ws}")
    print("[ALS] Next step: fill planning/01..05_*.md and get Floorplan approval before generating geometry.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
