#!/usr/bin/env python3
"""CLI renderer for high-resolution CAD PNG/SVG previews with diagnostic overlays."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.ir import LayoutCell
from als.pdk import load_pdk
from als.renderer import render_layout
from als.verifier import verify_layout


def main() -> int:
    ap = argparse.ArgumentParser(description="Render a LayoutCell JSON to PNG or SVG.")
    ap.add_argument("--layout", required=True, help="Path to *.layout.json")
    ap.add_argument("--pdk", required=True, help="Path to PDK profile JSON")
    ap.add_argument("--out", required=True, help="Output .png or .svg path")
    ap.add_argument("--overlay-diagnostics", action="store_true", help="Overlay symmetry axis, centroids, voids, and violations")
    ap.add_argument("--dpi", type=int, default=180, help="PNG DPI (default 180)")
    args = ap.parse_args()

    pdk = load_pdk(args.pdk)
    cell = LayoutCell.load_json(args.layout)
    # Verify layout BEFORE rendering (never pass the not-yet-created output preview path as Gate 6 input!)
    report = verify_layout(cell, pdk) if args.overlay_diagnostics else None
    rendered = render_layout(cell, pdk, args.out, report=report, overlay_diagnostics=args.overlay_diagnostics, dpi=args.dpi)
    if report is not None:
        print(f"[ALS] Rendered layout preview to: {rendered} (verification={report.verification_level})")
    else:
        print(f"[ALS] Rendered layout preview to: {rendered}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
