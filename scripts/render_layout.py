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
from als.renderer import INSPECTION_VIEW_MODES, render_inspection_suite, render_layout
from als.verifier import verify_layout


def main() -> int:
    ap = argparse.ArgumentParser(description="Render a LayoutCell JSON to PNG/SVG across 4 inspection views + net highlights.")
    ap.add_argument("--layout", required=True, help="Path to *.layout.json")
    ap.add_argument("--pdk", required=True, help="Path to PDK profile JSON")
    ap.add_argument("--out", required=True, help="Output .png/.svg path (or directory when --four-views is set)")
    ap.add_argument("--view-mode", default="diagnostic", choices=INSPECTION_VIEW_MODES, help="Inspection view mode")
    ap.add_argument("--highlight-nets", nargs="*", default=None, help="Optional critical net names to highlight")
    ap.add_argument("--four-views", action="store_true", help="Render full 4-view inspection suite (+ highlight view) into --out directory")
    ap.add_argument("--overlay-diagnostics", action="store_true", help="Overlay symmetry axis, centroids, voids, and violations")
    ap.add_argument("--dpi", type=int, default=180, help="PNG DPI (default 180)")
    args = ap.parse_args()

    pdk = load_pdk(args.pdk)
    cell = LayoutCell.load_json(args.layout)
    # Verify layout BEFORE rendering (never pass the not-yet-created output preview path as Gate 6 input!)
    report = verify_layout(cell, pdk) if (args.overlay_diagnostics or args.four_views) else None
    if args.four_views:
        outs = render_inspection_suite(cell, pdk, args.out, report=report, highlight_nets=args.highlight_nets, dpi=args.dpi)
        print(f"[ALS] Rendered 4-view inspection suite to: {Path(args.out).resolve()} ({sorted(outs.keys())})")
        return 0
    rendered = render_layout(
        cell, pdk, args.out,
        report=report, overlay_diagnostics=args.overlay_diagnostics, dpi=args.dpi,
        view_mode=args.view_mode, highlight_nets=args.highlight_nets,
    )
    if report is not None:
        print(f"[ALS] Rendered layout preview to: {rendered} (view={args.view_mode}, verification={report.verification_level})")
    else:
        print(f"[ALS] Rendered layout preview to: {rendered} (view={args.view_mode})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
