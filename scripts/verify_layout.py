#!/usr/bin/env python3
"""CLI runner for the Six-Gate Anti-Bomb Tapeout Pre-Signoff Verifier."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.ir import LayoutCell
from als.pdk import load_pdk
from als.verifier import verify_layout


def main() -> int:
    ap = argparse.ArgumentParser(description="Run 6-Gate Anti-Bomb verification on a LayoutCell JSON.")
    ap.add_argument("--layout", required=True, help="Path to *.layout.json")
    ap.add_argument("--pdk", required=True, help="Path to PDK profile JSON")
    ap.add_argument("--out-json", default="", help="Optional output signoff_report.json path")
    ap.add_argument("--out-md", default="", help="Optional output signoff_report.md path")
    ap.add_argument("--preview", default="", help="Optional rendered preview path to bind in Gate 6")
    ap.add_argument("--strict", action="store_true", help="Exit non-zero if any built-in gate fails")
    args = ap.parse_args()

    pdk = load_pdk(args.pdk)
    cell = LayoutCell.load_json(args.layout)
    report = verify_layout(cell, pdk, visual_preview_path=args.preview)

    out_dir = Path(args.layout).parent
    json_path = Path(args.out_json) if args.out_json else (out_dir / "signoff_report.json")
    md_path = Path(args.out_md) if args.out_md else (out_dir / "signoff_report.md")
    report.save_json(json_path)
    report.save_markdown(md_path)

    print(f"[ALS] Cell: {report.cell_name} | PDK: {report.pdk_name} | SHA: {report.layout_sha256[:12]}")
    print(f"[ALS] Overall 6-Gate: {report.overall_status} | BeyondDRC+ Score: {report.beyond_drc_score:.1f}/100")
    for gkey, gr in report.gates.items():
        print(f"  - {gr.name:36s}: {gr.status:8s} (violations={len(gr.violations)})")
    print(f"[ALS] Reports saved: {json_path} & {md_path}")

    if args.strict and report.overall_status != "PASS":
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
