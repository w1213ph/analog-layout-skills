#!/usr/bin/env python3
"""General First-Pass Analog Layout Auto-Synthesizer CLI (Engines 3 -> 4 -> 5 + Engines 1 & 2).

Usage:
  python scripts/auto_synthesize.py \
      --cdl path/to/circuit.cdl \
      --top TOP_CELL \
      --pdk profiles/smic18mmrf.json \
      --out out_dir
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.engines import synthesize_from_cdl
from als.gds_writer import write_gds
from als.pdk import load_pdk
from als.renderer import render_layout


def main() -> int:
    ap = argparse.ArgumentParser(description="Synthesize first-pass compact, matched, M1-M3 routed analog layout from any SPICE/CDL netlist.")
    ap.add_argument("--cdl", required=True, help="Input SPICE/CDL netlist")
    ap.add_argument("--top", required=True, help="Top subcircuit name")
    ap.add_argument("--pdk", required=True, help="PDK profile JSON path")
    ap.add_argument("--out", required=True, help="Output directory")
    ap.add_argument("--sa-iters", type=int, default=200, help="SA iterations per floorplan family")
    ap.add_argument("--seed", type=int, default=2026, help="Deterministic random seed")
    ap.add_argument("--no-render", action="store_true", help="Skip PNG preview rendering")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    pdk = load_pdk(args.pdk)

    res = synthesize_from_cdl(
        args.cdl, args.top, pdk,
        n_sa_iters=args.sa_iters,
        seed=args.seed,
    )

    topo_p = out_dir / f"{args.top}_topology.json"
    synth_p = out_dir / f"{args.top}_synthesis_report.json"
    ir_p = out_dir / f"{args.top}.layout.json"
    gds_p = out_dir / f"{args.top}.gds"

    topo_p.write_text(json.dumps(res.topology.to_dict(), indent=2), encoding="utf-8")
    synth_p.write_text(json.dumps(res.to_summary_dict(), indent=2), encoding="utf-8")
    res.cell.save_json(ir_p)
    write_gds(res.cell, pdk, gds_p)

    if not args.no_render:
        render_layout(res.cell, pdk, out_dir / f"{args.top}_preview.png", view_mode="diagnostic")

    print(f"[AutoSynthesize] {args.top} -> {res.selected_candidate} ({res.selected_family})")
    print(json.dumps(res.summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
