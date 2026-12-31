#!/usr/bin/env python3
"""CLI: Generate isolated Virtuoso PDK probe / 4-view capture SKILL or parse real Calibre DRC/LVS/Antenna into external_signoff.json."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.virtuoso_runner import (
    build_external_signoff_ledger,
    emit_layered_capture_skill,
    emit_pdk_probe_skill,
)


def main() -> int:
    ap = argparse.ArgumentParser(description="Isolated Virtuoso probe/capture SKILL generator & Calibre signoff ledger builder.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_probe = sub.add_parser("emit-probe", help="Emit read-only Virtuoso PDK superMaster/CDF/ViaDef probe SKILL")
    p_probe.add_argument("--tech", required=True, help="PDK technology library name (e.g. smic18mmrf)")
    p_probe.add_argument("--devices", nargs="+", required=True, help="PCell names to inspect")
    p_probe.add_argument("--out", required=True, help="Output SKILL file path")

    p_cap = sub.add_parser("emit-capture", help="Emit read-only 2400px 4-view hiExportImage capture SKILL")
    p_cap.add_argument("--lib", required=True)
    p_cap.add_argument("--cell", required=True)
    p_cap.add_argument("--view", default="layout")
    p_cap.add_argument("--img-dir", required=True, help="Remote output directory for PNGs")
    p_cap.add_argument("--drf", default=None, help="Optional display.drf path")
    p_cap.add_argument("--out", required=True, help="Output SKILL file path")

    p_led = sub.add_parser("build-ledger", help="Parse real Calibre DRC/LVS/Antenna reports into SHA-256-bound external_signoff.json")
    p_led.add_argument("--layout", required=True, help="LayoutCell JSON path")
    p_led.add_argument("--top", required=True, help="Layout primary top cell name in Calibre DRC/LVS reports")
    p_led.add_argument("--source-top", default=None, help="Source schematic/CDL top cell name if different from versioned layout --top")
    p_led.add_argument("--drc-sum", default=None, help="Calibre DRC summary (.sum)")
    p_led.add_argument("--lvs-rep", default=None, help="Calibre LVS report (.rep)")
    p_led.add_argument("--ant-sum", default=None, help="Calibre Antenna summary (.sum)")
    p_led.add_argument("--erc-sum", default=None, help="Calibre ERC summary (.sum)")
    p_led.add_argument("--density-sum", default=None, help="Calibre CMP Density summary (.sum)")
    p_led.add_argument("--gds", default=None, help="Delivered GDSII path to cryptographically bind (bound_gds_sha256)")
    p_led.add_argument("--cdl", default=None, help="Authoritative user source CDL path to bind (bound_cdl_sha256)")
    p_led.add_argument("--lvs-cdl", default=None, help="Actual schematic CDL passed to Calibre LVS for independent traceability check")
    p_led.add_argument("--run-manifest", default=None, help="Runner-written run_manifest.json proving input GDS & tool report SHA-256 provenance")
    p_led.add_argument("--pcell-skill", default=None, help="Uploaded Virtuoso PCell SKILL script to hash-bind")
    p_led.add_argument("--executed-skill", default=None, help="Actual executed Virtuoso SKILL script (if wrapper/sed copy differs from uploaded)")
    p_led.add_argument("--helper-skill", action="append", default=None, help="Actual loaded helper SKILL file(s) (e.g. analog_lay_lib.il) to content-hash")
    p_led.add_argument("--postsim-json", default=None, help="Structured post-sim JSON report with per-corner & MC metrics")
    p_led.add_argument("--extracted-netlist", default=None, help="Actual on-disk extracted PEX netlist file to hash-verify")
    p_led.add_argument("--pex-status", default="NOT RUN", help="PEX + Post-Sim status (PASS|FAIL|NOT RUN|BLOCKED)")
    p_led.add_argument("--strict-chip-border", action="store_true", help="Require chip-level BORDER sealring rules = 0 too")
    p_led.add_argument("--out", required=True, help="Output external_signoff.json path")

    args = ap.parse_args()
    if args.cmd == "emit-probe":
        out = emit_pdk_probe_skill(args.tech, args.devices, args.out)
        print(f"[ALS] Emitted read-only PDK probe SKILL: {out}")
        return 0
    if args.cmd == "emit-capture":
        out = emit_layered_capture_skill(args.lib, args.cell, args.out, args.img_dir, view_name=args.view, drf_path=args.drf)
        print(f"[ALS] Emitted read-only 4-view capture SKILL: {out}")
        return 0
    if args.cmd == "build-ledger":
        ledger = build_external_signoff_ledger(
            layout_json_path=args.layout,
            top_cell=args.top,
            source_top_cell=args.source_top,
            drc_summary_path=args.drc_sum,
            lvs_report_path=args.lvs_rep,
            antenna_summary_path=args.ant_sum,
            erc_summary_path=args.erc_sum,
            density_summary_path=args.density_sum,
            pex_postsim_status=args.pex_status,
            pex_postsim_report_path=args.postsim_json,
            extracted_netlist_path=args.extracted_netlist,
            gds_path=args.gds,
            cdl_path=args.cdl,
            lvs_cdl_path=args.lvs_cdl,
            run_manifest_path=args.run_manifest,
            pcell_skill_path=args.pcell_skill,
            executed_skill_path=args.executed_skill,
            helper_skill_paths=args.helper_skill,
            allow_module_drc_ignoring_chip_border=not args.strict_chip_border,
            out_path=args.out,
        )
        print(json.dumps(ledger, indent=2))
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
