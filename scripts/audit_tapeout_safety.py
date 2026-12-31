#!/usr/bin/env python3
"""Standalone Independent Zero-Trust Tapeout Safety Auditor CLI (M3.5 Pillar 7).

NEVER trusts generator `verification_level`, `quality_score`, `beyond_drc_score`,
or `em_ir_signoff_grade` flags. Independently re-parses frozen Source CDL, Layout IR,
Virtuoso OA/PCell readback, Stream-out GDS, Calibre DRC/ANT/ERC/LVS/xRC outputs,
Spectre real current & terminal voltage-stress reports, and Metal Fill comparisons.

Exit codes:
  0 : TAPEOUT_APPROVED (all pillars PASS + explicit human tapeout approval)
  1 : FAIL (one or more hard safety/equivalence/reliability/waiver violations)
  2 : BLOCKED (mandatory signoff evidence missing or unbound)
  3 : MANUAL_REVIEW_REQUIRED (0 hard violations; open unmodeled LDE/chip-level/human-signoff items)
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.ir import LayoutCell
from als.pdk import load_pdk
from als.tapeout_safety import run_independent_tapeout_audit


def _load_json_opt(path_str: str | None):
    if not path_str:
        return None
    return json.loads(Path(path_str).read_text(encoding="utf-8"))


def main() -> int:
    ap = argparse.ArgumentParser(description="Standalone zero-trust foundry tapeout safety auditor.")
    ap.add_argument("--source-cdl", required=True, help="Frozen user source SPICE/CDL netlist")
    ap.add_argument("--top", required=True, help="Top cell name")
    ap.add_argument("--pdk", required=True, help="PDK profile JSON path")
    ap.add_argument("--scope", choices=("MODULE_LEVEL", "CHIP_LEVEL"), default="MODULE_LEVEL")
    ap.add_argument("--ir", default=None, help="Layout IR JSON path")
    ap.add_argument("--oa-readback", default=None, help="Virtuoso OA/PCell readback JSON path")
    ap.add_argument("--gds", default=None, help="Stream-out GDSII path")
    ap.add_argument("--roundtrip-gds", default=None, help="Optional Stream-in roundtrip GDSII path")
    ap.add_argument("--extracted-netlist", default=None, help="Calibre extracted netlist (layout.sp or *.pex.netlist)")
    ap.add_argument("--lvs-cdl", default=None, help="LVS reference CDL path (checked against frozen source CDL)")
    ap.add_argument("--pex-pxi", default=None, help="Calibre xRC .pxi file for exact x_PM_ coupling audit")
    ap.add_argument("--pex-cap", default=None, help="Calibre xRC .pex capacitor file")
    ap.add_argument("--drc-sum", default=None, help="Calibre DRC summary (drc.sum)")
    ap.add_argument("--ant-sum", default=None, help="Calibre Antenna summary (ant.sum)")
    ap.add_argument("--erc-rep", default=None, help="Calibre ERC report (erc.rep)")
    ap.add_argument("--lvs-rep", default=None, help="Calibre LVS report (lvs.rep)")
    ap.add_argument("--source-top", default=None, help="Optional schematic top cell name if different from --top")
    ap.add_argument("--spectre-currents", default=None, help="JSON with bound Spectre DC/RMS/Peak/Startup/PVT currents")
    ap.add_argument("--foundry-em-rules", default=None, help="JSON with authorized foundry metal/via EM rules & source citation")
    ap.add_argument("--rail-voltages", default=None, help="JSON mapping supply/ground rail name -> voltage (V)")
    ap.add_argument("--spectre-stress", default=None, help="JSON with Spectre DC & transient terminal voltage stress")
    ap.add_argument("--foundry-voltage-limits", default=None, help="JSON with authorized foundry 1.8V/3.3V terminal limits")
    ap.add_argument("--density-report", default=None, help="JSON with per-layer density percentages and min/max bounds")
    ap.add_argument("--fill-comparison", default=None, help="JSON with Pre-Fill vs Post-Metal-Fill xRC & Post-Sim comparison")
    ap.add_argument("--chip-checklist", default=None, help="JSON with chip-level PAD/ESD/Seal-Ring/Power-Grid signoff flags")
    ap.add_argument("--waivers", default=None, help="JSON list of waivers (strictly rejects agent self-waivers)")
    ap.add_argument("--human-signoff", default=None, help="JSON with explicit human engineer tapeout approval")
    ap.add_argument("--gds-mfg-grid", type=float, default=None, help="Override GDS manufacturing grid (um) from foundry techfile (e.g. 0.001)")
    ap.add_argument("--out-json", default=None, help="Output path for audit JSON report")
    args = ap.parse_args()

    pdk = load_pdk(args.pdk)
    cell = LayoutCell.load_json(args.ir) if args.ir else None

    rep = run_independent_tapeout_audit(
        source_cdl_path=args.source_cdl,
        top_cell=args.top,
        pdk=pdk,
        cell=cell,
        oa_readback_path=args.oa_readback,
        gds_path=args.gds,
        roundtrip_gds_path=args.roundtrip_gds,
        extracted_netlist_path=args.extracted_netlist,
        lvs_cdl_path=args.lvs_cdl,
        pex_pxi_path=args.pex_pxi,
        pex_cap_path=args.pex_cap,
        drc_summary_path=args.drc_sum,
        ant_summary_path=args.ant_sum,
        erc_summary_path=args.erc_rep,
        lvs_report_path=args.lvs_rep,
        source_top_cell=args.source_top,
        spectre_current_report=_load_json_opt(args.spectre_currents),
        foundry_em_rules=_load_json_opt(args.foundry_em_rules),
        rail_voltages_V=_load_json_opt(args.rail_voltages),
        spectre_terminal_stress=_load_json_opt(args.spectre_stress),
        foundry_voltage_limits=_load_json_opt(args.foundry_voltage_limits),
        density_report=_load_json_opt(args.density_report),
        metal_fill_comparison=_load_json_opt(args.fill_comparison),
        chip_level_checklist=_load_json_opt(args.chip_checklist),
        waivers=_load_json_opt(args.waivers),
        human_signoff=_load_json_opt(args.human_signoff),
        signoff_scope=args.scope,
        gds_mfg_grid_um=args.gds_mfg_grid,
    )

    if args.out_json:
        op = Path(args.out_json)
        op.parent.mkdir(parents=True, exist_ok=True)
        op.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")

    print(json.dumps({
        "top_cell": rep["top_cell"],
        "signoff_scope": rep["signoff_scope"],
        "overall_verdict": rep["overall_verdict"],
        "pillar_statuses": rep["pillar_statuses"],
        "total_violations": rep["total_violations"],
        "total_manual_review_items": rep["total_manual_review_items"],
    }, indent=2))

    verdict = rep["overall_verdict"]
    return {"TAPEOUT_APPROVED": 0, "FAIL": 1, "BLOCKED": 2, "MANUAL_REVIEW_REQUIRED": 3}.get(verdict, 1)


if __name__ == "__main__":
    raise SystemExit(main())
