#!/usr/bin/env python3
"""Example 01 (Beginner): SKY130 2D ABBA Common-Centroid Current Mirror (100% 6-Gate Clean)."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_writer import inspect_gds, write_gds
from als.ir import CriticalNetBudget, DifferentialPairSpec, LayoutCell
from als.pdk import load_pdk
from als.primitives import add_via_stack, place_abba_pair, place_guard_ring
from als.renderer import render_layout
from als.router import add_power_rail, add_wire_h, add_wire_v, connect_taps_to_h_trunk
from als.verifier import verify_layout
from als.virtuoso_emitter import emit_virtuoso_skill


def build_current_mirror(pdk_path: Path | None = None) -> LayoutCell:
    pdk = load_pdk(pdk_path or (ROOT / "profiles" / "sky130A_public.json"))
    cell = LayoutCell(
        name="sky130_abba_current_mirror",
        pdk_name=pdk.name,
        description="Precision 1:1 NMOS 2D ABBA common-centroid current mirror with flanking dummies, closed PSUB guard ring, redundant multi-cut vias, and mirror-symmetric IREF/IOUT routing.",
        expected_ports=["IREF", "IOUT", "VG", "VSS"],
        power_nets=["VSS"],
        critical_signal_nets=["IREF", "IOUT", "VG"],
        metadata={"target_utilization_pct": 85.0, "max_unexplained_void_ratio": 0.12},
    )

    # 1. Core 2D ABBA matched pair (Row 0: D-A-B-B-A-D, Row 1: D-B-A-A-B-D)
    abba = place_abba_pair(
        cell,
        pdk,
        group_name="NMOS_MIRROR_ABBA",
        kind="nmos",
        origin_x=2.0,
        origin_y=2.2,
        fw_um=2.60,
        l_um=0.50,
        nf_per_unit=2,
        nets_a={"S": "VSS", "D": "IREF", "G": "VG", "B": "VSS"},
        nets_b={"S": "VSS", "D": "IOUT", "G": "VG", "B": "VSS"},
        dummy_tie_net="VSS",
        rows=2,
        col_gap_um=0.45,
        row_gap_um=0.95,
    )
    bb = abba["bbox"]
    axis_x = pdk.snap(bb.cx)
    cell.symmetry_axis_x = axis_x

    # 2. Central common-gate horizontal bus on M2 (symmetric right along the mid-channel between Row 0 & Row 1!)
    gate_taps = []
    for u in abba["units_a"] + abba["units_b"]:
        gx0, gy0, gx1, gy1 = u.terminals["G"]
        gate_taps.append((pdk.snap(0.5 * (gx0 + gx1)), pdk.snap(0.5 * (gy0 + gy1)), "M1"))
    vg_y = pdk.snap(bb.cy)
    connect_taps_to_h_trunk(
        cell,
        pdk,
        taps=gate_taps,
        trunk_y=vg_y,
        trunk_layer="M2",
        drop_layer="M1",
        net="VG",
        trunk_width=0.40,
        drop_width=0.26,
        role="signal_critical",
        min_cuts=2,
    )

    # 3. Clean, Collision-Free, Mirror-Symmetric IREF & IOUT Routing (M2 row bars -> Mirrored M3 vertical exits!)
    r0_a = [u for u in abba["units_a"] if "_r0" in u.name]
    r1_a = [u for u in abba["units_a"] if "_r1" in u.name]
    r0_b = [u for u in abba["units_b"] if "_r0" in u.name]
    r1_b = [u for u in abba["units_b"] if "_r1" in u.name]

    def _d_cx(u):
        return pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]))

    x_span_left = _d_cx(r0_a[0])
    x_span_right = _d_cx(r0_a[-1])
    r0_cy = pdk.snap(0.5 * (r0_a[0].terminals["D"][1] + r0_a[0].terminals["D"][3]))
    r1_cy = pdk.snap(0.5 * (r1_a[0].terminals["D"][1] + r1_a[0].terminals["D"][3]))

    # Wide spacing (0.76 um center-to-center -> 0.42 um M2 clear gap!) between IREF and IOUT M2 horizontal bars
    y_r0_a = pdk.snap(r0_cy - 0.38)
    y_r0_b = pdk.snap(r0_cy + 0.38)
    y_r1_a = pdk.snap(r1_cy - 0.38)
    y_r1_b = pdk.snap(r1_cy + 0.38)

    w_sig_m2 = 0.34
    w_sig_m3 = 0.44
    for row_units, ty, net in (
        (r0_a, y_r0_a, "IREF"),
        (r1_a, y_r1_a, "IREF"),
        (r0_b, y_r0_b, "IOUT"),
        (r1_b, y_r1_b, "IOUT"),
    ):
        add_wire_h(cell, pdk, "M2", x_span_left - 0.28, x_span_right + 0.28, ty, w_sig_m2, net=net, role="route")
        for u in row_units:
            add_via_stack(cell, pdk, "M1", "M2", _d_cx(u), ty, net=net, role="signal_critical", min_cuts=2)

    # Mirrored M3 vertical exits for IREF (left) and IOUT (right) + VG centered on symmetry axis!
    spine_dx = pdk.snap(1.40)
    x_iref_v = pdk.snap(axis_x - spine_dx)
    x_iout_v = pdk.snap(axis_x + spine_dx)
    y_pin_top = pdk.snap(bb.y1 + 1.35)

    add_wire_v(cell, pdk, "M3", x_iref_v, y_r0_a - 0.24, y_pin_top, w_sig_m3, net="IREF", role="route")
    add_via_stack(cell, pdk, "M2", "M3", x_iref_v, y_r0_a, net="IREF", role="signal_critical", min_cuts=2)
    add_via_stack(cell, pdk, "M2", "M3", x_iref_v, y_r1_a, net="IREF", role="signal_critical", min_cuts=2)

    add_wire_v(cell, pdk, "M3", x_iout_v, y_r0_b - 0.24, y_pin_top, w_sig_m3, net="IOUT", role="route")
    add_via_stack(cell, pdk, "M2", "M3", x_iout_v, y_r0_b, net="IOUT", role="signal_critical", min_cuts=2)
    add_via_stack(cell, pdk, "M2", "M3", x_iout_v, y_r1_b, net="IOUT", role="signal_critical", min_cuts=2)

    add_wire_v(cell, pdk, "M3", axis_x, vg_y - 0.24, y_pin_top, w_sig_m3, net="VG", role="route")
    add_via_stack(cell, pdk, "M2", "M3", axis_x, vg_y, net="VG", role="signal_critical", min_cuts=2)

    # 4. Closed PSUB Guard Ring + Wide EM-Safe VSS Star Ground Rail (M2) + Outer Source Finger Ties!
    gr_w = max(0.80, float(pdk.reliability["min_guard_ring_width_um"]))
    gr = place_guard_ring(cell, pdk, "PSUB_RING_MAIN", bb, net="VSS", kind="PSUB", ring_width_um=gr_w, clearance_um=0.55)
    gr_ob = gr.outer_bbox
    gr_ib = gr.inner_bbox
    vss_rail_y = pdk.snap(0.5 * (gr_ob[1] + gr_ib[1]))
    add_power_rail(cell, pdk, "M2", gr_ob[0], gr_ob[2], vss_rail_y, net="VSS", i_rms_mA=0.50, min_width_um=0.80)
    for vx in (pdk.snap(gr_ob[0] + 1.2), axis_x, pdk.snap(gr_ob[2] - 1.2)):
        add_via_stack(cell, pdk, "M1", "M2", vx, vss_rail_y, net="VSS", role="power", min_cuts=4, i_rms_mA=0.50)

    # Tie unit sources cleanly at OUTER source fingers (left/right edges of S bar, NEVER crossing center Drain finger!)
    for u in abba["all_units"]:
        sx0, sy0, sx1, sy1 = u.terminals["S"]
        s_left_x = pdk.snap(sx0 + 0.15)
        s_right_x = pdk.snap(sx1 - 0.15)
        if "_r0" in u.name:
            # Drop cleanly DOWN from Row 0 bottom source bus to bottom guard ring
            for sx in (s_left_x, s_right_x):
                add_wire_v(cell, pdk, "M1", sx, gr_ob[1] + 0.15, sy0 + 0.10, 0.30, net="VSS", role="device")
        else:
            # Rise cleanly UP from Row 1 outer source fingers to top guard ring (stays strictly on outer S fingers!)
            for sx in (s_left_x, s_right_x):
                add_wire_v(cell, pdk, "M1", sx, u.y1 - 0.45, gr_ob[3] - 0.15, 0.30, net="VSS", role="device")

    # 5. Clean Symmetric Top-Level Pins (IREF | VG | IOUT top triad + centered bottom VSS power pin)
    pin_h = 0.60
    cell.add_pin("IREF", "M3", pdk.snap(x_iref_v - 0.30), pdk.snap(y_pin_top - pin_h), pdk.snap(x_iref_v + 0.30), y_pin_top, direction="input")
    cell.add_pin("VG",   "M3", pdk.snap(axis_x - 0.30),   pdk.snap(y_pin_top - pin_h), pdk.snap(axis_x + 0.30),   y_pin_top, direction="inout")
    cell.add_pin("IOUT", "M3", pdk.snap(x_iout_v - 0.30), pdk.snap(y_pin_top - pin_h), pdk.snap(x_iout_v + 0.30), y_pin_top, direction="output")
    cell.add_pin("VSS",  "M2", pdk.snap(axis_x - 1.20),   pdk.snap(vss_rail_y - 0.40), pdk.snap(axis_x + 1.20),   pdk.snap(vss_rail_y + 0.40), direction="ground")

    # 6. Declare Mirror-Symmetry & Post-Layout Performance Budgets
    cell.diff_pairs.append(
        DifferentialPairSpec(
            name="MIRROR_BRANCH_PAIR",
            net_p="IREF",
            net_n="IOUT",
            max_length_mismatch_pct=3.5,
            max_cap_mismatch_pct=4.5,
            max_res_mismatch_pct=4.5,
            require_equal_vias=True,
            require_mirror_symmetry=True,
            symmetry_axis_x=axis_x,
        )
    )
    cell.net_budgets.extend(
        [
            CriticalNetBudget(net="IREF", role="DIFF",   max_c_total_fF=10.0, max_r_ohm=25.0, i_rms_mA=0.25),
            CriticalNetBudget(net="IOUT", role="DIFF",   max_c_total_fF=10.0, max_r_ohm=25.0, i_rms_mA=0.25),
            CriticalNetBudget(net="VG",   role="BIAS",   max_c_total_fF=10.0, max_r_ohm=30.0, i_rms_mA=0.01),
            CriticalNetBudget(net="VSS",  role="GROUND", max_ir_drop_mV=5.0,  i_rms_mA=0.50),
        ]
    )

    cell.set_pr_boundary_from_content(pad_um=0.0)
    return cell


def main() -> int:
    pdk_path = ROOT / "profiles" / "sky130A_public.json"
    pdk = load_pdk(pdk_path)
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    cell = build_current_mirror(pdk_path)
    cell.save_json(out_dir / f"{cell.name}.layout.json")
    gds_path = out_dir / f"{cell.name}.gds"
    il_path = out_dir / f"{cell.name}.il"
    il_pcell_path = out_dir / f"{cell.name}_pcell.il"
    png_path = out_dir / "layout_preview.png"

    gds_stats = write_gds(cell, pdk, gds_path)
    gds_check = inspect_gds(gds_path)
    emit_virtuoso_skill(cell, pdk, il_path, lib_name="ALS_SKY130_EXAMPLES", mode="flat")
    emit_virtuoso_skill(cell, pdk, il_pcell_path, lib_name="ALS_SKY130_EXAMPLES", mode="pcell")

    # Pre-verify -> render diagnostic PNG -> final verify with real on-disk preview & GDS SHA-256 binding!
    pre_rep = verify_layout(cell, pdk, gds_path=str(gds_path))
    render_layout(cell, pdk, png_path, report=pre_rep, overlay_diagnostics=True)
    report = verify_layout(cell, pdk, visual_preview_path=str(png_path), gds_path=str(gds_path))
    report.save_json(out_dir / "signoff_report.json")
    report.save_markdown(out_dir / "signoff_report.md")

    g3m = report.gates["gate3_density"].metrics
    print(f"[Example 01] Built {cell.name} ({cell.bbox().width:.2f} x {cell.bbox().height:.2f} um)")
    print(f"  - GDSII: {gds_path.name} ({gds_stats['bytes']} bytes, valid={gds_check['valid']}, shapes={gds_stats['boundaries']})")
    print(f"  - Virtuoso SKILL: {il_path.name} & {il_pcell_path.name} (paren-balanced)")
    print(
        f"  - Level: {report.verification_level} | Risk Screen: {report.beyond_drc_score:.1f}/100 | "
        f"DevArea: {g3m['device_footprint_ratio_pct']:.1f}% | EffOcc: {g3m['effective_occupancy_pct']:.1f}%"
    )
    if report.verification_level == "FAIL":
        for gk, gr in report.gates.items():
            for v in gr.violations:
                print(f"    [FAIL] {v.gate}/{v.code}: {v.message}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
