#!/usr/bin/env python3
"""Example 04 (SMIC 0.18um RF/Analog): Native PCell 2D ABBA Current Mirror centered on X=0 with Fill-Keepout."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_writer import inspect_gds, write_gds
from als.ir import CriticalNetBudget, DifferentialPairSpec, FillKeepout, LayoutCell
from als.pdk import load_pdk
from als.primitives import add_via_stack, mos_unit_footprint, place_abba_pair, place_guard_ring
from als.renderer import render_layout
from als.router import add_power_rail, add_wire_h, add_wire_v, connect_taps_to_h_trunk
from als.verifier import verify_layout
from als.virtuoso_emitter import emit_virtuoso_skill


def build_smic18mmrf_mirror(pdk_path: Path | None = None) -> LayoutCell:
    pdk = load_pdk(pdk_path or (ROOT / "profiles" / "smic18mmrf.json"))
    cell = LayoutCell(
        name="smic18mmrf_abba_current_mirror",
        pdk_name=pdk.name,
        description=(
            "SMIC 0.18um 1P6M RF/Analog (smic18mmrf) 1:1 NMOS 2D ABBA common-centroid current mirror: "
            "exact X=0 symmetry axis, uniform unit-FET quantization (fw=4.0um, l=0.50um, nf=2), "
            "single-axis gate orientation, 100% multi-cut vias, closed PSUB guard ring, and M1B..M6B fill keepout."
        ),
        expected_ports=["IREF", "IOUT", "VG", "VSS"],
        power_nets=["VSS"],
        critical_signal_nets=["IREF", "IOUT", "VG"],
        metadata={
            "target_utilization_pct": 85.0,
            "max_unexplained_void_ratio": 0.12,
            "require_fill_keepout": True,
        },
    )

    # Compute exact unit width via estimate_mos_unit_size so the 6-column ABBA core centers strictly at X = 0.00!
    fw_u = 4.00
    l_u = 0.50
    nf_u = 2
    col_gap = 0.55
    row_gap = 1.10
    unit_w, _ = mos_unit_footprint(pdk, "nmos", fw_u, l_u, nf_u)
    total_w_6 = pdk.snap(6 * unit_w + 5 * col_gap)
    origin_x = pdk.snap(-0.5 * total_w_6)
    origin_y = 2.40

    abba = place_abba_pair(
        cell,
        pdk,
        group_name="SMIC18_NMOS_MIRROR_ABBA",
        kind="nmos",
        origin_x=origin_x,
        origin_y=origin_y,
        fw_um=fw_u,
        l_um=l_u,
        nf_per_unit=nf_u,
        nets_a={"S": "VSS", "D": "IREF", "G": "VG", "B": "VSS"},
        nets_b={"S": "VSS", "D": "IOUT", "G": "VG", "B": "VSS"},
        dummy_tie_net="VSS",
        rows=2,
        col_gap_um=col_gap,
        row_gap_um=row_gap,
    )
    bb = abba["bbox"]
    axis_x = pdk.snap(bb.cx)  # Exact 0.00 um symmetry axis!
    cell.symmetry_axis_x = axis_x

    # Central common-gate horizontal bus on M3 (smic18mmrf orthogonal discipline: M2=V, M3=H, M4=V)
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
        trunk_layer="M3",
        drop_layer="M1",
        net="VG",
        trunk_width=0.48,
        drop_width=0.34,
        role="signal_critical",
        min_cuts=4,
    )

    # Mirror-symmetric IREF & IOUT routing: M3 horizontal row buses -> mirrored M4 vertical exits around X=0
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

    # Generous 1.30 um center-to-center pitch on M3 horizontal bars (0.40 um clear gap between 2x2 via pads > 0.28 um!)
    y_r0_a = pdk.snap(r0_cy - 0.65)
    y_r0_b = pdk.snap(r0_cy + 0.65)
    y_r1_a = pdk.snap(r1_cy - 0.65)
    y_r1_b = pdk.snap(r1_cy + 0.65)

    w_sig_m3 = 0.44
    w_sig_m4 = 0.54
    for row_units, ty, net in (
        (r0_a, y_r0_a, "IREF"),
        (r1_a, y_r1_a, "IREF"),
        (r0_b, y_r0_b, "IOUT"),
        (r1_b, y_r1_b, "IOUT"),
    ):
        add_wire_h(cell, pdk, "M3", x_span_left - 0.40, x_span_right + 0.40, ty, w_sig_m3, net=net, role="route")
        for u in row_units:
            add_via_stack(cell, pdk, "M1", "M3", _d_cx(u), ty, net=net, role="signal_critical", min_cuts=4)

    # Mirrored M4 vertical exits flanking central VG spine at X = 0
    spine_dx = pdk.snap(1.60)
    x_iref_v = pdk.snap(axis_x - spine_dx)
    x_iout_v = pdk.snap(axis_x + spine_dx)
    y_pin_top = pdk.snap(bb.y1 + 1.50)

    # Both IREF and IOUT M4 vertical exits start at identical y_m4_bot so length, C, and R mismatch is 0.0%!
    y_m4_bot = pdk.snap(y_r0_a - 0.45)
    add_wire_v(cell, pdk, "M4", x_iref_v, y_m4_bot, y_pin_top, w_sig_m4, net="IREF", role="route")
    add_via_stack(cell, pdk, "M3", "M4", x_iref_v, y_r0_a, net="IREF", role="signal_critical", min_cuts=4)
    add_via_stack(cell, pdk, "M3", "M4", x_iref_v, y_r1_a, net="IREF", role="signal_critical", min_cuts=4)

    add_wire_v(cell, pdk, "M4", x_iout_v, y_m4_bot, y_pin_top, w_sig_m4, net="IOUT", role="route")
    add_via_stack(cell, pdk, "M3", "M4", x_iout_v, y_r0_b, net="IOUT", role="signal_critical", min_cuts=4)
    add_via_stack(cell, pdk, "M3", "M4", x_iout_v, y_r1_b, net="IOUT", role="signal_critical", min_cuts=4)

    add_wire_v(cell, pdk, "M4", axis_x, vg_y - 0.34, y_pin_top, w_sig_m4, net="VG", role="route")
    add_via_stack(cell, pdk, "M3", "M4", axis_x, vg_y, net="VG", role="signal_critical", min_cuts=4)

    # Closed PSUB guard ring + wide EM-safe M3 VSS star bus + multi-cut power vias (>= 4 cuts)
    gr_w = max(0.84, float(pdk.reliability["min_guard_ring_width_um"]))
    gr = place_guard_ring(cell, pdk, "PSUB_RING_SMIC18", bb, net="VSS", kind="PSUB", ring_width_um=gr_w, clearance_um=0.60)
    gr_ob = gr.outer_bbox
    gr_ib = gr.inner_bbox
    vss_rail_y = pdk.snap(0.5 * (gr_ob[1] + gr_ib[1]))
    add_power_rail(cell, pdk, "M3", gr_ob[0], gr_ob[2], vss_rail_y, net="VSS", i_rms_mA=1.00, min_width_um=1.00)
    for vx in (pdk.snap(gr_ob[0] + 1.4), axis_x, pdk.snap(gr_ob[2] - 1.4)):
        add_via_stack(cell, pdk, "M1", "M3", vx, vss_rail_y, net="VSS", role="power", min_cuts=4, i_rms_mA=1.00)

    # Outer source-finger ties cleanly to bottom/top guard ring without crossing center drain fingers
    for u in abba["all_units"]:
        sx0, sy0, sx1, sy1 = u.terminals["S"]
        s_left_x = pdk.snap(sx0 + 0.16)
        s_right_x = pdk.snap(sx1 - 0.16)
        if "_r0" in u.name:
            for sx in (s_left_x, s_right_x):
                add_wire_v(cell, pdk, "M1", sx, gr_ob[1] + 0.15, sy0 + 0.10, 0.32, net="VSS", role="device")
        else:
            for sx in (s_left_x, s_right_x):
                add_wire_v(cell, pdk, "M1", sx, u.y1 - 0.45, gr_ob[3] - 0.15, 0.32, net="VSS", role="device")

    # Explicit CMP dummy-metal fill keepout over matched analog core (maps to M1B..M6B in smic18mmrf!)
    cell.fill_keepouts.append(
        FillKeepout(
            name="MIRROR_CORE_FILL_BLK",
            x0=pdk.snap(bb.x0 - 0.40),
            y0=pdk.snap(bb.y0 - 0.40),
            x1=pdk.snap(bb.x1 + 0.40),
            y1=pdk.snap(bb.y1 + 0.40),
            layers=["M1B", "M2B", "M3B", "M4B", "M5B", "M6B"],
        )
    )

    # Symmetric top-level pins
    pin_h = 0.64
    cell.add_pin("IREF", "M4", pdk.snap(x_iref_v - 0.32), pdk.snap(y_pin_top - pin_h), pdk.snap(x_iref_v + 0.32), y_pin_top, direction="input")
    cell.add_pin("VG",   "M4", pdk.snap(axis_x - 0.32),   pdk.snap(y_pin_top - pin_h), pdk.snap(axis_x + 0.32),   y_pin_top, direction="inout")
    cell.add_pin("IOUT", "M4", pdk.snap(x_iout_v - 0.32), pdk.snap(y_pin_top - pin_h), pdk.snap(x_iout_v + 0.32), y_pin_top, direction="output")
    cell.add_pin("VSS",  "M3", pdk.snap(axis_x - 1.40),   pdk.snap(vss_rail_y - 0.45), pdk.snap(axis_x + 1.40),   pdk.snap(vss_rail_y + 0.45), direction="ground")

    # Mirror-symmetry and performance-preservation budgets
    cell.diff_pairs.append(
        DifferentialPairSpec(
            name="SMIC18_MIRROR_PAIR",
            net_p="IREF",
            net_n="IOUT",
            max_length_mismatch_pct=3.0,
            max_cap_mismatch_pct=4.0,
            max_res_mismatch_pct=4.0,
            require_equal_vias=True,
            require_mirror_symmetry=True,
            symmetry_axis_x=axis_x,
        )
    )
    cell.net_budgets.extend(
        [
            CriticalNetBudget(net="IREF", role="DIFF",   max_c_total_fF=12.0, max_r_ohm=20.0, i_rms_mA=0.50),
            CriticalNetBudget(net="IOUT", role="DIFF",   max_c_total_fF=12.0, max_r_ohm=20.0, i_rms_mA=0.50),
            CriticalNetBudget(net="VG",   role="BIAS",   max_c_total_fF=15.0, max_r_ohm=25.0, i_rms_mA=0.01),
            CriticalNetBudget(net="VSS",  role="GROUND", max_ir_drop_mV=5.0,  i_rms_mA=1.00),
        ]
    )

    cell.set_pr_boundary_from_content(pad_um=0.0)
    return cell


def main() -> int:
    pdk_path = ROOT / "profiles" / "smic18mmrf.json"
    pdk = load_pdk(pdk_path)
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    cell = build_smic18mmrf_mirror(pdk_path)
    cell.save_json(out_dir / f"{cell.name}.layout.json")
    gds_path = out_dir / f"{cell.name}.gds"
    il_flat = out_dir / f"{cell.name}_flat.il"
    il_pcell = out_dir / f"{cell.name}_pcell.il"
    png_path = out_dir / "layout_preview.png"

    gds_stats = write_gds(cell, pdk, gds_path)
    gds_check = inspect_gds(gds_path)
    emit_virtuoso_skill(cell, pdk, il_flat, lib_name="ALS_SMIC18MMRF_DEMO", mode="flat")
    emit_virtuoso_skill(cell, pdk, il_pcell, lib_name="ALS_SMIC18MMRF_DEMO", mode="pcell")

    pre_rep = verify_layout(cell, pdk, gds_path=str(gds_path))
    render_layout(cell, pdk, png_path, report=pre_rep, overlay_diagnostics=True)
    report = verify_layout(cell, pdk, visual_preview_path=str(png_path), gds_path=str(gds_path))
    report.save_json(out_dir / "signoff_report.json")
    report.save_markdown(out_dir / "signoff_report.md")

    g3m = report.gates["gate3_density"].metrics
    print(f"[Example 04 · smic18mmrf] Built {cell.name} ({cell.bbox().width:.2f} x {cell.bbox().height:.2f} um, axis_x={cell.symmetry_axis_x:.2f})")
    print(f"  - GDSII: {gds_path.name} ({gds_stats['bytes']} bytes, valid={gds_check['valid']})")
    print(f"  - Native PCell SKILL: {il_pcell.name} (calls smic18mmrf/n18_ckt via als_pcell_inst)")
    print(
        f"  - Level: {report.verification_level} | Risk Screen: {report.beyond_drc_score:.1f}/100 | "
        f"Active: {g3m['active_area_ratio_pct']:.1f}% | Footprint: {g3m['device_footprint_ratio_pct']:.1f}% | "
        f"EffOcc: {g3m['effective_occupancy_pct']:.1f}%"
    )
    if report.verification_level == "FAIL":
        for gk, gr in report.gates.items():
            for v in gr.violations:
                print(f"    [FAIL] {v.gate}/{v.code}: {v.message}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
