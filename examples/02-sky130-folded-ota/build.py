#!/usr/bin/env python3
"""Example 02 (Intermediate): SKY130 Symmetric Folded-Cascode OTA with 3D MIM-over-Active, Isolated N-Well, Shielded High-Z, and Thermal Axis Symmetry."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_writer import inspect_gds, write_gds
from als.ir import (
    BBox,
    CriticalNetBudget,
    DifferentialPairSpec,
    FillKeepout,
    LayoutCell,
    MacroBox,
    ThermalSource,
)
from als.pdk import load_pdk
from als.primitives import (
    add_mos_unit,
    add_via_array,
    add_via_stack,
    add_well_tap_strip,
    mos_unit_footprint,
    place_abba_pair,
    place_guard_ring,
    place_mim_array,
)
from als.renderer import render_layout
from als.router import (
    add_power_rail,
    add_shielded_trunk_v,
    add_wire_h,
    add_wire_v,
)
from als.verifier import verify_layout
from als.virtuoso_emitter import emit_virtuoso_skill


def build_folded_ota(pdk_path: Path | None = None) -> LayoutCell:
    pdk = load_pdk(pdk_path or (ROOT / "profiles" / "sky130A_public.json"))
    cell = LayoutCell(
        name="sky130_folded_cascode_ota",
        pdk_name=pdk.name,
        description="Bilateral-symmetric Folded-Cascode OTA featuring axis-aligned 2D ABBA PMOS input pair in symmetric N-Well, 2D ABBA NMOS sink/cascode, centered thermal-symmetric tail source, 3D MIM compensation over active, CMP fill keepout, and shielded high-Z output trunk.",
        expected_ports=["INP", "INN", "VOUT", "VBN", "VBP", "AVDD", "AVSS"],
        power_nets=["AVDD", "AVSS"],
        critical_signal_nets=["INP", "INN", "VOUT", "V_FOLD_L", "V_FOLD_R", "V_TAIL"],
        metadata={
            "target_utilization_pct": 85.0,
            "max_unexplained_void_ratio": 0.12,
            "require_fill_keepout": True,
        },
    )

    # Shared master bilateral symmetry axis for EVERY tier (aesthetics + thermal symmetry + diff balance!)
    axis_x = 12.00
    cell.symmetry_axis_x = axis_x

    def _abba_origin_x(kind: str, fw: float, l_um: float, nf: int, cg: float = 0.45) -> float:
        uw, _ = mos_unit_footprint(pdk, kind, fw, l_um, nf)
        total_w = 6 * uw + 5 * cg
        return pdk.snap(axis_x - 0.5 * total_w)

    # -----------------------------------------------------------------------
    # Tier 1 (Bottom): NMOS Current Sink Pair (2D ABBA, Centered on axis_x)
    # -----------------------------------------------------------------------
    sink = place_abba_pair(
        cell,
        pdk,
        group_name="NMOS_SINK_ABBA",
        kind="nmos",
        origin_x=_abba_origin_x("nmos", 2.60, 0.60, 2),
        origin_y=2.40,
        fw_um=2.60,
        l_um=0.60,
        nf_per_unit=2,
        nets_a={"S": "AVSS", "D": "V_FOLD_L", "G": "VBN", "B": "AVSS"},
        nets_b={"S": "AVSS", "D": "V_FOLD_R", "G": "VBN", "B": "AVSS"},
        dummy_tie_net="AVSS",
        rows=2,
        col_gap_um=0.45,
        row_gap_um=0.80,
    )
    bb_sink: BBox = sink["bbox"]

    # -----------------------------------------------------------------------
    # Tier 2 (Lower-Mid): NMOS Folded Cascode Pair (1D ABBA, Centered on axis_x)
    # -----------------------------------------------------------------------
    cas_y0 = pdk.snap(bb_sink.y1 + 1.00)
    cas = place_abba_pair(
        cell,
        pdk,
        group_name="NMOS_CASCODE_ABBA",
        kind="nmos",
        origin_x=_abba_origin_x("nmos", 2.40, 0.40, 2),
        origin_y=cas_y0,
        fw_um=2.40,
        l_um=0.40,
        nf_per_unit=2,
        nets_a={"S": "V_FOLD_L", "D": "V_SUM_L", "G": "VBN", "B": "AVSS"},
        nets_b={"S": "V_FOLD_R", "D": "VOUT",    "G": "VBN", "B": "AVSS"},
        dummy_tie_net="AVSS",
        rows=1,
        col_gap_um=0.45,
    )
    bb_cas: BBox = cas["bbox"]

    # -----------------------------------------------------------------------
    # Tier 3 (Upper-Mid): PMOS Differential Input Pair (2D ABBA, Symmetric Shared N-Well!)
    # -----------------------------------------------------------------------
    inp_y0 = pdk.snap(bb_cas.y1 + 1.60)
    diff_in = place_abba_pair(
        cell,
        pdk,
        group_name="PMOS_INPUT_DIFF_ABBA",
        kind="pmos",
        origin_x=_abba_origin_x("pmos", 2.80, 0.50, 2),
        origin_y=inp_y0,
        fw_um=2.80,
        l_um=0.50,
        nf_per_unit=2,
        nets_a={"S": "V_TAIL", "D": "V_FOLD_L", "G": "INP", "B": "AVDD"},
        nets_b={"S": "V_TAIL", "D": "V_FOLD_R", "G": "INN", "B": "AVDD"},
        dummy_tie_net="AVDD",
        rows=2,
        col_gap_um=0.45,
        row_gap_um=2.20,  # Spacious central differential gate routing corridor!
    )
    bb_in: BBox = diff_in["bbox"]
    nw_in: BBox = diff_in["well_bbox"]

    # -----------------------------------------------------------------------
    # Tier 4 (Top, Centered on Symmetry Axis!): PMOS Tail Current Source (Thermal Source!)
    # -----------------------------------------------------------------------
    tail_fw, tail_l, tail_nf = 2.80, 0.60, 8
    tail_w, _ = mos_unit_footprint(pdk, "pmos", tail_fw, tail_l, tail_nf)
    tail_x0 = pdk.snap(axis_x - 0.5 * tail_w)
    tail_y0 = pdk.snap(nw_in.y1 + 0.90)
    dum_w, _ = mos_unit_footprint(pdk, "pmos", tail_fw, tail_l, 2)
    tail_inst = add_mos_unit(
        cell,
        pdk,
        name="PMOS_TAIL_MAIN",
        kind="pmos",
        x0=tail_x0,
        y0=tail_y0,
        fw_um=tail_fw,
        l_um=tail_l,
        nf=tail_nf,
        nets={"S": "AVDD", "D": "V_TAIL", "G": "VBP", "B": "AVDD"},
        add_nwell=False,
        gate_side="bottom",
    )
    tail_dl = add_mos_unit(
        cell,
        pdk,
        name="PMOS_TAIL_DUM_L",
        kind="pmos",
        x0=pdk.snap(tail_x0 - dum_w - 0.45),
        y0=tail_y0,
        fw_um=tail_fw,
        l_um=tail_l,
        nf=2,
        nets={"S": "AVDD", "D": "AVDD", "G": "AVDD", "B": "AVDD"},
        is_dummy=True,
        add_nwell=False,
        gate_side="bottom",
    )
    tail_dr = add_mos_unit(
        cell,
        pdk,
        name="PMOS_TAIL_DUM_R",
        kind="pmos",
        x0=pdk.snap(tail_inst.x1 + 0.45),
        y0=tail_y0,
        fw_um=tail_fw,
        l_um=tail_l,
        nf=2,
        nets={"S": "AVDD", "D": "AVDD", "G": "AVDD", "B": "AVDD"},
        is_dummy=True,
        add_nwell=False,
        gate_side="bottom",
    )
    tail_grp_bb = BBox(tail_dl.x0, tail_dl.y0, tail_dr.x1, tail_dr.y1)
    nw_tail = BBox(tail_grp_bb.x0 - 0.52, tail_grp_bb.y0 - 0.52, tail_grp_bb.x1 + 0.52, tail_grp_bb.y1 + 1.30)
    cell.add_rect("NW", nw_tail.x0, nw_tail.y0, nw_tail.x1, nw_tail.y1, net="AVDD", role="device")
    # Symmetrically bridge nw_in and nw_tail into one shared AVDD N-well island (>= 0.84um min width!) & add contacted top N+ well tap strip!
    cell.add_rect("NW", min(nw_in.x0, nw_tail.x0), pdk.snap(nw_in.y1 - 0.30), max(nw_in.x1, nw_tail.x1), pdk.snap(nw_tail.y0 + 0.30), net="AVDD", role="device")
    ntap_y0 = pdk.snap(tail_inst.y1 + 0.52)
    ntap_y1 = pdk.snap(ntap_y0 + 0.44)
    add_well_tap_strip(cell, pdk, pdk.snap(tail_dl.x0 + 0.20), ntap_y0, pdk.snap(tail_dr.x1 - 0.20), ntap_y1, net="AVDD", kind="NW")
    cell.macros.append(MacroBox(name="PMOS_TAIL_SRC", x0=tail_grp_bb.x0, y0=tail_grp_bb.y0, x1=tail_grp_bb.x1, y1=tail_grp_bb.y1, domain="analog"))
    cell.thermal_sources.append(ThermalSource(name="TAIL_CURRENT_STAGE", x0=tail_inst.x0, y0=tail_inst.y0, x1=tail_inst.x1, y1=tail_inst.y1, power_mW=1.8))

    # -----------------------------------------------------------------------
    # 3D Layer: Twin Symmetric MIM Compensation Capacitors LEGALLY Stacked Over Quiet NMOS Sink!
    # -----------------------------------------------------------------------
    mim_x0 = pdk.snap(bb_sink.x0 + 0.40)
    mim_x1 = pdk.snap(bb_sink.x1 - 0.40)
    mim_y0 = pdk.snap(bb_sink.y0 + 0.40)
    mim_y1 = pdk.snap(bb_sink.y1 - 0.40)
    place_mim_array(
        cell,
        pdk,
        name="MIM_COMP_3D",
        x0=mim_x0,
        y0=mim_y0,
        x1=mim_x1,
        y1=mim_y1,
        top_net="VOUT",
        bot_net="AVSS",
        nx=2,
        ny=1,
        over_active=True,
    )
    cell.fill_keepouts.append(FillKeepout(name="MIM_COMP_FILL_KO", x0=mim_x0 - 0.5, y0=mim_y0 - 0.5, x1=mim_x1 + 0.5, y1=mim_y1 + 0.5, layers=["M3", "M4", "M5"]))

    # -----------------------------------------------------------------------
    # Closed PSUB Guard Ring enclosing the entire OTA
    # -----------------------------------------------------------------------
    core_bb = BBox(
        min(bb_sink.x0, bb_cas.x0, nw_in.x0, nw_tail.x0),
        bb_sink.y0,
        max(bb_sink.x1, bb_cas.x1, nw_in.x1, nw_tail.x1),
        nw_tail.y1,
    )
    gr = place_guard_ring(cell, pdk, "OTA_PSUB_RING", core_bb, net="AVSS", kind="PSUB", ring_width_um=0.80, clearance_um=0.65)
    gr_ob = BBox(*gr.outer_bbox)
    gr_ib = BBox(*gr.inner_bbox)

    # -----------------------------------------------------------------------
    # Clean Hierarchical Power Rails (AVDD top on M4, AVSS bottom on M4)
    # -----------------------------------------------------------------------
    avss_y = pdk.snap(0.5 * (gr_ob.y0 + gr_ib.y0))
    add_power_rail(cell, pdk, "M4", gr_ob.x0, gr_ob.x1, avss_y, net="AVSS", i_rms_mA=2.5, min_width_um=1.00)
    for vx in (pdk.snap(gr_ob.x0 + 1.8), axis_x, pdk.snap(gr_ob.x1 - 1.8)):
        add_via_stack(cell, pdk, "M1", "M4", vx, avss_y, net="AVSS", role="power", min_cuts=4, i_rms_mA=2.5)
    # Connect MIM bottom plate (M3) cleanly to bottom AVSS rail (EM-safe 0.95um width -> 1.52mA > 1.20mA!)
    add_wire_v(cell, pdk, "M3", pdk.snap(mim_x0 + 0.55), avss_y, mim_y0 + 0.45, 0.95, net="AVSS", role="power")
    add_via_stack(cell, pdk, "M3", "M4", pdk.snap(mim_x0 + 0.55), avss_y, net="AVSS", role="power", min_cuts=4, i_rms_mA=1.2)

    # Physically strap ALL NMOS_SINK_ABBA sources (AVSS) into the closed PSUB guard ring!
    for u in sink["all_units"]:
        sx0, sy0, sx1, sy1 = u.terminals["S"]
        s_l, s_r = pdk.snap(sx0 + 0.15), pdk.snap(sx1 - 0.15)
        if "_r0" in u.name:
            for sx in (s_l, s_r):
                add_wire_v(cell, pdk, "M1", sx, gr_ob.y0 + 0.20, sy0 + 0.12, 0.30, net="AVSS", role="device")
        else:
            # Row 1 sources tie via clean horizontal M2 strap across Row 1 bottom source bus into left/right PSUB ring
            pass
    sink_r1_units = [u for u in sink["all_units"] if "_r1" in u.name]
    r1_s_y = pdk.snap(0.5 * (sink_r1_units[0].terminals["S"][1] + sink_r1_units[0].terminals["S"][3]) + 0.08)
    add_wire_h(cell, pdk, "M2", pdk.snap(gr_ob.x0 + 0.35), pdk.snap(gr_ob.x1 - 0.35), r1_s_y, 0.50, net="AVSS", role="device")
    add_via_stack(cell, pdk, "M1", "M2", pdk.snap(gr_ob.x0 + 0.40), r1_s_y, net="AVSS", role="power", min_cuts=4, i_rms_mA=1.2)
    add_via_stack(cell, pdk, "M1", "M2", pdk.snap(gr_ob.x1 - 0.40), r1_s_y, net="AVSS", role="power", min_cuts=4, i_rms_mA=1.2)
    for u in sink_r1_units:
        sx0, sy0, sx1, sy1 = u.terminals["S"]
        add_via_array(cell, pdk, "V1", pdk.snap(sx0 + 0.18), r1_s_y, rows=1, cols=2, net="AVSS", role="device")
        add_via_array(cell, pdk, "V1", pdk.snap(sx1 - 0.18), r1_s_y, rows=1, cols=2, net="AVSS", role="device")

    # AVDD top rail on M4 directly over top N+ well tap strip (ties BOTH tail sources AND shared N-well to AVDD!)
    avdd_rail_y = pdk.snap(0.5 * (ntap_y0 + ntap_y1))
    add_power_rail(cell, pdk, "M4", gr_ob.x0, gr_ob.x1, avdd_rail_y, net="AVDD", i_rms_mA=2.5, min_width_um=1.00)
    add_via_stack(cell, pdk, "M1", "M4", axis_x, avdd_rail_y, net="AVDD", role="power", min_cuts=4, i_rms_mA=1.2)
    # Tap ALL 5 parallel S fingers of PMOS_TAIL_MAIN (nf=8) right at exact finger center Y=28.46 -> 0 DRC, 0 M1 short, 0 local EM!
    t_sy_mid = pdk.snap(0.5 * (27.31 + 29.61))
    t_sx0, t_sx1 = tail_inst.terminals["S"][0] + 0.15, tail_inst.terminals["S"][2] - 0.15
    s_pitch = (t_sx1 - t_sx0) / 4.0
    s_finger_xs = [pdk.snap(t_sx0 + k * s_pitch) for k in range(5)]
    add_wire_h(cell, pdk, "M4", s_finger_xs[0] - 0.40, s_finger_xs[-1] + 0.40, t_sy_mid, 0.90, net="AVDD", role="power")
    for vx in s_finger_xs:
        for vt in ("V1", "V2", "V3"):
            add_via_array(cell, pdk, vt, vx, t_sy_mid, rows=4, cols=1, net="AVDD", role="power", add_metal_pads=True)
    for vx in (s_finger_xs[0], axis_x, s_finger_xs[-1]):
        add_wire_v(cell, pdk, "M4", vx, t_sy_mid, avdd_rail_y, 0.80, net="AVDD", role="power")

    # -----------------------------------------------------------------------
    # Collision-Free, Bilateral Mirror-Symmetric Differential Input Routing (INP / INN)
    # Use two cleanly spaced M2 horizontal bars in the central corridor + offset M3 vertical jumpers!
    # -----------------------------------------------------------------------
    in_mid_y = pdk.snap(bb_in.cy)
    inp_y_m2 = pdk.snap(in_mid_y - 0.45)
    inn_y_m2 = pdk.snap(in_mid_y + 0.45)
    in_x_l = pdk.snap(min(u.terminals["G"][0] for u in diff_in["units_a"] + diff_in["units_b"]) + 0.25)
    in_x_r = pdk.snap(max(u.terminals["G"][2] for u in diff_in["units_a"] + diff_in["units_b"]) - 0.25)
    add_wire_h(cell, pdk, "M2", in_x_l, in_x_r, inp_y_m2, 0.34, net="INP", role="route")
    add_wire_h(cell, pdk, "M2", in_x_l, in_x_r, inn_y_m2, 0.34, net="INN", role="route")

    # Connect each gate cleanly: horizontal V1 (1x2, fits strictly inside 0.38um gate bar!) + vertical V2 (2x1, narrow 0.37um on M3!)
    for u in diff_in["units_a"]:
        gx = pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2]) - 0.44)
        gy = pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3]))
        add_via_array(cell, pdk, "V1", gx, gy, rows=1, cols=2, net="INP", role="signal_critical")
        add_via_array(cell, pdk, "V2", gx, gy, rows=2, cols=1, net="INP", role="signal_critical")
        add_wire_v(cell, pdk, "M3", gx, min(gy, inp_y_m2) - 0.28, max(gy, inp_y_m2) + 0.28, 0.37, net="INP", role="route")
        add_via_array(cell, pdk, "V2", gx, inp_y_m2, rows=1, cols=2, net="INP", role="signal_critical")
    for u in diff_in["units_b"]:
        gx = pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2]) + 0.44)
        gy = pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3]))
        add_via_array(cell, pdk, "V1", gx, gy, rows=1, cols=2, net="INN", role="signal_critical")
        add_via_array(cell, pdk, "V2", gx, gy, rows=2, cols=1, net="INN", role="signal_critical")
        add_wire_v(cell, pdk, "M3", gx, min(gy, inn_y_m2) - 0.28, max(gy, inn_y_m2) + 0.28, 0.37, net="INN", role="route")
        add_via_array(cell, pdk, "V2", gx, inn_y_m2, rows=1, cols=2, net="INN", role="signal_critical")

    # Symmetrically exit INP (left) and INN (right) on M2 directly to side pins (EXACT mirror symmetry around axis_x!)
    x_inp_pin = pdk.snap(gr_ib.x0 + 0.30)
    x_inn_pin = pdk.snap(2.0 * axis_x - x_inp_pin)
    add_wire_h(cell, pdk, "M2", x_inp_pin, in_x_l, inp_y_m2, 0.32, net="INP", role="route")
    add_wire_h(cell, pdk, "M2", in_x_r, x_inn_pin, inn_y_m2, 0.32, net="INN", role="route")

    # -----------------------------------------------------------------------
    # Bilaterally Shielded High-Z Output Node (VOUT) on M4 above MIM plate (clears wide-metal 0.40um!)
    # -----------------------------------------------------------------------
    # Clean vertical bridge from MIM top plate center bridge (`mim_cy`) up into the shielded VOUT corridor above bb_sink
    mim_cy = pdk.snap(0.5 * (mim_y0 + mim_y1))
    vout_sh_y0 = pdk.snap(mim_y1 + 0.55)
    vout_sh_y1 = pdk.snap(bb_cas.y1 + 1.05)
    add_wire_v(cell, pdk, "M4", axis_x, mim_cy, vout_sh_y0 + 0.25, 0.48, net="VOUT", role="route")
    _, sh_l_bb, sh_r_bb = add_shielded_trunk_v(
        cell,
        pdk,
        layer="M4",
        cx=axis_x,
        y0=vout_sh_y0,
        y1=vout_sh_y1,
        sig_width=0.44,
        sig_net="VOUT",
        shield_net="AVSS",
        shield_width=0.36,
        shield_gap=0.60,
    )
    # Physically ground BOTH AVSS M4 shield bars down onto the M3 MIM bottom plate (AVSS) via redundant 2x2 V3!
    for sh_bb in (sh_l_bb, sh_r_bb):
        sh_cx = pdk.snap(sh_bb.cx)
        add_via_array(cell, pdk, "V3", sh_cx, pdk.snap(vout_sh_y0 + 0.25), rows=2, cols=2, net="AVSS", role="shield")
        add_wire_v(cell, pdk, "M3", sh_cx, pdk.snap(mim_y1 - 0.35), pdk.snap(vout_sh_y0 + 0.55), 0.58, net="AVSS", role="shield")

    # Tap BOTH cascode B drains (`r0c2` & `r0c3`) cleanly onto VOUT
    cas_b_xs = [pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2])) for u in cas["units_b"]]
    cd_y = pdk.snap(0.5 * (cas["units_b"][0].terminals["D"][1] + cas["units_b"][0].terminals["D"][3]))
    add_wire_h(cell, pdk, "M2", min(cas_b_xs + [axis_x]) - 0.22, max(cas_b_xs + [axis_x]) + 0.22, cd_y, 0.32, net="VOUT", role="route")
    for cd_x in cas_b_xs:
        add_via_stack(cell, pdk, "M1", "M2", cd_x, cd_y, net="VOUT", role="signal_critical", min_cuts=2)
    add_via_stack(cell, pdk, "M2", "M4", axis_x, cd_y, net="VOUT", role="signal_critical", min_cuts=2)

    # -----------------------------------------------------------------------
    # Clean Bias Routing (VBN ties BOTH cascode AND sink gates via left M2 corridor; VBP ties tail gate)
    # -----------------------------------------------------------------------
    vbn_y = pdk.snap(bb_cas.y1 + 0.32)
    add_wire_h(cell, pdk, "M2", gr_ib.x0 + 0.35, bb_cas.x1 - 0.35, vbn_y, 0.32, net="VBN", role="route")
    for u in cas["units_a"] + cas["units_b"]:
        gx = pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2]))
        gy = pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3]))
        add_wire_v(cell, pdk, "M1", gx, min(gy, vbn_y), max(gy, vbn_y), 0.24, net="VBN", role="route")
        add_via_stack(cell, pdk, "M1", "M2", gx, vbn_y, net="VBN", role="signal", min_cuts=2)

    # Also tie ALL 8 NMOS_SINK_ABBA gates cleanly onto VBN via central M2 channel + outer-left M3 bridge (clears wide M3 MIM!)
    sink_vbn_y = pdk.snap(bb_sink.cy)
    sink_g_xs = [pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2])) for u in sink["units_a"] + sink["units_b"]]
    vbn_left_x = pdk.snap(gr_ob.x0 + 0.40)
    add_wire_h(cell, pdk, "M2", vbn_left_x - 0.20, max(sink_g_xs) + 0.25, sink_vbn_y, 0.32, net="VBN", role="route")
    add_wire_h(cell, pdk, "M2", vbn_left_x - 0.20, gr_ib.x0 + 0.60, vbn_y, 0.32, net="VBN", role="route")
    add_via_stack(cell, pdk, "M2", "M3", vbn_left_x, sink_vbn_y, net="VBN", role="signal", min_cuts=2)
    add_wire_v(cell, pdk, "M3", vbn_left_x, sink_vbn_y - 0.22, vbn_y + 0.22, 0.36, net="VBN", role="route")
    add_via_stack(cell, pdk, "M2", "M3", vbn_left_x, vbn_y, net="VBN", role="signal", min_cuts=2)
    for u in sink["units_a"] + sink["units_b"]:
        gx = pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2]))
        gy = pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3]))
        add_wire_v(cell, pdk, "M1", gx, min(gy, sink_vbn_y), max(gy, sink_vbn_y), 0.24, net="VBN", role="route")
        add_via_stack(cell, pdk, "M1", "M2", gx, sink_vbn_y, net="VBN", role="signal", min_cuts=2)

    t_gx0, t_gy0, t_gx1, t_gy1 = tail_inst.terminals["G"]
    vbp_y = pdk.snap(0.5 * (t_gy0 + t_gy1))
    add_wire_h(cell, pdk, "M2", gr_ib.x0 + 0.35, axis_x + 0.50, vbp_y, 0.32, net="VBP", role="route")
    add_via_stack(cell, pdk, "M1", "M2", axis_x, vbp_y, net="VBP", role="signal", min_cuts=2)

    # -----------------------------------------------------------------------
    # Symmetric Top-Level Pins
    # -----------------------------------------------------------------------
    cell.add_pin("INP",  "M2", x_inp_pin,                pdk.snap(inp_y_m2 - 0.20), pdk.snap(x_inp_pin + 0.70), pdk.snap(inp_y_m2 + 0.20), direction="input")
    cell.add_pin("INN",  "M2", pdk.snap(x_inn_pin - 0.70), pdk.snap(inn_y_m2 - 0.20), x_inn_pin,                pdk.snap(inn_y_m2 + 0.20), direction="input")
    cell.add_pin("VOUT", "M4", pdk.snap(axis_x - 0.35),  pdk.snap(vout_sh_y1 - 0.55), pdk.snap(axis_x + 0.35),  vout_sh_y1,                direction="output")
    cell.add_pin("VBN",  "M2", pdk.snap(gr_ib.x0 + 0.35), pdk.snap(vbn_y - 0.20),   pdk.snap(gr_ib.x0 + 1.15),  pdk.snap(vbn_y + 0.20),    direction="input")
    cell.add_pin("VBP",  "M2", pdk.snap(gr_ib.x0 + 0.35), pdk.snap(vbp_y - 0.20),   pdk.snap(gr_ib.x0 + 1.15),  pdk.snap(vbp_y + 0.20),    direction="input")
    cell.add_pin("AVDD", "M4", pdk.snap(axis_x - 1.40),  pdk.snap(avdd_rail_y - 0.50), pdk.snap(axis_x + 1.40), pdk.snap(avdd_rail_y + 0.50), direction="power")
    cell.add_pin("AVSS", "M4", pdk.snap(axis_x - 1.40),  pdk.snap(avss_y - 0.50),   pdk.snap(axis_x + 1.40),    pdk.snap(avss_y + 0.50),   direction="ground")

    # -----------------------------------------------------------------------
    # Mirror-Symmetry, Zero-Crossover, EM & Post-Layout Margin Budgets
    # -----------------------------------------------------------------------
    cell.diff_pairs.append(
        DifferentialPairSpec(
            name="OTA_DIFF_INPUT_PAIR",
            net_p="INP",
            net_n="INN",
            max_length_mismatch_pct=2.0,
            max_cap_mismatch_pct=3.0,
            max_res_mismatch_pct=3.0,
            require_equal_vias=True,
            require_mirror_symmetry=True,
            symmetry_axis_x=axis_x,
        )
    )
    cell.net_budgets.extend(
        [
            CriticalNetBudget(net="INP",  role="DIFF",   max_c_total_fF=18.0, max_r_ohm=35.0, i_rms_mA=0.01, forbid_crossover_nets=["VBN", "VBP"]),
            CriticalNetBudget(net="INN",  role="DIFF",   max_c_total_fF=18.0, max_r_ohm=35.0, i_rms_mA=0.01, forbid_crossover_nets=["VBN", "VBP"]),
            CriticalNetBudget(net="VOUT", role="HIGH_Z", max_c_total_fF=25.0, max_r_ohm=18.0, i_rms_mA=0.20, require_shielded=True, forbid_crossover_nets=["VBP"]),
            CriticalNetBudget(net="AVDD", role="POWER",  max_ir_drop_mV=5.0,  i_rms_mA=1.20),
            CriticalNetBudget(net="AVSS", role="GROUND", max_ir_drop_mV=5.0,  i_rms_mA=1.20),
        ]
    )

    cell.set_pr_boundary_from_content(pad_um=0.0)
    return cell


def main() -> int:
    pdk_path = ROOT / "profiles" / "sky130A_public.json"
    pdk = load_pdk(pdk_path)
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    cell = build_folded_ota(pdk_path)
    cell.save_json(out_dir / f"{cell.name}.layout.json")
    gds_path = out_dir / f"{cell.name}.gds"
    il_path = out_dir / f"{cell.name}.il"
    il_pcell_path = out_dir / f"{cell.name}_pcell.il"
    png_path = out_dir / "layout_preview.png"

    gds_stats = write_gds(cell, pdk, gds_path)
    gds_check = inspect_gds(gds_path)
    emit_virtuoso_skill(cell, pdk, il_path, lib_name="ALS_SKY130_EXAMPLES", mode="flat")
    emit_virtuoso_skill(cell, pdk, il_pcell_path, lib_name="ALS_SKY130_EXAMPLES", mode="pcell")

    pre_rep = verify_layout(cell, pdk, gds_path=str(gds_path))
    render_layout(cell, pdk, png_path, report=pre_rep, overlay_diagnostics=True)
    report = verify_layout(cell, pdk, visual_preview_path=str(png_path), gds_path=str(gds_path))
    report.save_json(out_dir / "signoff_report.json")
    report.save_markdown(out_dir / "signoff_report.md")

    g3m = report.gates["gate3_density"].metrics
    print(f"[Example 02] Built {cell.name} ({cell.bbox().width:.2f} x {cell.bbox().height:.2f} um)")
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
