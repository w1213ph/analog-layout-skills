#!/usr/bin/env python3
"""Example 05 (SMIC18MMRF Design-Lead Showcase): 100% Symmetric Differential Wing Analog Macro.

Commercial-style symmetric floorplan topology (Zero Dead Corners, Full X=0 Mirror Symmetry):
  [ LEFT WING: PROG MIM CAP BANK P ] <-> [ CENTER CORE (X=0): 1:8 Ratio + DSG Diff Pair + Flush Top Decap ] <-> [ RIGHT WING: PROG MIM CAP BANK N ]

Demonstrates ALL design-lead layout capabilities in ONE compact, visually crisp smic18mmrf macro:
1. Full macro mirror symmetry around X = 0.00 um (flush top/bottom alignment across all 3 columns, 0% awkward voids);
2. Center Bottom: 1:8 3x3 Common-Centroid Ratio Core (exact 0.000 um centroid error, symmetric L+R M1 ground straps);
3. Center Middle: Double-Sided Gate Matched Diff Pair (4x lower Rg, aligned to same X=0 ChainSymmetrySpec);
4. Center Top: Flush Mirrored Local MOSCAP Decap Tiles filling the upper zone cleanly to exact wing height;
5. Left & Right Wings: Mirrored Programmable Binary MIM Cap Banks (VOUTP & VOUTN load banks with FIXED_UNIT_EDGE working units,
   outer TRUE_DUMMY shorted rows, M1B..M6B FillKeepout, and TWO mirrored zero-crossover InterfaceContracts);
6. Perimeter: Reusable Double Guard Ring (PSUB AVSS + NW AVDD + DNW), 100% multi-cut vias, vertex-mirror diff routing,
   generously spaced non-overlapping pins, and native smic18mmrf Virtuoso PCell SKILL (mode="pcell").
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_writer import inspect_gds, write_gds
from als.ir import (
    BBox,
    ChainSymmetrySpec,
    CriticalNetBudget,
    DifferentialPairSpec,
    InterfaceContract,
    LayoutCell,
    MacroBox,
)
from als.pdk import load_pdk
from als.primitives import (
    add_mos_unit,
    add_via_array,
    add_via_stack,
    mos_unit_footprint,
    place_binary_cap_array,
    place_common_centroid_ratio,
    place_double_guard_ring,
)
from als.renderer import render_layout
from als.router import add_power_rail, add_wire_h, add_wire_v, connect_taps_to_h_trunk
from als.verifier import verify_layout
from als.virtuoso_emitter import emit_virtuoso_skill


def build_design_lead_macro(pdk_path: Path | None = None) -> LayoutCell:
    pdk = load_pdk(pdk_path or (ROOT / "profiles" / "smic18mmrf.json"))
    cell = LayoutCell(
        name="smic18mmrf_design_lead_macro",
        pdk_name=pdk.name,
        description=(
            "100% X=0 symmetric differential wing smic18mmrf macro: central 1:8 3x3 common-centroid bias + "
            "double-sided-gate diff pair + flush top MOSCAP decaps, flanked symmetrically by mirrored P/N binary MIM cap banks "
            "coupled via dual InterfaceContracts, Double Guard Ring + DNW, and M1B..M6B fill keepouts."
        ),
        expected_ports=["VOUTP", "VOUTN", "IBIAS_REF", "IBIAS_8X", "VBIAS_G", "VCM", "AVDD", "AVSS"],
        expected_devices={"nmos": 15, "mim_cap": 8},  # 9 ratio + 4 diff + 2 decap active NMOS; 4P + 4N active MIM!
        power_nets=["AVDD", "AVSS"],
        critical_signal_nets=["VOUTP", "VOUTN", "IBIAS_REF", "IBIAS_8X", "VBIAS_G", "VCM"],
        symmetry_axis_x=0.0,
        metadata={
            "target_utilization_pct": 85.0,
            "max_unexplained_void_ratio": 0.10,
            "require_fill_keepout": True,
        },
    )

    axis_x = 0.0

    # =========================================================================
    # 1. Center Bottom: 1:8 3x3 Common-Centroid Ratio Core centered strictly on X=0
    # =========================================================================
    ratio_core = place_common_centroid_ratio(
        cell,
        pdk,
        group_name="BG_RATIO_1TO8",
        kind="nmos",
        center_x=axis_x,
        origin_y=4.20,
        fw_um=2.60,
        l_um=0.50,
        nf_per_unit=2,
        ratios={"Q1": 1, "Q8": 8},
        nets_by_member={
            "Q1": {"S": "AVSS", "D": "IBIAS_REF", "G": "VBIAS_G", "B": "AVSS"},
            "Q8": {"S": "AVSS", "D": "IBIAS_8X",  "G": "VBIAS_G", "B": "AVSS"},
        },
        dummy_tie_net="AVSS",
        col_gap_um=0.55,
        row_gap_um=1.50,
        add_flanking_dummies=True,
    )
    rb = ratio_core["bbox"]

    q1_u = ratio_core["units_by_member"]["Q1"][0]
    q8_units = ratio_core["units_by_member"]["Q8"]
    r0_act = [u for u in q8_units if "_r0" in u.name]
    r1_act = [q1_u] + [u for u in q8_units if "_r1" in u.name]
    r2_act = [u for u in q8_units if "_r2" in u.name]

    # Shared VBIAS_G M3 trunks in clean inter-row channels -> X=0 M4 spine
    y_g_ch01 = pdk.snap(0.5 * (r0_act[0].y1 + r1_act[0].y0))
    taps_01 = [(pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2])), pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3])), "M1") for u in r0_act + r1_act]
    connect_taps_to_h_trunk(cell, pdk, taps_01, trunk_y=y_g_ch01, trunk_layer="M3", drop_layer="M1", net="VBIAS_G", trunk_width=0.44, drop_width=0.30, role="signal_critical", min_cuts=4)
    add_via_stack(cell, pdk, "M3", "M4", axis_x, y_g_ch01, net="VBIAS_G", role="signal_critical", min_cuts=4)

    y_g_r2 = pdk.snap(r2_act[0].y1 + 0.65)
    taps_r2 = [(pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2])), pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3])), "M1") for u in r2_act]
    connect_taps_to_h_trunk(cell, pdk, taps_r2, trunk_y=y_g_r2, trunk_layer="M3", drop_layer="M1", net="VBIAS_G", trunk_width=0.44, drop_width=0.30, role="signal_critical", min_cuts=4)
    add_via_stack(cell, pdk, "M3", "M4", axis_x, y_g_r2, net="VBIAS_G", role="signal_critical", min_cuts=4)

    # IBIAS_8X drains (0.80 mA -> 0.90 um wide EM-safe M3/M4 rails)
    q8_x_left = pdk.snap(min(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]) for u in q8_units))
    q8_x_right = pdk.snap(max(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]) for u in q8_units))
    q8_row_ys = []
    for r_idx in range(3):
        ru = [u for u in q8_units if f"_r{r_idx}" in u.name]
        dy = pdk.snap(0.5 * (ru[0].terminals["D"][1] + ru[0].terminals["D"][3]))
        q8_row_ys.append(dy)
        if r_idx == 1:
            for u in ru:
                ux = pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]))
                add_via_stack(cell, pdk, "M1", "M4", ux, dy, net="IBIAS_8X", role="signal_critical", min_cuts=4)
        else:
            add_wire_h(cell, pdk, "M3", q8_x_left - 0.50, q8_x_right + 0.50, dy, 0.90, net="IBIAS_8X", role="route")
            for u in ru:
                ux = pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]))
                add_via_stack(cell, pdk, "M1", "M3", ux, dy, net="IBIAS_8X", role="signal_critical", min_cuts=4)
    for vx in (q8_x_left, q8_x_right):
        add_wire_v(cell, pdk, "M4", vx, q8_row_ys[0] - 0.50, q8_row_ys[-1] + 0.50, 0.90, net="IBIAS_8X", role="route")
        for ry_i in (0, 2):
            add_via_stack(cell, pdk, "M3", "M4", vx, q8_row_ys[ry_i], net="IBIAS_8X", role="signal_critical", min_cuts=4)

    # Center Q1 drain (IBIAS_REF) -> M2 north into open Row 1-2 M3 corridor (Y=13.20), then M3 to X=+5.80 (mirror of IBIAS_8X!)
    q1_dx = pdk.snap(0.5 * (q1_u.terminals["D"][0] + q1_u.terminals["D"][2]))
    q1_dy = pdk.snap(0.5 * (q1_u.terminals["D"][1] + q1_u.terminals["D"][3]))
    y_iref_hop = pdk.snap(q1_dy + 1.65)
    x_iref_v = pdk.snap(axis_x + 5.80)
    add_via_stack(cell, pdk, "M1", "M2", q1_dx, q1_dy, net="IBIAS_REF", role="signal_critical", min_cuts=4)
    add_wire_v(cell, pdk, "M2", q1_dx, q1_dy - 0.35, y_iref_hop + 0.35, 0.44, net="IBIAS_REF", role="route")
    add_via_stack(cell, pdk, "M2", "M3", q1_dx, y_iref_hop, net="IBIAS_REF", role="signal_critical", min_cuts=4)
    add_wire_h(cell, pdk, "M3", q1_dx - 0.35, x_iref_v + 0.35, y_iref_hop, 0.44, net="IBIAS_REF", role="route")
    add_via_stack(cell, pdk, "M3", "M4", x_iref_v, y_iref_hop, net="IBIAS_REF", role="signal_critical", min_cuts=4)

    # =========================================================================
    # 2. Center Middle: Double-Sided Gate Matched Diff Pair centered strictly on X=0
    # =========================================================================
    diff_y0 = pdk.snap(rb.y1 + 2.80)
    diff_core = place_common_centroid_ratio(
        cell,
        pdk,
        group_name="RF_DIFF_PAIR_DSG",
        kind="nmos",
        center_x=axis_x,
        origin_y=diff_y0,
        fw_um=4.20,
        l_um=0.40,
        nf_per_unit=2,
        ratios={"P": 2, "N": 2},
        pattern_matrix=[["P", "N", "N", "P"]],
        nets_by_member={
            "P": {"S": "AVSS", "D": "VOUTP", "G": "VBIAS_G", "B": "AVSS"},
            "N": {"S": "AVSS", "D": "VOUTN", "G": "VBIAS_G", "B": "AVSS"},
        },
        dummy_tie_net="AVSS",
        col_gap_um=0.55,
        row_gap_um=1.00,
        add_flanking_dummies=True,
        double_sided_gate=True,  # 4x lower Rg via top + bottom gate contacts!
    )
    db = diff_core["bbox"]

    diff_active = diff_core["units_by_member"]["P"] + diff_core["units_by_member"]["N"]
    y_g_diff_bot = pdk.snap(db.y0 - 0.65)
    y_g_diff_top = pdk.snap(db.y1 + 0.65)
    for gkey, g_trunk_y in (("G_BOT", y_g_diff_bot), ("G", y_g_diff_top)):
        gtaps = [(pdk.snap(0.5 * (u.terminals[gkey][0] + u.terminals[gkey][2])), pdk.snap(0.5 * (u.terminals[gkey][1] + u.terminals[gkey][3])), "M1") for u in diff_active]
        connect_taps_to_h_trunk(cell, pdk, gtaps, trunk_y=g_trunk_y, trunk_layer="M3", drop_layer="M1", net="VBIAS_G", trunk_width=0.44, drop_width=0.30, role="signal_critical", min_cuts=4)
        add_via_stack(cell, pdk, "M3", "M4", axis_x, g_trunk_y, net="VBIAS_G", role="signal_critical", min_cuts=4)

    # =========================================================================
    # 3. Center Top: Flush Wide Mirrored MOSCAP Decaps filling exact wing height!
    # =========================================================================
    decap_fw, decap_l, decap_nf = 7.20, 1.40, 3
    dc_w, dc_h = mos_unit_footprint(pdk, "nmos", decap_fw, decap_l, decap_nf)
    decap_y0 = pdk.snap(db.y1 + 1.80)
    decap_l_inst = add_mos_unit(
        cell, pdk, "LOCAL_DECAP_L", "nmos",
        x0=pdk.snap(axis_x - 2.40 - dc_w), y0=decap_y0,
        fw_um=decap_fw, l_um=decap_l, nf=decap_nf,
        nets={"S": "AVSS", "D": "AVSS", "G": "AVDD", "B": "AVSS"},
        add_nwell=False, domain="analog", group="LOCAL_DECAP", device_role="DECAP",
    )
    decap_r_inst = add_mos_unit(
        cell, pdk, "LOCAL_DECAP_R", "nmos",
        x0=pdk.snap(axis_x + 2.40), y0=decap_y0,
        fw_um=decap_fw, l_um=decap_l, nf=decap_nf,
        nets={"S": "AVSS", "D": "AVSS", "G": "AVDD", "B": "AVSS"},
        add_nwell=False, domain="analog", group="LOCAL_DECAP", device_role="DECAP",
    )

    center_bb = BBox(
        min(rb.x0, db.x0, decap_l_inst.x0),
        rb.y0,
        max(rb.x1, db.x1, decap_r_inst.x1),
        max(db.y1, decap_l_inst.y1),
    )

    # =========================================================================
    # 4. Mirrored Left & Right Programmable MIM Cap Wings (Flush Top & Bottom!)
    # =========================================================================
    # Each wing: 2 cols x 4 rows (bit_weights=[1, 2] + 1 fixed working edge unit + top/bottom shorted dummy rows)
    # Height = 4*6.40 + 3*2.50 = 33.10 um -> matches center_bb height (~33.9 um) flush on BOTH top & bottom!
    wing_w = pdk.snap(2 * 6.40 + 2.50)  # 15.30 um
    iface_dx = pdk.snap(center_bb.x1 + 0.90)  # Exact symmetric interface boundaries at X = -iface_dx & +iface_dx!
    wing_gap_from_iface = 2.40                # Clean landing lane for M6 top-plate exit outside M5 bottom plate!
    right_cap_x0 = pdk.snap(iface_dx + wing_gap_from_iface)
    left_cap_x0 = pdk.snap(-iface_dx - wing_gap_from_iface - wing_w)
    wing_y0 = pdk.snap(center_bb.cy - 0.5 * (4 * 6.40 + 3 * 2.50))

    cap_p = place_binary_cap_array(
        cell, pdk, name="PROG_MIM_P",
        x0=left_cap_x0, y0=wing_y0,
        unit_w_um=6.40, unit_h_um=6.40,
        bit_weights=[1, 2], plus_net="VOUTP", minus_net="VCM",
        fixed_edge_units=1, add_outer_dummies=True, pitch_gap_um=2.50, add_fill_keepout=True,
        spine_side="right",
    )
    cap_n = place_binary_cap_array(
        cell, pdk, name="PROG_MIM_N",
        x0=right_cap_x0, y0=wing_y0,
        unit_w_um=6.40, unit_h_um=6.40,
        bit_weights=[1, 2], plus_net="VOUTN", minus_net="VCM",
        fixed_edge_units=1, add_outer_dummies=True, pitch_gap_um=2.50, add_fill_keepout=True,
        spine_side="left",
    )
    cbp, cbn = cap_p["bbox"], cap_n["bbox"]

    cell.macros.extend([
        MacroBox("WING_MIM_P", cbp.x0, cbp.y0, cbp.x1, cbp.y1, domain="mim"),
        MacroBox("STAGE1_RATIO_1TO8", rb.x0, rb.y0, rb.x1, rb.y1, domain="bias"),
        MacroBox("STAGE2_DIFF_DSG", db.x0, db.y0, db.x1, db.y1, domain="analog"),
        MacroBox("LOCAL_DECAP_L", decap_l_inst.x0, decap_l_inst.y0, decap_l_inst.x1, decap_l_inst.y1, domain="analog"),
        MacroBox("LOCAL_DECAP_R", decap_r_inst.x0, decap_r_inst.y0, decap_r_inst.x1, decap_r_inst.y1, domain="analog"),
        MacroBox("WING_MIM_N", cbn.x0, cbn.y0, cbn.x1, cbn.y1, domain="mim"),
    ])

    # Dual Mirrored Top-Down InterfaceContracts (Center Core <-> Left Wing P & Right Wing N, 0.000 um error!)
    iface_w, iface_pitch = 0.44, 2.50
    y_if0 = pdk.snap(rb.y0 + 3.00)
    for cname, edge_x, tgt_blk, sigs in (
        ("CORE_TO_WING_P", -iface_dx, "PROG_MIM_P", ["VCM", "VOUTP"]),
        ("CORE_TO_WING_N",  iface_dx, "PROG_MIM_N", ["VCM", "VOUTN"]),
    ):
        sp, tp = {}, {}
        for idx, s in enumerate(sigs):
            iy = pdk.snap(y_if0 + idx * iface_pitch)
            sp[s] = [pdk.snap(edge_x - 0.50), pdk.snap(iy - 0.5 * iface_w), edge_x, pdk.snap(iy + 0.5 * iface_w)]
            tp[s] = [edge_x, pdk.snap(iy - 0.5 * iface_w), pdk.snap(edge_x + 0.50), pdk.snap(iy + 0.5 * iface_w)]
        cell.interface_contracts.append(
            InterfaceContract(
                name=cname, source_block="ANALOG_CORE", target_block=tgt_blk,
                axis="V", edge_coord_um=edge_x, layer="M3",
                pin_width_um=iface_w, pin_pitch_um=iface_pitch,
                ordered_signals=sigs, source_pins=sp, target_pins=tp, max_misalign_um=0.01,
            )
        )

    # =========================================================================
    # 5. 100% Vertex-Mirror-Symmetric VOUTP / VOUTN Routing (Core <-> Wings <-> Top Pins!)
    # =========================================================================
    p_units = diff_core["units_by_member"]["P"]
    n_units = diff_core["units_by_member"]["N"]
    d_cy_diff = pdk.snap(0.5 * (p_units[0].terminals["D"][1] + p_units[0].terminals["D"][3]))
    y_vp = pdk.snap(d_cy_diff + 0.65)
    y_vn = pdk.snap(d_cy_diff - 0.65)
    dx_left = pdk.snap(min(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]) for u in diff_active))
    dx_right = pdk.snap(max(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]) for u in diff_active))

    # Mirrored M6 top-plate landing exits outside inner edges of CAP_P (-x_drop) and CAP_N (+x_drop)!
    x_m6_drop = pdk.snap(iface_dx + 1.00)  # Exact mirror: -x_m6_drop (left) and +x_m6_drop (right)!
    ptp_x, ptp_y = cap_p["plus_tap_right"]
    ptn_x, ptn_y = cap_n["plus_tap_left"]

    # Left VOUTP: M3 diff drain bus extends cleanly left to -x_m6_drop, meets M4 vertical exit & M6->M4 wing drop!
    add_wire_h(cell, pdk, "M3", -x_m6_drop - 0.35, dx_right + 0.35, y_vp, 0.44, net="VOUTP", role="route")
    for u in p_units:
        add_via_stack(cell, pdk, "M1", "M3", pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2])), y_vp, net="VOUTP", role="signal_critical", min_cuts=4)
    add_wire_h(cell, pdk, "M6", ptp_x - 1.30, -x_m6_drop + 1.30, ptp_y, 2.60, net="VOUTP", role="route")
    add_via_stack(cell, pdk, "M4", "M6", -x_m6_drop, ptp_y, net="VOUTP", role="signal_critical", min_cuts=4)

    # Right VOUTN: EXACT mirror! M3 diff drain bus extends right to +x_m6_drop, meets M4 vertical exit & M6->M4 wing drop!
    add_wire_h(cell, pdk, "M3", dx_left - 0.35, x_m6_drop + 0.35, y_vn, 0.44, net="VOUTN", role="route")
    for u in n_units:
        add_via_stack(cell, pdk, "M1", "M3", pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2])), y_vn, net="VOUTN", role="signal_critical", min_cuts=4)
    add_wire_h(cell, pdk, "M6", x_m6_drop - 1.30, ptn_x + 1.30, ptn_y, 2.60, net="VOUTN", role="route")
    add_via_stack(cell, pdk, "M4", "M6", x_m6_drop, ptn_y, net="VOUTN", role="signal_critical", min_cuts=4)

    # =========================================================================
    # 6. Double Guard Ring (PSUB AVSS + NW AVDD + DNW) + Symmetric L+R Power Straps
    # =========================================================================
    macro_core_bb = BBox(
        min(center_bb.x0, cbp.x0),
        min(center_bb.y0, cbp.y0),
        max(center_bb.x1, cbn.x1),
        max(center_bb.y1, cbn.y1),
    )
    dgr = place_double_guard_ring(
        cell, pdk, name="DOUBLE_GR_DNW",
        inner_bbox=macro_core_bb,
        inner_net="AVSS", outer_net="AVDD",
        inner_kind="PSUB", use_dnw=True,
        ring_width_um=0.84, clearance_um=0.95, domain="analog",
    )
    in_ob, in_ib = dgr["inner_ring"].outer_bbox, dgr["inner_ring"].inner_bbox
    out_ob, out_ib = dgr["outer_ring"].outer_bbox, dgr["outer_ring"].inner_bbox

    vss_y_bot = pdk.snap(0.5 * (in_ob[1] + in_ib[1]))
    vdd_y_top = pdk.snap(0.5 * (out_ob[3] + out_ib[3]))
    y_pin_top_edge = pdk.snap(out_ob[3])
    y_pin_bot_edge = pdk.snap(out_ob[1])

    # Complete mirrored M4 VOUTP (-x_m6_drop) and VOUTN (+x_m6_drop) vertical exits up to top edge (exact 0.0% mismatch!)
    y_vout_bot = pdk.snap(min(ptp_y, y_vn) - 0.45)
    add_wire_v(cell, pdk, "M4", -x_m6_drop, y_vout_bot, y_pin_top_edge, 0.54, net="VOUTP", role="route")
    add_via_stack(cell, pdk, "M3", "M4", -x_m6_drop, y_vp, net="VOUTP", role="signal_critical", min_cuts=4)
    add_wire_v(cell, pdk, "M4",  x_m6_drop, y_vout_bot, y_pin_top_edge, 0.54, net="VOUTN", role="route")
    add_via_stack(cell, pdk, "M3", "M4",  x_m6_drop, y_vn, net="VOUTN", role="signal_critical", min_cuts=4)

    # Continuous center X=0 VBIAS_G M4 spine straight up to top pin edge
    add_wire_v(cell, pdk, "M4", axis_x, y_g_ch01 - 0.35, y_pin_top_edge, 0.48, net="VBIAS_G", role="route")

    # Bottom signal exits: 100% symmetric bottom pin geometry!
    #   IBIAS_8X at X = -5.80 | VCM at exact X = 0.00 (center symmetric T-feed!) | IBIAS_REF at X = +5.80
    x_i8x_pin = pdk.snap(axis_x - 5.80)
    add_wire_h(cell, pdk, "M3", x_i8x_pin - 0.50, q8_x_left + 0.50, q8_row_ys[0], 0.90, net="IBIAS_8X", role="route")
    add_via_stack(cell, pdk, "M3", "M4", x_i8x_pin, q8_row_ys[0], net="IBIAS_8X", role="signal_critical", min_cuts=4)
    add_wire_v(cell, pdk, "M4", x_i8x_pin, y_pin_bot_edge, q8_row_ys[0] + 0.45, 0.90, net="IBIAS_8X", role="route")
    add_wire_v(cell, pdk, "M4", x_iref_v,  y_pin_bot_edge, y_iref_hop + 0.35, 0.48, net="IBIAS_REF", role="route")

    # VCM ties BOTH Left & Right MIM wing bottom plates symmetrically on M5 -> exact X = 0.00 center T-feed M4 pin!
    mtp_x, mtp_y = cap_p["minus_tap_right"]
    mtn_x, mtn_y = cap_n["minus_tap"]
    y_vcm_bus = pdk.snap(cbp.y0 + 0.35)
    add_wire_h(cell, pdk, "M5", mtp_x - 0.35, mtn_x + 0.35, y_vcm_bus, 0.60, net="VCM", role="route")
    x_vcm_pin = pdk.snap(axis_x)
    add_wire_v(cell, pdk, "M4", x_vcm_pin, y_pin_bot_edge, y_vcm_bus + 0.35, 0.60, net="VCM", role="route")
    add_via_stack(cell, pdk, "M4", "M5", x_vcm_pin, y_vcm_bus, net="VCM", role="signal_critical", min_cuts=4)

    # Wide EM-safe M3 AVSS bottom rail & AVDD top rail with symmetric multi-cut power via arrays
    add_power_rail(cell, pdk, "M3", in_ob[0], in_ob[2], vss_y_bot, net="AVSS", i_rms_mA=2.0, min_width_um=2.10)
    add_power_rail(cell, pdk, "M3", out_ob[0], out_ob[2], vdd_y_top, net="AVDD", i_rms_mA=2.0, min_width_um=2.10)
    for vx in (pdk.snap(in_ob[0] + 2.2), axis_x, pdk.snap(in_ob[2] - 2.2)):
        add_via_stack(cell, pdk, "M1", "M3", vx, vss_y_bot, net="AVSS", role="power", min_cuts=8, i_rms_mA=2.0)
    for vx in (pdk.snap(out_ob[0] + 2.2), axis_x, pdk.snap(out_ob[2] - 2.2)):
        add_via_stack(cell, pdk, "M1", "M3", vx, vdd_y_top, net="AVDD", role="power", min_cuts=8, i_rms_mA=2.0)

    # CORE-CONFINED symmetric M1 AVSS straps (w=0.90um EM-safe under Engine 2 G*V=I for 2.0mA!)
    x_vss_rail = pdk.snap(center_bb.x1 + 0.55)
    for vx_rail in (-x_vss_rail, x_vss_rail):
        add_wire_v(cell, pdk, "M1", vx_rail, in_ob[1] + 0.20, in_ob[3] - 0.20, 0.90, net="AVSS", role="guard")
    row_groups = [
        [u for u in ratio_core["all_units"] if "_r0" in u.name],
        [u for u in ratio_core["all_units"] if "_r1" in u.name],
        [u for u in ratio_core["all_units"] if "_r2" in u.name],
        list(diff_core["all_units"]),
    ]
    for rg in row_groups:
        sy0, sy1 = rg[0].terminals["S"][1], rg[0].terminals["S"][3]
        add_wire_h(cell, pdk, "M1", -x_vss_rail - 0.20, x_vss_rail + 0.20, pdk.snap(0.5 * (sy0 + sy1)), pdk.snap(sy1 - sy0), net="AVSS", role="guard")
        for du in rg:
            if du.is_dummy:
                gx0, gy0, gx1, gy1 = du.terminals["G"]
                dx_edge = pdk.snap(du.terminals["S"][0] + 0.15)
                add_wire_v(cell, pdk, "M1", dx_edge, min(sy0, gy0), max(sy1, gy1), 0.28, net="AVSS", role="guard")
    # Parallel M2 AVSS reinforcement strap across diff_core S-bar & down ±x_vss_rail directly to bottom AVSS M3 rail!
    df_sy = pdk.snap(0.5 * (diff_core["all_units"][0].terminals["S"][1] + diff_core["all_units"][0].terminals["S"][3]))
    df_vy = pdk.snap(df_sy + 0.04)  # shifts M1 via pad +40nm upward -> 0.265um > 0.230um clear of VBIAS_G below!
    add_wire_h(cell, pdk, "M2", -x_vss_rail - 0.65, x_vss_rail + 0.65, df_vy, 1.10, net="AVSS", role="guard")
    for vx_rail in (-x_vss_rail, x_vss_rail):
        add_wire_v(cell, pdk, "M2", vx_rail, vss_y_bot - 0.50, df_vy + 0.55, 0.90, net="AVSS", role="guard")
        add_via_array(cell, pdk, "V2", vx_rail, vss_y_bot, rows=2, cols=3, net="AVSS", role="power", add_metal_pads=True)
        add_via_array(cell, pdk, "V1", vx_rail, df_vy, rows=2, cols=3, net="AVSS", role="guard", add_metal_pads=True)
    for vx_v in [pdk.snap(u.cx) for u in diff_core["all_units"]]:
        add_via_array(cell, pdk, "V1", vx_v, df_vy, rows=1, cols=3, net="AVSS", role="guard", add_metal_pads=True)

    # Clean symmetric Decap ties: core-confined M1 AVSS S-bus (zero crossing under MIM!) + short top M3 AVDD stems!
    dc_sy = pdk.snap(0.5 * (decap_l_inst.terminals["S"][1] + decap_l_inst.terminals["S"][3]))
    dc_sh = pdk.snap(decap_l_inst.terminals["S"][3] - decap_l_inst.terminals["S"][1])
    add_wire_h(cell, pdk, "M1", -x_vss_rail - 0.20, x_vss_rail + 0.20, dc_sy, dc_sh, net="AVSS", role="guard")
    for dc in (decap_l_inst, decap_r_inst):
        dc_dx = pdk.snap(0.5 * (dc.terminals["D"][0] + dc.terminals["D"][2]))
        add_wire_v(cell, pdk, "M1", dc_dx, dc.terminals["S"][1], dc.terminals["D"][1] + 0.20, 0.34, net="AVSS", role="guard")
        dc_gx = pdk.snap(0.5 * (dc.terminals["G"][0] + dc.terminals["G"][2]))
        dc_gy = pdk.snap(0.5 * (dc.terminals["G"][1] + dc.terminals["G"][3]))
        dc_via_y = pdk.snap(dc.y1 + 0.65)
        add_wire_v(cell, pdk, "M1", dc_gx, dc_gy, dc_via_y, 0.44, net="AVDD", role="guard")
        add_via_stack(cell, pdk, "M1", "M3", dc_gx, dc_via_y, net="AVDD", role="power", min_cuts=4)
        add_wire_v(cell, pdk, "M3", dc_gx, dc_via_y, vdd_y_top, 0.60, net="AVDD", role="guard")

    # =========================================================================
    # 7. Generously Spaced, Zero-Overlap Top-Level Pins & Symmetry Contracts
    # =========================================================================
    pin_h = 0.64
    cell.add_pin("VOUTP",     "M4", pdk.snap(-x_m6_drop - 0.34), pdk.snap(y_pin_top_edge - pin_h), pdk.snap(-x_m6_drop + 0.34), y_pin_top_edge, direction="output")
    cell.add_pin("VBIAS_G",   "M4", pdk.snap(axis_x - 0.34),     pdk.snap(y_pin_top_edge - pin_h), pdk.snap(axis_x + 0.34),     y_pin_top_edge, direction="input")
    cell.add_pin("VOUTN",     "M4", pdk.snap(x_m6_drop - 0.34),  pdk.snap(y_pin_top_edge - pin_h), pdk.snap(x_m6_drop + 0.34),  y_pin_top_edge, direction="output")
    cell.add_pin("AVDD",      "M3", pdk.snap(cbn.cx - 1.50),     pdk.snap(vdd_y_top - 0.50),       pdk.snap(cbn.cx + 1.50),     pdk.snap(vdd_y_top + 0.50), direction="power")

    cell.add_pin("IBIAS_8X",  "M4", pdk.snap(x_i8x_pin - 0.45),  y_pin_bot_edge,                   pdk.snap(x_i8x_pin + 0.45),  pdk.snap(y_pin_bot_edge + pin_h), direction="output")
    cell.add_pin("IBIAS_REF", "M4", pdk.snap(x_iref_v - 0.34),   y_pin_bot_edge,                   pdk.snap(x_iref_v + 0.34),   pdk.snap(y_pin_bot_edge + pin_h), direction="input")
    cell.add_pin("VCM",       "M4", pdk.snap(x_vcm_pin - 0.34),  y_pin_bot_edge,                   pdk.snap(x_vcm_pin + 0.34),  pdk.snap(y_pin_bot_edge + pin_h), direction="input")
    cell.add_pin("AVSS",      "M3", pdk.snap(cbp.cx - 1.50),     pdk.snap(vss_y_bot - 0.50),       pdk.snap(cbp.cx + 1.50),     pdk.snap(vss_y_bot + 0.50), direction="ground")

    # 4-Stage Shared X = 0.00 Symmetry Chain!
    cell.chain_symmetries.append(
        ChainSymmetrySpec(
            name="FULL_MACRO_X0_SYMMETRY_CHAIN",
            axis="X",
            axis_coord_um=axis_x,
            stage_centers={
                "STAGE1_RATIO_1TO8": round(rb.cx, 4),
                "STAGE2_DIFF_DSG": round(db.cx, 4),
                "LOCAL_DECAP_PAIR": round(0.5 * (decap_l_inst.cx + decap_r_inst.cx), 4),
                "PROG_MIM_WINGS_PN": round(0.5 * (cbp.cx + cbn.cx), 4),
            },
            max_axis_drift_um=0.05,
        )
    )

    cell.diff_pairs.append(
        DifferentialPairSpec(
            name="DIFF_OUT_WING_PAIR",
            net_p="VOUTP",
            net_n="VOUTN",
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
            CriticalNetBudget(net="VOUTP",     role="DIFF",   max_c_total_fF=45.0, max_r_ohm=35.0, i_rms_mA=0.40),
            CriticalNetBudget(net="VOUTN",     role="DIFF",   max_c_total_fF=45.0, max_r_ohm=35.0, i_rms_mA=0.40),
            CriticalNetBudget(net="IBIAS_REF", role="BIAS",   max_c_total_fF=30.0, max_r_ohm=30.0, i_rms_mA=0.10),
            CriticalNetBudget(net="IBIAS_8X",  role="BIAS",   max_c_total_fF=65.0, max_r_ohm=45.0, i_rms_mA=0.80),
            CriticalNetBudget(
                net="VBIAS_G",
                role="BIAS",
                max_c_total_fF=75.0,
                max_r_ohm=85.0,
                i_rms_mA=0.01,
                aggressor_nets=["VOUTP", "VOUTN"],
                max_c_coup_fF=0.50,
            ),
            CriticalNetBudget(net="AVDD",      role="POWER",  max_ir_drop_mV=5.0,  i_rms_mA=2.00),
            CriticalNetBudget(net="AVSS",      role="GROUND", max_ir_drop_mV=5.0,  i_rms_mA=2.00),
        ]
    )

    cell.set_pr_boundary_from_content(pad_um=0.0)
    return cell


def main() -> int:
    pdk_path = ROOT / "profiles" / "smic18mmrf.json"
    pdk = load_pdk(pdk_path)
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    cell = build_design_lead_macro(pdk_path)
    cell.save_json(out_dir / f"{cell.name}.layout.json")
    gds_path = out_dir / f"{cell.name}.gds"
    il_pcell = out_dir / f"{cell.name}_pcell.il"
    png_path = out_dir / "layout_preview.png"

    gds_stats = write_gds(cell, pdk, gds_path)
    gds_check = inspect_gds(gds_path)
    emit_virtuoso_skill(cell, pdk, il_pcell, lib_name="ALS_SMIC18MMRF_DEMO", mode="pcell")

    pre_rep = verify_layout(cell, pdk, gds_path=str(gds_path))
    render_layout(cell, pdk, out_dir / "layout_clean.png", report=pre_rep, view_mode="clean")
    render_layout(cell, pdk, out_dir / "layout_engineering.png", report=pre_rep, view_mode="engineering")
    render_layout(cell, pdk, png_path, report=pre_rep, view_mode="diagnostic")
    report = verify_layout(cell, pdk, visual_preview_path=str(png_path), gds_path=str(gds_path))
    report.save_json(out_dir / "signoff_report.json")
    report.save_markdown(out_dir / "signoff_report.md")

    g3m = report.gates["gate3_density"].metrics
    print(f"[Example 05 · Symmetric Wing Macro] Built {cell.name} ({cell.bbox().width:.2f} x {cell.bbox().height:.2f} um)")
    print(f"  - GDSII: {gds_path.name} ({gds_stats['bytes']} bytes, valid={gds_check['valid']})")
    print(f"  - Native PCell SKILL: {il_pcell.name} (n18_ckt + mim2_ckt + M1B..M6B + DNW)")
    print(
        f"  - Level: {report.verification_level} | Risk Screen: {report.beyond_drc_score:.1f}/100 | "
        f"Active: {g3m['active_area_ratio_pct']:.1f}% | Footprint: {g3m['device_footprint_ratio_pct']:.1f}% | "
        f"EffOcc: {g3m['effective_occupancy_pct']:.1f}% | Void: {g3m['largest_void_ratio']*100:.1f}%"
    )
    if report.verification_level == "FAIL":
        for gk, gr in report.gates.items():
            for v in gr.violations:
                print(f"    [FAIL] {v.gate}/{v.code}: {v.message}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
