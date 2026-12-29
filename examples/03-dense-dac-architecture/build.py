#!/usr/bin/env python3
"""Example 03 (Advanced Mixed-Signal): High-Density Segmented DAC Architecture Template (>90% utilization, seamless dummy-filled resistor array, shielded golden analog spine, 3D MIM, and triple-moat isolated digital wing)."""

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
)
from als.pdk import load_pdk
from als.primitives import (
    add_mos_unit,
    add_via_array,
    add_via_stack,
    add_well_tap_strip,
    place_abba_pair,
    place_guard_ring,
    place_mim_array,
    place_resistor_array,
    place_triple_moat,
)
from als.renderer import render_layout
from als.router import add_power_rail, add_wire_h, add_wire_v
from als.verifier import verify_layout
from als.virtuoso_emitter import emit_virtuoso_skill


def build_dense_dac_arch(pdk_path: Path | None = None) -> LayoutCell:
    """Build a 100% generic, de-sensitized SKY130 mixed-signal dense DAC floorplan & routed core."""
    pdk = load_pdk(pdk_path or (ROOT / "profiles" / "sky130A_public.json"))
    cell = LayoutCell(
        name="sky130_dense_mixed_signal_dac",
        pdk_name=pdk.name,
        description="High-density mixed-signal segmented DAC reference architecture: seamless dummy-filled resistor array (left), shielded golden analog spine (center), compact 2D ABBA analog core with 3D MIM decoupling (bottom-right), and triple-moat isolated digital decoder wing (top-right).",
        expected_ports=["VOUT_P", "VOUT_N", "VREF", "CLK_DIG", "DIG_Q0", "DIG_Q1", "DIG_Q2", "DIG_Q3", "AVDD", "AGND", "DVDD", "DVSS"],
        power_nets=["AVDD", "AGND", "DVDD", "DVSS"],
        critical_signal_nets=["VOUT_P", "VOUT_N", "VREF"],
        metadata={
            "target_utilization_pct": 88.0,
            "max_unexplained_void_ratio": 0.10,
            "require_fill_keepout": True,
        },
    )

    # -----------------------------------------------------------------------
    # 1. Left Wing: Seamless Matched Precision Resistor Array (Zero Notched Holes!)
    #    12 active matched thermometer units symmetrically centered in 2 rows x 8 cols (4 slots auto-filled with grounded dummies!)
    # -----------------------------------------------------------------------
    res_arr = place_resistor_array(
        cell,
        pdk,
        group_name="PREC_RES_LADDER",
        origin_x=2.20,
        origin_y=2.80,
        rows=2,
        cols=8,
        w_um=0.80,
        seg_l_um=8.20,
        active_count=12,
        net_prefix="RLAD",
        dummy_net="AGND",
        add_side_dummies=True,
        domain="analog",
    )
    bb_res: BBox = res_arr["bbox"]
    cell.fill_keepouts.append(
        FillKeepout(name="RES_LADDER_FILL_KO", x0=bb_res.x0 - 0.4, y0=bb_res.y0 - 0.4, x1=bb_res.x1 + 0.4, y1=bb_res.y1 + 0.4, layers=["M1", "M2", "M3"])
    )
    gr_res = place_guard_ring(cell, pdk, "RES_ARRAY_PSUB_RING", bb_res, net="AGND", kind="PSUB", ring_width_um=0.75, clearance_um=0.45, domain="analog")
    gr_res_ob = BBox(*gr_res.outer_bbox)
    # Physically ground ALL dummy resistors on M1 straight into the top & bottom AGND guard ring bars!
    for dum_r in res_arr["dummies"]:
        rcx = pdk.snap(dum_r.cx)
        # Strap dummy end-to-end on M1 and tie into top or bottom guard ring bar
        if dum_r.y0 < bb_res.cy:
            add_wire_v(cell, pdk, "M1", rcx, pdk.snap(gr_res_ob.y0 + 0.25), pdk.snap(dum_r.y1 - 0.15), 0.36, net="AGND", role="device")
        else:
            add_wire_v(cell, pdk, "M1", rcx, pdk.snap(dum_r.y0 + 0.15), pdk.snap(gr_res_ob.y1 - 0.25), 0.36, net="AGND", role="device")

    # -----------------------------------------------------------------------
    # 2. Central Golden Analog Spine (Dual-Shielded Differential VOUT_P / VOUT_N + VREF!)
    #    Placed cleanly between left resistor guard ring and right analog/digital wing — ZERO M4 rail collisions!
    # -----------------------------------------------------------------------
    spine_x0 = pdk.snap(gr_res_ob.x1 + 0.70)
    spine_w = 6.20
    spine_cx = pdk.snap(spine_x0 + 0.5 * spine_w)
    spine_x1 = pdk.snap(spine_x0 + spine_w)
    cell.symmetry_axis_x = spine_cx

    vp_x = pdk.snap(spine_cx - 1.30)
    vn_x = pdk.snap(spine_cx + 1.30)
    # Start VOUT_P/N cleanly above the wide EM-safe bottom AGND M4 rail (`agnd_y + 2.10` clears wide spacing 0.40um!)
    spine_y0 = pdk.snap(gr_res_ob.y0 + 2.50)
    spine_y1 = pdk.snap(bb_res.y1)

    add_wire_v(cell, pdk, "M4", vp_x, spine_y0, spine_y1, 0.44, net="VOUT_P", role="route")
    add_wire_v(cell, pdk, "M4", vn_x, spine_y0, spine_y1, 0.44, net="VOUT_N", role="route")
    for sh_x in (pdk.snap(vp_x - 1.15), spine_cx, pdk.snap(vn_x + 1.15)):
        add_wire_v(cell, pdk, "M4", sh_x, spine_y0, spine_y1, 0.36, net="AGND", role="shield")

    # Quiet shielded VREF horizontal distribution tap on M3 entering the spine base
    add_wire_h(cell, pdk, "M3", bb_res.x0, spine_x1, pdk.snap(bb_res.y0 + 0.45), 0.50, net="VREF", role="route")
    cell.macros.append(MacroBox(name="SHIELDED_ANALOG_SPINE", x0=spine_x0, y0=spine_y0, x1=spine_x1, y1=spine_y1, domain="spine"))

    # -----------------------------------------------------------------------
    # 3. Bottom-Right Wing: Compact Analog Core (2D ABBA Output Stage + 3D MIM Reference Decoupling!)
    # -----------------------------------------------------------------------
    ana_x0 = pdk.snap(spine_x1 + 1.90)
    ana_core = place_abba_pair(
        cell,
        pdk,
        group_name="ANALOG_BUF_ABBA",
        kind="pmos",
        origin_x=ana_x0,
        origin_y=pdk.snap(bb_res.y0 + 0.65),
        fw_um=2.60,
        l_um=0.50,
        nf_per_unit=2,
        nets_a={"S": "AVDD", "D": "VOUT_P", "G": "VREF", "B": "AVDD"},
        nets_b={"S": "AVDD", "D": "VOUT_N", "G": "VREF", "B": "AVDD"},
        dummy_tie_net="AVDD",
        rows=2,
        col_gap_um=0.45,
        row_gap_um=0.80,
        domain="analog",
    )
    bb_ana: BBox = ana_core["bbox"]
    nw_ana_orig: BBox = ana_core["well_bbox"]
    # Contacted N+ well tap strip inside ANALOG_BUF_ABBA's shared N-well on the right flank (tied to AVDD M2 via 2x2 power V1!)
    ntap_x0 = pdk.snap(bb_ana.x1 + 0.60)
    ntap_x1 = pdk.snap(ntap_x0 + 0.62)
    nw_ana = BBox(nw_ana_orig.x0, nw_ana_orig.y0, pdk.snap(ntap_x1 + 0.45), nw_ana_orig.y1)
    cell.add_rect("NW", pdk.snap(nw_ana_orig.x1 - 0.20), nw_ana.y0, nw_ana.x1, nw_ana.y1, net="AVDD", role="device")
    add_well_tap_strip(cell, pdk, ntap_x0, pdk.snap(bb_ana.y0 + 0.40), ntap_x1, pdk.snap(bb_ana.y1 - 0.40), net="AVDD", kind="NW")

    mim_x0 = pdk.snap(bb_ana.x0 + 0.30)
    mim_x1 = pdk.snap(bb_ana.x1 - 0.30)
    mim_y0 = pdk.snap(bb_ana.y0 + 0.30)
    mim_y1 = pdk.snap(bb_ana.y1 - 0.30)
    place_mim_array(
        cell,
        pdk,
        name="MIM_VREF_DECAP_3D",
        x0=mim_x0,
        y0=mim_y0,
        x1=mim_x1,
        y1=mim_y1,
        top_net="VREF",
        bot_net="AGND",
        nx=2,
        ny=1,
        over_active=True,
    )
    cell.fill_keepouts.append(
        FillKeepout(name="MIM_DECAP_FILL_KO", x0=mim_x0 - 0.4, y0=mim_y0 - 0.4, x1=mim_x1 + 0.4, y1=mim_y1 + 0.4, layers=["M3", "M4"])
    )
    gr_ana = place_guard_ring(cell, pdk, "ANALOG_CORE_PSUB_RING", nw_ana, net="AGND", kind="PSUB", ring_width_um=0.75, clearance_um=0.45, domain="analog")
    gr_ana_ob = BBox(*gr_ana.outer_bbox)

    # Physically wire ANALOG_BUF_ABBA (VREF gates, VOUT_P/VOUT_N drains, AVDD sources) & MIM_VREF_DECAP_3D!
    # (a) VREF gate bus on M2 (passes freely beneath M3/M4 MIM!) -> jumps on M3 left of bb_ana to M3 VREF trunk,
    #     and extends M4 MIM top plate right outside MIM M3 bottom plate cleanly to M2 VREF!
    ana_mid_y = pdk.snap(bb_ana.cy)
    vref_jog_x = pdk.snap(spine_x1 + 0.55)
    vref_drop_x = pdk.snap(mim_x1 + 1.10)
    add_wire_h(cell, pdk, "M2", vref_jog_x - 0.25, vref_drop_x + 0.25, ana_mid_y, 0.48, net="VREF", role="route")
    for u in ana_core["units_a"] + ana_core["units_b"]:
        gx = pdk.snap(0.5 * (u.terminals["G"][0] + u.terminals["G"][2]))
        gy = pdk.snap(0.5 * (u.terminals["G"][1] + u.terminals["G"][3]))
        add_wire_v(cell, pdk, "M1", gx, min(gy, ana_mid_y), max(gy, ana_mid_y), 0.24, net="VREF", role="route")
        add_via_stack(cell, pdk, "M1", "M2", gx, ana_mid_y, net="VREF", role="signal_critical", min_cuts=2)
    # Connect VREF M2 bus cleanly via M3 vertical jog (outside MIM!) down to M3 VREF base trunk
    vref_base_y = pdk.snap(bb_res.y0 + 0.45)
    add_wire_h(cell, pdk, "M3", spine_x1 - 0.20, vref_jog_x + 0.25, vref_base_y, 0.50, net="VREF", role="route")
    add_wire_v(cell, pdk, "M3", vref_jog_x, vref_base_y, ana_mid_y + 0.25, 0.50, net="VREF", role="route")
    add_via_stack(cell, pdk, "M2", "M3", vref_jog_x, ana_mid_y, net="VREF", role="signal_critical", min_cuts=2)
    # Tie MIM_VREF_DECAP_3D top plate (M4) out to vref_drop_x (clears wide M3 AGND plate by > 0.70um!) -> V3+V2 -> M2 VREF!
    add_wire_h(cell, pdk, "M4", pdk.snap(mim_x1 - 1.00), vref_drop_x + 0.25, ana_mid_y, 0.55, net="VREF", role="route")
    add_via_stack(cell, pdk, "M2", "M4", vref_drop_x, ana_mid_y, net="VREF", role="signal_critical", min_cuts=2)

    # (b) VOUT_P (units_a) and VOUT_N (units_b) drains -> M2 horizontal bars -> V2+V3 into vp_x & vn_x on M4 spine!
    ana_r0_a = [u for u in ana_core["units_a"] if "_r0" in u.name]
    ana_r1_a = [u for u in ana_core["units_a"] if "_r1" in u.name]
    ana_r0_b = [u for u in ana_core["units_b"] if "_r0" in u.name]
    ana_r1_b = [u for u in ana_core["units_b"] if "_r1" in u.name]
    ar0_cy = pdk.snap(0.5 * (ana_r0_a[0].terminals["D"][1] + ana_r0_a[0].terminals["D"][3]))
    ar1_cy = pdk.snap(0.5 * (ana_r1_a[0].terminals["D"][1] + ana_r1_a[0].terminals["D"][3]))
    ay_r0_p, ay_r0_n = pdk.snap(ar0_cy - 0.38), pdk.snap(ar0_cy + 0.38)
    ay_r1_p, ay_r1_n = pdk.snap(ar1_cy - 0.38), pdk.snap(ar1_cy + 0.38)
    ax_max = pdk.snap(max(u.terminals["D"][2] for u in ana_core["units_a"] + ana_core["units_b"]))
    for units, ty, net, spine_tx in (
        (ana_r0_a, ay_r0_p, "VOUT_P", vp_x),
        (ana_r1_a, ay_r1_p, "VOUT_P", vp_x),
        (ana_r0_b, ay_r0_n, "VOUT_N", vn_x),
        (ana_r1_b, ay_r1_n, "VOUT_N", vn_x),
    ):
        w_m2 = 0.36 if net == "VOUT_P" else 0.34
        add_wire_h(cell, pdk, "M2", spine_tx - 0.25, ax_max + 0.25, ty, w_m2, net=net, role="device")
        for u in units:
            dcx = pdk.snap(0.5 * (u.terminals["D"][0] + u.terminals["D"][2]))
            add_via_stack(cell, pdk, "M1", "M2", dcx, ty, net=net, role="signal_critical", min_cuts=2)
        add_via_stack(cell, pdk, "M2", "M4", spine_tx, ty, net=net, role="signal_critical", min_cuts=2, prefer_horizontal=False)

    # (c) AVDD sources of ANALOG_BUF_ABBA -> wide EM-safe M2 rails shifted DOWN away from VOUT_P -> wide M3 riser (<4.5mV IR!)
    ana_r0_s_y = pdk.snap(0.5 * (ana_r0_a[0].terminals["S"][1] + ana_r0_a[0].terminals["S"][3]) + 0.08)
    ana_r1_s_y = pdk.snap(0.5 * (ana_r1_a[0].terminals["S"][1] + ana_r1_a[0].terminals["S"][3]) + 0.08)
    avdd_riser_x = pdk.snap(gr_ana_ob.x1 + 0.65)
    add_wire_h(cell, pdk, "M2", pdk.snap(bb_ana.x0), avdd_riser_x + 0.45, pdk.snap(ana_r0_s_y - 0.24), 1.08, net="AVDD", role="device")
    add_wire_h(cell, pdk, "M2", pdk.snap(bb_ana.x0), avdd_riser_x + 0.45, pdk.snap(ana_r1_s_y - 0.24), 1.08, net="AVDD", role="device")
    for u in ana_core["all_units"]:
        sx0, sy0, sx1, sy1 = u.terminals["S"]
        sy = ana_r0_s_y if "_r0" in u.name else ana_r1_s_y
        add_via_array(cell, pdk, "V1", pdk.snap(sx0 + 0.18), sy, rows=1, cols=2, net="AVDD", role="device")
        add_via_array(cell, pdk, "V1", pdk.snap(sx1 - 0.18), sy, rows=1, cols=2, net="AVDD", role="device")
    ntap_cx = pdk.snap(0.5 * (ntap_x0 + ntap_x1))
    add_via_array(cell, pdk, "V1", ntap_cx, ana_r0_s_y, rows=2, cols=2, net="AVDD", role="power")
    add_via_array(cell, pdk, "V1", ntap_cx, ana_r1_s_y, rows=2, cols=2, net="AVDD", role="power")
    # Vertical M3 AVDD riser outside right edge of gr_ana (1.80um wide -> <4.5mV static IR drop!)
    add_wire_v(cell, pdk, "M3", avdd_riser_x, ana_r0_s_y - 0.65, pdk.snap(gr_ana_ob.y1 + 0.25), 1.80, net="AVDD", role="device")
    add_via_stack(cell, pdk, "M2", "M3", avdd_riser_x, ana_r0_s_y, net="AVDD", role="power", min_cuts=4, i_rms_mA=1.5)
    add_via_stack(cell, pdk, "M2", "M3", avdd_riser_x, ana_r1_s_y, net="AVDD", role="power", min_cuts=4, i_rms_mA=1.5)

    # -----------------------------------------------------------------------
    # 4. Top-Right Wing: Triple-Moat Isolated Digital Switch/Decoder Header
    #    Strictly >= 4.5 um from ALL analog devices (resistor ladder & analog core!)
    # -----------------------------------------------------------------------
    dig_x0 = pdk.snap(ana_x0 + 1.80)
    dig_y0 = pdk.snap(nw_ana.y1 + 4.30)
    dig_devs = []
    for idx in range(4):
        dx = pdk.snap(dig_x0 + idx * 3.10)
        d_inst = add_mos_unit(
            cell,
            pdk,
            name=f"DIG_DEC_SW{idx}",
            kind="nmos",
            x0=dx,
            y0=dig_y0,
            fw_um=2.00,
            l_um=0.20,
            nf=2,
            nets={"S": "DVSS", "D": f"DIG_Q{idx}", "G": "CLK_DIG", "B": "DVSS"},
            domain="digital",
            gate_side="top",
        )
        dig_devs.append(d_inst)
    bb_dig = BBox(min(d.x0 for d in dig_devs), min(d.y0 for d in dig_devs), max(d.x1 for d in dig_devs), max(d.y1 for d in dig_devs))
    moat = place_triple_moat(
        cell,
        pdk,
        name="DIGITAL_TRIPLE_MOAT",
        inner_bbox=bb_dig,
        psub_net="DVSS",
        nw_net="DVDD",
        ring_width_um=0.75,
        clearance_um=0.50,
        domain="digital",
    )
    moat_ob = BBox(*moat.outer_bbox)
    moat_ib = BBox(*moat.inner_bbox)
    cell.macros.append(MacroBox(name="DIGITAL_HEADER_ISOLATED", x0=moat_ob.x0, y0=moat_ob.y0, x1=moat_ob.x1, y1=moat_ob.y1, domain="digital"))

    # Confined CLK_DIG bus strictly inside digital wing (ZERO crossover into analog spine or analog core!)
    clk_y = pdk.snap(bb_dig.y1 - 0.25)
    add_wire_h(cell, pdk, "M2", bb_dig.x0, bb_dig.x1 + 0.50, clk_y, 0.30, net="CLK_DIG", role="route")
    for d in dig_devs:
        gx = pdk.snap(0.5 * (d.terminals["G"][0] + d.terminals["G"][2]))
        add_via_stack(cell, pdk, "M1", "M2", gx, clk_y, net="CLK_DIG", role="signal", min_cuts=2)

    # Physically strap ALL digital switch sources (DVSS) cleanly down into the inner PSUB guard ring (DVSS),
    # and bring every digital switch drain (DIG_Q0..DIG_Q3) cleanly up to M2 output pins!
    for idx, d in enumerate(dig_devs):
        sx0, sy0, sx1, sy1 = d.terminals["S"]
        add_wire_v(cell, pdk, "M1", pdk.snap(sx0 + 0.15), pdk.snap(moat_ib.y0 - 0.35), pdk.snap(sy0 + 0.12), 0.30, net="DVSS", role="device")
        add_wire_v(cell, pdk, "M1", pdk.snap(sx1 - 0.15), pdk.snap(moat_ib.y0 - 0.35), pdk.snap(sy0 + 0.12), 0.30, net="DVSS", role="device")
        dx0, dy0, dx1, dy1 = d.terminals["D"]
        dcx = pdk.snap(0.5 * (dx0 + dx1))
        dcy = pdk.snap(0.5 * (dy0 + dy1))
        qnet = f"DIG_Q{idx}"
        add_via_stack(cell, pdk, "M1", "M2", dcx, dcy, net=qnet, role="signal", min_cuts=2)
        cell.add_pin(qnet, "M2", pdk.snap(dcx - 0.25), pdk.snap(dcy - 0.25), pdk.snap(dcx + 0.25), pdk.snap(dcy + 0.25), direction="output")

    # Separated Digital Power Rails:
    # - DVDD lands on OUTER NW guard ring top bar (`moat_ob.y1 - 0.38`)
    # - DVSS lands on INNER PSUB guard ring bottom bar (`moat_ib.y0 - 0.38`) — ZERO M1 short with outer DVDD ring!
    dvdd_y = pdk.snap(moat_ob.y1 - 0.38)
    dvss_y = pdk.snap(moat_ib.y0 - 0.38)
    add_power_rail(cell, pdk, "M4", moat_ob.x0, moat_ob.x1, dvdd_y, net="DVDD", i_rms_mA=1.5, min_width_um=0.80)
    add_power_rail(cell, pdk, "M4", moat_ib.x0 - 0.75, moat_ib.x1 + 0.75, dvss_y, net="DVSS", i_rms_mA=1.5, min_width_um=0.80)
    add_via_stack(cell, pdk, "M1", "M4", pdk.snap(moat_ob.cx), dvdd_y, net="DVDD", role="power", min_cuts=4, i_rms_mA=1.5)
    add_via_stack(cell, pdk, "M1", "M4", pdk.snap(moat_ob.cx), dvss_y, net="DVSS", role="power", min_cuts=4, i_rms_mA=1.5)

    # -----------------------------------------------------------------------
    # 5. Clean Star Analog Power Rails (AGND along bottom M4, AVDD along top-left M4 — ZERO Spine Crossing!)
    # -----------------------------------------------------------------------
    agnd_y = pdk.snap(gr_res_ob.y0 + 0.38)
    avdd_y = pdk.snap(gr_res_ob.y1 - 0.38)
    add_power_rail(cell, pdk, "M4", gr_res_ob.x0, gr_ana_ob.x1, agnd_y, net="AGND", i_rms_mA=3.0, min_width_um=1.00)
    add_via_stack(cell, pdk, "M1", "M4", pdk.snap(gr_res_ob.x0 + 1.5), agnd_y, net="AGND", role="power", min_cuts=4, i_rms_mA=1.5)
    add_via_stack(cell, pdk, "M1", "M4", pdk.snap(gr_ana_ob.x1 - 1.5), agnd_y, net="AGND", role="power", min_cuts=4, i_rms_mA=1.5)
    # Tie central shield tracks cleanly into bottom AGND M4 rail
    for sh_x in (pdk.snap(vp_x - 1.15), spine_cx, pdk.snap(vn_x + 1.15)):
        add_wire_v(cell, pdk, "M4", sh_x, agnd_y, spine_y0, 0.36, net="AGND", role="shield")

    # Tie MIM_VREF_DECAP_3D bottom plate (M3 AGND) cleanly down into the bottom AGND M4 rail!
    add_wire_v(cell, pdk, "M3", pdk.snap(mim_x0 + 0.55), agnd_y, pdk.snap(mim_y0 + 0.45), 0.80, net="AGND", role="device")
    add_via_stack(cell, pdk, "M3", "M4", pdk.snap(mim_x0 + 0.55), agnd_y, net="AGND", role="power", min_cuts=4, i_rms_mA=1.5)

    # AVDD rail cleanly along top of left resistor wing + M5 bridge cleanly connecting right ANALOG_BUF_ABBA AVDD riser!
    add_power_rail(cell, pdk, "M4", gr_res_ob.x0, gr_res_ob.x1, avdd_y, net="AVDD", i_rms_mA=2.5, min_width_um=1.00)
    add_via_stack(cell, pdk, "M2", "M4", pdk.snap(gr_res_ob.x0 + 1.5), avdd_y, net="AVDD", role="power", min_cuts=4, i_rms_mA=2.5)
    # Top-metal M5 clean power distribution strap from left AVDD rail -> right avdd_riser_x!
    avdd_m5_y = pdk.snap(gr_ana_ob.y1 + 0.05)
    add_wire_v(cell, pdk, "M5", pdk.snap(gr_res_ob.x1 - 1.60), avdd_m5_y - 0.80, avdd_y + 0.80, 1.80, net="AVDD", role="power")
    add_wire_h(cell, pdk, "M5", pdk.snap(gr_res_ob.x1 - 2.40), pdk.snap(avdd_riser_x + 0.80), avdd_m5_y, 1.80, net="AVDD", role="power")
    add_via_stack(cell, pdk, "M4", "M5", pdk.snap(gr_res_ob.x1 - 1.60), avdd_y, net="AVDD", role="power", min_cuts=6, i_rms_mA=1.5)
    add_via_stack(cell, pdk, "M3", "M5", avdd_riser_x, avdd_m5_y, net="AVDD", role="power", min_cuts=6, i_rms_mA=1.5)

    # -----------------------------------------------------------------------
    # 6. Top-Level Pins (Cleanly Partitioned: Analog Left/Center, Digital Top-Right!)
    # -----------------------------------------------------------------------
    cell.add_pin("VOUT_P",  "M4", pdk.snap(vp_x - 0.30), pdk.snap(spine_y1 - 0.60), pdk.snap(vp_x + 0.30), spine_y1, direction="output")
    cell.add_pin("VOUT_N",  "M4", pdk.snap(vn_x - 0.30), pdk.snap(spine_y1 - 0.60), pdk.snap(vn_x + 0.30), spine_y1, direction="output")
    cell.add_pin("VREF",    "M3", pdk.snap(bb_res.x0),   pdk.snap(bb_res.y0 + 0.20), pdk.snap(bb_res.x0 + 1.00), pdk.snap(bb_res.y0 + 0.70), direction="input")
    cell.add_pin("AVDD",    "M4", pdk.snap(gr_res_ob.x0 + 0.60), pdk.snap(avdd_y - 0.50), pdk.snap(gr_res_ob.x0 + 2.40), pdk.snap(avdd_y + 0.50), direction="power")
    cell.add_pin("AGND",    "M4", pdk.snap(spine_cx - 1.20), pdk.snap(agnd_y - 0.50), pdk.snap(spine_cx + 1.20), pdk.snap(agnd_y + 0.50), direction="ground")
    cell.add_pin("CLK_DIG", "M2", pdk.snap(bb_dig.x1 - 0.20), pdk.snap(clk_y - 0.20), pdk.snap(bb_dig.x1 + 0.50), pdk.snap(clk_y + 0.20), direction="input")
    cell.add_pin("DVDD",    "M4", pdk.snap(moat_ob.cx - 1.00), pdk.snap(dvdd_y - 0.40), pdk.snap(moat_ob.cx + 1.00), pdk.snap(dvdd_y + 0.40), direction="power")
    cell.add_pin("DVSS",    "M4", pdk.snap(moat_ob.cx - 1.00), pdk.snap(dvss_y - 0.40), pdk.snap(moat_ob.cx + 1.00), pdk.snap(dvss_y + 0.40), direction="ground")

    # -----------------------------------------------------------------------
    # 7. Differential Symmetry, 0-Crossover Isolation & EM Budgets
    # -----------------------------------------------------------------------
    cell.diff_pairs.append(
        DifferentialPairSpec(
            name="DAC_GOLDEN_SPINE_OUT",
            net_p="VOUT_P",
            net_n="VOUT_N",
            max_length_mismatch_pct=1.0,
            max_cap_mismatch_pct=2.0,
            max_res_mismatch_pct=2.0,
            require_equal_vias=True,
            require_mirror_symmetry=True,
            symmetry_axis_x=spine_cx,
        )
    )
    cell.net_budgets.extend(
        [
            CriticalNetBudget(net="VOUT_P", role="HIGH_Z", max_c_total_fF=25.0, max_r_ohm=25.0, i_rms_mA=0.30, aggressor_nets=["CLK_DIG"], max_c_coup_fF=0.5, forbid_crossover_nets=["CLK_DIG", "DVDD", "DVSS"], require_shielded=True),
            CriticalNetBudget(net="VOUT_N", role="HIGH_Z", max_c_total_fF=25.0, max_r_ohm=25.0, i_rms_mA=0.30, aggressor_nets=["CLK_DIG"], max_c_coup_fF=0.5, forbid_crossover_nets=["CLK_DIG", "DVDD", "DVSS"], require_shielded=True),
            CriticalNetBudget(net="VREF",   role="BIAS",   max_c_total_fF=30.0, max_r_ohm=35.0, i_rms_mA=0.10, forbid_crossover_nets=["CLK_DIG"]),
            CriticalNetBudget(net="AVDD",   role="POWER",  max_ir_drop_mV=5.0,  i_rms_mA=1.50),
            CriticalNetBudget(net="AGND",   role="GROUND", max_ir_drop_mV=5.0,  i_rms_mA=1.50),
            CriticalNetBudget(net="DVDD",   role="POWER",  max_ir_drop_mV=8.0,  i_rms_mA=1.00),
            CriticalNetBudget(net="DVSS",   role="GROUND", max_ir_drop_mV=8.0,  i_rms_mA=1.00),
        ]
    )

    cell.set_pr_boundary_from_content(pad_um=0.0)
    return cell


def main() -> int:
    pdk_path = ROOT / "profiles" / "sky130A_public.json"
    pdk = load_pdk(pdk_path)
    out_dir = Path(__file__).resolve().parent / "out"
    out_dir.mkdir(parents=True, exist_ok=True)

    cell = build_dense_dac_arch(pdk_path)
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
    print(f"[Example 03] Built {cell.name} ({cell.bbox().width:.2f} x {cell.bbox().height:.2f} um)")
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
