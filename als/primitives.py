"""Gridded, DRC-clean, high-density parametric analog layout primitives."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .ir import BBox, DeviceInstance, FillKeepout, GuardRing, LayoutCell, MacroBox, MatchingGroup, ThermalSource, ViaArray
from .pdk import PDKProfile


def _pdk_has_distinct_li1(pdk: PDKProfile) -> bool:
    """Return True only for PDKs with a true Local Interconnect layer distinct from M1 (e.g. SKY130 li1 vs met1)."""
    if "LI1" not in pdk.layers or "M1" not in pdk.layers:
        return False
    return str(pdk.layers["LI1"].get("virtuoso_name", "LI1")) != str(pdk.layers["M1"].get("virtuoso_name", "M1"))


def _draw_gate_contacts_helper(
    cell: LayoutCell,
    pdk: PDKProfile,
    gbar_x0: float,
    gbar_x1: float,
    by0: float,
    by1: float,
    g_cx: float,
    g_cols: int,
    net_g: str,
) -> BBox:
    cell.add_rect("POLY", gbar_x0, by0, gbar_x1, by1, net=net_g, role="device")
    cy = pdk.snap(0.5 * (by0 + by1))
    add_via_array(cell, pdk, "LICON", g_cx, cy, rows=1, cols=g_cols, net=net_g, role="device", add_metal_pads=False)
    if _pdk_has_distinct_li1(pdk):
        cell.add_rect("LI1", gbar_x0, by0 + 0.04, gbar_x1, by1 - 0.04, net=net_g, role="device")
        add_via_array(cell, pdk, "MCON", g_cx, cy, rows=1, cols=g_cols, net=net_g, role="device", add_metal_pads=False)
    cell.add_rect("M1", gbar_x0, by0 + 0.04, gbar_x1, by1 - 0.04, net=net_g, role="device")
    return BBox(gbar_x0, by0 + 0.04, gbar_x1, by1 - 0.04)


def add_via_array(
    cell: LayoutCell,
    pdk: PDKProfile,
    via_type: str,
    cx: float,
    cy: float,
    rows: int,
    cols: int,
    net: str,
    role: str = "signal",
    add_metal_pads: bool = True,
) -> Tuple[ViaArray, BBox, BBox]:
    """Place a gridded multi-cut via array with exact DRC bottom/top metal enclosures."""
    cx = pdk.snap(cx)
    cy = pdk.snap(cy)
    vspec = pdk.via(via_type)
    bw, bh, tw, th = pdk.via_footprint(via_type, rows, cols)
    va = ViaArray(via_type=via_type, cx=cx, cy=cy, rows=rows, cols=cols, net=net, role=role)
    cell.vias.append(va)

    b_bb = BBox(pdk.snap(cx - bw / 2.0), pdk.snap(cy - bh / 2.0), pdk.snap(cx + bw / 2.0), pdk.snap(cy + bh / 2.0))
    t_bb = BBox(pdk.snap(cx - tw / 2.0), pdk.snap(cy - th / 2.0), pdk.snap(cx + tw / 2.0), pdk.snap(cy + th / 2.0))
    if add_metal_pads:
        pad_role = f"{role}_pad"
        cell.add_rect(vspec["bottom_layer"], b_bb.x0, b_bb.y0, b_bb.x1, b_bb.y1, net=net, role=pad_role)
        cell.add_rect(vspec["top_layer"], t_bb.x0, t_bb.y0, t_bb.x1, t_bb.y1, net=net, role=pad_role)
    return va, b_bb, t_bb


def add_via_stack(
    cell: LayoutCell,
    pdk: PDKProfile,
    src_layer: str,
    dst_layer: str,
    cx: float,
    cy: float,
    net: str,
    role: str = "signal_critical",
    min_cuts: int = 2,
    i_rms_mA: float = 0.0,
    prefer_horizontal: bool = True,
) -> List[ViaArray]:
    """Place a redundant multi-cut via stack between arbitrary metal layers."""
    chain = pdk.via_chain(src_layer, dst_layer)
    placed: List[ViaArray] = []
    for vname in chain:
        cuts = pdk.via_cuts_for_current(vname, i_rms_mA, min_cuts=min_cuts)
        if cuts <= 1:
            rows, cols = 1, 1
        elif cuts == 2:
            rows, cols = (1, 2) if prefer_horizontal else (2, 1)
        elif cuts <= 4:
            rows, cols = 2, 2
        else:
            cols = max(2, int(math.ceil(cuts ** 0.5)))
            rows = int(math.ceil(cuts / cols))
        va, _, _ = add_via_array(cell, pdk, vname, cx, cy, rows=rows, cols=cols, net=net, role=role)
        placed.append(va)
    return placed


def mos_unit_footprint(
    pdk: PDKProfile,
    kind: str,
    fw_um: float,
    l_um: float,
    nf: int,
    double_sided_gate: bool = False,
) -> Tuple[float, float]:
    """Compute exact (width, height) of a multi-finger MOS unit including single or double-sided poly gate tap bars."""
    dspec = pdk.devices[kind]
    sd = float(dspec["sd_width_um"])
    poly_ext = float(dspec["poly_ext_um"])
    imp_enc = float(dspec["imp_enc_um"])
    diff_w = nf * l_um + (nf + 1) * sd
    gate_bar_h = max(0.38, pdk.min_width("POLY") + 0.24)
    total_w = pdk.snap_up(diff_w + 2.0 * imp_enc)
    if str(dspec.get("mos_sd_style", "internal")) == "external_both":
        total_h = pdk.snap_up(fw_um + (2.06 if double_sided_gate else 1.46))
    elif double_sided_gate:
        total_h = pdk.snap_up(fw_um + 2.0 * poly_ext + 2.0 * gate_bar_h + 0.16)
    else:
        total_h = pdk.snap_up(fw_um + 2.0 * poly_ext + gate_bar_h + 0.16)
    return total_w, total_h


def add_mos_unit(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    kind: str,
    x0: float,
    y0: float,
    fw_um: float,
    l_um: float,
    nf: int,
    nets: Dict[str, str],
    is_dummy: bool = False,
    add_nwell: bool = True,
    domain: str = "analog",
    group: str = "",
    member: str = "",
    orientation: str = "R0",
    gate_side: str = "top",
    max_fw_um: float = 10.0,
    double_sided_gate: bool = False,
    device_role: str = "",
    external_source_bus: bool = False,
) -> DeviceInstance:
    """Create a tight, gridded, shared-diffusion multi-finger MOS unit with multi-cut S/D/G contacts.

    Auto-refingers if fw_um > max_fw_um to preserve compact aspect ratio and low gate resistance.
    """
    if kind not in ("nmos", "pmos"):
        raise ValueError(f"Unsupported MOS kind: {kind}")
    dspec = pdk.devices[kind]
    if fw_um > max_fw_um:
        mult = int(math.ceil(fw_um / max_fw_um))
        fw_um = pdk.snap(fw_um / mult)
        nf = nf * mult

    if fw_um < float(dspec["min_fw_um"]) - 1e-9:
        raise ValueError(f"{name}: fw_um={fw_um} < PDK min_fw_um={dspec['min_fw_um']}")
    if l_um < float(dspec["min_l_um"]) - 1e-9:
        raise ValueError(f"{name}: l_um={l_um} < PDK min_l_um={dspec['min_l_um']}")

    x0 = pdk.snap(x0)
    y0 = pdk.snap(y0)
    sd = float(dspec["sd_width_um"])
    poly_ext = float(dspec["poly_ext_um"])
    imp_enc = float(dspec["imp_enc_um"])
    gate_bar_h = pdk.snap_up(max(0.38, pdk.min_width("POLY") + 0.24))

    diff_w = pdk.snap(nf * l_um + (nf + 1) * sd)
    diff_x0 = pdk.snap(x0 + imp_enc)
    diff_x1 = pdk.snap(diff_x0 + diff_w)
    ext_both = (str(dspec.get("mos_sd_style", "internal")) == "external_both")
    bot_gate_bar_y0 = None
    bot_gate_bar_y1 = None
    if ext_both and double_sided_gate:
        bot_gate_bar_y0 = pdk.snap(y0)
        bot_gate_bar_y1 = pdk.snap(y0 + 0.42)
        diff_y0 = pdk.snap(y0 + 1.03)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + 0.61)
        gate_bar_y1 = pdk.snap(diff_y1 + 1.03)
        total_y1 = pdk.snap(diff_y1 + 1.03)
    elif ext_both and gate_side == "top":
        diff_y0 = pdk.snap(y0 + 0.43)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + 0.61)
        gate_bar_y1 = pdk.snap(diff_y1 + 1.03)
        total_y1 = pdk.snap(diff_y1 + 1.03)
    elif ext_both:
        gate_bar_y0 = pdk.snap(y0)
        gate_bar_y1 = pdk.snap(y0 + 0.42)
        diff_y0 = pdk.snap(y0 + 1.03)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        total_y1 = pdk.snap(diff_y1 + 0.43)
    elif double_sided_gate:
        bot_gate_bar_y0 = pdk.snap(y0 + 0.08)
        bot_gate_bar_y1 = pdk.snap(bot_gate_bar_y0 + gate_bar_h)
        diff_y0 = pdk.snap(bot_gate_bar_y1 + poly_ext)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + poly_ext)
        gate_bar_y1 = pdk.snap(gate_bar_y0 + gate_bar_h)
        total_y1 = pdk.snap(gate_bar_y1 + 0.08)
    elif gate_side == "top":
        diff_y0 = pdk.snap(y0 + poly_ext + 0.08)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + poly_ext)
        gate_bar_y1 = pdk.snap(gate_bar_y0 + gate_bar_h)
        total_y1 = pdk.snap(gate_bar_y1 + 0.08)
    else:
        gate_bar_y0 = pdk.snap(y0 + 0.08)
        gate_bar_y1 = pdk.snap(gate_bar_y0 + gate_bar_h)
        diff_y0 = pdk.snap(gate_bar_y1 + poly_ext)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        total_y1 = pdk.snap(diff_y1 + poly_ext + 0.08)
    total_x1 = pdk.snap(diff_x1 + imp_enc)

    net_s = nets.get("S", "VSS" if kind == "nmos" else "VDD")
    net_d = nets.get("D", net_s if is_dummy else "D")
    net_g = nets.get("G", net_s if is_dummy else "G")
    net_b = nets.get("B", "VSS" if kind == "nmos" else "VDD")

    # 1. Active diffusion & implant (+ optional individual N-Well for PMOS)
    cell.add_rect("DIFF", diff_x0, diff_y0, diff_x1, diff_y1, net=net_s, role="device")
    imp_lyr = "NSDM" if kind == "nmos" else "PSDM"
    cell.add_rect(
        imp_lyr,
        pdk.snap(diff_x0 - imp_enc),
        pdk.snap(diff_y0 - imp_enc),
        pdk.snap(diff_x1 + imp_enc),
        pdk.snap(diff_y1 + imp_enc),
        net=net_b,
        role="device",
    )
    if kind == "pmos" and add_nwell:
        nw_enc = float(dspec.get("nw_enc_um", 0.32))
        cell.add_rect(
            "NW",
            pdk.snap(diff_x0 - nw_enc),
            pdk.snap(min(diff_y0, gate_bar_y0) - nw_enc),
            pdk.snap(diff_x1 + nw_enc),
            pdk.snap(max(diff_y1, gate_bar_y1) + nw_enc),
            net=net_b,
            role="device",
        )

    # 2. Poly gate fingers + single or double-sided horizontal gate strap bars (4x lower Rg when double_sided_gate=True!)
    if double_sided_gate:
        poly_y0 = bot_gate_bar_y0
        poly_y1 = gate_bar_y1
    else:
        poly_y0 = pdk.snap(diff_y0 - poly_ext) if gate_side == "top" else gate_bar_y0
        poly_y1 = gate_bar_y1 if gate_side == "top" else pdk.snap(diff_y1 + poly_ext)
    first_gx0 = pdk.snap(diff_x0 + sd)
    last_gx1 = pdk.snap(diff_x0 + sd + (nf - 1) * (l_um + sd) + l_um)
    for fi in range(nf):
        gx0 = pdk.snap(diff_x0 + sd + fi * (l_um + sd))
        gx1 = pdk.snap(gx0 + l_um)
        cell.add_rect("POLY", gx0, poly_y0, gx1, poly_y1, net=net_g, role="device")

    # Continuous gate landing bar(s) on POLY + LI1 + M1 with exact DRC enclosure for 2-cut (or max fitting) LICON array
    licon_fp2 = pdk.via_footprint("LICON", 1, 2)
    req_gbar_w = pdk.snap_up(max(licon_fp2[0], licon_fp2[2], 0.64) + 0.04)
    if _pdk_has_distinct_li1(pdk):
        mcon_fp2 = pdk.via_footprint("MCON", 1, 2)
        req_gbar_w = pdk.snap_up(max(req_gbar_w, mcon_fp2[0], mcon_fp2[2]) + 0.04)
    diff_cx = 0.5 * (diff_x0 + diff_x1)
    gbar_x0 = pdk.snap(min(first_gx0, diff_cx - 0.5 * req_gbar_w))
    gbar_x1 = pdk.snap(max(last_gx1, diff_cx + 0.5 * req_gbar_w))
    gbar_x0 = max(diff_x0, gbar_x0)
    gbar_x1 = min(diff_x1, gbar_x1)
    gbar_w = gbar_x1 - gbar_x0
    g_cols = 1
    for cand_c in range(2, 7):
        fp_l = pdk.via_footprint("LICON", 1, cand_c)
        need_w = max(fp_l[0], fp_l[2])
        if _pdk_has_distinct_li1(pdk):
            fp_m = pdk.via_footprint("MCON", 1, cand_c)
            need_w = max(need_w, fp_m[0], fp_m[2])
        if need_w <= gbar_w + 1e-6:
            g_cols = cand_c
        else:
            break
    g_cx = pdk.snap(0.5 * (gbar_x0 + gbar_x1))

    gate_term_bb = _draw_gate_contacts_helper(cell, pdk, gbar_x0, gbar_x1, gate_bar_y0, gate_bar_y1, g_cx, g_cols, net_g)
    gate_bot_bb = (
        _draw_gate_contacts_helper(cell, pdk, gbar_x0, gbar_x1, bot_gate_bar_y0, bot_gate_bar_y1, g_cx, g_cols, net_g)
        if double_sided_gate and bot_gate_bar_y0 is not None
        else None
    )

    # 3. Source/Drain alternating metal straps with DRC-clean vertical multi-cut contact arrays
    licon_cs = float(pdk.via("LICON")["cut_size_um"])
    licon_sp = float(pdk.via("LICON")["cut_spacing_um"])
    mcon_cs = float(pdk.via("MCON")["cut_size_um"])
    mcon_sp = float(pdk.via("MCON")["cut_spacing_um"])
    licon_pitch = licon_cs + licon_sp
    mcon_pitch = mcon_cs + mcon_sp
    max_pitch = max(licon_pitch, mcon_pitch)

    # Guarantee full LICON (enc_top=0.08 -> 0.33um) and MCON (enc_bot/top=0.06 -> 0.29um) width enclosure!
    sd_w_li1 = pdk.snap_up(max(pdk.via_footprint("LICON", 1, 1)[2], pdk.via_footprint("MCON", 1, 1)[0], 0.34))
    sd_w_m1 = pdk.snap_up(max(pdk.via_footprint("MCON", 1, 1)[2], 0.30))
    m1_sp = pdk.layer_spacing("M1", sd_w_m1, sd_w_m1) + 0.08
    has_multi_s = (not ext_both) and (((nf + 1 + 1) // 2) > 1) and (not external_source_bus)
    has_multi_d = (not ext_both) and (((nf + 1) // 2) > 1)
    bus_h = pdk.snap_up(max(pdk.min_width("M1") + 0.08, 0.24))

    # Pre-compute exact clean Y bounds for S and D straps so contacts sit dead-center with full enclosure!
    s_my0 = pdk.snap(diff_y0 + 0.04)
    s_my1 = pdk.snap(diff_y1 - bus_h - m1_sp) if has_multi_d else pdk.snap(diff_y1 - 0.04)
    d_my0 = pdk.snap(diff_y0 + bus_h + m1_sp) if has_multi_s else pdk.snap(diff_y0 + 0.04)
    d_my1 = pdk.snap(diff_y1 - 0.04)

    def _fit_rows(span_h: float) -> int:
        usable = max(0.20, span_h - 0.20)
        r_cnt = int((usable - mcon_cs) / max_pitch) + 1
        return max(1, min(r_cnt, 8))

    s_rows = _fit_rows(s_my1 - s_my0)
    d_rows = _fit_rows(d_my1 - d_my0)

    s_boxes: List[BBox] = []
    d_boxes: List[BBox] = []
    for si in range(nf + 1):
        scx = pdk.snap(diff_x0 + si * (l_um + sd) + 0.5 * sd)
        is_src = (si % 2 == 0)
        sd_net = net_s if is_src else net_d
        my0, my1 = (s_my0, s_my1) if is_src else (d_my0, d_my1)
        rows_use = s_rows if is_src else d_rows
        scy = pdk.snap(0.5 * (my0 + my1))

        li_x0, li_x1 = pdk.snap(scx - 0.5 * sd_w_li1), pdk.snap(scx + 0.5 * sd_w_li1)
        m1_x0, m1_x1 = pdk.snap(scx - 0.5 * sd_w_m1), pdk.snap(scx + 0.5 * sd_w_m1)
        if _pdk_has_distinct_li1(pdk):
            cell.add_rect("LI1", li_x0, my0, li_x1, my1, net=sd_net, role="device")
        cell.add_rect("M1", m1_x0, my0, m1_x1, my1, net=sd_net, role="device")
        add_via_array(cell, pdk, "LICON", scx, scy, rows=rows_use, cols=1, net=sd_net, role="device", add_metal_pads=False)
        if _pdk_has_distinct_li1(pdk):
            add_via_array(cell, pdk, "MCON", scx, scy, rows=rows_use, cols=1, net=sd_net, role="device", add_metal_pads=False)
        box = BBox(m1_x0, my0, m1_x1, my1)
        (s_boxes if is_src else d_boxes).append(box)

    s_term = s_boxes[0]
    d_term = d_boxes[0] if d_boxes else s_boxes[0]
    if ext_both:
        # Match native Foundry PCell connectSD="Both": external S top bar [diff_y1+0.19..0.42], D bottom bar [diff_y0-0.42..-0.19]
        s_bus_y0, s_bus_y1 = pdk.snap(diff_y1 + 0.19), pdk.snap(diff_y1 + 0.42)
        for sb in s_boxes:
            cell.add_rect("M1", sb.x0, pdk.snap(diff_y1 - 0.04), sb.x1, s_bus_y1, net=net_s, role="device")
        cell.add_rect("M1", s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1, net=net_s, role="device")
        d_bus_y0, d_bus_y1 = pdk.snap(diff_y0 - 0.42), pdk.snap(diff_y0 - 0.19)
        for db in d_boxes:
            cell.add_rect("M1", db.x0, d_bus_y0, db.x1, pdk.snap(diff_y0 + 0.04), net=net_d, role="device")
        cell.add_rect("M1", d_boxes[0].x0, d_bus_y0, d_boxes[-1].x1, d_bus_y1, net=net_d, role="device")
        # Expose router-safe terminal tap boxes squarely on real PCell M1 pin shapes, well-clear of Gate bar!
        if gate_side == "top" or double_sided_gate:
            s_term = BBox(s_boxes[0].x0, pdk.snap(diff_y0 + 0.25), s_boxes[0].x1, pdk.snap(min(diff_y0 + 0.85, diff_y1 - 0.25)))
            d_term = BBox(d_boxes[0].x0, pdk.snap(diff_y0 + 0.35), d_boxes[-1].x1, pdk.snap(diff_y1 - 0.35))
        else:
            s_term = BBox(s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1)
            d_term = BBox(d_boxes[0].x0, pdk.snap(diff_y0 + 0.35), d_boxes[-1].x1, pdk.snap(diff_y1 - 0.35))
    else:
        if has_multi_s:
            s_bus_y0 = pdk.snap(diff_y0)
            s_bus_y1 = pdk.snap(diff_y0 + bus_h)
            cell.add_rect("M1", s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1, net=net_s, role="device_strap")
            s_term = BBox(s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1)
        if has_multi_d:
            d_bus_y1 = pdk.snap(diff_y1)
            d_bus_y0 = pdk.snap(diff_y1 - bus_h)
            cell.add_rect("M1", d_boxes[0].x0, d_bus_y0, d_boxes[-1].x1, d_bus_y1, net=net_d, role="device_strap")
            d_term = BBox(d_boxes[0].x0, d_bus_y0, d_boxes[-1].x1, d_bus_y1)

    terms_dict = {
        "S": s_term.to_list(),
        "D": d_term.to_list(),
        "G": gate_term_bb.to_list(),
    }
    nets_dict = {"S": net_s, "D": net_d, "G": net_g, "B": net_b}
    if gate_bot_bb is not None:
        terms_dict["G_BOT"] = gate_bot_bb.to_list()
        nets_dict["G_BOT"] = net_g

    inst = DeviceInstance(
        name=name,
        kind=("dummy_" + kind) if is_dummy else kind,
        x0=x0,
        y0=y0,
        x1=total_x1,
        y1=total_y1,
        orientation=orientation,
        is_dummy=is_dummy,
        domain=domain,
        group=group,
        member=member,
        device_role=device_role or ("TRUE_DUMMY" if is_dummy else "ACTIVE"),
        params={"fw_um": fw_um, "l_um": l_um, "nf": nf, "gate_side": gate_side, "double_sided_gate": double_sided_gate, "pcell_origin_xy": [round(first_gx0, 4), round(diff_y0, 4)], "s_bar_xs": [round(b.cx, 4) for b in s_boxes]},
        terminals=terms_dict,
        nets=nets_dict,
    )
    cell.devices.append(inst)
    return inst


def place_abba_pair(
    cell: LayoutCell,
    pdk: PDKProfile,
    group_name: str,
    kind: str,
    origin_x: float,
    origin_y: float,
    fw_um: float,
    l_um: float,
    nf_per_unit: int,
    nets_a: Dict[str, str],
    nets_b: Dict[str, str],
    dummy_tie_net: str,
    rows: int = 2,
    domain: str = "analog",
    col_gap_um: Optional[float] = None,
    row_gap_um: Optional[float] = None,
) -> Dict[str, object]:
    """Place a tight 1D or 2D ABBA common-centroid matched pair with flanking dummies & symmetric N-Well.

    Row 0: D | A | B | B | A | D
    Row 1: D | B | A | A | B | D   (true 2D common-centroid: DeltaX = 0, DeltaY = 0!)
    """
    uw, uh = mos_unit_footprint(pdk, kind, fw_um, l_um, nf_per_unit)
    # Compact spacing that strictly satisfies DIFF, IMP, POLY, and M1 spacing rules
    min_col_gap = pdk.snap_up(max(pdk.layer_spacing("DIFF") + 0.10, pdk.layer_spacing("M1") + 0.22))
    min_row_gap = pdk.snap_up(max(pdk.layer_spacing("POLY") + 0.36, 0.56))
    cg = pdk.snap_up(col_gap_um) if col_gap_um is not None else min_col_gap
    rg = pdk.snap_up(row_gap_um) if row_gap_um is not None else min_row_gap

    pattern_rows = [["D", "A", "B", "B", "A", "D"]]
    if rows >= 2:
        pattern_rows.append(["D", "B", "A", "A", "B", "D"])
    for extra in range(2, rows):
        pattern_rows.append(pattern_rows[extra % 2])

    units_a: List[DeviceInstance] = []
    units_b: List[DeviceInstance] = []
    dummies: List[DeviceInstance] = []
    all_units: List[DeviceInstance] = []

    for r_idx, row_pat in enumerate(pattern_rows):
        uy = pdk.snap(origin_y + r_idx * (uh + rg))
        # Alternate gate side top/bottom on row 0 vs row 1 for symmetric aesthetic routing channel!
        gate_side = "top" if (r_idx % 2 == 0) else "bottom"
        for c_idx, code in enumerate(row_pat):
            ux = pdk.snap(origin_x + c_idx * (uw + cg))
            if code == "D":
                d_nets = {"S": dummy_tie_net, "D": dummy_tie_net, "G": dummy_tie_net, "B": dummy_tie_net}
                inst = add_mos_unit(
                    cell,
                    pdk,
                    name=f"{group_name}_D_r{r_idx}c{c_idx}",
                    kind=kind,
                    x0=ux,
                    y0=uy,
                    fw_um=fw_um,
                    l_um=l_um,
                    nf=nf_per_unit,
                    nets=d_nets,
                    is_dummy=True,
                    add_nwell=False,
                    domain=domain,
                    group=group_name,
                    member="DUMMY",
                    gate_side=gate_side,
                )
                dummies.append(inst)
            elif code == "A":
                inst = add_mos_unit(
                    cell,
                    pdk,
                    name=f"{group_name}_A_r{r_idx}c{c_idx}",
                    kind=kind,
                    x0=ux,
                    y0=uy,
                    fw_um=fw_um,
                    l_um=l_um,
                    nf=nf_per_unit,
                    nets=nets_a,
                    is_dummy=False,
                    add_nwell=False,
                    domain=domain,
                    group=group_name,
                    member="A",
                    gate_side=gate_side,
                )
                units_a.append(inst)
            else:
                inst = add_mos_unit(
                    cell,
                    pdk,
                    name=f"{group_name}_B_r{r_idx}c{c_idx}",
                    kind=kind,
                    x0=ux,
                    y0=uy,
                    fw_um=fw_um,
                    l_um=l_um,
                    nf=nf_per_unit,
                    nets=nets_b,
                    is_dummy=False,
                    add_nwell=False,
                    domain=domain,
                    group=group_name,
                    member="B",
                    gate_side=gate_side,
                )
                units_b.append(inst)
            all_units.append(inst)

    bb = BBox(
        min(u.x0 for u in all_units),
        min(u.y0 for u in all_units),
        max(u.x1 for u in all_units),
        max(u.y1 for u in all_units),
    )

    well_bb: Optional[BBox] = None
    if kind == "pmos":
        nw_enc = pdk.snap_up(max(float(pdk.devices["pmos"].get("nw_enc_um", 0.32)) + 0.20, 0.52))
        well_bb = bb.expand(nw_enc)
        well_net = nets_a.get("B", dummy_tie_net)
        cell.add_rect("NW", well_bb.x0, well_bb.y0, well_bb.x1, well_bb.y1, net=well_net, role="device")

    mg = MatchingGroup(
        name=group_name,
        pattern="2D_ABBA" if rows >= 2 else "1D_ABBA",
        members={
            "A": [u.name for u in units_a],
            "B": [u.name for u in units_b],
        },
        dummies=[d.name for d in dummies],
        require_same_orientation=True,
        require_wpe_symmetry=(kind == "pmos"),
        well_bbox=well_bb.to_list() if well_bb else None,
    )
    cell.matching_groups.append(mg)
    cell.macros.append(MacroBox(name=group_name, x0=bb.x0, y0=bb.y0, x1=bb.x1, y1=bb.y1, domain=domain))
    return {
        "bbox": bb,
        "well_bbox": well_bb,
        "units_a": units_a,
        "units_b": units_b,
        "dummies": dummies,
        "all_units": all_units,
        "center_x": pdk.snap(bb.cx),
        "center_y": pdk.snap(bb.cy),
    }


def place_resistor_array(
    cell: LayoutCell,
    pdk: PDKProfile,
    group_name: str,
    origin_x: float,
    origin_y: float,
    rows: int,
    cols: int,
    w_um: float,
    seg_l_um: float,
    active_count: int,
    net_prefix: str,
    dummy_net: str = "AGND",
    add_side_dummies: bool = True,
    domain: str = "analog",
) -> Dict[str, object]:
    """Place a dense, seamless rectangular matched resistor array with automatic dummy hole-filling.

    Enforces PDK resistor max_seg_l_um preflight check to prevent Pcell/DRC traps.
    """
    rspec = pdk.devices["resistor"]
    if w_um < float(rspec["min_w_um"]) - 1e-9:
        raise ValueError(f"{group_name}: resistor w={w_um} < min_w={rspec['min_w_um']}")
    if seg_l_um > float(rspec["max_seg_l_um"]) + 1e-9:
        raise ValueError(
            f"{group_name}: PDK TRAP resistor seg_l={seg_l_um}um > max_seg_l={rspec['max_seg_l_um']}um"
        )

    pitch_x = pdk.snap_up(w_um + float(rspec.get("seg_pitch_extra_um", 0.40)))
    head_ext = float(rspec.get("head_ext_um", 0.50))
    unit_h = pdk.snap_up(seg_l_um + 2.0 * head_ext)
    row_gap = pdk.snap_up(max(pdk.layer_spacing("POLY") + 0.35, 0.60))
    total_cols = cols + (2 if add_side_dummies else 0)
    total_slots = rows * cols
    if active_count > total_slots:
        raise ValueError(f"{group_name}: active_count={active_count} > rows*cols={total_slots}")

    active_insts: List[DeviceInstance] = []
    active_coords: List[Tuple[int, int]] = []
    dummy_insts: List[DeviceInstance] = []
    # Symmetrically center active slots in any partially-filled row so X-centroid DeltaX == 0.000!
    row_active_counts = []
    rem = active_count
    for r in range(rows):
        take = min(cols, rem)
        row_active_counts.append(take)
        rem -= take
    active_idx = 0
    for r in range(rows):
        ry0 = pdk.snap(origin_y + r * (unit_h + row_gap))
        ry1 = pdk.snap(ry0 + unit_h)
        r_act = row_active_counts[r]
        pad_left = (cols - r_act) // 2
        pad_right = cols - r_act - pad_left
        inner_offset = 1 if add_side_dummies else 0
        for c in range(total_cols):
            rx0 = pdk.snap(origin_x + c * pitch_x)
            rx1 = pdk.snap(rx0 + w_um)
            is_edge_dummy = add_side_dummies and (c == 0 or c == total_cols - 1)
            inner_c = c - inner_offset
            is_fill_dummy = (not is_edge_dummy) and (inner_c < pad_left or inner_c >= cols - pad_right)
            is_dum = is_edge_dummy or is_fill_dummy
            if is_dum:
                n_bot = dummy_net
                n_top = dummy_net
                inst_name = f"{group_name}_RDUM_r{r}c{c}"
            else:
                n_bot = f"{net_prefix}_N{active_idx}"
                n_top = f"{net_prefix}_P{active_idx}"
                inst_name = f"{group_name}_R{active_idx}"
                active_idx += 1

            # Poly body + RESID marker + dual-cut head contacts on M1
            cell.add_rect("POLY", rx0, ry0, rx1, ry1, net=n_bot, role="device")
            cell.add_rect("RESID", rx0, pdk.snap(ry0 + head_ext), rx1, pdk.snap(ry1 - head_ext), net=n_bot, role="device")
            cx = pdk.snap(0.5 * (rx0 + rx1))
            by = pdk.snap(ry0 + 0.5 * head_ext)
            ty = pdk.snap(ry1 - 0.5 * head_ext)
            add_via_array(cell, pdk, "LICON", cx, by, rows=1, cols=2, net=n_bot, role="device")
            add_via_array(cell, pdk, "MCON", cx, by, rows=1, cols=2, net=n_bot, role="device")
            add_via_array(cell, pdk, "LICON", cx, ty, rows=1, cols=2, net=n_top, role="device")
            add_via_array(cell, pdk, "MCON", cx, ty, rows=1, cols=2, net=n_top, role="device")

            inst = DeviceInstance(
                name=inst_name,
                kind="dummy_res" if is_dum else "resistor",
                x0=rx0,
                y0=ry0,
                x1=rx1,
                y1=ry1,
                is_dummy=is_dum,
                domain=domain,
                group=group_name,
                member="DUMMY" if is_dum else ("L" if c < total_cols / 2 else "R"),
                params={"w_um": w_um, "seg_l_um": seg_l_um},
                terminals={
                    "MINUS": [rx0, ry0, rx1, pdk.snap(ry0 + head_ext)],
                    "PLUS": [rx0, pdk.snap(ry1 - head_ext), rx1, ry1],
                },
                nets={"MINUS": n_bot, "PLUS": n_top},
            )
            cell.devices.append(inst)
            if is_dum:
                dummy_insts.append(inst)
            else:
                active_insts.append(inst)
                active_coords.append((r, inner_c))

    all_r = active_insts + dummy_insts
    bb = BBox(min(i.x0 for i in all_r), min(i.y0 for i in all_r), max(i.x1 for i in all_r), max(i.y1 for i in all_r))

    # Split active resistors symmetrically by palindromic ABBA mirror parity for exact 2D common-centroid!
    grp_a = [inst.name for inst, (rr, cc) in zip(active_insts, active_coords) if (rr + min(cc, cols - 1 - cc)) % 2 == 0]
    grp_b = [inst.name for inst, (rr, cc) in zip(active_insts, active_coords) if (rr + min(cc, cols - 1 - cc)) % 2 == 1]
    if grp_a and grp_b:
        cell.matching_groups.append(
            MatchingGroup(
                name=group_name,
                pattern="SEAMLESS_RES_ARRAY_DUMMY_FILL",
                members={"EVEN": grp_a, "ODD": grp_b},
                dummies=[d.name for d in dummy_insts],
                require_same_orientation=True,
                require_wpe_symmetry=False,
            )
        )
    cell.macros.append(MacroBox(name=group_name, x0=bb.x0, y0=bb.y0, x1=bb.x1, y1=bb.y1, domain=domain))
    return {"bbox": bb, "active": active_insts, "dummies": dummy_insts}


def place_mim_array(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    top_net: str,
    bot_net: str,
    nx: int = 2,
    ny: int = 1,
    over_active: bool = True,
) -> Dict[str, object]:
    """Place a 3D MIM capacitor array (legally stacked over active M1/M2 blocks when PDK permits)."""
    mspec = pdk.devices["mim_cap"]
    if over_active and not bool(mspec.get("legal_over_active", False)):
        raise ValueError(f"PDK '{pdk.name}' forbids MIM-over-active stacking!")
    bot_lyr = mspec["bottom_metal"]
    top_lyr = mspec["top_metal"]
    margin = float(mspec.get("margin_um", 0.80))
    gap = pdk.snap_up(max(pdk.layer_spacing("MIM"), pdk.layer_spacing(bot_lyr, 4.0, 4.0), pdk.layer_spacing(top_lyr, 4.0, 4.0)) + 0.20)

    x0, y0, x1, y1 = pdk.snap(x0), pdk.snap(y0), pdk.snap(x1), pdk.snap(y1)
    avail_w = (x1 - x0) - (nx - 1) * gap
    avail_h = (y1 - y0) - (ny - 1) * gap
    uw = pdk.snap_down(avail_w / nx)
    uh = pdk.snap_down(avail_h / ny)
    if uw < pdk.min_width("MIM") + 2.0 * margin or uh < pdk.min_width("MIM") + 2.0 * margin:
        raise ValueError(f"{name}: MIM footprint ({uw:.2f}x{uh:.2f}um) too small for {nx}x{ny} array")

    cap_dens = float(mspec.get("cap_density_fF_um2", 2.0))
    total_cap_fF = 0.0
    plates: List[DeviceInstance] = []
    top_taps: List[Tuple[float, float]] = []
    bot_taps: List[Tuple[float, float]] = []
    via_bt = pdk.via_between(bot_lyr, top_lyr)

    for iy in range(ny):
        py0 = pdk.snap(y0 + iy * (uh + gap))
        py1 = pdk.snap(py0 + uh)
        for ix in range(nx):
            px0 = pdk.snap(x0 + ix * (uw + gap))
            px1 = pdk.snap(px0 + uw)
            # Bottom plate
            cell.add_rect(bot_lyr, px0, py0, px1, py1, net=bot_net, role="mim")
            # Dielectric / MIM top plate inset by margin
            mx0, my0 = pdk.snap(px0 + margin), pdk.snap(py0 + margin)
            mx1, my1 = pdk.snap(px1 - margin), pdk.snap(py1 - margin)
            cell.add_rect("MIM", mx0, my0, mx1, my1, net=top_net, role="mim")
            cell.add_rect(top_lyr, mx0, my0, mx1, my1, net=top_net, role="mim")
            cap_fF = (mx1 - mx0) * (my1 - my0) * cap_dens
            total_cap_fF += cap_fF

            # Bottom tap edge (south-west corner outside MIM dielectric) and top tap (center-north)
            bt_x = pdk.snap(px0 + 0.5 * margin)
            bt_y = pdk.snap(py0 + 0.5 * margin)
            tt_x = pdk.snap(0.5 * (mx0 + mx1))
            tt_y = pdk.snap(my1 - 0.5 * min(1.0, my1 - my0))
            bot_taps.append((bt_x, bt_y))
            top_taps.append((tt_x, tt_y))

            inst = DeviceInstance(
                name=f"{name}_C{iy}_{ix}",
                kind="mim_cap",
                x0=px0,
                y0=py0,
                x1=px1,
                y1=py1,
                domain="analog",
                group=name,
                params={
                    "w_um": round(mx1 - mx0, 4),
                    "l_um": round(my1 - my0, 4),
                    "cap_fF": round(cap_fF, 2),
                    "bottom_metal": bot_lyr,
                    "top_metal": top_lyr,
                },
                terminals={"BOT": [px0, py0, px1, py1], "TOP": [mx0, my0, mx1, my1]},
                nets={"BOT": bot_net, "TOP": top_net},
            )
            cell.devices.append(inst)
            plates.append(inst)

    # Tie all top plates symmetrically on top_lyr and bottom plates along bottom edge
    if nx > 1 or ny > 1:
        # Horizontal top-plate bridge between columns on top_lyr
        for iy in range(ny):
            row_plates = plates[iy * nx : (iy + 1) * nx]
            cy = pdk.snap(0.5 * (row_plates[0].y0 + row_plates[0].y1))
            w_tie = pdk.snap_up(max(pdk.min_width(top_lyr) * 2.0, 0.60))
            cell.add_rect(
                top_lyr,
                pdk.snap(row_plates[0].x0 + margin),
                pdk.snap(cy - 0.5 * w_tie),
                pdk.snap(row_plates[-1].x1 - margin),
                pdk.snap(cy + 0.5 * w_tie),
                net=top_net,
                role="mim_route",
            )
            # Bottom-plate bridge on bottom_lyr along southern margin
            cell.add_rect(
                bot_lyr,
                row_plates[0].x0,
                row_plates[0].y0,
                row_plates[-1].x1,
                pdk.snap(row_plates[0].y0 + max(margin * 0.75, pdk.min_width(bot_lyr))),
                net=bot_net,
                role="mim_route",
            )
        if ny > 1:
            cx_top = pdk.snap(0.5 * (x0 + x1))
            w_tie = pdk.snap_up(max(pdk.min_width(top_lyr) * 2.0, 0.60))
            cell.add_rect(top_lyr, pdk.snap(cx_top - 0.5 * w_tie), pdk.snap(y0 + margin), pdk.snap(cx_top + 0.5 * w_tie), pdk.snap(y1 - margin), net=top_net, role="mim_route")
            cell.add_rect(bot_lyr, x0, y0, pdk.snap(x0 + max(margin * 0.75, pdk.min_width(bot_lyr))), y1, net=bot_net, role="mim_route")

    bb = BBox(x0, y0, x1, y1)
    return {
        "bbox": bb,
        "plates": plates,
        "total_cap_fF": round(total_cap_fF, 2),
        "top_taps": top_taps,
        "bot_taps": bot_taps,
        "bottom_metal": bot_lyr,
        "top_metal": top_lyr,
        "via_bt": via_bt,
    }


def place_guard_ring(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    inner_bbox: BBox,
    net: str,
    kind: str = "PSUB",
    ring_width_um: Optional[float] = None,
    clearance_um: float = 0.60,
    domain: str = "analog",
) -> GuardRing:
    """Place a closed, flush 4-bar guard ring (PSUB or NW) with continuous multi-cut contact arrays."""
    rw = pdk.snap_up(ring_width_um or max(float(pdk.reliability["min_guard_ring_width_um"]), 0.72))
    clr = pdk.snap_up(clearance_um)
    ix0 = pdk.snap(inner_bbox.x0 - clr)
    iy0 = pdk.snap(inner_bbox.y0 - clr)
    ix1 = pdk.snap(inner_bbox.x1 + clr)
    iy1 = pdk.snap(inner_bbox.y1 + clr)
    ox0 = pdk.snap(ix0 - rw)
    oy0 = pdk.snap(iy0 - rw)
    ox1 = pdk.snap(ix1 + rw)
    oy1 = pdk.snap(iy1 + rw)

    imp_lyr = "PSDM" if kind == "PSUB" else "NSDM"
    bars = [
        (ox0, oy0, ox1, iy0),  # bottom
        (ox0, iy1, ox1, oy1),  # top
        (ox0, iy0, ix0, iy1),  # left
        (ix1, iy0, ox1, iy1),  # right
    ]
    has_li1 = _pdk_has_distinct_li1(pdk)
    for bx0, by0, bx1, by1 in bars:
        cell.add_rect("TAP", bx0, by0, bx1, by1, net=net, role="guard")
        cell.add_rect(imp_lyr, pdk.snap(bx0 - 0.10), pdk.snap(by0 - 0.10), pdk.snap(bx1 + 0.10), pdk.snap(by1 + 0.10), net=net, role="guard")
        if has_li1:
            cell.add_rect("LI1", bx0, by0, bx1, by1, net=net, role="guard")
        cell.add_rect("M1", bx0, by0, bx1, by1, net=net, role="guard")
        if kind == "NW":
            cell.add_rect("NW", pdk.snap(bx0 - 0.22), pdk.snap(by0 - 0.22), pdk.snap(bx1 + 0.22), pdk.snap(by1 + 0.22), net=net, role="guard")

    # Pitch-driven continuous contact arrays along ALL 4 sides (NO artificial cap like min(20,...)!)
    v_licon = pdk.via("LICON")
    licon_pitch = float(v_licon["cut_size_um"]) + float(v_licon["cut_spacing_um"])
    licon_sp = float(v_licon["cut_spacing_um"])
    if has_li1:
        v_mcon = pdk.via("MCON")
        eff_pitch = max(licon_pitch, float(v_mcon["cut_size_um"]) + float(v_mcon["cut_spacing_um"]))
        eff_sp = max(licon_sp, float(v_mcon["cut_spacing_um"]))
        eff_enc = max(
            float(v_licon.get("enclosure_bottom_um", 0.08)),
            float(v_licon.get("enclosure_top_um", 0.08)),
            float(v_mcon.get("enclosure_bottom_um", 0.08)),
            float(v_mcon.get("enclosure_top_um", 0.08)),
        )
    else:
        eff_pitch = licon_pitch
        eff_sp = licon_sp
        eff_enc = max(float(v_licon.get("enclosure_bottom_um", 0.08)), float(v_licon.get("enclosure_top_um", 0.08)))
    margin = max(0.12, eff_enc + 0.04)
    h_span = max(0.20, (ox1 - ox0) - 2.0 * rw - 2.0 * margin)
    v_span = max(0.20, (iy1 - iy0) - 2.0 * margin)
    h_cols = max(2, int((h_span + eff_sp) / eff_pitch))
    v_rows = max(2, int((v_span + eff_sp) / eff_pitch))
    for cy in (pdk.snap(0.5 * (oy0 + iy0)), pdk.snap(0.5 * (iy1 + oy1))):
        cx = pdk.snap(0.5 * (ox0 + ox1))
        add_via_array(cell, pdk, "LICON", cx, cy, rows=1, cols=h_cols, net=net, role="guard", add_metal_pads=False)
        if has_li1:
            add_via_array(cell, pdk, "MCON", cx, cy, rows=1, cols=h_cols, net=net, role="guard", add_metal_pads=False)
    for cx in (pdk.snap(0.5 * (ox0 + ix0)), pdk.snap(0.5 * (ix1 + ox1))):
        cy = pdk.snap(0.5 * (iy0 + iy1))
        add_via_array(cell, pdk, "LICON", cx, cy, rows=v_rows, cols=1, net=net, role="guard", add_metal_pads=False)
        if has_li1:
            add_via_array(cell, pdk, "MCON", cx, cy, rows=v_rows, cols=1, net=net, role="guard", add_metal_pads=False)

    gr = GuardRing(
        name=name,
        kind=kind,
        net=net,
        outer_bbox=[ox0, oy0, ox1, oy1],
        inner_bbox=[ix0, iy0, ix1, iy1],
        ring_width_um=rw,
        domain=domain,
    )
    cell.guard_rings.append(gr)
    return gr


def place_triple_moat(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    inner_bbox: BBox,
    psub_net: str = "AGND",
    nw_net: str = "AVDD",
    ring_width_um: Optional[float] = None,
    clearance_um: float = 0.60,
    domain: str = "digital",
) -> GuardRing:
    """Place a double/triple isolation moat (inner PSUB + outer NW ring) around noisy digital blocks."""
    g1 = place_guard_ring(cell, pdk, f"{name}_INNER_PSUB", inner_bbox, net=psub_net, kind="PSUB", ring_width_um=ring_width_um, clearance_um=clearance_um, domain=domain)
    g2 = place_guard_ring(cell, pdk, f"{name}_OUTER_NW", BBox(*g1.outer_bbox), net=nw_net, kind="NW", ring_width_um=ring_width_um, clearance_um=0.65, domain=domain)
    moat = GuardRing(
        name=name,
        kind="TRIPLE_MOAT",
        net=f"{psub_net}/{nw_net}",
        outer_bbox=g2.outer_bbox,
        inner_bbox=g1.inner_bbox,
        ring_width_um=pdk.snap(g1.ring_width_um + g2.ring_width_um + 0.65),
        domain=domain,
    )
    cell.guard_rings.append(moat)
    return moat


def place_double_guard_ring(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    inner_bbox: BBox,
    inner_net: str = "VSS",
    outer_net: str = "VDD",
    inner_kind: str = "PSUB",
    use_dnw: bool = False,
    ring_width_um: Optional[float] = None,
    clearance_um: float = 0.60,
    domain: str = "analog",
) -> Dict[str, Any]:
    """Place a reusable double guard ring (inner PSUB + outer NW, or reverse) with optional Deep N-Well isolation."""
    outer_kind = "NW" if inner_kind == "PSUB" else "PSUB"
    g_in = place_guard_ring(cell, pdk, f"{name}_INNER_{inner_kind}", inner_bbox, net=inner_net, kind=inner_kind, ring_width_um=ring_width_um, clearance_um=clearance_um, domain=domain)
    g_out = place_guard_ring(cell, pdk, f"{name}_OUTER_{outer_kind}", BBox(*g_in.outer_bbox), net=outer_net, kind=outer_kind, ring_width_um=ring_width_um, clearance_um=0.65, domain=domain)
    dnw_bbox: Optional[BBox] = None
    if use_dnw and "DNW" in pdk.layers:
        ob = BBox(*g_out.outer_bbox)
        dnw_bbox = BBox(pdk.snap(ob.x0 + 0.25), pdk.snap(ob.y0 + 0.25), pdk.snap(ob.x1 - 0.25), pdk.snap(ob.y1 - 0.25))
        cell.add_rect("DNW", dnw_bbox.x0, dnw_bbox.y0, dnw_bbox.x1, dnw_bbox.y1, net=outer_net, role="guard")
    return {
        "inner_ring": g_in,
        "outer_ring": g_out,
        "dnw_bbox": dnw_bbox,
        "outer_bbox": BBox(*g_out.outer_bbox),
    }


def _synthesize_ratio_matrix(ratios: Dict[str, int]) -> List[List[str]]:
    """Synthesize a balanced 2D common-centroid placement matrix for common analog ratios (1:8, 1:4, 1:2:1, 1:2:4, etc.)."""
    keys = list(ratios.keys())
    counts = [int(ratios[k]) for k in keys]
    if len(keys) == 2 and sorted(counts) == [1, 8]:
        k1 = keys[0] if counts[0] == 1 else keys[1]
        k8 = keys[1] if counts[0] == 1 else keys[0]
        return [[k8, k8, k8], [k8, k1, k8], [k8, k8, k8]]
    if len(keys) == 2 and sorted(counts) == [1, 4]:
        k1 = keys[0] if counts[0] == 1 else keys[1]
        k4 = keys[1] if counts[0] == 1 else keys[0]
        return [[k4, k4, k1, k4, k4]]
    total = sum(counts)
    odd_keys = [k for k, c in ratios.items() if c % 2 == 1]
    if len(odd_keys) == 1 and all((c % 2 == 0 or k == odd_keys[0]) for k, c in ratios.items()):
        center_k = odd_keys[0]
        half_seq: List[str] = []
        for k, c in ratios.items():
            rem = (c - 1) // 2 if k == center_k else c // 2
            half_seq.extend([k] * rem)
        return [half_seq + [center_k] + list(reversed(half_seq))]
    if not odd_keys and total >= 4 and (total % 2 == 0):
        half_seq = []
        for k, c in ratios.items():
            if c % 4 == 0:
                half_seq.extend([k] * (c // 4))
            else:
                half_seq.extend([k] * (c // 2))
        if len(half_seq) * 4 == total:
            r0 = half_seq + list(reversed(half_seq))
            r1 = list(reversed(half_seq)) + half_seq
            return [r0, r1]
        half_1d: List[str] = []
        for k, c in ratios.items():
            half_1d.extend([k] * (c // 2))
        return [half_1d + list(reversed(half_1d))]
    raise ValueError(f"Unsupported automatic ratio synthesis for {ratios}; pass an explicit pattern_matrix.")


def place_common_centroid_ratio(
    cell: LayoutCell,
    pdk: PDKProfile,
    group_name: str,
    kind: str,
    center_x: float,
    origin_y: float,
    fw_um: float,
    l_um: float,
    nf_per_unit: int,
    ratios: Dict[str, int],
    nets_by_member: Dict[str, Dict[str, str]],
    dummy_tie_net: str,
    pattern_matrix: Optional[List[List[str]]] = None,
    col_gap_um: float = 0.50,
    row_gap_um: float = 1.00,
    add_flanking_dummies: bool = True,
    double_sided_gate: bool = False,
    domain: str = "analog",
) -> Dict[str, Any]:
    """Place an arbitrary 1:N / N1:N2:... 2D common-centroid MOS array (e.g. 1:8 3x3 Bandgap/Reference or 1:2:4 mirror)."""
    mat = pattern_matrix if pattern_matrix is not None else _synthesize_ratio_matrix(ratios)
    nrows = len(mat)
    ncols_act = len(mat[0])
    full_rows = [(["D"] + list(row) + ["D"]) if add_flanking_dummies else list(row) for row in mat]
    ncols = len(full_rows[0])

    unit_w, unit_h = mos_unit_footprint(pdk, kind, fw_um, l_um, nf_per_unit, double_sided_gate=double_sided_gate)
    col_pitch = pdk.snap_up(unit_w + col_gap_um)
    row_pitch = pdk.snap_up(unit_h + row_gap_um)
    total_w = pdk.snap((ncols - 1) * col_pitch + unit_w)
    origin_x = pdk.snap(center_x - 0.5 * total_w)

    members_map: Dict[str, List[str]] = {k: [] for k in ratios.keys()}
    units_by_member: Dict[str, List[DeviceInstance]] = {k: [] for k in ratios.keys()}
    dummies: List[DeviceInstance] = []
    all_units: List[DeviceInstance] = []
    nets_dummy = {"S": dummy_tie_net, "D": dummy_tie_net, "G": dummy_tie_net, "B": dummy_tie_net}

    for r_idx, row in enumerate(full_rows):
        y = pdk.snap(origin_y + r_idx * row_pitch)
        gside = "top" if (r_idx % 2 == 0) else "bottom"
        for c_idx, tag in enumerate(row):
            x = pdk.snap(origin_x + c_idx * col_pitch)
            is_dum = (tag == "D")
            uname = f"{group_name}_{tag}_r{r_idx}c{c_idx}"
            inst = add_mos_unit(
                cell=cell,
                pdk=pdk,
                name=uname,
                kind=kind,
                x0=x,
                y0=y,
                fw_um=fw_um,
                l_um=l_um,
                nf=nf_per_unit,
                nets=nets_dummy if is_dum else nets_by_member[tag],
                is_dummy=is_dum,
                add_nwell=False,
                domain=domain,
                group=group_name,
                member="" if is_dum else tag,
                orientation="R0",
                gate_side=gside,
                double_sided_gate=double_sided_gate,
                device_role="TRUE_DUMMY" if is_dum else "ACTIVE",
            )
            all_units.append(inst)
            if is_dum:
                dummies.append(inst)
            else:
                members_map.setdefault(tag, []).append(uname)
                units_by_member.setdefault(tag, []).append(inst)

    bb = BBox(
        min(u.x0 for u in all_units),
        min(u.y0 for u in all_units),
        max(u.x1 for u in all_units),
        max(u.y1 for u in all_units),
    )

    well_bbox: Optional[List[float]] = None
    if kind == "pmos":
        nw_enc = float(pdk.devices["pmos"].get("nw_enc_um", 0.43)) + 0.15
        wb = bb.expand(nw_enc)
        wb = BBox(pdk.snap(wb.x0), pdk.snap(wb.y0), pdk.snap(wb.x1), pdk.snap(wb.y1))
        well_net = next(iter(nets_by_member.values())).get("B", "VDD")
        cell.add_rect("NW", wb.x0, wb.y0, wb.x1, wb.y1, net=well_net, role="device")
        well_bbox = wb.to_list()

    mg = MatchingGroup(
        name=group_name,
        pattern=f"RATIO_2D_{nrows}x{ncols_act}",
        members=members_map,
        dummies=[d.name for d in dummies],
        require_same_orientation=True,
        require_wpe_symmetry=(kind == "pmos"),
        well_bbox=well_bbox,
    )
    cell.matching_groups.append(mg)
    return {
        "bbox": bb,
        "well_bbox": well_bbox,
        "units_by_member": units_by_member,
        "dummies": dummies,
        "all_units": all_units,
        "matching_group": mg,
    }


def place_binary_cap_array(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    x0: float,
    y0: float,
    unit_w_um: float,
    unit_h_um: float,
    bit_weights: List[int],
    plus_net: str,
    minus_net: str,
    fixed_edge_units: int = 0,
    add_outer_dummies: bool = True,
    pitch_gap_um: float = 0.60,
    add_fill_keepout: bool = True,
    spine_side: str = "left",
    bit_top_nets: Optional[Sequence[str]] = None,
    bit_bot_nets: Optional[Sequence[str]] = None,
) -> Dict[str, Any]:
    """Place a binary-weighted programmable MIM cap array with strict active-capacitance conservation.

    - Active working units ALWAYS equal `sum(bit_weights)` (never silently inflated to fill a rectangle!).
    - Explicit `fixed_edge_units` are added ONLY when requested by the caller.
    - Any remaining rectangular grid slots are padded STRICTLY with shorted `TRUE_DUMMY` cells (`is_dummy=True`).
    - Optional `bit_top_nets` / `bit_bot_nets` map each binary bit to independent control/switch nets.
    """
    if bit_top_nets is not None and len(bit_top_nets) != len(bit_weights):
        raise ValueError(f"{name}: bit_top_nets length {len(bit_top_nets)} != bit_weights length {len(bit_weights)}")
    if bit_bot_nets is not None and len(bit_bot_nets) != len(bit_weights):
        raise ValueError(f"{name}: bit_bot_nets length {len(bit_bot_nets)} != bit_weights length {len(bit_weights)}")

    mspec = pdk.devices["mim_cap"]
    bot_lyr = mspec["bottom_metal"]
    top_lyr = mspec["top_metal"]
    cap_dens = float(mspec["cap_density_fF_um2"])
    margin = float(mspec.get("margin_um", 0.60))

    uw = pdk.snap_up(max(unit_w_um, pdk.min_width("MIM") + 2.0 * margin))
    uh = pdk.snap_up(max(unit_h_um, pdk.min_width("MIM") + 2.0 * margin))
    w_bot_tie = pdk.snap_up(max(pdk.min_width(bot_lyr) * 1.5, 0.50))
    w_top_tie = pdk.snap_up(max(pdk.min_width(top_lyr), 0.60))
    sp_bot = pdk.layer_spacing(bot_lyr, uw, w_bot_tie)
    sp_top = pdk.layer_spacing(top_lyr, uw, w_top_tie)
    min_corridor_gap = 0.60
    if bit_top_nets is not None or bit_bot_nets is not None:
        # Reserve DRC-clean inter-row corridor for planar row-wrap Z-jogs (zero crossings, zero wide-metal spacing errors!)
        min_corridor_gap = pdk.snap_up(max(w_bot_tie + 2.0 * sp_bot + 0.12, w_top_tie + 2.0 * sp_top + 0.12))
    gap = pdk.snap_up(max(pitch_gap_um, sp_bot, sp_top, min_corridor_gap))

    entries: List[Tuple[str, str, bool, str, str]] = []
    for b_idx, wt in enumerate(bit_weights):
        b_top = bit_top_nets[b_idx] if bit_top_nets is not None else plus_net
        b_bot = bit_bot_nets[b_idx] if bit_bot_nets is not None else minus_net
        for k in range(wt):
            entries.append((f"B{b_idx}_{k}", "ACTIVE", False, b_top, b_bot))
    for fk in range(fixed_edge_units):
        entries.append((f"FIX_{fk}", "FIXED_UNIT_EDGE", False, plus_net, minus_net))

    n_core = len(entries)
    ncols = max(2, int(math.ceil(math.sqrt(n_core))))
    nrows = int(math.ceil(n_core / ncols))
    pad_idx = 0
    # Strict circuit conservation: rectangular padding MUST use shorted TRUE_DUMMY cells (NEVER active caps!)
    while len(entries) < nrows * ncols:
        entries.append((f"DUM_PAD_{pad_idx}", "TRUE_DUMMY", True, minus_net, minus_net))
        pad_idx += 1

    grid_rows: List[List[Tuple[str, str, bool, str, str]]] = []
    if add_outer_dummies:
        grid_rows.append([(f"DUM_BOT_{c}", "TRUE_DUMMY", True, minus_net, minus_net) for c in range(ncols)])
    for r in range(nrows):
        grid_rows.append(entries[r * ncols : (r + 1) * ncols])
    if add_outer_dummies:
        grid_rows.append([(f"DUM_TOP_{c}", "TRUE_DUMMY", True, minus_net, minus_net) for c in range(ncols)])

    total_rows = len(grid_rows)
    pitch_x = pdk.snap_up(uw + gap)
    pitch_y = pdk.snap_up(uh + gap)

    units: List[DeviceInstance] = []
    active_units: List[DeviceInstance] = []
    fixed_units: List[DeviceInstance] = []
    dummy_units: List[DeviceInstance] = []
    units_by_bit: Dict[str, List[DeviceInstance]] = {}
    total_active_fF = 0.0
    total_fixed_fF = 0.0

    for ry, row in enumerate(grid_rows):
        py0 = pdk.snap(y0 + ry * pitch_y)
        py1 = pdk.snap(py0 + uh)
        for cx_i, (tag, role, is_dum, t_net, b_net) in enumerate(row):
            px0 = pdk.snap(x0 + cx_i * pitch_x)
            px1 = pdk.snap(px0 + uw)
            mx0, my0 = pdk.snap(px0 + margin), pdk.snap(py0 + margin)
            mx1, my1 = pdk.snap(px1 - margin), pdk.snap(py1 - margin)
            cell.add_rect(bot_lyr, px0, py0, px1, py1, net=b_net, role="mim")
            cell.add_rect("MIM", mx0, my0, mx1, my1, net=t_net, role="mim")
            cell.add_rect(top_lyr, mx0, my0, mx1, my1, net=t_net, role="mim")
            cap_fF = (mx1 - mx0) * (my1 - my0) * cap_dens
            inst = DeviceInstance(
                name=f"{name}_{tag}",
                kind="mim_cap",
                x0=px0,
                y0=py0,
                x1=px1,
                y1=py1,
                is_dummy=is_dum,
                domain="analog",
                group=name,
                member=tag.split("_")[0],
                device_role=role,
                params={"w_um": round(mx1 - mx0, 4), "l_um": round(my1 - my0, 4), "cap_fF": round(cap_fF, 2)},
                terminals={"BOT": [px0, py0, px1, py1], "TOP": [mx0, my0, mx1, my1]},
                nets={"BOT": b_net, "TOP": t_net},
            )
            cell.devices.append(inst)
            units.append(inst)
            if is_dum:
                dummy_units.append(inst)
            elif role == "FIXED_UNIT_EDGE":
                fixed_units.append(inst)
                total_fixed_fF += cap_fF
            else:
                active_units.append(inst)
                units_by_bit.setdefault(tag.split("_")[0], []).append(inst)
                total_active_fF += cap_fF

    assert len(active_units) == sum(bit_weights), (
        f"{name}: active unit conservation violated ({len(active_units)} != {sum(bit_weights)})"
    )
    assert len(fixed_units) == fixed_edge_units, (
        f"{name}: fixed_edge_units conservation violated ({len(fixed_units)} != {fixed_edge_units})"
    )

    arr_x0 = min(u.x0 for u in units)
    arr_y0 = min(u.y0 for u in units)
    arr_x1 = max(u.x1 for u in units)
    arr_y1 = max(u.y1 for u in units)

    core_start = 1 if add_outer_dummies else 0
    core_end = total_rows - 1 if add_outer_dummies else total_rows

    def _connect_row_boundary_wraps(lyr: str, term_key: str, w_tie: float, plate_margin: float, skip_dummies: bool) -> None:
        """Planar row-major inter-row connector: guarantees EVERY multi-row bit forms 1 single physical island (0 opens, 0 shorts)."""
        for ry in range(core_start, core_end - 1):
            row_lo = units[ry * ncols : (ry + 1) * ncols]
            row_hi = units[(ry + 1) * ncols : (ry + 2) * ncols]
            nets_lo = {u.nets[term_key] for u in row_lo if not (skip_dummies and u.is_dummy)}
            nets_hi = {u.nets[term_key] for u in row_hi if not (skip_dummies and u.is_dummy)}
            shared_nets = sorted(nets_lo & nets_hi)
            for snet in shared_nets:
                if skip_dummies and snet == minus_net:
                    continue
                # Prefer direct vertical bridge on any column shared by snet in both adjacent rows
                pref_cols = [ncols - 1, 0] if spine_side == "right" else [0, ncols - 1]
                pref_cols += [c for c in range(ncols) if c not in pref_cols]
                direct_c = next(
                    (
                        c
                        for c in pref_cols
                        if row_lo[c].nets[term_key] == snet
                        and row_hi[c].nets[term_key] == snet
                        and not (skip_dummies and (row_lo[c].is_dummy or row_hi[c].is_dummy))
                    ),
                    None,
                )
                if direct_c is not None:
                    u_lo, u_hi = row_lo[direct_c], row_hi[direct_c]
                    cx = pdk.snap(u_lo.cx)
                    cell.add_rect(
                        lyr,
                        pdk.snap(cx - 0.5 * w_tie),
                        pdk.snap(u_lo.y1 - plate_margin - 0.10),
                        pdk.snap(cx + 0.5 * w_tie),
                        pdk.snap(u_hi.y0 + plate_margin + 0.10),
                        net=snet,
                        role="mim_route",
                    )
                else:
                    # Row-major wrap: rightmost matching unit in row_lo -> clear inter-row corridor -> leftmost matching unit in row_hi!
                    u_lo = next(u for u in reversed(row_lo) if u.nets[term_key] == snet and not (skip_dummies and u.is_dummy))
                    u_hi = next(u for u in row_hi if u.nets[term_key] == snet and not (skip_dummies and u.is_dummy))
                    y_mid = pdk.snap(0.5 * (u_lo.y1 + u_hi.y0))
                    cx_lo, cx_hi = pdk.snap(u_lo.cx), pdk.snap(u_hi.cx)
                    x_min, x_max = min(cx_lo, cx_hi), max(cx_lo, cx_hi)
                    cell.add_rect(
                        lyr,
                        pdk.snap(cx_lo - 0.5 * w_tie),
                        pdk.snap(u_lo.y1 - plate_margin - 0.10),
                        pdk.snap(cx_lo + 0.5 * w_tie),
                        pdk.snap(y_mid + 0.5 * w_tie),
                        net=snet,
                        role="mim_route",
                    )
                    cell.add_rect(
                        lyr,
                        pdk.snap(x_min - 0.5 * w_tie),
                        pdk.snap(y_mid - 0.5 * w_tie),
                        pdk.snap(x_max + 0.5 * w_tie),
                        pdk.snap(y_mid + 0.5 * w_tie),
                        net=snet,
                        role="mim_route",
                    )
                    cell.add_rect(
                        lyr,
                        pdk.snap(cx_hi - 0.5 * w_tie),
                        pdk.snap(y_mid - 0.5 * w_tie),
                        pdk.snap(cx_hi + 0.5 * w_tie),
                        pdk.snap(u_hi.y0 + plate_margin + 0.10),
                        net=snet,
                        role="mim_route",
                    )

    # Connect bottom plates: full common rail when shared, or contiguous intra-row + planar inter-row + outer dummy return bus!
    if bit_bot_nets is None:
        for ry in range(total_rows):
            row_u = units[ry * ncols : (ry + 1) * ncols]
            cell.add_rect(bot_lyr, row_u[0].x0, row_u[0].y0, row_u[-1].x1, pdk.snap(row_u[0].y0 + w_bot_tie), net=minus_net, role="mim_route")
        if spine_side == "right":
            cell.add_rect(bot_lyr, pdk.snap(arr_x1 - w_bot_tie), arr_y0, arr_x1, arr_y1, net=minus_net, role="mim_route")
        else:
            cell.add_rect(bot_lyr, arr_x0, arr_y0, pdk.snap(arr_x0 + w_bot_tie), arr_y1, net=minus_net, role="mim_route")
    else:
        for ry in range(total_rows):
            row_u = units[ry * ncols : (ry + 1) * ncols]
            c_idx = 0
            while c_idx < ncols:
                bnet = row_u[c_idx].nets["BOT"]
                end_idx = c_idx
                while end_idx + 1 < ncols and row_u[end_idx + 1].nets["BOT"] == bnet:
                    end_idx += 1
                if end_idx > c_idx:
                    cell.add_rect(bot_lyr, row_u[c_idx].x0, row_u[c_idx].y0, row_u[end_idx].x1, pdk.snap(row_u[c_idx].y0 + w_bot_tie), net=bnet, role="mim_route")
                c_idx = end_idx + 1
        _connect_row_boundary_wraps(bot_lyr, "BOT", w_bot_tie, 0.0, skip_dummies=False)
        # Tie EVERY row whose rightmost unit carries minus_net on BOT (covers DUM_BOT, DUM_TOP, DUM_PAD, AND active FIX_* edge units!)
        minus_rows = sorted({ry for ry in range(total_rows) if units[ry * ncols + ncols - 1].nets["BOT"] == minus_net})
        if len(minus_rows) >= 2:
            x_ret = pdk.snap_up(arr_x1 + sp_bot + 0.15)
            y_ret0 = units[minus_rows[0] * ncols + ncols - 1].y0
            y_ret1 = pdk.snap(units[minus_rows[-1] * ncols + ncols - 1].y0 + w_bot_tie)
            cell.add_rect(bot_lyr, x_ret, y_ret0, pdk.snap(x_ret + w_bot_tie), y_ret1, net=minus_net, role="mim_route")
            for ry in minus_rows:
                ru = units[ry * ncols + ncols - 1]
                cell.add_rect(bot_lyr, pdk.snap(ru.x1 - 0.10), ru.y0, pdk.snap(x_ret + w_bot_tie), pdk.snap(ru.y0 + w_bot_tie), net=minus_net, role="mim_route")
            arr_x1 = max(arr_x1, pdk.snap(x_ret + w_bot_tie))

    # Connect top plates ONLY across contiguous non-dummy units sharing the SAME top net + planar inter-row wrap bridges!
    for ry in range(core_start, core_end):
        row_u = units[ry * ncols : (ry + 1) * ncols]
        cy = pdk.snap(0.5 * (row_u[0].y0 + row_u[0].y1))
        c_idx = 0
        while c_idx < ncols:
            if row_u[c_idx].is_dummy:
                c_idx += 1
                continue
            tnet = row_u[c_idx].nets["TOP"]
            end_idx = c_idx
            while end_idx + 1 < ncols and (not row_u[end_idx + 1].is_dummy) and row_u[end_idx + 1].nets["TOP"] == tnet:
                end_idx += 1
            if end_idx > c_idx:
                cell.add_rect(
                    top_lyr,
                    pdk.snap(row_u[c_idx].x0 + margin),
                    pdk.snap(cy - 0.5 * w_top_tie),
                    pdk.snap(row_u[end_idx].x1 - margin),
                    pdk.snap(cy + 0.5 * w_top_tie),
                    net=tnet,
                    role="mim_route",
                )
            c_idx = end_idx + 1
    _connect_row_boundary_wraps(top_lyr, "TOP", w_top_tie, margin, skip_dummies=True)

    via_bt = "V5" if (bot_lyr == "M5" and top_lyr == "M6") else ("V4" if bot_lyr == "M4" else "V3")
    for du in dummy_units:
        add_via_array(cell, pdk, via_bt, pdk.snap(du.cx), pdk.snap(du.cy), rows=2, cols=2, net=minus_net, role="mim_route")

    bb = BBox(arr_x0, arr_y0, arr_x1, arr_y1)
    if add_fill_keepout:
        blk_layers = [l for l in ("M1B", "M2B", "M3B", "M4B", "M5B", "M6B") if l in pdk.layers] or ["M1", "M2", "M3", "M4", "M5"]
        cell.fill_keepouts.append(
            FillKeepout(
                name=f"{name}_FILL_KEEPOUT",
                x0=pdk.snap(bb.x0 - 0.30),
                y0=pdk.snap(bb.y0 - 0.30),
                x1=pdk.snap(bb.x1 + 0.30),
                y1=pdk.snap(bb.y1 + 0.30),
                layers=blk_layers,
            )
        )

    first_act = active_units[0] if active_units else units[core_start * ncols]
    right_act = next((u for u in reversed(units[core_start * ncols : core_start * ncols + ncols]) if not u.is_dummy), first_act)
    return {
        "bbox": bb,
        "units": units,
        "active_units": active_units,
        "units_by_bit": units_by_bit,
        "fixed_edge_units": fixed_units,
        "dummy_units": dummy_units,
        "total_active_fF": round(total_active_fF, 2),
        "total_fixed_fF": round(total_fixed_fF, 2),
        "bottom_metal": bot_lyr,
        "top_metal": top_lyr,
        "plus_tap": (pdk.snap(first_act.cx), pdk.snap(first_act.cy)),
        "plus_tap_left": (pdk.snap(first_act.cx), pdk.snap(first_act.cy)),
        "plus_tap_right": (pdk.snap(right_act.cx), pdk.snap(right_act.cy)),
        "minus_tap": (pdk.snap(arr_x0 + 0.5 * w_bot_tie), pdk.snap(arr_y0 + 0.5 * w_bot_tie)),
        "minus_tap_right": (pdk.snap(arr_x1 - 0.5 * w_bot_tie), pdk.snap(arr_y0 + 0.5 * w_bot_tie)),
    }


def place_ldo_power_fet(
    cell: LayoutCell,
    pdk: PDKProfile,
    name: str,
    x0: float,
    y0: float,
    fw_um: float,
    l_um: float,
    nf_per_tile: int = 8,
    rows: int = 2,
    cols: int = 2,
    kind: str = "pmos",
    vin_net: str = "VIN",
    vout_net: str = "VOUT",
    gate_net: str = "VG_PASS",
    kelvin_net: str = "VOUT_SENSE",
    power_mW: float = 15.0,
    i_load_mA: float = 20.0,
    top_power_layer: str = "M5",
    row_gap_um: float = 1.40,
    col_gap_um: float = 0.80,
) -> Dict[str, Any]:
    """Place a multi-tile high-current LDO power-FET array with wide top-metal power via arrays,
    dedicated zero-current Kelvin sense tap, and automatic ThermalSource registration."""
    unit_w, unit_h = mos_unit_footprint(pdk, kind, fw_um, l_um, nf_per_tile, double_sided_gate=True)
    col_pitch = pdk.snap_up(unit_w + col_gap_um)
    row_pitch = pdk.snap_up(unit_h + row_gap_um)

    tiles: List[DeviceInstance] = []
    bulk_net = vin_net if kind == "pmos" else vout_net
    for r in range(rows):
        ty = pdk.snap(y0 + r * row_pitch)
        for c in range(cols):
            tx = pdk.snap(x0 + c * col_pitch)
            inst = add_mos_unit(
                cell=cell,
                pdk=pdk,
                name=f"{name}_T{r}_{c}",
                kind=kind,
                x0=tx,
                y0=ty,
                fw_um=fw_um,
                l_um=l_um,
                nf=nf_per_tile,
                nets={"S": vin_net, "D": vout_net, "G": gate_net, "B": bulk_net},
                add_nwell=False,
                domain="power",
                group=name,
                member="PASS",
                orientation="R0",
                double_sided_gate=True,
                device_role="ACTIVE",
            )
            tiles.append(inst)

    bb = BBox(min(t.x0 for t in tiles), min(t.y0 for t in tiles), max(t.x1 for t in tiles), max(t.y1 for t in tiles))
    if kind == "pmos":
        nw_enc = float(pdk.devices["pmos"].get("nw_enc_um", 0.43)) + 0.20
        wb = bb.expand(nw_enc)
        cell.add_rect("NW", pdk.snap(wb.x0), pdk.snap(wb.y0), pdk.snap(wb.x1), pdk.snap(wb.y1), net=vin_net, role="device")

    # Wide top-metal power distribution bars + multi-cut via slabs sized for i_load_mA
    use_top = top_power_layer if top_power_layer in pdk.layers else "M5"
    j_max_top = float(pdk.layer(use_top).get("j_max_mA_um", 1.0))
    bar_w = pdk.snap_up(max(pdk.min_width(use_top) * 2.0, min(6.0, i_load_mA / max(j_max_top, 0.5) * 0.5 + 1.2)))
    per_tile_i = max(1.0, i_load_mA / max(len(tiles), 1))
    min_cuts = max(4, int(math.ceil(per_tile_i / 0.30)))
    for r in range(rows):
        row_tiles = tiles[r * cols : (r + 1) * cols]
        sy = pdk.snap(0.5 * (row_tiles[0].terminals["S"][1] + row_tiles[0].terminals["S"][3]))
        dy = pdk.snap(0.5 * (row_tiles[0].terminals["D"][1] + row_tiles[0].terminals["D"][3]))
        cell.add_rect(use_top, bb.x0, pdk.snap(sy - 0.5 * bar_w), bb.x1, pdk.snap(sy + 0.5 * bar_w), net=vin_net, role="power")
        cell.add_rect(use_top, bb.x0, pdk.snap(dy - 0.5 * bar_w), bb.x1, pdk.snap(dy + 0.5 * bar_w), net=vout_net, role="power")
        for t in row_tiles:
            sx_c = pdk.snap(0.5 * (t.terminals["S"][0] + t.terminals["S"][2]))
            dx_c = pdk.snap(0.5 * (t.terminals["D"][0] + t.terminals["D"][2]))
            add_via_stack(cell, pdk, "M1", use_top, sx_c, sy, net=vin_net, role="power", min_cuts=min_cuts, i_rms_mA=per_tile_i)
            add_via_stack(cell, pdk, "M1", use_top, dx_c, dy, net=vout_net, role="power", min_cuts=min_cuts, i_rms_mA=per_tile_i)

    # Dedicated zero-current Kelvin sense tap at load-side center-right edge (avoids high-current IR drop!)
    kelvin_x = pdk.snap(bb.x1 + 0.60)
    kelvin_y = pdk.snap(bb.cy)
    kw = pdk.snap_up(max(pdk.min_width("M3") * 1.5, 0.44))
    cell.add_rect("M3", pdk.snap(bb.x1 - 0.30), pdk.snap(kelvin_y - 0.5 * kw), pdk.snap(kelvin_x + 0.5 * kw), pdk.snap(kelvin_y + 0.5 * kw), net=kelvin_net, role="route")

    # Automatically register as ThermalSource so Gate 4 checks thermal-axis symmetry of Error-Amp & Bandgap!
    ts = ThermalSource(name=name, x0=bb.x0, y0=bb.y0, x1=bb.x1, y1=bb.y1, power_mW=power_mW)
    cell.thermal_sources.append(ts)
    cell.macros.append(MacroBox(name=name, x0=bb.x0, y0=bb.y0, x1=bb.x1, y1=bb.y1, domain="power"))
    return {
        "bbox": bb,
        "tiles": tiles,
        "thermal_source": ts,
        "kelvin_tap": (kelvin_x, kelvin_y),
        "power_layer": use_top,
    }


def place_r2r_ladder(
    cell: LayoutCell,
    pdk: PDKProfile,
    group_name: str,
    x0: float,
    y0: float,
    n_bits: int,
    unit_w_um: float,
    unit_l_um: float,
    node_prefix: str = "TAP",
    vref_net: str = "VREF",
    vss_net: str = "AVSS",
    dummy_tie_net: str = "AVSS",
    dummies_per_side: int = 2,
    add_fill_keepout: bool = True,
    domain: str = "analog",
) -> Dict[str, Any]:
    """Place a uniform unit-quantized, 100% single-orientation precision R-2R resistor ladder.

    Every 2R branch is realized as TWO identical series R unit bars in the exact same orientation
    with flanking tied dummies (>= 12.5% dummy ratio) — eliminating mixed-size / mixed-axis area
    explosion and etch/stress ratio mismatch.
    """
    if n_bits < 1:
        raise ValueError("place_r2r_ladder requires n_bits >= 1")
    rspec = pdk.devices["resistor"]
    seg_pitch = pdk.snap_up(unit_w_um + float(rspec.get("seg_pitch_extra_um", 0.50)))
    head_ext = pdk.snap_up(float(rspec.get("head_ext_um", 0.55)))
    total_h = pdk.snap(unit_l_um + 2.0 * head_ext)

    # Sequence of uniform R unit bars: [D..D, R_term, (2R_a, 2R_b, R_ser) x n_bits, D..D]
    # Total active unit bars = 3*n_bits + 1 (every R and 2R uses identical w/l/orientation!)
    bar_specs: List[Tuple[str, bool, str, str]] = []
    for k in range(dummies_per_side):
        bar_specs.append((f"DUM_L{k}", True, dummy_tie_net, dummy_tie_net))
    bar_specs.append(("TERM_R", False, vss_net, f"{node_prefix}_0"))
    for b in range(n_bits):
        cur_node = f"{node_prefix}_{b}"
        nxt_node = vref_net if b == n_bits - 1 else f"{node_prefix}_{b + 1}"
        mid_2r = f"{group_name}_2R_MID_{b}"
        sw_node = f"{group_name}_SW_{b}"
        bar_specs.append((f"B{b}_2R_A", False, sw_node, mid_2r))
        bar_specs.append((f"B{b}_2R_B", False, mid_2r, cur_node))
        bar_specs.append((f"B{b}_R",    False, cur_node, nxt_node))
    for k in range(dummies_per_side):
        bar_specs.append((f"DUM_R{k}", True, dummy_tie_net, dummy_tie_net))

    active_insts: List[DeviceInstance] = []
    dummy_insts: List[DeviceInstance] = []
    has_li1 = _pdk_has_distinct_li1(pdk)
    mw_m1 = pdk.min_width("M1")
    contact_pad_h = pdk.snap_up(max(head_ext * 0.80, mw_m1 + 0.16))

    for idx, (tag, is_dum, n_bot, n_top) in enumerate(bar_specs):
        rx0 = pdk.snap(x0 + idx * seg_pitch)
        rx1 = pdk.snap(rx0 + unit_w_um)
        ry0 = pdk.snap(y0)
        ry1 = pdk.snap(y0 + total_h)
        cx = pdk.snap(0.5 * (rx0 + rx1))
        cell.add_rect("POLY", rx0, ry0, rx1, ry1, net=n_bot if is_dum else "", role="device")
        cell.add_rect("RESID", rx0, pdk.snap(ry0 + head_ext), rx1, pdk.snap(ry1 - head_ext), net="", role="device")

        for hy, n_end in ((pdk.snap(ry0 + 0.5 * contact_pad_h), n_bot), (pdk.snap(ry1 - 0.5 * contact_pad_h), n_top)):
            add_via_array(cell, pdk, "LICON", cx, hy, rows=1, cols=2, net=n_end, role="device", add_metal_pads=False)
            if has_li1:
                cell.add_rect("LI1", rx0, pdk.snap(hy - 0.5 * contact_pad_h), rx1, pdk.snap(hy + 0.5 * contact_pad_h), net=n_end, role="device")
                add_via_array(cell, pdk, "MCON", cx, hy, rows=1, cols=2, net=n_end, role="device", add_metal_pads=False)
            cell.add_rect("M1", rx0, pdk.snap(hy - 0.5 * contact_pad_h), rx1, pdk.snap(hy + 0.5 * contact_pad_h), net=n_end, role="device")

        inst = DeviceInstance(
            name=f"{group_name}_{tag}",
            kind="dummy_res" if is_dum else "resistor",
            x0=rx0,
            y0=ry0,
            x1=rx1,
            y1=ry1,
            is_dummy=is_dum,
            domain=domain,
            group=group_name,
            member="DUMMY" if is_dum else ("SER" if tag.endswith("_R") else "SHUNT"),
            orientation="R0",
            device_role="TRUE_DUMMY" if is_dum else "ACTIVE",
            params={"w_um": unit_w_um, "seg_l_um": unit_l_um},
            terminals={
                "MINUS": [rx0, ry0, rx1, pdk.snap(ry0 + head_ext)],
                "PLUS": [rx0, pdk.snap(ry1 - head_ext), rx1, ry1],
            },
            nets={"MINUS": n_bot, "PLUS": n_top},
        )
        cell.devices.append(inst)
        if is_dum:
            dummy_insts.append(inst)
        else:
            active_insts.append(inst)

    all_bars = active_insts + dummy_insts
    bb = BBox(min(i.x0 for i in all_bars), min(i.y0 for i in all_bars), max(i.x1 for i in all_bars), max(i.y1 for i in all_bars))

    # Symmetric palindromic EVEN/ODD group partition + explicit dummy coverage
    n_act = len(active_insts)
    grp_a = [inst.name for idx, inst in enumerate(active_insts) if min(idx, n_act - 1 - idx) % 2 == 0]
    grp_b = [inst.name for idx, inst in enumerate(active_insts) if min(idx, n_act - 1 - idx) % 2 == 1]
    mg = MatchingGroup(
        name=group_name,
        pattern=f"R2R_UNIFORM_1D_{n_bits}B",
        members={"A": grp_a, "B": grp_b},
        dummies=[d.name for d in dummy_insts],
        require_same_orientation=True,
        require_wpe_symmetry=False,
    )
    cell.matching_groups.append(mg)
    if add_fill_keepout:
        blk_layers = [l for l in ("M1B", "M2B", "M3B", "M4B", "M5B", "M6B") if l in pdk.layers] or ["M1", "M2", "M3", "M4", "M5"]
        cell.fill_keepouts.append(
            FillKeepout(name=f"{group_name}_FILL_KEEPOUT", x0=pdk.snap(bb.x0 - 0.30), y0=pdk.snap(bb.y0 - 0.30), x1=pdk.snap(bb.x1 + 0.30), y1=pdk.snap(bb.y1 + 0.30), layers=blk_layers)
        )
    cell.macros.append(MacroBox(name=group_name, x0=bb.x0, y0=bb.y0, x1=bb.x1, y1=bb.y1, domain=domain))
    return {
        "bbox": bb,
        "active": active_insts,
        "dummies": dummy_insts,
        "matching_group": mg,
        "dummy_ratio_pct": round(100.0 * len(dummy_insts) / max(len(all_bars), 1), 1),
    }


def add_well_tap_strip(
    cell: LayoutCell,
    pdk: PDKProfile,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    net: str,
    kind: str = "NW",  # "NW" (N+ well tap inside NW) | "PSUB" (P+ substrate tap outside NW)
    role: str = "guard",
) -> BBox:
    """Place a DRC-clean contacted N+ well tap or P+ substrate tap strip (TAP + implant + M1 + LICON)."""
    x0, y0, x1, y1 = pdk.snap(min(x0, x1)), pdk.snap(min(y0, y1)), pdk.snap(max(x0, x1)), pdk.snap(max(y0, y1))
    has_li1 = _pdk_has_distinct_li1(pdk)
    imp_lyr = "NSDM" if kind.upper() == "NW" else "PSDM"
    imp_enc = 0.12 if has_li1 else 0.18

    cell.add_rect("TAP", x0, y0, x1, y1, net=net, role=role)
    cell.add_rect(
        imp_lyr,
        pdk.snap(x0 - imp_enc),
        pdk.snap(y0 - imp_enc),
        pdk.snap(x1 + imp_enc),
        pdk.snap(y1 + imp_enc),
        net=net,
        role=role,
    )
    if has_li1:
        cell.add_rect("LI1", x0, y0, x1, y1, net=net, role=role)
    cell.add_rect("M1", x0, y0, x1, y1, net=net, role=role)

    v_licon = pdk.via("LICON")
    licon_pitch = float(v_licon["cut_size_um"]) + float(v_licon["cut_spacing_um"])
    licon_sp = float(v_licon["cut_spacing_um"])
    if has_li1:
        v_mcon = pdk.via("MCON")
        eff_pitch = max(licon_pitch, float(v_mcon["cut_size_um"]) + float(v_mcon["cut_spacing_um"]))
        eff_sp = max(licon_sp, float(v_mcon["cut_spacing_um"]))
        eff_enc = max(
            float(v_licon.get("enclosure_bottom_um", 0.08)),
            float(v_licon.get("enclosure_top_um", 0.08)),
            float(v_mcon.get("enclosure_bottom_um", 0.08)),
            float(v_mcon.get("enclosure_top_um", 0.08)),
        )
    else:
        eff_pitch = licon_pitch
        eff_sp = licon_sp
        eff_enc = max(float(v_licon.get("enclosure_bottom_um", 0.08)), float(v_licon.get("enclosure_top_um", 0.08)))
    margin = max(0.14, eff_enc + 0.05)
    w, h = x1 - x0, y1 - y0
    fp_12 = pdk.via_footprint("LICON", 1, 2)
    fp_21 = pdk.via_footprint("LICON", 2, 1)
    if w >= h:
        cols = max(2, int((max(0.20, w - 2.0 * margin) + eff_sp) / eff_pitch))
        rows = 2 if (h >= max(fp_21[1], fp_21[3]) + 0.02) else 1
    else:
        rows = max(2, int((max(0.20, h - 2.0 * margin) + eff_sp) / eff_pitch))
        cols = 2 if (w >= max(fp_12[0], fp_12[2]) + 0.02) else 1
    cx, cy = pdk.snap(0.5 * (x0 + x1)), pdk.snap(0.5 * (y0 + y1))
    add_via_array(cell, pdk, "LICON", cx, cy, rows=rows, cols=cols, net=net, role=role, add_metal_pads=False)
    if has_li1:
        add_via_array(cell, pdk, "MCON", cx, cy, rows=rows, cols=cols, net=net, role=role, add_metal_pads=False)
    return BBox(x0, y0, x1, y1)


def place_abutted_mos_strip(
    cell: LayoutCell,
    pdk: PDKProfile,
    group_name: str,
    kind: str,
    specs: Sequence[Dict[str, Any]],
    center_x: float,
    y0: float,
    fw_um: float,
    l_um: float,
    nf_per_unit: int = 2,
    gate_side: str = "top",
    double_sided_gate: bool = False,
    allow_uncontacted_cascode: bool = False,
    external_connected_nets: Optional[Sequence[str]] = None,
    allow_dummy_signal_share: bool = False,
    break_gap_um: Optional[float] = None,
    add_nwell: bool = False,
    add_nwell_tap: bool = False,
    well_tap_net: str = "",
    domain: str = "analog",
    orientation: str = "R0",
    external_source_bus: bool = False,
) -> Dict[str, Any]:
    """Place a dense, DRC-clean horizontal strip of MOS units with automatic Cross-Instance S/D Sharing.

    Each item in `specs` is a dict:
      {
        "name": str,
        "member": str (optional),
        "is_dummy": bool (optional, default False),
        "device_role": str (optional, "ACTIVE" | "TRUE_DUMMY" | "GATE_OFF_DUMMY"),
        "nets": {"S": ..., "D": ..., "G": ..., "B": ...},
        "switch_sd": bool (optional, default False; False => S-G-D-G-S, True => D-G-S-G-D),
        "params": dict (optional; model/device_flavor/voltage_class/asymmetric_sd checked before sharing),
      }

    Physics & abutment safety rules:
    - Enforces pre-generation compatibility (identical bulk/well net, model/flavor/voltage class,
      symmetric S/D permission, PDK abutment support, and safe dummy-to-active rail sharing).
    - Adjacent compatible units whose touching outer S/D nets match share ONE continuous DIFF
      island and ONE shared S/D contact column (`left_abut=3` / `right_abut=3`).
    - Uncontacted cascode sharing (`abut=2`) is ONLY permitted when global fanout of that net
      across the entire cell, current strip, pins, and `external_connected_nets` is strictly 2
      (only the two abutting S/D terminals — zero gate taps or third-device connections!).
    - Incompatible or distinct-net adjacent units receive a DRC-clean STI Diffusion Break.
    """
    if kind not in ("nmos", "pmos"):
        raise ValueError(f"Unsupported MOS kind: {kind}")
    if not specs:
        raise ValueError("specs must be non-empty")

    dspec = pdk.devices[kind]
    sd = float(dspec["sd_width_um"])
    poly_ext = float(dspec["poly_ext_um"])
    imp_enc = float(dspec["imp_enc_um"])
    gate_bar_h = pdk.snap_up(max(0.38, pdk.min_width("POLY") + 0.24))
    has_li1 = _pdk_has_distinct_li1(pdk)
    pdk_allows_abut = bool(dspec.get("allow_sd_abutment", True)) and (not bool(dspec.get("asymmetric_sd", False)))

    sd_uncontacted = pdk.snap_up(max(pdk.layer_spacing("POLY") + 0.05, 0.30))
    sti_gap = pdk.snap_up(
        break_gap_um
        if break_gap_um is not None
        else max(pdk.layer_spacing("DIFF") + 0.14, pdk.layer_spacing("M1") + 0.24, 0.44)
    )

    def _edge_term(sw: bool, idx: int) -> str:
        is_even = (idx % 2 == 0)
        return ("D" if is_even else "S") if sw else ("S" if is_even else "D")

    _asym_tokens = ("ldmos", "hv", "dem", "edmos", "asym")

    def _spec_compat_key(s: Dict[str, Any]) -> Tuple[str, str, str, str, bool]:
        sp = s.get("params") or {}
        bulk = str(s["nets"].get("B", "VSS" if kind == "nmos" else "VDD"))
        model = str(s.get("model") or sp.get("model") or dspec.get("virtuoso_cell", kind)).lower()
        flavor = str(s.get("device_flavor") or sp.get("device_flavor") or "").lower()
        vclass = str(s.get("voltage_class") or sp.get("voltage_class") or "").lower()
        asym = bool(s.get("asymmetric_sd") or sp.get("asymmetric_sd") or any(tok in model or tok in flavor for tok in _asym_tokens))
        return (bulk, model, flavor, vclass, asym)

    # Build global net-to-terminal fanout map across existing cell devices + pins + ALL specs in this strip!
    port_set = set(cell.expected_ports) | {p.name for p in cell.pins}
    ext_net_set = set(external_connected_nets or ())
    pwr_set = set(cell.power_nets)
    global_net_terms: Dict[str, List[Tuple[str, str]]] = {}
    for d_ex in cell.devices:
        for tname, nname in d_ex.nets.items():
            if nname:
                global_net_terms.setdefault(nname, []).append((d_ex.name, tname))
    for s_it in specs:
        sname = str(s_it["name"])
        for tname, nname in s_it["nets"].items():
            if nname:
                global_net_terms.setdefault(nname, []).append((sname, tname))

    # 1. Determine abutment mode between consecutive units (i, i+1) with strict pre-gen compatibility!
    n_u = len(specs)
    abut_between: List[str] = []
    for i in range(n_u - 1):
        sL, sR = specs[i], specs[i + 1]
        bL, mL, fL, vL, asymL = _spec_compat_key(sL)
        bR, mR, fR, vR, asymR = _spec_compat_key(sR)
        compatible = (
            pdk_allows_abut
            and (not asymL) and (not asymR)
            and (bL == bR)
            and (mL == mR)
            and (fL == fR)
            and (vL == vR)
        )
        swL = bool(sL.get("switch_sd", False))
        swR = bool(sR.get("switch_sd", False))
        tL = _edge_term(swL, nf_per_unit)
        tR = _edge_term(swR, 0)
        nL = str(sL["nets"].get(tL, ""))
        nR = str(sR["nets"].get(tR, ""))
        dumL, dumR = bool(sL.get("is_dummy", False)), bool(sR.get("is_dummy", False))
        # Guard dummy-to-active sharing: only share on bulk/power rail unless caller explicitly overrides
        if compatible and (dumL != dumR) and (not allow_dummy_signal_share):
            if nL not in (bL, "AVDD", "AVSS", "VDD", "VSS", "GND", "AGND") and (nL not in pwr_set):
                compatible = False

        if compatible and nL and nL == nR:
            both_active = (not dumL) and (not dumR)
            # Check strict global fanout == 2 (ONLY (sL.name, tL) and (sR.name, tR); NO 3rd gate/SD/pin/ext!)
            owners = set(global_net_terms.get(nL, []))
            expected_pair = {(str(sL["name"]), tL), (str(sR["name"]), tR)}
            strict_internal_cascode = (
                allow_uncontacted_cascode
                and both_active
                and (tL != tR)
                and (nL not in port_set)
                and (nL not in ext_net_set)
                and (owners == expected_pair)
            )
            if strict_internal_cascode:
                abut_between.append("CASCODE_UNCONTACTED")
            else:
                abut_between.append("CONTACTED")
        else:
            abut_between.append("NONE")

    # 2. Compute relative X coordinates of every unit's first gate finger & continuous DIFF islands
    unit_gate0_rel: List[float] = []
    cur_x = 0.0
    for i in range(n_u):
        if i == 0:
            cur_x = sd  # left outer DIFF endcap = sd
        else:
            ab = abut_between[i - 1]
            if ab == "CONTACTED":
                cur_x = unit_gate0_rel[i - 1] + nf_per_unit * (l_um + sd)
            elif ab == "CASCODE_UNCONTACTED":
                cur_x = unit_gate0_rel[i - 1] + (nf_per_unit - 1) * (l_um + sd) + l_um + sd_uncontacted
            else:
                # End previous island (+sd), add STI gap, start new island (+sd)
                prev_diff_end = unit_gate0_rel[i - 1] + (nf_per_unit - 1) * (l_um + sd) + l_um + sd
                cur_x = prev_diff_end + sti_gap + sd
        unit_gate0_rel.append(pdk.snap(cur_x))

    last_diff_end_rel = pdk.snap(unit_gate0_rel[-1] + (nf_per_unit - 1) * (l_um + sd) + l_um + sd)
    shift_x = pdk.snap(center_x - 0.5 * last_diff_end_rel)

    # Vertical geometry (matches add_mos_unit exact convention)
    y0 = pdk.snap(y0)
    ext_both = (str(dspec.get("mos_sd_style", "internal")) == "external_both")
    bot_gate_bar_y0 = bot_gate_bar_y1 = None
    if ext_both and double_sided_gate:
        bot_gate_bar_y0 = pdk.snap(y0)
        bot_gate_bar_y1 = pdk.snap(y0 + 0.42)
        diff_y0 = pdk.snap(y0 + 1.03)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + 0.61)
        gate_bar_y1 = pdk.snap(diff_y1 + 1.03)
        total_y1 = pdk.snap(diff_y1 + 1.03)
    elif ext_both and gate_side == "top":
        diff_y0 = pdk.snap(y0 + 0.43)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + 0.61)
        gate_bar_y1 = pdk.snap(diff_y1 + 1.03)
        total_y1 = pdk.snap(diff_y1 + 1.03)
    elif ext_both:
        gate_bar_y0 = pdk.snap(y0)
        gate_bar_y1 = pdk.snap(y0 + 0.42)
        diff_y0 = pdk.snap(y0 + 1.03)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        total_y1 = pdk.snap(diff_y1 + 0.43)
    elif double_sided_gate:
        bot_gate_bar_y0 = pdk.snap(y0 + 0.08)
        bot_gate_bar_y1 = pdk.snap(bot_gate_bar_y0 + gate_bar_h)
        diff_y0 = pdk.snap(bot_gate_bar_y1 + poly_ext)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + poly_ext)
        gate_bar_y1 = pdk.snap(gate_bar_y0 + gate_bar_h)
        total_y1 = pdk.snap(gate_bar_y1 + 0.08)
    elif gate_side == "top":
        diff_y0 = pdk.snap(y0 + poly_ext + 0.08)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        gate_bar_y0 = pdk.snap(diff_y1 + poly_ext)
        gate_bar_y1 = pdk.snap(gate_bar_y0 + gate_bar_h)
        total_y1 = pdk.snap(gate_bar_y1 + 0.08)
    else:
        gate_bar_y0 = pdk.snap(y0 + 0.08)
        gate_bar_y1 = pdk.snap(gate_bar_y0 + gate_bar_h)
        diff_y0 = pdk.snap(gate_bar_y1 + poly_ext)
        diff_y1 = pdk.snap(diff_y0 + fw_um)
        total_y1 = pdk.snap(diff_y1 + poly_ext + 0.08)

    if double_sided_gate:
        poly_y0, poly_y1 = bot_gate_bar_y0, gate_bar_y1
    else:
        poly_y0 = pdk.snap(diff_y0 - poly_ext) if gate_side == "top" else gate_bar_y0
        poly_y1 = gate_bar_y1 if gate_side == "top" else pdk.snap(diff_y1 + poly_ext)

    # 3. Partition units into continuous DIFF islands and emit ONE merged DIFF rect per island + ONE continuous implant
    islands_idx: List[List[int]] = [[0]]
    for i in range(n_u - 1):
        if abut_between[i] == "NONE":
            islands_idx.append([i + 1])
        else:
            islands_idx[-1].append(i + 1)

    for isl in islands_idx:
        ix0 = pdk.snap(shift_x + unit_gate0_rel[isl[0]] - sd)
        ix1 = pdk.snap(shift_x + unit_gate0_rel[isl[-1]] + (nf_per_unit - 1) * (l_um + sd) + l_um + sd)
        isl_net = str(specs[isl[0]]["nets"].get("S", "VSS" if kind == "nmos" else "VDD"))
        cell.add_rect("DIFF", ix0, diff_y0, ix1, diff_y1, net=isl_net, role="device")

    row_diff_x0 = pdk.snap(shift_x)
    row_diff_x1 = pdk.snap(shift_x + last_diff_end_rel)
    imp_lyr = "NSDM" if kind == "nmos" else "PSDM"
    row_bulk = str(specs[0]["nets"].get("B", "VSS" if kind == "nmos" else "VDD"))
    cell.add_rect(
        imp_lyr,
        pdk.snap(row_diff_x0 - imp_enc),
        pdk.snap(diff_y0 - imp_enc),
        pdk.snap(row_diff_x1 + imp_enc),
        pdk.snap(diff_y1 + imp_enc),
        net=row_bulk,
        role="well" if ext_both else "device",
    )

    # Precompute S/D contact sizing (exact DRC-clean vertical arrays)
    licon_cs = float(pdk.via("LICON")["cut_size_um"])
    licon_sp = float(pdk.via("LICON")["cut_spacing_um"])
    mcon_cs = float(pdk.via("MCON")["cut_size_um"])
    mcon_sp = float(pdk.via("MCON")["cut_spacing_um"])
    max_pitch = max(licon_cs + licon_sp, mcon_cs + mcon_sp)
    sd_w_li1 = pdk.snap_up(max(pdk.via_footprint("LICON", 1, 1)[2], pdk.via_footprint("MCON", 1, 1)[0], 0.34))
    sd_w_m1 = pdk.snap_up(max(pdk.via_footprint("MCON", 1, 1)[2], 0.30))
    m1_sp = pdk.layer_spacing("M1", sd_w_m1, sd_w_m1) + 0.08
    bus_h = pdk.snap_up(max(pdk.min_width("M1") + 0.08, 0.24))

    has_multi_s = (not ext_both) and (((nf_per_unit + 2) // 2) > 1) and (not external_source_bus)
    has_multi_d = (not ext_both) and (((nf_per_unit + 1) // 2) > 1)
    s_my0 = pdk.snap(diff_y0 + 0.04)
    s_my1 = pdk.snap(diff_y1 - bus_h - m1_sp) if has_multi_d else pdk.snap(diff_y1 - 0.04)
    d_my0 = pdk.snap(diff_y0 + bus_h + m1_sp) if has_multi_s else pdk.snap(diff_y0 + 0.04)
    d_my1 = pdk.snap(diff_y1 - 0.04)

    def _fit_rows(span_h: float) -> int:
        usable = max(0.20, span_h - 0.20)
        return max(1, min(int((usable - mcon_cs) / max_pitch) + 1, 8))

    s_rows = _fit_rows(s_my1 - s_my0)
    d_rows = _fit_rows(d_my1 - d_my0)

    # Track already-drawn shared contact columns so we NEVER emit duplicate overlapping vias!
    drawn_sd_cols: Dict[int, BBox] = {}
    instances: List[DeviceInstance] = []
    shared_contacted_count = 0
    shared_cascode_count = 0

    for i, sp in enumerate(specs):
        uname = str(sp["name"])
        member = str(sp.get("member", ""))
        is_dum = bool(sp.get("is_dummy", False))
        sw = bool(sp.get("switch_sd", False))
        role_d = str(sp.get("device_role", "")) or ("TRUE_DUMMY" if is_dum else "ACTIVE")
        nets = dict(sp["nets"])
        net_s = nets.get("S", "VSS" if kind == "nmos" else "VDD")
        net_d = nets.get("D", net_s if is_dum else "D")
        net_g = nets.get("G", net_s if is_dum else "G")
        net_b = nets.get("B", row_bulk)

        left_ab = 0 if i == 0 else (3 if abut_between[i - 1] == "CONTACTED" else (2 if abut_between[i - 1] == "CASCODE_UNCONTACTED" else 0))
        right_ab = 0 if i == n_u - 1 else (3 if abut_between[i] == "CONTACTED" else (2 if abut_between[i] == "CASCODE_UNCONTACTED" else 0))
        if right_ab == 3:
            shared_contacted_count += 1
        elif right_ab == 2:
            shared_cascode_count += 1

        g0_x = pdk.snap(shift_x + unit_gate0_rel[i])
        first_gx0 = g0_x
        last_gx1 = pdk.snap(g0_x + (nf_per_unit - 1) * (l_um + sd) + l_um)
        for fi in range(nf_per_unit):
            gx0 = pdk.snap(g0_x + fi * (l_um + sd))
            gx1 = pdk.snap(gx0 + l_um)
            cell.add_rect("POLY", gx0, poly_y0, gx1, poly_y1, net=net_g, role="device")

        # Unit's independent gate bar(s) — strictly confined within [first_gx0, last_gx1] (never shorts neighbor's G!)
        g_cx = pdk.snap(0.5 * (first_gx0 + last_gx1))
        gbar_x0, gbar_x1 = first_gx0, last_gx1
        gbar_w = gbar_x1 - gbar_x0
        g_cols = 1
        for cand_c in range(2, 7):
            fp_l = pdk.via_footprint("LICON", 1, cand_c)
            need_w = max(fp_l[0], fp_l[2])
            if has_li1:
                fp_m = pdk.via_footprint("MCON", 1, cand_c)
                need_w = max(need_w, fp_m[0], fp_m[2])
            if need_w <= gbar_w + 1e-6:
                g_cols = cand_c
            else:
                break
        gate_term_bb = _draw_gate_contacts_helper(cell, pdk, gbar_x0, gbar_x1, gate_bar_y0, gate_bar_y1, g_cx, g_cols, net_g)
        gate_bot_bb = (
            _draw_gate_contacts_helper(cell, pdk, gbar_x0, gbar_x1, bot_gate_bar_y0, bot_gate_bar_y1, g_cx, g_cols, net_g)
            if double_sided_gate and bot_gate_bar_y0 is not None
            else None
        )

        # S/D contact columns (skip drawing duplicate column if already drawn by left abutted neighbor,
        # and skip contacts entirely on uncontacted cascode shared diffusion!)
        s_boxes: List[BBox] = []
        d_boxes: List[BBox] = []
        for si in range(nf_per_unit + 1):
            term_k = _edge_term(sw, si)
            sd_net = net_s if term_k == "S" else net_d
            is_uncontacted_left = (si == 0 and left_ab == 2)
            is_uncontacted_right = (si == nf_per_unit and right_ab == 2)
            if is_uncontacted_left or is_uncontacted_right:
                # Uncontacted cascode shared diffusion — register AA bbox as terminal, zero contacts!
                if is_uncontacted_left:
                    scx_u = pdk.snap(g0_x - 0.5 * sd_uncontacted)
                else:
                    scx_u = pdk.snap(last_gx1 + 0.5 * sd_uncontacted)
                ubox = BBox(pdk.snap(scx_u - 0.12), diff_y0, pdk.snap(scx_u + 0.12), diff_y1)
                (s_boxes if term_k == "S" else d_boxes).append(ubox)
                continue

            if si == 0:
                scx = pdk.snap(g0_x - 0.5 * sd)
            elif si == nf_per_unit:
                scx = pdk.snap(last_gx1 + 0.5 * sd)
            else:
                scx = pdk.snap(g0_x + si * (l_um + sd) - 0.5 * sd)

            col_key = int(round(scx * 1000))
            if col_key in drawn_sd_cols:
                box = drawn_sd_cols[col_key]
            else:
                my0, my1 = (s_my0, s_my1) if term_k == "S" else (d_my0, d_my1)
                rows_use = s_rows if term_k == "S" else d_rows
                scy = pdk.snap(0.5 * (my0 + my1))
                li_x0, li_x1 = pdk.snap(scx - 0.5 * sd_w_li1), pdk.snap(scx + 0.5 * sd_w_li1)
                m1_x0, m1_x1 = pdk.snap(scx - 0.5 * sd_w_m1), pdk.snap(scx + 0.5 * sd_w_m1)
                if has_li1:
                    cell.add_rect("LI1", li_x0, my0, li_x1, my1, net=sd_net, role="device")
                cell.add_rect("M1", m1_x0, my0, m1_x1, my1, net=sd_net, role="device")
                add_via_array(cell, pdk, "LICON", scx, scy, rows=rows_use, cols=1, net=sd_net, role="device", add_metal_pads=False)
                if has_li1:
                    add_via_array(cell, pdk, "MCON", scx, scy, rows=rows_use, cols=1, net=sd_net, role="device", add_metal_pads=False)
                box = BBox(m1_x0, my0, m1_x1, my1)
                drawn_sd_cols[col_key] = box
            (s_boxes if term_k == "S" else d_boxes).append(box)

        s_term = s_boxes[0]
        d_term = d_boxes[0] if d_boxes else s_boxes[0]
        if ext_both and not any((si == 0 and left_ab == 2) or (si == nf_per_unit and right_ab == 2) for si in range(nf_per_unit + 1)):
            s_bus_y0, s_bus_y1 = pdk.snap(diff_y1 + 0.19), pdk.snap(diff_y1 + 0.42)
            for sb in s_boxes:
                cell.add_rect("M1", sb.x0, pdk.snap(diff_y1 - 0.04), sb.x1, s_bus_y1, net=net_s, role="device")
            cell.add_rect("M1", s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1, net=net_s, role="device")
            d_bus_y0, d_bus_y1 = pdk.snap(diff_y0 - 0.42), pdk.snap(diff_y0 - 0.19)
            for db in d_boxes:
                cell.add_rect("M1", db.x0, d_bus_y0, db.x1, pdk.snap(diff_y0 + 0.04), net=net_d, role="device")
            cell.add_rect("M1", d_boxes[0].x0, d_bus_y0, d_boxes[-1].x1, d_bus_y1, net=net_d, role="device")
            if gate_side == "top" or double_sided_gate:
                s_term = BBox(s_boxes[0].x0, pdk.snap(diff_y0 + 0.25), s_boxes[0].x1, pdk.snap(min(diff_y0 + 0.85, diff_y1 - 0.25)))
                d_term = BBox(d_boxes[0].x0, pdk.snap(diff_y0 + 0.35), d_boxes[-1].x1, pdk.snap(diff_y1 - 0.35))
            else:
                s_term = BBox(s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1)
                d_term = BBox(d_boxes[0].x0, pdk.snap(diff_y0 + 0.35), d_boxes[-1].x1, pdk.snap(diff_y1 - 0.35))
        else:
            if len(s_boxes) > 1 and not any((si == 0 and left_ab == 2) or (si == nf_per_unit and right_ab == 2) for si in range(nf_per_unit + 1) if _edge_term(sw, si) == "S"):
                if not external_source_bus:
                    s_bus_y0 = pdk.snap(diff_y0)
                    s_bus_y1 = pdk.snap(diff_y0 + bus_h)
                    cell.add_rect("M1", s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1, net=net_s, role="device_strap")
                    s_term = BBox(s_boxes[0].x0, s_bus_y0, s_boxes[-1].x1, s_bus_y1)
            if len(d_boxes) > 1 and not any((si == 0 and left_ab == 2) or (si == nf_per_unit and right_ab == 2) for si in range(nf_per_unit + 1) if _edge_term(sw, si) == "D"):
                d_bus_y1 = pdk.snap(diff_y1)
                d_bus_y0 = pdk.snap(diff_y1 - bus_h)
                cell.add_rect("M1", d_boxes[0].x0, d_bus_y0, d_boxes[-1].x1, d_bus_y1, net=net_d, role="device_strap")
                d_term = BBox(d_boxes[0].x0, d_bus_y0, d_boxes[-1].x1, d_bus_y1)

        ux0 = pdk.snap(g0_x - (0.5 * sd if left_ab == 3 else (0.5 * sd_uncontacted if left_ab == 2 else sd)))
        ux1 = pdk.snap(last_gx1 + (0.5 * sd if right_ab == 3 else (0.5 * sd_uncontacted if right_ab == 2 else sd)))

        terms_dict = {"S": s_term.to_list(), "D": d_term.to_list(), "G": gate_term_bb.to_list()}
        nets_dict = {"S": net_s, "D": net_d, "G": net_g, "B": net_b}
        if gate_bot_bb is not None:
            terms_dict["G_BOT"] = gate_bot_bb.to_list()
            nets_dict["G_BOT"] = net_g

        params_d: Dict[str, Any] = {
            "fw_um": fw_um,
            "l_um": l_um,
            "nf": nf_per_unit,
            "gate_side": gate_side,
            "double_sided_gate": double_sided_gate,
            "pcell_origin_xy": [round(first_gx0, 4), round(diff_y0, 4)],
            "left_abut": left_ab,
            "right_abut": right_ab,
            "s_bar_xs": [round(b.cx, 4) for b in s_boxes],
            "switch_sd": sw,
        }
        if left_ab == 2 or right_ab == 2:
            params_d["cascode_shared"] = True
            # Mark uncontacted cascode terminal so Gate 2 allows shared-diffusion node without metal pad
            uncon_terms = []
            if left_ab == 2:
                uncon_terms.append(_edge_term(sw, 0))
            if right_ab == 2:
                uncon_terms.append(_edge_term(sw, nf_per_unit))
            if uncon_terms:
                params_d["allowed_floating_terminals"] = sorted(set(uncon_terms))

        inst = DeviceInstance(
            name=uname,
            kind=("dummy_" + kind) if is_dum else kind,
            x0=ux0,
            y0=y0,
            x1=ux1,
            y1=total_y1,
            orientation=orientation,
            is_dummy=is_dum,
            domain=domain,
            group=group_name,
            member=member,
            device_role=role_d,
            params=params_d,
            terminals=terms_dict,
            nets=nets_dict,
        )
        cell.devices.append(inst)
        instances.append(inst)

    strip_bb = BBox(pdk.snap(row_diff_x0 - imp_enc), y0, pdk.snap(row_diff_x1 + imp_enc), total_y1)
    well_bb: Optional[BBox] = None
    tap_bb: Optional[BBox] = None
    if kind == "pmos" and add_nwell:
        nw_enc = float(dspec.get("nw_enc_um", 0.43))
        nw_y1_extra = 1.60 if add_nwell_tap else 0.0
        well_bb = BBox(
            pdk.snap(row_diff_x0 - nw_enc),
            pdk.snap(y0 - nw_enc),
            pdk.snap(row_diff_x1 + nw_enc),
            pdk.snap(total_y1 + nw_enc + nw_y1_extra),
        )
        cell.add_rect("NW", well_bb.x0, well_bb.y0, well_bb.x1, well_bb.y1, net=well_tap_net or row_bulk, role="well")
        if add_nwell_tap:
            tap_y0 = pdk.snap(total_y1 + 0.65)
            tap_y1 = pdk.snap(tap_y0 + 0.72)
            tap_bb = add_well_tap_strip(
                cell, pdk,
                pdk.snap(row_diff_x0), tap_y0, pdk.snap(row_diff_x1), tap_y1,
                net=well_tap_net or row_bulk, kind="NW", role="guard",
            )

    return {
        "instances": instances,
        "bbox": strip_bb,
        "well_bbox": well_bb,
        "well_tap_bbox": tap_bb,
        "diff_islands": len(islands_idx),
        "shared_contacted_junctions": shared_contacted_count,
        "shared_cascode_junctions": shared_cascode_count,
        "abut_between": abut_between,
    }


def merge_contiguous_implants(
    cell: LayoutCell,
    pdk: PDKProfile,
    max_gap_um: float = 3.80,
) -> Dict[str, Any]:
    """Merge fragmented same-type NSDM (SN) / PSDM (SP) implants across compatible MOS arrays.

    Strictly separates SN/SP legality from AA diffusion sharing and N-Well merging:
      - Only merges MOS devices of identical polarity (nmos->NSDM, pmos->PSDM), bulk net, and model family.
      - Independently verifies ZERO overlap with opposite-type implants (PSDM vs NSDM), opposite-type
        active/tap diffusion, resistors (RESID), BJTs, or foreign N-Wells (for NSDM).
      - Automatically falls back from multi-block -> per-block -> per-row clusters whenever a tap
        band or opposite-type feature separates blocks.
      - Emits clean enclosing rectangles with `role="implant_merge"` (emitted in native PCell mode too,
        unifying individual PCell SN/SP masks into a continuous implant sheet without modifying PCells).
    """
    mos_devs = [
        d for d in cell.devices
        if d.kind.replace("dummy_", "") in ("nmos", "pmos")
    ]
    if not mos_devs:
        return {"clusters_merged": 0, "devices_covered": 0, "nsdm_merged": 0, "psdm_merged": 0, "rejected_clusters": 0}

    def _dev_imp_box(d: DeviceInstance) -> BBox:
        base_k = d.kind.replace("dummy_", "")
        dspec = pdk.devices.get(base_k, {})
        imp_enc = float(dspec.get("imp_enc_um", 0.18))
        is_ext = str(dspec.get("mos_sd_style", "internal")) == "external_both"
        if is_ext:
            orig = d.params.get("pcell_origin_xy")
            fw = float(d.params.get("fw_um", max(0.42, (d.y1 - d.y0) - 1.46)))
            l_u = float(d.params.get("l_um", 0.50))
            nf_u = max(1, int(round(float(d.params.get("nf", 2)))))
            sd_w = float(dspec.get("sd_width_um", 0.54))
            gside = str(d.params.get("gate_side", "top")).lower()
            dsg = bool(d.params.get("double_sided_gate", False))
            if isinstance(orig, (list, tuple)) and len(orig) == 2:
                gx0, dy0 = float(orig[0]), float(orig[1])
                aa_x0 = gx0 - sd_w
                aa_x1 = gx0 + (nf_u - 1) * (l_u + sd_w) + l_u + sd_w
                # Match calibrated SMIC18 PCell SN/SP extents: AA + imp_enc in X, [-0.35..fw+0.975] / [-0.975..fw+0.35] in Y
                y_lo = dy0 - (0.975 if (gside == "bottom" or dsg) else 0.350)
                y_hi = dy0 + fw + (0.975 if (gside == "top" or dsg) else 0.350)
                return BBox(pdk.snap(aa_x0 - imp_enc), pdk.snap(y_lo), pdk.snap(aa_x1 + imp_enc), pdk.snap(y_hi))
        # Flat/internal style: union of actual DIFF/imp_enc clipped inside device bounds
        return BBox(pdk.snap(d.x0), pdk.snap(d.y0), pdk.snap(d.x1), pdk.snap(d.y1))

    # Pre-index opposite-polarity obstacles for fast independent SN/SP legality validation
    opp_imp_rects: Dict[str, List[BBox]] = {
        "NSDM": [r.bbox for r in cell.rects if r.layer == "PSDM"],
        "PSDM": [r.bbox for r in cell.rects if r.layer == "NSDM"],
    }
    nw_rects = [r.bbox for r in cell.rects if r.layer == "NW"]
    res_bjt_bbs = [
        d.bbox for d in cell.devices
        if d.kind.replace("dummy_", "") in ("resistor", "bjt", "high_r_resistor")
    ]
    tap_by_imp: Dict[str, List[BBox]] = {"NSDM": [], "PSDM": []}
    for r in cell.rects:
        if r.layer == "TAP":
            # A TAP rect covered by PSDM is a P-Tap (hostile to NSDM); covered by NSDM is an N-Tap (hostile to PSDM)
            if any(pb.intersects(r.bbox, tol=0.01) for pb in opp_imp_rects["NSDM"]):
                tap_by_imp["NSDM"].append(r.bbox)
            if any(nb.intersects(r.bbox, tol=0.01) for nb in opp_imp_rects["PSDM"]):
                tap_by_imp["PSDM"].append(r.bbox)

    def _is_legal_merge(imp_lyr: str, cand_bb: BBox, cluster_devs: Sequence[DeviceInstance]) -> bool:
        # 1. Must NOT overlap any opposite-polarity implant (SN vs SP overlap is illegal!)
        if any(ob.intersects(cand_bb, tol=0.01) for ob in opp_imp_rects[imp_lyr]):
            return False
        # 2. Must maintain >= 0.28um clearance from opposite-polarity active/tap diffusion
        opp_kind = "pmos" if imp_lyr == "NSDM" else "nmos"
        for d_o in mos_devs:
            if d_o.kind.replace("dummy_", "") == opp_kind and d_o.bbox.expand(0.30).intersects(cand_bb):
                return False
        if any(tb.expand(0.30).intersects(cand_bb) for tb in tap_by_imp[imp_lyr]):
            return False
        # 3. Must NOT touch resistors/BJTs
        if any(rb.expand(0.35).intersects(cand_bb) for rb in res_bjt_bbs):
            return False
        # 4. NSDM must NOT intrude into any N-Well (PMOS well domain!)
        if imp_lyr == "NSDM" and any(wb.expand(0.20).intersects(cand_bb) for wb in nw_rects):
            return False
        # 5. Must NOT enclose MOS devices with a different bulk net
        blk_bulk = cluster_devs[0].nets.get("B", "")
        c_names = {d.name for d in cluster_devs}
        for d_o in mos_devs:
            if d_o.name not in c_names and d_o.bbox.intersects(cand_bb):
                if d_o.kind.replace("dummy_", "") != cluster_devs[0].kind.replace("dummy_", "") or d_o.nets.get("B", "") != blk_bulk:
                    return False
        return True

    # Group devices by (imp_layer, bulk_net, model_family)
    by_compat: Dict[Tuple[str, str, str], List[DeviceInstance]] = {}
    for d in mos_devs:
        base_k = d.kind.replace("dummy_", "")
        imp_lyr = "NSDM" if base_k == "nmos" else "PSDM"
        bulk_n = str(d.nets.get("B", "VSS" if base_k == "nmos" else "VDD"))
        mod_fam = str(d.params.get("model") or base_k).lower()
        by_compat.setdefault((imp_lyr, bulk_n, mod_fam), []).append(d)

    merged_count = 0
    dev_covered = 0
    nsdm_cnt = 0
    psdm_cnt = 0
    rejected = 0
    emitted_boxes: List[Dict[str, Any]] = []

    def _emit_cluster(imp_lyr: str, bulk_n: str, grp_devs: List[DeviceInstance]) -> bool:
        nonlocal merged_count, dev_covered, nsdm_cnt, psdm_cnt
        if len(grp_devs) < 2:
            return False
        ibs = [_dev_imp_box(d) for d in grp_devs]
        mb = BBox(
            pdk.snap(min(b.x0 for b in ibs)),
            pdk.snap(min(b.y0 for b in ibs)),
            pdk.snap(max(b.x1 for b in ibs)),
            pdk.snap(max(b.y1 for b in ibs)),
        )
        if not _is_legal_merge(imp_lyr, mb, grp_devs):
            return False
        cell.add_rect(imp_lyr, mb.x0, mb.y0, mb.x1, mb.y1, net=bulk_n, role="implant_merge")
        merged_count += 1
        dev_covered += len(grp_devs)
        if imp_lyr == "NSDM":
            nsdm_cnt += 1
        else:
            psdm_cnt += 1
        emitted_boxes.append({"layer": imp_lyr, "net": bulk_n, "devices": len(grp_devs), "bbox": mb.to_list()})
        return True

    for (imp_lyr, bulk_n, _), devs in sorted(by_compat.items()):
        # First try per-block contiguous clustering (respects functional array boundaries cleanly),
        # merging ALL rows inside each matched block (e.g. 2x4 DIFF_1 -> 1 solid SN sheet!),
        # falling back to per-row clusters if an inter-row tap prevents cross-row merging.
        import re
        by_blk: Dict[str, List[DeviceInstance]] = {}
        for d in devs:
            base_grp = re.sub(r"_r\d+$", "", d.group or d.name)
            by_blk.setdefault(base_grp, []).append(d)
        for blk_k, b_devs in sorted(by_blk.items()):
            if len(b_devs) < 2:
                continue
            ibs = [_dev_imp_box(d) for d in b_devs]
            # Verify vertical/horizontal span gaps are within max_gap_um
            rows_y: Dict[int, List[DeviceInstance]] = {}
            for d in b_devs:
                rows_y.setdefault(int(round(d.cy * 2.0)), []).append(d)
            row_keys = sorted(rows_y.keys())
            max_row_gap = 0.0
            for ra, rb in zip(row_keys, row_keys[1:]):
                ya1 = max(_dev_imp_box(d).y1 for d in rows_y[ra])
                yb0 = min(_dev_imp_box(d).y0 for d in rows_y[rb])
                max_row_gap = max(max_row_gap, yb0 - ya1)
            if max_row_gap <= max_gap_um and _emit_cluster(imp_lyr, bulk_n, b_devs):
                continue
            # Fallback: merge each individual row inside the block
            any_row_ok = False
            for rk in row_keys:
                if _emit_cluster(imp_lyr, bulk_n, rows_y[rk]):
                    any_row_ok = True
            if not any_row_ok:
                rejected += 1

    return {
        "clusters_merged": merged_count,
        "devices_covered": dev_covered,
        "nsdm_merged": nsdm_cnt,
        "psdm_merged": psdm_cnt,
        "rejected_clusters": rejected,
        "merged_boxes": emitted_boxes,
    }
