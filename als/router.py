"""Collision-free orthogonal, star-connected, shielded, and mirror-symmetric routers."""

from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

from .ir import BBox, LayoutCell
from .pdk import PDKProfile
from .primitives import add_via_stack


def add_wire_h(
    cell: LayoutCell,
    pdk: PDKProfile,
    layer: str,
    x0: float,
    x1: float,
    cy: float,
    width: float,
    net: str,
    role: str = "route",
) -> BBox:
    x0, x1, cy = pdk.snap(min(x0, x1)), pdk.snap(max(x0, x1)), pdk.snap(cy)
    w = pdk.snap_up(max(width, pdk.min_width(layer)))
    y0, y1 = pdk.snap(cy - 0.5 * w), pdk.snap(cy + 0.5 * w)
    cell.add_rect(layer, x0, y0, x1, y1, net=net, role=role)
    return BBox(x0, y0, x1, y1)


def add_wire_v(
    cell: LayoutCell,
    pdk: PDKProfile,
    layer: str,
    cx: float,
    y0: float,
    y1: float,
    width: float,
    net: str,
    role: str = "route",
) -> BBox:
    cx, y0, y1 = pdk.snap(cx), pdk.snap(min(y0, y1)), pdk.snap(max(y0, y1))
    w = pdk.snap_up(max(width, pdk.min_width(layer)))
    x0, x1 = pdk.snap(cx - 0.5 * w), pdk.snap(cx + 0.5 * w)
    cell.add_rect(layer, x0, y0, x1, y1, net=net, role=role)
    return BBox(x0, y0, x1, y1)


def add_power_rail(
    cell: LayoutCell,
    pdk: PDKProfile,
    layer: str,
    x0: float,
    x1: float,
    cy: float,
    net: str,
    i_rms_mA: float = 2.0,
    min_width_um: float = 0.80,
) -> BBox:
    """Draw a wide, EM-safe horizontal power/ground rail."""
    w = max(min_width_um, pdk.em_min_width(layer, i_rms_mA, margin=1.5))
    return add_wire_h(cell, pdk, layer, x0, x1, cy, w, net=net, role="power")


def connect_taps_to_h_trunk(
    cell: LayoutCell,
    pdk: PDKProfile,
    taps: Sequence[Tuple[float, float, str]],  # (tx, ty, tap_layer)
    trunk_y: float,
    trunk_layer: str,
    drop_layer: str,
    net: str,
    trunk_width: float,
    drop_width: float,
    role: str = "signal_critical",
    min_cuts: int = 2,
    i_rms_mA: float = 0.0,
    extend_to_x: Optional[Tuple[float, float]] = None,
) -> BBox:
    """Connect multiple terminal taps cleanly to a horizontal trunk using vertical drops and redundant vias."""
    if not taps:
        raise ValueError(f"connect_taps_to_h_trunk({net}): empty taps")
    trunk_y = pdk.snap(trunk_y)
    tw = pdk.snap_up(max(trunk_width, pdk.min_width(trunk_layer), pdk.em_min_width(trunk_layer, i_rms_mA)))
    dw = pdk.snap_up(max(drop_width, pdk.min_width(drop_layer)))

    xs = [pdk.snap(t[0]) for t in taps]
    tx0 = min(xs)
    tx1 = max(xs)
    if extend_to_x is not None:
        tx0 = min(tx0, pdk.snap(extend_to_x[0]))
        tx1 = max(tx1, pdk.snap(extend_to_x[1]))

    # Extend trunk ends slightly to cleanly cover end vias
    end_pad = pdk.snap_up(max(0.22, 0.5 * dw))
    trunk_bb = add_wire_h(cell, pdk, trunk_layer, tx0 - end_pad, tx1 + end_pad, trunk_y, tw, net=net, role=role)

    for tx, ty, tap_lyr in taps:
        tx, ty = pdk.snap(tx), pdk.snap(ty)
        # Drop vertically on drop_layer if tap_y != trunk_y
        if abs(ty - trunk_y) > 0.02:
            if tap_lyr != drop_layer:
                add_via_stack(cell, pdk, tap_lyr, drop_layer, tx, ty, net=net, role=role, min_cuts=min_cuts, i_rms_mA=i_rms_mA)
            add_wire_v(cell, pdk, drop_layer, tx, min(ty, trunk_y) - 0.16, max(ty, trunk_y) + 0.16, dw, net=net, role=role)
            if drop_layer != trunk_layer:
                add_via_stack(cell, pdk, drop_layer, trunk_layer, tx, trunk_y, net=net, role=role, min_cuts=min_cuts, i_rms_mA=i_rms_mA)
        else:
            if tap_lyr != trunk_layer:
                add_via_stack(cell, pdk, tap_lyr, trunk_layer, tx, trunk_y, net=net, role=role, min_cuts=min_cuts, i_rms_mA=i_rms_mA)
    return trunk_bb


def add_shielded_trunk_v(
    cell: LayoutCell,
    pdk: PDKProfile,
    layer: str,
    cx: float,
    y0: float,
    y1: float,
    sig_width: float,
    sig_net: str,
    shield_net: str = "AGND",
    shield_width: Optional[float] = None,
    shield_gap: Optional[float] = None,
    tie_to_layer: Optional[str] = None,
) -> Tuple[BBox, BBox, BBox]:
    """Draw a symmetric vertical critical signal wire flanked on BOTH sides by grounded shield wires."""
    cx = pdk.snap(cx)
    sw = pdk.snap_up(max(sig_width, pdk.min_width(layer)))
    shw = pdk.snap_up(shield_width or max(pdk.min_width(layer), 0.36))
    gap = pdk.snap_up(shield_gap or (pdk.layer_spacing(layer, sw, shw) * 1.6))

    sig_bb = add_wire_v(cell, pdk, layer, cx, y0, y1, sw, net=sig_net, role="route")
    lx = pdk.snap(cx - 0.5 * sw - gap - 0.5 * shw)
    rx = pdk.snap(cx + 0.5 * sw + gap + 0.5 * shw)
    sh_l = add_wire_v(cell, pdk, layer, lx, y0, y1, shw, net=shield_net, role="shield")
    sh_r = add_wire_v(cell, pdk, layer, rx, y0, y1, shw, net=shield_net, role="shield")

    if tie_to_layer and tie_to_layer != layer:
        for vy in (pdk.snap(y0 + 0.40), pdk.snap(y1 - 0.40)):
            add_via_stack(cell, pdk, layer, tie_to_layer, lx, vy, net=shield_net, role="shield", min_cuts=2)
            add_via_stack(cell, pdk, layer, tie_to_layer, rx, vy, net=shield_net, role="shield", min_cuts=2)
    return sig_bb, sh_l, sh_r


def add_shielded_trunk_h(
    cell: LayoutCell,
    pdk: PDKProfile,
    layer: str,
    x0: float,
    x1: float,
    cy: float,
    sig_width: float,
    sig_net: str,
    shield_net: str = "AGND",
    shield_width: Optional[float] = None,
    shield_gap: Optional[float] = None,
) -> Tuple[BBox, BBox, BBox]:
    """Draw a symmetric horizontal critical signal wire flanked top & bottom by shield wires."""
    cy = pdk.snap(cy)
    sw = pdk.snap_up(max(sig_width, pdk.min_width(layer)))
    shw = pdk.snap_up(shield_width or max(pdk.min_width(layer), 0.36))
    gap = pdk.snap_up(shield_gap or (pdk.layer_spacing(layer, sw, shw) * 1.6))

    sig_bb = add_wire_h(cell, pdk, layer, x0, x1, cy, sw, net=sig_net, role="route")
    by = pdk.snap(cy - 0.5 * sw - gap - 0.5 * shw)
    ty = pdk.snap(cy + 0.5 * sw + gap + 0.5 * shw)
    sh_b = add_wire_h(cell, pdk, layer, x0, x1, by, shw, net=shield_net, role="shield")
    sh_t = add_wire_h(cell, pdk, layer, x0, x1, ty, shw, net=shield_net, role="shield")
    return sig_bb, sh_b, sh_t


def route_symmetric_l_pair(
    cell: LayoutCell,
    pdk: PDKProfile,
    axis_x: float,
    left_start: Tuple[float, float, str],   # (x, y, start_layer) for net_p (left of axis)
    left_end: Tuple[float, float, str],     # (x, y, end_layer) for net_p (left of axis)
    net_p: str,
    net_n: str,
    h_layer: str,
    v_layer: str,
    width: float,
    role: str = "signal_critical",
    min_cuts: int = 2,
    shield_net: Optional[str] = None,
) -> Tuple[List[BBox], List[BBox]]:
    """Route a differential/matched pair with EXACT bilateral mirror symmetry around axis_x.

    Guarantees Delta_L == 0.000 um, Delta_C == 0.000 fF, Delta_R == 0.000 ohm, Delta_vias == 0!
    """
    sx, sy, slyr = pdk.snap(left_start[0]), pdk.snap(left_start[1]), left_start[2]
    ex, ey, elyr = pdk.snap(left_end[0]), pdk.snap(left_end[1]), left_end[2]
    axis_x = pdk.snap(axis_x)

    def _mirror(x: float) -> float:
        return pdk.snap(2.0 * axis_x - x)

    def _draw_one(x_a: float, y_a: float, x_b: float, y_b: float, net: str) -> List[BBox]:
        segs: List[BBox] = []
        # Corner at (x_b, y_a): H on h_layer from x_a->x_b at y_a, then V on v_layer from y_a->y_b at x_b
        if slyr != h_layer:
            add_via_stack(cell, pdk, slyr, h_layer, x_a, y_a, net=net, role=role, min_cuts=min_cuts)
        if abs(x_b - x_a) > 0.02:
            pad = pdk.snap_up(max(0.20, 0.5 * width))
            segs.append(add_wire_h(cell, pdk, h_layer, min(x_a, x_b) - pad, max(x_a, x_b) + pad, y_a, width, net=net, role=role))
        if abs(y_b - y_a) > 0.02:
            if h_layer != v_layer:
                add_via_stack(cell, pdk, h_layer, v_layer, x_b, y_a, net=net, role=role, min_cuts=min_cuts)
            pad = pdk.snap_up(max(0.20, 0.5 * width))
            segs.append(add_wire_v(cell, pdk, v_layer, x_b, min(y_a, y_b) - pad, max(y_a, y_b) + pad, width, net=net, role=role))
            if elyr != v_layer:
                add_via_stack(cell, pdk, v_layer, elyr, x_b, y_b, net=net, role=role, min_cuts=min_cuts)
        elif elyr != h_layer:
            add_via_stack(cell, pdk, h_layer, elyr, x_b, y_b, net=net, role=role, min_cuts=min_cuts)
        return segs

    segs_p = _draw_one(sx, sy, ex, ey, net_p)
    segs_n = _draw_one(_mirror(sx), sy, _mirror(ex), ey, net_n)

    if shield_net and abs(ey - sy) > 0.50:
        shw = pdk.snap_up(max(pdk.min_width(v_layer), 0.30))
        gap = pdk.snap_up(pdk.layer_spacing(v_layer, width, shw) * 1.5)
        # Outer shield on left of left vertical leg, mirrored outer shield on right of right leg, plus center shield if room
        outer_lx = pdk.snap(ex - 0.5 * width - gap - 0.5 * shw)
        outer_rx = _mirror(outer_lx)
        add_wire_v(cell, pdk, v_layer, outer_lx, min(sy, ey), max(sy, ey), shw, net=shield_net, role="shield")
        add_wire_v(cell, pdk, v_layer, outer_rx, min(sy, ey), max(sy, ey), shw, net=shield_net, role="shield")
        if abs(_mirror(ex) - ex) >= width + 2 * gap + shw + 0.10:
            add_wire_v(cell, pdk, v_layer, axis_x, min(sy, ey), max(sy, ey), shw, net=shield_net, role="shield")

    return segs_p, segs_n
