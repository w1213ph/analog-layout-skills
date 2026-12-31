"""High-resolution CAD-style layout renderer (Matplotlib PNG + zero-dep SVG fallback) with diagnostic overlays."""

from __future__ import annotations

import html
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

from .ir import BBox, LayoutCell
from .pdk import PDKProfile
from .verifier import SignoffReport


# Distinct dark-theme CAD color palette (KLayout / Virtuoso inspired)
LAYER_STYLES: Dict[str, Tuple[str, str, float, int]] = {
    # layer: (facecolor, edgecolor, alpha, zorder)
    "PRB":   ("none",    "#94a3b8", 0.90, 1),
    "DNW":   ("#1e3a8a", "#60a5fa", 0.12, 1),
    "NW":    ("#0e7490", "#22d3ee", 0.16, 2),
    "NSDM":  ("#166534", "#4ade80", 0.18, 3),
    "PSDM":  ("#9a3412", "#fb923c", 0.18, 3),
    "DIFF":  ("#65a30d", "#a3e635", 0.65, 5),
    "TAP":   ("#ca8a04", "#facc15", 0.62, 5),
    "POLY":  ("#dc2626", "#f87171", 0.78, 7),
    "RESID": ("#be185d", "#f472b6", 0.55, 8),
    "LI1":   ("#6366f1", "#a5b4fc", 0.50, 9),
    "M1":    ("#0284c7", "#38bdf8", 0.65, 11),
    "M2":    ("#ea580c", "#fb923c", 0.68, 13),
    "M3":    ("#16a34a", "#4ade80", 0.68, 15),
    "MIM":   ("#06b6d4", "#67e8f9", 0.34, 16),
    "M4":    ("#c026d3", "#e879f9", 0.66, 17),
    "M5":    ("#eab308", "#fde047", 0.68, 19),
    "M6":    ("#f43f5e", "#fda4af", 0.62, 20),
}

# 4 Professional Analog Layout Inspection Views:
#   - full / diagnostic / engineering / clean : complete stack
#   - front_end : wells, implants (SN/SP), active (DIFF/AA), poly (GT), taps & M1 local straps
#   - routing   : muted device bodies + crisp M1..M6, MIM, vias & pins (symmetry, congestion, M4 overflight)
#   - power_iso : DNW, NW, TAP, guard rings, supply rails/trunks & fill keepouts (isolation, latch-up, IR paths)
INSPECTION_VIEW_MODES = ("full", "front_end", "routing", "power_iso", "diagnostic", "engineering", "clean")
_FRONT_END_LAYERS = {"PRB", "DNW", "NW", "NSDM", "PSDM", "DIFF", "TAP", "POLY", "RESID", "LI1", "M1"}
_ROUTING_METAL_LAYERS = {"LI1", "M1", "M2", "M3", "MIM", "M4", "M5", "M6"}
_ROUTING_CONTEXT_LAYERS = {"PRB", "NW", "DIFF", "POLY"}
_POWER_ISO_LAYERS = {"PRB", "DNW", "NW", "TAP", "NSDM", "PSDM"}
_HIGHLIGHT_PALETTE = ("#fde047", "#38bdf8", "#f472b6", "#4ade80", "#fb923c", "#c084fc", "#2dd4bf", "#f87171")
_FRONT_END_VIAS = {"CO", "LICON", "MCON", "CT"}
_ROUTING_VIAS = {"V1", "V2", "V3", "V4", "V5", "VIA1", "VIA2", "VIA3", "VIA4", "VIA5", "MCON"}


def render_svg(
    cell: LayoutCell,
    pdk: PDKProfile,
    out_path: str | Path,
    report: Optional[SignoffReport] = None,
    overlay_diagnostics: bool = True,
) -> Path:
    """Zero-dependency pure-Python SVG renderer (works everywhere even without matplotlib)."""
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    bb = cell.bbox(include_pr_boundary=True)
    pad = max(bb.width, bb.height) * 0.08 + 1.0
    vx0, vy0 = bb.x0 - pad, bb.y0 - pad
    vw, vh = max(bb.width + 2 * pad, 1.0), max(bb.height + 2 * pad, 1.0)
    scale = 900.0 / max(vw, vh)
    svg_w = max(640, int(vw * scale) + 220)
    svg_h = max(480, int(vh * scale) + 90)

    def sx(x: float) -> float:
        return 30.0 + (x - vx0) * scale

    def sy(y: float) -> float:
        return 55.0 + (vy0 + vh - y) * scale

    elems: List[str] = []
    elems.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w}" height="{svg_h}" style="background:#0b1120;font-family:Consolas,monospace;">')
    title = f"{cell.name} | {bb.width:.1f} x {bb.height:.1f} um ({bb.area:.1f} um^2)"
    if report:
        title += f" | {report.overall_status} | BeyondDRC+: {report.beyond_drc_score:.0f}/100"
    elems.append(f'<text x="30" y="32" fill="#f8fafc" font-size="16" font-weight="bold">{html.escape(title)}</text>')

    sorted_rects = sorted(cell.rects, key=lambda r: LAYER_STYLES.get(r.layer, ("#64748b", "#cbd5e1", 0.5, 10))[3])
    for r in sorted_rects:
        fc, ec, alpha, _ = LAYER_STYLES.get(r.layer, ("#64748b", "#cbd5e1", 0.5, 10))
        x = sx(r.x0)
        y = sy(r.y1)
        w = max(0.6, (r.x1 - r.x0) * scale)
        h = max(0.6, (r.y1 - r.y0) * scale)
        dash = ' stroke-dasharray="6,4"' if r.layer == "PRB" else ""
        elems.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" fill="{fc}" fill-opacity="{alpha}" stroke="{ec}" stroke-width="0.9"{dash}/>')

    for va in cell.vias:
        vspec = pdk.via(va.via_type)
        cs, sp = float(vspec["cut_size_um"]), float(vspec["cut_spacing_um"])
        aw = va.cols * cs + max(0, va.cols - 1) * sp
        ah = va.rows * cs + max(0, va.rows - 1) * sp
        for ir in range(va.rows):
            for ic in range(va.cols):
                cx0 = va.cx - 0.5 * aw + ic * (cs + sp)
                cy0 = va.cy - 0.5 * ah + ir * (cs + sp)
                elems.append(
                    f'<rect x="{sx(cx0):.2f}" y="{sy(cy0 + cs):.2f}" width="{max(1.2, cs*scale):.2f}" height="{max(1.2, cs*scale):.2f}" fill="#f8fafc" stroke="#0f172a" stroke-width="0.4"/>'
                )

    for pin in cell.pins:
        elems.append(
            f'<text x="{sx(pin.cx):.2f}" y="{sy(pin.cy):.2f}" fill="#fef08a" font-size="11" font-weight="bold" text-anchor="middle">{html.escape(pin.name)}</text>'
        )

    if overlay_diagnostics and cell.symmetry_axis_x is not None:
        ax = sx(cell.symmetry_axis_x)
        elems.append(f'<line x1="{ax:.2f}" y1="{sy(bb.y1):.2f}" x2="{ax:.2f}" y2="{sy(bb.y0):.2f}" stroke="#e2e8f0" stroke-width="1.2" stroke-dasharray="6,4" opacity="0.75"/>')

    elems.append("</svg>")
    out.write_text("\n".join(elems), encoding="utf-8")
    return out


def render_layout(
    cell: LayoutCell,
    pdk: PDKProfile,
    out_path: str | Path,
    report: Optional[SignoffReport] = None,
    overlay_diagnostics: bool = True,
    dpi: int = 180,
    view_mode: str = "diagnostic",
    highlight_nets: Optional[Sequence[str]] = None,
) -> Path:
    """Render high-resolution CAD PNG across 4 professional inspection views + optional critical-net highlighting.

    view_mode:
      - 'full' / 'diagnostic' : complete layer stack + diagnostic overlays
      - 'engineering'         : complete stack + labels/pins, no void/violation clutter
      - 'clean'               : complete stack, pure geometry (zero text overlays)
      - 'front_end'           : wells, SN/SP implants, AA/DIFF, GT/POLY, TAP & M1 local straps (hides M2-M6/MIM)
      - 'routing'             : muted device outlines + crisp M1-M6, MIM, vias & pins
      - 'power_iso'           : DNW, NW, TAP, guard rings, supply rails/trunks & fill keepouts
    highlight_nets:
      - optional list of net names to highlight in neon contrast while dimming background geometry
    """
    if view_mode in ("clean", "engineering"):
        overlay_diagnostics = False
    elif view_mode in ("front_end", "routing", "power_iso"):
        overlay_diagnostics = bool(overlay_diagnostics and view_mode != "front_end")
    hl_list = [str(n).strip() for n in (highlight_nets or []) if str(n).strip()]
    hl_set: Set[str] = set(hl_list)
    hl_colors: Dict[str, str] = {n: _HIGHLIGHT_PALETTE[i % len(_HIGHLIGHT_PALETTE)] for i, n in enumerate(hl_list)}
    power_set: Set[str] = set(cell.power_nets or []) | {p.name for p in cell.pins if p.direction == "power"}
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.suffix.lower() == ".svg":
        return render_svg(cell, pdk, out, report=report, overlay_diagnostics=overlay_diagnostics)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Patch, Rectangle
    except ImportError:
        svg_fallback = out.with_suffix(".svg")
        return render_svg(cell, pdk, svg_fallback, report=report, overlay_diagnostics=overlay_diagnostics)

    bb = cell.bbox(include_pr_boundary=True)
    pad = max(bb.width, bb.height) * 0.08 + 0.8
    aspect = (bb.width + 2 * pad) / max(bb.height + 2 * pad, 1e-6)
    fig_h = 7.4
    fig_w = max(8.8, min(14.5, fig_h * aspect + 2.8))

    fig, ax = plt.subplots(figsize=(fig_w, fig_h), facecolor="#0b1120")
    ax.set_facecolor("#0f172a")

    layers_present = set()
    hl_net_len: Dict[str, float] = {n: 0.0 for n in hl_list}
    hl_net_lyrs: Dict[str, Set[str]] = {n: set() for n in hl_list}
    sorted_rects = sorted(cell.rects, key=lambda r: LAYER_STYLES.get(r.layer, ("#64748b", "#cbd5e1", 0.5, 10))[3])
    for r in sorted_rects:
        is_hl = bool(hl_set and r.net in hl_set)
        # Apply view-mode layer filtering (highlighted nets always stay visible!)
        alpha_scale = 1.0
        if not is_hl:
            if view_mode == "front_end":
                if r.layer not in _FRONT_END_LAYERS:
                    continue
                if r.layer == "M1" and r.role not in ("device", "device_strap", "guard", "guard_pad", "power", "power_pad"):
                    alpha_scale = 0.45
            elif view_mode == "routing":
                if r.layer in _ROUTING_METAL_LAYERS:
                    alpha_scale = 1.0
                elif r.layer in _ROUTING_CONTEXT_LAYERS:
                    alpha_scale = 0.22
                else:
                    continue
            elif view_mode == "power_iso":
                is_pwr_shape = (
                    r.layer in _POWER_ISO_LAYERS
                    or r.role in ("guard", "guard_pad", "well", "power", "power_pad")
                    or (r.net in power_set)
                )
                if is_pwr_shape:
                    alpha_scale = 1.05
                elif r.layer in ("DIFF", "POLY", "MIM"):
                    alpha_scale = 0.22
                else:
                    continue
            if hl_set:
                alpha_scale *= 0.22

        fc, ec, alpha, zo = LAYER_STYLES.get(r.layer, ("#64748b", "#cbd5e1", 0.5, 10))
        eff_alpha = min(0.95, alpha * alpha_scale)
        layers_present.add(r.layer)
        ls = "--" if r.layer in ("PRB", "NSDM", "PSDM") else "-"
        lw = 1.4 if r.layer in ("PRB", "MIM", "NW", "NSDM", "PSDM") else 0.7
        hatch = "///" if r.layer == "MIM" else None
        if is_hl:
            hcol = hl_colors[r.net]
            fc = hcol
            ec = "#ffffff"
            eff_alpha = 0.88 if r.layer in _ROUTING_METAL_LAYERS else 0.55
            lw = 1.75
            zo = 35
            if r.layer in _ROUTING_METAL_LAYERS:
                hl_net_len[r.net] += max(r.width, r.height)
                hl_net_lyrs[r.net].add(r.layer)
        patch = Rectangle(
            (r.x0, r.y0),
            r.width,
            r.height,
            facecolor=fc,
            edgecolor=ec,
            alpha=eff_alpha,
            linewidth=lw,
            linestyle=ls,
            hatch=hatch,
            zorder=zo,
        )
        ax.add_patch(patch)

    # Render crisp via cuts (filtered cleanly per inspection view + glowing on highlighted nets!)
    for va in cell.vias:
        is_hl_v = bool(hl_set and va.net in hl_set)
        if not is_hl_v:
            if view_mode == "front_end" and va.via_type not in _FRONT_END_VIAS:
                continue
            if view_mode == "power_iso" and not (va.role in ("guard", "guard_pad", "power", "power_pad") or va.net in power_set):
                continue
        vspec = pdk.via(va.via_type)
        cs, sp = float(vspec["cut_size_um"]), float(vspec["cut_spacing_um"])
        aw = va.cols * cs + max(0, va.cols - 1) * sp
        ah = va.rows * cs + max(0, va.rows - 1) * sp
        v_fc = hl_colors[va.net] if is_hl_v else "#f8fafc"
        v_ec = "#0f172a" if not is_hl_v else "#ffffff"
        v_alpha = 0.96 if is_hl_v else (0.28 if hl_set else 0.92)
        v_zo = 37 if is_hl_v else 25
        for ir in range(va.rows):
            for ic in range(va.cols):
                cx0 = va.cx - 0.5 * aw + ic * (cs + sp)
                cy0 = va.cy - 0.5 * ah + ir * (cs + sp)
                ax.add_patch(
                    Rectangle(
                        (cx0, cy0),
                        cs,
                        cs,
                        facecolor=v_fc,
                        edgecolor=v_ec,
                        linewidth=0.55 if is_hl_v else 0.35,
                        alpha=v_alpha,
                        zorder=v_zo,
                    )
                )

    # Subtle macro labels, passive-array matching sub-network cues & auto-staggered non-overlapping pin badges
    if view_mode != "clean":
        # Distinguish ratioed resistor sub-networks & dummy units (and BJT 1x vs Nx units) visually!
        res_members = sorted({d.member for d in cell.devices if d.kind == "resistor" and not d.is_dummy and d.member})
        res_palette = ["#38bdf8", "#f472b6", "#a78bfa", "#34d399", "#fbbf24"]
        res_col_map = {m: res_palette[i % len(res_palette)] for i, m in enumerate(res_members)}
        if len(res_members) >= 2:
            for d in cell.devices:
                if d.kind == "resistor" and not d.is_dummy and d.member in res_col_map:
                    col_m = res_col_map[d.member]
                    ax.add_patch(
                        Rectangle(
                            (d.x0 + 0.12, d.y0 + 0.12),
                            max(0.2, (d.x1 - d.x0) - 0.24),
                            max(0.2, (d.y1 - d.y0) - 0.24),
                            facecolor="none",
                            edgecolor=col_m,
                            linewidth=1.15,
                            alpha=0.88,
                            zorder=10,
                        )
                    )
                elif d.kind == "dummy_resistor":
                    ax.add_patch(
                        Rectangle(
                            (d.x0 + 0.12, d.y0 + 0.12),
                            max(0.2, (d.x1 - d.x0) - 0.24),
                            max(0.2, (d.y1 - d.y0) - 0.24),
                            facecolor="none",
                            edgecolor="#94a3b8",
                            linestyle=":",
                            linewidth=1.0,
                            alpha=0.85,
                            zorder=10,
                        )
                    )
        bjt_members = sorted({d.member for d in cell.devices if d.kind == "bjt" and not d.is_dummy and d.member})
        if len(bjt_members) >= 2:
            bjt_col_map = {m: ("#fbbf24" if i == 0 else "#38bdf8") for i, m in enumerate(bjt_members)}
            for d in cell.devices:
                if d.kind == "bjt" and not d.is_dummy and d.member in bjt_col_map:
                    ax.add_patch(
                        Rectangle(
                            (d.x0 + 0.20, d.y0 + 0.20),
                            max(0.4, (d.x1 - d.x0) - 0.40),
                            max(0.4, (d.y1 - d.y0) - 0.40),
                            facecolor="none",
                            edgecolor=bjt_col_map[d.member],
                            linewidth=1.25,
                            alpha=0.88,
                            zorder=10,
                        )
                    )

        if len(cell.macros) >= 2:
            for m in cell.macros:
                ax.text(
                    m.bbox.cx,
                    m.bbox.cy,
                    m.name,
                    color="#e2e8f0",
                    fontsize=7.2,
                    ha="center",
                    va="center",
                    alpha=0.72,
                    zorder=28,
                    bbox=dict(boxstyle="round,pad=0.15", facecolor="#0f172a", edgecolor="#475569", alpha=0.65, lw=0.6),
                )

        # Auto-stagger nearby pin labels vertically so badges NEVER collide visually
        placed_badges: List[Tuple[float, float]] = []
        min_dx_badge = max(bb.width * 0.085, 3.2)
        min_dy_badge = max(bb.height * 0.055, 1.8)
        for pin in cell.pins:
            ax.add_patch(
                Rectangle(
                    (pin.x0, pin.y0),
                    max(pin.x1 - pin.x0, 0.2),
                    max(pin.y1 - pin.y0, 0.2),
                    facecolor="#fef08a",
                    edgecolor="#ca8a04",
                    alpha=0.35,
                    linewidth=1.1,
                    zorder=29,
                )
            )
            lx, ly = pin.cx, pin.cy
            for px, py in placed_badges:
                if abs(lx - px) < min_dx_badge and abs(ly - py) < min_dy_badge:
                    ly += min_dy_badge if pin.cy >= bb.cy else -min_dy_badge
            placed_badges.append((lx, ly))
            ax.text(
                lx,
                ly,
                pin.name,
                color="#fef9c3",
                fontsize=8.0,
                fontweight="bold",
                ha="center",
                va="center",
                zorder=30,
                bbox=dict(boxstyle="round,pad=0.16", facecolor="#1e293b", edgecolor="#facc15", alpha=0.88, lw=0.8),
            )

    # Diagnostic overlays
    if overlay_diagnostics:
        # 1. Symmetry axis
        if cell.symmetry_axis_x is not None:
            ax.axvline(
                cell.symmetry_axis_x,
                color="#f1f5f9",
                linestyle=(0, (6, 4)),
                linewidth=1.2,
                alpha=0.72,
                zorder=31,
            )
            ax.text(
                cell.symmetry_axis_x,
                bb.y1 + pad * 0.78,
                f"Symmetry Axis X={cell.symmetry_axis_x:.2f}µm",
                color="#cbd5e1",
                fontsize=7.5,
                ha="center",
                va="bottom",
                zorder=32,
            )

        # 2. Matching group centroids
        dev_map = {d.name: d for d in cell.devices}
        for mg in cell.matching_groups:
            insts = [dev_map[dn] for dlist in mg.members.values() for dn in dlist if dn in dev_map]
            if insts:
                cx = sum(i.cx for i in insts) / len(insts)
                cy = sum(i.cy for i in insts) / len(insts)
                ax.plot(cx, cy, marker="+", color="#38bdf8", markersize=11, markeredgewidth=1.8, zorder=33)

        # 3. Fill keepouts
        for fk in cell.fill_keepouts:
            ax.add_patch(
                Rectangle(
                    (fk.x0, fk.y0),
                    fk.x1 - fk.x0,
                    fk.y1 - fk.y0,
                    facecolor="none",
                    edgecolor="#22d3ee",
                    linestyle=":",
                    linewidth=1.4,
                    zorder=32,
                )
            )

        # 4. Report violations & largest void box
        if report:
            g3 = report.gates.get("gate3_density")
            if g3 and g3.metrics.get("largest_void_bbox"):
                vx0, vy0, vx1, vy1 = g3.metrics["largest_void_bbox"]
                if (vx1 - vx0) * (vy1 - vy0) > 1e-3:
                    v_bad = g3.status == "FAIL"
                    ax.add_patch(
                        Rectangle(
                            (vx0, vy0),
                            vx1 - vx0,
                            vy1 - vy0,
                            facecolor="#ef4444" if v_bad else "none",
                            edgecolor="#ef4444" if v_bad else "#facc15",
                            alpha=0.22 if v_bad else 0.75,
                            linestyle="--",
                            linewidth=1.4,
                            zorder=34,
                        )
                    )
            for gr in report.gates.values():
                for viol in gr.violations:
                    if viol.bbox:
                        x0, y0, x1, y1 = viol.bbox
                        ax.add_patch(
                            Rectangle(
                                (x0, y0),
                                max(x1 - x0, 0.4),
                                max(y1 - y0, 0.4),
                                facecolor="#ef4444",
                                edgecolor="#fca5a5",
                                alpha=0.32,
                                linewidth=1.6,
                                zorder=36,
                            )
                        )

    ax.set_xlim(bb.x0 - pad, bb.x1 + pad)
    ax.set_ylim(bb.y0 - pad, bb.y1 + pad * 1.18)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X (µm)", color="#cbd5e1", fontsize=9)
    ax.set_ylabel("Y (µm)", color="#cbd5e1", fontsize=9)
    ax.tick_params(colors="#94a3b8", labelsize=8)
    for spine in ax.spines.values():
        spine.set_color("#334155")
    ax.grid(True, color="#1e293b", linestyle=":", linewidth=0.6, zorder=0)

    # Header title + honest discriminative quality scorecard (explicitly marks unverified Foundry stages!)
    view_tag = f" [{view_mode.upper()}" + (f" · HL:{','.join(hl_list[:4])}" if hl_list else "") + "]"
    title_str = f"{cell.name} ({pdk.name}){view_tag} — {bb.width:.2f} × {bb.height:.2f} µm ({bb.area:.1f} µm²)"
    if report:
        g3m = report.gates["gate3_density"].metrics
        foundry_drc = report.external_signoff.get("Foundry DRC (Magic / Calibre)", "NOT RUN")
        foundry_pex = report.external_signoff.get("Distributed PEX + Full-PVT/MC Post-Sim", "NOT RUN")
        ext_tag = "Foundry: VERIFIED" if (foundry_drc == "PASS" and foundry_pex == "PASS") else f"Calibre/PEX: {foundry_drc}"
        sub_l1 = (
            f"{report.verification_level} | Quality: {report.quality_score:.1f}/100 | "
            f"DevFP: {g3m['device_footprint_ratio_pct']:.1f}% | DevVoid: {g3m.get('device_only_void_ratio', g3m['largest_void_ratio'])*100:.1f}%"
        )
        sub_l2 = f"IntDRC: {len(report.gates['gate1_drc'].violations)} | {ext_tag} | SHA: {report.layout_sha256[:8]}"
        if fig_w < 11.4:
            full_title = f"{title_str}\n{sub_l1}\n{sub_l2}"
            title_fs = 8.2
        else:
            full_title = f"{title_str}\n{sub_l1} | {sub_l2}"
            title_fs = 8.8
        title_color = "#4ade80" if report.verification_level != "FAIL" else "#f87171"
        fig.suptitle(full_title, color=title_color, fontsize=title_fs, fontweight="bold", y=0.985)
    else:
        fig.suptitle(title_str, color="#f8fafc", fontsize=10.0, fontweight="bold", y=0.97)

    # Clean side legend using actual PDK layer names (e.g. AA/GT/SN/SP/M1..M6 for smic18mmrf, never leaking SKY130 LI1!)
    legend_handles = []
    seen_labels = set()
    for lyr in ("DNW", "NW", "NSDM", "PSDM", "DIFF", "TAP", "POLY", "RESID", "LI1", "M1", "M2", "M3", "MIM", "M4", "M5", "M6"):
        if lyr in layers_present:
            fc, ec, alpha, _ = LAYER_STYLES[lyr]
            vname = str(pdk.layers.get(lyr, {}).get("virtuoso_name", lyr))
            lbl = vname if vname == lyr else f"{vname} ({lyr})"
            if lyr == "TAP" and vname == str(pdk.layers.get("DIFF", {}).get("virtuoso_name", "")):
                lbl = f"{vname} (Tap)"
            if lbl not in seen_labels:
                seen_labels.add(lbl)
                legend_handles.append(Patch(facecolor=fc, edgecolor=ec, alpha=min(0.95, alpha + 0.2), label=lbl))
    legend_handles.append(Patch(facecolor="#f8fafc", edgecolor="#0f172a", label="Via Cuts"))
    if overlay_diagnostics and cell.symmetry_axis_x is not None:
        legend_handles.append(Patch(facecolor="none", edgecolor="#f1f5f9", linestyle="--", label="Symmetry Axis"))
    for hn in hl_list:
        ly_str = "/".join(sorted(hl_net_lyrs.get(hn) or []))
        lbl_h = f"HL {hn} ({hl_net_len[hn]:.1f}µm {ly_str})"
        legend_handles.append(Patch(facecolor=hl_colors[hn], edgecolor="#ffffff", alpha=0.92, label=lbl_h))

    leg = ax.legend(
        handles=legend_handles,
        loc="upper left",
        bbox_to_anchor=(1.02, 1.0),
        frameon=True,
        facecolor="#0f172a",
        edgecolor="#334155",
        fontsize=8,
        labelcolor="#e2e8f0",
        title="Layer Stack" if not hl_list else "Stack & Highlights",
        title_fontsize=8.5,
    )
    leg.get_title().set_color("#94a3b8")

    plt.tight_layout(rect=(0.0, 0.0, 1.0, 0.93 if (report and fig_w < 11.4) else 0.96))
    fig.savefig(out, dpi=dpi, facecolor=fig.get_facecolor())
    plt.close(fig)
    return out


def render_inspection_suite(
    cell: LayoutCell,
    pdk: PDKProfile,
    out_dir: str | Path,
    report: Optional[SignoffReport] = None,
    highlight_nets: Optional[Sequence[str]] = None,
    dpi: int = 160,
) -> Dict[str, Path]:
    """Generate the 4 standardized analog layout review views (+ optional critical-net highlight view)."""
    od = Path(out_dir)
    od.mkdir(parents=True, exist_ok=True)
    outputs: Dict[str, Path] = {}
    specs = [
        ("full", "01_full.png", True, None),
        ("front_end", "02_front_end.png", False, None),
        ("routing", "03_routing.png", True, None),
        ("power_iso", "04_power_iso.png", True, None),
    ]
    for vm, fname, ov, hl in specs:
        outputs[vm] = render_layout(
            cell, pdk, od / fname,
            report=report, overlay_diagnostics=ov, dpi=dpi, view_mode=vm, highlight_nets=hl,
        )
    if highlight_nets:
        outputs["highlight"] = render_layout(
            cell, pdk, od / "05_highlight_critical.png",
            report=report, overlay_diagnostics=False, dpi=dpi, view_mode="routing", highlight_nets=highlight_nets,
        )
    return outputs
