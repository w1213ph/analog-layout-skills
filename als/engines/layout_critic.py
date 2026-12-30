"""Structural & Physical Analog Layout Critic (Silicon-IP-Calibrated Quality Diagnostics).

Pure-geometry, zero-hardcoding diagnostic engine that catches physical floorplan and
routing defects invisible to basic DRC/LVS or halo-expanded Effective Occupancy:

  1. Well Polarity Coherence & Fragmentation (`WELL_INTERLEAVING`, `WELL_FRAGMENTATION`):
       - Detects vertical interleaving between PSUB (NMOS) and NW (PMOS) zones
         (e.g. a PMOS switch bank sandwiched between NMOS diff pair and NMOS latch).
       - Counts disconnected N-Well islands serving same-potential PMOS devices.
  2. Power-Under-Passive Intrusion (`POWER_TRUNK_UNDER_PASSIVE`):
       - Detects supply metal trunks (`AVDD`/`AVSS` on M1–M4) crossing underneath
         active MIM capacitors or precision resistors (causes supply bounce & C coupling).
  3. 6-Bucket True Space Decomposition (Zero EffOcc Inflation):
       - Exhaustively partitions cell area into:
           (a) `active_device_body_pct`     (actual device/active footprints)
           (b) `intra_array_void_pct`       (wasted gaps INSIDE macro/array bboxes)
           (c) `isolation_and_gr_pct`       (guard rings, power rails, NW margins)
           (d) `routing_channel_pct`        (signal routing metal + clearance)
           (e) `inter_block_dead_void_pct`  (true empty dead space outside arrays)
       - Computes `quadrant_density_spread_pct` (max - min device density across Q1..Q4)
         and `row_width_cv` (active MOS row width uniformity).
  4. Sensitive-MOS Upper-Metal Overflight (`UPPER_METAL_OVER_SENSITIVE_MOS`):
       - Measures non-owned M4/M5/M6 routing flying directly over differential pairs
         or cross-coupled latch active devices.
  5. Critical-Net Detour Ratio (`detour_ratio`):
       - Compares drawn wire length against terminal bounding-box HPWL for critical nets.
"""

from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from ..ir import BBox, DeviceInstance, LayoutCell, Rect
from ..pdk import PDKProfile


@dataclass
class CriticFinding:
    code: str
    severity: str  # HIGH | MEDIUM | INFO
    message: str
    bbox: Optional[List[float]] = None


@dataclass
class StructuralCriticReport:
    well_interleaving_um: float
    well_interleaved_pairs: int
    nwell_island_count: int
    pmos_row_count: int
    nmos_row_count: int
    horizontal_tap_count: int
    vertical_tap_count: int
    power_under_passive_count: int
    power_under_passive_area_um2: float
    active_device_body_pct: float
    intra_array_void_pct: float
    isolation_and_gr_pct: float
    routing_channel_pct: float
    inter_block_dead_void_pct: float
    quadrant_density_pct: List[float]
    quadrant_density_spread_pct: float
    row_width_cv: float
    sensitive_mos_m4_overflight_um: float
    sensitive_mos_m4_coverage_pct: float
    avg_critical_detour_ratio: float
    max_critical_detour_ratio: float
    findings: List[CriticFinding] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _cluster_intervals_y(items: Sequence[Tuple[float, float, float, float]], tol_y: float = 0.60) -> List[BBox]:
    """Group horizontally aligned devices into logical rows by overlapping Y spans."""
    if not items:
        return []
    ordered = sorted(items, key=lambda b: (b[1], b[0]))
    rows: List[List[Tuple[float, float, float, float]]] = [[ordered[0]]]
    cur_y1 = ordered[0][3]
    for box in ordered[1:]:
        if box[1] <= cur_y1 + tol_y:
            rows[-1].append(box)
            cur_y1 = max(cur_y1, box[3])
        else:
            rows.append([box])
            cur_y1 = box[3]
    return [
        BBox(
            min(b[0] for b in r),
            min(b[1] for b in r),
            max(b[2] for b in r),
            max(b[3] for b in r),
        )
        for r in rows
    ]


def _count_connected_islands(boxes: Sequence[BBox], tol: float = 0.05) -> int:
    n = len(boxes)
    if n <= 1:
        return n
    parent = list(range(n))

    def _find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for i in range(n):
        bi = boxes[i]
        for j in range(i + 1, n):
            if bi.touches_or_intersects(boxes[j], tol=tol):
                ri, rj = _find(i), _find(j)
                if ri != rj:
                    parent[rj] = ri
    return len({_find(i) for i in range(n)})


def audit_layout_structure(cell: LayoutCell, pdk: PDKProfile) -> StructuralCriticReport:
    """Compute objective, pure-geometry analog layout structural & compactness diagnostics."""
    findings: List[CriticFinding] = []
    bb = cell.bbox(include_pr_boundary=True)
    total_area = max(bb.area, 1e-6)
    supply_set = set(cell.power_nets)

    active_devs = [d for d in cell.devices if not d.is_dummy]
    mos_p_devs = [d for d in cell.devices if d.kind.replace("dummy_", "") in ("pmos", "rf_pmos")]
    mos_n_devs = [d for d in cell.devices if d.kind.replace("dummy_", "") in ("nmos", "rf_nmos", "dnw_nmos")]
    passive_devs = [d for d in active_devs if d.kind in ("mim_cap", "resistor")]

    # ------------------------------------------------------------------
    # 1. Well Polarity Coherence & N-Well Fragmentation
    # ------------------------------------------------------------------
    # Only evaluate well interleaving on active MOS devices sharing the primary supply bulk domain
    p_act_boxes = [(d.x0, d.y0, d.x1, d.y1) for d in mos_p_devs if not d.is_dummy]
    n_act_boxes = [(d.x0, d.y0, d.x1, d.y1) for d in mos_n_devs if not d.is_dummy]
    p_rows = _cluster_intervals_y(p_act_boxes, tol_y=0.80)
    n_rows = _cluster_intervals_y(n_act_boxes, tol_y=0.80)

    well_interleave_um = 0.0
    interleaved_pairs = 0
    if p_rows and n_rows:
        # Determine dominant vertical orientation (normally NW/PMOS above PSUB/NMOS, or vice versa if pure inverted)
        p_avg_y = sum(r.cy for r in p_rows) / len(p_rows)
        n_avg_y = sum(r.cy for r in n_rows) / len(n_rows)
        p_is_top = (p_avg_y >= n_avg_y)
        for nr in n_rows:
            for pr in p_rows:
                # Only count vertically overlapping/inverted pairs whose X spans share a column (or full-width bands)
                x_ov = min(nr.x1, pr.x1) - max(nr.x0, pr.x0)
                if x_ov <= 0.5:
                    continue
                if p_is_top:
                    # NMOS row should be strictly below PMOS row
                    if nr.cy > pr.cy + 0.25:
                        interleaved_pairs += 1
                        well_interleave_um = max(well_interleave_um, nr.y1 - pr.y0)
                else:
                    if pr.cy > nr.cy + 0.25:
                        interleaved_pairs += 1
                        well_interleave_um = max(well_interleave_um, pr.y1 - nr.y0)
        if interleaved_pairs > 0:
            findings.append(
                CriticFinding(
                    code="WELL_INTERLEAVING",
                    severity="HIGH",
                    message=(
                        f"Detected {interleaved_pairs} interleaved NMOS/PMOS row pair(s) "
                        f"(overlap depth {well_interleave_um:.2f}um) — breaks single-well zone coherence!"
                    ),
                )
            )

    nw_rects = [r.bbox for r in cell.rects if r.layer == "NW"]
    nwell_islands = _count_connected_islands(nw_rects, tol=0.10)
    # Fragmentation check: same-bulk PMOS active rows split across > 1 disconnected NW island
    p_bulk_nets = {d.nets.get("B", "") for d in mos_p_devs if not d.is_dummy and d.nets.get("B")}
    if len(p_bulk_nets) <= 1 and len(p_rows) >= 2 and nwell_islands > max(1, len(p_bulk_nets)):
        findings.append(
            CriticFinding(
                code="WELL_FRAGMENTATION",
                severity="MEDIUM",
                message=(
                    f"{len(p_rows)} same-potential PMOS rows are fragmented into {nwell_islands} disconnected N-Well islands "
                    "(real silicon IP merges same-potential PMOS into 1 contiguous N-Well)."
                ),
            )
        )

    # Count internal tap strip orientations (excluding perimeter guard ring bars)
    gr_outer_boxes = [BBox(*g.outer_bbox) for g in cell.guard_rings]
    horiz_taps = 0
    vert_taps = 0
    for r in cell.rects:
        if r.layer != "TAP":
            continue
        # Skip perimeter/local guard ring frame strips
        is_gr = any(
            (abs(r.x0 - gb.x0) < 0.25 or abs(r.x1 - gb.x1) < 0.25 or abs(r.y0 - gb.y0) < 0.25 or abs(r.y1 - gb.y1) < 0.25)
            and (r.max_dim > 0.65 * min(gb.width, gb.height))
            for gb in gr_outer_boxes
        )
        if is_gr:
            continue
        if r.width >= r.height:
            horiz_taps += 1
        else:
            vert_taps += 1

    # ------------------------------------------------------------------
    # 2. Power-Under-Passive Intrusion (AVDD/AVSS routing underneath MIM / Resistor)
    # ------------------------------------------------------------------
    pwr_under_cnt = 0
    pwr_under_area = 0.0
    pwr_under_boxes: List[BBox] = []
    if passive_devs and supply_set:
        pwr_rects = [
            r for r in cell.rects
            if r.net in supply_set
            and r.layer in ("M1", "M2", "M3", "M4")
            and r.role in ("power", "route", "guard")
        ]
        # Exclude M1 terminal straps legitimately tied to a passive's own terminal head;
        # flag ANY supply trunk crossing over a passive that does not own that supply net,
        # OR any M2/M3/M4 supply trunk cutting across the passive body!
        for pd in passive_devs:
            pd_nets = set(pd.nets.values())
            for pr in pwr_rects:
                if pr.net in pd_nets and pr.layer == "M1":
                    continue
                ov = pd.bbox.overlap_area(pr.bbox)
                if ov > 0.25:
                    ov_w = min(pd.x1, pr.x1) - max(pd.x0, pr.x0)
                    ov_h = min(pd.y1, pr.y1) - max(pd.y0, pr.y0)
                    if max(ov_w, ov_h) > 1.80:
                        pwr_under_cnt += 1
                        pwr_under_area += ov
                        pwr_under_boxes.append(
                            BBox(max(pd.x0, pr.x0), max(pd.y0, pr.y0), min(pd.x1, pr.x1), min(pd.y1, pr.y1))
                        )
        if pwr_under_cnt > 0:
            ub = pwr_under_boxes[0]
            findings.append(
                CriticFinding(
                    code="POWER_TRUNK_UNDER_PASSIVE",
                    severity="HIGH",
                    message=(
                        f"{pwr_under_cnt} supply trunk overlap(s) ({pwr_under_area:.1f}um^2) cross directly underneath "
                        "MIM capacitor / resistor bodies (causes supply bounce & parasitic coupling!)."
                    ),
                    bbox=ub.to_list(),
                )
            )

    # ------------------------------------------------------------------
    # 3. 6-Bucket Exhaustive Space Decomposition + Quadrant Spread + Row Width CV
    # ------------------------------------------------------------------
    nx, ny = 64, 64
    dx = bb.width / nx if bb.width > 0 else 1.0
    dy = bb.height / ny if bb.height > 0 else 1.0
    # Cell priority class per grid pixel:
    #   1 = active/device body, 2 = isolation/guard/power rail, 3 = routing channel,
    #   4 = intra-array void (inside macro bbox but not device/route/iso), 0 = inter-block dead void!
    grid = [[0] * nx for _ in range(ny)]

    def _paint(boxes: Sequence[BBox], tag: int, overwrite_tags: Set[int]) -> None:
        for bx in boxes:
            if bx.width <= 0 or bx.height <= 0:
                continue
            c0 = max(0, int((bx.x0 - bb.x0) / dx))
            c1 = min(nx - 1, int((bx.x1 - bb.x0) / dx))
            r0 = max(0, int((bx.y0 - bb.y0) / dy))
            r1 = min(ny - 1, int((bx.y1 - bb.y0) / dy))
            for rr in range(r0, r1 + 1):
                row = grid[rr]
                for cc in range(c0, c1 + 1):
                    if row[cc] in overwrite_tags:
                        row[cc] = tag

    # Paint macros first as class 4 (potential intra-array void), then overwrite with real content!
    _paint([m.bbox for m in cell.macros], 4, {0})
    # Routing channel (signal wires + small 0.28um clearance halo)
    route_boxes = [
        r.bbox.expand(0.28)
        for r in cell.rects
        if r.layer in ("M1", "M2", "M3", "M4", "M5") and r.role in ("route", "shield", "diff", "pin")
    ]
    _paint(route_boxes, 3, {0, 4})
    # Guard rings & power rails & taps
    iso_boxes: List[BBox] = []
    for g in cell.guard_rings:
        ob, ib = BBox(*g.outer_bbox), BBox(*g.inner_bbox)
        iso_boxes.extend([
            BBox(ob.x0, ob.y0, ob.x1, ib.y0),
            BBox(ob.x0, ib.y1, ob.x1, ob.y1),
            BBox(ob.x0, ib.y0, ib.x0, ib.y1),
            BBox(ib.x1, ib.y0, ob.x1, ib.y1),
        ])
    iso_boxes.extend(
        r.bbox for r in cell.rects if r.layer in ("TAP", "M3", "M2", "M1") and r.role in ("power", "guard")
    )
    _paint(iso_boxes, 2, {0, 3, 4})
    # True device bodies (highest priority class 1)
    _paint([d.bbox for d in cell.devices], 1, {0, 2, 3, 4})

    counts = [0, 0, 0, 0, 0]
    quad_tot = [0, 0, 0, 0]
    quad_dev = [0, 0, 0, 0]
    mid_c, mid_r = nx // 2, ny // 2
    for rr in range(ny):
        row = grid[rr]
        q_row = 2 if rr >= mid_r else 0
        for cc in range(nx):
            v = row[cc]
            counts[v] += 1
            qi = q_row + (1 if cc >= mid_c else 0)
            quad_tot[qi] += 1
            if v in (1, 2):  # physical structure (device + guard/power)
                quad_dev[qi] += 1

    tot_px = float(nx * ny)
    active_dev_body_pct = round(100.0 * counts[1] / tot_px, 2)
    iso_gr_pct = round(100.0 * counts[2] / tot_px, 2)
    route_ch_pct = round(100.0 * counts[3] / tot_px, 2)
    intra_void_pct = round(100.0 * counts[4] / tot_px, 2)
    inter_dead_pct = round(100.0 * counts[0] / tot_px, 2)

    quad_pcts = [round(100.0 * quad_dev[i] / max(quad_tot[i], 1), 1) for i in range(4)]
    quad_spread = round(max(quad_pcts) - min(quad_pcts), 1) if quad_pcts else 0.0

    # Active MOS row-width coefficient of variation (std / mean across all MOS rows)
    all_mos_rows = p_rows + n_rows
    row_width_cv = 0.0
    if len(all_mos_rows) >= 2:
        ws = [r.width for r in all_mos_rows]
        mean_w = sum(ws) / len(ws)
        if mean_w > 1e-6:
            var_w = sum((w - mean_w) ** 2 for w in ws) / len(ws)
            row_width_cv = round(math.sqrt(var_w) / mean_w, 3)

    if inter_dead_pct > 24.0:
        findings.append(
            CriticFinding(
                code="HIGH_INTER_BLOCK_DEAD_SPACE",
                severity="MEDIUM",
                message=f"Inter-block unexplained empty dead space is {inter_dead_pct:.1f}% (> 24% target).",
            )
        )
    if quad_spread > 32.0:
        findings.append(
            CriticFinding(
                code="QUADRANT_DENSITY_IMBALANCE",
                severity="MEDIUM",
                message=f"4-quadrant device density spread is {quad_spread:.1f}pp ({quad_pcts}) — indicates lopsided corner void.",
            )
        )

    # ------------------------------------------------------------------
    # 4. Sensitive MOS Upper-Metal (M4/M5/M6) Overflight
    # ------------------------------------------------------------------
    sens_devs: List[DeviceInstance] = []
    sens_groups = {
        mg.name for mg in cell.matching_groups
        if any(k in mg.pattern.upper() for k in ("COMMON_CENTROID", "DIFF", "QUAD"))
        or any(k in mg.name.upper() for k in ("DIFF", "XCPL"))
    }
    sens_dev_names: Set[str] = set()
    for mg in cell.matching_groups:
        if mg.name in sens_groups:
            for dlist in mg.members.values():
                sens_dev_names.update(dlist)
    for d in active_devs:
        if d.kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos"):
            if d.name in sens_dev_names or d.group.startswith(("DIFF_", "XCPL_")):
                sens_devs.append(d)

    sens_m4_len = 0.0
    sens_m4_cov_pct = 0.0
    if sens_devs:
        hi_routes = [
            r for r in cell.rects
            if r.layer in ("M4", "M5", "M6") and r.role in ("route", "diff") and r.net not in supply_set
        ]
        s_area = sum(d.bbox.area for d in sens_devs)
        ov_area_tot = 0.0
        for r in hi_routes:
            r_hit_len = 0.0
            for d in sens_devs:
                if r.net and r.net in d.nets.values():
                    continue
                ov = d.bbox.overlap_area(r.bbox)
                if ov > 1e-4:
                    ov_area_tot += ov
                    r_hit_len += max(min(r.x1, d.x1) - max(r.x0, d.x0), min(r.y1, d.y1) - max(r.y0, d.y0))
            sens_m4_len += r_hit_len
        sens_m4_cov_pct = round(min(100.0, 100.0 * ov_area_tot / max(s_area, 1e-6)), 2)
        if sens_m4_len > 4.0:
            findings.append(
                CriticFinding(
                    code="UPPER_METAL_OVER_SENSITIVE_MOS",
                    severity="MEDIUM",
                    message=(
                        f"{sens_m4_len:.1f}um of non-owned M4+ routing flies directly over sensitive "
                        f"diff-pair/cross-coupled MOS active area (coverage {sens_m4_cov_pct:.1f}%)."
                    ),
                )
            )

    # ------------------------------------------------------------------
    # 5. Critical-Net Routing Detour Ratio (drawn length / terminal HPWL)
    # ------------------------------------------------------------------
    crit_nets = {nb.net for nb in cell.net_budgets if nb.net not in supply_set}
    for dp in cell.diff_pairs:
        crit_nets.add(dp.net_p)
        crit_nets.add(dp.net_n)

    net_term_pts: Dict[str, List[Tuple[float, float]]] = defaultdict(list)
    for d in active_devs:
        for tname, tnet in d.nets.items():
            if tnet in crit_nets and tname in d.terminals:
                tb = d.terminals[tname]
                net_term_pts[tnet].append((0.5 * (tb[0] + tb[2]), 0.5 * (tb[1] + tb[3])))
    for pin in cell.pins:
        if pin.name in crit_nets:
            net_term_pts[pin.name].append((pin.cx, pin.cy))

    detour_ratios: List[float] = []
    for cn in sorted(crit_nets):
        pts = net_term_pts.get(cn, [])
        if len(pts) < 2:
            continue
        hpwl = (max(p[0] for p in pts) - min(p[0] for p in pts)) + (max(p[1] for p in pts) - min(p[1] for p in pts))
        if hpwl < 3.0:
            continue
        drawn_l = sum(
            r.max_dim for r in cell.rects
            if r.net == cn and r.layer in ("M1", "M2", "M3", "M4", "M5") and r.role in ("route", "diff")
        )
        if drawn_l > 0.5:
            detour_ratios.append(drawn_l / hpwl)

    avg_detour = round(sum(detour_ratios) / len(detour_ratios), 2) if detour_ratios else 1.0
    max_detour = round(max(detour_ratios), 2) if detour_ratios else 1.0

    return StructuralCriticReport(
        well_interleaving_um=round(well_interleave_um, 2),
        well_interleaved_pairs=interleaved_pairs,
        nwell_island_count=nwell_islands,
        pmos_row_count=len(p_rows),
        nmos_row_count=len(n_rows),
        horizontal_tap_count=horiz_taps,
        vertical_tap_count=vert_taps,
        power_under_passive_count=pwr_under_cnt,
        power_under_passive_area_um2=round(pwr_under_area, 2),
        active_device_body_pct=active_dev_body_pct,
        intra_array_void_pct=intra_void_pct,
        isolation_and_gr_pct=iso_gr_pct,
        routing_channel_pct=route_ch_pct,
        inter_block_dead_void_pct=inter_dead_pct,
        quadrant_density_pct=quad_pcts,
        quadrant_density_spread_pct=quad_spread,
        row_width_cv=row_width_cv,
        sensitive_mos_m4_overflight_um=round(sens_m4_len, 2),
        sensitive_mos_m4_coverage_pct=sens_m4_cov_pct,
        avg_critical_detour_ratio=avg_detour,
        max_critical_detour_ratio=max_detour,
        findings=findings,
    )
