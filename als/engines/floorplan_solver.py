"""Engine 4 — General 2D Soft-Module Shape-Curve & Symmetry-Constrained Floorplan Solver.

Zero circuit-specific hardcoding! Operates strictly on `TopologyAnalysis` (Engine 3)
and `PDKProfile` to automatically discover, optimize, and rank genuinely distinct 2D
analog floorplans for ANY unseen circuit (OTA, Bandgap, LDO, Comparator, Folded-Cascode,
PPF slice, TIA, etc.):

  * Discrete Soft-Module Shape Curves:
      Every functional block (MOS array, resistor bank, capacitor bank, BJT array,
      auxiliary block) exposes legal `(width, height, fold_config)` variants preserving
      exact electrical W/L/R/C/matching — eliminating 1D ultra-wide resistor strips and
      tall skinny aspect-ratio towers.
  * Multi-Family 2D Candidate Search (Slicing Tree + Simulated Annealing):
      1. `SYMMETRIC_SPINE_WING`      — Active well-grouped core on X=0 + height-matched wings
      2. `SINGLE_SIDE_PASSIVE_FLOW`  — Quiet inputs opposite single-side concentrated passive/output
      3. `SLICING_INTERLOCK_SA`      — General 2D H/V slicing tree + SA optimizing shape-curve interlock
  * In-the-Loop Multi-Objective Physics Cost Function:
      Jointly optimizes Area, Device-Only Void Ratio, Aspect Ratio (~0.75–1.45),
      Sensitivity-Weighted HPWL (5x on high-Z & differential nets), Symmetry Axis
      Alignment, Output-to-Input Spatial Separation, and Adjacent Block Height Matching.
"""

from __future__ import annotations

import math
import random
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..ir import BBox
from ..pdk import PDKProfile
from ..primitives import mos_unit_footprint
from .topology_analyzer import FunctionalBlock, TopologyAnalysis


@dataclass
class SoftVariant:
    """One legal geometric folding option on a block's discrete shape curve."""

    variant_id: str
    width_um: float
    height_um: float
    rows: int
    cols: int
    orient: str = "R0"  # R0 | R90
    unit_w_um: float = 0.0
    unit_h_um: float = 0.0
    sd_shared: bool = False
    split_twin_wings: bool = False  # True -> split evenly into L + R mirrored wings


@dataclass
class PlacedBlock:
    block_id: str
    block_type: str
    flavor: str
    well_domain: str
    x0: float
    y0: float
    x1: float
    y1: float
    variant: SoftVariant
    symmetry_axis_x: Optional[float] = None
    wing_side: str = "center"  # center | left | right | top | bottom
    nets: List[str] = field(default_factory=list)
    devices: List[str] = field(default_factory=list)

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x0 + self.x1)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y0 + self.y1)

    @property
    def width(self) -> float:
        return max(0.0, self.x1 - self.x0)

    @property
    def height(self) -> float:
        return max(0.0, self.y1 - self.y0)


@dataclass
class FloorplanCandidate:
    name: str
    family: str
    placed_blocks: List[PlacedBlock]
    core_bbox: BBox
    outer_bbox: BBox  # includes decoupled power rails + 1.4um continuous-contact guard ring
    symmetry_axis_x: float
    metrics: Dict[str, float]
    total_cost: float
    power_rails: Dict[str, List[float]] = field(default_factory=dict)
    isolation_bars: List[Dict[str, Any]] = field(default_factory=list)
    rejected_reason: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "family": self.family,
            "symmetry_axis_x": round(self.symmetry_axis_x, 4),
            "core_bbox": self.core_bbox.to_list(),
            "outer_bbox": self.outer_bbox.to_list(),
            "metrics": {k: round(v, 4) for k, v in self.metrics.items()},
            "total_cost": round(self.total_cost, 4),
            "rejected_reason": self.rejected_reason,
            "power_rails": self.power_rails,
            "isolation_bars": self.isolation_bars,
            "placed_blocks": [
                {
                    "block_id": pb.block_id,
                    "block_type": pb.block_type,
                    "flavor": pb.flavor,
                    "well_domain": pb.well_domain,
                    "bbox": pb.bbox.to_list(),
                    "wing_side": pb.wing_side,
                    "variant": asdict(pb.variant),
                    "nets": pb.nets,
                    "devices": pb.devices,
                }
                for pb in self.placed_blocks
            ],
        }


def build_shape_curve(blk: FunctionalBlock, pdk: PDKProfile) -> List[SoftVariant]:
    """Build the legal discrete Pareto shape curve for any Engine-3 FunctionalBlock."""
    variants: List[SoftVariant] = []
    seen_wh: Set[Tuple[int, int, bool]] = set()

    def _add(vid: str, w: float, h: float, rows: int, cols: int, orient: str = "R0",
             uw: float = 0.0, uh: float = 0.0, sd: bool = False, twin: bool = False) -> None:
        w = pdk.snap_up(max(w, 0.5))
        h = pdk.snap_up(max(h, 0.5))
        key = (int(round(w * 2)), int(round(h * 2)), twin)
        if key in seen_wh:
            return
        seen_wh.add(key)
        variants.append(SoftVariant(vid, w, h, rows, cols, orient, round(uw, 4), round(uh, 4), sd, twin))

    if blk.flavor in ("nmos", "pmos"):
        fw = float(blk.unit_params.get("fw_um", 2.0))
        l_um = float(blk.unit_params.get("l_um", 0.5))
        nf = max(1, int(round(blk.unit_params.get("nf", 2))))
        n_active = max(1, sum(blk.ratios.values()) if blk.ratios else len(blk.devices))
        n_dum_per_row = 2 if blk.requires_dummies else 0

        # Explore legal row counts (1, 2, 3) preserving symmetry & matching
        cand_rows = [1]
        if n_active >= 4 and n_active % 2 == 0:
            cand_rows.append(2)
        if n_active >= 6 and n_active % 3 == 0:
            cand_rows.append(3)
        if blk.block_type == "current_mirror" and n_active == 9:
            cand_rows.append(3)

        # Also explore legal finger folding (keeping exact W_eff = fw * nf!)
        fold_opts = [(fw, nf)]
        if fw >= 3.2 and nf <= 4 and blk.block_type not in ("diff_pair",):
            fold_opts.append((round(fw * 0.5, 3), nf * 2))
        elif fw <= 2.5 and nf >= 4 and (nf % 2 == 0):
            fold_opts.append((round(fw * 2.0, 3), nf // 2))

        for fw_c, nf_c in fold_opts:
            uw, uh = mos_unit_footprint(pdk, blk.flavor, fw_c, l_um, nf_c)
            # S/D sharing compresses unit horizontal pitch by ~22-30%
            pitch_x = pdk.snap_up(uw * 0.74) if blk.sd_sharing else pdk.snap_up(uw + 0.55)
            row_gap = 1.65
            for r in cand_rows:
                cols_act = int(math.ceil(n_active / r))
                cols_tot = cols_act + n_dum_per_row
                # Add symmetric STI gap for PAIRED_ZERO_LOD_ABBA
                sti_extra = 1.20 if blk.matching_policy == "PAIRED_ZERO_LOD_ABBA" else 0.0
                w = pdk.snap_up(cols_tot * pitch_x + (uw - pitch_x) + sti_extra)
                h = pdk.snap_up(r * uh + (r - 1) * row_gap)
                _add(f"mos_r{r}c{cols_tot}_nf{nf_c}", w, h, r, cols_tot, "R0", uw, uh, blk.sd_sharing, False)

    elif blk.flavor == "resistor":
        uw = float(blk.unit_params.get("unit_w_um", 2.0))
        ul = float(blk.unit_params.get("unit_l_um", 10.0))
        n_act = max(1, int(blk.unit_params.get("total_units", len(blk.devices))))
        n_tot = n_act + (2 if blk.requires_dummies else 0)
        pitch_w = uw + 0.90
        pitch_l = ul + 2.40
        # Explore ALL reasonable 2D folded (rows, cols) in BOTH R0 (vertical strips) and R90 (horizontal strips)!
        for r in range(1, min(n_tot, 8) + 1):
            c = int(math.ceil(n_tot / r))
            if r > 1 and (r * c - n_tot) > max(2, n_tot // 4):
                continue
            # R0: strips vertical (each strip W=pitch_w, H=pitch_l)
            w_r0 = pdk.snap_up(c * pitch_w + 0.80)
            h_r0 = pdk.snap_up(r * pitch_l + (r - 1) * 1.20)
            _add(f"res_R0_{r}x{c}", w_r0, h_r0, r, c, "R0", uw, ul)
            # R90: strips horizontal (each strip W=pitch_l, H=pitch_w)
            w_r90 = pdk.snap_up(r * pitch_l + (r - 1) * 1.20)
            h_r90 = pdk.snap_up(c * pitch_w + 0.80)
            _add(f"res_R90_{c}x{r}", w_r90, h_r90, c, r, "R90", ul, uw)

    elif blk.flavor == "capacitor":
        uw = float(blk.unit_params.get("unit_w_um", 8.0)) + 1.46  # include MIM guard/enclosure
        ul = float(blk.unit_params.get("unit_l_um", 18.0)) + 5.92
        n_tot = max(1, int(blk.unit_params.get("total_units", len(blk.devices))))
        gap_x = 2.60  # MTT2 thick top-metal spacing safe
        gap_y = 2.60
        for r in range(1, min(n_tot, 6) + 1):
            c = int(math.ceil(n_tot / r))
            if r * c != n_tot and n_tot <= 8:
                continue
            w = pdk.snap_up(c * uw + (c - 1) * gap_x)
            h = pdk.snap_up(r * ul + (r - 1) * gap_y)
            _add(f"cap_single_{r}x{c}", w, h, r, c, "R0", uw, ul, False, False)
            # Also offer rotated orientation if rectangular
            if abs(uw - ul) > 1.0:
                wr = pdk.snap_up(c * ul + (c - 1) * gap_x)
                hr = pdk.snap_up(r * uw + (r - 1) * gap_y)
                _add(f"cap_singleR90_{r}x{c}", wr, hr, r, c, "R90", ul, uw, False, False)
        # Also offer split twin wings (each wing holds n_tot/2) when even!
        if n_tot >= 2 and n_tot % 2 == 0:
            half = n_tot // 2
            for r in range(1, min(half, 4) + 1):
                if half % r != 0:
                    continue
                c = half // r
                w_wing = pdk.snap_up(c * uw + (c - 1) * gap_x)
                h_wing = pdk.snap_up(r * ul + (r - 1) * gap_y)
                _add(f"cap_twin_{r}x{c}", w_wing, h_wing, r, c, "R0", uw, ul, False, True)

    elif blk.flavor == "bjt":
        uw = float(blk.unit_params.get("unit_w_um", 8.0))
        uh = float(blk.unit_params.get("unit_h_um", 8.0))
        n_tot = max(1, int(blk.unit_params.get("total_units", len(blk.devices))))
        pitch = 1.20
        for r in range(1, min(n_tot, 6) + 1):
            c = int(math.ceil(n_tot / r))
            if r * c - n_tot > 1:
                continue
            w = pdk.snap_up(c * uw + (c - 1) * pitch)
            h = pdk.snap_up(r * uh + (r - 1) * pitch)
            _add(f"bjt_{r}x{c}", w, h, r, c, "R0", uw, uh)

    else:
        _add("misc_1x1", 8.0, 6.0, 1, 1)

    if not variants:
        _add("fallback_1x1", 6.0, 6.0, 1, 1)
    return variants


def _compute_device_only_void_ratio(placed: Sequence[PlacedBlock], core_bb: BBox, grid_n: int = 24) -> float:
    """Compute exact 2D largest empty rectangular void fraction (device-only, ignoring wires!)."""
    if core_bb.area <= 1e-6 or not placed:
        return 1.0
    dx = core_bb.width / grid_n
    dy = core_bb.height / grid_n
    occ = [[False] * grid_n for _ in range(grid_n)]
    for pb in placed:
        i0 = max(0, int((pb.x0 - core_bb.x0) / max(dx, 1e-9)))
        i1 = min(grid_n - 1, int((pb.x1 - core_bb.x0) / max(dx, 1e-9)))
        j0 = max(0, int((pb.y0 - core_bb.y0) / max(dy, 1e-9)))
        j1 = min(grid_n - 1, int((pb.y1 - core_bb.y0) / max(dy, 1e-9)))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                occ[j][i] = True

    # Largest empty rectangle via histogram stack algorithm (O(N^2))
    heights = [0] * grid_n
    max_empty_cells = 0
    empty_total = 0
    for j in range(grid_n):
        for i in range(grid_n):
            if occ[j][i]:
                heights[i] = 0
            else:
                heights[i] += 1
                empty_total += 1
        stack: List[int] = []
        for i in range(grid_n + 1):
            cur_h = heights[i] if i < grid_n else 0
            while stack and heights[stack[-1]] > cur_h:
                h = heights[stack.pop()]
                w = i if not stack else i - stack[-1] - 1
                max_empty_cells = max(max_empty_cells, h * w)
            stack.append(i)
    return max_empty_cells / float(grid_n * grid_n)


def _evaluate_candidate(
    name: str,
    family: str,
    placed: List[PlacedBlock],
    topo: TopologyAnalysis,
    pdk: PDKProfile,
    sym_axis_x: float = 0.0,
) -> FloorplanCandidate:
    """Compute comprehensive physical + electrical quality score (no hardcoding!)."""
    if not placed:
        empty = BBox(0.0, 0.0, 1.0, 1.0)
        return FloorplanCandidate(name, family, [], empty, empty, sym_axis_x, {}, 1e9)

    cx0 = min(pb.x0 for pb in placed)
    cy0 = min(pb.y0 for pb in placed)
    cx1 = max(pb.x1 for pb in placed)
    cy1 = max(pb.y1 for pb in placed)
    core_bb = BBox(pdk.snap(cx0), pdk.snap(cy0), pdk.snap(cx1), pdk.snap(cy1))

    # Reserve perimeter frame for decoupled M3 power rails + 1.4um continuous-contact M1/M2 guard ring
    gr_margin_x = 3.20
    gr_margin_bot = 5.00
    gr_margin_top = 6.20
    outer_bb = BBox(
        pdk.snap(core_bb.x0 - gr_margin_x),
        pdk.snap(core_bb.y0 - gr_margin_bot),
        pdk.snap(core_bb.x1 + gr_margin_x),
        pdk.snap(core_bb.y1 + gr_margin_top),
    )

    block_area_sum = sum(pb.bbox.area for pb in placed)
    dev_fp_ratio = min(1.0, block_area_sum / max(core_bb.area, 1e-6))
    void_frac = _compute_device_only_void_ratio(placed, core_bb)
    ar = outer_bb.width / max(outer_bb.height, 1e-6)
    ar_penalty = (math.log(max(ar, 0.1))) ** 2  # 0 at 1:1 square, penalizes 1:2.3 skinny towers heavily!

    # Sensitivity-weighted HPWL across all non-supply nets!
    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    net_pts: Dict[str, List[Tuple[float, float]]] = {}
    for pb in placed:
        for n in pb.nets:
            if n in supply_set:
                continue
            net_pts.setdefault(n, []).append((pb.cx, pb.cy))

    weighted_hpwl = 0.0
    highz_hpwl = 0.0
    for net, pts in net_pts.items():
        if len(pts) < 2:
            continue
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        hpwl = (max(xs) - min(xs)) + (max(ys) - min(ys))
        nc = topo.net_constraints.get(net)
        wt = nc.hpwl_weight if nc else 1.0
        weighted_hpwl += wt * hpwl
        if nc and nc.role in ("high_z", "diff_in", "diff_out", "cascode_internal"):
            highz_hpwl += hpwl

    # Output-to-Input spatial separation (reward keeping high-swing output/cap away from diff inputs!)
    diff_blks = [pb for pb in placed if pb.block_type in ("diff_pair", "bjt_array")]
    out_blks = [pb for pb in placed if pb.block_type in ("gain_stage", "cap_bank") or any(
        topo.net_constraints.get(n) and topo.net_constraints[n].role == "output" for n in pb.nets
    )]
    out_in_sep = 20.0
    if diff_blks and out_blks:
        seps = [
            math.hypot(a.cx - b.cx, a.cy - b.cy)
            for a in diff_blks
            for b in out_blks
            if a.block_id != b.block_id
        ]
        if seps:
            out_in_sep = min(seps)
    # Penalty if high-swing output wraps symmetrically on BOTH sides of diff pair (< 16um)
    out_in_pen = max(0.0, (18.0 - out_in_sep) / 18.0)

    # Symmetry axis drift penalty for self-symmetric blocks
    sym_drifts = []
    for pb in placed:
        if pb.wing_side == "center" and pb.symmetry_axis_x is not None:
            sym_drifts.append(abs(pb.cx - sym_axis_x))
    # Paired left/right wing symmetry check
    wings_l = [pb for pb in placed if pb.wing_side == "left"]
    wings_r = [pb for pb in placed if pb.wing_side == "right"]
    if len(wings_l) == len(wings_r) and wings_l:
        for wl, wr in zip(sorted(wings_l, key=lambda b: b.cy), sorted(wings_r, key=lambda b: b.cy)):
            sym_drifts.append(abs(0.5 * (wl.cx + wr.cx) - sym_axis_x))
            sym_drifts.append(abs(wl.cy - wr.cy))
    sym_drift = sum(sym_drifts)

    # Overlap check (hard penalty!)
    overlap_area = 0.0
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            overlap_area += placed[i].bbox.overlap_area(placed[j].bbox)

    # Adjacent column height-matching penalty (eliminates vertical overhang voids!)
    left_h = (max(p.y1 for p in wings_l) - min(p.y0 for p in wings_l)) if wings_l else 0.0
    right_h = (max(p.y1 for p in wings_r) - min(p.y0 for p in wings_r)) if wings_r else 0.0
    center_blks = [p for p in placed if p.wing_side == "center"]
    center_h = (max(p.y1 for p in center_blks) - min(p.y0 for p in center_blks)) if center_blks else core_bb.height
    h_mis = 0.0
    if wings_l:
        h_mis += abs(left_h - center_h) / max(center_h, 1.0)
    if wings_r:
        h_mis += abs(right_h - center_h) / max(center_h, 1.0)

    # Normalize metrics into dimensionless composite cost
    ideal_area = max(block_area_sum * 1.25, 1.0)
    norm_area = core_bb.area / ideal_area
    norm_hpwl = weighted_hpwl / max(math.sqrt(ideal_area) * max(len(net_pts), 1), 1.0)

    total_cost = (
        1.20 * norm_area
        + 4.50 * (void_frac ** 2)
        + 2.20 * ar_penalty
        + 1.60 * norm_hpwl
        + 0.40 * sym_drift
        + 1.20 * out_in_pen
        + 1.10 * h_mis
        + 100.0 * (overlap_area / max(ideal_area, 1.0))
    )

    power_rails = {
        "AVDD_M3": [pdk.snap(outer_bb.x0 + 1.8), pdk.snap(outer_bb.y1 - 3.9), pdk.snap(outer_bb.x1 - 1.8), pdk.snap(outer_bb.y1 - 1.7)],
        "AVSS_M3": [pdk.snap(outer_bb.x0 + 0.4), pdk.snap(outer_bb.y0 + 1.8), pdk.snap(outer_bb.x1 - 0.4), pdk.snap(outer_bb.y0 + 3.6)],
    }

    # Auto-place inter-stage substrate isolation bars between high-swing and sensitive blocks!
    iso_bars: List[Dict[str, Any]] = []
    for req in topo.isolation_requirements:
        if req.get("kind") == "INTER_STAGE_SUBSTRATE_TAP":
            hs_ids, sens_ids = req["between"]
            hs_pbs = [p for p in placed if p.block_id in hs_ids]
            sn_pbs = [p for p in placed if p.block_id in sens_ids]
            if hs_pbs and sn_pbs:
                # Find closest pair separated vertically
                a = hs_pbs[0]
                b = min(sn_pbs, key=lambda x: abs(x.cy - a.cy))
                y_mid = pdk.snap(0.5 * (min(a.y1, b.y1) + max(a.y0, b.y0)))
                iso_bars.append({
                    "kind": "P_SUB_ISO_BAR",
                    "bbox": [pdk.snap(min(a.x0, b.x0) - 1.0), pdk.snap(y_mid - 0.5), pdk.snap(max(a.x1, b.x1) + 1.0), pdk.snap(y_mid + 0.5)],
                })

    metrics = {
        "core_width_um": core_bb.width,
        "core_height_um": core_bb.height,
        "core_area_um2": core_bb.area,
        "outer_width_um": outer_bb.width,
        "outer_height_um": outer_bb.height,
        "outer_area_um2": outer_bb.area,
        "aspect_ratio": ar,
        "device_footprint_ratio_pct": dev_fp_ratio * 100.0,
        "device_only_void_pct": void_frac * 100.0,
        "weighted_hpwl_um": weighted_hpwl,
        "highz_hpwl_um": highz_hpwl,
        "output_input_sep_um": out_in_sep,
        "symmetry_drift_um": sym_drift,
        "height_mismatch_ratio": h_mis,
        "overlap_area_um2": overlap_area,
    }
    return FloorplanCandidate(name, family, placed, core_bb, outer_bb, sym_axis_x, metrics, total_cost, power_rails, iso_bars)


def _well_sort_key(blk: FunctionalBlock) -> Tuple[int, int, str]:
    """Universal analog vertical ordering: PSUB bottom -> PASSIVE mid -> NW_AVDD top (zero hardcoding!)."""
    w_ord = {"PSUB": 0, "PASSIVE": 1, "NW_ISOLATED": 2, "NW_AVDD": 3}.get(blk.well_domain, 1)
    # Within PSUB, high-swing output sits closest to AVSS bottom rail; within NW, mirrors sit closest to AVDD top rail
    if blk.well_domain == "PSUB":
        sub = 0 if blk.high_swing_output else (1 if blk.block_type in ("active_load", "bjt_array") else 2)
    elif blk.well_domain == "NW_AVDD":
        sub = 0 if blk.block_type == "diff_pair" else (2 if blk.high_swing_output else 1)
    else:
        sub = blk.stage_index
    return (w_ord, sub, blk.block_id)


def _pack_spine_and_wings(
    topo: TopologyAnalysis,
    curves: Dict[str, List[SoftVariant]],
    pdk: PDKProfile,
    mode: str,  # "twin_wing" | "single_side_right"
    variant_choices: Dict[str, SoftVariant],
) -> List[PlacedBlock]:
    """Pack active well-grouped core along X=0 spine + height-matched side passive/aux blocks."""
    core_blks: List[FunctionalBlock] = []
    side_blks: List[FunctionalBlock] = []
    for blk in topo.blocks:
        v = variant_choices[blk.block_id]
        # Large capacitor banks or large multi-strip resistor banks (> 8 units) or auxiliary blocks can flank the spine!
        is_large_passive = (blk.block_type == "cap_bank") or (
            blk.block_type == "resistor_bank" and int(blk.unit_params.get("total_units", 1)) >= 6
        )
        if is_large_passive or blk.is_auxiliary:
            side_blks.append(blk)
        else:
            core_blks.append(blk)

    if not core_blks:
        core_blks, side_blks = side_blks, []

    core_blks.sort(key=_well_sort_key)
    placed: List[PlacedBlock] = []
    cur_y = 0.0
    prev_well = None
    for idx, blk in enumerate(core_blks):
        v = variant_choices[blk.block_id]
        if idx > 0:
            # Extra isolation gap at well boundary or high-swing->sensitive stage boundary
            gap = 2.60 if blk.well_domain != prev_well else 2.20
            cur_y = pdk.snap(cur_y + gap)
        x0 = pdk.snap(-0.5 * v.width_um)
        x1 = pdk.snap(0.5 * v.width_um)
        y0 = pdk.snap(cur_y)
        y1 = pdk.snap(cur_y + v.height_um)
        placed.append(
            PlacedBlock(
                blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                x0, y0, x1, y1, v, symmetry_axis_x=0.0, wing_side="center",
                nets=list(blk.nets), devices=list(blk.devices),
            )
        )
        cur_y = y1
        prev_well = blk.well_domain

    core_x0 = min(p.x0 for p in placed)
    core_x1 = max(p.x1 for p in placed)
    core_y0 = min(p.y0 for p in placed)
    core_y1 = max(p.y1 for p in placed)
    core_cy = 0.5 * (core_y0 + core_y1)

    # Isolate side passive/aux blocks >= 2.6um from active core (with space for P+ isolation wall!)
    iso_gap = 2.80
    right_y = core_y0
    left_y = core_y0
    for blk in side_blks:
        v = variant_choices[blk.block_id]
        if mode == "twin_wing" and v.split_twin_wings:
            # Mirror twin wings symmetrically on LEFT and RIGHT centered on core_cy!
            wy0 = pdk.snap(core_cy - 0.5 * v.height_um)
            wy1 = pdk.snap(core_cy + 0.5 * v.height_um)
            lx1 = pdk.snap(core_x0 - iso_gap)
            lx0 = pdk.snap(lx1 - v.width_um)
            rx0 = pdk.snap(core_x1 + iso_gap)
            rx1 = pdk.snap(rx0 + v.width_um)
            placed.append(
                PlacedBlock(
                    f"{blk.block_id}_L", blk.block_type, blk.flavor, blk.well_domain,
                    lx0, wy0, lx1, wy1, v, symmetry_axis_x=0.0, wing_side="left",
                    nets=list(blk.nets), devices=blk.devices[: max(1, len(blk.devices) // 2)],
                )
            )
            placed.append(
                PlacedBlock(
                    f"{blk.block_id}_R", blk.block_type, blk.flavor, blk.well_domain,
                    rx0, wy0, rx1, wy1, v, symmetry_axis_x=0.0, wing_side="right",
                    nets=list(blk.nets), devices=blk.devices[max(1, len(blk.devices) // 2) :],
                )
            )
        elif mode == "single_side_right":
            # Concentrate single-ended passives on RIGHT (leaving LEFT open for quiet diff inputs!);
            # tuck auxiliary blocks compactly on LEFT bottom/top clear of inputs!
            if blk.is_auxiliary:
                lx1 = pdk.snap(core_x0 - 2.20)
                lx0 = pdk.snap(lx1 - v.width_um)
                y0 = pdk.snap(left_y)
                y1 = pdk.snap(y0 + v.height_um)
                placed.append(
                    PlacedBlock(
                        blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                        lx0, y0, lx1, y1, v, symmetry_axis_x=None, wing_side="left",
                        nets=list(blk.nets), devices=list(blk.devices),
                    )
                )
                left_y = pdk.snap(y1 + 2.00)
            else:
                rx0 = pdk.snap(core_x1 + iso_gap)
                rx1 = pdk.snap(rx0 + v.width_um)
                y0 = pdk.snap(right_y)
                y1 = pdk.snap(y0 + v.height_um)
                placed.append(
                    PlacedBlock(
                        blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                        rx0, y0, rx1, y1, v, symmetry_axis_x=None, wing_side="right",
                        nets=list(blk.nets), devices=list(blk.devices),
                    )
                )
                right_y = pdk.snap(y1 + 2.40)
        else:
            # Balanced left/right assignment minimizing height mismatch between left & right columns
            if right_y <= left_y:
                rx0 = pdk.snap(core_x1 + iso_gap)
                rx1 = pdk.snap(rx0 + v.width_um)
                y0 = pdk.snap(right_y)
                y1 = pdk.snap(y0 + v.height_um)
                placed.append(
                    PlacedBlock(
                        blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                        rx0, y0, rx1, y1, v, symmetry_axis_x=None, wing_side="right",
                        nets=list(blk.nets), devices=list(blk.devices),
                    )
                )
                right_y = pdk.snap(y1 + 2.20)
            else:
                lx1 = pdk.snap(core_x0 - iso_gap)
                lx0 = pdk.snap(lx1 - v.width_um)
                y0 = pdk.snap(left_y)
                y1 = pdk.snap(y0 + v.height_um)
                placed.append(
                    PlacedBlock(
                        blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                        lx0, y0, lx1, y1, v, symmetry_axis_x=None, wing_side="left",
                        nets=list(blk.nets), devices=list(blk.devices),
                    )
                )
                left_y = pdk.snap(y1 + 2.20)

    return placed


def _pack_slicing_2d_bands(
    topo: TopologyAnalysis,
    pdk: PDKProfile,
    band_groups: List[List[FunctionalBlock]],
    variant_choices: Dict[str, SoftVariant],
) -> List[PlacedBlock]:
    """2D Horizontal-Band / Side-by-Side Slicing Interlock (naturally discovers compact Bandgap & PPF!)."""
    placed: List[PlacedBlock] = []
    cur_y = 0.0
    col_gap = 2.60
    band_gap = 2.60

    for b_idx, row_blks in enumerate(band_groups):
        if not row_blks:
            continue
        if b_idx > 0:
            cur_y = pdk.snap(cur_y + band_gap)
        tot_w = sum(variant_choices[b.block_id].width_um for b in row_blks) + col_gap * max(0, len(row_blks) - 1)
        band_h = max(variant_choices[b.block_id].height_um for b in row_blks)
        cur_x = pdk.snap(-0.5 * tot_w)
        for blk in row_blks:
            v = variant_choices[blk.block_id]
            x0 = pdk.snap(cur_x)
            x1 = pdk.snap(cur_x + v.width_um)
            # Vertically center each block inside its band for crisp symmetry
            y0 = pdk.snap(cur_y + 0.5 * (band_h - v.height_um))
            y1 = pdk.snap(y0 + v.height_um)
            side = "center" if len(row_blks) == 1 else ("left" if x1 <= 0.5 else ("right" if x0 >= -0.5 else "center"))
            placed.append(
                PlacedBlock(
                    blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                    x0, y0, x1, y1, v,
                    symmetry_axis_x=0.0 if len(row_blks) == 1 else None,
                    wing_side=side,
                    nets=list(blk.nets), devices=list(blk.devices),
                )
            )
            cur_x = pdk.snap(x1 + col_gap)
        cur_y = pdk.snap(cur_y + band_h)
    return placed


def solve_floorplans(
    topo: TopologyAnalysis,
    pdk: PDKProfile,
    n_sa_iters: int = 240,
    seed: int = 2026,
    top_k: int = 3,
) -> List[FloorplanCandidate]:
    """Automatically search & rank Top-K Pareto-diverse 2D floorplans for ANY analog circuit.

    Zero hardcoding: runs soft-module shape-curve SA across 3 general topological families:
      1. SYMMETRIC_SPINE_WING      (center X=0 active core + height-matched twin/balanced wings)
      2. SINGLE_SIDE_PASSIVE_FLOW  (quiet input exit opposite concentrated single-side passive/output)
      3. SLICING_INTERLOCK_SA      (general 2D horizontal/vertical band interlocking with soft folding)
    """
    rng = random.Random(seed)
    curves: Dict[str, List[SoftVariant]] = {b.block_id: build_shape_curve(b, pdk) for b in topo.blocks}
    non_twin_curves: Dict[str, List[SoftVariant]] = {
        bid: ([v for v in vl if not v.split_twin_wings] or vl) for bid, vl in curves.items()
    }
    twin_pref_curves: Dict[str, List[SoftVariant]] = {
        bid: ([v for v in vl if v.split_twin_wings] or vl) for bid, vl in curves.items()
    }

    best_by_family: Dict[str, FloorplanCandidate] = {}

    # Family 1: SYMMETRIC_SPINE_WING (SA over soft shape curves!)
    cur_v1 = {b.block_id: twin_pref_curves[b.block_id][0] for b in topo.blocks}
    best_c1 = _evaluate_candidate(
        "CAND_A_SYMMETRIC_SPINE_WING", "SYMMETRIC_SPINE_WING",
        _pack_spine_and_wings(topo, curves, pdk, "twin_wing", cur_v1), topo, pdk,
    )
    cur_c1 = best_c1
    for step in range(n_sa_iters):
        if not topo.blocks:
            break
        blk = rng.choice(topo.blocks)
        opts = twin_pref_curves[blk.block_id]
        if len(opts) <= 1:
            continue
        nv = dict(cur_v1)
        nv[blk.block_id] = rng.choice(opts)
        cand = _evaluate_candidate(
            "CAND_A_SYMMETRIC_SPINE_WING", "SYMMETRIC_SPINE_WING",
            _pack_spine_and_wings(topo, curves, pdk, "twin_wing", nv), topo, pdk,
        )
        temp = max(0.05, 1.0 - step / max(1, n_sa_iters))
        if cand.total_cost < cur_c1.total_cost or rng.random() < math.exp((cur_c1.total_cost - cand.total_cost) / temp):
            cur_v1, cur_c1 = nv, cand
            if cand.total_cost < best_c1.total_cost:
                best_c1 = cand
    best_by_family["SYMMETRIC_SPINE_WING"] = best_c1

    # Family 2: SINGLE_SIDE_PASSIVE_FLOW (SA over soft shape curves — quiet inputs left, passives right!)
    cur_v2 = {b.block_id: non_twin_curves[b.block_id][0] for b in topo.blocks}
    best_c2 = _evaluate_candidate(
        "CAND_B_SINGLE_SIDE_FLOW", "SINGLE_SIDE_PASSIVE_FLOW",
        _pack_spine_and_wings(topo, curves, pdk, "single_side_right", cur_v2), topo, pdk,
    )
    cur_c2 = best_c2
    for step in range(n_sa_iters):
        if not topo.blocks:
            break
        blk = rng.choice(topo.blocks)
        opts = non_twin_curves[blk.block_id]
        if len(opts) <= 1:
            continue
        nv = dict(cur_v2)
        nv[blk.block_id] = rng.choice(opts)
        cand = _evaluate_candidate(
            "CAND_B_SINGLE_SIDE_FLOW", "SINGLE_SIDE_PASSIVE_FLOW",
            _pack_spine_and_wings(topo, curves, pdk, "single_side_right", nv), topo, pdk,
        )
        temp = max(0.05, 1.0 - step / max(1, n_sa_iters))
        if cand.total_cost < cur_c2.total_cost or rng.random() < math.exp((cur_c2.total_cost - cand.total_cost) / temp):
            cur_v2, cur_c2 = nv, cand
            if cand.total_cost < best_c2.total_cost:
                best_c2 = cand
    best_by_family["SINGLE_SIDE_PASSIVE_FLOW"] = best_c2

    # Family 3: SLICING_INTERLOCK_SA (General 2D horizontal band partitioning + soft shape-curve SA!)
    ordered_blks = sorted(topo.blocks, key=_well_sort_key)
    n_blks = len(ordered_blks)
    # Initial band assignment: group by well_domain or 2-per-band for compact square packing
    cur_bands: List[List[FunctionalBlock]] = []
    for b in ordered_blks:
        if cur_bands and len(cur_bands[-1]) < 2 and (cur_bands[-1][0].well_domain == b.well_domain or b.well_domain == "PASSIVE"):
            cur_bands[-1].append(b)
        else:
            cur_bands.append([b])
    cur_v3 = {b.block_id: non_twin_curves[b.block_id][0] for b in topo.blocks}
    best_c3 = _evaluate_candidate(
        "CAND_C_2D_SLICING_INTERLOCK", "SLICING_INTERLOCK_SA",
        _pack_slicing_2d_bands(topo, pdk, cur_bands, cur_v3), topo, pdk,
    )
    cur_c3 = best_c3
    for step in range(n_sa_iters * 2):
        if n_blks <= 1:
            break
        nv = dict(cur_v3)
        nbands = [list(r) for r in cur_bands]
        move = rng.random()
        if move < 0.45:
            # Perturb a block's soft shape-curve variant (height/width interlock!)
            blk = rng.choice(ordered_blks)
            nv[blk.block_id] = rng.choice(non_twin_curves[blk.block_id])
        elif move < 0.80:
            # Move one block into another band (or into a new band) to equalize row widths!
            non_empty = [idx for idx, r in enumerate(nbands) if r]
            src_i = rng.choice(non_empty)
            b_idx = rng.randrange(len(nbands[src_i]))
            blk = nbands[src_i].pop(b_idx)
            if not nbands[src_i]:
                nbands.pop(src_i)
            if rng.random() < 0.25 or not nbands:
                ins_at = rng.randint(0, len(nbands))
                nbands.insert(ins_at, [blk])
            else:
                dst_i = rng.randrange(len(nbands))
                if len(nbands[dst_i]) < 3:
                    nbands[dst_i].insert(rng.randint(0, len(nbands[dst_i])), blk)
                else:
                    nbands.append([blk])
        else:
            # Swap order of two bands or two blocks inside a band
            if len(nbands) >= 2:
                i, j = rng.sample(range(len(nbands)), 2)
                nbands[i], nbands[j] = nbands[j], nbands[i]

        cand = _evaluate_candidate(
            "CAND_C_2D_SLICING_INTERLOCK", "SLICING_INTERLOCK_SA",
            _pack_slicing_2d_bands(topo, pdk, nbands, nv), topo, pdk,
        )
        temp = max(0.05, 1.2 * (1.0 - step / max(1, n_sa_iters * 2)))
        if cand.total_cost < cur_c3.total_cost or rng.random() < math.exp((cur_c3.total_cost - cand.total_cost) / temp):
            cur_v3, cur_bands, cur_c3 = nv, nbands, cand
            if cand.total_cost < best_c3.total_cost:
                best_c3 = cand
    best_by_family["SLICING_INTERLOCK_SA"] = best_c3

    ranked = sorted(best_by_family.values(), key=lambda c: c.total_cost)
    if ranked:
        winner = ranked[0]
        for loser in ranked[1:]:
            loser.rejected_reason = (
                f"Higher composite cost ({loser.total_cost:.2f} vs {winner.total_cost:.2f}): "
                f"area={loser.metrics['outer_area_um2']:.0f} vs {winner.metrics['outer_area_um2']:.0f} um2, "
                f"void={loser.metrics['device_only_void_pct']:.1f}% vs {winner.metrics['device_only_void_pct']:.1f}%, "
                f"wHPWL={loser.metrics['weighted_hpwl_um']:.1f} vs {winner.metrics['weighted_hpwl_um']:.1f} um, "
                f"AR={loser.metrics['aspect_ratio']:.2f} vs {winner.metrics['aspect_ratio']:.2f}."
            )
    return ranked[:top_k]
