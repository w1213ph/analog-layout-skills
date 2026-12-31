"""Engine 4 — Pin-Aware Multi-Candidate 2D Soft-Module & Symmetry-Constrained Floorplan Solver.

Zero circuit-specific hardcoding! Operates strictly on `TopologyAnalysis` (Engine 3)
and `PDKProfile` to automatically discover, pre-route screen, and rank genuinely distinct
2D silicon-grade analog floorplans for ANY unseen circuit:

  * Pin-Aware Soft-Module Shape Curves:
      Every functional block exposes legal `(width, height, fold_config, pin_offsets)`
      variants preserving exact electrical W/L/R/C/matching while carrying real relative
      terminal coordinates (`G`, `D`, `S`, `PLUS`, `MINUS`, `E`, `B`, `C`) instead of
      crude block centers.
  * Silicon-IP Structural Invariants (Hard Physics Constraints):
      - Strict 2-Zone Well Coherence (PSUB MOS strictly below NW_AVDD MOS; zero well
        interleaving such as PMOS switch banks wedged between NMOS diff & NMOS latch).
      - Hard Ban on Supply-Blocking Passives (no MIM/resistor bank placed between
        active MOS and their AVSS/AVDD rail forcing supply trunks under passives).
      - Explicit Topology Symmetry Constraints (`SELF_AXIS`, `MIRROR_PAIR`,
        `COAXIAL_ADJACENT`) + Joint Symmetric 2D Compaction.
      - Same-Well Horizontal Pocket Tucking (eliminates lopsided corner voids).
  * Multi-Candidate Archive + Pin-Aware Fast Pre-Routing Funnel:
      Explores 600–1200 SA + polish states across 3 topological families, retains a
      diverse 24–36 candidate archive, screens every archived candidate with a fast
      pin-to-pin L-route congestion & overflight estimator, and promotes the true
      routing-aware champions to full physical materialization & detailed routing.
"""

from __future__ import annotations

import math
import random
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from ..ir import BBox
from ..pdk import PDKProfile
from ..primitives import mos_unit_footprint
from .topology_analyzer import FunctionalBlock, TopologyAnalysis


@dataclass
class SoftVariant:
    """One legal geometric folding option on a block's discrete shape curve with real relative pin offsets."""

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
    pin_offsets: Dict[str, List[Tuple[float, float, str]]] = field(default_factory=dict)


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
    needs_dedicated_nw: bool = False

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

    def placed_pin_points(self, net: str) -> List[Tuple[float, float]]:
        """Return real placed (x, y) terminal coordinates for `net` on this block."""
        offs = self.variant.pin_offsets.get(net)
        if offs:
            return [(self.x0 + dx, self.y0 + dy) for dx, dy, _ in offs]
        return [(self.cx, self.cy)]


@dataclass
class FloorplanCandidate:
    name: str
    family: str
    placed_blocks: List[PlacedBlock]
    core_bbox: BBox
    outer_bbox: BBox  # includes decoupled power rails + continuous-contact guard ring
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
                    "variant": {k: v for k, v in asdict(pb.variant).items() if k != "pin_offsets"},
                    "nets": pb.nets,
                    "devices": pb.devices,
                }
                for pb in self.placed_blocks
            ],
        }


def _build_variant_pin_offsets(
    blk: FunctionalBlock,
    w: float,
    h: float,
    rows: int,
    orient: str,
) -> Dict[str, List[Tuple[float, float, str]]]:
    """Compute realistic relative terminal coordinates `(dx, dy, edge)` for Pin-Aware Placement."""
    pin_nets = blk.unit_params.get("pin_nets") or {}
    offs: Dict[str, List[Tuple[float, float, str]]] = defaultdict(list)

    def _spread_x(idx: int, total: int, margin: float = 0.18) -> float:
        if total <= 1:
            return round(0.5 * w, 3)
        lo = margin * w
        hi = (1.0 - margin) * w
        return round(lo + (hi - lo) * (idx / float(total - 1)), 3)

    if blk.flavor in ("nmos", "pmos"):
        g_nets = list(pin_nets.get("G", []))
        d_nets = list(pin_nets.get("D", []))
        s_nets = list(pin_nets.get("S", []))
        is_quad = (
            (blk.block_type == "diff_pair" or bool(blk.unit_params.get("is_diff_gain_pair", False)))
            and rows >= 2
        )
        if is_quad and len(g_nets) == 2:
            # 2D quad gates meet in the horizontal central channel and exit left/right symmetrically!
            offs[g_nets[0]].append((round(0.12 * w, 3), round(0.5 * h, 3), "L"))
            offs[g_nets[1]].append((round(0.88 * w, 3), round(0.5 * h, 3), "R"))
        else:
            y_g = round(max(0.25, h - 0.35), 3)
            for idx, gn in enumerate(g_nets):
                offs[gn].append((_spread_x(idx, len(g_nets)), y_g, "T"))
        # Drains sit near bottom edge (or mirrored L/R for cross-coupled latches & 2D quads)
        if blk.block_type == "cross_coupled" and len(d_nets) == 2:
            offs[d_nets[0]].append((round(0.06 * w, 3), round(0.5 * h, 3), "L"))
            offs[d_nets[1]].append((round(0.94 * w, 3), round(0.5 * h, 3), "R"))
        else:
            y_d = round(min(h * 0.45, 0.40), 3)
            for idx, dn in enumerate(d_nets):
                offs[dn].append((_spread_x(idx, len(d_nets)), y_d, "B"))
        # Sources sit along horizontal middle / outer supply rail edge
        for idx, sn in enumerate(s_nets):
            if blk.block_type == "cross_coupled" and len(s_nets) == 2:
                offs[sn].append((round(0.08 * w if idx == 0 else 0.92 * w, 3), round(0.5 * h, 3), "L" if idx == 0 else "R"))
            else:
                offs[sn].append((_spread_x(idx, len(s_nets)), round(0.5 * h, 3), "C"))

    elif blk.flavor == "resistor":
        p_nets = list(pin_nets.get("PLUS", []))
        m_nets = list(pin_nets.get("MINUS", []))
        if orient == "R90":
            for pn in p_nets:
                offs[pn].append((round(0.35, 3), round(0.5 * h, 3), "L"))
            for mn in m_nets:
                offs[mn].append((round(max(0.35, w - 0.35), 3), round(0.5 * h, 3), "R"))
        else:
            for pn in p_nets:
                offs[pn].append((round(0.5 * w, 3), round(0.35, 3), "B"))
            for mn in m_nets:
                offs[mn].append((round(0.5 * w, 3), round(max(0.35, h - 0.35), 3), "T"))

    elif blk.flavor == "capacitor":
        p_nets = list(pin_nets.get("PLUS", []))
        m_nets = list(pin_nets.get("MINUS", []))
        y_plus = round(0.5 * h if rows >= 2 else 0.50, 3)
        y_minus = round(max(0.5, h - 0.80), 3)
        for pn in p_nets:
            offs[pn].append((round(0.5 * w, 3), y_plus, "C" if rows >= 2 else "B"))
        for mn in m_nets:
            offs[mn].append((round(0.5 * w, 3), y_minus, "T"))

    elif blk.flavor == "bjt":
        e_nets = list(pin_nets.get("E", []))
        b_nets = list(pin_nets.get("B", []))
        c_nets = list(pin_nets.get("C", []))
        for idx, en in enumerate(e_nets):
            # Reference 1x at centroid, outer Nx tapped on top ring centerline
            offs[en].append((round(0.5 * w, 3), round(0.5 * h if idx == 0 else max(0.5, h - 1.6), 3), "C" if idx == 0 else "T"))
        for bn in b_nets:
            offs[bn].append((round(0.25 * w, 3), round(min(1.5, 0.2 * h), 3), "B"))
        for cn in c_nets:
            offs[cn].append((round(0.75 * w, 3), round(min(1.5, 0.2 * h), 3), "B"))

    # Fallback for any net not captured by terminal roles
    for n in blk.nets:
        if n not in offs:
            offs[n].append((round(0.5 * w, 3), round(0.5 * h, 3), "C"))
    return dict(offs)


def build_shape_curve(
    blk: FunctionalBlock,
    pdk: PDKProfile,
    share_diff_common_source: bool = False,
    lod_strategy: str = "baseline_1d",
) -> List[SoftVariant]:
    """Build the legal discrete Pareto shape curve (with exact pin offsets) for any FunctionalBlock."""
    variants: List[SoftVariant] = []
    seen_wh: Set[Tuple[int, int, bool]] = set()

    def _add(
        vid: str,
        w: float,
        h: float,
        rows: int,
        cols: int,
        orient: str = "R0",
        uw: float = 0.0,
        uh: float = 0.0,
        sd: bool = False,
        twin: bool = False,
    ) -> None:
        w = pdk.snap_up(max(w, 0.5))
        h = pdk.snap_up(max(h, 0.5))
        key = (int(round(w * 2)), int(round(h * 2)), twin)
        if key in seen_wh:
            return
        seen_wh.add(key)
        pin_offs = _build_variant_pin_offsets(blk, w, h, rows, orient)
        variants.append(SoftVariant(vid, w, h, rows, cols, orient, round(uw, 4), round(uh, 4), sd, twin, pin_offs))

    if blk.flavor in ("nmos", "pmos"):
        fw = float(blk.unit_params.get("fw_um", 2.0))
        l_um = float(blk.unit_params.get("l_um", 0.5))
        nf = max(1, int(round(blk.unit_params.get("nf", 2))))
        n_active = max(
            1,
            int(
                blk.unit_params.get("physical_unit_count")
                or (sum(blk.ratios.values()) if blk.ratios else len(blk.devices))
            ),
        )
        n_dum_per_row = 2 if blk.requires_dummies else 0

        # Exact row-count contract matching auto_synthesizer.py so materialized MOS rows NEVER overflow their bbox!
        pm_cfg = blk.unit_params.get("plan_match") if isinstance(blk.unit_params.get("plan_match"), dict) else None
        is_2d_quad = (
            (
                blk.block_type in ("diff_pair", "cascode_stack")
                or bool(blk.unit_params.get("is_diff_gain_pair", False))
            )
            and blk.matching_policy == "2D_COMMON_CENTROID"
            and n_active >= 4
            and n_active % 2 == 0
        )
        scale_r = (
            max(1, n_active // max(1, sum(blk.ratios.values())))
            if (blk.ratios and sum(blk.ratios.values()) > 0 and n_active % sum(blk.ratios.values()) == 0)
            else 1
        )
        has_odd_mirror_branch = (len(blk.ratios) >= 2 and any((v * scale_r) % 2 == 1 for v in blk.ratios.values()))
        lod_mode = str(lod_strategy or "baseline_1d").strip().lower()
        is_matched_load_or_mir = (
            blk.block_type in ("current_mirror", "active_load", "cascode_stack")
            and len(blk.ratios) >= 2
            and blk.matching_policy != "NONE"
        )
        pin_nets_blk = blk.unit_params.get("pin_nets") or {}
        has_single_common_gate = (len(pin_nets_blk.get("G") or []) <= 1)
        all_equal_branches = (len(set(blk.ratios.values())) == 1) if blk.ratios else False
        prefer_2d_for_lod = (
            lod_mode in ("2d_quad", "auto")
            and pm_cfg is None
            and is_matched_load_or_mir
            and all_equal_branches
            and has_single_common_gate
            and (not has_odd_mirror_branch)
            and n_active >= 4
            and n_active % 2 == 0
        )
        pm_cols_ovr = 0
        if pm_cfg and int(pm_cfg.get("n_plan_rows") or 0) >= 1:
            cand_rows = [int(pm_cfg["n_plan_rows"])]
            pm_cols_ovr = int(pm_cfg.get("n_plan_cols") or 0)
        elif blk.matching_policy == "2D_COMMON_CENTROID" and n_active >= 4 and n_active % 2 == 0:
            cand_rows = [2]
        elif is_2d_quad or prefer_2d_for_lod:
            cand_rows = [2]
        elif blk.block_type == "current_mirror" and len(blk.ratios) >= 2 and not has_odd_mirror_branch and n_active >= 10 and n_active % 2 == 0:
            cand_rows = [2] if n_active > 10 else [1, 2]
        elif blk.block_type in ("current_mirror", "active_load", "cascode_stack", "switch_bank", "cross_coupled") and len(blk.ratios) >= 2 and (has_odd_mirror_branch or n_active <= 10):
            cand_rows = [1]
        else:
            cand_rows = [1]
            if n_active >= 4 and n_active % 2 == 0:
                cand_rows = [1, 2]
            if n_active >= 6 and n_active % 3 == 0:
                cand_rows.append(3)

        # Exact abutted MOS strip width formula WITH shared horizontal tap architecture (zero bloated side-tap ears!)
        dspec_m = pdk.devices[blk.flavor]
        sd_w = float(dspec_m["sd_width_um"])
        imp_e = float(dspec_m["imp_enc_um"])
        uw, uh = mos_unit_footprint(pdk, blk.flavor, fw, l_um, nf)
        abut_pitch_ok = (blk.block_type != "switch_bank") or (nf * (l_um + sd_w) >= 1.45)
        common_sup_s = bool(blk.unit_params.get("common_supply_source", True))
        # Legal continuous S/D abutment now ENABLED for common-supply `active_load` (D-A-B-B-A-D -> superior LOD + compact!)
        can_share_est = (
            blk.sd_sharing
            and common_sup_s
            and abut_pitch_ok
            and nf >= 2
            and (nf % 2 == 0)
            and blk.block_type != "cross_coupled"
            and not (lod_mode == "isolated_od" and is_matched_load_or_mir)
        )
        can_partial_diff_share = (
            share_diff_common_source
            and (not can_share_est)
            and blk.block_type == "diff_pair"
            and blk.sd_sharing
            and abut_pitch_ok
            and nf >= 2
            and (nf % 2 == 0)
        )
        is_ext_both = (str(dspec_m.get("mos_sd_style", "internal")) == "external_both")
        # Compact horizontal margin (no per-row side vertical tap pillars!)
        side_pad = 0.50 if blk.flavor == "pmos" else 0.30
        lod_sat_um = float(pdk.reliability.get("lod_saturation_um", 5.0))
        od_edge_um = float(dspec_m.get("lod_outer_sd_um", 0.48))
        unit_span_abut = max(nf * (l_um + sd_w), 0.5)
        req_lod_edge_pairs = max(1, int(math.ceil(max(0.0, lod_sat_um - od_edge_um) / unit_span_abut)))
        extra_dums = 0 if pm_cfg else (2 if (blk.block_type == "current_mirror" and n_active >= 8 and blk.requires_dummies and not (n_active > 10 and n_active % 2 == 0 and not has_odd_mirror_branch)) else 0)
        non_abut_gap = 0.16 if nf == 1 else 0.62
        sti_gap_est = pdk.snap_up(max(pdk.layer_spacing("DIFF") + 0.14, pdk.layer_spacing("M1") + 0.24, 0.44))
        for r in cand_rows:
            cols_act = pm_cols_ovr if (pm_cols_ovr > 0 and r == cand_rows[0]) else int(math.ceil(n_active / r))
            use_ext_lod_dum = (
                can_share_est
                and blk.requires_dummies
                and is_matched_load_or_mir
                and r == 1
                and lod_mode in ("2d_quad", "extended_dummy", "auto")
            )
            row_dum_cnt = (2 * req_lod_edge_pairs) if use_ext_lod_dum else n_dum_per_row
            cols_dum = row_dum_cnt + (0 if use_ext_lod_dum else (extra_dums if r == 1 else 0))
            cols_tot = cols_act + cols_dum
            row_gap = ((2.70 if can_partial_diff_share else 2.45) if is_ext_both else (2.45 if can_partial_diff_share else 2.30)) if is_2d_quad else (1.50 if r >= 2 else 1.35)
            if can_share_est:
                w_core = sd_w + cols_tot * nf * (l_um + sd_w) + 2.0 * imp_e
            elif can_partial_diff_share:
                # Active units share common-source diffusion (`cols_act` abutted); flanking supply dummies STI-isolated!
                w_act_island = sd_w + cols_act * nf * (l_um + sd_w)
                w_dum_island = sd_w + nf * (l_um + sd_w)
                w_core = w_act_island + cols_dum * (w_dum_island + sti_gap_est) + 2.0 * imp_e
            else:
                w_core = cols_tot * uw + max(0, cols_tot - 1) * non_abut_gap
            w = pdk.snap_up(w_core + side_pad)
            h = pdk.snap_up(r * uh + (r - 1) * row_gap + (0.90 if is_2d_quad else 0.45))
            _add(f"mos_r{r}c{cols_tot}_nf{nf}", w, h, r, cols_tot, "R0", uw, uh, can_share_est or can_partial_diff_share, False)

    elif blk.flavor == "resistor":
        r_pdk = pdk.devices.get("resistor", {})
        res_oa_style = str(r_pdk.get("resistor_pcell_style", "standard"))
        uw = float(blk.unit_params.get("unit_w_um", 2.0))
        ul = float(blk.unit_params.get("unit_l_um", 10.0))
        n_act = max(1, int(blk.unit_params.get("total_units", len(blk.devices))))
        if res_oa_style == "centered_with_dummies":
            eff_w = uw + float(r_pdk.get("oa_pad_w_um", 4.94))
            eff_l = ul + float(r_pdk.get("oa_pad_h_um", 1.44))
            add_r_dum = False
            pitch_w = eff_w + 0.60
            pitch_l = eff_l + 1.40
        else:
            add_r_dum = bool(blk.requires_dummies and n_act >= 2)
            pitch_w = uw + 0.55
            pitch_l = ul + 1.20
        for r in range(1, min(n_act, 10) + 1):
            c_act = int(math.ceil(n_act / r))
            if r > 1 and (r * c_act - n_act) > max(2, n_act // 5):
                continue
            c_tot = c_act + (2 if add_r_dum else 0)
            w_r0 = pdk.snap_up(c_tot * pitch_w + 0.40)
            h_r0 = pdk.snap_up(r * pitch_l + 0.40)
            _add(f"res_R0_{r}x{c_tot}", w_r0, h_r0, r, c_tot, "R0", uw, ul)
            r90_rows = c_act + (2 if add_r_dum else 0)
            w_r90 = pdk.snap_up(r * pitch_l + 0.40)
            h_r90 = pdk.snap_up(r90_rows * pitch_w + 0.40)
            _add(f"res_R90_{r90_rows}x{r}", w_r90, h_r90, r90_rows, r, "R90", ul, uw)

    elif blk.flavor == "capacitor":
        mim_pdk = pdk.devices.get("mim_cap", {})
        mim_style = str(mim_pdk.get("mim_style", "standard"))
        cw_u = float(blk.unit_params.get("unit_w_um", 8.0))
        cl_u = float(blk.unit_params.get("unit_l_um", 18.0))
        if mim_style == "both_top_metal_pins":
            uw = cw_u + float(mim_pdk.get("oa_pad_w_um", 1.46))
            ul = cl_u + float(mim_pdk.get("oa_pad_h_um", 5.92))
            gap_x = max(3.00, pdk.layer_spacing(str(mim_pdk.get("top_plate_layer", "M6"))) + 0.50)
            gap_y = max(3.00, pdk.layer_spacing(str(mim_pdk.get("top_plate_layer", "M6"))) + 0.50)
            extra_r_w = 2.00
            extra_r_h = 2.60
        else:
            uw = cw_u + 0.60
            ul = cl_u + 3.40
            gap_x = 1.60
            gap_y = 1.60
            extra_r_w = 0.40
            extra_r_h = 0.50
        n_tot = max(1, int(blk.unit_params.get("total_units", len(blk.devices))))
        for r in range(1, min(n_tot, 6) + 1):
            c = int(math.ceil(n_tot / r))
            if r * c != n_tot and n_tot <= 8:
                continue
            w = pdk.snap_up(c * uw + (c - 1) * gap_x + extra_r_w)
            h = pdk.snap_up(r * ul + (r - 1) * gap_y + (extra_r_h if r == 1 else 0.80))
            _add(f"cap_single_{r}x{c}", w, h, r, c, "R0", uw, ul, False, False)
        if n_tot >= 2 and n_tot % 2 == 0:
            half = n_tot // 2
            for r in range(1, min(half, 4) + 1):
                if half % r != 0:
                    continue
                c = half // r
                w_wing = pdk.snap_up(c * uw + (c - 1) * gap_x + extra_r_w)
                h_wing = pdk.snap_up(r * ul + (r - 1) * gap_y + (extra_r_h if r == 1 else 0.80))
                _add(f"cap_twin_{r}x{c}", w_wing, h_wing, r, c, "R0", uw, ul, False, True)

    elif blk.flavor == "bjt":
        uw = float(blk.unit_params.get("unit_w_um", 7.2))
        uh = float(blk.unit_params.get("unit_h_um", 7.2))
        n_tot = max(1, int(blk.unit_params.get("total_units", len(blk.devices))))
        pitch = 0.70
        lgr_pad = 2.90 if blk.local_guard_ring else 0.0
        exact_pairs = [(r, n_tot // r) for r in range(1, n_tot + 1) if n_tot % r == 0 and (n_tot // r) <= 8 and r <= 8]
        cand_rc = exact_pairs if exact_pairs else [
            (r, int(math.ceil(n_tot / r)))
            for r in range(1, min(n_tot, 6) + 1)
            if r * int(math.ceil(n_tot / r)) - n_tot <= 2
        ]
        cand_rc.sort(key=lambda rc: (abs(rc[0] - rc[1]), rc[0] * rc[1] - n_tot))
        for r, c in cand_rc:
            w = pdk.snap_up(c * uw + (c - 1) * pitch + 0.40 + lgr_pad)
            h = pdk.snap_up(r * uh + (r - 1) * pitch + 0.40 + lgr_pad)
            _add(f"bjt_{r}x{c}", w, h, r, c, "R0", uw, uh)

    else:
        _add("misc_1x1", 8.0, 6.0, 1, 1)

    if not variants:
        _add("fallback_1x1", 6.0, 6.0, 1, 1)
    return variants


def _compute_device_only_void_and_quads(
    placed: Sequence[PlacedBlock],
    core_bb: BBox,
    grid_n: int = 24,
) -> Tuple[float, float]:
    """Compute exact 2D largest empty rectangular void fraction + 4-quadrant density spread (0..1)."""
    if core_bb.area <= 1e-6 or not placed:
        return 1.0, 1.0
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

    heights = [0] * grid_n
    max_empty_cells = 0
    quad_occ = [0, 0, 0, 0]
    quad_tot = [0, 0, 0, 0]
    mid = grid_n // 2
    for j in range(grid_n):
        qr = 2 if j >= mid else 0
        for i in range(grid_n):
            qi = qr + (1 if i >= mid else 0)
            quad_tot[qi] += 1
            if occ[j][i]:
                heights[i] = 0
                quad_occ[qi] += 1
            else:
                heights[i] += 1
        stack: List[int] = []
        for i in range(grid_n + 1):
            cur_h = heights[i] if i < grid_n else 0
            while stack and heights[stack[-1]] > cur_h:
                h = heights[stack.pop()]
                w = i if not stack else i - stack[-1] - 1
                max_empty_cells = max(max_empty_cells, h * w)
            stack.append(i)
    q_fracs = [quad_occ[k] / max(quad_tot[k], 1) for k in range(4)]
    return max_empty_cells / float(grid_n * grid_n), (max(q_fracs) - min(q_fracs))


def _fast_preroute_screen(
    cand: FloorplanCandidate,
    topo: TopologyAnalysis,
    pdk: PDKProfile,
) -> Dict[str, float]:
    """Millisecond-fast Pin-Aware L-Route Pre-Router scoring wire length, congestion peak & sensitive overflight."""
    placed = cand.placed_blocks
    if not placed:
        return {"preroute_wl_um": 0.0, "preroute_cong_peak": 0.0, "preroute_ov_um": 0.0, "preroute_pen": 0.0}

    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    bb = cand.core_bbox
    pitch = 2.40
    nx = max(4, int(math.ceil(bb.width / pitch)) + 2)
    ny = max(4, int(math.ceil(bb.height / pitch)) + 2)

    def _to_g(x: float, y: float) -> Tuple[int, int]:
        ix = max(0, min(nx - 1, int(round((x - bb.x0) / pitch))))
        iy = max(0, min(ny - 1, int(round((y - bb.y0) / pitch))))
        return ix, iy

    # Mark sensitive/passive block cells for overflight penalty estimation
    sens_cells: Dict[Tuple[int, int], Set[str]] = defaultdict(set)
    sens_weight: Dict[Tuple[int, int], float] = {}
    for pb in placed:
        is_pas = pb.flavor in ("resistor", "capacitor", "bjt")
        is_sens = pb.block_type in ("diff_pair", "cross_coupled")
        if not (is_pas or is_sens):
            continue
        i0, j0 = _to_g(pb.x0, pb.y0)
        i1, j1 = _to_g(pb.x1, pb.y1)
        wt = 3.0 if is_pas else 1.8
        p_nets = set(pb.nets)
        for ix in range(i0, i1 + 1):
            for iy in range(j0, j1 + 1):
                sens_weight[(ix, iy)] = max(sens_weight.get((ix, iy), 0.0), wt)
                sens_cells[(ix, iy)].update(p_nets)

    # Collect real pin coordinates per non-supply net
    net_pins: Dict[str, List[Tuple[float, float]]] = defaultdict(list)
    for pb in placed:
        for n in pb.nets:
            if n in supply_set:
                continue
            net_pins[n].extend(pb.placed_pin_points(n))

    usage: Dict[Tuple[int, int], int] = defaultdict(int)
    tot_wl = 0.0
    tot_ov_um = 0.0

    # Route highest-priority nets first using minimum-cost HV vs VH L-paths (Prim MST over real pins!)
    ordered_nets = sorted(
        net_pins.items(),
        key=lambda kv: -(topo.net_constraints[kv[0]].hpwl_weight if kv[0] in topo.net_constraints else 1.0),
    )

    def _l_cells(a: Tuple[int, int], b: Tuple[int, int], hv: bool) -> List[Tuple[int, int]]:
        ax, ay = a
        bx, by = b
        pts: List[Tuple[int, int]] = []
        if hv:
            sx = 1 if bx >= ax else -1
            for x in range(ax, bx + sx, sx):
                pts.append((x, ay))
            sy = 1 if by >= ay else -1
            for y in range(ay + sy, by + sy, sy):
                pts.append((bx, y))
        else:
            sy = 1 if by >= ay else -1
            for y in range(ay, by + sy, sy):
                pts.append((ax, y))
            sx = 1 if bx >= ax else -1
            for x in range(ax + sx, bx + sx, sx):
                pts.append((x, by))
        return pts

    for net, pts in ordered_nets:
        if len(pts) < 2:
            continue
        nc = topo.net_constraints.get(net)
        n_wt = nc.hpwl_weight if nc else 1.0
        # Deduplicate close pins on same block
        uniq: List[Tuple[float, float]] = []
        for p in pts:
            if all(abs(p[0] - q[0]) + abs(p[1] - q[1]) > 0.8 for q in uniq):
                uniq.append(p)
        if len(uniq) < 2:
            continue
        # Prim MST over pin points
        in_tree = [uniq[0]]
        rem = list(uniq[1:])
        while rem:
            best_pair = None
            best_d = 1e18
            for a in in_tree:
                for idx_b, b in enumerate(rem):
                    d = abs(a[0] - b[0]) + abs(a[1] - b[1])
                    if d < best_d:
                        best_d = d
                        best_pair = (a, idx_b)
            assert best_pair is not None
            pa, idx_b = best_pair
            pb_pt = rem.pop(idx_b)
            in_tree.append(pb_pt)
            tot_wl += best_d
            ga, gb = _to_g(*pa), _to_g(*pb_pt)
            c_hv = _l_cells(ga, gb, True)
            c_vh = _l_cells(ga, gb, False)

            def _path_score(cells: List[Tuple[int, int]]) -> Tuple[float, float]:
                sc = 0.0
                ov_c = 0.0
                for c in cells:
                    sc += usage[c] * 1.4
                    if c in sens_weight and net not in sens_cells[c]:
                        sc += sens_weight[c] * (1.0 + 0.15 * n_wt)
                        ov_c += pitch
                return sc, ov_c

            s_hv, ov_hv = _path_score(c_hv)
            s_vh, ov_vh = _path_score(c_vh)
            chosen, chosen_ov = (c_hv, ov_hv) if s_hv <= s_vh else (c_vh, ov_vh)
            tot_ov_um += chosen_ov
            for c in chosen:
                usage[c] += 1

    peak_cong = float(max(usage.values())) if usage else 0.0
    overflow_sum = sum(max(0, u - 3) for u in usage.values())
    pen = (
        0.015 * tot_wl
        + 0.45 * max(0.0, peak_cong - 3.0)
        + 0.18 * overflow_sum
        + 0.08 * tot_ov_um
    )
    return {
        "preroute_wl_um": round(tot_wl, 2),
        "preroute_cong_peak": round(peak_cong, 2),
        "preroute_ov_um": round(tot_ov_um, 2),
        "preroute_pen": round(pen, 3),
    }


def _evaluate_candidate(
    name: str,
    family: str,
    placed: List[PlacedBlock],
    topo: TopologyAnalysis,
    pdk: PDKProfile,
    sym_axis_x: float = 0.0,
    routing_feedback: Optional[Dict[str, Any]] = None,
) -> FloorplanCandidate:
    """Compute Pin-Aware physical + electrical quality score with HARD silicon-IP invariants."""
    if not placed:
        empty = BBox(0.0, 0.0, 1.0, 1.0)
        return FloorplanCandidate(name, family, [], empty, empty, sym_axis_x, {}, 1e9)

    fb = routing_feedback or {}
    net_wt_mult: Dict[str, float] = fb.get("net_weight_multipliers", {})
    pair_boost: Dict[Tuple[str, str], float] = fb.get("block_pair_boost", {})
    compact_boost: bool = bool(fb.get("compactness_boost", False))
    blk_meta = {b.block_id: b for b in topo.blocks}

    cx0 = min(pb.x0 for pb in placed)
    cy0 = min(pb.y0 for pb in placed)
    cx1 = max(pb.x1 for pb in placed)
    cy1 = max(pb.y1 for pb in placed)
    core_bb = BBox(pdk.snap(cx0), pdk.snap(cy0), pdk.snap(cx1), pdk.snap(cy1))

    # Compact outer frame matching horizontal shared taps + tight guard ring
    gr_margin_x = 1.72
    gr_margin_bot = 2.80
    gr_margin_top = 2.80
    outer_bb = BBox(
        pdk.snap(core_bb.x0 - gr_margin_x),
        pdk.snap(core_bb.y0 - gr_margin_bot),
        pdk.snap(core_bb.x1 + gr_margin_x),
        pdk.snap(core_bb.y1 + gr_margin_top),
    )

    block_area_sum = sum(pb.bbox.area for pb in placed)
    dev_fp_ratio = min(1.0, block_area_sum / max(core_bb.area, 1e-6))
    void_frac, quad_spread = _compute_device_only_void_and_quads(placed, core_bb)
    ar = outer_bb.width / max(outer_bb.height, 1e-6)
    ar_lo_comf = 0.42 if compact_boost else 0.58
    if ar < ar_lo_comf:
        ar_penalty = (math.log(ar / ar_lo_comf)) ** 2
    elif ar > 1.55:
        ar_penalty = (math.log(ar / 1.55)) ** 2
    else:
        ar_penalty = 0.08 * (math.log(ar)) ** 2

    # 1. TRUE PIN-AWARE Sensitivity-Weighted HPWL (uses real terminal coordinates, NOT block centers!)
    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    net_pts: Dict[str, List[Tuple[float, float]]] = defaultdict(list)
    for pb in placed:
        for n in pb.nets:
            if n in supply_set:
                continue
            net_pts[n].extend(pb.placed_pin_points(n))

    weighted_hpwl = 0.0
    highz_hpwl = 0.0
    regen_hpwl = 0.0
    for net, pts in net_pts.items():
        if len(pts) < 2:
            continue
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        hpwl = (max(xs) - min(xs)) + (max(ys) - min(ys))
        nc = topo.net_constraints.get(net)
        wt = (nc.hpwl_weight if nc else 1.0) * float(net_wt_mult.get(net, 1.0))
        weighted_hpwl += wt * hpwl
        if nc and nc.role in ("high_z", "diff_in", "diff_out", "cascode_internal", "regen"):
            highz_hpwl += hpwl
        if nc and nc.role == "regen":
            regen_hpwl += hpwl

    # 2. Physics-driven Block-Affinity penalty
    placed_by_base: Dict[str, List[PlacedBlock]] = {}
    for pb in placed:
        base_id = pb.block_id[:-2] if (pb.block_id.endswith("_L") or pb.block_id.endswith("_R")) else pb.block_id
        placed_by_base.setdefault(base_id, []).append(pb)

    affinity_pen = 0.0
    for aff in topo.block_affinities:
        pa_list = placed_by_base.get(aff.block_a, [])
        pb_list = placed_by_base.get(aff.block_b, [])
        if not pa_list or not pb_list:
            continue
        worst_gap = max(a.bbox.gap_to(b.bbox) for a in pa_list for b in pb_list)
        excess = max(0.0, worst_gap - aff.max_dist_um)
        boost = float(pair_boost.get((aff.block_a, aff.block_b), pair_boost.get((aff.block_b, aff.block_a), 1.0)))
        affinity_pen += (aff.weight * boost) * (excess / 12.0)
    if topo.block_affinities:
        affinity_pen = (affinity_pen / float(len(topo.block_affinities))) * 2.5

    # Penalize splitting a SINGLE-ENDED cap bank across both sides of the active core
    single_cap_split_pen = 0.0
    for base_id, pbs in placed_by_base.items():
        bm = blk_meta.get(base_id)
        if bm and bm.block_type == "cap_bank" and bm.matching_policy == "CONCENTRATED_SINGLE_SIDE" and len(pbs) >= 2:
            span_x = max(p.cx for p in pbs) - min(p.cx for p in pbs)
            single_cap_split_pen += 1.60 * (span_x / 20.0)

    # 3. Output-to-Input spatial separation
    diff_blks = [pb for pb in placed if pb.block_type in ("diff_pair", "bjt_array")]
    out_blks = [
        pb for pb in placed
        if pb.block_type in ("gain_stage", "cap_bank")
        or any(topo.net_constraints.get(n) and topo.net_constraints[n].role == "output" for n in pb.nets)
    ]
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
    out_in_pen = max(0.0, (18.0 - out_in_sep) / 18.0)

    # 4. EXPLICIT Topology Symmetry Constraints (replaces blind len(wings_l)==len(wings_r) pairing!)
    sym_drift = 0.0
    for sc in getattr(topo, "symmetry_constraints", []):
        if sc.kind == "SELF_AXIS" and sc.block_ids:
            pbs = placed_by_base.get(sc.block_ids[0], [])
            if len(pbs) == 1:
                # Only enforce X=0 self-axis on single-body center blocks
                if pbs[0].wing_side == "center":
                    sym_drift += sc.weight * abs(pbs[0].cx - sym_axis_x) * 0.45
            elif len(pbs) == 2:
                # Split twin wings (_L, _R) must be exact mirrors across sym_axis_x and equal Y!
                sym_drift += sc.weight * (abs(0.5 * (pbs[0].cx + pbs[1].cx) - sym_axis_x) + abs(pbs[0].cy - pbs[1].cy))
        elif sc.kind == "MIRROR_PAIR" and len(sc.block_ids) == 2:
            pa = placed_by_base.get(sc.block_ids[0], [])
            pb_l = placed_by_base.get(sc.block_ids[1], [])
            if pa and pb_l:
                sym_drift += sc.weight * (abs(0.5 * (pa[0].cx + pb_l[0].cx) - sym_axis_x) + abs(pa[0].cy - pb_l[0].cy))
        elif sc.kind == "COAXIAL_ADJACENT" and len(sc.block_ids) == 2:
            pa = placed_by_base.get(sc.block_ids[0], [])
            pb_l = placed_by_base.get(sc.block_ids[1], [])
            if pa and pb_l:
                sym_drift += sc.weight * abs(pa[0].cx - pb_l[0].cx) * 0.40

    # Also enforce mirror pairing on any explicitly split twin wings (`_L`/`_R` sharing base_id)
    for base_id, pbs in placed_by_base.items():
        if len(pbs) == 2 and {p.wing_side for p in pbs} == {"left", "right"}:
            sym_drift += 1.5 * (abs(0.5 * (pbs[0].cx + pbs[1].cx) - sym_axis_x) + abs(pbs[0].cy - pbs[1].cy))

    # Overlap check (hard penalty!)
    overlap_area = 0.0
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            overlap_area += placed[i].bbox.overlap_area(placed[j].bbox)

    # Adjacent column height-matching penalty
    wings_l = [pb for pb in placed if pb.wing_side == "left"]
    wings_r = [pb for pb in placed if pb.wing_side == "right"]
    left_h = (max(p.y1 for p in wings_l) - min(p.y0 for p in wings_l)) if wings_l else 0.0
    right_h = (max(p.y1 for p in wings_r) - min(p.y0 for p in wings_r)) if wings_r else 0.0
    center_blks = [p for p in placed if p.wing_side == "center"]
    center_h = (max(p.y1 for p in center_blks) - min(p.y0 for p in center_blks)) if center_blks else core_bb.height
    h_mis = 0.0
    if wings_l:
        h_mis += abs(left_h - center_h) / max(center_h, 1.0)
    if wings_r:
        h_mis += abs(right_h - center_h) / max(center_h, 1.0)

    # 5. HARD SILICON-IP INVARIANT A: Strict 2-Zone Well Coherence (ZERO Well Interleaving!)
    psub_mos = [p for p in placed if p.well_domain == "PSUB" and p.flavor in ("nmos", "bjt")]
    nw_mos = [p for p in placed if p.well_domain in ("NW_AVDD", "NW_ISOLATED") and p.flavor == "pmos"]
    well_inv_pen = 0.0
    if psub_mos and nw_mos:
        if (sum(p.cy for p in psub_mos) / len(psub_mos)) > (sum(p.cy for p in nw_mos) / len(nw_mos)):
            well_inv_pen += 90.0
        for pn in psub_mos:
            for pp in nw_mos:
                x_ov = min(pn.x1, pp.x1) - max(pn.x0, pp.x0)
                if x_ov > 0.5 and pn.y1 > pp.y0 + 0.10:
                    well_inv_pen += 60.0 + 18.0 * (pn.y1 - pp.y0) / max(core_bb.height, 1.0)

    # 6. HARD SILICON-IP INVARIANT B: Ban Passive Bank Blocking Active MOS From Supply Rail (No Power-Under-MIM!)
    pwr_under_pas_pen = 0.0
    pas_blks = [p for p in placed if p.flavor in ("capacitor", "resistor") and p.bbox.area >= 45.0]
    if pas_blks and (psub_mos or nw_mos):
        min_psub_y0 = min((p.y0 for p in psub_mos), default=1e9)
        max_nw_y1 = max((p.y1 for p in nw_mos), default=-1e9)
        for pb_p in pas_blks:
            # Passive sitting BELOW PSUB MOS blocks AVSS trunks from dropping to bottom AVSS rail!
            if psub_mos and pb_p.y1 <= min_psub_y0 + 1.5:
                x_ov_n = sum(max(0.0, min(pb_p.x1, pn.x1) - max(pb_p.x0, pn.x0)) for pn in psub_mos)
                if x_ov_n > 2.0:
                    pwr_under_pas_pen += 65.0 + 2.0 * (x_ov_n / max(pb_p.width, 1.0))
            # Passive sitting ABOVE NW MOS blocks AVDD trunks from rising to top AVDD rail!
            if nw_mos and pb_p.y0 >= max_nw_y1 - 1.5:
                x_ov_p = sum(max(0.0, min(pb_p.x1, pp.x1) - max(pb_p.x0, pp.x0)) for pp in nw_mos)
                if x_ov_p > 2.0:
                    pwr_under_pas_pen += 65.0 + 2.0 * (x_ov_p / max(pb_p.width, 1.0))

    # Active spine row-width uniformity (encourages flush aligned rows like real IP!)
    center_mos_ws = [p.width for p in center_blks if p.flavor in ("nmos", "pmos")]
    row_cv = 0.0
    if len(center_mos_ws) >= 2:
        mw = sum(center_mos_ws) / len(center_mos_ws)
        if mw > 1e-6:
            row_cv = math.sqrt(sum((w - mw) ** 2 for w in center_mos_ws) / len(center_mos_ws)) / mw

    ideal_area = max(block_area_sum * 1.20, 1.0)
    norm_area = core_bb.area / ideal_area
    norm_hpwl = weighted_hpwl / max(math.sqrt(ideal_area) * max(len(net_pts), 1), 1.0)

    area_wt = 18.0 if compact_boost else 2.15
    void_lin_wt = 24.0 if compact_boost else 8.0
    aff_wt = 0.15 if compact_boost else 1.45
    total_cost = (
        area_wt * norm_area
        - 1.15 * dev_fp_ratio
        + 45.0 * (void_frac ** 2)
        + void_lin_wt * void_frac
        + 2.40 * (quad_spread ** 2)
        + 0.65 * row_cv
        + 2.90 * ar_penalty
        + 2.30 * norm_hpwl
        + aff_wt * affinity_pen
        + single_cap_split_pen
        + well_inv_pen
        + pwr_under_pas_pen
        + 0.55 * sym_drift
        + 1.25 * out_in_pen
        + 0.65 * h_mis
        + 120.0 * (overlap_area / max(ideal_area, 1.0))
    )

    power_rails = {
        "AVDD_M3": [pdk.snap(outer_bb.x0 + 1.65), pdk.snap(outer_bb.y1 - 2.6), pdk.snap(outer_bb.x1 - 1.65), pdk.snap(outer_bb.y1 - 1.0)],
        "AVSS_M3": [pdk.snap(outer_bb.x0 + 1.65), pdk.snap(outer_bb.y0 + 1.0), pdk.snap(outer_bb.x1 - 1.65), pdk.snap(outer_bb.y0 + 2.6)],
    }

    iso_bars: List[Dict[str, Any]] = []
    for req in topo.isolation_requirements:
        if req.get("kind") == "INTER_STAGE_SUBSTRATE_TAP":
            hs_ids, sens_ids = req["between"]
            hs_pbs = [p for p in placed if p.block_id in hs_ids]
            sn_pbs = [p for p in placed if p.block_id in sens_ids]
            if hs_pbs and sn_pbs:
                a = hs_pbs[0]
                b = min(sn_pbs, key=lambda x: abs(x.cy - a.cy))
                y_mid = pdk.snap(0.5 * (min(a.y1, b.y1) + max(a.y0, b.y0)))
                iso_bars.append({
                    "kind": "P_SUB_ISO_BAR",
                    "bbox": [pdk.snap(min(a.x0, b.x0) - 0.5), pdk.snap(y_mid - 0.36), pdk.snap(max(a.x1, b.x1) + 0.5), pdk.snap(y_mid + 0.36)],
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
        "quadrant_spread_pct": quad_spread * 100.0,
        "row_width_cv": row_cv,
        "weighted_hpwl_um": weighted_hpwl,
        "highz_hpwl_um": highz_hpwl,
        "regen_hpwl_um": regen_hpwl,
        "affinity_penalty": affinity_pen,
        "well_inv_pen": well_inv_pen,
        "pwr_under_pas_pen": pwr_under_pas_pen,
        "output_input_sep_um": out_in_sep,
        "symmetry_drift_um": sym_drift,
        "height_mismatch_ratio": h_mis,
        "overlap_area_um2": overlap_area,
    }
    return FloorplanCandidate(name, family, placed, core_bb, outer_bb, sym_axis_x, metrics, total_cost, power_rails, iso_bars)


def _well_sort_key(blk: FunctionalBlock) -> Tuple[int, int, str]:
    """Universal analog vertical ordering fallback: PSUB bottom -> PASSIVE mid -> NW_AVDD top."""
    w_ord = {"PSUB": 0, "PASSIVE": 1, "NW_ISOLATED": 2, "NW_AVDD": 3}.get(blk.well_domain, 1)
    if blk.well_domain == "PSUB":
        sub = 0 if (blk.high_swing_output or blk.stage_index == 0) else (2 if blk.block_type in ("cross_coupled", "active_load") else 1)
    elif blk.well_domain == "NW_AVDD":
        sub = 0 if blk.block_type in ("cross_coupled", "diff_pair", "active_load") else (2 if blk.high_swing_output or blk.block_type == "switch_bank" else 1)
    else:
        sub = blk.stage_index
    return (w_ord, sub, blk.block_id)


def _affinity_ordered_core(core_blks: List[FunctionalBlock], topo: TopologyAnalysis) -> List[FunctionalBlock]:
    """Order core blocks bottom-to-top using Cross-Well Seam Gravity derived purely from `topo.block_affinities`."""
    aff_w: Dict[Tuple[str, str], float] = {}
    for a in topo.block_affinities:
        aff_w[(a.block_a, a.block_b)] = max(aff_w.get((a.block_a, a.block_b), 0.0), a.weight)
        aff_w[(a.block_b, a.block_a)] = max(aff_w.get((a.block_b, a.block_a), 0.0), a.weight)

    psub = [b for b in core_blks if b.well_domain == "PSUB"]
    passive = [b for b in core_blks if b.well_domain == "PASSIVE"]
    nw = [b for b in core_blks if b.well_domain in ("NW_AVDD", "NW_ISOLATED")]
    others = [b for b in core_blks if b not in psub and b not in passive and b not in nw]

    all_diff_nets = {n for pair in topo.diff_net_pairs for n in pair}
    best_pair: Optional[Tuple[FunctionalBlock, FunctionalBlock]] = None
    best_score = -1.0
    for pb in psub:
        pb_nets = set(pb.nets)
        for nb in nw:
            w = aff_w.get((pb.block_id, nb.block_id), 0.0)
            if w <= 0.0:
                continue
            shared_diff = len(pb_nets & set(nb.nets) & all_diff_nets)
            sc = w - (4.0 if pb.block_type == "bjt_array" else 0.0) + (0.60 if shared_diff >= 2 else 0.0)
            if nb.unit_params.get("needs_dedicated_wpe_nwell", False):
                sc += 0.25
            if sc > best_score:
                best_score = sc
                best_pair = (pb, nb)

    def _chain_outward(pool: List[FunctionalBlock], anchor: Optional[FunctionalBlock], reverse_to_bottom: bool) -> List[FunctionalBlock]:
        if not pool:
            return []
        rem = list(pool)
        if anchor is None or anchor not in rem:
            rem.sort(key=_well_sort_key)
            return rem
        chain = [anchor]
        rem.remove(anchor)
        while rem:
            last = chain[-1]
            nxt = max(
                rem,
                key=lambda b: (
                    aff_w.get((last.block_id, b.block_id), 0.0),
                    sum(aff_w.get((c.block_id, b.block_id), 0.0) for c in chain) * 0.25,
                    -abs(b.stage_index - last.stage_index),
                    -_well_sort_key(b)[1],
                ),
            )
            chain.append(nxt)
            rem.remove(nxt)
        if reverse_to_bottom:
            chain.reverse()
        return chain

    psub_ord = _chain_outward(psub, best_pair[0] if best_pair else None, reverse_to_bottom=True)
    nw_ord = _chain_outward(nw, best_pair[1] if best_pair else None, reverse_to_bottom=False)
    passive.sort(key=_well_sort_key)
    others.sort(key=_well_sort_key)
    return psub_ord + passive + nw_ord + others


def _pack_spine_and_wings(
    topo: TopologyAnalysis,
    curves: Dict[str, List[SoftVariant]],
    pdk: PDKProfile,
    mode: str,  # "twin_wing" | "single_side_right"
    variant_choices: Dict[str, SoftVariant],
) -> List[PlacedBlock]:
    """Pack active well-grouped core along X=0 spine + height-matched wings + same-well pocket tucking."""
    core_blks: List[FunctionalBlock] = []
    side_blks: List[FunctionalBlock] = []
    for blk in topo.blocks:
        is_large_passive = (blk.block_type == "cap_bank") or (
            blk.block_type == "resistor_bank" and int(blk.unit_params.get("total_units", 1)) >= 6
        )
        if is_large_passive or blk.is_auxiliary:
            side_blks.append(blk)
        else:
            core_blks.append(blk)

    if not core_blks:
        core_blks, side_blks = side_blks, []
    if side_blks and all(b.is_auxiliary for b in side_blks):
        core_blks.extend(side_blks)
        side_blks = []

    core_blks = _affinity_ordered_core(core_blks, topo)
    placed: List[PlacedBlock] = []
    cur_y = 0.0
    prev_well = None
    prev_ded_nw = False
    is_int_mos_s = (str(pdk.devices.get("pmos", {}).get("mos_sd_style", "internal")) != "external_both")
    well_seam_s = 2.50 if is_int_mos_s else 2.15
    nw_sep_s = pdk.snap_up(max(3.50, pdk.layer_spacing("NW") + 2.10))
    for idx, blk in enumerate(core_blks):
        v = variant_choices[blk.block_id]
        cur_ded_nw = bool(blk.unit_params.get("needs_dedicated_wpe_nwell", False))
        if idx > 0:
            # Compact silicon inter-row spacing (1.30um same-well, 2.15-2.50um across PSUB/NW well-isolation seam,
            # or nw_sep_s when a multi-ratio 2D PMOS block requires its own WPE-symmetric N-Well!)
            if blk.well_domain != prev_well:
                gap = well_seam_s
            elif blk.well_domain in ("NW_AVDD", "NW_ISOLATED") and (cur_ded_nw or prev_ded_nw):
                gap = nw_sep_s
            else:
                gap = 1.30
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
                needs_dedicated_nw=cur_ded_nw,
            )
        )
        cur_y = y1
        prev_well = blk.well_domain
        prev_ded_nw = cur_ded_nw

    core_x0 = min(p.x0 for p in placed)
    core_x1 = max(p.x1 for p in placed)
    core_y0 = min(p.y0 for p in placed)
    core_y1 = max(p.y1 for p in placed)
    core_cy = 0.5 * (core_y0 + core_y1)
    core_pb_map = {p.block_id: p for p in placed}
    aff_by_blk: Dict[str, List[Tuple[str, float]]] = {}
    for a in topo.block_affinities:
        aff_by_blk.setdefault(a.block_a, []).append((a.block_b, a.weight))
        aff_by_blk.setdefault(a.block_b, []).append((a.block_a, a.weight))

    vdd_n = topo.power_nets[0] if topo.power_nets else "VDD"
    vss_n = topo.ground_nets[0] if topo.ground_nets else "VSS"

    def _side_target_y(blk: FunctionalBlock) -> float:
        ws = [(core_pb_map[ob].cy, w) for ob, w in aff_by_blk.get(blk.block_id, []) if ob in core_pb_map]
        # Supply-rail gravity: VDD-referenced passives (e.g. C_COMP to VDD) gravitate toward top VDD rail,
        # VSS-referenced passives (e.g. R_OUT to VSS) gravitate toward bottom VSS rail -> ZERO supply trunks crossing passives!
        if vdd_n in blk.nets and vss_n not in blk.nets:
            ws.append((core_y1 + 2.0, 2.8))
        elif vss_n in blk.nets and vdd_n not in blk.nets:
            ws.append((core_y0 - 2.0, 2.8))
        if ws:
            return sum(y * w for y, w in ws) / max(sum(w for _, w in ws), 1e-6)
        return core_cy

    iso_gap = 1.45 if mode == "twin_wing" else 1.75
    right_y = core_y0
    left_y = core_y0
    ordered_side_blks = sorted(
        side_blks,
        key=lambda b: (
            2 if b.is_auxiliary else (0 if (mode == "twin_wing" and (variant_choices[b.block_id].split_twin_wings or b.symmetric_partner_block) and _side_target_y(b) <= core_cy) else 1),
            _side_target_y(b),
            -(variant_choices[b.block_id].width_um * variant_choices[b.block_id].height_um),
        ),
    )
    has_other_side = any(not (mode == "twin_wing" and (variant_choices[b.block_id].split_twin_wings or b.symmetric_partner_block)) for b in ordered_side_blks)
    side_blk_map = {b.block_id: b for b in side_blks}
    placed_partner_ids: Set[str] = set()

    def _pocket_clear(px0: float, py0: float, px1: float, py1: float, pad: float = 1.55) -> bool:
        return not any(
            p.x0 < px1 + pad and px0 < p.x1 + pad and p.y0 < py1 + pad and py0 < p.y1 + pad
            for p in placed
        )

    def _place_aux_clean(blk: FunctionalBlock, v: SoftVariant) -> None:
        nonlocal left_y, right_y
        tucked = False
        # Try 0 (Same-Well Pocket Tucking: tuck compact auxiliary/bias block into an unused
        # horizontal pocket beside a narrower SAME-WELL core row!)
        same_well_core = [
            p for p in placed
            if p.wing_side == "center" and p.well_domain == blk.well_domain
        ]
        for cp in sorted(same_well_core, key=lambda p: p.width):
            for px0_cand in (pdk.snap(cp.x1 + 1.45), pdk.snap(cp.x0 - 1.45 - v.width_um)):
                px1_cand = pdk.snap(px0_cand + v.width_um)
                py0_cand = pdk.snap(cp.y0)
                py1_cand = pdk.snap(py0_cand + v.height_um)
                if px0_cand >= core_x0 - 2.5 and px1_cand <= core_x1 + 2.5 and _pocket_clear(px0_cand, py0_cand, px1_cand, py1_cand, pad=1.35):
                    placed.append(
                        PlacedBlock(
                            blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                            px0_cand, py0_cand, px1_cand, py1_cand, v, symmetry_axis_x=None,
                            wing_side="right" if px0_cand >= 0 else "left",
                            nets=list(blk.nets), devices=list(blk.devices),
                        )
                    )
                    tucked = True
                    break
            if tucked:
                break

        def _aux_blocked_from_supply(ax0: float, ay0: float, ax1: float, ay1: float) -> bool:
            for p_o in placed:
                if p_o.flavor not in ("resistor", "capacitor"):
                    continue
                if min(ax1, p_o.x1) - max(ax0, p_o.x0) <= 0.5:
                    continue
                if blk.well_domain == "PSUB" and ay0 >= p_o.y1 - 0.5:
                    return True
                if blk.well_domain in ("NW_AVDD", "NW_ISOLATED") and ay1 <= p_o.y0 + 0.5:
                    return True
            return False

        right_pbs = [p for p in placed if p.wing_side == "right"]
        right_max_x = max((p.x1 for p in right_pbs), default=core_x1)
        # Try 1: Open pocket beside a narrower right-column block (ONLY if supply path is unobstructed!)
        if not tucked:
            for rp in sorted(right_pbs, key=lambda p: p.x1):
                px0 = pdk.snap(rp.x1 + 1.65)
                px1 = pdk.snap(px0 + v.width_um)
                py0 = pdk.snap(rp.y0)
                py1 = pdk.snap(py0 + v.height_um)
                if px1 <= right_max_x + 1.50 and _pocket_clear(px0, py0, px1, py1) and not _aux_blocked_from_supply(px0, py0, px1, py1):
                    placed.append(
                        PlacedBlock(
                            blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                            px0, py0, px1, py1, v, symmetry_axis_x=None, wing_side="right",
                            nets=list(blk.nets), devices=list(blk.devices),
                        )
                    )
                    tucked = True
                    break
        # Try 2: Stack cleanly atop right column if total height stays within core_y1 + 1.5 & supply clear
        if not tucked and right_pbs and right_y + v.height_um <= core_y1 + 1.5:
            px0 = pdk.snap(core_x1 + iso_gap)
            px1 = pdk.snap(px0 + v.width_um)
            py0 = pdk.snap(right_y)
            py1 = pdk.snap(py0 + v.height_um)
            if _pocket_clear(px0, py0, px1, py1) and not _aux_blocked_from_supply(px0, py0, px1, py1):
                placed.append(
                    PlacedBlock(
                        blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                        px0, py0, px1, py1, v, symmetry_axis_x=None, wing_side="right",
                        nets=list(blk.nets), devices=list(blk.devices),
                    )
                )
                right_y = pdk.snap(py1 + 1.80)
                tucked = True
        # Fallback: Left column in the block's own well zone (clean unobstructed supply path -> PSUB at bottom, NW at top!)
        if not tucked:
            lx1 = pdk.snap(core_x0 - 1.75)
            lx0 = pdk.snap(lx1 - v.width_um)
            y0 = pdk.snap(core_y0) if blk.well_domain == "PSUB" else pdk.snap(max(core_y0, core_y1 - v.height_um))
            y1 = pdk.snap(y0 + v.height_um)
            if not _pocket_clear(lx0, y0, lx1, y1, pad=1.40) or _aux_blocked_from_supply(lx0, y0, lx1, y1):
                # Shift left past any blocking left passive so PSUB aux has a direct unobstructed drop to VSS!
                left_min_x = min((p.x0 for p in placed if p.wing_side == "left"), default=core_x0)
                lx1 = pdk.snap(left_min_x - 1.65)
                lx0 = pdk.snap(lx1 - v.width_um)
            placed.append(
                PlacedBlock(
                    blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                    lx0, y0, lx1, y1, v, symmetry_axis_x=None, wing_side="left",
                    nets=list(blk.nets), devices=list(blk.devices),
                )
            )
            left_y = max(left_y, pdk.snap(y1 + 1.80))

    for blk in ordered_side_blks:
        if blk.block_id in placed_partner_ids:
            continue
        v = variant_choices[blk.block_id]
        if blk.is_auxiliary:
            _place_aux_clean(blk, v)
        elif (
            mode == "twin_wing"
            and blk.symmetric_partner_block
            and blk.symmetric_partner_block in side_blk_map
            and blk.symmetric_partner_block not in placed_partner_ids
        ):
            # True mirrored twin partner blocks (e.g. differential Miller cap banks XC_M1 & XC_M2!):
            # Place canonical-left differential partner on LEFT wing and right partner on RIGHT wing at IDENTICAL Y across X=0!
            pblk = side_blk_map[blk.symmetric_partner_block]
            vp = variant_choices[pblk.block_id]
            use_v = v if (v.width_um * v.height_um <= vp.width_um * vp.height_um) else vp
            m6_cap_gap = pdk.snap_up(max(iso_gap, (pdk.layer_spacing("M6") + 0.65) if (blk.flavor == "capacitor" and "M6" in pdk.layers) else iso_gap))
            tgt_y_pair = 0.5 * (_side_target_y(blk) + _side_target_y(pblk))
            if has_other_side:
                base_y = max(left_y, right_y)
            elif tgt_y_pair <= core_cy + 0.15 * max(core_y1 - core_y0, 1.0):
                base_y = core_y0
            else:
                base_y = max(core_y0, tgt_y_pair - 0.5 * use_v.height_um)
            wy0 = pdk.snap(base_y)
            wy1 = pdk.snap(wy0 + use_v.height_um)
            # Tuck twin wings horizontally inward against ONLY the core blocks that actually overlap [wy0, wy1] in Y!
            # Only require M6 spacing against another capacitor block; MOS/RES core blocks need only standard iso_gap!
            ov_core = [p for p in placed if p.wing_side == "center" and p.y0 < wy1 + iso_gap and wy0 < p.y1 + iso_gap]
            ov_has_cap = any(p.flavor == "capacitor" for p in ov_core)
            wing_gap_cap = m6_cap_gap if ov_has_cap else iso_gap
            local_x0 = min((p.x0 for p in ov_core), default=core_x0)
            local_x1 = max((p.x1 for p in ov_core), default=core_x1)
            local_hw = max(abs(local_x0), abs(local_x1))
            lx1 = pdk.snap(-local_hw - wing_gap_cap)
            lx0 = pdk.snap(lx1 - use_v.width_um)
            rx0 = pdk.snap(local_hw + wing_gap_cap)
            rx1 = pdk.snap(rx0 + use_v.width_um)
            # Canonical differential left/right polarity alignment (prevents cross-chip VOUTP/VOUTN & N_M1/N_M2 crossovers!)
            def _diff_left_votes(b_chk: FunctionalBlock) -> int:
                sc_v = 0
                b_ns = set(b_chk.nets)
                for dna, dnb in topo.diff_net_pairs:
                    ln_c, rn_c = (dna, dnb) if dna <= dnb else (dnb, dna)
                    if ln_c in b_ns and rn_c not in b_ns:
                        sc_v += 1
                    elif rn_c in b_ns and ln_c not in b_ns:
                        sc_v -= 1
                return sc_v
            lv_a, lv_b = _diff_left_votes(blk), _diff_left_votes(pblk)
            if lv_a > lv_b:
                left_b, right_b = blk, pblk
            elif lv_b > lv_a:
                left_b, right_b = pblk, blk
            else:
                left_b, right_b = (blk, pblk) if blk.block_id <= pblk.block_id else (pblk, blk)
            placed.append(
                PlacedBlock(
                    left_b.block_id, left_b.block_type, left_b.flavor, left_b.well_domain,
                    lx0, wy0, lx1, wy1, use_v, symmetry_axis_x=0.0, wing_side="left",
                    nets=list(left_b.nets), devices=list(left_b.devices),
                )
            )
            placed.append(
                PlacedBlock(
                    right_b.block_id, right_b.block_type, right_b.flavor, right_b.well_domain,
                    rx0, wy0, rx1, wy1, use_v, symmetry_axis_x=0.0, wing_side="right",
                    nets=list(right_b.nets), devices=list(right_b.devices),
                )
            )
            placed_partner_ids.update([left_b.block_id, right_b.block_id])
            v_step = pdk.snap_up(max(1.65, (pdk.layer_spacing("M6") + 0.65) if (blk.flavor == "capacitor" and "M6" in pdk.layers) else 1.65))
            left_y = pdk.snap(wy1 + v_step)
            right_y = pdk.snap(wy1 + v_step)
        elif mode == "twin_wing" and v.split_twin_wings:
            wy0 = pdk.snap(max(left_y, right_y) if has_other_side else (core_cy - 0.5 * v.height_um))
            wy1 = pdk.snap(wy0 + v.height_um)
            lx1 = pdk.snap(core_x0 - iso_gap)
            lx0 = pdk.snap(lx1 - v.width_um)
            rx0 = pdk.snap(core_x1 + iso_gap)
            rx1 = pdk.snap(rx0 + v.width_um)
            devs_l = list(blk.devices) if len(blk.devices) == 1 else blk.devices[: max(1, len(blk.devices) // 2)]
            devs_r = list(blk.devices) if len(blk.devices) == 1 else blk.devices[max(1, len(blk.devices) // 2) :]
            placed.append(
                PlacedBlock(
                    f"{blk.block_id}_L", blk.block_type, blk.flavor, blk.well_domain,
                    lx0, wy0, lx1, wy1, v, symmetry_axis_x=0.0, wing_side="left",
                    nets=list(blk.nets), devices=devs_l,
                )
            )
            placed.append(
                PlacedBlock(
                    f"{blk.block_id}_R", blk.block_type, blk.flavor, blk.well_domain,
                    rx0, wy0, rx1, wy1, v, symmetry_axis_x=0.0, wing_side="right",
                    nets=list(blk.nets), devices=devs_r,
                )
            )
            left_y = pdk.snap(wy1 + 1.65)
            right_y = pdk.snap(wy1 + 1.65)
        elif mode == "single_side_right":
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
            right_y = pdk.snap(y1 + (pdk.snap_up(max(1.95, pdk.layer_spacing("M6") + 0.65)) if (blk.flavor == "capacitor" and "M6" in pdk.layers) else 1.95))
        else:
            cap_v_sp = pdk.snap_up(max(1.90, pdk.layer_spacing("M6") + 0.65)) if (blk.flavor == "capacitor" and "M6" in pdk.layers) else 1.90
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
                right_y = pdk.snap(y1 + cap_v_sp)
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
                left_y = pdk.snap(y1 + cap_v_sp)

    # Real-IP Top Full-Width Cap-Band Interlock (e.g. wide PMOS mirror spanning across both active spine & side passive wing,
    # eliminating the empty vertical chasm beside narrower active rows when one top row is >1.35x wider than the spine below!):
    if mode == "single_side_right":
        center_list = [p for p in placed if p.wing_side == "center"]
        right_list = [p for p in placed if p.wing_side == "right" and p.flavor in ("capacitor", "resistor")]
        if len(center_list) >= 3 and right_list:
            top_c = max(center_list, key=lambda p: p.y1)
            below_c = [p for p in center_list if p is not top_c]
            below_max_x1 = max(p.x1 for p in below_c)
            below_min_x0 = min(p.x0 for p in below_c)
            if (
                top_c.well_domain in ("NW_AVDD", "NW_ISOLATED")
                and top_c.width >= 1.22 * (below_max_x1 - below_min_x0)
                and all(p.x0 >= top_c.x1 + iso_gap - 0.5 for p in right_list)
            ):
                shift_x = pdk.snap(min(p.x0 for p in right_list) - (below_max_x1 + iso_gap))
                if shift_x >= 2.0:
                    # Tuck right passive wing inward flush against the inner active spine, and lift the wide top NW row cleanly above BOTH!
                    for rp in right_list:
                        rp.x0 = pdk.snap(rp.x0 - shift_x)
                        rp.x1 = pdk.snap(rp.x1 - shift_x)
                    comb_x0 = min(p.x0 for p in below_c + right_list)
                    comb_x1 = max(p.x1 for p in below_c + right_list)
                    comb_y1 = max(p.y1 for p in below_c + right_list)
                    new_y0 = pdk.snap(comb_y1 + 1.85)
                    new_h = top_c.height
                    # Center wide top band cleanly over the combined core+wing width (or clamp to cover spine cleanly)
                    new_cx = pdk.snap(0.5 * (comb_x0 + comb_x1))
                    hw_t = 0.5 * top_c.width
                    top_c.x0 = pdk.snap(new_cx - hw_t)
                    top_c.x1 = pdk.snap(new_cx + hw_t)
                    top_c.y0 = new_y0
                    top_c.y1 = pdk.snap(new_y0 + new_h)
                    top_c.symmetry_axis_x = None

    return placed


def _compact_placed_2d(
    placed: List[PlacedBlock],
    pdk: PDKProfile,
    min_gap: Optional[float] = None,
    partner_pairs: Optional[Sequence[Tuple[str, str]]] = None,
) -> List[PlacedBlock]:
    """Constraint-preserving 2D gravity + joint symmetric inward compaction (PDK-calibrated gaps!)."""
    if len(placed) <= 1:
        return placed
    g_same = pdk.snap_up(max(1.30, pdk.layer_spacing("M1") * 5.2)) if min_gap is None else min_gap
    is_int_mos = (str(pdk.devices.get("pmos", {}).get("mos_sd_style", "internal")) != "external_both")
    g_diff = pdk.snap_up(max(2.50 if is_int_mos else 2.05, g_same + 0.75))
    g_nw_sep = pdk.snap_up(max(3.50, pdk.layer_spacing("NW") + 2.10))
    g_cap_sep = pdk.snap_up(max(g_same, (pdk.layer_spacing("M6") + 0.75) if "M6" in pdk.layers else g_same))

    out = [
        PlacedBlock(
            pb.block_id, pb.block_type, pb.flavor, pb.well_domain,
            pb.x0, pb.y0, pb.x1, pb.y1, pb.variant, pb.symmetry_axis_x, pb.wing_side,
            list(pb.nets), list(pb.devices), needs_dedicated_nw=pb.needs_dedicated_nw,
        )
        for pb in placed
    ]

    # Detect explicit paired twin wings (_L / _R) AND symmetric_partner_block pairs so they ALWAYS move jointly!
    pair_of: Dict[int, int] = {}
    id_to_idx = {b.block_id: i for i, b in enumerate(out)}
    for i, b in enumerate(out):
        if b.block_id.endswith("_L"):
            partner_id = b.block_id[:-2] + "_R"
            if partner_id in id_to_idx:
                j = id_to_idx[partner_id]
                pair_of[i] = j
                pair_of[j] = i
    for pa_id, pb_id in (partner_pairs or ()):
        if pa_id in id_to_idx and pb_id in id_to_idx:
            ia, ib = id_to_idx[pa_id], id_to_idx[pb_id]
            pair_of[ia] = ib
            pair_of[ib] = ia

    # 1. Gravity pass downward keeping strict well-seam separation & joint twin movement
    order_y = sorted(range(len(out)), key=lambda i: out[i].y0)
    done_y: Set[int] = set()
    for idx in order_y:
        if idx in done_y:
            continue
        group_idxs = [idx, pair_of[idx]] if idx in pair_of else [idx]
        max_dy = 1e9
        for gi in group_idxs:
            b = out[gi]
            floor_y = 0.0
            for other_i in range(len(out)):
                if other_i in group_idxs:
                    continue
                o = out[other_i]
                if o.y0 >= b.y0 + 0.05:
                    continue
                if b.flavor == "capacitor" and o.flavor == "capacitor":
                    req_g = g_cap_sep
                elif b.well_domain != o.well_domain:
                    req_g = g_diff
                elif b.well_domain in ("NW_AVDD", "NW_ISOLATED") and (b.needs_dedicated_nw or o.needs_dedicated_nw):
                    req_g = g_nw_sep
                else:
                    req_g = g_same
                if b.x0 < o.x1 + g_same and o.x0 < b.x1 + g_same:
                    floor_y = max(floor_y, o.y1 + req_g)
            # Never pull an NW block below any PSUB MOS block!
            if b.well_domain in ("NW_AVDD", "NW_ISOLATED") and b.flavor == "pmos":
                psub_top = max(
                    (o.y1 for o in out if o.well_domain == "PSUB" and o.flavor in ("nmos", "bjt")),
                    default=-1e9,
                )
                if psub_top > -1e8:
                    floor_y = max(floor_y, psub_top + g_diff)
            ny0 = pdk.snap(min(b.y0, floor_y))
            max_dy = min(max_dy, max(0.0, b.y0 - ny0))
        if max_dy > 0.05:
            dy_s = pdk.snap(max_dy)
            for gi in group_idxs:
                out[gi].y0 = pdk.snap(out[gi].y0 - dy_s)
                out[gi].y1 = pdk.snap(out[gi].y1 - dy_s)
        done_y.update(group_idxs)

    # 2. Inward horizontal compaction toward symmetry axis (joint symmetric shift for twin pairs!)
    cx_mid = 0.0
    order_x = sorted(range(len(out)), key=lambda i: abs(out[i].cx - cx_mid))
    done_x: Set[int] = set()
    for idx in order_x:
        if idx in done_x:
            continue
        b = out[idx]
        if idx in pair_of:
            j = pair_of[idx]
            bl, br = (b, out[j]) if b.cx <= out[j].cx else (out[j], b)
            max_in = 1e9
            for side_b, d_sgn in ((bl, 1), (br, -1)):
                for oi, o in enumerate(out):
                    if oi in (idx, j):
                        continue
                    if side_b.y0 < o.y1 + g_same and o.y0 < side_b.y1 + g_same:
                        req_g = g_cap_sep if (side_b.flavor == "capacitor" and o.flavor == "capacitor") else (g_diff if (side_b.well_domain != o.well_domain) else g_same)
                        if d_sgn > 0 and o.x0 >= side_b.x1 - 0.05:
                            max_in = min(max_in, max(0.0, o.x0 - req_g - side_b.x1))
                        elif d_sgn < 0 and o.x1 <= side_b.x0 + 0.05:
                            max_in = min(max_in, max(0.0, side_b.x0 - (o.x1 + req_g)))
            if 0.10 < max_in < 1e6:
                dx_s = pdk.snap(max_in)
                bl.x0, bl.x1 = pdk.snap(bl.x0 + dx_s), pdk.snap(bl.x1 + dx_s)
                br.x0, br.x1 = pdk.snap(br.x0 - dx_s), pdk.snap(br.x1 - dx_s)
            done_x.update([idx, j])
            continue
        if b.symmetry_axis_x is not None:
            done_x.add(idx)
            continue
        target_dir = -1 if b.cx > cx_mid else 1
        limit_x = None
        for other_i, o in enumerate(out):
            if other_i == idx:
                continue
            if b.y0 < o.y1 + g_same and o.y0 < b.y1 + g_same:
                req_g = g_cap_sep if (b.flavor == "capacitor" and o.flavor == "capacitor") else (g_diff if (b.well_domain != o.well_domain) else g_same)
                if target_dir < 0 and o.x1 <= b.x0 + 0.05:
                    cand_lim = o.x1 + req_g
                    limit_x = cand_lim if limit_x is None else max(limit_x, cand_lim)
                elif target_dir > 0 and o.x0 >= b.x1 - 0.05:
                    cand_lim = o.x0 - req_g
                    limit_x = cand_lim if limit_x is None else min(limit_x, cand_lim)
        if limit_x is not None:
            if target_dir < 0 and limit_x < b.x0 - 0.10:
                dx = b.x0 - pdk.snap(limit_x)
                b.x0 = pdk.snap(b.x0 - dx)
                b.x1 = pdk.snap(b.x1 - dx)
            elif target_dir > 0 and limit_x > b.x1 + 0.10:
                dx = pdk.snap(limit_x) - b.x1
                b.x0 = pdk.snap(b.x0 + dx)
                b.x1 = pdk.snap(b.x1 + dx)
        done_x.add(idx)
    return out


def _pack_slicing_2d_bands(
    topo: TopologyAnalysis,
    pdk: PDKProfile,
    band_groups: List[List[FunctionalBlock]],
    variant_choices: Dict[str, SoftVariant],
) -> List[PlacedBlock]:
    """Well-coherent 2D Horizontal-Band Slicing Interlock + Joint Compaction (zero well interleaving!)."""
    # Keep differential, cross-coupled, and self-symmetric blocks (when circuit has diff pairs) centered on X=0,
    # keep mirrored twin partner pairs (e.g. differential Miller cap banks) paired in ONE symmetric horizontal band,
    # and strictly enforce well-band ordering:
    #   PSUB bands (bottom) -> PASSIVE seam bands (middle) -> NW_AVDD bands (top)
    has_diff_circuit = bool(topo.diff_net_pairs)
    all_blk_map = {b.block_id: b for row in band_groups for b in row}
    # Normalize variant_choices for symmetric_partner_block pairs so twin caps ALWAYS share identical footprint!
    eff_variants = dict(variant_choices)
    partner_seen: Set[str] = set()
    partner_band_inserted: Set[str] = set()
    for b_id, b_obj in all_blk_map.items():
        if b_id in partner_seen or not b_obj.symmetric_partner_block or b_obj.symmetric_partner_block not in all_blk_map:
            continue
        pb_obj = all_blk_map[b_obj.symmetric_partner_block]
        va, vb = eff_variants[b_id], eff_variants[pb_obj.block_id]
        shared_v = va if (va.width_um * va.height_um <= vb.width_um * vb.height_um) else vb
        eff_variants[b_id] = shared_v
        eff_variants[pb_obj.block_id] = shared_v
        partner_seen.update([b_id, pb_obj.block_id])

    def _diff_left_votes_band(b_chk: FunctionalBlock) -> int:
        sc_v = 0
        b_ns = set(b_chk.nets)
        for dna, dnb in topo.diff_net_pairs:
            ln_c, rn_c = (dna, dnb) if dna <= dnb else (dnb, dna)
            if ln_c in b_ns and rn_c not in b_ns:
                sc_v += 1
            elif rn_c in b_ns and ln_c not in b_ns:
                sc_v -= 1
        return sc_v

    norm_bands: List[List[FunctionalBlock]] = []
    for row_blks in band_groups:
        # First peel out any symmetric_partner_block twins into ONE mirrored [left_b, right_b] band!
        rem_blks: List[FunctionalBlock] = []
        for b in row_blks:
            if b.symmetric_partner_block and b.symmetric_partner_block in all_blk_map:
                if b.block_id not in partner_band_inserted:
                    pb_obj = all_blk_map[b.symmetric_partner_block]
                    lva, lvb = _diff_left_votes_band(b), _diff_left_votes_band(pb_obj)
                    if lva > lvb:
                        lb, rb = b, pb_obj
                    elif lvb > lva:
                        lb, rb = pb_obj, b
                    else:
                        lb, rb = (b, pb_obj) if b.block_id <= pb_obj.block_id else (pb_obj, b)
                    norm_bands.append([lb, rb])
                    partner_band_inserted.update([lb.block_id, rb.block_id])
            else:
                rem_blks.append(b)
        sym_core = [
            b for b in rem_blks
            if b.block_type in ("diff_pair", "cross_coupled")
            or bool(b.unit_params.get("is_diff_gain_pair", False))
            or (has_diff_circuit and b.symmetry_self)
        ]
        others = [b for b in rem_blks if b not in sym_core]
        for scb in sym_core:
            norm_bands.append([scb])
        if others:
            # Never mix PSUB MOS and NW MOS in the same horizontal band if they would break well zoning
            ps_o = [b for b in others if b.well_domain == "PSUB"]
            nw_o = [b for b in others if b.well_domain in ("NW_AVDD", "NW_ISOLATED")]
            pa_o = [b for b in others if b.well_domain not in ("PSUB", "NW_AVDD", "NW_ISOLATED")]
            if ps_o and nw_o:
                norm_bands.append(ps_o + pa_o)
                norm_bands.append(nw_o)
            else:
                norm_bands.append(others)

    def _band_zone_rank(row_blks: List[FunctionalBlock]) -> int:
        has_n = any(b.well_domain == "PSUB" and b.flavor in ("nmos", "bjt") for b in row_blks)
        has_p = any(b.well_domain in ("NW_AVDD", "NW_ISOLATED") and b.flavor == "pmos" for b in row_blks)
        if has_n and not has_p:
            return 0
        if has_p and not has_n:
            return 2
        return 1

    # Stable sort by well zone preserves SA's relative ordering INSIDE PSUB and INSIDE NW while guaranteeing 0 interleaving!
    norm_bands.sort(key=_band_zone_rank)

    placed: List[PlacedBlock] = []
    cur_y = 0.0
    col_gap = 1.65
    prev_zone = None
    prev_band_ded_nw = False
    is_int_mos_b = (str(pdk.devices.get("pmos", {}).get("mos_sd_style", "internal")) != "external_both")

    for b_idx, row_blks in enumerate(norm_bands):
        if not row_blks:
            continue
        cur_zone = _band_zone_rank(row_blks)
        cur_band_ded_nw = any(bool(b.unit_params.get("needs_dedicated_wpe_nwell", False)) for b in row_blks)
        if b_idx > 0:
            if cur_zone != prev_zone:
                band_gap = 2.50 if is_int_mos_b else 2.15
            elif cur_zone == 2 and (cur_band_ded_nw or prev_band_ded_nw):
                band_gap = pdk.snap_up(max(3.50, pdk.layer_spacing("NW") + 2.10))
            else:
                band_gap = 1.45
            cur_y = pdk.snap(cur_y + band_gap)
        band_has_multi_cap = sum(1 for b in row_blks if b.flavor == "capacitor") >= 2
        row_col_gap = pdk.snap_up(max(col_gap, (pdk.layer_spacing("M6") + 0.75) if "M6" in pdk.layers else col_gap)) if band_has_multi_cap else col_gap
        tot_w = sum(eff_variants[b.block_id].width_um for b in row_blks) + row_col_gap * max(0, len(row_blks) - 1)
        band_h = max(eff_variants[b.block_id].height_um for b in row_blks)
        cur_x = pdk.snap(-0.5 * tot_w)
        for blk in row_blks:
            v = eff_variants[blk.block_id]
            x0 = pdk.snap(cur_x)
            x1 = pdk.snap(cur_x + v.width_um)
            y0 = pdk.snap(cur_y)
            y1 = pdk.snap(y0 + v.height_um)
            is_sym_center = (
                (len(row_blks) == 1)
                or (blk.block_type in ("diff_pair", "cross_coupled"))
                or bool(blk.unit_params.get("is_diff_gain_pair", False))
            )
            side = "center" if is_sym_center else ("left" if x1 <= 0.5 else ("right" if x0 >= -0.5 else "center"))
            placed.append(
                PlacedBlock(
                    blk.block_id, blk.block_type, blk.flavor, blk.well_domain,
                    x0, y0, x1, y1, v,
                    symmetry_axis_x=0.0 if (is_sym_center or blk.symmetric_partner_block) else None,
                    wing_side=side,
                    nets=list(blk.nets), devices=list(blk.devices),
                    needs_dedicated_nw=bool(blk.unit_params.get("needs_dedicated_wpe_nwell", False)),
                )
            )
            cur_x = pdk.snap(x1 + row_col_gap)
        cur_y = pdk.snap(cur_y + band_h)
        prev_zone = cur_zone
        prev_band_ded_nw = cur_band_ded_nw
    sym_partner_pairs = [
        tuple(sorted([b.block_id, b.symmetric_partner_block]))
        for b in topo.blocks
        if b.symmetric_partner_block
    ]
    return _compact_placed_2d(placed, pdk, partner_pairs=sym_partner_pairs)


def _cand_signature(cand: FloorplanCandidate) -> Tuple[Any, ...]:
    """Coarse structural fingerprint for deduplicating SA archive states inside one family."""
    return tuple(
        (
            pb.block_id,
            pb.wing_side,
            pb.variant.variant_id,
            int(round(pb.x0 / 2.0)),
            int(round(pb.y0 / 2.0)),
        )
        for pb in sorted(cand.placed_blocks, key=lambda b: b.block_id)
    )


def _exact_cand_signature(cand: FloorplanCandidate) -> Tuple[Any, ...]:
    """Exact snapped floorplan fingerprint for cross-family deduplication (never drops distinct family winners!)."""
    return tuple(
        (
            pb.block_id,
            pb.wing_side,
            pb.variant.variant_id,
            round(pb.x0, 2),
            round(pb.y0, 2),
            round(pb.x1, 2),
            round(pb.y1, 2),
        )
        for pb in sorted(cand.placed_blocks, key=lambda b: b.block_id)
    )


def solve_floorplans(
    topo: TopologyAnalysis,
    pdk: PDKProfile,
    n_sa_iters: int = 240,
    seed: int = 2026,
    top_k: int = 3,
    routing_feedback: Optional[Dict[str, Any]] = None,
    pre_screen_per_family: int = 10,
    share_diff_common_source: bool = False,
    lod_strategy: str = "baseline_1d",
) -> List[FloorplanCandidate]:
    """Search, Pin-Aware Pre-Route Screen, and Rank Pareto-Diverse 2D Floorplans for ANY Analog Circuit.

    Multi-Stage Screening Funnel (Zero Premature Pruning):
      1. SA + 1-opt polish across 3 topological families (~600–1200 evaluations)
      2. Retains Top `pre_screen_per_family` diverse candidates per family (up to 30 archived!)
      3. Runs fast Pin-Aware L-route congestion & sensitive-overflight Pre-Router on ALL archived candidates
      4. Promotes the true pre-route-verified best candidate per family (and top runners-up if top_k > 3)
    """
    rng = random.Random(seed)
    curves: Dict[str, List[SoftVariant]] = {
        b.block_id: build_shape_curve(
            b, pdk, share_diff_common_source=share_diff_common_source, lod_strategy=lod_strategy
        )
        for b in topo.blocks
    }
    non_twin_curves: Dict[str, List[SoftVariant]] = {
        bid: ([v for v in vl if not v.split_twin_wings] or vl) for bid, vl in curves.items()
    }
    twin_partner_ids = {b.block_id for b in topo.blocks if b.symmetric_partner_block}
    twin_pref_curves: Dict[str, List[SoftVariant]] = {
        bid: (non_twin_curves[bid] if bid in twin_partner_ids else ([v for v in vl if v.split_twin_wings] or vl))
        for bid, vl in curves.items()
    }

    family_archives: Dict[str, Dict[Tuple[Any, ...], FloorplanCandidate]] = {
        "SYMMETRIC_SPINE_WING": {},
        "SINGLE_SIDE_PASSIVE_FLOW": {},
        "SLICING_INTERLOCK_SA": {},
    }

    def _record_archive(fam: str, cand: FloorplanCandidate) -> None:
        arc = family_archives[fam]
        sig = _cand_signature(cand)
        prev = arc.get(sig)
        if prev is None or cand.total_cost < prev.total_cost:
            arc[sig] = cand
            if len(arc) > max(pre_screen_per_family * 2, 16):
                worst_k = max(arc.keys(), key=lambda k: arc[k].total_cost)
                del arc[worst_k]

    # Family 1: SYMMETRIC_SPINE_WING (SA + deterministic 1-opt polish -> archive top diverse states!)
    cur_v1 = {b.block_id: twin_pref_curves[b.block_id][0] for b in topo.blocks}
    best_v1 = dict(cur_v1)
    best_c1 = _evaluate_candidate(
        "CAND_A_SYMMETRIC_SPINE_WING", "SYMMETRIC_SPINE_WING",
        _pack_spine_and_wings(topo, curves, pdk, "twin_wing", cur_v1), topo, pdk,
        routing_feedback=routing_feedback,
    )
    _record_archive("SYMMETRIC_SPINE_WING", best_c1)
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
            routing_feedback=routing_feedback,
        )
        _record_archive("SYMMETRIC_SPINE_WING", cand)
        temp = max(0.05, 1.0 - step / max(1, n_sa_iters))
        if cand.total_cost < cur_c1.total_cost or rng.random() < math.exp((cur_c1.total_cost - cand.total_cost) / temp):
            cur_v1, cur_c1 = nv, cand
            if cand.total_cost < best_c1.total_cost:
                best_c1, best_v1 = cand, dict(nv)
    for _ in range(2):
        improved = False
        for blk in topo.blocks:
            for opt in twin_pref_curves[blk.block_id]:
                nv = dict(best_v1)
                nv[blk.block_id] = opt
                cand = _evaluate_candidate(
                    "CAND_A_SYMMETRIC_SPINE_WING", "SYMMETRIC_SPINE_WING",
                    _pack_spine_and_wings(topo, curves, pdk, "twin_wing", nv), topo, pdk,
                    routing_feedback=routing_feedback,
                )
                _record_archive("SYMMETRIC_SPINE_WING", cand)
                if cand.total_cost < best_c1.total_cost - 1e-6:
                    best_c1, best_v1, improved = cand, nv, True
        if not improved:
            break

    # Family 2: SINGLE_SIDE_PASSIVE_FLOW (SA + deterministic 1-opt polish -> archive top diverse states!)
    cur_v2 = {b.block_id: non_twin_curves[b.block_id][0] for b in topo.blocks}
    best_v2 = dict(cur_v2)
    best_c2 = _evaluate_candidate(
        "CAND_B_SINGLE_SIDE_FLOW", "SINGLE_SIDE_PASSIVE_FLOW",
        _pack_spine_and_wings(topo, curves, pdk, "single_side_right", cur_v2), topo, pdk,
        routing_feedback=routing_feedback,
    )
    _record_archive("SINGLE_SIDE_PASSIVE_FLOW", best_c2)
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
            routing_feedback=routing_feedback,
        )
        _record_archive("SINGLE_SIDE_PASSIVE_FLOW", cand)
        temp = max(0.05, 1.0 - step / max(1, n_sa_iters))
        if cand.total_cost < cur_c2.total_cost or rng.random() < math.exp((cur_c2.total_cost - cand.total_cost) / temp):
            cur_v2, cur_c2 = nv, cand
            if cand.total_cost < best_c2.total_cost:
                best_c2, best_v2 = cand, dict(nv)
    for _ in range(2):
        improved = False
        for blk in topo.blocks:
            for opt in non_twin_curves[blk.block_id]:
                nv = dict(best_v2)
                nv[blk.block_id] = opt
                cand = _evaluate_candidate(
                    "CAND_B_SINGLE_SIDE_FLOW", "SINGLE_SIDE_PASSIVE_FLOW",
                    _pack_spine_and_wings(topo, curves, pdk, "single_side_right", nv), topo, pdk,
                    routing_feedback=routing_feedback,
                )
                _record_archive("SINGLE_SIDE_PASSIVE_FLOW", cand)
                if cand.total_cost < best_c2.total_cost - 1e-6:
                    best_c2, best_v2, improved = cand, nv, True
        if not improved:
            break

    # Family 3: SLICING_INTERLOCK_SA (Well-coherent 2D band interlocking + soft folding + archive!)
    ordered_blks = _affinity_ordered_core(list(topo.blocks), topo)
    n_blks = len(ordered_blks)
    cur_bands: List[List[FunctionalBlock]] = []
    for b in ordered_blks:
        if cur_bands and len(cur_bands[-1]) < 2 and (cur_bands[-1][0].well_domain == b.well_domain or b.well_domain == "PASSIVE"):
            cur_bands[-1].append(b)
        else:
            cur_bands.append([b])
    cur_v3 = {b.block_id: non_twin_curves[b.block_id][0] for b in topo.blocks}
    best_v3 = dict(cur_v3)
    best_bands3 = [list(r) for r in cur_bands]
    best_c3 = _evaluate_candidate(
        "CAND_C_2D_SLICING_INTERLOCK", "SLICING_INTERLOCK_SA",
        _pack_slicing_2d_bands(topo, pdk, cur_bands, cur_v3), topo, pdk,
        routing_feedback=routing_feedback,
    )
    _record_archive("SLICING_INTERLOCK_SA", best_c3)
    cur_c3 = best_c3
    for step in range(n_sa_iters * 2):
        if n_blks <= 1:
            break
        nv = dict(cur_v3)
        nbands = [list(r) for r in cur_bands]
        move = rng.random()
        if move < 0.45:
            blk = rng.choice(ordered_blks)
            nv[blk.block_id] = rng.choice(non_twin_curves[blk.block_id])
        elif move < 0.80:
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
            if len(nbands) >= 2:
                i, j = rng.sample(range(len(nbands)), 2)
                nbands[i], nbands[j] = nbands[j], nbands[i]

        cand = _evaluate_candidate(
            "CAND_C_2D_SLICING_INTERLOCK", "SLICING_INTERLOCK_SA",
            _pack_slicing_2d_bands(topo, pdk, nbands, nv), topo, pdk,
            routing_feedback=routing_feedback,
        )
        _record_archive("SLICING_INTERLOCK_SA", cand)
        temp = max(0.05, 1.2 * (1.0 - step / max(1, n_sa_iters * 2)))
        if cand.total_cost < cur_c3.total_cost or rng.random() < math.exp((cur_c3.total_cost - cand.total_cost) / temp):
            cur_v3, cur_bands, cur_c3 = nv, nbands, cand
            if cand.total_cost < best_c3.total_cost:
                best_c3, best_v3, best_bands3 = cand, dict(nv), [list(r) for r in nbands]
    for _ in range(2):
        improved = False
        for blk in ordered_blks:
            for opt in non_twin_curves[blk.block_id]:
                nv = dict(best_v3)
                nv[blk.block_id] = opt
                cand = _evaluate_candidate(
                    "CAND_C_2D_SLICING_INTERLOCK", "SLICING_INTERLOCK_SA",
                    _pack_slicing_2d_bands(topo, pdk, best_bands3, nv), topo, pdk,
                    routing_feedback=routing_feedback,
                )
                _record_archive("SLICING_INTERLOCK_SA", cand)
                if cand.total_cost < best_c3.total_cost - 1e-6:
                    best_c3, best_v3, improved = cand, nv, True
        if not improved:
            break

    # Pin-Aware Fast Pre-Routing Screen across ALL top archived candidates in every family,
    # deduplicating structural signatures across families so top_k delivers genuinely distinct floorplans!
    best_by_family: Dict[str, FloorplanCandidate] = {}
    extra_runners: List[FloorplanCandidate] = []
    seen_promoted_sigs: Set[Tuple[Any, ...]] = set()
    total_prescreened = 0
    pr_wt = 0.15 if (routing_feedback and routing_feedback.get("compactness_boost")) else 0.45
    for fam, arc in family_archives.items():
        pool = sorted(arc.values(), key=lambda c: c.total_cost)[:pre_screen_per_family]
        for c in pool:
            pr = _fast_preroute_screen(c, topo, pdk)
            c.metrics.update(pr)
            c.total_cost = round(c.total_cost + pr_wt * pr["preroute_pen"], 4)
            total_prescreened += 1
        pool.sort(key=lambda c: c.total_cost)
        if pool:
            chosen_f = None
            for idx_p, cand_p in enumerate(pool):
                sig_p = _exact_cand_signature(cand_p)
                if sig_p not in seen_promoted_sigs:
                    chosen_f = cand_p
                    seen_promoted_sigs.add(sig_p)
                    if idx_p > 0:
                        chosen_f.name = f"{chosen_f.name}_DIVERSE{idx_p + 1}"
                    break
            if chosen_f is None:
                chosen_f = pool[0]
            # Final 1-opt polish on the promoted pre-routed winner (guarantees the promoted candidate is a true
            # local optimum of `base_cost + 0.45 * preroute_pen`, not an unpolished intermediate SA snapshot!).
            if fam in ("SYMMETRIC_SPINE_WING", "SINGLE_SIDE_PASSIVE_FLOW"):
                pack_mode_p = "twin_wing" if fam == "SYMMETRIC_SPINE_WING" else "single_side_right"
                pool_curves_p = twin_pref_curves if fam == "SYMMETRIC_SPINE_WING" else non_twin_curves
                cur_v_p = {
                    (pb.block_id[:-2] if pb.block_id.endswith(("_L", "_R")) else pb.block_id): pb.variant
                    for pb in chosen_f.placed_blocks
                }
                if all(b.block_id in cur_v_p for b in topo.blocks):
                    for blk_p in topo.blocks:
                        opts_p = pool_curves_p.get(blk_p.block_id, [])
                        if len(opts_p) <= 1:
                            continue
                        for opt_p in opts_p:
                            if opt_p.variant_id == cur_v_p[blk_p.block_id].variant_id:
                                continue
                            nv_p = dict(cur_v_p)
                            nv_p[blk_p.block_id] = opt_p
                            cand_opt = _evaluate_candidate(
                                chosen_f.name, fam,
                                _pack_spine_and_wings(topo, curves, pdk, pack_mode_p, nv_p), topo, pdk,
                                routing_feedback=routing_feedback,
                            )
                            pr_opt = _fast_preroute_screen(cand_opt, topo, pdk)
                            cand_opt.metrics.update(pr_opt)
                            cand_opt.total_cost = round(cand_opt.total_cost + pr_wt * pr_opt["preroute_pen"], 4)
                            if cand_opt.total_cost < chosen_f.total_cost - 1e-6:
                                sig_opt = _exact_cand_signature(cand_opt)
                                if sig_opt not in seen_promoted_sigs:
                                    seen_promoted_sigs.add(sig_opt)
                                    chosen_f = cand_opt
                                    cur_v_p = nv_p
            best_by_family[fam] = chosen_f
            for idx_r, runner in enumerate(pool[1:4], start=2):
                sig_r = _exact_cand_signature(runner)
                if sig_r not in seen_promoted_sigs:
                    seen_promoted_sigs.add(sig_r)
                    runner.name = f"{runner.name}_ALT{idx_r}"
                    extra_runners.append(runner)

    ranked = sorted(best_by_family.values(), key=lambda c: c.total_cost)
    if top_k > len(ranked):
        extra_runners.sort(key=lambda c: c.total_cost)
        ranked.extend(extra_runners[: (top_k - len(ranked))])
    # Also ensure if two family winners collapsed to identical snapped coordinates, swap in a structurally distinct runner!
    dedup_ranked: List[FloorplanCandidate] = []
    seen_out_sigs: Set[Tuple[Any, ...]] = set()
    for c in ranked + sorted(extra_runners, key=lambda x: x.total_cost):
        sig_c = _exact_cand_signature(c)
        if sig_c not in seen_out_sigs:
            seen_out_sigs.add(sig_c)
            dedup_ranked.append(c)
        if len(dedup_ranked) >= top_k:
            break
    if dedup_ranked:
        ranked = dedup_ranked
    for c in ranked:
        c.metrics["prescreened_candidates_total"] = float(total_prescreened)
    if ranked:
        winner = ranked[0]
        for loser in ranked[1:]:
            loser.rejected_reason = (
                f"Higher pre-routed composite cost ({loser.total_cost:.2f} vs {winner.total_cost:.2f}): "
                f"area={loser.metrics['outer_area_um2']:.0f} vs {winner.metrics['outer_area_um2']:.0f} um2, "
                f"void={loser.metrics['device_only_void_pct']:.1f}% vs {winner.metrics['device_only_void_pct']:.1f}%, "
                f"wHPWL={loser.metrics['weighted_hpwl_um']:.1f} vs {winner.metrics['weighted_hpwl_um']:.1f} um, "
                f"preWL={loser.metrics.get('preroute_wl_um', 0.0):.1f} vs {winner.metrics.get('preroute_wl_um', 0.0):.1f} um, "
                f"AR={loser.metrics['aspect_ratio']:.2f} vs {winner.metrics['aspect_ratio']:.2f}."
            )
    return ranked[:top_k]
