"""Closed-Loop 4-Tier Analog Layout Auto-Synthesizer (Engines 3 -> 4 -> Level 0/1/2/3 -> Engines 1, 2, Label-Blind & 6-Gate Verifier).

Verification-driven analog co-design pipeline consuming unified `als.device_semantics`:
  1. Device Semantics (`normalize_circuit`):
       Fail-closed normalization of MOS (W_eff = fw * nf * m), Resistor (m parallel / s series),
       MIM Capacitor (PDK plate layers), and BJT (C/B/E + m). Rejects unsupported models or
       missing terminals immediately (`UNSUPPORTED` -> `FAIL`).
  2. Engine 3 (`analyze_circuit_topology`) & Engine 4 (`solve_floorplans`):
       Graph-based topology recognition + soft-module shape-curve 2D search + 2D compaction
       across 3 distinct topological families.
  3. 4-Tier Analog Materialization & Co-Design Routing (evaluated across ALL top-K candidates):
       * Level 0: Legal cross-instance abutted S/D diffusion sharing.
       * Level 1: Direct local device-integrated interconnect (common-gate & common-source
         M1 buses, local diode G-D straps, intra-array resistor M1 rails, concentric BJT
         outer-ring emitter straps, direct MIM plate parallel bridges + PDK-driven multi-cut
         via stacks, merged N-Well + unified well taps, and ALL top-level CDL ports!).
       * Level 2: Logical-group common-centroid matching (1st & 2nd order moments) +
         mirror-symmetric differential co-routing with physically grounded shields.
       * Level 3: Adaptive-pitch, PDK-calibrated J_route PathFinder A* for remaining
         inter-block trunks + guaranteed supply-tie completion.
  4. Strict Independent Physical & Electrical Verification (In-the-Loop on EVERY Candidate):
       * Label-Blind Physical Auditor (`audit_physical_equivalence`): metal+via connectivity
         blind to `.net` strings, zero floating shields/taps/plates, exact CDL equivalence.
       * Engine 1 (`extract_and_audit_geometry`): AA+POLY finger & S/D sharing audit.
       * Engine 2 (`audit_resistive_networks`): MNA G·V=I EM/IR with explicit `current_source`.
       * Full 6-Gate Internal Verifier (`verify_layout`): Gates 1-6 DRC/LVS-Lite/Density/Risk.
"""

from __future__ import annotations

import copy
import math
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Sequence, Set, Tuple

if TYPE_CHECKING:
    from ..verifier import SignoffReport

from ..device_semantics import NormalizedDevice, normalize_circuit
from ..ir import (
    BBox,
    ConstraintTierRecord,
    CriticalNetBudget,
    DeviceInstance,
    DifferentialPairSpec,
    FillKeepout,
    LayoutCell,
    MacroBox,
    MatchingGroup,
    compute_layout_geometry_fingerprint,
)
from ..pareto import compute_pareto_frontier
from ..pdk import PDKProfile
from ..plan_checker import ParsedCircuit, parse_cdl_subckt
from ..primitives import (
    add_mos_unit,
    add_via_array,
    add_via_stack,
    add_well_tap_strip,
    merge_contiguous_implants,
    mos_unit_footprint,
    place_abutted_mos_strip,
    place_guard_ring,
)
from ..router import add_power_rail, add_wire_h, add_wire_v
from .analog_router import RoutingReport, RoutingSpec, TerminalPin, route_analog_nets
from .floorplan_solver import FloorplanCandidate, PlacedBlock, solve_floorplans
from .geometry_extractor import GeometryExtractionReport, extract_and_audit_geometry
from .layout_critic import audit_layout_structure
from .physical_audit import PhysicalAuditReport, audit_physical_equivalence
from .resistive_network import ResistiveAuditReport, audit_resistive_networks
from .topology_analyzer import FunctionalBlock, TopologyAnalysis, analyze_circuit_topology


@dataclass
class CandidateEvaluation:
    name: str
    family: str
    feasible: bool
    real_width_um: float
    real_height_um: float
    real_area_um2: float
    real_aspect_ratio: float
    device_footprint_ratio_pct: float
    device_only_void_pct: float
    grid_routing_status: str
    physical_routing_status: str
    physical_audit_status: str
    strict_verify_level: str
    engine1_status: str
    engine2_status: str
    total_wire_length_um: float
    total_vias: int
    estimated_wire_c_fF: float
    worst_ir_mV: float
    worst_em_ratio: float
    composite_score: float
    rejected_reason: str = ""
    geometry_fingerprint: str = ""
    duplicate_of: str = ""
    final_total_wire_length_um: float = 0.0
    final_wire_c_fF: float = 0.0
    final_total_via_cuts: int = 0
    quality_score: float = 0.0
    crit_wire_c_fF: float = 0.0
    max_diff_rc_mismatch_pct: float = 0.0
    pareto_rank: Optional[int] = None
    is_pareto_optimal: bool = False
    dominated_by: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class SynthesisResult:
    top_cell: str
    selected_candidate: str
    selected_family: str
    topology: TopologyAnalysis
    candidates: List[FloorplanCandidate]
    candidate_evaluations: List[CandidateEvaluation]
    cell: LayoutCell
    routing: RoutingReport
    physical_audit: PhysicalAuditReport
    geometry_audit: GeometryExtractionReport
    resistive_audit: ResistiveAuditReport
    strict_report: Optional[SignoffReport]
    em_auto_repairs: int
    summary: Dict[str, Any]
    unsupported_devices: List[str] = field(default_factory=list)
    pareto_candidate_cells: Dict[str, LayoutCell] = field(default_factory=dict)

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "top_cell": self.top_cell,
            "selected_candidate": self.selected_candidate,
            "selected_family": self.selected_family,
            "em_auto_repairs": self.em_auto_repairs,
            "unsupported_devices": self.unsupported_devices,
            "summary": self.summary,
            "candidate_evaluations": [e.to_dict() for e in self.candidate_evaluations],
            "candidates": [c.to_dict() for c in self.candidates],
            "routing": self.routing.to_dict(),
            "physical_audit": self.physical_audit.to_dict(),
            "geometry_audit": self.geometry_audit.to_dict(),
            "resistive_audit": self.resistive_audit.to_dict(),
        }


def _build_symmetric_resistor_sequence(
    r_devs: Sequence[NormalizedDevice],
) -> List[NormalizedDevice]:
    """Build exact-count symmetric interdigitated resistor sequence independent of instance names."""
    ordered = sorted(
        r_devs,
        key=lambda r: (
            r.unit_count,
            tuple(sorted([r.terminals["PLUS"], r.terminals["MINUS"]])),
            r.inst_path,
        ),
    )
    seq: List[NormalizedDevice] = []
    for r in ordered:
        cnt = max(1, int(r.unit_count))
        left_n = cnt // 2
        right_n = cnt - left_n
        seq = ([r] * left_n) + seq + ([r] * right_n)
    return seq


def _build_2d_common_centroid_resistor_rows(
    r_devs: Sequence[NormalizedDevice],
    rows: int,
    act_cols: int,
) -> List[List[NormalizedDevice]]:
    """Distribute ratioed resistor units symmetrically across ALL 2D rows (common-centroid in X and Y!).

    Preserves EXACT per-instance unit counts while avoiding dumping all minority-ratio units
    into a single row (e.g., 4:20 across 3 rows -> balanced symmetric interdigitation across rows!).
    """
    n_act = sum(max(1, int(r.unit_count)) for r in r_devs)
    rows = max(1, min(rows, n_act))
    ordered = sorted(
        r_devs,
        key=lambda r: (
            r.unit_count,
            tuple(sorted([r.terminals["PLUS"], r.terminals["MINUS"]])),
            r.inst_path,
        ),
    )
    if rows == 1 or len(ordered) <= 1:
        seq = _build_symmetric_resistor_sequence(ordered)
        out_r: List[List[NormalizedDevice]] = []
        cur = 0
        for _ in range(rows):
            take = min(act_cols, n_act - cur)
            if take <= 0:
                break
            out_r.append(seq[cur : cur + take])
            cur += take
        return out_r

    # Compute exact row capacities summing to n_act (symmetric from center row outward)
    base_c = n_act // rows
    rem_c = n_act - base_c * rows
    row_caps = [base_c] * rows
    # Distribute remainder symmetrically starting from middle rows
    mid_order = sorted(range(rows), key=lambda idx: (abs(idx - 0.5 * (rows - 1)), idx))
    for k in range(rem_c):
        row_caps[mid_order[k]] += 1

    # Allocate each resistor's units proportionally and symmetrically across rows
    row_buckets: List[List[NormalizedDevice]] = [[] for _ in range(rows)]
    rem_cap = list(row_caps)
    for r in ordered:
        cnt = max(1, int(r.unit_count))
        # Ideal per-row share
        per_row = [0] * rows
        left_cnt = cnt
        # First assign balanced pairs to symmetric (ri, rows-1-ri) pairs so Y-centroid == array center!
        sym_pairs: List[Tuple[int, ...]] = []
        lo, hi = 0, rows - 1
        while lo < hi:
            sym_pairs.append((lo, hi))
            lo += 1
            hi -= 1
        if lo == hi:
            sym_pairs.append((lo,))
        # Order symmetric row pairs closest to the array's target Y mean-square radius (2nd-order RMS_Y matching!)
        # instead of dumping all minority units into the innermost center rows!
        cy_rows = 0.5 * (rows - 1)
        target_row_ms = sum((r_i - cy_rows) ** 2 for r_i in range(rows)) / float(max(rows, 1))
        sym_pairs.sort(key=lambda grp: (abs(((grp[0] - cy_rows) ** 2) - target_row_ms), len(grp), grp[0]))
        cur_row_sq = 0.0
        cur_row_n = 0
        changed = True
        while left_cnt > 0 and changed:
            changed = False
            # Greedily pick the available symmetric row pair minimizing running RMS_Y error to target_row_ms!
            cand_grps = [
                grp for grp in sym_pairs
                if left_cnt >= len(grp) and all(rem_cap[g] >= 1 for g in grp)
            ]
            if cand_grps:
                best_grp = min(
                    cand_grps,
                    key=lambda grp: abs(
                        ((cur_row_sq + sum((g - cy_rows) ** 2 for g in grp)) / (cur_row_n + len(grp))) - target_row_ms
                    ),
                )
                for g in best_grp:
                    per_row[g] += 1
                    rem_cap[g] -= 1
                cur_row_sq += sum((g - cy_rows) ** 2 for g in best_grp)
                cur_row_n += len(best_grp)
                left_cnt -= len(best_grp)
                changed = True
        # Assign any leftover odd units into rows with remaining capacity closest to center
        while left_cnt > 0:
            avail = [g for g in mid_order if rem_cap[g] > 0]
            if not avail:
                break
            g = avail[0]
            per_row[g] += 1
            rem_cap[g] -= 1
            left_cnt -= 1
        for ri, rc in enumerate(per_row):
            if rc > 0:
                row_buckets[ri].extend([r] * rc)

    # Inside each row, arrange symmetrically with 2nd-order RMS-matched column assignment!
    # Instead of bunching minority units at the center (+/-0.5p, causing rmsR > 3.0 on 4:20 Bandgap banks),
    # assign symmetric minority column pairs closest to the row's target mean-square radius -> rmsR ~ 1.0!
    final_rows: List[List[NormalizedDevice]] = []
    for ri, bkt in enumerate(row_buckets):
        if not bkt:
            continue
        by_inst: Dict[str, List[NormalizedDevice]] = defaultdict(list)
        for d in bkt:
            by_inst[d.inst_path].append(d)
        sub_ord = sorted(by_inst.values(), key=lambda lst: (len(lst), lst[0].unit_count, lst[0].inst_path))
        n_cols_r = len(bkt)
        if len(sub_ord) >= 2 and n_cols_r >= 4:
            row_slots: List[Optional[NormalizedDevice]] = [None] * n_cols_r
            cx_r = 0.5 * (n_cols_r - 1)
            target_ms = sum((c - cx_r) ** 2 for c in range(n_cols_r)) / float(n_cols_r)
            sym_col_pairs: List[Tuple[int, int]] = [(c, n_cols_r - 1 - c) for c in range(n_cols_r // 2)]
            center_slot: Optional[int] = (n_cols_r // 2) if (n_cols_r % 2 == 1) else None
            # Handle any odd-count members first: place singletons into center or mirrored half slots across top/bottom rows
            odd_leftovers: List[NormalizedDevice] = []
            pair_demands: List[Tuple[NormalizedDevice, int]] = []
            for lst in sub_ord:
                cnt_l = len(lst)
                if cnt_l % 2 == 1:
                    odd_leftovers.append(lst[0])
                if cnt_l // 2 > 0:
                    pair_demands.append((lst[0], cnt_l // 2))
            if odd_leftovers and center_slot is not None:
                row_slots[center_slot] = odd_leftovers.pop(0)
                center_slot = None
            # Pair any remaining odd units across opposite sides of one symmetric pair (mirrored on top vs bottom row!)
            while len(odd_leftovers) >= 2 and sym_col_pairs:
                d_a = odd_leftovers.pop(0)
                d_b = odd_leftovers.pop(0)
                best_p = min(sym_col_pairs, key=lambda pr: abs((pr[0] - cx_r) ** 2 - target_ms))
                sym_col_pairs.remove(best_p)
                if ri >= (len(row_buckets) // 2):
                    row_slots[best_p[0]], row_slots[best_p[1]] = d_b, d_a
                else:
                    row_slots[best_p[0]], row_slots[best_p[1]] = d_a, d_b
            # Assign minority symmetric pairs closest to target_ms so every member matches row rms_x!
            for d_rep, n_pairs in pair_demands[:-1]:
                cur_sq = 0.0
                cur_n = 0
                for _ in range(n_pairs):
                    if not sym_col_pairs:
                        break
                    best_p = min(
                        sym_col_pairs,
                        key=lambda pr: abs(((cur_sq + 2.0 * (pr[0] - cx_r) ** 2) / (cur_n + 2)) - target_ms),
                    )
                    sym_col_pairs.remove(best_p)
                    row_slots[best_p[0]] = d_rep
                    row_slots[best_p[1]] = d_rep
                    cur_sq += 2.0 * (best_p[0] - cx_r) ** 2
                    cur_n += 2
            # Fill remaining symmetric slots with the majority instance (and any leftover odd unit)
            if pair_demands:
                d_maj = pair_demands[-1][0]
                for c0, c1 in sym_col_pairs:
                    row_slots[c0] = d_maj
                    row_slots[c1] = d_maj
            if odd_leftovers:
                for idx_s in range(n_cols_r):
                    if row_slots[idx_s] is None and odd_leftovers:
                        row_slots[idx_s] = odd_leftovers.pop(0)
            row_seq = [d for d in row_slots if d is not None]
        else:
            row_seq = []
            for lst in sub_ord:
                ln = len(lst) // 2
                rn = len(lst) - ln
                if ri >= (len(row_buckets) // 2):
                    ln, rn = rn, ln
                row_seq = lst[:ln] + row_seq + lst[ln:]
        final_rows.append(row_seq)
    return final_rows


def _build_concentric_bjt_assignment(
    q_devs: Sequence[NormalizedDevice],
    rows: int,
    cols: int,
) -> Dict[Tuple[int, int], NormalizedDevice]:
    """Assign exact unit count per BJT instance from centroid outward (general for ANY 1:N or multi-ratio!)."""
    cr = 0.5 * (rows - 1)
    cc = 0.5 * (cols - 1)
    slots = [(r_i, c_i) for r_i in range(rows) for c_i in range(cols)]
    slots.sort(key=lambda rc: (round((rc[0] - cr) ** 2 + (rc[1] - cc) ** 2, 6), abs(rc[0] - cr), abs(rc[1] - cc), rc))

    ordered = sorted(q_devs, key=lambda q: (q.unit_count, q.terminals.get("E", ""), q.inst_path))
    assignment: Dict[Tuple[int, int], NormalizedDevice] = {}
    slot_idx = 0
    for q in ordered:
        for _ in range(max(1, int(q.unit_count))):
            if slot_idx < len(slots):
                assignment[slots[slot_idx]] = q
                slot_idx += 1
    return assignment


def _compute_logical_centroid_moments(
    cell: LayoutCell,
    groups: Dict[str, List[str]],
) -> Dict[str, Dict[str, float]]:
    """Compute exact 1st-order (cx, cy) and 2nd-order (M20, M02, M11) spatial moments per logical branch."""
    dmap = {d.name: d for d in cell.devices}
    all_pts = [
        (0.5 * (dmap[dn].x0 + dmap[dn].x1), 0.5 * (dmap[dn].y0 + dmap[dn].y1))
        for dlist in groups.values()
        for dn in dlist
        if dn in dmap
    ]
    if not all_pts:
        return {}
    gx = sum(p[0] for p in all_pts) / len(all_pts)
    gy = sum(p[1] for p in all_pts) / len(all_pts)
    out: Dict[str, Dict[str, float]] = {}
    for gname, dlist in groups.items():
        pts = [(0.5 * (dmap[dn].x0 + dmap[dn].x1), 0.5 * (dmap[dn].y0 + dmap[dn].y1)) for dn in dlist if dn in dmap]
        if not pts:
            continue
        n = float(len(pts))
        cx = sum(p[0] for p in pts) / n
        cy = sum(p[1] for p in pts) / n
        m20 = sum((p[0] - gx) ** 2 for p in pts) / n
        m02 = sum((p[1] - gy) ** 2 for p in pts) / n
        m11 = sum((p[0] - gx) * (p[1] - gy) for p in pts) / n
        out[gname] = {
            "count": len(pts),
            "cx_um": round(cx, 4),
            "cy_um": round(cy, 4),
            "m20_um2": round(m20, 4),
            "m02_um2": round(m02, 4),
            "m11_um2": round(m11, 4),
        }
    return out


def _materialize_candidate(
    circuit: ParsedCircuit,
    norm_devs: Sequence[NormalizedDevice],
    topo: TopologyAnalysis,
    cand: FloorplanCandidate,
    pdk: PDKProfile,
    net_width_overrides: Optional[Dict[str, float]] = None,
    net_min_cuts_overrides: Optional[Dict[str, int]] = None,
    branch_currents_mA: Optional[Dict[str, float]] = None,
    intent: Optional[Dict[str, Any]] = None,
    plan: Optional[Dict[str, Any]] = None,
    merge_implants: bool = False,
    share_diff_common_source: bool = False,
    lod_strategy: str = "baseline_1d",
) -> Tuple[LayoutCell, List[RoutingSpec], Dict[str, Any]]:
    """Materialize a 2D FloorplanCandidate using unified `NormalizedDevice` semantics + 4-tier co-design."""
    cell = LayoutCell(
        name=circuit.top_cell,
        pdk_name=pdk.name,
        expected_ports=list(circuit.ports),
        symmetry_axis_x=cand.symmetry_axis_x,
    )
    ndev_map: Dict[str, NormalizedDevice] = {d.inst_path: d for d in norm_devs}
    blk_map = {b.block_id: b for b in topo.blocks}
    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    # NEVER fabricate an unrequested AVDD or AVSS supply rail/pin on single-supply sub-blocks (e.g. CASCODE_4T)!
    vdd_net: Optional[str] = topo.power_nets[0] if topo.power_nets else None
    vss_net: Optional[str] = topo.ground_nets[0] if topo.ground_nets else None
    primary_tie_net: str = vss_net or vdd_net or (circuit.ports[-1] if circuit.ports else "AVSS")
    cell.power_nets = list(topo.power_nets) + list(topo.ground_nets)
    b_cur = dict(branch_currents_mA or {})

    # Pool of explicit shorted MOS dummies already declared in CDL (for exact 1:1 dummy reconciliation!)
    explicit_cdl_dummies: Dict[Tuple[str, float, str, int], List[NormalizedDevice]] = defaultdict(list)
    for d in norm_devs:
        if d.is_dummy and d.kind in ("nmos", "pmos"):
            fallback_tie = (vdd_net if d.kind == "pmos" else vss_net) or primary_tie_net
            tie = next(iter(set(d.terminals.values())), fallback_tie)
            d_eff_nf = 2 if (d.nf == 1 and d.m_parallel >= 2 and d.m_parallel % 2 == 0) else d.nf
            explicit_cdl_dummies[(d.kind, round(d.l_um, 3), tie, d_eff_nf)].append(d)

    net_terminals: Dict[str, List[TerminalPin]] = defaultdict(list)
    supply_attach_pts: Dict[str, List[Tuple[float, float, str]]] = defaultdict(list)
    local_connected_pins = 0
    total_device_pins = 0
    logical_match_moments: Dict[str, Any] = {}

    def _rec_pin(
        net: str,
        cx: float,
        cy: float,
        layer: str = "M1",
        prefer_horizontal: Optional[bool] = None,
        min_cuts: Optional[int] = None,
    ) -> None:
        if not net:
            return
        if net in supply_set:
            supply_attach_pts[net].append((pdk.snap(cx), pdk.snap(cy), layer))
        else:
            net_terminals[net].append(
                TerminalPin(net, pdk.snap(cx), pdk.snap(cy), layer, prefer_horizontal=prefer_horizontal, min_cuts=min_cuts)
            )

    # Pre-compute realistic supply current estimate & EM-compliant minimum widths (zero blind 2.0mA floor!)
    est_i_vdd = topo.net_constraints[vdd_net].estimated_current_mA if (vdd_net and vdd_net in topo.net_constraints) else 0.45
    est_i_vss = topo.net_constraints[vss_net].estimated_current_mA if (vss_net and vss_net in topo.net_constraints) else 0.45
    i_vdd = float(b_cur.get(vdd_net, max(0.35, min(2.5, est_i_vdd)))) if vdd_net else 0.45
    i_vss = float(b_cur.get(vss_net, max(0.35, min(2.5, est_i_vss)))) if vss_net else 0.45
    j_m1 = float(pdk.layer("M1").get("j_max_mA_um", 1.0))
    j_m2 = float(pdk.layer("M2").get("j_max_mA_um", 1.0))
    j_m3 = float(pdk.layer("M3").get("j_max_mA_um", 1.0))
    w_sbus_vdd = pdk.snap_up(max(0.86, i_vdd / j_m1 + 0.25))
    w_sbus_vss = pdk.snap_up(max(0.86, i_vss / j_m1 + 0.25))
    # Direct Level-1 M2 supply trunks are wide (1.15um) for ultra-low IR drop; PathFinder-routed power wires cap at 0.90um to preserve 1.20um grid DRC spacing (0.30um >= 0.28um)!
    w_m2_vdd = pdk.snap_up(max(1.15, i_vdd / j_m2 + 0.40))
    w_m2_vss = pdk.snap_up(max(1.15, i_vss / j_m2 + 0.40))
    w_route_pwr_vdd = pdk.snap_up(min(0.84, max(0.72, i_vdd / j_m2 + 0.14)))
    w_route_pwr_vss = pdk.snap_up(min(0.84, max(0.72, i_vss / j_m2 + 0.14)))
    v1_icut = float(pdk.via("V1").get("i_max_mA_per_cut", 0.30))
    # Keep single power via clusters at compact 2x2 (4 cuts = 0.90x0.90um, capacity 1.20mA) so they NEVER overhang onto adjacent trunks!
    pwr_cuts_vdd = max(4, min(4, int(math.ceil(i_vdd / max(v1_icut, 0.05)))))
    pwr_cuts_vss = max(4, min(4, int(math.ceil(i_vss / max(v1_icut, 0.05)))))

    def _build_symmetric_mirror_sequence(
        items: List[Tuple[NormalizedDevice, float, float, int]],
    ) -> List[Tuple[NormalizedDevice, float, float, int]]:
        """Universal 1D symmetric center-out interleaver guaranteeing dX == 0.000 um for ANY ratioed current mirror!"""
        by_b: Dict[Tuple[str, str], List[Tuple[NormalizedDevice, float, float, int]]] = defaultdict(list)
        for it in items:
            by_b[(it[0].terminals.get("G", ""), it[0].terminals.get("D", ""))].append(it)
        if len(by_b) <= 1:
            return list(items)
        # Deterministic ordering by (count ascending, key) — odd-count reference branch sits at exact center!
        groups = sorted(by_b.items(), key=lambda kv: (len(kv[1]), kv[0]))
        center_items: List[Tuple[NormalizedDevice, float, float, int]] = []
        pair_queues: List[List[Tuple[Any, Any]]] = []
        for _, ulist in groups:
            lst = list(ulist)
            if len(lst) % 2 == 1:
                center_items.append(lst.pop(0))
            pairs = [(lst[i], lst[i + 1]) for i in range(0, len(lst), 2)]
            if pairs:
                pair_queues.append(pairs)
        left_half: List[Tuple[NormalizedDevice, float, float, int]] = []
        right_half: List[Tuple[NormalizedDevice, float, float, int]] = []
        # Interleave pairs round-robin outward from center so every branch has identical centroid & small 2nd moment!
        while any(pair_queues):
            for pq in pair_queues:
                if pq:
                    a, b = pq.pop(0)
                    left_half.append(a)
                    right_half.append(b)
        return list(reversed(left_half)) + center_items + right_half

    def _build_2d_rms_balanced_mos_rows(
        items: List[Tuple[NormalizedDevice, float, float, int]],
    ) -> Optional[List[List[Tuple[NormalizedDevice, float, float, int]]]]:
        """General 2-row RMS-balanced common-centroid MOS matrix builder (for ANY ratioed/equal multi-branch group
        when every branch has an even unit count >= 2). Row 1 is the exact 180-deg reverse of Row 0 -> dX=0, dY=0!"""
        by_b: Dict[Tuple[str, str], List[Tuple[NormalizedDevice, float, float, int]]] = defaultdict(list)
        for it in items:
            by_b[(it[0].terminals.get("G", ""), it[0].terminals.get("D", ""))].append(it)
        if len(by_b) < 2 or any(len(v) < 2 or len(v) % 2 != 0 for v in by_b.values()):
            return None
        groups = sorted(by_b.items(), key=lambda kv: (len(kv[1]), kv[0]))
        ncols = len(items) // 2
        cx = 0.5 * (ncols - 1)
        target_ms = sum((c - cx) ** 2 for c in range(ncols)) / float(max(ncols, 1))
        row0: List[Optional[Tuple[NormalizedDevice, float, float, int]]] = [None] * ncols
        row1: List[Optional[Tuple[NormalizedDevice, float, float, int]]] = [None] * ncols
        free_cols: List[int] = list(range(ncols))
        # Assign minority branches first to slots minimizing running mean-square radius error to target_ms
        for g_idx, (_, ulist) in enumerate(groups):
            k_per_row = len(ulist) // 2
            r0_items = list(ulist[:k_per_row])
            r1_items = list(ulist[k_per_row:])
            if g_idx == len(groups) - 1:
                # Majority branch fills all remaining open slots identically in both rows (Row 1 mirrored)
                rem_c = sorted(free_cols)
                for ci, it0, it1 in zip(rem_c, r0_items, r1_items):
                    row0[ci] = it0
                    row1[ncols - 1 - ci] = it1
                free_cols.clear()
                break
            chosen_c: List[int] = []
            cur_sq = 0.0
            # Assign symmetric pairs first if k_per_row >= 2, else pick single slot closest to target_ms
            while len(chosen_c) + 2 <= k_per_row:
                sym_ps = [(c, ncols - 1 - c) for c in free_cols if c < ncols - 1 - c and (ncols - 1 - c) in free_cols]
                if not sym_ps:
                    break
                best_p = min(
                    sym_ps,
                    key=lambda pr: abs(((cur_sq + 2.0 * (pr[0] - cx) ** 2) / (len(chosen_c) + 2)) - target_ms),
                )
                chosen_c.extend([best_p[0], best_p[1]])
                cur_sq += 2.0 * (best_p[0] - cx) ** 2
                free_cols.remove(best_p[0])
                free_cols.remove(best_p[1])
            while len(chosen_c) < k_per_row and free_cols:
                best_c = min(
                    free_cols,
                    key=lambda c: (
                        abs(((cur_sq + (c - cx) ** 2) / (len(chosen_c) + 1)) - target_ms),
                        c,
                    ),
                )
                chosen_c.append(best_c)
                cur_sq += (best_c - cx) ** 2
                free_cols.remove(best_c)
            for ci, it0, it1 in zip(sorted(chosen_c), r0_items, r1_items):
                row0[ci] = it0
                row1[ncols - 1 - ci] = it1
        if any(x is None for x in row0) or any(x is None for x in row1):
            return None
        r0_out = [x for x in row0 if x is not None]
        r1_out = [x for x in row1 if x is not None]
        # Deterministic 2-opt pairwise column-swap polish keeping exact 180-deg symmetry (r1[c] = mirror of r0[ncols-1-c])!
        # Guarantees exact (0,0) 1st-order centroid for EVERY branch while directly minimizing 2nd-order RMS ratio
        # across ALL branches (fixes multi-branch 2x5/2x6/2x8 arrays where greedy sym_ps leaves the last branch bunched!).
        def _bkey(it_obj: Tuple[NormalizedDevice, float, float, int]) -> Tuple[str, str]:
            return (it_obj[0].terminals.get("G", ""), it_obj[0].terminals.get("D", ""))

        def _row_rms_obj(r0_cur: List[Tuple[NormalizedDevice, float, float, int]]) -> Tuple[float, float, float]:
            ms_by_b: Dict[Tuple[str, str], List[float]] = defaultdict(list)
            edge_cnt_by_b: Dict[Tuple[str, str], int] = defaultdict(int)
            tot_cnt_by_b: Dict[Tuple[str, str], int] = defaultdict(int)
            for ci_o, it_o in enumerate(r0_cur):
                bk_o = _bkey(it_o)
                # Include representative vertical contribution (dy/2)^2 / dx^2 ~ 1.5 so physical 2D RMS ratio is minimized!
                r2_eff = (ci_o - cx) ** 2 + 1.5
                ms_by_b[bk_o].append(r2_eff)
                tot_cnt_by_b[bk_o] += 1
                if ci_o == 0 or ci_o == ncols - 1:
                    edge_cnt_by_b[bk_o] += 1
            means = [sum(vs) / len(vs) for vs in ms_by_b.values() if vs]
            if len(means) < 2:
                return (0.0, 1.0, 0.0)
            # Jointly balance outer-edge LOD slot fraction across equal-multiplicity branches!
            # (When r0 puts A on left edge and B on right edge, exact 180-deg r1 puts B on left and A on right -> 0% LOD mismatch!)
            by_mult: Dict[int, List[float]] = defaultdict(list)
            for bk_o, tc_o in tot_cnt_by_b.items():
                by_mult[tc_o].append(edge_cnt_by_b[bk_o] / float(max(tc_o, 1)))
            edge_imbal = 0.0
            for frac_list in by_mult.values():
                if len(frac_list) >= 2:
                    edge_imbal = max(edge_imbal, max(frac_list) - min(frac_list))
            ratio = math.sqrt(max(means) / max(min(means), 1e-9))
            spread = max(means) - min(means)
            return (round(edge_imbal, 6), round(ratio, 6), round(spread, 6))

        best_obj = _row_rms_obj(r0_out)
        for _ in range(ncols * 2):
            improved_opt = False
            for i_s in range(ncols):
                for j_s in range(i_s + 1, ncols):
                    if _bkey(r0_out[i_s]) == _bkey(r0_out[j_s]):
                        continue
                    r0_out[i_s], r0_out[j_s] = r0_out[j_s], r0_out[i_s]
                    cand_obj = _row_rms_obj(r0_out)
                    if cand_obj < best_obj:
                        mi_s, mj_s = ncols - 1 - i_s, ncols - 1 - j_s
                        r1_out[mi_s], r1_out[mj_s] = r1_out[mj_s], r1_out[mi_s]
                        best_obj = cand_obj
                        improved_opt = True
                    else:
                        r0_out[i_s], r0_out[j_s] = r0_out[j_s], r0_out[i_s]
            if not improved_opt:
                break
        return [r0_out, r1_out]

    placed_ids_set = {p.block_id for p in cand.placed_blocks}
    has_explicit_res_dummies = any(d.is_dummy and d.kind == "resistor" for d in norm_devs)
    all_explicit_mos_dummies_total = sum(len(v) for v in explicit_cdl_dummies.values())

    pmos_blocks_bbs: List[Tuple[str, BBox]] = []
    nmos_blocks_bbs: List[Tuple[str, BBox]] = []
    quad_drain_blocks: Set[str] = set()
    # Edge dummies on non-supply-S rows that prefer horizontal M1 tie directly into their flanking well tap (zero M2 collision!)
    pending_dummy_ties: List[Tuple[str, str, str, float, float, float]] = []  # (block_id, tie_net, side, outer_x, tie_y, row_mid_x)
    supply_row_taps: List[Tuple[str, BBox, float, str]] = []
    cap_units_emitted: Dict[str, int] = defaultdict(int)
    direct_quad_exits: Dict[Tuple[str, str], Tuple[float, float, float, float]] = {}

    for pb in cand.placed_blocks:
        base_id = (
            pb.block_id.rsplit("_", 1)[0]
            if (pb.block_id.endswith(("_L", "_R")) and pb.block_id not in blk_map)
            else pb.block_id
        )
        fblk = blk_map.get(base_id)
        if fblk is None:
            continue
        cell.macros.append(MacroBox(pb.block_id, pb.x0, pb.y0, pb.x1, pb.y1, domain=pb.well_domain.lower()))

        # ==============================================================
        # 1. MOS BLOCKS (Exact W_eff + Logical Common-Centroid + Level-0 S/D Share + Level-1 Local Buses)
        # ==============================================================
        if pb.flavor in ("nmos", "pmos"):
            act_devs = [ndev_map[dn] for dn in pb.devices if dn in ndev_map and not ndev_map[dn].is_dummy]
            if not act_devs:
                continue

            # Expand each MOS instance into exact physical units preserving 100% exact W_eff:
            #   - Priority 1: Frozen plan.json match_group slot quantization (exact unit_fw, unit_nf, plan_slots!)
            #   - Priority 2: Explicit nf=1 CDL dummy pool preservation (never orphan explicit nf=1 CDL dummies!)
            #   - Priority 3: Default matched ABBA split / even nf=1->nf=2 fold for S/D abutment
            pm_cfg = fblk.unit_params.get("plan_match") if isinstance(fblk.unit_params.get("plan_match"), dict) else None
            pm_slot_cnt = pm_cfg.get("slot_count_by_inst") if pm_cfg else None
            pm_slot_nf = pm_cfg.get("slot_nf_by_inst") if pm_cfg else None
            pm_slot_fw = pm_cfg.get("slot_fw_by_inst") if pm_cfg else None
            blk_bulk_net_pre = next(
                (ndev_map[dn].terminals.get("B") for dn in pb.devices if dn in ndev_map and ndev_map[dn].terminals.get("B")),
                None,
            )
            tie_net_pre = (vdd_net if pb.flavor == "pmos" else vss_net) or blk_bulk_net_pre or primary_tie_net
            split_for_abba = (
                pm_cfg is None
                and fblk.matching_policy != "NONE"
                and fblk.block_type != "switch_bank"
                and len(act_devs) == 2
                and all(d.m_parallel == 1 and d.nf >= 2 and d.nf % 2 == 0 for d in act_devs)
            )
            expanded_units: List[Tuple[NormalizedDevice, float, float, int]] = []
            for d_obj in act_devs:
                if pm_slot_cnt and d_obj.inst_path in pm_slot_cnt:
                    u_cnt_p = max(1, int(pm_slot_cnt[d_obj.inst_path]))
                    u_nf_p = max(1, int(pm_slot_nf.get(d_obj.inst_path, d_obj.nf))) if pm_slot_nf else d_obj.nf
                    u_fw_p = float(pm_slot_fw.get(d_obj.inst_path, d_obj.fw_um)) if pm_slot_fw else d_obj.fw_um
                    for _ in range(u_cnt_p):
                        expanded_units.append((d_obj, u_fw_p, d_obj.l_um, u_nf_p))
                elif split_for_abba:
                    expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, d_obj.nf // 2))
                    expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, d_obj.nf // 2))
                elif (
                    d_obj.nf == 1
                    and d_obj.m_parallel >= 2
                    and d_obj.m_parallel % 2 == 0
                    and not explicit_cdl_dummies.get((pb.flavor, round(d_obj.l_um, 3), tie_net_pre, 1))
                ):
                    # Fold even-multiplicity single-finger MOS (m=2k, nf=1) into k double-finger units (nf=2)
                    # ONLY when the CDL did not explicitly declare nf=1 dummies for this exact pool!
                    for _ in range(d_obj.m_parallel // 2):
                        expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, 2))
                else:
                    for _ in range(max(1, d_obj.m_parallel)):
                        expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, d_obj.nf))

            fw_blk, l_blk, nf_blk = expanded_units[0][1], expanded_units[0][2], expanded_units[0][3]
            uniform_dims = all(
                abs(u[1] - fw_blk) < 1e-3 and abs(u[2] - l_blk) < 1e-3 and u[3] == nf_blk
                for u in expanded_units
            )

            # Determine row count & build true logical-group common-centroid grid!
            n_rows = max(1, min(pb.variant.rows, len(expanded_units)))
            # For 2D common-centroid diff pairs with 4+ units, ensure >= 2 rows (ABBA / BAAB -> exact 1st & 2nd order!)
            by_logical: Dict[Tuple[str, str], List[Tuple[NormalizedDevice, float, float, int]]] = defaultdict(list)
            for item in expanded_units:
                by_logical[(item[0].terminals.get("G", ""), item[0].terminals.get("D", ""))].append(item)
            is_two_branch_match = (
                len(by_logical) == 2
                and fblk.block_type != "switch_bank"
                and fblk.matching_policy != "NONE"
            )

            row_chunks: List[List[Tuple[NormalizedDevice, float, float, int]]] = []
            # Priority 1: General Constraint-Driven 2D Symbol Matrix from frozen plan.json (ZERO hardcoding!)
            if pm_cfg and pm_cfg.get("rows") and pm_cfg.get("symbol_map"):
                pm_rows_str: List[str] = list(pm_cfg["rows"])
                pm_smap: Dict[str, str] = dict(pm_cfg["symbol_map"])
                by_inst_pool: Dict[str, List[Tuple[NormalizedDevice, float, float, int]]] = defaultdict(list)
                for item in expanded_units:
                    by_inst_pool[item[0].inst_path].append(item)
                built_pm_rows: List[List[Tuple[NormalizedDevice, float, float, int]]] = []
                pm_ok = True
                for rstr in pm_rows_str:
                    rc_cur: List[Tuple[NormalizedDevice, float, float, int]] = []
                    for ch in rstr:
                        inst_t = pm_smap.get(ch)
                        if not inst_t or not by_inst_pool.get(inst_t):
                            pm_ok = False
                            break
                        rc_cur.append(by_inst_pool[inst_t].pop(0))
                    if not pm_ok:
                        break
                    if rc_cur:
                        built_pm_rows.append(rc_cur)
                if pm_ok and built_pm_rows and all(not v for v in by_inst_pool.values()):
                    row_chunks = built_pm_rows
                    n_rows = len(row_chunks)
            # Priority 2: Statistical 2D RMS-balanced matrix when plan/policy requests 2D common-centroid without explicit rows!
            is_diff_gate_blk = (
                pb.block_type == "diff_pair"
                or bool(fblk.unit_params.get("is_diff_gain_pair", False))
            )
            lod_mode_blk = str(lod_strategy or "baseline_1d").strip().lower()
            is_matched_load_mir_blk = (
                fblk.block_type in ("current_mirror", "active_load", "cascode_stack")
                and len(by_logical) >= 2
                and fblk.matching_policy != "NONE"
            )
            all_equal_logical = (len({len(v) for v in by_logical.values()}) == 1)
            single_common_g_blk = (len({k[0] for k in by_logical.keys() if k[0]}) <= 1)
            if (
                not row_chunks
                and len(by_logical) >= 2
                and (
                    (
                        fblk.matching_policy == "2D_COMMON_CENTROID"
                        and (n_rows >= 2 or (pm_cfg and pm_cfg.get("max_rms_ratio") is not None and float(pm_cfg["max_rms_ratio"]) <= 1.50))
                    )
                    or (
                        lod_mode_blk in ("2d_quad", "auto")
                        and pm_cfg is None
                        and is_matched_load_mir_blk
                        and all_equal_logical
                        and single_common_g_blk
                        and n_rows >= 2
                        and len(expanded_units) >= 4
                        and all(len(v) >= 2 and len(v) % 2 == 0 for v in by_logical.values())
                    )
                )
                and not is_diff_gate_blk
            ):
                bal_2d = _build_2d_rms_balanced_mos_rows(expanded_units)
                if bal_2d:
                    row_chunks = bal_2d
                    n_rows = len(row_chunks)
            if not row_chunks and is_two_branch_match:
                diff_order_idx: Dict[str, Tuple[int, str]] = {}
                for dp_idx, (dna, dnb) in enumerate(topo.diff_net_pairs):
                    diff_order_idx[dna] = (dp_idx, dna)
                    diff_order_idx[dnb] = (dp_idx, dnb)

                def _branch_sort_key(bk: Tuple[str, str]) -> Tuple[Any, ...]:
                    u0 = by_logical[bk][0][0]
                    # Align stacked mirrors/cascodes that share a differential net pair (D or S) in identical ABBA polarity!
                    for t_chk in ("S", "D", "G"):
                        tn = u0.terminals.get(t_chk, "")
                        if tn in diff_order_idx:
                            return (0, diff_order_idx[tn], bk)
                    return (1, (0, ""), bk)

                if fblk.block_type in ("current_mirror", "active_load", "cascode_stack"):
                    # Align downstream loads/mirrors/cascodes to the upstream diff_pair's exact (G, D) branch polarity!
                    upstream_drain_rank: Dict[str, Tuple[int, int]] = {}
                    for b_idx, blk_up in enumerate(topo.blocks):
                        if blk_up.block_type == "diff_pair":
                            up_devs = [ndev_map[dn] for dn in blk_up.devices if dn in ndev_map and not ndev_map[dn].is_dummy]
                            up_keys = sorted({(d_u.terminals.get("G", ""), d_u.terminals.get("D", "")) for d_u in up_devs})
                            for rk_i, (_ug, ud) in enumerate(up_keys):
                                if ud and ud not in upstream_drain_rank:
                                    upstream_drain_rank[ud] = (b_idx, rk_i)

                    def _downstream_sort_key(bk: Tuple[str, str]) -> Tuple[Any, ...]:
                        u0 = by_logical[bk][0][0]
                        for t_chk in ("S", "D", "G"):
                            tn = u0.terminals.get(t_chk, "")
                            if tn in upstream_drain_rank:
                                return (0, upstream_drain_rank[tn], bk)
                        return _branch_sort_key(bk)

                    k_sorted = sorted(by_logical.keys(), key=_downstream_sort_key)
                elif fblk.block_type == "cross_coupled" and pb.flavor == "pmos":
                    # Alternate branch polarity on complementary PMOS latch relative to NMOS latch sharing the
                    # same regenerative differential pair -> balances VOUTN/VOUTP vertical C to AVSS/AVDD/CLK!
                    my_gd = {n for k in by_logical.keys() for n in k if n}
                    has_comp_n_xcpl = any(
                        b_o.block_type == "cross_coupled" and b_o.flavor == "nmos" and my_gd.issubset(set(b_o.nets))
                        for b_o in topo.blocks
                    )
                    k_sorted = sorted(by_logical.keys(), reverse=has_comp_n_xcpl)
                else:
                    k_sorted = sorted(by_logical.keys())
                a_all = list(by_logical[k_sorted[0]])
                b_all = list(by_logical[k_sorted[1]])
                if len(a_all) == len(b_all):
                    n_each = len(a_all)
                    if n_each >= 4 and n_each % 2 == 0:
                        # 2D Common-Centroid Quad: Row 0 = A B B A, Row 1 = B A A B (0.000 um 1st & 2nd order!)
                        n_rows = 2
                        half = n_each // 2
                        a_r0, a_r1 = a_all[:half], a_all[half:]
                        b_r0, b_r1 = b_all[:half], b_all[half:]
                        h2 = half // 2
                        r0 = a_r0[:h2] + b_r0 + a_r0[h2:]
                        r1 = b_r1[:h2] + a_r1 + b_r1[h2:]
                        row_chunks = [r0, r1]
                    elif n_each == 2:
                        # 1D ABBA (or 2D AB / BA if 2 rows chosen)
                        if n_rows >= 2:
                            row_chunks = [[a_all[0], b_all[0]], [b_all[1], a_all[1]]]
                        else:
                            row_chunks = [[a_all[0], b_all[0], b_all[1], a_all[1]]]
                    else:
                        row_chunks = [[a_all[0], b_all[0]]]
            if not row_chunks:
                # For symmetric switch banks (e.g. clocked precharge pairs on diff nets), mirror each
                # differential drain pair (na, nb) across X=0 -> [A_L, B_L, ..., B_R, A_R] while preserving nf>=2 S/D sharing!
                if fblk.block_type == "switch_bank" and len(expanded_units) >= 2:
                    diff_pmap = {}
                    for da, db in topo.diff_net_pairs:
                        diff_pmap[da] = db
                        diff_pmap[db] = da
                    rem_sw = list(expanded_units)
                    sw_left: List[Tuple[NormalizedDevice, float, float, int]] = []
                    sw_right: List[Tuple[NormalizedDevice, float, float, int]] = []
                    used_idx: Set[int] = set()
                    for idx_i, item_i in enumerate(rem_sw):
                        if idx_i in used_idx:
                            continue
                        dn_i = item_i[0].terminals.get("D", "")
                        partner_d = diff_pmap.get(dn_i)
                        found_j = None
                        if partner_d:
                            for idx_j in range(idx_i + 1, len(rem_sw)):
                                if idx_j not in used_idx and rem_sw[idx_j][0].terminals.get("D", "") == partner_d:
                                    found_j = idx_j
                                    break
                        if found_j is not None:
                            used_idx.add(idx_i)
                            used_idx.add(found_j)
                            # Align left/right ordering to already-placed upstream pins (e.g. DIFF/XCPL)
                            # so differential switch drains connect straight vertically with ZERO crossover!
                            pts_i_prev = net_terminals.get(dn_i, [])
                            pts_j_prev = net_terminals.get(partner_d, [])
                            if pts_i_prev and pts_j_prev:
                                x_i_avg = sum(t.cx for t in pts_i_prev) / len(pts_i_prev)
                                x_j_avg = sum(t.cx for t in pts_j_prev) / len(pts_j_prev)
                                put_i_left = (x_i_avg <= x_j_avg) if abs(x_i_avg - x_j_avg) > 0.20 else (dn_i <= partner_d)
                            else:
                                put_i_left = (dn_i <= partner_d)
                            if put_i_left:
                                sw_left.append(item_i)
                                sw_right.append(rem_sw[found_j])
                            else:
                                sw_left.append(rem_sw[found_j])
                                sw_right.append(item_i)
                    unpaired_sw = [rem_sw[k] for k in range(len(rem_sw)) if k not in used_idx]
                    row_chunks = [sw_left + unpaired_sw + list(reversed(sw_right))]
                # For multi-branch current mirrors / matched rows, build exact symmetric center-out sequence -> dX = 0.000!
                elif len(by_logical) >= 2 and fblk.matching_policy != "NONE":
                    has_odd_branch = any(len(v) % 2 == 1 for v in by_logical.values())
                    if (not has_odd_branch) and (len(expanded_units) > 10 or (n_rows >= 2 and len(expanded_units) >= 8)):
                        bal_auto = _build_2d_rms_balanced_mos_rows(expanded_units)
                        if bal_auto:
                            row_chunks = bal_auto
                            n_rows = len(row_chunks)
                    if not row_chunks:
                        sym_seq = _build_symmetric_mirror_sequence(expanded_units)
                        # Keep 1 row when odd-count branch exists so dX == 0 and dY == 0 mathematically!
                        if has_odd_branch or len(sym_seq) <= 10:
                            row_chunks = [sym_seq]
                        else:
                            half_n = len(sym_seq) // 2
                            row_chunks = [sym_seq[:half_n], list(reversed(sym_seq[half_n:]))]
                else:
                    per_row = int(math.ceil(len(expanded_units) / n_rows))
                    for r_i in range(n_rows):
                        ch = expanded_units[r_i * per_row : (r_i + 1) * per_row]
                        if ch:
                            row_chunks.append(ch)

            blk_bulk_net = next(
                (ndev_map[dn].terminals.get("B") for dn in pb.devices if dn in ndev_map and ndev_map[dn].terminals.get("B")),
                None,
            )
            tie_net = (vdd_net if pb.flavor == "pmos" else vss_net) or blk_bulk_net or primary_tie_net
            w_sbus_row = w_sbus_vdd if (vdd_net and tie_net == vdd_net) else w_sbus_vss
            # Leave 2.60um central routing channel between 2D quad diff-pair / diff-gain rows (both 2x2 AB/BA and 2x4 ABBA/BAAB) for exact 0% symmetric cross-strapping!
            is_2d_quad_diff = (
                is_diff_gate_blk
                and len(row_chunks) == 2
                and len(row_chunks[0]) in (2, 4)
                and len(row_chunks[1]) == len(row_chunks[0])
            )
            is_ext_both_blk = (str(pdk.devices.get(pb.flavor, {}).get("mos_sd_style", "internal")) == "external_both")
            is_compact_quad_share = bool(share_diff_common_source and is_2d_quad_diff)
            row_gap = (
                ((2.70 if is_compact_quad_share else 2.45) if is_ext_both_blk else (2.45 if is_compact_quad_share else 2.30))
                if is_2d_quad_diff
                else pdk.snap_up(max(1.50 if len(row_chunks) >= 2 else 1.35, w_sbus_row + 0.62))
            )
            row_y = pb.y0
            logical_member_units: Dict[str, List[str]] = defaultdict(list)
            src_member_units: Dict[str, List[str]] = defaultdict(list)
            block_dummy_names: List[str] = []
            quad_row_units: List[List[Tuple[DeviceInstance, Dict[str, Any]]]] = []

            # Check whether CDL explicitly supplied dummies for this (flavor, L, tie_net, nf_blk) pool
            dum_pool_key = (pb.flavor, round(l_blk, 3), tie_net, nf_blk)
            has_explicit_pool = bool(explicit_cdl_dummies.get(dum_pool_key))
            # Count how many remaining MOS blocks share this exact dummy pool so last consumer takes any extra pair cleanly!
            rem_pool_blocks = sum(
                1 for p_rem in cand.placed_blocks
                if p_rem.flavor == pb.flavor and p_rem.block_id != pb.block_id
                and any(
                    ndev_map.get(dn) and not ndev_map[dn].is_dummy and round(ndev_map[dn].l_um, 3) == round(l_blk, 3)
                    for dn in p_rem.devices
                )
            )

            for r_i, chunk in enumerate(row_chunks):
                specs: List[Dict[str, Any]] = []
                # Determine symmetric edge dummy pairs per row:
                #   1. Explicit CDL dummy pool conservation
                #   2. LOD-saturation end-dummy extension when `lod_strategy` is `extended_dummy` or `auto` on 1D strips
                sd_w_pre = float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.50))
                lod_sat_um = float(pdk.reliability.get("lod_saturation_um", 5.0))
                od_edge_um = float(pdk.devices.get(pb.flavor, {}).get("lod_outer_sd_um", 0.48))
                extra_edge_pairs = 1
                if (
                    fblk.requires_dummies
                    and has_explicit_pool
                    and r_i == len(row_chunks) - 1
                    and rem_pool_blocks == 0
                    and len(explicit_cdl_dummies[dum_pool_key]) >= 4
                ):
                    extra_edge_pairs = len(explicit_cdl_dummies[dum_pool_key]) // 2
                elif (
                    fblk.requires_dummies
                    and not has_explicit_pool
                    and len(row_chunks) == 1
                    and is_matched_load_mir_blk
                    and lod_mode_blk in ("2d_quad", "extended_dummy", "auto")
                    and uniform_dims
                    and fblk.sd_sharing
                    and nf_blk >= 2
                    and (nf_blk % 2 == 0)
                ):
                    u_span_lod = max(nf_blk * (l_blk + sd_w_pre), 0.5)
                    extra_edge_pairs = max(1, int(math.ceil(max(0.0, lod_sat_um - od_edge_um) / u_span_lod)))

                def _make_dum_spec(side_tag: str, pair_idx: int) -> Optional[Dict[str, Any]]:
                    if has_explicit_pool and explicit_cdl_dummies[dum_pool_key]:
                        d_cdl = explicit_cdl_dummies[dum_pool_key].pop(0)
                        d_nf = d_cdl.m_parallel if (d_cdl.nf == 1 and d_cdl.m_parallel in (2, 4)) else d_cdl.nf
                        return {
                            "name": d_cdl.inst_path.replace("/", "_"),
                            "is_dummy": True,
                            "nets": {"S": tie_net, "D": tie_net, "G": tie_net, "B": tie_net},
                            "role": "TRUE_DUMMY",
                            "member": d_cdl.inst_path,
                            "model": d_cdl.model,
                            "fw": d_cdl.fw_um, "l": d_cdl.l_um, "nf": d_nf,
                        }
                    if not has_explicit_pool:
                        ref_c = chunk[0] if side_tag == "L" else chunk[-1]
                        suffix_pi = "" if pair_idx == 0 else f"_{pair_idx}"
                        return {
                            "name": f"{pb.block_id}_r{r_i}_d{side_tag}{suffix_pi}",
                            "is_dummy": True,
                            "nets": {"S": tie_net, "D": tie_net, "G": tie_net, "B": tie_net},
                            "role": "TRUE_DUMMY",
                            "model": ref_c[0].model,
                            "fw": ref_c[1], "l": ref_c[2], "nf": ref_c[3],
                        }
                    return None

                if fblk.requires_dummies:
                    for pi in range(extra_edge_pairs):
                        ds = _make_dum_spec("L", pi)
                        if ds:
                            specs.append(ds)

                for idx_c, (d_obj, fw_u, l_u, nf_u) in enumerate(chunk):
                    t = dict(d_obj.terminals)
                    t.setdefault("B", tie_net)
                    specs.append({
                        "name": f"{pb.block_id}_r{r_i}_{d_obj.inst_path.replace('/', '_')}_{idx_c}",
                        "is_dummy": False,
                        "nets": t,
                        "role": "ACTIVE",
                        "member": d_obj.inst_path,
                        "model": d_obj.model,
                        "fw": fw_u, "l": l_u, "nf": nf_u,
                    })

                if fblk.requires_dummies:
                    for pi in range(extra_edge_pairs):
                        ds = _make_dum_spec("R", pi)
                        if ds:
                            specs.append(ds)

                act_s_nets = {sp["nets"].get("S", "") for sp in specs if not sp["is_dummy"]}
                act_d_nets_pre = {sp["nets"].get("D", "") for sp in specs if not sp["is_dummy"] if sp["nets"].get("D")}
                sd_w_blk = float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.50))
                abut_pitch_ok = (len(act_d_nets_pre) <= 2) or (nf_blk * (l_blk + sd_w_blk) >= 1.45)
                same_all_dims = all(
                    abs(sp["fw"] - fw_blk) < 1e-3 and abs(sp["l"] - l_blk) < 1e-3 and sp["nf"] == nf_blk
                    for sp in specs
                )
                can_abut_supply = (
                    len(act_s_nets) == 1
                    and next(iter(act_s_nets)) == tie_net
                )
                can_abut_diff_cs = (
                    share_diff_common_source
                    and fblk.block_type == "diff_pair"
                    and len(act_s_nets) == 1
                )
                can_abut = (
                    uniform_dims
                    and same_all_dims
                    and fblk.sd_sharing
                    and abut_pitch_ok
                    and nf_blk >= 2
                    and (nf_blk % 2 == 0)
                    and (can_abut_supply or can_abut_diff_cs)
                    and fblk.block_type != "cross_coupled"
                    and not (lod_mode_blk == "isolated_od" and is_matched_load_mir_blk)
                )

                if can_abut:
                    strip = place_abutted_mos_strip(
                        cell, pdk,
                        group_name=f"{pb.block_id}_r{r_i}",
                        kind=pb.flavor,
                        specs=specs,
                        center_x=pb.cx,
                        y0=row_y,
                        fw_um=fw_blk,
                        l_um=l_blk,
                        nf_per_unit=nf_blk,
                        gate_side="bottom" if (is_2d_quad_diff and r_i == 1) else "top",
                        add_nwell=(pb.flavor == "pmos"),
                        domain="analog",
                        external_source_bus=(fw_blk < 1.25),
                    )
                    # FIX: place_abutted_mos_strip returns `instances` (NOT `all_units`!)
                    row_units = strip.get("instances") or []
                    row_bb = strip["bbox"]
                else:
                    gap_x = 0.16 if nf_blk == 1 else 0.62
                    u_dims = [mos_unit_footprint(pdk, pb.flavor, sp["fw"], sp["l"], sp["nf"]) for sp in specs]
                    tot_w = sum(d[0] for d in u_dims) + max(0, len(specs) - 1) * gap_x
                    sx = pdk.snap(pb.cx - 0.5 * tot_w)
                    row_units = []
                    for sp, (uw_i, _) in zip(specs, u_dims):
                        du = add_mos_unit(
                            cell, pdk, sp["name"], pb.flavor,
                            x0=sx, y0=row_y, fw_um=sp["fw"], l_um=sp["l"], nf=sp["nf"],
                            nets=sp["nets"], is_dummy=sp["is_dummy"],
                            add_nwell=(pb.flavor == "pmos"),
                            gate_side="bottom" if (is_2d_quad_diff and r_i == 1) else "top",
                            group=pb.block_id, member=sp.get("member", ""),
                            device_role=sp["role"],
                            external_source_bus=(sp["fw"] < 1.25 and len(act_s_nets) == 1),
                        )
                        du.params["model"] = sp.get("model", pb.flavor)
                        row_units.append(du)
                        sx = pdk.snap(sx + uw_i + gap_x)
                    row_bb = BBox(
                        min(u.x0 for u in row_units), min(u.y0 for u in row_units),
                        max(u.x1 for u in row_units), max(u.y1 for u in row_units),
                    )

                assert len(row_units) == len(specs), f"Unit count mismatch in {pb.block_id}: {len(row_units)} != {len(specs)}"

                if pb.flavor == "pmos":
                    pmos_blocks_bbs.append((pb.block_id, row_bb))
                else:
                    nmos_blocks_bbs.append((pb.block_id, row_bb))

                # --- LEVEL 1 DIRECT LOCAL ANALOG INTERCONNECT ---
                act_row_pairs = [(u, sp) for u, sp in zip(row_units, specs) if not u.is_dummy]
                dum_row_units = [u for u in row_units if u.is_dummy]
                quad_row_units.append(act_row_pairs)
                row_mid_x = 0.5 * (row_bb.x0 + row_bb.x1)
                is_ext_both_mos_row = (str(pdk.devices.get(pb.flavor, {}).get("mos_sd_style", "internal")) == "external_both")
                for u, sp in zip(row_units, specs):
                    u.params["model"] = sp.get("model", pb.flavor)
                    if u.is_dummy:
                        u.member = sp.get("member", u.name)
                        block_dummy_names.append(u.name)
                        gx0, gy0, gx1, gy1 = u.terminals["G"]
                        sx0, sy0, sx1, sy1 = u.terminals["S"]
                        dx0, dy0, dx1, dy1 = u.terminals["D"]
                        # Tie dummy G/S/D ONLY on its OUTER side (away from active neighbor's M1 gate bus -> ZERO 0.15um spacing collision!)
                        u_cx = 0.5 * (u.x0 + u.x1)
                        s_bars_u = u.params.get("s_bar_xs") or []
                        if s_bars_u:
                            outer_sx = pdk.snap(min(s_bars_u) if u_cx < row_mid_x else max(s_bars_u))
                        else:
                            outer_sx = pdk.snap(sx0 + 0.15) if u_cx < row_mid_x else pdk.snap(sx1 - 0.15)
                        d_cx = pdk.snap(0.5 * (dx0 + dx1))
                        if is_ext_both_mos_row and s_bars_u:
                            # Solid M1 dummy tie plate up to S external top bar (stays >=0.25um clear of adjacent abutted
                            # active Gate bars!), plus centered vertical stub at d_cx up into dummy's own G bar!
                            orig_du = u.params.get("pcell_origin_xy")
                            du_y0_m1 = pdk.snap(float(orig_du[1]) + 0.04) if orig_du else pdk.snap(min(sy0, dy0))
                            du_y1_s = pdk.snap(float(orig_du[1]) + float(u.params.get("fw_um", fw_blk)) + 0.42) if orig_du else pdk.snap(max(sy1, dy1))
                            cell.add_rect(
                                "M1",
                                pdk.snap(min(s_bars_u) - 0.14), du_y0_m1,
                                pdk.snap(max(s_bars_u) + 0.14), du_y1_s,
                                net=tie_net, role="guard",
                            )
                            if max(sy1, dy1, gy1) > du_y1_s + 0.05:
                                add_wire_v(cell, pdk, "M1", d_cx, pdk.snap(du_y1_s - 0.26), pdk.snap(max(sy1, dy1, gy1)), 0.24, net=tie_net, role="guard")
                            if min(sy0, dy0, gy0) < du_y0_m1 - 0.05:
                                add_wire_v(cell, pdk, "M1", d_cx, pdk.snap(min(sy0, dy0, gy0)), pdk.snap(du_y0_m1 + 0.26), 0.24, net=tie_net, role="guard")
                        else:
                            if not is_ext_both_mos_row:
                                add_wire_v(cell, pdk, "M1", outer_sx, min(sy0, gy0), max(sy1, gy1), 0.24, net=tie_net, role="guard")
                            add_wire_v(cell, pdk, "M1", d_cx, min(sy0, dy0, gy0), max(sy1, dy1, gy1), 0.24, net=tie_net, role="guard")
                            # For single-finger (nf==1) dummies, S lies left of G and D lies right of G ->
                            # add compact horizontal M1 tie across dummy's own G bar so G/S/D are 100% shorted!
                            if int(sp.get("nf", 2)) == 1:
                                add_wire_h(
                                    cell, pdk, "M1",
                                    pdk.snap(min(outer_sx, gx0) - 0.10),
                                    pdk.snap(max(d_cx, gx1) + 0.10),
                                    pdk.snap(0.5 * (gy0 + gy1)),
                                    0.24, net=tie_net, role="guard",
                                )
                        continue
                    u.member = sp.get("member", u.name)
                    lkey = f"{sp['nets'].get('G', '')}__{sp['nets'].get('D', '')}"
                    logical_member_units[lkey].append(u.name)
                    src_member_units[u.member].append(u.name)
                    total_device_pins += 3

                # 1a. Common-Gate local horizontal M1 bus inside this row (when ALL active units in row share G!)
                row_g_nets = {sp["nets"].get("G", "") for _, sp in act_row_pairs if sp["nets"].get("G")}
                row_d_nets = {sp["nets"].get("D", "") for _, sp in act_row_pairs if sp["nets"].get("D")}
                row_gate_is_bot = (is_2d_quad_diff and r_i == 1)
                is_ext_both_mos = (str(pdk.devices.get(pb.flavor, {}).get("mos_sd_style", "internal")) == "external_both")
                g_tap_dy = (-0.05 if row_gate_is_bot else 0.05) if is_ext_both_mos else 0.0
                w_g_m1 = 0.23 if is_ext_both_mos else 0.28
                g_bus_done: Set[str] = set()
                d_bus_done: Set[str] = set()
                row_g_bus_span: Optional[Tuple[float, float, float]] = None
                if len(row_g_nets) == 1 and len(act_row_pairs) >= 2:
                    gn = next(iter(row_g_nets))
                    gbs = [u.terminals["G"] for u, _ in act_row_pairs if u.terminals.get("G")]
                    if gbs and (max(b[1] for b in gbs) - min(b[1] for b in gbs) < 0.05):
                        gy_mid = pdk.snap(0.5 * (gbs[0][1] + gbs[0][3]))
                        gx_min = min(b[0] for b in gbs)
                        gx_max = max(b[2] for b in gbs)
                        has_common_d = (len(row_d_nets) == 1 and len(act_row_pairs) >= 2 and not is_2d_quad_diff)
                        has_diode_unit = (gn in row_d_nets and len(row_d_nets) >= 2 and not is_2d_quad_diff)
                        add_wire_h(cell, pdk, "M1", gx_min, gx_max, gy_mid, w_g_m1, net=gn, role="route")
                        g_bus_done.add(gn)
                        row_g_bus_span = (gx_min, gx_max, gy_mid)
                        local_connected_pins += len(gbs) - 1
                        nc_g = topo.net_constraints.get(gn)
                        is_sym_clk_g = bool(nc_g and nc_g.role == "clock" and pb.symmetry_axis_x is not None and gx_min <= cand.symmetry_axis_x <= gx_max)
                        if is_sym_clk_g:
                            gx_exit = pdk.snap(cand.symmetry_axis_x)
                        elif has_common_d or has_diode_unit:
                            gx_exit = pdk.snap(gx_min + 0.50)
                        else:
                            gx_exit = pdk.snap(0.5 * (gx_min + gx_max))
                        _rec_pin(gn, gx_exit, pdk.snap(gy_mid + g_tap_dy), "M1", prefer_horizontal=True, min_cuts=2 if has_common_d else None)

                # 1a-iii. Multi-Branch Row Level-1 Horizontal M2 Drain Collector Buses (for ANY multi-drain mirror/load row!)
                # Collapses N scattered drain M1 pins per branch into ONE clean horizontal M2 collector track + 1 exit pin!
                if (
                    len(row_d_nets) >= 2
                    and not is_2d_quad_diff
                    and pb.block_type != "cross_coupled"
                    and not is_ext_both_mos
                    and fw_blk >= 1.80
                ):
                    multi_d_nets = sorted(
                        dn_c for dn_c in row_d_nets
                        if dn_c not in supply_set
                        and dn_c not in g_bus_done
                        and sum(1 for _, sp_c in act_row_pairs if sp_c["nets"].get("D") == dn_c) >= 2
                    )
                    ref_db_m = next((u.terminals.get("D") for u, _ in act_row_pairs if u.terminals.get("D")), None)
                    if multi_d_nets and ref_db_m is not None:
                        v1_12_h = max(pdk.via_footprint("V1", 1, 2)[1], pdk.via_footprint("V1", 1, 2)[3])
                        v1_21_h = max(pdk.via_footprint("V1", 2, 1)[1], pdk.via_footprint("V1", 2, 1)[3])
                        v1_31_h = max(pdk.via_footprint("V1", 3, 1)[1], pdk.via_footprint("V1", 3, 1)[3])
                        min_tp_12 = pdk.snap_up(v1_12_h + pdk.layer_spacing("M2") + 0.04)
                        min_tp_21 = pdk.snap_up(v1_21_h + pdk.layer_spacing("M2") + 0.04)
                        min_tp_31 = pdk.snap_up(v1_31_h + pdk.layer_spacing("M2") + 0.04)
                        # Keep V1 M1-pad strictly flush inside [ref_db_m[1], ref_db_m[3]]; for 1x2 horizontal V1,
                        # leave extra top clearance below the Gate V1 M2 pad so M2 spacing >= PDK min + 0.04um!
                        margin_31 = pdk.snap_up(0.5 * v1_31_h + 0.02)
                        margin_21 = pdk.snap_up(0.5 * v1_21_h + 0.02)
                        margin_12_bot = pdk.snap_up(0.5 * v1_12_h + 0.04)
                        margin_12_top = pdk.snap_up(0.5 * v1_12_h + pdk.layer_spacing("M2") + 0.06)
                        avail_31 = (ref_db_m[3] - margin_31) - (ref_db_m[1] + margin_31)
                        avail_21 = (ref_db_m[3] - margin_21) - (ref_db_m[1] + margin_21)
                        avail_12 = (ref_db_m[3] - margin_12_top) - (ref_db_m[1] + margin_12_bot)
                        can_31 = (
                            fw_blk >= 3.20
                            and avail_31 >= 0.0
                            and (len(multi_d_nets) == 1 or (avail_31 / max(len(multi_d_nets) - 1, 1)) >= min_tp_31)
                        )
                        can_21 = (
                            avail_21 >= 0.0
                            and (len(multi_d_nets) == 1 or (avail_21 / max(len(multi_d_nets) - 1, 1)) >= min_tp_21)
                        )
                        sd_pitch_12 = float(l_blk) + float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.50))
                        has_diff_in_row = any(
                            dna_c in multi_d_nets and dnb_c in multi_d_nets
                            for dna_c, dnb_c in topo.diff_net_pairs
                        )
                        can_12 = (
                            (not can_21)
                            and has_diff_in_row
                            and sd_pitch_12 >= 0.98
                            and avail_12 >= 0.0
                            and (len(multi_d_nets) == 1 or (avail_12 / max(len(multi_d_nets) - 1, 1)) >= min_tp_12)
                        )
                        v1_rows_col = 3 if can_31 else (2 if can_21 else 1)
                        use_min_tp = min_tp_31 if can_31 else (min_tp_21 if can_21 else min_tp_12)
                        if can_31:
                            y_col_lo = pdk.snap(ref_db_m[1] + margin_31)
                            y_col_hi = pdk.snap(ref_db_m[3] - margin_31)
                        elif can_21:
                            y_col_lo = pdk.snap(ref_db_m[1] + margin_21)
                            y_col_hi = pdk.snap(ref_db_m[3] - margin_21)
                        else:
                            y_col_lo = pdk.snap(ref_db_m[1] + margin_12_bot)
                            y_col_hi = pdk.snap(ref_db_m[3] - margin_12_top)
                        avail_col_h = max(0.0, y_col_hi - y_col_lo)
                        max_tracks = (int(math.floor(avail_col_h / use_min_tp)) + 1) if (y_col_hi >= y_col_lo and (can_31 or can_21 or can_12)) else 0
                        if len(multi_d_nets) <= max_tracks:
                            track_pitch = (avail_col_h / float(len(multi_d_nets) - 1)) if len(multi_d_nets) > 1 else 0.0
                            y_start_tr = pdk.snap(0.5 * (y_col_lo + y_col_hi) - 0.5 * (len(multi_d_nets) - 1) * track_pitch)
                            w_m2_col = 0.52 if (len(multi_d_nets) == 1 or track_pitch >= use_min_tp + 0.12) else 0.36
                            # Precompute exact X spans per drain net so differential partner drains share IDENTICAL symmetric span & mirrored exits!
                            dxs_by_net: Dict[str, List[float]] = {}
                            for dn_m in multi_d_nets:
                                dxs_m_pre: List[float] = []
                                for du_m, sp_m in act_row_pairs:
                                    if sp_m["nets"].get("D") != dn_m:
                                        continue
                                    db_m = du_m.terminals.get("D")
                                    if not db_m:
                                        continue
                                    dx_m = pdk.snap(0.5 * (db_m[0] + db_m[2])) if (db_m[2] - db_m[0]) <= 0.55 else pdk.snap(db_m[0] + 0.15)
                                    dxs_m_pre.append(dx_m)
                                dxs_by_net[dn_m] = sorted(dxs_m_pre)
                            diff_partner_row: Dict[str, str] = {}
                            for dna_r, dnb_r in topo.diff_net_pairs:
                                if dna_r in dxs_by_net and dnb_r in dxs_by_net:
                                    diff_partner_row[dna_r] = dnb_r
                                    diff_partner_row[dnb_r] = dna_r
                            for tr_i, dn_m in enumerate(multi_d_nets):
                                y_tr = pdk.snap(y_start_tr + tr_i * track_pitch)
                                dxs_m = dxs_by_net[dn_m]
                                for dx_m in dxs_m:
                                    if v1_rows_col >= 3:
                                        add_via_array(cell, pdk, "V1", dx_m, y_tr, rows=v1_rows_col, cols=1, net=dn_m, role="signal_critical")
                                    elif v1_rows_col == 2:
                                        add_via_stack(cell, pdk, "M1", "M2", dx_m, y_tr, net=dn_m, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                                    else:
                                        add_via_stack(cell, pdk, "M1", "M2", dx_m, y_tr, net=dn_m, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                if len(dxs_m) >= 2:
                                    dp_p = diff_partner_row.get(dn_m)
                                    if dp_p and len(dxs_by_net.get(dp_p, [])) >= 2:
                                        all_pair_xs = dxs_m + dxs_by_net[dp_p]
                                        bar_lo = min(all_pair_xs)
                                        bar_hi = max(all_pair_xs)
                                        p_tr_idx = multi_d_nets.index(dp_p)
                                        y_tr_p = pdk.snap(y_start_tr + p_tr_idx * track_pitch)
                                        y_mid_pr = pdk.snap(0.5 * (y_tr + y_tr_p))
                                        # Extend outward >=0.95um past outermost V1 pad and jog vertically to IDENTICAL y_mid_pr
                                        # so both differential exits have dX=0, dY=0, equal bar length, and zero V2-vs-V1 congestion!
                                        is_left_dn = (dn_m < dp_p)
                                        ex_x_m = pdk.snap(bar_lo - 0.95) if is_left_dn else pdk.snap(bar_hi + 0.95)
                                        add_wire_h(cell, pdk, "M2", min(bar_lo, ex_x_m) - 0.18, max(bar_hi, ex_x_m) + 0.18, y_tr, w_m2_col, net=dn_m, role="route")
                                        if abs(y_mid_pr - y_tr) >= 0.05:
                                            add_wire_v(cell, pdk, "M2", ex_x_m, min(y_tr, y_mid_pr) - 0.18, max(y_tr, y_mid_pr) + 0.18, w_m2_col, net=dn_m, role="route")
                                        d_bus_done.add(dn_m)
                                        local_connected_pins += len(dxs_m) - 1
                                        _rec_pin(dn_m, ex_x_m, y_mid_pr, "M2", prefer_horizontal=True)
                                    else:
                                        add_wire_h(cell, pdk, "M2", min(dxs_m) - 0.16, max(dxs_m) + 0.16, y_tr, w_m2_col, net=dn_m, role="route")
                                        d_bus_done.add(dn_m)
                                        local_connected_pins += len(dxs_m) - 1
                                        nc_m = topo.net_constraints.get(dn_m)
                                        if nc_m and nc_m.role == "output":
                                            ex_x_m = max(dxs_m)
                                        elif tr_i % 2 == 0:
                                            ex_x_m = min(dxs_m)
                                        else:
                                            ex_x_m = max(dxs_m)
                                        _rec_pin(dn_m, ex_x_m, y_tr, "M2", prefer_horizontal=True)

                # 1a-iii-ext. Foundry `external_both` (connectSD="Both", Gate Top) differential multi-drain collector bars:
                # Drain M1 bars already exit cleanly BELOW AA at y_d_ext = diff_y0 - 0.40 (100% clear of S fingers!).
                # Strap matched differential multi-unit drains (e.g. OA CMIR_4 VOUTN/VOUTP) onto two equal-span M2 tracks
                # below AA with symmetric +/-0.95um outer exits at identical y_mid -> enables exact mirror co-routing!
                if (
                    len(row_d_nets) >= 2
                    and not is_2d_quad_diff
                    and pb.block_type != "cross_coupled"
                    and is_ext_both_mos
                    and not row_gate_is_bot
                ):
                    multi_d_ext = sorted(
                        dn_c for dn_c in row_d_nets
                        if dn_c not in supply_set
                        and dn_c not in g_bus_done
                        and dn_c not in d_bus_done
                        and sum(1 for _, sp_c in act_row_pairs if sp_c["nets"].get("D") == dn_c) >= 2
                    )
                    ext_diff_pairs_row = [
                        (dna_c, dnb_c) for dna_c, dnb_c in topo.diff_net_pairs
                        if dna_c in multi_d_ext and dnb_c in multi_d_ext
                    ]
                    if len(ext_diff_pairs_row) == 1:
                        dna_e, dnb_e = sorted(ext_diff_pairs_row[0])
                        ref_u_e = act_row_pairs[0][0]
                        orig_e = ref_u_e.params.get("pcell_origin_xy")
                        ref_db_e = ref_u_e.terminals.get("D")
                        if ref_db_e is not None:
                            y_d_ext = pdk.snap((float(orig_e[1]) if orig_e else (ref_db_e[1] - 0.35)) - 0.40)
                            # Drop M1 drain stubs below y_d_ext to two separate M2 tracks (y_tr_hi, y_tr_lo) so
                            # VOUTP/VOUTN M2 collector bars NEVER touch y_d_ext V1 pads of any 3rd branch (e.g. N_TAIL)
                            # and NEVER cross each other on M2 (M1 passes cleanly underneath M2)!
                            step_ext = pdk.snap_up(max(0.72, 0.22 + 0.18 + pdk.layer_spacing("M2") + 0.04))
                            y_tr_hi = pdk.snap(y_d_ext - step_ext)
                            y_tr_lo = pdk.snap(y_tr_hi - step_ext)
                            dxs_e: Dict[str, List[float]] = {dna_e: [], dnb_e: []}
                            for du_e, sp_e in act_row_pairs:
                                dn_e = sp_e["nets"].get("D", "")
                                if dn_e in dxs_e and du_e.terminals.get("D"):
                                    db_e = du_e.terminals["D"]
                                    dx_e = pdk.snap(0.5 * (db_e[0] + db_e[2])) if (db_e[2] - db_e[0]) <= 0.55 else pdk.snap(db_e[0] + 0.15)
                                    dxs_e[dn_e].append(dx_e)
                            if len(dxs_e[dna_e]) >= 2 and len(dxs_e[dnb_e]) >= 2:
                                all_ex = sorted(dxs_e[dna_e] + dxs_e[dnb_e])
                                bar_lo_e, bar_hi_e = all_ex[0], all_ex[-1]
                                ex_l_e = pdk.snap(bar_lo_e - 1.25)
                                ex_r_e = pdk.snap(bar_hi_e + 1.25)
                                m1_sp_e = pdk.layer_spacing("M1") + 0.06
                                m2_sp_e = pdk.layer_spacing("M2") + 0.06
                                # Verify the below-row corridor [y_tr_lo, y_tr_hi] clears ALL M2 rects, ALL below-row M1/devices!
                                ext_m2_clear = not any(
                                    r.layer == "M2" and r.net and r.net not in (dna_e, dnb_e)
                                    and r.x0 < ex_r_e + 0.30 + m2_sp_e and (ex_l_e - 0.30 - m2_sp_e) < r.x1
                                    and r.y0 < y_tr_hi + 0.25 + m2_sp_e and (y_tr_lo - 0.25 - m2_sp_e) < r.y1
                                    for r in cell.rects
                                )
                                # Check M1 clearance ONLY around actual vertical stub columns `dx_e` (never false-triggering
                                # on a 3rd branch's M1 bar at unrelated X columns like N_TAIL!)
                                ext_m1_clear = not any(
                                    r.layer == "M1" and r.net and r.net != dn_chk
                                    and r.x0 < dx_chk + 0.45 + m1_sp_e and (dx_chk - 0.45 - m1_sp_e) < r.x1
                                    and r.y0 < y_d_ext + 0.14 + m1_sp_e and (y_trk_chk - 0.22 - m1_sp_e) < r.y1
                                    for dn_chk, y_trk_chk in ((dna_e, y_tr_lo), (dnb_e, y_tr_hi))
                                    for dx_chk in dxs_e[dn_chk]
                                    for r in cell.rects
                                )
                                ext_dev_clear = not any(
                                    (not d_o.is_dummy) and d_o.group != pb.block_id
                                    and d_o.x0 < ex_r_e + 0.40 and (ex_l_e - 0.40) < d_o.x1
                                    and d_o.y1 > y_tr_lo - 0.45 and d_o.y0 < y_d_ext
                                    for d_o in cell.devices
                                )
                                if ext_m2_clear and ext_m1_clear and ext_dev_clear:
                                    y_mid_e = pdk.snap(0.5 * (y_tr_lo + y_tr_hi))
                                    for dn_cur, y_trk_e, ex_x_e in (
                                        (dna_e, y_tr_lo, ex_l_e),
                                        (dnb_e, y_tr_hi, ex_r_e),
                                    ):
                                        for dx_e in sorted(dxs_e[dn_cur]):
                                            add_wire_v(cell, pdk, "M1", dx_e, y_trk_e - 0.14, y_d_ext + 0.14, 0.28, net=dn_cur, role="route")
                                            add_via_stack(cell, pdk, "M1", "M2", dx_e, y_trk_e, net=dn_cur, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                        add_wire_h(cell, pdk, "M2", min(bar_lo_e, ex_x_e) - 0.18, max(bar_hi_e, ex_x_e) + 0.18, y_trk_e, 0.36, net=dn_cur, role="route")
                                        if abs(y_mid_e - y_trk_e) >= 0.05:
                                            add_wire_v(cell, pdk, "M2", ex_x_e, min(y_trk_e, y_mid_e) - 0.18, max(y_trk_e, y_mid_e) + 0.18, 0.36, net=dn_cur, role="route")
                                        d_bus_done.add(dn_cur)
                                        local_connected_pins += len(dxs_e[dn_cur]) - 1
                                        _rec_pin(dn_cur, ex_x_e, y_mid_e, "M2", prefer_horizontal=True)

                # 1a-ii. Common-Drain local horizontal M2 bus (when ALL active units in row share D -> 1 pin instead of N, 0 G/D lift collisions!)
                if len(row_d_nets) == 1 and len(act_row_pairs) >= 2 and not is_2d_quad_diff:
                    dn_all = next(iter(row_d_nets))
                    if dn_all not in supply_set and dn_all not in g_bus_done:
                        d_pts_row: List[Tuple[float, float]] = []
                        for du, _ in act_row_pairs:
                            db = du.terminals.get("D")
                            gb = du.terminals.get("G")
                            if not db:
                                continue
                            dx_p = pdk.snap(0.5 * (db[0] + db[2])) if (db[2] - db[0]) <= 0.55 else pdk.snap(db[0] + 0.15)
                            g_is_bot = (gb is not None and gb[3] < db[1])
                            if is_ext_both_mos and not g_is_bot:
                                orig_d = du.params.get("pcell_origin_xy")
                                dy_p = pdk.snap((float(orig_d[1]) if orig_d else (db[1] - 0.35)) - 0.40)
                                ph_d = True
                            elif (db[3] - db[1]) >= 0.96:
                                dy_p = pdk.snap(db[3] - 0.52) if g_is_bot else pdk.snap(db[1] + 0.52)
                                ph_d = False
                            elif (db[3] - db[1]) >= 0.70:
                                # Medium-height drain with internal S bottom strap: +0.14um clears BOTH S strap & G V1 pad!
                                dy_p = pdk.snap(db[3] - 0.14) if g_is_bot else pdk.snap(db[1] + 0.14)
                                ph_d = True
                            else:
                                # Compact external-S-bus drain (fw < 1.25um, no internal S strap): +0.08um clears G V1 pad on M2!
                                dy_p = pdk.snap(db[3] - 0.08) if g_is_bot else pdk.snap(db[1] + 0.08)
                                ph_d = True
                            if (not is_ext_both_mos) and (db[3] - db[1]) >= 2.20 and not g_is_bot:
                                dy_p = pdk.snap(db[1] + 0.92)
                                add_via_array(cell, pdk, "V1", dx_p, dy_p, rows=3, cols=1, net=dn_all, role="signal_critical")
                            else:
                                add_via_stack(cell, pdk, "M1", "M2", dx_p, dy_p, net=dn_all, role="signal_critical", min_cuts=2, prefer_horizontal=ph_d)
                            d_pts_row.append((dx_p, dy_p))
                        if len(d_pts_row) >= 2:
                            dy_bus = d_pts_row[0][1]
                            dx_lo = min(p[0] for p in d_pts_row)
                            dx_hi = max(p[0] for p in d_pts_row)
                            add_wire_h(cell, pdk, "M2", dx_lo - 0.16, dx_hi + 0.16, dy_bus, 0.48 if fw_blk >= 2.20 else 0.30, net=dn_all, role="route")
                            d_bus_done.add(dn_all)
                            local_connected_pins += len(d_pts_row) - 1
                            _rec_pin(dn_all, dx_hi, dy_bus, "M2", prefer_horizontal=True)

                # 1b. Common-Source local horizontal bus:
                #   - For Foundry `external_both` (connectSD="Both") with Top gate: route wide EM-safe M2 bus across AA
                #     with distributed vertical 2x1 V1 cuts onto every S finger (zero M1 crowding near Top Gate bar!).
                #   - Otherwise: horizontal M1 bus placed AWAY from Gate side.
                row_s_nets = {sp["nets"].get("S", "") for _, sp in act_row_pairs if sp["nets"].get("S")}
                s_bus_done: Set[str] = set()
                if len(row_s_nets) == 1 and act_row_pairs:
                    sn = next(iter(row_s_nets))
                    is_sup_s = sn in supply_set
                    tie_units = list(row_units) if (is_sup_s and sn == tie_net) else [u for u, _ in act_row_pairs]
                    if is_ext_both_mos and not row_gate_is_bot:
                        ref_u = tie_units[0]
                        orig_xy = ref_u.params.get("pcell_origin_xy")
                        diff_y0_ref = float(orig_xy[1]) if orig_xy else (row_bb.y0 + 0.43)
                        fw_ref = float(ref_u.params.get("fw_um", fw_blk))
                        sd_pitch_s = float(l_blk) + float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.54))
                        can_2x2_s = (sd_pitch_s - 0.15 - 0.45) >= (pdk.layer_spacing("M1") + 0.02) and fw_ref >= 1.25
                        if pb.block_type != "cross_coupled" and fw_ref >= 0.95:
                            # Non-cross-coupled external_both row: tap EVERY S finger inside AA into a wide EM-safe M2 bus!
                            # Use 2x2 V1 when pitch & fw allow; use 2x1 vertical V1 (width 0.38um -> 0.45um clear of D fingers!)
                            # on short-channel / compact-width rows -> ZERO 0.23um M1 EM bottleneck & ZERO current crowding!
                            y_sbus = pdk.snap(diff_y0_ref + 0.5 * fw_ref)
                            w_sb = (w_sbus_vdd if sn == vdd_net else w_sbus_vss) if is_sup_s else 0.42
                            w_sb_min = (0.90 if fw_ref >= 1.25 else 0.70) if is_sup_s else 0.42
                            w_sb = pdk.snap_up(max(w_sb, w_sb_min))
                            uniq_sxs: List[float] = []
                            seen_sk: Set[int] = set()
                            for su in tie_units:
                                for sbx in (su.params.get("s_bar_xs") or []):
                                    sx_c = pdk.snap(float(sbx))
                                    sk = int(round(sx_c * 1000))
                                    if sk not in seen_sk:
                                        seen_sk.add(sk)
                                        uniq_sxs.append(sx_c)
                            uniq_sxs.sort()
                            v_cols = 2 if can_2x2_s else 1
                            v_role = ("power" if is_sup_s else "route") if v_cols == 2 else ("device" if is_sup_s else "route")
                            for sx_c in uniq_sxs:
                                add_via_array(cell, pdk, "V1", sx_c, y_sbus, rows=2, cols=v_cols, net=sn, role=v_role)
                            if uniq_sxs:
                                pad_x = 0.45 if v_cols == 2 else 0.25
                                bx0 = pdk.snap(min(uniq_sxs) - pad_x)
                                bx1 = pdk.snap(max(uniq_sxs) + pad_x)
                                add_wire_h(cell, pdk, "M2", bx0, bx1, y_sbus, w_sb, net=sn, role="power" if is_sup_s else "route")
                                s_bus_done.add(sn)
                                local_connected_pins += max(0, len(act_row_pairs) - 1)
                                if is_sup_s:
                                    supply_row_taps.append((sn, BBox(bx0, row_bb.y0, bx1, row_bb.y1), y_sbus, "M2"))
                                else:
                                    _rec_pin(sn, pdk.snap(0.5 * (bx0 + bx1)), y_sbus, "M2", prefer_horizontal=True)
                        elif pb.block_type == "cross_coupled" and fw_ref >= 1.20:
                            # Cross-coupled latch (vertical M2 inside AA on inner units & horizontal M3 at top/bottom):
                            # Route EM-safe horizontal M3 power/source bus cleanly through center of AA (y = diff_y0 + 0.5*fw),
                            # tapping outer/clear S fingers with 2x1 vertical V1+V2 (0.41um M2 clear of 1b-ii vertical M2 bars!)
                            y_sbus = pdk.snap(diff_y0_ref + 0.5 * fw_ref)
                            w_m3_sb = pdk.snap_up(max(0.60, (i_vdd if sn == vdd_net else i_vss) / j_m3 + 0.20)) if is_sup_s else 0.42
                            xc_cc = pdk.snap(0.5 * (row_bb.x0 + row_bb.x1))
                            tap_sxs: List[float] = []
                            seen_sk: Set[int] = set()
                            for idx_tu, su in enumerate(tie_units):
                                sb_list = sorted(pdk.snap(float(x)) for x in (su.params.get("s_bar_xs") or []))
                                if not sb_list:
                                    continue
                                if su.is_dummy and is_sup_s:
                                    # Solid M1 dummy tie plate (S=D=G=supply) prevents 0.22um M1_2 slits between V1 pads and dummy D/S bars!
                                    cell.add_rect(
                                        "M1",
                                        pdk.snap(sb_list[0] - 0.19), pdk.snap(diff_y0_ref + 0.04),
                                        pdk.snap(sb_list[-1] + 0.19), pdk.snap(diff_y0_ref + fw_ref + 0.42),
                                        net=sn, role="guard",
                                    )
                                su_cx = 0.5 * (su.x0 + su.x1)
                                # Inner active units (closest to xc_cc) only tap their OUTERMOST S finger (clear of xc_cc +/- 0.42 M2!)
                                is_inner_act = (not su.is_dummy) and abs(su_cx - xc_cc) < 2.20
                                pick_xs = ([sb_list[0]] if su_cx < xc_cc else [sb_list[-1]]) if is_inner_act else sb_list
                                for sx_c in pick_xs:
                                    sk = int(round(sx_c * 1000))
                                    if sk not in seen_sk:
                                        seen_sk.add(sk)
                                        tap_sxs.append(sx_c)
                            tap_sxs.sort()
                            if tap_sxs:
                                v_role_cc = "device" if is_sup_s else "route"
                                for sx_c in tap_sxs:
                                    add_via_array(cell, pdk, "V1", sx_c, y_sbus, rows=2, cols=1, net=sn, role=v_role_cc)
                                    add_via_array(cell, pdk, "V2", sx_c, y_sbus, rows=2, cols=1, net=sn, role=v_role_cc)
                                bx0 = pdk.snap(min(tap_sxs) - 0.30)
                                bx1 = pdk.snap(max(tap_sxs) + 0.30)
                                add_wire_h(cell, pdk, "M3", bx0, bx1, y_sbus, w_m3_sb, net=sn, role="power" if is_sup_s else "route")
                                s_bus_done.add(sn)
                                local_connected_pins += max(0, len(act_row_pairs) - 1)
                                if is_sup_s:
                                    supply_attach_pts[sn].append((pdk.snap(bx0 + 0.25), y_sbus, "M3"))
                                    supply_attach_pts[sn].append((pdk.snap(bx1 - 0.25), y_sbus, "M3"))
                                else:
                                    _rec_pin(sn, pdk.snap(0.5 * (bx0 + bx1)), y_sbus, "M3", prefer_horizontal=True)
                        else:
                            # Ultra-short-fw fallback: merge native S top bars on M1
                            y_sbus = pdk.snap(diff_y0_ref + fw_ref + 0.305)
                            s_xs = [float(sbx) for su in tie_units for sbx in (su.params.get("s_bar_xs") or [])]
                            if s_xs:
                                bx0 = pdk.snap(min(s_xs) - 0.15)
                                bx1 = pdk.snap(max(s_xs) + 0.15)
                                add_wire_h(cell, pdk, "M1", bx0, bx1, y_sbus, 0.23, net=sn, role="route")
                                s_bus_done.add(sn)
                                local_connected_pins += max(0, len(act_row_pairs) - 1)
                                if is_sup_s:
                                    for side_x, edge_x in ((pdk.snap(bx0 - 0.90), bx0), (pdk.snap(bx1 + 0.90), bx1)):
                                        add_wire_h(cell, pdk, "M1", min(side_x, edge_x), max(side_x, edge_x), y_sbus, 0.23, net=sn, role="route")
                                        add_via_stack(cell, pdk, "M1", "M2", side_x, y_sbus, net=sn, role="power", min_cuts=max(4, pwr_cuts_vdd if sn == vdd_net else pwr_cuts_vss))
                                        supply_attach_pts[sn].append((side_x, y_sbus, "M2"))
                                else:
                                    side_x = pdk.snap(bx0 - 0.70)
                                    add_wire_h(cell, pdk, "M1", side_x - 0.15, bx0 + 0.15, y_sbus, 0.23, net=sn, role="route")
                                    _rec_pin(sn, side_x, y_sbus, "M1", prefer_horizontal=True)
                    elif is_ext_both_mos and row_gate_is_bot:
                        # Gate on Bottom: S top bar is ALREADY at [diff_y1+0.19, diff_y1+0.42] with NO Gate on top ->
                        # merge ONE flush solid M1 bus directly onto S top bar (zero U-shaped vertical leg notches!)
                        ref_u = tie_units[0]
                        orig_xy = ref_u.params.get("pcell_origin_xy")
                        diff_y1_ref = (float(orig_xy[1]) + float(ref_u.params["fw_um"])) if orig_xy else (row_bb.y1 - 0.43)
                        w_sb = (w_sbus_vdd if sn == vdd_net else w_sbus_vss) if is_sup_s else 0.38
                        w_sb = pdk.snap_up(max(w_sb, 0.38))
                        y_sbus_lo = pdk.snap(diff_y1_ref + 0.19)
                        y_sbus = pdk.snap(y_sbus_lo + 0.5 * w_sb)
                        s_xs = [float(sbx) for su in tie_units for sbx in (su.params.get("s_bar_xs") or [])]
                        if s_xs:
                            bx0 = pdk.snap(min(s_xs) - 0.15)
                            bx1 = pdk.snap(max(s_xs) + 0.15)
                            add_wire_h(cell, pdk, "M1", bx0, bx1, y_sbus, w_sb, net=sn, role="power" if is_sup_s else "route")
                            s_bus_done.add(sn)
                            local_connected_pins += max(0, len(act_row_pairs) - 1)
                            if is_sup_s:
                                supply_row_taps.append((sn, BBox(bx0, row_bb.y0, bx1, row_bb.y1), y_sbus, "M1"))
                            else:
                                _rec_pin(sn, pdk.snap(0.5 * (bx0 + bx1)), y_sbus, "M1", prefer_horizontal=True)
                    else:
                        w_sb = (w_sbus_vdd if sn == vdd_net else w_sbus_vss) if is_sup_s else 0.48
                        y_sbus = (
                            pdk.snap(row_bb.y1 + 0.5 * w_sb + (0.24 if is_ext_both_mos else 0.18))
                            if row_gate_is_bot
                            else pdk.snap(row_bb.y0 - 0.5 * w_sb - 0.18)
                        )
                        # Connect ALL active units AND supply-tied dummy units (when sn == tie_net) into y_sbus!
                        s_xs: List[float] = []
                        for su in tie_units:
                            sb = su.terminals.get("S")
                            if not sb:
                                continue
                            sx_l = pdk.snap(sb[0] + 0.15)
                            r_tag = "guard" if su.is_dummy else ("device" if is_sup_s else "route")
                            y_from = pdk.snap(sb[3] - 0.16) if row_gate_is_bot else y_sbus
                            y_to = y_sbus if row_gate_is_bot else pdk.snap(sb[1] + 0.16)
                            w_sdrop = 0.30 if (not is_sup_s) else 0.26
                            add_wire_v(cell, pdk, "M1", sx_l, min(y_from, y_to), max(y_from, y_to), w_sdrop, net=sn, role=r_tag)
                            s_xs.append(sx_l)
                            if (sb[2] - sb[0]) > 0.80:
                                sx_r = pdk.snap(sb[2] - 0.15)
                                add_wire_v(cell, pdk, "M1", sx_r, min(y_from, y_to), max(y_from, y_to), w_sdrop, net=sn, role=r_tag)
                                s_xs.append(sx_r)
                            elif fw_blk < 1.25 and su.params.get("s_bar_xs"):
                                # Exact S bar X centers when external_source_bus omitted internal s_bus!
                                for sbx in su.params.get("s_bar_xs", []):
                                    sx_c = pdk.snap(float(sbx))
                                    if abs(sx_c - sx_l) > 0.40:
                                        add_wire_v(cell, pdk, "M1", sx_c, min(y_from, y_to), max(y_from, y_to), w_sdrop, net=sn, role=r_tag)
                                        s_xs.append(sx_c)
                        if s_xs:
                            bx0 = min(min(s_xs) - 0.14, pdk.snap(row_bb.x0 + 0.15)) if is_sup_s else (min(s_xs) - 0.14)
                            bx1 = max(max(s_xs) + 0.14, pdk.snap(row_bb.x1 - 0.15)) if is_sup_s else (max(s_xs) + 0.14)
                            add_wire_h(cell, pdk, "M1", bx0, bx1, y_sbus, w_sb, net=sn, role="power" if is_sup_s else "route")
                            s_bus_done.add(sn)
                            local_connected_pins += max(0, len(act_row_pairs) - 1)
                            if is_sup_s:
                                supply_row_taps.append((sn, BBox(bx0, row_bb.y0, bx1, row_bb.y1), y_sbus, "M1"))
                            else:
                                _rec_pin(sn, 0.5 * (bx0 + bx1), y_sbus, "M1", prefer_horizontal=True)
                # Non-supply-S rows (diff pair, cascode pair, cross-coupled N-latch): record outer-edge dummy ties
                # so they bridge cleanly on M1 into the flanking well tap (zero M2 collision with quad drain exits!),
                # falling back to supply_attach_pts at the GATE corner only if no well tap sits on that side!
                if dum_row_units and (len(row_s_nets) != 1 or next(iter(row_s_nets)) != tie_net):
                    for du in dum_row_units:
                        sb = du.terminals.get("S")
                        gb_d = du.terminals.get("G")
                        if not sb:
                            continue
                        du_cx = 0.5 * (du.x0 + du.x1)
                        side_d = "L" if du_cx < row_mid_x else "R"
                        s_bars_d = sorted(pdk.snap(float(x)) for x in (du.params.get("s_bar_xs") or []))
                        dx_d = du.terminals.get("D")
                        if is_ext_both_mos and dx_d:
                            # Extend M1 tie cleanly all the way into d_cx (merging S0 & D0 -> zero 0.22um M1_2 notch!)
                            outer_dx = pdk.snap(0.5 * (dx_d[0] + dx_d[2]))
                        elif s_bars_d:
                            outer_dx = s_bars_d[0] if side_d == "L" else s_bars_d[-1]
                        else:
                            outer_dx = pdk.snap(sb[0] + 0.15) if side_d == "L" else pdk.snap(sb[2] - 0.15)
                        tie_dy = pdk.snap(0.5 * (du.y0 + du.y1))
                        pending_dummy_ties.append((pb.block_id, tie_net, side_d, outer_dx, tie_dy, row_mid_x))

                # 1b-ii. Level-1 Symmetric 1D ABBA Cross-Coupled Latch Strap ([A_L, B_L, B_R, A_R]):
                # Internally closes the local positive-feedback cross-coupling on M1/M2/M3 with EXACT equal length,
                # EXACT equal via cuts (16 vs 16), and exact mirrored exit pins (-x_out, y_mid) & (+x_out, y_mid)
                # so Engine 5 achieves 100% exact mirror co-routing (dL=0%, dC=0%, dVia=0, zero M4 over latch)!
                if (
                    pb.block_type == "cross_coupled"
                    and len(act_row_pairs) == 4
                    and not (is_2d_quad_diff and r_i == 1)
                ):
                    u0, sp0 = act_row_pairs[0]
                    u1, sp1 = act_row_pairs[1]
                    u2, sp2 = act_row_pairs[2]
                    u3, sp3 = act_row_pairs[3]
                    na_x = sp0["nets"].get("G", "")
                    nb_x = sp0["nets"].get("D", "")
                    if (
                        na_x and nb_x and na_x != nb_x
                        and sp3["nets"].get("G") == na_x and sp3["nets"].get("D") == nb_x
                        and sp1["nets"].get("G") == nb_x and sp1["nets"].get("D") == na_x
                        and sp2["nets"].get("G") == nb_x and sp2["nets"].get("D") == na_x
                    ):
                        g0, g1, g2, g3 = [u.terminals["G"] for u in (u0, u1, u2, u3)]
                        d0, d1, d2, d3 = [u.terminals["D"] for u in (u0, u1, u2, u3)]
                        x0_g, x1_g, x2_g, x3_g = [pdk.snap(0.5 * (g[0] + g[2])) for g in (g0, g1, g2, g3)]
                        x0_d, x1_d, x2_d, x3_d = [
                            pdk.snap(0.5 * (d[0] + d[2])) if (d[2] - d[0]) <= 0.55 else pdk.snap(d[0] + 0.15)
                            for d in (d0, d1, d2, d3)
                        ]
                        y_gx = pdk.snap(0.5 * (g0[1] + g0[3]))
                        y_gx_v = pdk.snap(y_gx + g_tap_dy)
                        sd_p_x = float(sp0.get("l", 0.5)) + float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.50))
                        if is_ext_both_mos:
                            orig_x0 = u0.params.get("pcell_origin_xy")
                            y_dx = pdk.snap((float(orig_x0[1]) if orig_x0 else (d0[1] - 0.35)) - 0.40)
                        else:
                            y_dx = pdk.snap(d0[1] + 0.445) if (d0[3] - d0[1]) >= 0.96 else (
                                pdk.snap(d0[1] + 0.38) if sd_p_x < 1.18 else pdk.snap(d0[1] + 0.12)
                            )
                        if (y_gx_v - y_dx) >= 0.85:
                            xc_row = pdk.snap(0.5 * (x1_g + x2_g))
                            y_mid_x = pdk.snap(0.5 * (y_gx_v + y_dx))
                            if is_ext_both_mos:
                                # Keep 1b-ii vertical exit bars & M2->M3 pads strictly OUTSIDE row_bb (incl. dummies!)
                                # with >=0.38um M2 clearance from flanking dummy power-tie pads!
                                half_cc = pdk.snap(max(xc_row - row_bb.x0, row_bb.x1 - xc_row) + 0.85)
                                x_ex_l = pdk.snap(xc_row - half_cc)
                                x_ex_r = pdk.snap(xc_row + half_cc)
                            else:
                                x_ex_l = pdk.snap(x0_g - 1.20)
                                x_ex_r = pdk.snap(x3_g + 1.20)
                            d_v1_ph = True if is_ext_both_mos else False
                            # Inner B gates (u1.G <-> u2.G) strapped on M1 (role='device', matching shared gate bar) ->
                            # TWO symmetric 1x2 horizontal V1 taps at xc_row +/- 0.42 + 2x1 vertical V2 at y_dx
                            if is_ext_both_mos:
                                # Bridge inner B gates (u1.G <-> u2.G) flush at full V1 M1-pad width (0.38um -> ZERO M1_2
                                # notch between V1 pads and gate bars!) as two symmetric half-bars meeting at xc_row,
                                # matching the two outer A gate straps (u0.G, u3.G) for exact 0% M1 length/segment parity!
                                g_bridge_x0 = pdk.snap(g1[0])
                                g_bridge_x1 = pdk.snap(g2[2])
                                add_wire_h(cell, pdk, "M1", g_bridge_x0, pdk.snap(xc_row + 0.05), y_gx_v, 0.38, net=nb_x, role="route")
                                add_wire_h(cell, pdk, "M1", pdk.snap(xc_row - 0.05), g_bridge_x1, y_gx_v, 0.38, net=nb_x, role="route")
                                half_b_len = pdk.snap(0.25 * (g_bridge_x1 - g_bridge_x0) + 0.025)
                                for g_out_x in (x0_g, x3_g):
                                    add_wire_h(cell, pdk, "M1", g_out_x - half_b_len, g_out_x + half_b_len, y_gx_v, 0.38, net=na_x, role="route")
                            else:
                                add_wire_h(cell, pdk, "M1", g1[0], g2[2], y_gx, w_g_m1, net=nb_x, role="device")
                            xb_off = 0.54 if is_ext_both_mos else 0.42
                            for xb_in in (pdk.snap(xc_row - xb_off), pdk.snap(xc_row + xb_off)):
                                add_via_stack(cell, pdk, "M1", "M2", xb_in, y_gx_v, net=nb_x, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_v(cell, pdk, "M2", xb_in, y_dx - 0.16, y_gx_v + 0.16, 0.38 if is_ext_both_mos else 0.34, net=nb_x, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", xb_in, y_dx, net=nb_x, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                            # Outer B drains (u0.D, u3.D) lifted M1->M2->M3 at y_dx
                            for xd_b in (x0_d, x3_d):
                                add_via_stack(cell, pdk, "M1", "M2", xd_b, y_dx, net=nb_x, role="signal_critical", min_cuts=2, prefer_horizontal=d_v1_ph)
                                add_via_stack(cell, pdk, "M2", "M3", xd_b, y_dx, net=nb_x, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                            # Outer A gates (u0.G, u3.G) lifted M1->M2->M3 at y_gx_v
                            for xg_a in (x0_g, x3_g):
                                add_via_stack(cell, pdk, "M1", "M2", xg_a, y_gx_v, net=na_x, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_via_stack(cell, pdk, "M2", "M3", xg_a, y_gx_v, net=na_x, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                            # Inner A drains (u1.D, u2.D) lifted M1->M2 at y_dx -> straight up M2 to y_gx_v -> 2x1 V2 to M3!
                            for xd_a in (x1_d, x2_d):
                                add_via_stack(cell, pdk, "M1", "M2", xd_a, y_dx, net=na_x, role="signal_critical", min_cuts=2, prefer_horizontal=d_v1_ph)
                                add_wire_v(cell, pdk, "M2", xd_a, y_dx - 0.16, y_gx_v + 0.16, 0.38 if is_ext_both_mos else 0.34, net=na_x, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", xd_a, y_gx_v, net=na_x, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                            # Exact equal-length low-R horizontal M3 bars (offset +/-0.08um -> 0.36um >= 0.28um M3 clearance from V2 pads!)
                            # Keep canonical left/right exit side consistent (smaller net name -> left, larger -> right)
                            # even when complementary PMOS/NMOS latches swap top/bottom M3 tracks -> zero inter-latch crossover!
                            y_m3_a = pdk.snap(y_gx_v + 0.08)
                            y_m3_b = pdk.snap(y_dx - 0.08)
                            if na_x <= nb_x:
                                add_wire_h(cell, pdk, "M3", x_ex_l - 0.20, x3_g + 0.20, y_m3_a, 0.40, net=na_x, role="route")
                                add_wire_v(cell, pdk, "M3", x_ex_l, y_mid_x - 0.20, y_m3_a + 0.20, 0.40, net=na_x, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_ex_l, y_mid_x, net=na_x, role="signal_critical", min_cuts=4)
                                add_wire_h(cell, pdk, "M3", x0_d - 0.20, x_ex_r + 0.20, y_m3_b, 0.40, net=nb_x, role="route")
                                add_wire_v(cell, pdk, "M3", x_ex_r, y_m3_b - 0.20, y_mid_x + 0.20, 0.40, net=nb_x, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_ex_r, y_mid_x, net=nb_x, role="signal_critical", min_cuts=4)
                                ex_a_x, ex_b_x = x_ex_l, x_ex_r
                            else:
                                add_wire_h(cell, pdk, "M3", x0_g - 0.20, x_ex_r + 0.20, y_m3_a, 0.40, net=na_x, role="route")
                                add_wire_v(cell, pdk, "M3", x_ex_r, y_mid_x - 0.20, y_m3_a + 0.20, 0.40, net=na_x, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_ex_r, y_mid_x, net=na_x, role="signal_critical", min_cuts=4)
                                add_wire_h(cell, pdk, "M3", x_ex_l - 0.20, x3_d + 0.20, y_m3_b, 0.40, net=nb_x, role="route")
                                add_wire_v(cell, pdk, "M3", x_ex_l, y_m3_b - 0.20, y_mid_x + 0.20, 0.40, net=nb_x, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_ex_l, y_mid_x, net=nb_x, role="signal_critical", min_cuts=4)
                                ex_a_x, ex_b_x = x_ex_r, x_ex_l
                            g_bus_done.update([na_x, nb_x])
                            d_bus_done.update([na_x, nb_x])
                            local_connected_pins += 6
                            _rec_pin(na_x, ex_a_x, y_mid_x, "M2", prefer_horizontal=False)
                            _rec_pin(nb_x, ex_b_x, y_mid_x, "M2", prefer_horizontal=False)

                            # 1b-iii. Equal-Length Differential Source Strap on Cross-Coupled Latch (e.g. StrongARM N_DP/N_DN!):
                            # When outer pair (u0,u3) shares non-supply S=s_out and inner pair (u1,u2) shares non-supply S=s_in,
                            # strap BOTH across identical full span [x_s0, x_s3] on M3 inside AA (capacitive length matching!)
                            # and exit symmetrically at (-x_s_ex, y_s_mid) & (+x_s_ex, y_s_mid) -> slashes systematic dynamic Vos!
                            s_out_cc = sp0["nets"].get("S", "")
                            s_in_cc = sp1["nets"].get("S", "")
                            if (
                                s_out_cc and s_in_cc and s_out_cc != s_in_cc
                                and s_out_cc not in supply_set and s_in_cc not in supply_set
                                and sp3["nets"].get("S") == s_out_cc and sp2["nets"].get("S") == s_in_cc
                                and (y_m3_a - y_m3_b) >= 2.20
                            ):
                                def _cc_s_xs(u_cc: DeviceInstance) -> List[float]:
                                    raw_xs = u_cc.params.get("s_bar_xs") or []
                                    if raw_xs:
                                        return sorted(pdk.snap(float(x)) for x in raw_xs)
                                    sb_cc = u_cc.terminals.get("S")
                                    if not sb_cc:
                                        return []
                                    if (sb_cc[2] - sb_cc[0]) <= 0.55:
                                        return [pdk.snap(0.5 * (sb_cc[0] + sb_cc[2]))]
                                    return [pdk.snap(sb_cc[0] + 0.15), pdk.snap(sb_cc[2] - 0.15)]
                                sb0_xs = _cc_s_xs(u0)
                                sb1_xs = _cc_s_xs(u1)
                                sb2_xs = _cc_s_xs(u2)
                                sb3_xs = _cc_s_xs(u3)
                                if sb0_xs and sb1_xs and sb2_xs and sb3_xs:
                                    xs0, xs1, xs2, xs3 = sb0_xs[0], sb1_xs[0], sb2_xs[-1], sb3_xs[-1]
                                    orig_s0 = u0.params.get("pcell_origin_xy")
                                    fw_cc_s = float(u0.params.get("fw_um", fw_blk))
                                    sb0_bb = u0.terminals.get("S") or d0
                                    y_s_ctr = (
                                        pdk.snap(float(orig_s0[1]) + 0.5 * fw_cc_s)
                                        if orig_s0
                                        else pdk.snap(0.5 * (sb0_bb[1] + sb0_bb[3]))
                                    )
                                    y_s_out_m3 = pdk.snap(y_m3_b + (0.98 if is_ext_both_mos else 0.78))
                                    y_s_in_m3 = pdk.snap(y_m3_a - (1.00 if is_ext_both_mos else 0.78))
                                    if (y_s_in_m3 - y_s_out_m3) >= 0.75:
                                        y_s_mid = pdk.snap(0.5 * (y_s_out_m3 + y_s_in_m3))
                                        # Outer S (u0.S, u3.S): 2x1 V1 at y_s_ctr -> M2 to y_s_out_m3 -> 1x2 horizontal V2 -> M3
                                        for xs_o in (xs0, xs3):
                                            add_via_stack(cell, pdk, "M1", "M2", xs_o, y_s_ctr, net=s_out_cc, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                                            add_wire_v(cell, pdk, "M2", xs_o, min(y_s_ctr, y_s_out_m3) - 0.19, max(y_s_ctr, y_s_out_m3) + 0.19, 0.38, net=s_out_cc, role="route")
                                            add_via_stack(cell, pdk, "M2", "M3", xs_o, y_s_out_m3, net=s_out_cc, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                        # Inner S (u1.S, u2.S): 2x1 V1 at y_s_ctr -> M2 to y_s_in_m3 -> 2x1 vertical V2 (0.41um clear of x1_d!) -> M3
                                        for xs_i in (xs1, xs2):
                                            add_via_stack(cell, pdk, "M1", "M2", xs_i, y_s_ctr, net=s_in_cc, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                                            add_wire_v(cell, pdk, "M2", xs_i, min(y_s_ctr, y_s_in_m3) - 0.19, max(y_s_ctr, y_s_in_m3) + 0.19, 0.38, net=s_in_cc, role="route")
                                            add_via_stack(cell, pdk, "M2", "M3", xs_i, y_s_in_m3, net=s_in_cc, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                                        # Equal-span horizontal M3 bars [xs0, xs3] + mirrored outer exit jogs (>=0.64um clear of bar ends & snaps clear of u0.S V2!)
                                        xs_ex_l = pdk.snap(xs0 - 1.25)
                                        xs_ex_r = pdk.snap(xs3 + 1.25)
                                        add_wire_h(cell, pdk, "M3", xs_ex_l - 0.16, xs3 + 0.16, y_s_out_m3, 0.32, net=s_out_cc, role="route")
                                        add_wire_v(cell, pdk, "M3", xs_ex_l, y_s_out_m3 - 0.16, y_s_mid + 0.16, 0.32, net=s_out_cc, role="route")
                                        add_wire_h(cell, pdk, "M3", xs0 - 0.16, xs_ex_r + 0.16, y_s_in_m3, 0.32, net=s_in_cc, role="route")
                                        add_wire_v(cell, pdk, "M3", xs_ex_r, y_s_mid - 0.16, y_s_in_m3 + 0.16, 0.32, net=s_in_cc, role="route")
                                        s_bus_done.update([s_out_cc, s_in_cc])
                                        local_connected_pins += 2
                                        _rec_pin(s_out_cc, xs_ex_l, y_s_mid, "M3", prefer_horizontal=True)
                                        _rec_pin(s_in_cc, xs_ex_r, y_s_mid, "M3", prefer_horizontal=True)

                # 1c. Local Diode G==D strap on M1 + record remaining unstrapped pins with EXACT finger coordinates & via orientation!
                for u, sp in act_row_pairs:
                    gn = sp["nets"].get("G", "")
                    dn = sp["nets"].get("D", "")
                    sn = sp["nets"].get("S", "")
                    gb = u.terminals.get("G")
                    db = u.terminals.get("D")
                    sb = u.terminals.get("S")

                    diode_strapped = False
                    if (not is_ext_both_mos) and gn and gn == dn and gb and db:
                        # Strap from ACTUAL first drain finger bar (NOT midpoint of nf=4 spanning S2!) up to G bar
                        # OR directly up into the row's common-gate M1 horizontal bus (supports nf=1 where D sits right of G!)
                        dx_bar = pdk.snap(0.5 * (db[0] + db[2])) if (db[2] - db[0]) <= 0.55 else pdk.snap(db[0] + 0.15)
                        hits_own_g = (gb[0] - 0.05 <= dx_bar <= gb[2] + 0.05)
                        hits_row_g = (
                            gn in g_bus_done
                            and row_g_bus_span is not None
                            and (row_g_bus_span[0] - 0.05 <= dx_bar <= row_g_bus_span[1] + 0.05)
                        )
                        if hits_own_g or hits_row_g:
                            y_g_top = pdk.snap(row_g_bus_span[2] + 0.12) if hits_row_g and row_g_bus_span else pdk.snap(gb[1] + 0.14)
                            add_wire_v(cell, pdk, "M1", dx_bar, pdk.snap(db[3] - 0.14), y_g_top, 0.24, net=gn, role="route")
                            diode_strapped = True
                            local_connected_pins += 1

                    if gb and gn and gn not in g_bus_done and not is_2d_quad_diff:
                        # Gate bar is HORIZONTAL (height ~0.42um) -> MUST use horizontal 1x2 V1 via (zero downward overhang onto D!)
                        _rec_pin(gn, 0.5 * (gb[0] + gb[2]), pdk.snap(0.5 * (gb[1] + gb[3]) + g_tap_dy), "M1", prefer_horizontal=True)
                    if db and dn and dn not in d_bus_done and not (diode_strapped and gn in g_bus_done):
                        # Drain bar is VERTICAL on exact first drain finger (never land on middle S finger of nf>=4!)
                        # Shift vertically AWAY from the unit's Gate bar; on short-channel MOS (narrow S-to-S gap),
                        # ALWAYS use vertical 2x1 V1 (width 0.38um) so pad NEVER violates M1 spacing to flanking S fingers!
                        dx_pin = pdk.snap(0.5 * (db[0] + db[2])) if (db[2] - db[0]) <= 0.55 else pdk.snap(db[0] + 0.15)
                        g_is_bot = (gb is not None and gb[3] < db[1])
                        sd_pitch_u = float(sp.get("l", 0.5)) + float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.50))
                        if is_ext_both_mos and not g_is_bot:
                            # On Foundry connectSD="Both" with Gate on Top: tap D squarely on its external bottom M1 bar
                            # (y = diff_y0 - 0.40 -> 0.25um clear below S fingers & 0.78um M2 clear below central S M2 bus!)
                            orig_d = u.params.get("pcell_origin_xy")
                            dy_pin = pdk.snap((float(orig_d[1]) if orig_d else (db[1] - 0.35)) - 0.40)
                            _rec_pin(dn, dx_pin, dy_pin, "M1", prefer_horizontal=True)
                        elif is_ext_both_mos and g_is_bot:
                            # Gate on Bottom: S bus is above top bar, so AA center is 100% open for 2x1 vertical V1 on D finger!
                            dy_pin = pdk.snap(0.5 * (db[1] + db[3]))
                            _rec_pin(dn, dx_pin, dy_pin, "M1", prefer_horizontal=False)
                        elif (db[3] - db[1]) >= 0.96:
                            # Exact dual-margin centering for vertical 2x1 V1 pad on D finger:
                            # M1 gap to internal nf>=2 S-strap = 0.235um (>=0.230um) AND M2 gap to G's 1x2 V1 = 0.285um (>=0.280um)!
                            dy_pin = pdk.snap(db[3] - 0.445) if g_is_bot else pdk.snap(db[1] + 0.445)
                            _rec_pin(dn, dx_pin, dy_pin, "M1", prefer_horizontal=False)
                        elif sd_pitch_u < 1.18:
                            # Exact +20nm centering: M1 gap to internal nf>=2 S-strap = 0.240um (>=0.230um)
                            # AND M2 gap to G's 1x2 V1 pad = 0.290um (>=0.280um)!
                            dy_pin = pdk.snap(db[3] - 0.38) if g_is_bot else pdk.snap(db[1] + 0.38)
                            _rec_pin(dn, dx_pin, dy_pin, "M1", prefer_horizontal=False)
                        else:
                            # Long-channel short-width transistor: horizontal 1x2 fits cleanly between flanking S fingers
                            dy_pin = pdk.snap(db[3] - 0.16) if g_is_bot else pdk.snap(db[1] + 0.16)
                            _rec_pin(dn, dx_pin, dy_pin, "M1", prefer_horizontal=True)
                    if sb and sn and sn not in s_bus_done:
                        if is_ext_both_mos:
                            # Foundry external_both: NEVER drop S downward onto D's external bottom bar!
                            # Tap outermost S vertical finger squarely at AA vertical center with 2x1 vertical V1
                            # (0.45um M1 clear of D fingers & 0.41um M2 clear of 1b-ii vertical M2 bars; 100% mirror-symmetric!)
                            s_bars_u = sorted(pdk.snap(float(x)) for x in (u.params.get("s_bar_xs") or []))
                            u_cx = 0.5 * (u.x0 + u.x1)
                            sx_pin = (s_bars_u[0] if u_cx < row_mid_x else s_bars_u[-1]) if s_bars_u else pdk.snap(sb[0] + 0.15)
                            orig_s = u.params.get("pcell_origin_xy")
                            fw_u_s = float(u.params.get("fw_um", fw_blk))
                            sy_pin = pdk.snap((float(orig_s[1]) if orig_s else (sb[1] - 0.25)) + 0.5 * fw_u_s)
                            _rec_pin(sn, sx_pin, sy_pin, "M1", prefer_horizontal=False)
                        else:
                            # Drop a short M1 stub below the unit's bottom S bus (away from D & G) so the V1 lift pad
                            # has generous >=0.45um M2 clearance from the adjacent D finger's V1 pad on short-channel MOS!
                            u_cx_s = 0.5 * (u.x0 + u.x1)
                            if len(act_row_pairs) == 2:
                                sx_pin = pdk.snap(sb[0] + 0.15) if u_cx_s <= row_mid_x else pdk.snap(sb[2] - 0.15)
                            else:
                                sx_pin = pdk.snap(sb[0] + 0.15)
                            if (sb[3] - sb[1]) < 0.96 and not (is_2d_quad_diff and r_i == 1):
                                sy_pin = pdk.snap(sb[1] - 0.35)
                                add_wire_v(cell, pdk, "M1", sx_pin, sy_pin - 0.14, sb[1] + 0.18, 0.26, net=sn, role="route")
                                _rec_pin(sn, sx_pin, sy_pin, "M1", prefer_horizontal=True)
                            else:
                                sy_pin = pdk.snap(min(sb[3] - 0.48, max(sb[1] + 0.48, 0.5 * (sb[1] + sb[3])))) if (sb[3] - sb[1]) >= 0.96 else pdk.snap(0.5 * (sb[1] + sb[3]))
                                _rec_pin(sn, sx_pin, sy_pin, "M1", prefer_horizontal=False)

                # 1d. Level-1 direct intra-row adjacent-device M2 strap (e.g. startup XM_SU1.D -> XM_SU2.G)
                # ONLY when a purely internal 2-terminal net has EXACTLY 2 total terminals (including S!) in the entire circuit!
                row_internal_nets: Dict[str, List[Tuple[str, float, float, bool]]] = defaultdict(list)
                row_s_net_counts: Dict[str, int] = defaultdict(int)
                for u, sp in act_row_pairs:
                    sn_cnt = sp["nets"].get("S", "")
                    if sn_cnt:
                        row_s_net_counts[sn_cnt] += 1
                    for tk, ph_k in (("G", True), ("D", False)):
                        nk = sp["nets"].get(tk, "")
                        tb = u.terminals.get(tk)
                        if not nk or not tb or nk in supply_set or nk in circuit.ports or nk in g_bus_done or nk in d_bus_done:
                            continue
                        if tk == "G":
                            px_k, py_k = pdk.snap(0.5 * (tb[0] + tb[2])), pdk.snap(0.5 * (tb[1] + tb[3]))
                        else:
                            px_k = pdk.snap(0.5 * (tb[0] + tb[2])) if (tb[2] - tb[0]) <= 0.55 else pdk.snap(tb[0] + 0.15)
                            py_k = pdk.snap(0.5 * (tb[1] + tb[3]))
                        row_internal_nets[nk].append((tk, px_k, py_k, ph_k))
                for nk, pts_k in row_internal_nets.items():
                    if len(pts_k) != 2 or row_s_net_counts.get(nk, 0) > 0:
                        continue
                    # Ensure this net does NOT appear on any other device outside this row!
                    row_dev_ids = {sp["member"] for _, sp in act_row_pairs}
                    used_elsewhere = any(
                        (not d.is_dummy) and (d.inst_path not in row_dev_ids) and (nk in d.terminals.values())
                        for d in norm_devs
                    )
                    if used_elsewhere:
                        continue
                    (_, x1_k, y1_k, ph1), (_, x2_k, y2_k, ph2) = pts_k
                    if abs(x2_k - x1_k) <= 6.0 and abs(y2_k - y1_k) <= 4.0:
                        add_via_stack(cell, pdk, "M1", "M2", x1_k, y1_k, net=nk, role="signal", min_cuts=2, prefer_horizontal=ph1)
                        add_via_stack(cell, pdk, "M1", "M2", x2_k, y2_k, net=nk, role="signal", min_cuts=2, prefer_horizontal=ph2)
                        add_wire_v(cell, pdk, "M2", x1_k, min(y1_k, y2_k) - 0.16, max(y1_k, y2_k) + 0.16, 0.32, net=nk, role="route")
                        add_wire_h(cell, pdk, "M2", min(x1_k, x2_k) - 0.16, max(x1_k, x2_k) + 0.16, y2_k, 0.32, net=nk, role="route")
                        net_terminals[nk] = []
                        local_connected_pins += 2

                row_y = pdk.snap(row_bb.y1 + row_gap)

            # Level 1 Symmetric 2D Quad Diff-Pair Local Gate Cross-Strapping (Gate-Facing-Gate inside Central Channel -> ZERO DIFF crossing!)
            is_ext_both_q = (str(pdk.devices.get(pb.flavor, {}).get("mos_sd_style", "internal")) == "external_both")
            w_qg_m1 = 0.23 if is_ext_both_q else 0.28
            qg_off = 0.05 if is_ext_both_q else 0.0
            if is_2d_quad_diff and len(quad_row_units) == 2 and len(quad_row_units[0]) == 4 and len(quad_row_units[1]) == 4:
                r0_u = quad_row_units[0]  # [A_L, B_L, B_R, A_R] (bottom row, gate_side='top')
                r1_u = quad_row_units[1]  # [B_L, A_L, A_R, B_R] (top row, gate_side='bottom')
                net_a = r0_u[0][1]["nets"].get("G", "")
                net_b = r0_u[1][1]["nets"].get("G", "")
                if net_a and net_b and net_a != net_b:
                    g_a0l, g_b0l, g_b0r, g_a0r = [p[0].terminals["G"] for p in r0_u]
                    g_b1l, g_a1l, g_a1r, g_b1r = [p[0].terminals["G"] for p in r1_u]
                    y0_g = pdk.snap(0.5 * (g_a0l[1] + g_a0l[3]))
                    y1_g = pdk.snap(0.5 * (g_b1l[1] + g_b1l[3]))
                    y0_gv = pdk.snap(y0_g + qg_off)
                    y1_gv = pdk.snap(y1_g - qg_off)
                    x_out_l = pdk.snap(0.5 * (g_a0l[0] + g_a0l[2]))
                    x_out_r = pdk.snap(0.5 * (g_a0r[0] + g_a0r[2]))
                    x_in_l = pdk.snap(0.5 * (g_b0l[0] + g_b0l[2]))
                    x_in_r = pdk.snap(0.5 * (g_b0r[0] + g_b0r[2]))
                    # Inner M1 horizontal straps strictly inside channel (identical length for A on Row 1 and B on Row 0!)
                    add_wire_h(cell, pdk, "M1", g_a1l[0], g_a1r[2], y1_g, w_qg_m1, net=net_a, role="route")
                    add_wire_h(cell, pdk, "M1", g_b0l[0], g_b0r[2], y0_g, w_qg_m1, net=net_b, role="route")
                    # Two symmetric central channel M3 horizontal bridges between y0_g and y1_g (ZERO active-area crossing!)
                    y_mid_ch = pdk.snap(0.5 * (y0_g + y1_g))
                    y_ch_a = pdk.snap(y_mid_ch - 0.55)
                    y_ch_b = pdk.snap(y_mid_ch + 0.55)
                    for ox in (x_out_l, x_out_r):
                        add_via_stack(cell, pdk, "M1", "M2", ox, y0_gv, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                        add_wire_v(cell, pdk, "M2", ox, y0_gv - 0.16, y_ch_a + 0.16, 0.34, net=net_a, role="route")
                        add_via_stack(cell, pdk, "M2", "M3", ox, y_ch_a, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                        add_via_stack(cell, pdk, "M1", "M2", ox, y1_gv, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                        add_wire_v(cell, pdk, "M2", ox, y_ch_b - 0.16, y1_gv + 0.16, 0.34, net=net_b, role="route")
                        add_via_stack(cell, pdk, "M2", "M3", ox, y_ch_b, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    xc_quad = pdk.snap(0.5 * (x_in_l + x_in_r))
                    xa_in = pdk.snap(xc_quad - 0.70)
                    xb_in = pdk.snap(xc_quad + 0.70)
                    add_via_stack(cell, pdk, "M1", "M2", xa_in, y1_gv, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", xa_in, y_ch_a - 0.16, y1_gv + 0.16, 0.34, net=net_a, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", xa_in, y_ch_a, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_via_stack(cell, pdk, "M1", "M2", xb_in, y0_gv, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", xb_in, y0_gv - 0.16, y_ch_b + 0.16, 0.34, net=net_b, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", xb_in, y_ch_b, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_h(cell, pdk, "M3", x_out_l - 0.18, x_out_r + 0.18, y_ch_a, 0.36, net=net_a, role="route")
                    add_wire_h(cell, pdk, "M3", x_out_l - 0.18, x_out_r + 0.18, y_ch_b, 0.36, net=net_b, role="route")
                    local_connected_pins += 6
                    if (net_a not in circuit.ports) and (net_b not in circuit.ports):
                        # Internal 2x4 differential quad gates (e.g. 2nd-stage differential gain gates N_M1/N_M2):
                        # Jog outer exits symmetrically to IDENTICAL Y=y_mid_ch with >=1.35um horizontal clearance
                        # from x_out V2 pads so router V3 pads NEVER overlap opposite-net V2 pads!
                        x_gj_l4 = pdk.snap(x_out_l - 1.35)
                        x_gj_r4 = pdk.snap(x_out_r + 1.35)
                        add_wire_h(cell, pdk, "M3", x_gj_l4 - 0.18, x_out_l + 0.18, y_ch_a, 0.36, net=net_a, role="route")
                        add_wire_v(cell, pdk, "M3", x_gj_l4, y_ch_a - 0.18, y_mid_ch + 0.18, 0.36, net=net_a, role="route")
                        add_wire_h(cell, pdk, "M3", x_out_r - 0.18, x_gj_r4 + 0.18, y_ch_b, 0.36, net=net_b, role="route")
                        add_wire_v(cell, pdk, "M3", x_gj_r4, y_mid_ch - 0.18, y_ch_b + 0.18, 0.36, net=net_b, role="route")
                        _rec_pin(net_a, x_gj_l4, y_mid_ch, "M3", prefer_horizontal=True)
                        _rec_pin(net_b, x_gj_r4, y_mid_ch, "M3", prefer_horizontal=True)
                    else:
                        # Store direct mirrored M3 channel exits for exact 0.00% mismatch horizontal perimeter port leads!
                        direct_quad_exits[(net_a, net_b)] = (x_out_l, y_ch_a, x_out_r, y_ch_b)
                        _rec_pin(net_a, x_out_l, y_ch_a, "M3", prefer_horizontal=True)
                        _rec_pin(net_b, x_out_r, y_ch_b, "M3", prefer_horizontal=True)

                    # Level-1 Exact 0.000% Mismatch 2x4 Quad Drain Cross-Strapping ([A,B,B,A] / [B,A,A,B]):
                    # Activates ONLY when (da_net, db_net) are topologically isomorphic differential drains!
                    # Collapses 4+4 scattered drains into ONE mirrored left/right exit pair with exact equal
                    # V1/V2 via counts, equal M2/M3 spans, and zero DRC collisions!
                    da4_net = r0_u[0][1]["nets"].get("D", "")
                    db4_net = r0_u[1][1]["nets"].get("D", "")
                    def _drain4_topo_sig(n_chk: str) -> Tuple[Tuple[str, str, int], ...]:
                        cnt_d4: Dict[Tuple[str, str], int] = defaultdict(int)
                        for nd_c in norm_devs:
                            if nd_c.is_dummy:
                                continue
                            for tk_c, tn_c in nd_c.terminals.items():
                                if tn_c == n_chk:
                                    cnt_d4[(nd_c.kind, tk_c)] += 1
                        return tuple(sorted((k[0], k[1], v) for k, v in cnt_d4.items()))
                    if (
                        da4_net and db4_net and da4_net != db4_net
                        and da4_net not in supply_set and db4_net not in supply_set
                        and r0_u[3][1]["nets"].get("D") == da4_net
                        and r0_u[2][1]["nets"].get("D") == db4_net
                        and r1_u[0][1]["nets"].get("D") == db4_net
                        and r1_u[3][1]["nets"].get("D") == db4_net
                        and r1_u[1][1]["nets"].get("D") == da4_net
                        and r1_u[2][1]["nets"].get("D") == da4_net
                        and da4_net in net_terminals and db4_net in net_terminals
                        and _drain4_topo_sig(da4_net) == _drain4_topo_sig(db4_net)
                    ):
                        def _find_unit_d_pin4(net_k: str, u_obj: DeviceInstance) -> Optional[TerminalPin]:
                            db_u = u_obj.terminals.get("D")
                            if not db_u:
                                return None
                            tx_e = pdk.snap(0.5 * (db_u[0] + db_u[2])) if (db_u[2] - db_u[0]) <= 0.55 else pdk.snap(db_u[0] + 0.15)
                            lst = net_terminals.get(net_k, [])
                            cands = [
                                i for i, tp in enumerate(lst)
                                if tp.layer == "M1" and abs(tp.cx - tx_e) < 0.06 and (u_obj.y0 - 0.65) <= tp.cy <= (u_obj.y1 + 0.65)
                            ]
                            return lst[cands[-1]] if cands else None

                        tp_a0l = _find_unit_d_pin4(da4_net, r0_u[0][0])
                        tp_b0l = _find_unit_d_pin4(db4_net, r0_u[1][0])
                        tp_b0r = _find_unit_d_pin4(db4_net, r0_u[2][0])
                        tp_a0r = _find_unit_d_pin4(da4_net, r0_u[3][0])
                        tp_b1l = _find_unit_d_pin4(db4_net, r1_u[0][0])
                        tp_a1l = _find_unit_d_pin4(da4_net, r1_u[1][0])
                        tp_a1r = _find_unit_d_pin4(da4_net, r1_u[2][0])
                        tp_b1r = _find_unit_d_pin4(db4_net, r1_u[3][0])
                        all_8_tps = (tp_a0l, tp_b0l, tp_b0r, tp_a0r, tp_b1l, tp_a1l, tp_a1r, tp_b1r)
                        if all(t is not None for t in all_8_tps):
                            y_d0_4 = tp_a0l.cy
                            y_d1_4 = tp_a1l.cy
                            xd_ol, xd_il, xd_ir, xd_or = tp_a0l.cx, tp_b0l.cx, tp_b0r.cx, tp_a0r.cx
                            xc_4 = pdk.snap(0.5 * (xd_ol + xd_or))
                            q4_x0 = min(u_q[0].x0 for u_q in (r0_u + r1_u))
                            q4_x1 = max(u_q[0].x1 for u_q in (r0_u + r1_u))
                            q4_hw = max(xc_4 - row_bb.x0, row_bb.x1 - xc_4, xc_4 - q4_x0, q4_x1 - xc_4)
                            dx4_ex = pdk.snap(q4_hw + 0.90)
                            x4_l = pdk.snap(xc_4 - dx4_ex)
                            x4_r = pdk.snap(xc_4 + dx4_ex)
                            v1_pad_half_y = 0.22 if tp_a0l.prefer_horizontal else 0.45
                            w4_m2 = 0.36 if is_ext_both_q else 0.34
                            w4_m3 = 0.36
                            jog_y4 = pdk.snap_up(max(0.95, v1_pad_half_y + 0.5 * w4_m3 + pdk.layer_spacing("M3") + 0.06))
                            y_d0_a4 = pdk.snap(y_d0_4 - jog_y4)
                            y_d1_b4 = pdk.snap(y_d1_4 + jog_y4)
                            m2_sp4 = pdk.layer_spacing("M2") + 0.06
                            m3_sp4 = pdk.layer_spacing("M3") + 0.06
                            # Outer risers at x4_l/x4_r run vertically on M2 (passing cleanly UNDER horizontal M3 gate exits);
                            # ALL 4 horizontal collector bars run on M3 (passing cleanly OVER centerline N_TAIL vertical M2 bridge)!
                            m2_clear4 = not any(
                                r.layer == "M2" and r.net and r.net not in (da4_net, db4_net)
                                and (
                                    (r.x0 < x4_l + 0.25 + m2_sp4 and (x4_l - 0.25 - m2_sp4) < r.x1 and r.y0 < y_d1_4 + 0.25 + m2_sp4 and (y_d0_a4 - 0.25 - m2_sp4) < r.y1)
                                    or (r.x0 < x4_r + 0.25 + m2_sp4 and (x4_r - 0.25 - m2_sp4) < r.x1 and r.y0 < y_d1_b4 + 0.25 + m2_sp4 and (y_d0_4 - 0.25 - m2_sp4) < r.y1)
                                )
                                for r in cell.rects
                            )
                            m3_clear4 = not any(
                                r.layer == "M3" and r.net and r.net not in (da4_net, db4_net)
                                and (
                                    (r.x0 < xd_or + 0.25 + m3_sp4 and (x4_l - 0.25 - m3_sp4) < r.x1 and r.y0 < y_d0_a4 + 0.25 + m3_sp4 and (y_d0_a4 - 0.25 - m3_sp4) < r.y1)
                                    or (r.x0 < x4_r + 0.25 + m3_sp4 and (xd_ol - 0.25 - m3_sp4) < r.x1 and r.y0 < y_d1_b4 + 0.25 + m3_sp4 and (y_d1_b4 - 0.25 - m3_sp4) < r.y1)
                                    or (r.x0 < xd_ir + 0.25 + m3_sp4 and (x4_l - 0.25 - m3_sp4) < r.x1 and r.y0 < y_d1_4 + 0.25 + m3_sp4 and (y_d1_4 - 0.25 - m3_sp4) < r.y1)
                                    or (r.x0 < x4_r + 0.25 + m3_sp4 and (xd_il - 0.25 - m3_sp4) < r.x1 and r.y0 < y_d0_4 + 0.25 + m3_sp4 and (y_d0_4 - 0.25 - m3_sp4) < r.y1)
                                )
                                for r in cell.rects
                            )
                            if (
                                m2_clear4 and m3_clear4
                                and abs(tp_a0r.cy - y_d0_4) < 0.03 and abs(tp_b0l.cy - y_d0_4) < 0.03
                                and abs(tp_a1r.cy - y_d1_4) < 0.03 and abs(tp_b1l.cy - y_d1_4) < 0.03
                                and (y_d1_4 - y_d0_4) >= 2.20
                            ):
                                for nk_rm4, tp_rm4 in (
                                    (da4_net, tp_a0l), (da4_net, tp_a0r), (da4_net, tp_a1l), (da4_net, tp_a1r),
                                    (db4_net, tp_b0l), (db4_net, tp_b0r), (db4_net, tp_b1l), (db4_net, tp_b1r),
                                ):
                                    if tp_rm4 in net_terminals[nk_rm4]:
                                        net_terminals[nk_rm4].remove(tp_rm4)
                                # Lift all 8 drain fingers M1 -> M2 identically
                                for nk_v4, tp_v4 in (
                                    (da4_net, tp_a0l), (da4_net, tp_a0r), (da4_net, tp_a1l), (da4_net, tp_a1r),
                                    (db4_net, tp_b0l), (db4_net, tp_b0r), (db4_net, tp_b1l), (db4_net, tp_b1r),
                                ):
                                    add_via_stack(cell, pdk, "M1", "M2", tp_v4.cx, tp_v4.cy, net=nk_v4, role="signal_critical", min_cuts=2, prefer_horizontal=tp_v4.prefer_horizontal)
                                # Net A: Row 0 outer jogs down on short local M2 stub to y_d0_a4 -> V2 -> M3 bar [x4_l, xd_or] -> V2 at x4_l -> vertical M2 riser x4_l -> V2 at y_d1_4 -> Row 1 inner M3 bar [x4_l, xd_ir]
                                for x_ao in (xd_ol, xd_or):
                                    add_wire_v(cell, pdk, "M2", x_ao, y_d0_a4 - 0.17, y_d0_4 + 0.17, w4_m2, net=da4_net, role="route")
                                    add_via_stack(cell, pdk, "M2", "M3", x_ao, y_d0_a4, net=da4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_h(cell, pdk, "M3", x4_l - 0.18, xd_or + 0.18, y_d0_a4, w4_m3, net=da4_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x4_l, y_d0_a4, net=da4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_v(cell, pdk, "M2", x4_l, y_d0_a4 - 0.17, y_d1_4 + 0.17, w4_m2, net=da4_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x4_l, y_d1_4, net=da4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                for x_ai in (xd_il, xd_ir):
                                    add_via_stack(cell, pdk, "M2", "M3", x_ai, y_d1_4, net=da4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_h(cell, pdk, "M3", x4_l - 0.18, xd_ir + 0.18, y_d1_4, w4_m3, net=da4_net, role="route")
                                # Net B: EXACT mirror! Row 1 outer jogs up on M2 to y_d1_b4 -> V2 -> M3 bar [xd_ol, x4_r] -> V2 at x4_r -> vertical M2 riser x4_r -> V2 at y_d0_4 -> Row 0 inner M3 bar [xd_il, x4_r]
                                for x_bo in (xd_ol, xd_or):
                                    add_wire_v(cell, pdk, "M2", x_bo, y_d1_4 - 0.17, y_d1_b4 + 0.17, w4_m2, net=db4_net, role="route")
                                    add_via_stack(cell, pdk, "M2", "M3", x_bo, y_d1_b4, net=db4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_h(cell, pdk, "M3", xd_ol - 0.18, x4_r + 0.18, y_d1_b4, w4_m3, net=db4_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x4_r, y_d1_b4, net=db4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_v(cell, pdk, "M2", x4_r, y_d0_4 - 0.17, y_d1_b4 + 0.17, w4_m2, net=db4_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x4_r, y_d0_4, net=db4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                for x_bi in (xd_il, xd_ir):
                                    add_via_stack(cell, pdk, "M2", "M3", x_bi, y_d0_4, net=db4_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_h(cell, pdk, "M3", xd_il - 0.18, x4_r + 0.18, y_d0_4, w4_m3, net=db4_net, role="route")
                                local_connected_pins += 6
                                quad_drain_blocks.add(pb.block_id)
                                _rec_pin(da4_net, x4_l, y_mid_ch, "M2", prefer_horizontal=False)
                                _rec_pin(db4_net, x4_r, y_mid_ch, "M2", prefer_horizontal=False)

            # Level 1 Symmetric 2x2 Common-Centroid Quad Diff-Pair Local Gate Cross-Strapping ([A_L, B_R] / [B_L, A_R])
            # Guarantees mathematically IDENTICAL M1/M2/M3 lengths & via counts (0.00% mismatch, ZERO DIFF crossing!)
            elif is_2d_quad_diff and len(quad_row_units) == 2 and len(quad_row_units[0]) == 2 and len(quad_row_units[1]) == 2:
                r0_u = quad_row_units[0]  # [A_L, B_R] (bottom row, gate_side='top')
                r1_u = quad_row_units[1]  # [B_L, A_R] (top row, gate_side='bottom')
                net_a = r0_u[0][1]["nets"].get("G", "")
                net_b = r0_u[1][1]["nets"].get("G", "")
                if net_a and net_b and net_a != net_b:
                    g_a0l, g_b0r = r0_u[0][0].terminals["G"], r0_u[1][0].terminals["G"]
                    g_b1l, g_a1r = r1_u[0][0].terminals["G"], r1_u[1][0].terminals["G"]
                    y0_g = pdk.snap(0.5 * (g_a0l[1] + g_a0l[3]))
                    y1_g = pdk.snap(0.5 * (g_b1l[1] + g_b1l[3]))
                    y0_gv = pdk.snap(y0_g + qg_off)
                    y1_gv = pdk.snap(y1_g - qg_off)
                    xl_c = pdk.snap(0.5 * (g_a0l[0] + g_a0l[2]))
                    xr_c = pdk.snap(0.5 * (g_b0r[0] + g_b0r[2]))
                    dx_off = pdk.snap(min(0.48, max(0.28, 0.5 * (xr_c - xl_c) - 0.63)))
                    x_out_l = pdk.snap(xl_c - dx_off)
                    x_in_l = pdk.snap(xl_c + dx_off)
                    x_in_r = pdk.snap(xr_c - dx_off)
                    x_out_r = pdk.snap(xr_c + dx_off)
                    # Symmetric M1 gate landing stubs ensuring full enclosure of both outer/inner risers
                    for gbox, x_tap, gnet in (
                        (g_a0l, x_out_l, net_a),
                        (g_b1l, x_in_l, net_b),
                        (g_b0r, x_out_r, net_b),
                        (g_a1r, x_in_r, net_a),
                    ):
                        gy_t = pdk.snap(0.5 * (gbox[1] + gbox[3]))
                        add_wire_h(cell, pdk, "M1", min(gbox[0], x_tap - 0.24), max(gbox[2], x_tap + 0.24), gy_t, w_qg_m1, net=gnet, role="route")
                    y_mid_ch = pdk.snap(0.5 * (y0_g + y1_g))
                    y_ch_a = pdk.snap(y_mid_ch - 0.55)
                    y_ch_b = pdk.snap(y_mid_ch + 0.55)
                    w_q_m2 = 0.38 if is_ext_both_q else 0.34
                    # A: bottom-left (x_out_l, y0_gv) & top-right (x_in_r, y1_gv) -> M3 bar at y_ch_a spanning [x_out_l, x_out_r]
                    # V1 uses 1x2 horizontal cuts (stays clear of S/D bar); V2 uses 2x1 vertical cuts (0.60um M2 gap!)
                    add_via_stack(cell, pdk, "M1", "M2", x_out_l, y0_gv, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", x_out_l, y0_gv - 0.16, y_ch_a + 0.16, w_q_m2, net=net_a, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", x_out_l, y_ch_a, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                    add_via_stack(cell, pdk, "M1", "M2", x_in_r, y1_gv, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", x_in_r, y_ch_a - 0.16, y1_gv + 0.16, w_q_m2, net=net_a, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", x_in_r, y_ch_a, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                    # B: top-left (x_in_l, y1_gv) & bottom-right (x_out_r, y0_gv) -> M3 bar at y_ch_b spanning [x_out_l, x_out_r]
                    add_via_stack(cell, pdk, "M1", "M2", x_in_l, y1_gv, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", x_in_l, y_ch_b - 0.16, y1_gv + 0.16, w_q_m2, net=net_b, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", x_in_l, y_ch_b, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                    add_via_stack(cell, pdk, "M1", "M2", x_out_r, y0_gv, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", x_out_r, y0_gv - 0.16, y_ch_b + 0.16, w_q_m2, net=net_b, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", x_out_r, y_ch_b, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                    # Equal-span M3 bars [x_out_l, x_out_r] guarantee identical bar length for both L/R and parallel-left exits!
                    add_wire_h(cell, pdk, "M3", x_out_l - 0.18, x_out_r + 0.18, y_ch_a, 0.36, net=net_a, role="route")
                    add_wire_h(cell, pdk, "M3", x_out_l - 0.18, x_out_r + 0.18, y_ch_b, 0.36, net=net_b, role="route")
                    local_connected_pins += 4
                    if (net_a not in circuit.ports) and (net_b not in circuit.ports):
                        # Internal differential quad gates (e.g. Double-Tail 2nd-stage N_FN/N_FP): jog outer exits
                        # symmetrically to IDENTICAL Y=y_mid_ch (+0.55 / -0.55 -> dL=0%, dY=0.000um!) so Engine 5
                        # achieves exact 100% mirror co-routing!
                        x_gj_l = pdk.snap(x_out_l - 0.65)
                        x_gj_r = pdk.snap(x_out_r + 0.65)
                        add_wire_h(cell, pdk, "M3", x_gj_l - 0.18, x_out_l + 0.18, y_ch_a, 0.36, net=net_a, role="route")
                        add_wire_v(cell, pdk, "M3", x_gj_l, y_ch_a - 0.18, y_mid_ch + 0.18, 0.36, net=net_a, role="route")
                        add_wire_h(cell, pdk, "M3", x_out_r - 0.18, x_gj_r + 0.18, y_ch_b, 0.36, net=net_b, role="route")
                        add_wire_v(cell, pdk, "M3", x_gj_r, y_mid_ch - 0.18, y_ch_b + 0.18, 0.36, net=net_b, role="route")
                        _rec_pin(net_a, x_gj_l, y_mid_ch, "M3", prefer_horizontal=True)
                        _rec_pin(net_b, x_gj_r, y_mid_ch, "M3", prefer_horizontal=True)
                    else:
                        if (net_a in circuit.ports) and (net_b in circuit.ports):
                            direct_quad_exits[(net_a, net_b)] = (x_out_l, y_ch_a, x_out_r, y_ch_b)
                        _rec_pin(net_a, x_out_l, y_ch_a, "M3", prefer_horizontal=True)
                        _rec_pin(net_b, x_out_r, y_ch_b, "M3", prefer_horizontal=True)

                    # Level-1 Exact 0.000% Mismatch 2x2 Quad Drain Cross-Strapping ([DA_L, DB_R] / [DB_L, DA_R]):
                    # Activate ONLY when (da_net, db_net) are topologically isomorphic differential drains (avoids
                    # bloating single-ended diode-mirror diff pairs like LDO/Miller OTA while guaranteeing 0.00%
                    # length/R/C/via matching on comparators, telescopic, folded-cascode & fully-diff OTAs!).
                    da_net = r0_u[0][1]["nets"].get("D", "")
                    db_net = r0_u[1][1]["nets"].get("D", "")
                    def _drain_topo_sig(n_chk: str) -> Tuple[Tuple[str, str, int], ...]:
                        cnt_d: Dict[Tuple[str, str], int] = defaultdict(int)
                        for nd_c in norm_devs:
                            if nd_c.is_dummy:
                                continue
                            for tk_c, tn_c in nd_c.terminals.items():
                                if tn_c == n_chk:
                                    cnt_d[(nd_c.kind, tk_c)] += 1
                        return tuple(sorted((k[0], k[1], v) for k, v in cnt_d.items()))
                    if (
                        da_net and db_net and da_net != db_net
                        and da_net not in supply_set and db_net not in supply_set
                        and r1_u[1][1]["nets"].get("D") == da_net
                        and r1_u[0][1]["nets"].get("D") == db_net
                        and da_net in net_terminals and db_net in net_terminals
                        and _drain_topo_sig(da_net) == _drain_topo_sig(db_net)
                    ):
                        d_a0l_u, d_b0r_u = r0_u[0][0], r0_u[1][0]
                        d_b1l_u, d_a1r_u = r1_u[0][0], r1_u[1][0]
                        # Locate the exact 4 drain TerminalPins just recorded in 1c for these 4 units
                        def _pop_unit_d_pin(net_k: str, u_obj: DeviceInstance) -> Optional[TerminalPin]:
                            db_u = u_obj.terminals.get("D")
                            if not db_u:
                                return None
                            tx_e = pdk.snap(0.5 * (db_u[0] + db_u[2])) if (db_u[2] - db_u[0]) <= 0.55 else pdk.snap(db_u[0] + 0.15)
                            lst = net_terminals.get(net_k, [])
                            cand_i = [
                                i for i, tp in enumerate(lst)
                                if tp.layer == "M1" and abs(tp.cx - tx_e) < 0.05 and (u_obj.y0 - 0.65) <= tp.cy <= (u_obj.y1 + 0.65)
                            ]
                            if not cand_i:
                                return None
                            return lst[cand_i[-1]]

                        tp_a0l = _pop_unit_d_pin(da_net, d_a0l_u)
                        tp_a1r = _pop_unit_d_pin(da_net, d_a1r_u)
                        tp_b0r = _pop_unit_d_pin(db_net, d_b0r_u)
                        tp_b1l = _pop_unit_d_pin(db_net, d_b1l_u)
                        if tp_a0l and tp_a1r and tp_b0r and tp_b1l:
                            y_d0_q = tp_a0l.cy
                            y_d1_q = tp_a1r.cy
                            x_dl = tp_a0l.cx
                            x_dr = tp_b0r.cx
                            xc_q = pdk.snap(0.5 * (x_dl + x_dr))
                            q_x0 = min(u_q.x0 for u_q in (d_a0l_u, d_b0r_u, d_b1l_u, d_a1r_u))
                            q_x1 = max(u_q.x1 for u_q in (d_a0l_u, d_b0r_u, d_b1l_u, d_a1r_u))
                            # Include flanking dummies if present in row_units; stay strictly inside well-tap offset!
                            q_half_w = max(xc_q - row_bb.x0, row_bb.x1 - xc_q, xc_q - q_x0, q_x1 - xc_q)
                            dx_dex = pdk.snap(q_half_w + 0.55)
                            x_l_dex = pdk.snap(xc_q - dx_dex)
                            x_r_dex = pdk.snap(xc_q + dx_dex)
                            y_d1_a = pdk.snap(y_d1_q - 0.36)
                            y_d1_b = pdk.snap(y_d1_q + 0.36)
                            y_d0_a = pdk.snap(y_d0_q - 0.36)
                            # Verify full M2/M3 clearance before emitting
                            if (
                                abs(tp_b0r.cy - y_d0_q) < 0.02
                                and abs(tp_b1l.cy - y_d1_q) < 0.02
                                and abs(tp_b1l.cx - x_dl) < 0.02
                                and abs(tp_a1r.cx - x_dr) < 0.02
                                and (y_d1_a - y1_gv) >= 0.72
                                and (y_d1_q - y_d0_q) >= 2.20
                            ):
                                # Remove the 4 individual drain pins (replacing with 2 exact mirrored exit pins!)
                                for nk_rm, tp_rm in ((da_net, tp_a0l), (da_net, tp_a1r), (db_net, tp_b0r), (db_net, tp_b1l)):
                                    if tp_rm in net_terminals[nk_rm]:
                                        net_terminals[nk_rm].remove(tp_rm)
                                w_dm2 = 0.36 if is_ext_both_q else 0.34
                                w_dm3 = 0.32
                                # Lift all 4 drains M1 -> M2 cleanly using exact recorded via orientation
                                add_via_stack(cell, pdk, "M1", "M2", x_dl, y_d0_q, net=da_net, role="signal_critical", min_cuts=2, prefer_horizontal=tp_a0l.prefer_horizontal)
                                add_via_stack(cell, pdk, "M1", "M2", x_dr, y_d1_q, net=da_net, role="signal_critical", min_cuts=2, prefer_horizontal=tp_a1r.prefer_horizontal)
                                add_via_stack(cell, pdk, "M1", "M2", x_dr, y_d0_q, net=db_net, role="signal_critical", min_cuts=2, prefer_horizontal=tp_b0r.prefer_horizontal)
                                add_via_stack(cell, pdk, "M1", "M2", x_dl, y_d1_q, net=db_net, role="signal_critical", min_cuts=2, prefer_horizontal=tp_b1l.prefer_horizontal)
                                # Net A (r0_L -> x_l_dex -> y_d1_a -> r1_R): M2 = 0.36 + dx_s + H + 0.36, M3 = W_long
                                add_wire_v(cell, pdk, "M2", x_dl, y_d0_a - 0.17, y_d0_q + 0.17, w_dm2, net=da_net, role="route")
                                add_wire_h(cell, pdk, "M2", x_l_dex - 0.17, x_dl + 0.17, y_d0_a, w_dm2, net=da_net, role="route")
                                add_wire_v(cell, pdk, "M2", x_l_dex, y_d0_a - 0.17, y_d1_a + 0.17, w_dm2, net=da_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_l_dex, y_d1_a, net=da_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_h(cell, pdk, "M3", x_l_dex - 0.18, x_dr + 0.18, y_d1_a, w_dm3, net=da_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_dr, y_d1_a, net=da_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_v(cell, pdk, "M2", x_dr, y_d1_a - 0.17, y_d1_q + 0.17, w_dm2, net=da_net, role="route")
                                # Net B (r0_R -> x_r_dex -> y_d1_b -> r1_L): M2 = dx_s + (H + 0.36) + 0.36, M3 = W_long (EXACTLY EQUAL!)
                                add_wire_h(cell, pdk, "M2", x_dr - 0.17, x_r_dex + 0.17, y_d0_q, w_dm2, net=db_net, role="route")
                                add_wire_v(cell, pdk, "M2", x_r_dex, y_d0_q - 0.17, y_d1_b + 0.17, w_dm2, net=db_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_r_dex, y_d1_b, net=db_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_h(cell, pdk, "M3", x_dl - 0.18, x_r_dex + 0.18, y_d1_b, w_dm3, net=db_net, role="route")
                                add_via_stack(cell, pdk, "M2", "M3", x_dl, y_d1_b, net=db_net, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                add_wire_v(cell, pdk, "M2", x_dl, y_d1_q - 0.17, y_d1_b + 0.17, w_dm2, net=db_net, role="route")
                                local_connected_pins += 2
                                quad_drain_blocks.add(pb.block_id)
                                _rec_pin(da_net, x_l_dex, y_mid_ch, "M2", prefer_horizontal=False)
                                _rec_pin(db_net, x_r_dex, y_mid_ch, "M2", prefer_horizontal=False)

            # Level-1 Symmetric Centerline M2 Common-Source Bridge for 2D Quad Diff Pairs (Row 0 <-> Row 1):
            # X = xc_quad sits strictly between left/right active branches -> 100% open on M2, guaranteeing
            # exact 0.000mV symmetric tail impedance, ZERO M4 over diff pair, and ZERO N_TAIL routing opens!
            if is_2d_quad_diff and len(quad_row_units) == 2 and quad_row_units[0] and quad_row_units[1]:
                sn_q0 = quad_row_units[0][0][1]["nets"].get("S", "")
                sn_q1 = quad_row_units[1][0][1]["nets"].get("S", "")
                if (
                    sn_q0 and sn_q0 == sn_q1 and sn_q0 not in supply_set
                    and all(sp_q["nets"].get("S") == sn_q0 for r_u in quad_row_units for _, sp_q in r_u)
                ):
                    q_s_pins = [
                        tp for tp in net_terminals.get(sn_q0, [])
                        if tp.layer == "M1" and (pb.x0 - 0.5) <= tp.cx <= (pb.x1 + 0.5) and (pb.y0 - 1.0) <= tp.cy <= (pb.y1 + 1.0)
                    ]
                    if len(q_s_pins) == 2 and abs(q_s_pins[0].cx - q_s_pins[1].cx) <= 0.15:
                        p_lo, p_hi = sorted(q_s_pins, key=lambda tp: tp.cy)
                        xc_qs = pdk.snap(0.5 * (p_lo.cx + p_hi.cx))
                        m2_clr_q = pdk.layer_spacing("M2") + 0.08
                        m1_clr_q = pdk.layer_spacing("M1") + 0.04
                        # Check narrow vertical M2 bar (half-w=0.19) along span AND wider V1 M2-pads (half-w=0.45) ONLY at endpoints!
                        m2_ok_q = not any(
                            r.layer == "M2" and r.net and r.net != sn_q0
                            and (
                                (
                                    r.x0 < xc_qs + 0.19 + m2_clr_q and (xc_qs - 0.19 - m2_clr_q) < r.x1
                                    and r.y0 < p_hi.cy + 0.19 + m2_clr_q and (p_lo.cy - 0.19 - m2_clr_q) < r.y1
                                )
                                or (
                                    r.x0 < xc_qs + 0.45 + m2_clr_q and (xc_qs - 0.45 - m2_clr_q) < r.x1
                                    and (
                                        (r.y0 < p_lo.cy + 0.22 + m2_clr_q and (p_lo.cy - 0.22 - m2_clr_q) < r.y1)
                                        or (r.y0 < p_hi.cy + 0.22 + m2_clr_q and (p_hi.cy - 0.22 - m2_clr_q) < r.y1)
                                    )
                                )
                            )
                            for r in cell.rects
                        )
                        m1_ok_q = not any(
                            r.layer == "M1" and r.net and r.net != sn_q0
                            and r.x0 < xc_qs + 0.48 + m1_clr_q and (xc_qs - 0.48 - m1_clr_q) < r.x1
                            and (
                                (r.y0 < p_lo.cy + 0.22 + m1_clr_q and (p_lo.cy - 0.22 - m1_clr_q) < r.y1)
                                or (r.y0 < p_hi.cy + 0.22 + m1_clr_q and (p_hi.cy - 0.22 - m1_clr_q) < r.y1)
                            )
                            for r in cell.rects
                        )
                        if m2_ok_q and m1_ok_q:
                            add_via_stack(cell, pdk, "M1", "M2", xc_qs, p_lo.cy, net=sn_q0, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                            add_via_stack(cell, pdk, "M1", "M2", xc_qs, p_hi.cy, net=sn_q0, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                            add_wire_v(cell, pdk, "M2", xc_qs, p_lo.cy - 0.16, p_hi.cy + 0.16, 0.38, net=sn_q0, role="route")
                            local_connected_pins += 1
                            # Keep ONE clean M2 pin facing the tail current source (bottom for NMOS diff pair, top for PMOS!)
                            net_terminals[sn_q0] = [tp for tp in net_terminals.get(sn_q0, []) if tp not in (p_lo, p_hi)]
                            y_keep_s = p_lo.cy if pb.flavor == "nmos" else p_hi.cy
                            _rec_pin(sn_q0, xc_qs, y_keep_s, "M2", prefer_horizontal=False)

            # Register Logical-Group MatchingGroup (honoring frozen plan_match naming, source-member keys & limits!)
            if len(logical_member_units) >= 2 and fblk.matching_policy != "NONE" and pb.block_type != "switch_bank":
                all_g_nets_blk = {k.split("__", 1)[0] for k in logical_member_units.keys() if k.split("__", 1)[0]}
                if pm_cfg and pm_cfg.get("name"):
                    mg_name = str(pm_cfg["name"])
                    mg_members_use = dict(src_member_units) if len(src_member_units) >= 2 else dict(logical_member_units)
                else:
                    mg_name = (
                        f"MIRROR_{next(iter(all_g_nets_blk))}"
                        if (len(all_g_nets_blk) == 1 and pb.block_type in ("current_mirror", "active_load"))
                        else f"MATCH_{pb.block_id}"
                    )
                    mg_members_use = dict(logical_member_units)
                existing_mg_names = {mg.name for mg in cell.matching_groups}
                if mg_name in existing_mg_names:
                    mg_name = f"{mg_name}_{pb.block_id}"
                mg_new = MatchingGroup(
                    name=mg_name,
                    pattern=fblk.matching_policy,
                    members=mg_members_use,
                    dummies=list(block_dummy_names),
                    require_lod_symmetry=(lod_mode_blk != "baseline_1d"),
                    max_lod_stress_delta_pct=(5.0 if lod_mode_blk != "baseline_1d" else None),
                )
                if pm_cfg:
                    if pm_cfg.get("max_rms_ratio") is not None:
                        mg_new.max_rms_ratio = float(pm_cfg["max_rms_ratio"])
                        mg_new.second_order_applicability = "APPLICABLE"
                        mg_new.second_order_reason = "frozen plan.json max_rms_ratio"
                    if pm_cfg.get("max_cov_xy_delta_um2") is not None:
                        mg_new.max_cov_xy_delta_um2 = float(pm_cfg["max_cov_xy_delta_um2"])
                    if pm_cfg.get("max_centroid_err_um") is not None:
                        mg_new.max_centroid_err_um = float(pm_cfg["max_centroid_err_um"])
                    mg_new.require_same_orientation = bool(pm_cfg.get("require_same_orientation", True))
                cell.matching_groups.append(mg_new)
                logical_match_moments[mg_name] = _compute_logical_centroid_moments(cell, mg_members_use)

        # ==============================================================
        # 2. PRECISION RESISTOR ARRAY (Exact Unit Counts + Per-Row Edge Dummies + Real DeviceInstances!)
        # ==============================================================
        elif pb.flavor == "resistor":
            r_devs = [ndev_map[dn] for dn in pb.devices if dn in ndev_map and not ndev_map[dn].is_dummy]
            if not r_devs:
                continue
            seq = _build_symmetric_resistor_sequence(r_devs)
            n_act = len(seq)
            # Only add resistor edge dummies for multi-unit matched/ratioed arrays (NEVER invent unlisted dummies for a standalone 1-unit resistor!)
            add_res_dum = bool(fblk.requires_dummies and (n_act >= 2 or has_explicit_res_dummies))
            rows = max(1, pb.variant.rows)
            act_cols = int(math.ceil(n_act / rows))
            tot_cols = act_cols + (2 if add_res_dum else 0)

            r_pdk = pdk.devices.get("resistor", {})
            res_oa_style = str(r_pdk.get("resistor_pcell_style", "standard"))
            is_r90 = (pb.variant.orient == "R90")
            uw_raw = r_devs[0].unit_w_um
            ul_raw = r_devs[0].unit_l_um
            if res_oa_style == "centered_with_dummies":
                # Native Foundry resistor PCell with built-in left/right dummies & exact OA pin coordinates!
                add_res_dum = False
                ex_w_r = float(r_pdk.get("oa_pad_w_um", 4.94))
                ex_h_r = float(r_pdk.get("oa_pad_h_um", 1.44))
                eff_w = uw_raw + ex_w_r
                eff_l = ul_raw + ex_h_r
                strip_w = eff_l if is_r90 else eff_w
                strip_h = eff_w if is_r90 else eff_l
                pitch_x = pdk.snap_up(strip_w + (1.40 if is_r90 else 0.60))
                pitch_y = pdk.snap_up(strip_h + (0.60 if is_r90 else 1.40))
            else:
                strip_w = ul_raw if is_r90 else uw_raw
                strip_h = uw_raw if is_r90 else ul_raw
                # Match floorplan_solver exact R0/R90 pitch & dimensions so resistor array NEVER overflows its bounding box!
                pitch_x = pdk.snap_up(strip_w + (1.15 if is_r90 else 0.55))
                pitch_y = pdk.snap_up(strip_h + (0.55 if is_r90 else 1.15))
            if is_r90:
                # For R90 (horizontal strips), place dummies at bottom/top rows rather than widening horizontally by 2*10um!
                act_cols = max(1, pb.variant.cols)
                rows = max(1, int(math.ceil(n_act / act_cols)))
                tot_cols = act_cols
            else:
                rows = max(1, pb.variant.rows)
                act_cols = int(math.ceil(n_act / rows))
                tot_cols = act_cols + (2 if add_res_dum else 0)
            arr_w = tot_cols * pitch_x - (1.15 if is_r90 else 0.55)
            ox0 = pdk.snap(pb.cx - 0.5 * arr_w)
            oy0 = pdk.snap(pb.y0 + 0.15)

            inst_unit_idx: Dict[str, int] = defaultdict(int)
            res_pin_groups: Dict[Tuple[int, str, str], List[Tuple[float, float]]] = defaultdict(list)

            # Build 2D common-centroid/interdigitated grid of resistor slots (dummies on left/right edges for R0, or bottom/top rows for R90!)
            cc_rows = _build_2d_common_centroid_resistor_rows(r_devs, rows, act_cols)
            res_grid_rows: List[List[Optional[NormalizedDevice]]] = []
            if is_r90 and add_res_dum:
                res_grid_rows.append([None] * act_cols)
            for row_act_list in cc_rows:
                row_slice: List[Optional[NormalizedDevice]] = []
                if (not is_r90) and add_res_dum:
                    row_slice.append(None)
                row_slice.extend(row_act_list)
                if (not is_r90) and add_res_dum:
                    row_slice.append(None)
                res_grid_rows.append(row_slice)
            if is_r90 and add_res_dum:
                res_grid_rows.append([None] * act_cols)

            res_member_units: Dict[str, List[str]] = defaultdict(list)
            res_dummy_names: List[str] = []
            bjt_conn_res = set(fblk.unit_params.get("bjt_connected_instances", []))
            bjt_conn_nets = {
                n for rd in r_devs if rd.inst_path in bjt_conn_res for n in rd.terminals.values() if n not in supply_set
            }

            for r_i, row_slice in enumerate(res_grid_rows):
                row_w_cur = len(row_slice) * pitch_x - (1.15 if is_r90 else 0.55)
                row_ox0 = pdk.snap(pb.cx - 0.5 * row_w_cur)
                for c_i, d_obj in enumerate(row_slice):
                    rx0 = pdk.snap(row_ox0 + c_i * pitch_x)
                    ry0 = pdk.snap(oy0 + r_i * pitch_y)
                    rx1 = pdk.snap(rx0 + strip_w)
                    ry1 = pdk.snap(ry0 + strip_h)
                    if d_obj is None:
                        res_tie_net = vss_net or vdd_net or primary_tie_net
                        cell.add_rect("POLY", rx0, ry0, rx1, ry1, net=res_tie_net, role="device")
                        if not is_r90:
                            dp_bb = [rx0, ry0, rx1, pdk.snap(ry0 + 0.48)]
                            dm_bb = [rx0, pdk.snap(ry1 - 0.48), rx1, ry1]
                            dcx = pdk.snap(0.5 * (rx0 + rx1))
                            cell.add_rect("M1", *dp_bb, net=res_tie_net, role="guard")
                            cell.add_rect("M1", *dm_bb, net=res_tie_net, role="guard")
                            add_wire_v(cell, pdk, "M1", dcx, ry0 + 0.12, ry1 - 0.12, 0.28, net=res_tie_net, role="guard")
                            add_via_array(cell, pdk, "LICON", dcx, pdk.snap(ry0 + 0.24), rows=1, cols=2, net=res_tie_net, role="device", add_metal_pads=False)
                            add_via_array(cell, pdk, "LICON", dcx, pdk.snap(ry1 - 0.24), rows=1, cols=2, net=res_tie_net, role="device", add_metal_pads=False)
                            supply_attach_pts[res_tie_net].append((dcx, pdk.snap(ry0 + 0.24), "M1"))
                        else:
                            dp_bb = [rx0, ry0, pdk.snap(rx0 + 0.48), ry1]
                            dm_bb = [pdk.snap(rx1 - 0.48), ry0, rx1, ry1]
                            dcy = pdk.snap(0.5 * (ry0 + ry1))
                            cell.add_rect("M1", *dp_bb, net=res_tie_net, role="guard")
                            cell.add_rect("M1", *dm_bb, net=res_tie_net, role="guard")
                            add_wire_h(cell, pdk, "M1", rx0 + 0.12, rx1 - 0.12, dcy, 0.28, net=res_tie_net, role="guard")
                            add_via_array(cell, pdk, "LICON", pdk.snap(rx0 + 0.24), dcy, rows=2, cols=1, net=res_tie_net, role="device", add_metal_pads=False)
                            add_via_array(cell, pdk, "LICON", pdk.snap(rx1 - 0.24), dcy, rows=2, cols=1, net=res_tie_net, role="device", add_metal_pads=False)
                            # Register dummy M1 right-end on the column's tie pin group so a single M1 edge strap stitches
                            # top/bottom dummies + any supply-tied active units cleanly -> ZERO M2/M3 power trunks over resistor poly!
                            dmcx = pdk.snap(rx1 - 0.24)
                            res_pin_groups[(int(round(dmcx * 100)), "M", res_tie_net)].append((dmcx, dcy))
                        dname_r = f"{pb.block_id}_r{r_i}_dum_{c_i}"
                        res_dummy_names.append(dname_r)
                        cell.devices.append(
                            DeviceInstance(
                                name=dname_r,
                                kind="dummy_resistor",
                                x0=rx0, y0=ry0, x1=rx1, y1=ry1,
                                is_dummy=True, group=pb.block_id, device_role="TRUE_DUMMY",
                                params={"w_um": uw_raw, "l_um": ul_raw, "model": r_devs[0].model},
                                terminals={"PLUS": dp_bb, "MINUS": dm_bb},
                                nets={"PLUS": res_tie_net, "MINUS": res_tie_net},
                            )
                        )
                        continue

                    p_net = d_obj.terminals["PLUS"]
                    m_net = d_obj.terminals["MINUS"]
                    # For symmetric 2-column horizontal (R90) differential resistor arrays sharing a common terminal
                    # (e.g. CMFB sense resistors XR_CM1/XR_CM2 sharing N_VCM with differential VOUTP/VOUTN),
                    # mirror-swap the non-polar PLUS/MINUS assignment on the right column so shared N_VCM meets cleanly
                    # at the centerline X=0 and differential ends sit 100% mirror-symmetrically on outer left/right!
                    if is_r90 and act_cols == 2 and c_i >= (len(row_slice) // 2):
                        all_r_p = {rd.terminals.get("PLUS", "") for rd in r_devs}
                        all_r_m = {rd.terminals.get("MINUS", "") for rd in r_devs}
                        if (len(all_r_m) == 1 and len(all_r_p) == 2) or (len(all_r_p) == 1 and len(all_r_m) == 2):
                            p_net, m_net = m_net, p_net
                    r_pcell_orig = None
                    r_orient_out = pb.variant.orient
                    if res_oa_style == "centered_with_dummies":
                        half_ex_w = 0.5 * float(r_pdk.get("oa_pad_w_um", 4.94))
                        half_ex_h = 0.5 * float(r_pdk.get("oa_pad_h_um", 1.44))
                        if not is_r90:
                            ox_r = pdk.snap(rx0 + half_ex_w)
                            oy_r = pdk.snap(ry0 + half_ex_h)
                            r_pcell_orig = [round(ox_r, 4), round(oy_r, 4)]
                            r_orient_out = "R0"
                            cell.add_rect("POLY", ox_r, oy_r, pdk.snap(ox_r + uw_raw), pdk.snap(oy_r + ul_raw), net="", role="device")
                            p_bb = [pdk.snap(ox_r + 0.04), pdk.snap(oy_r - 0.445), pdk.snap(ox_r + uw_raw - 0.04), pdk.snap(oy_r - 0.215)]
                            m_bb = [pdk.snap(ox_r + 0.04), pdk.snap(oy_r + ul_raw + 0.215), pdk.snap(ox_r + uw_raw - 0.04), pdk.snap(oy_r + ul_raw + 0.445)]
                            cell.add_rect("M1", *p_bb, net=p_net, role="device")
                            cell.add_rect("M1", *m_bb, net=m_net, role="device")
                            # Clean outward M1 tap stubs (clear of PCell internal dummy contacts AND >= M1_2 above pad!)
                            pcx = pdk.snap(0.5 * (p_bb[0] + p_bb[2]))
                            pcy = pdk.snap(p_bb[1] - 0.44)
                            mcx = pdk.snap(0.5 * (m_bb[0] + m_bb[2]))
                            mcy = pdk.snap(m_bb[3] + 0.44)
                            add_wire_v(cell, pdk, "M1", pcx, pcy - 0.19, p_bb[3], 0.90, net=p_net, role="route")
                            add_wire_v(cell, pdk, "M1", mcx, m_bb[1], mcy + 0.19, 0.90, net=m_net, role="route")
                        else:
                            # R270: horizontal strip with PLUS on LEFT, MINUS on RIGHT (matches real Foundry rpposab_ckt!)
                            ox_r = pdk.snap(rx0 + half_ex_h)
                            oy_r = pdk.snap(ry0 + uw_raw + half_ex_w)
                            r_pcell_orig = [round(ox_r, 4), round(oy_r, 4)]
                            r_orient_out = "R270"
                            cell.add_rect("POLY", ox_r, pdk.snap(oy_r - uw_raw), pdk.snap(ox_r + ul_raw), oy_r, net="", role="device")
                            p_bb = [pdk.snap(ox_r - 0.445), pdk.snap(oy_r - uw_raw + 0.04), pdk.snap(ox_r - 0.215), pdk.snap(oy_r - 0.04)]
                            m_bb = [pdk.snap(ox_r + ul_raw + 0.215), pdk.snap(oy_r - uw_raw + 0.04), pdk.snap(ox_r + ul_raw + 0.445), pdk.snap(oy_r - 0.04)]
                            cell.add_rect("M1", *p_bb, net=p_net, role="device")
                            cell.add_rect("M1", *m_bb, net=m_net, role="device")
                            pcy = pdk.snap(0.5 * (p_bb[1] + p_bb[3]))
                            pcx = pdk.snap(p_bb[0] - 0.45)
                            mcy = pdk.snap(0.5 * (m_bb[1] + m_bb[3]))
                            mcx = pdk.snap(m_bb[2] + 0.45)
                            add_wire_h(cell, pdk, "M1", pcx - 0.19, p_bb[2], pcy, 0.90, net=p_net, role="route")
                            add_wire_h(cell, pdk, "M1", m_bb[0], mcx + 0.19, mcy, 0.90, net=m_net, role="route")
                    else:
                        cell.add_rect("POLY", rx0, ry0, rx1, ry1, net="", role="device")
                        if not is_r90:
                            p_bb = [rx0, ry0, rx1, pdk.snap(ry0 + 0.48)]
                            m_bb = [rx0, pdk.snap(ry1 - 0.48), rx1, ry1]
                        else:
                            p_bb = [rx0, ry0, pdk.snap(rx0 + 0.48), ry1]
                            m_bb = [pdk.snap(rx1 - 0.48), ry0, rx1, ry1]
                        cell.add_rect("M1", *p_bb, net=p_net, role="device")
                        cell.add_rect("M1", *m_bb, net=m_net, role="device")
                        pcx, pcy = pdk.snap(0.5 * (p_bb[0] + p_bb[2])), pdk.snap(0.5 * (p_bb[1] + p_bb[3]))
                        mcx, mcy = pdk.snap(0.5 * (m_bb[0] + m_bb[2])), pdk.snap(0.5 * (m_bb[1] + m_bb[3]))
                        add_via_array(cell, pdk, "LICON", pcx, pcy, rows=1, cols=2 if not is_r90 else 1, net=p_net, role="device", add_metal_pads=False)
                        add_via_array(cell, pdk, "LICON", mcx, mcy, rows=1, cols=2 if not is_r90 else 1, net=m_net, role="device", add_metal_pads=False)

                    uid = inst_unit_idx[d_obj.inst_path]
                    inst_unit_idx[d_obj.inst_path] += 1
                    r_dname = f"{pb.block_id}_{d_obj.inst_path.replace('/', '_')}_u{uid}"
                    res_member_units[d_obj.inst_path].append(r_dname)
                    r_params_d: Dict[str, Any] = {
                        "w_um": d_obj.unit_w_um, "l_um": d_obj.unit_l_um, "seg_l_um": d_obj.unit_l_um,
                        "model": d_obj.model, "terminal_layers": d_obj.terminal_layers,
                    }
                    if r_pcell_orig is not None:
                        r_params_d["pcell_origin_xy"] = r_pcell_orig
                    cell.devices.append(
                        DeviceInstance(
                            name=r_dname,
                            kind="resistor",
                            x0=rx0, y0=ry0, x1=rx1, y1=ry1,
                            orientation=r_orient_out,
                            is_dummy=False, group=pb.block_id, member=d_obj.inst_path, device_role="ACTIVE",
                            params=r_params_d,
                            terminals={"PLUS": p_bb, "MINUS": m_bb},
                            nets={"PLUS": p_net, "MINUS": m_net},
                        )
                    )
                    total_device_pins += 2
                    grp_p = int(round(pcx * 100)) if is_r90 else r_i
                    grp_m = int(round(mcx * 100)) if is_r90 else r_i
                    res_pin_groups[(grp_p, "P", p_net)].append((pcx, pcy))
                    res_pin_groups[(grp_m, "M", m_net)].append((mcx, mcy))

            if len(res_member_units) >= 2:
                logical_match_moments[f"RES_{pb.block_id}"] = _compute_logical_centroid_moments(cell, res_member_units)
                if len(res_dummy_names) >= 2:
                    cell.matching_groups.append(
                        MatchingGroup(
                            name=f"MATCH_{pb.block_id}",
                            pattern="2D_COMMON_CENTROID_RESISTOR",
                            members=dict(res_member_units),
                            dummies=list(res_dummy_names),
                            require_same_orientation=True,
                            require_wpe_symmetry=False,
                        )
                    )

            # Level 1 intra-row (R0) / intra-column (R90) contiguous parallel M1 straps
            # First detect differential ABBA pairs on the SAME resistor end (e.g. [VOUTN, VOUTP, VOUTP, VOUTN])
            # and strap BOTH partners onto equal-span M2 bars with equal V1 cuts & 1 mirrored exit pin each!
            res_diff_map: Dict[str, str] = {}
            for dna_rd, dnb_rd in topo.diff_net_pairs:
                res_diff_map[dna_rd] = dnb_rd
                res_diff_map[dnb_rd] = dna_rd
            res_diff_done: Set[Tuple[int, str, str]] = set()
            for (g_i, end_tag, net_a), pts_a in sorted(res_pin_groups.items()):
                if (g_i, end_tag, net_a) in res_diff_done or net_a in supply_set:
                    continue
                net_b = res_diff_map.get(net_a)
                if not net_b or (g_i, end_tag, net_b) not in res_pin_groups or len(pts_a) < 2:
                    continue
                pts_b = res_pin_groups[(g_i, end_tag, net_b)]
                if len(pts_b) != len(pts_a):
                    continue
                # Strap both differential partners on OPPOSITE sides of the pin line (outward vs inward)
                # so the two equal-span M2 collector bars NEVER cross each other (0% length/via mismatch, 0 DRC)!
                all_ab = pts_a + pts_b
                off_res = pdk.snap_up(max(0.75, 0.22 + 0.18 + pdk.layer_spacing("M2") + 0.06))
                if not is_r90:
                    x_lo_ab = min(p[0] for p in all_ab)
                    x_hi_ab = max(p[0] for p in all_ab)
                    y_ref_ab = pts_a[0][1]
                    y_t0 = pdk.snap(y_ref_ab - off_res)
                    y_t1 = pdk.snap(y_ref_ab + off_res)
                    res_ex_off = 1.85 if res_oa_style == "centered_with_dummies" else 1.25
                    x_res_ex_l = pdk.snap(x_lo_ab - res_ex_off)
                    x_res_ex_r = pdk.snap(x_hi_ab + res_ex_off)
                    for n_cur, pts_cur, y_trk, ex_x in (
                        (net_a, pts_a, y_t0, x_res_ex_l if net_a < net_b else x_res_ex_r),
                        (net_b, pts_b, y_t1, x_res_ex_r if net_a < net_b else x_res_ex_l),
                    ):
                        for px_c, py_c in pts_cur:
                            add_via_stack(cell, pdk, "M1", "M2", px_c, py_c, net=n_cur, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                            add_wire_v(cell, pdk, "M2", px_c, min(py_c, y_trk) - 0.17, max(py_c, y_trk) + 0.17, 0.36, net=n_cur, role="route")
                        add_wire_h(cell, pdk, "M2", min(x_lo_ab, ex_x) - 0.18, max(x_hi_ab, ex_x) + 0.18, y_trk, 0.36, net=n_cur, role="route")
                        add_wire_v(cell, pdk, "M2", ex_x, min(y_trk, y_ref_ab) - 0.18, max(y_trk, y_ref_ab) + 0.18, 0.36, net=n_cur, role="route")
                        _rec_pin(n_cur, ex_x, y_ref_ab, "M2", prefer_horizontal=True)
                        local_connected_pins += len(pts_cur) - 1
                else:
                    y_lo_ab = min(p[1] for p in all_ab)
                    y_hi_ab = max(p[1] for p in all_ab)
                    x_ref_ab = pts_a[0][0]
                    x_t0 = pdk.snap(x_ref_ab - off_res)
                    x_t1 = pdk.snap(x_ref_ab + off_res)
                    for n_cur, pts_cur, x_trk, ex_y in (
                        (net_a, pts_a, x_t0, y_lo_ab if net_a < net_b else y_hi_ab),
                        (net_b, pts_b, x_t1, y_hi_ab if net_a < net_b else y_lo_ab),
                    ):
                        for px_c, py_c in pts_cur:
                            add_via_stack(cell, pdk, "M1", "M2", px_c, py_c, net=n_cur, role="signal_critical", min_cuts=2, prefer_horizontal=False)
                            add_wire_h(cell, pdk, "M2", min(px_c, x_trk) - 0.17, max(px_c, x_trk) + 0.17, py_c, 0.36, net=n_cur, role="route")
                        add_wire_v(cell, pdk, "M2", x_trk, y_lo_ab - 0.18, y_hi_ab + 0.18, 0.36, net=n_cur, role="route")
                        _rec_pin(n_cur, x_trk, ex_y, "M2", prefer_horizontal=False)
                        local_connected_pins += len(pts_cur) - 1
                res_diff_done.add((g_i, end_tag, net_a))
                res_diff_done.add((g_i, end_tag, net_b))

            # Level-1 Symmetric 2x2 R0 Common-Centroid Differential Resistor Cross-Bridge ([A,B] / [B,A]):
            # Eliminates diagonal X=0 mirror-routing deadlocks & via asymmetry when a 2x2 vertical resistor quad
            # connects differential nets (e.g. VOUTN/VOUTP) diagonally across two rows!
            if (not is_r90) and rows == 2 and act_cols == 2:
                for end_tag_q in ("P", "M"):
                    r0_nets_q = sorted(
                        n for (gi_q, et_q, n), pts_q in res_pin_groups.items()
                        if gi_q == 0 and et_q == end_tag_q and len(pts_q) == 1 and n in res_diff_map and n not in supply_set
                    )
                    if len(r0_nets_q) == 2 and res_diff_map.get(r0_nets_q[0]) == r0_nets_q[1]:
                        na_q, nb_q = r0_nets_q[0], r0_nets_q[1]
                        if (
                            (1, end_tag_q, na_q) in res_pin_groups
                            and (1, end_tag_q, nb_q) in res_pin_groups
                            and len(res_pin_groups[(1, end_tag_q, na_q)]) == 1
                            and len(res_pin_groups[(1, end_tag_q, nb_q)]) == 1
                            and (0, end_tag_q, na_q) not in res_diff_done
                        ):
                            pa0 = res_pin_groups[(0, end_tag_q, na_q)][0]
                            pb0 = res_pin_groups[(0, end_tag_q, nb_q)][0]
                            pa1 = res_pin_groups[(1, end_tag_q, na_q)][0]
                            pb1 = res_pin_groups[(1, end_tag_q, nb_q)][0]
                            # Verify diagonal common-centroid layout: pa0.x ~ pb1.x and pb0.x ~ pa1.x
                            if abs(pa0[0] - pb1[0]) < 0.10 and abs(pb0[0] - pa1[0]) < 0.10 and abs(pa0[0] - pb0[0]) > 1.0:
                                x_l_q = min(pa0[0], pb0[0])
                                x_r_q = max(pa0[0], pb0[0])
                                y_r0_q = pa0[1]
                                y_r1_q = pa1[1]
                                # Exact 0.000um equal-length 2x2 R0 common-centroid M3 cross-bridge inside Row 0 POLY:
                                # Because y_r0 < y_b_a < y_b_b < y_r1, (y_bar - y_r0) + (y_r1 - y_bar) == (y_r1 - y_r0)
                                # IDENTICALLY for both nets! Row 0 rises straight inside pure POLY (far below N_VCM);
                                # Row 1 jogs outward +/-1.35um before dropping past Row 0 MINUS -> 0 shorts, 0% mismatch!
                                y_exit_q = pdk.snap(y_r0_q + max(2.20, min(5.50, 0.42 * (y_r1_q - y_r0_q))))
                                y_b_a = pdk.snap(y_exit_q - 0.40)
                                y_b_b = pdk.snap(y_exit_q + 0.40)
                                x_out_l_q = pdk.snap(x_l_q - 1.35)
                                x_out_r_q = pdk.snap(x_r_q + 1.35)
                                x_ex_l_q = pdk.snap(min(pb.x0 - 0.90, x_out_l_q - 1.20))
                                x_ex_r_q = pdk.snap(max(pb.x1 + 0.90, x_out_r_q + 1.20))
                                for net_q, p_lo_q, p_hi_q, x_riser_hi, y_bar_q, x_ex_q in (
                                    (na_q, pa0, pa1, x_out_r_q if pa1[0] > pb1[0] else x_out_l_q, y_b_a, x_ex_l_q),
                                    (nb_q, pb0, pb1, x_out_l_q if pa1[0] > pb1[0] else x_out_r_q, y_b_b, x_ex_r_q),
                                ):
                                    # Row 0 pin: V1 -> straight upward M2 inside pure POLY to y_bar_q -> V2
                                    add_via_stack(cell, pdk, "M1", "M2", p_lo_q[0], p_lo_q[1], net=net_q, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                    add_wire_v(cell, pdk, "M2", p_lo_q[0], min(p_lo_q[1], y_bar_q) - 0.18, max(p_lo_q[1], y_bar_q) + 0.18, 0.36, net=net_q, role="route")
                                    add_via_stack(cell, pdk, "M2", "M3", p_lo_q[0], y_bar_q, net=net_q, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                    # Row 1 pin: V1 -> outward horizontal M2 to x_riser_hi (clear of Row 0 MINUS!) -> vertical M2 down to y_bar_q -> V2
                                    add_via_stack(cell, pdk, "M1", "M2", p_hi_q[0], p_hi_q[1], net=net_q, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                    add_wire_h(cell, pdk, "M2", min(p_hi_q[0], x_riser_hi) - 0.18, max(p_hi_q[0], x_riser_hi) + 0.18, p_hi_q[1], 0.36, net=net_q, role="route")
                                    add_wire_v(cell, pdk, "M2", x_riser_hi, min(p_hi_q[1], y_bar_q) - 0.18, max(p_hi_q[1], y_bar_q) + 0.18, 0.36, net=net_q, role="route")
                                    add_via_stack(cell, pdk, "M2", "M3", x_riser_hi, y_bar_q, net=net_q, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                                    # Equal-span horizontal M3 bridge + symmetric outer exit at identical Y = y_exit_q!
                                    bar_x0_q = min(x_out_l_q, x_ex_q) if x_ex_q < 0 else x_out_l_q
                                    bar_x1_q = max(x_out_r_q, x_ex_q) if x_ex_q > 0 else x_out_r_q
                                    add_wire_h(cell, pdk, "M3", bar_x0_q - 0.18, bar_x1_q + 0.18, y_bar_q, 0.36, net=net_q, role="route")
                                    add_wire_v(cell, pdk, "M3", x_ex_q, min(y_bar_q, y_exit_q) - 0.18, max(y_bar_q, y_exit_q) + 0.18, 0.36, net=net_q, role="route")
                                    _rec_pin(net_q, x_ex_q, y_exit_q, "M3", prefer_horizontal=True)
                                    local_connected_pins += 1
                                for g_rm in (0, 1):
                                    res_diff_done.add((g_rm, end_tag_q, na_q))
                                    res_diff_done.add((g_rm, end_tag_q, nb_q))

            for (g_i, end_tag, net_k), pts in sorted(res_pin_groups.items()):
                if (g_i, end_tag, net_k) in res_diff_done:
                    continue
                if not is_r90:
                    other_xs = [
                        ox for (og_i, oe, onet), opts in res_pin_groups.items()
                        if og_i == g_i and oe == end_tag and onet != net_k
                        for ox, _ in opts
                    ]
                    pts_s = sorted(pts, key=lambda p: p[0])
                    runs: List[List[Tuple[float, float]]] = [[pts_s[0]]]
                    for p_cur in pts_s[1:]:
                        prev_x = runs[-1][-1][0]
                        if any(prev_x < ox < p_cur[0] for ox in other_xs):
                            runs.append([p_cur])
                        else:
                            runs[-1].append(p_cur)
                    for run in runs:
                        if len(run) >= 2:
                            w_rstrap = (w_sbus_vdd if net_k == vdd_net else w_sbus_vss) if net_k in supply_set else 0.36
                            add_wire_h(cell, pdk, "M1", run[0][0] - 0.14, run[-1][0] + 0.14, run[0][1], w_rstrap, net=net_k, role="power" if net_k in supply_set else "route")
                            local_connected_pins += len(run) - 1
                        # For BJT-facing precision sensing nets on a right-column resistor bank, tap leftmost unit for shortest Kelvin path!
                        tap_pt = run[0] if (net_k in bjt_conn_nets and pb.wing_side == "right") else run[len(run) // 2]
                        if net_k in supply_set:
                            supply_attach_pts[net_k].append((tap_pt[0], tap_pt[1], "M1"))
                        else:
                            _rec_pin(net_k, tap_pt[0], tap_pt[1], "M1", prefer_horizontal=True)
                else:
                    other_ys = [
                        oy for (og_i, oe, onet), opts in res_pin_groups.items()
                        if og_i == g_i and oe == end_tag and onet != net_k
                        for _, oy in opts
                    ]
                    pts_s = sorted(pts, key=lambda p: p[1])
                    runs = [[pts_s[0]]]
                    for p_cur in pts_s[1:]:
                        prev_y = runs[-1][-1][1]
                        if any(prev_y < oy < p_cur[1] for oy in other_ys):
                            runs.append([p_cur])
                        else:
                            runs[-1].append(p_cur)
                    for run in runs:
                        if len(run) >= 2:
                            w_rstrap = (w_sbus_vdd if net_k == vdd_net else w_sbus_vss) if net_k in supply_set else 0.36
                            add_wire_v(cell, pdk, "M1", run[0][0], run[0][1] - 0.14, run[-1][1] + 0.14, w_rstrap, net=net_k, role="power" if net_k in supply_set else "route")
                            local_connected_pins += len(run) - 1
                        if net_k in supply_set:
                            # Attach supply at the end closest to its rail (bottom for VSS, top for VDD!)
                            # -> ZERO M2/M3 power trunks crossing over resistor poly bodies!
                            end_pt = run[0] if net_k == vss_net else run[-1]
                            supply_attach_pts[net_k].append((end_pt[0], end_pt[1], "M1"))
                        else:
                            mid_pt = run[len(run) // 2]
                            _rec_pin(net_k, mid_pt[0], mid_pt[1], "M1", prefer_horizontal=False)

        # ==============================================================
        # 3. MIM CAPACITOR BANK (PDK-Driven Plate Layers + Real Multi-Cut Via Stacks + Direct Plate Bridges!)
        # ==============================================================
        elif pb.flavor == "capacitor":
            c_devs = [ndev_map[dn] for dn in pb.devices if dn in ndev_map and not ndev_map[dn].is_dummy]
            if not c_devs:
                continue
            cap_seq: List[NormalizedDevice] = []
            has_r_partner = pb.block_id.endswith("_L") and ((pb.block_id[:-2] + "_R") in placed_ids_set)
            for c_obj in c_devs:
                tot_c = max(1, int(c_obj.unit_count))
                rem_c = max(0, tot_c - cap_units_emitted[c_obj.inst_path])
                take_c = (tot_c // 2) if (has_r_partner and rem_c >= 2) else rem_c
                cap_seq.extend([c_obj] * take_c)
                cap_units_emitted[c_obj.inst_path] += take_c
            if not cap_seq:
                continue

            rows, cols = max(1, pb.variant.rows), max(1, pb.variant.cols)
            while rows * cols < len(cap_seq):
                rows += 1
            cw_raw = c_devs[0].unit_w_um
            cl_raw = c_devs[0].unit_l_um
            # Read actual plate layers & OA geometry style from PDK profile (NEVER hardcode M6/M5!)
            mim_pdk = pdk.devices.get("mim_cap", {})
            mim_style = str(mim_pdk.get("mim_style", "standard"))
            top_plate = str(mim_pdk.get("top_plate_layer") or mim_pdk.get("top_metal") or ("M6" if "M6" in pdk.layers else "M5"))
            bot_plate = str(mim_pdk.get("bottom_plate_layer") or mim_pdk.get("bottom_metal") or ("M5" if "M5" in pdk.layers else "M4"))
            top_min_w = pdk.min_width(top_plate) if top_plate in pdk.layers else 0.50
            top_min_sp = pdk.layer_spacing(top_plate) if top_plate in pdk.layers else 1.20

            if mim_style == "both_top_metal_pins":
                # Real Foundry OA MIM (e.g. mim2_ckt) where BOTH PLUS and MINUS pins sit on top_plate (M6),
                # with M5 bottom plate extending under PLUS dielectric -> drop PLUS M3->M6 via stack strictly
                # OUTSIDE the M5 bottom-plate footprint (zero internal PLUS-to-MINUS M5 short!) and connect
                # MINUS directly on M5 + top_plate!
                tile_w = pdk.snap_up(cw_raw + float(mim_pdk.get("oa_pad_w_um", 1.46)))
                tile_h = pdk.snap_up(cl_raw + float(mim_pdk.get("oa_pad_h_um", 5.92)))
                gap_x = pdk.snap_up(max(3.00, top_min_sp + 0.50))
                gap_y = pdk.snap_up(max(3.00, top_min_sp + 0.50))
                arr_w = cols * tile_w + (cols - 1) * gap_x
                ox0 = pdk.snap(pb.cx - 0.5 * arr_w)
                oy0 = pdk.snap(pb.y0 + (2.00 if rows == 1 else 0.40))
                cap_unit_idx: Dict[str, int] = defaultdict(int)
                tiles_oa: Dict[Tuple[str, str], List[Dict[str, Any]]] = defaultdict(list)

                for idx_c, c_obj in enumerate(cap_seq):
                    r_i = idx_c // cols
                    c_i = idx_c % cols
                    x0 = pdk.snap(ox0 + c_i * (tile_w + gap_x))
                    y0 = pdk.snap(oy0 + r_i * (tile_h + gap_y))
                    x1 = pdk.snap(x0 + tile_w)
                    y1 = pdk.snap(y0 + tile_h)
                    p_net = c_obj.terminals["PLUS"]
                    m_net = c_obj.terminals["MINUS"]
                    # Mirror even rows when rows >= 2 so PLUS tabs face each other across the M5-free center corridor!
                    use_mx = (rows >= 2 and (r_i % 2 == 0))
                    orient_c = "MX" if use_mx else "R0"
                    if not use_mx:
                        orig_c = [round(pdk.snap(x0 + 0.73), 4), round(pdk.snap(y0 + 0.40), 4)]
                        mim_y0, mim_y1 = pdk.snap(y0 + 0.40), pdk.snap(y0 + 0.40 + cl_raw)
                        plus_bb = [pdk.snap(x0 + 0.52), pdk.snap(y0 + 0.24), pdk.snap(x1 - 0.52), pdk.snap(y0 + 3.76)]
                        minus_bb = [x0, pdk.snap(y0 + 0.40 + cl_raw), x1, y1]
                        m5_bb = [x0, pdk.snap(y0 + 0.40), x1, y1]
                    else:
                        orig_c = [round(pdk.snap(x0 + 0.73), 4), round(pdk.snap(y1 - 0.40), 4)]
                        mim_y0, mim_y1 = pdk.snap(y1 - 0.40 - cl_raw), pdk.snap(y1 - 0.40)
                        plus_bb = [pdk.snap(x0 + 0.52), pdk.snap(y1 - 3.76), pdk.snap(x1 - 0.52), pdk.snap(y1 - 0.24)]
                        minus_bb = [x0, y0, x1, pdk.snap(y1 - 0.40 - cl_raw)]
                        m5_bb = [x0, y0, x1, pdk.snap(y1 - 0.40)]
                    mim_x0, mim_x1 = pdk.snap(x0 + 0.73), pdk.snap(x0 + 0.73 + cw_raw)
                    cell.add_rect(bot_plate, *m5_bb, net=m_net, role="mim")
                    cell.add_rect("MIM", mim_x0, mim_y0, mim_x1, mim_y1, net=p_net, role="mim")
                    cell.add_rect(top_plate, *plus_bb, net=p_net, role="mim")
                    cell.add_rect(top_plate, *minus_bb, net=m_net, role="mim")
                    # Model PCell's internal bottom-plate->top-metal contact on MINUS tab (role="device" -> skipped in mode="pcell"!)
                    vt_mim = pdk.via_between(bot_plate, top_plate)
                    if vt_mim:
                        add_via_array(
                            cell, pdk, vt_mim,
                            pdk.snap(0.5 * (x0 + x1)), pdk.snap(0.5 * (minus_bb[1] + minus_bb[3])),
                            rows=1, cols=2, net=m_net, role="device", add_metal_pads=False,
                        )

                    uid = cap_unit_idx[c_obj.inst_path]
                    cap_unit_idx[c_obj.inst_path] += 1
                    cell.devices.append(
                        DeviceInstance(
                            name=f"{pb.block_id}_{c_obj.inst_path.replace('/', '_')}_u{uid}",
                            kind="mim_cap",
                            x0=x0, y0=y0, x1=x1, y1=y1,
                            orientation=orient_c,
                            is_dummy=False, group=pb.block_id, member=c_obj.inst_path, device_role="ACTIVE",
                            params={
                                "w_um": c_obj.unit_w_um, "l_um": c_obj.unit_l_um, "model": c_obj.model,
                                "pcell_origin_xy": orig_c,
                                "terminal_layers": {"PLUS": top_plate, "MINUS": top_plate},
                            },
                            terminals={"PLUS": plus_bb, "MINUS": minus_bb},
                            nets={"PLUS": p_net, "MINUS": m_net},
                        )
                    )
                    total_device_pins += 2
                    tiles_oa[(p_net, m_net)].append({
                        "r": r_i, "c": c_i, "x0": x0, "y0": y0, "x1": x1, "y1": y1,
                        "cx": pdk.snap(0.5 * (x0 + x1)), "plus_bb": plus_bb, "minus_bb": minus_bb,
                    })

                for (p_net, m_net), tlist in sorted(tiles_oa.items()):
                    p_cuts = max(4, pwr_cuts_vdd) if p_net in supply_set else 4
                    m_cuts = max(4, pwr_cuts_vss) if m_net in supply_set else 4
                    w_m6_bus = pdk.snap_up(max(top_min_w, 2.70))
                    # PLUS: M6 H-bridge in the M5-free center corridor (rows>=2) or below bottom edge (rows==1) + ONE M3->M6 via stack!
                    r0_tiles = [t for t in tlist if t["r"] == 0]
                    r1_tiles = [t for t in tlist if t["r"] == 1]
                    all_cxs = sorted({t["cx"] for t in tlist})
                    x_via_p = pdk.snap(0.5 * (all_cxs[0] + all_cxs[-1])) if len(all_cxs) >= 2 else all_cxs[0]
                    if r1_tiles:
                        y_mid_p = pdk.snap(0.5 * (r0_tiles[0]["y1"] + r1_tiles[0]["y0"]))
                    else:
                        y_mid_p = pdk.snap(r0_tiles[0]["y0"] - 1.50)
                    # Horizontal M6 bar joining all columns in corridor + vertical M6 taps into each tile's PLUS tab
                    if len(all_cxs) >= 2:
                        if not r1_tiles:
                            # Single-row MIM: extend horizontal M6 bus flush up into PLUS tabs (eliminates MTT2_2a U-slit!)
                            y_bus_lo = pdk.snap(y_mid_p - 0.5 * w_m6_bus)
                            y_bus_hi = pdk.snap(r0_tiles[0]["plus_bb"][1] + 0.60)
                            cell.add_rect(
                                top_plate,
                                pdk.snap(all_cxs[0] - 0.5 * w_m6_bus), y_bus_lo,
                                pdk.snap(all_cxs[-1] + 0.5 * w_m6_bus), y_bus_hi,
                                net=p_net, role="mim_route",
                            )
                        else:
                            add_wire_h(cell, pdk, top_plate, all_cxs[0] - 0.5 * w_m6_bus, all_cxs[-1] + 0.5 * w_m6_bus, y_mid_p, w_m6_bus, net=p_net, role="mim_route")
                    for t in tlist:
                        pb_t = t["plus_bb"]
                        py_in = pdk.snap(0.5 * (pb_t[1] + pb_t[3]))
                        add_wire_v(cell, pdk, top_plate, t["cx"], min(y_mid_p, py_in) - 0.5 * w_m6_bus, max(y_mid_p, py_in) + 0.5 * w_m6_bus, w_m6_bus, net=p_net, role="mim_route")
                    # Place M3->M6 stack strictly in M5-free corridor (with explicit M5/M6 enclosure pads for M6_M5!)
                    add_via_stack(cell, pdk, "M3", top_plate, x_via_p, y_mid_p, net=p_net, role="power" if p_net in supply_set else "mim_route", min_cuts=p_cuts)
                    cell.add_rect(bot_plate, pdk.snap(x_via_p - 0.85), pdk.snap(y_mid_p - 0.85), pdk.snap(x_via_p + 0.85), pdk.snap(y_mid_p + 0.85), net=p_net, role="mim_route")
                    cell.add_rect(top_plate, pdk.snap(x_via_p - 1.35), pdk.snap(y_mid_p - 1.35), pdk.snap(x_via_p + 1.35), pdk.snap(y_mid_p + 1.35), net=p_net, role="mim_route")
                    _rec_pin(p_net, x_via_p, y_mid_p, "M3", min_cuts=p_cuts)

                    # MINUS: tie horizontally across each row on BOTH M6 (lands on every PCell MINUS M6 pin!) & M5,
                    # join rows vertically on M5 along the core-facing outer edge, and drop ONE M3->M5 stack strictly
                    # OUTSIDE the MIMCKT PCell bottom-plate footprint (>=4.0um clear of PCell internal V5 -> ZERO MIM_14!)
                    by_row_m: Dict[int, List[Dict[str, Any]]] = defaultdict(list)
                    for t in tlist:
                        by_row_m[t["r"]].append(t)
                    m_row_ys: List[float] = []
                    use_left_m_bus = (pb.wing_side == "right")
                    x_outer_m = pdk.snap(min(t["x0"] for t in tlist) - 1.35) if use_left_m_bus else pdk.snap(max(t["x1"] for t in tlist) + 1.35)
                    for _, rt in sorted(by_row_m.items()):
                        rt_s = sorted(rt, key=lambda t: t["cx"])
                        mb_0 = rt_s[0]["minus_bb"]
                        ym_r = pdk.snap(0.5 * (mb_0[1] + mb_0[3]))
                        m_row_ys.append(ym_r)
                        add_wire_h(cell, pdk, top_plate, rt_s[0]["x0"] + 0.40, rt_s[-1]["x1"] - 0.40, ym_r, w_m6_bus, net=m_net, role="mim_route")
                        m5_x_lo = min(x_outer_m - 0.70, rt_s[0]["cx"] - 0.60)
                        m5_x_hi = max(x_outer_m + 0.70, rt_s[-1]["cx"] + 0.60)
                        add_wire_h(cell, pdk, bot_plate, m5_x_lo, m5_x_hi, ym_r, 1.40, net=m_net, role="mim_route")
                    if len(m_row_ys) >= 2:
                        add_wire_v(cell, pdk, bot_plate, x_outer_m, min(m_row_ys) - 0.70, max(m_row_ys) + 0.70, 1.40, net=m_net, role="mim_route")
                    anc_m = min(tlist, key=lambda t: (t["y0"], abs(t["cx"] - cand.symmetry_axis_x)))
                    am_x = x_outer_m
                    am_y = pdk.snap(0.5 * (anc_m["minus_bb"][1] + anc_m["minus_bb"][3]))
                    add_via_stack(cell, pdk, "M3", bot_plate, am_x, am_y, net=m_net, role="power" if m_net in supply_set else "mim_route", min_cuts=m_cuts)
                    _rec_pin(m_net, am_x, am_y, "M3", min_cuts=m_cuts)
                    local_connected_pins += max(0, 2 * (len(tlist) - 1))

                cap_tiles_by_nets = tiles_oa  # Reuse fill-keepout registration below
            else:
                # Make drawn MIM dielectric match (cw_raw x cl_raw) EXACTLY (0.000 um param-geometry mismatch!)
                mim_enc_x = 0.30
                bot_tab_h = 1.60
                top_tab_h = 1.80
                tile_w = pdk.snap_up(max(cw_raw + 2.0 * mim_enc_x, top_min_w + 1.0))
                tile_h = pdk.snap_up(cl_raw + bot_tab_h + top_tab_h)
                gap_x = max(1.60, top_min_sp + 0.10)
                gap_y = max(1.60, top_min_sp + 0.10)
                arr_w = cols * tile_w + (cols - 1) * gap_x
                ox0 = pdk.snap(pb.cx - 0.5 * arr_w)
                oy0 = pdk.snap(pb.y0 + 0.25)

                cap_unit_idx: Dict[str, int] = defaultdict(int)
                cap_tiles_by_nets: Dict[Tuple[str, str], List[Tuple[float, float, float, float, float, float]]] = defaultdict(list)

                for idx_c, c_obj in enumerate(cap_seq):
                    r_i = idx_c // cols
                    c_i = idx_c % cols
                    x0 = pdk.snap(ox0 + c_i * (tile_w + gap_x))
                    y0 = pdk.snap(oy0 + r_i * (tile_h + gap_y))
                    x1 = pdk.snap(x0 + tile_w)
                    y1 = pdk.snap(y0 + tile_h)
                    p_net = c_obj.terminals["PLUS"]
                    m_net = c_obj.terminals["MINUS"]
                    # Orient supply-referenced MIM plate tab toward its rail (VDD tab on top, VSS tab on bottom)
                    # -> eliminates supply trunks flying back across the MIM capacitor body!
                    flip_y_std = (m_net == vdd_net) or (p_net == vss_net)

                    mim_x0 = pdk.snap(0.5 * (x0 + x1) - 0.5 * cw_raw)
                    mim_x1 = pdk.snap(mim_x0 + cw_raw)
                    if not flip_y_std:
                        mim_y0 = pdk.snap(y0 + bot_tab_h)
                        mim_y1 = pdk.snap(mim_y0 + cl_raw)
                        bot_y0, bot_y1 = y0, pdk.snap(mim_y1 + 0.15)
                        top_x0, top_x1 = pdk.snap(mim_x0 - 0.05), pdk.snap(mim_x1 + 0.05)
                        top_y0, top_y1 = pdk.snap(mim_y0 - 0.05), y1
                        px_via = pdk.snap(0.5 * (top_x0 + top_x1))
                        py_via = pdk.snap(y1 - 0.70)  # >= 0.95um clear above bot_y1 -> zero bottom-plate short!
                        mx_via = pdk.snap(0.5 * (x0 + x1))
                        my_via = pdk.snap(y0 + 0.60)  # >= 0.95um clear below top_y0 -> zero top-plate short!
                        plus_term_bb = [top_x0, pdk.snap(bot_y1 + 0.25), top_x1, top_y1]
                        minus_term_bb = [x0, bot_y0, x1, pdk.snap(top_y0 - 0.25)]
                    else:
                        mim_y0 = pdk.snap(y0 + top_tab_h)
                        mim_y1 = pdk.snap(mim_y0 + cl_raw)
                        top_x0, top_x1 = pdk.snap(mim_x0 - 0.05), pdk.snap(mim_x1 + 0.05)
                        top_y0, top_y1 = y0, pdk.snap(mim_y1 + 0.05)
                        bot_y0, bot_y1 = pdk.snap(mim_y0 - 0.15), y1
                        px_via = pdk.snap(0.5 * (top_x0 + top_x1))
                        py_via = pdk.snap(y0 + 0.70)
                        mx_via = pdk.snap(0.5 * (x0 + x1))
                        my_via = pdk.snap(y1 - 0.60)
                        plus_term_bb = [top_x0, top_y0, top_x1, pdk.snap(bot_y0 - 0.25)]
                        minus_term_bb = [x0, pdk.snap(top_y1 + 0.25), x1, bot_y1]

                    cell.add_rect(bot_plate, x0, bot_y0, x1, bot_y1, net=m_net, role="mim")
                    cell.add_rect("MIM", mim_x0, mim_y0, mim_x1, mim_y1, net=p_net, role="mim")
                    cell.add_rect(top_plate, top_x0, top_y0, top_x1, top_y1, net=p_net, role="mim")

                    uid = cap_unit_idx[c_obj.inst_path]
                    cap_unit_idx[c_obj.inst_path] += 1
                    cell.devices.append(
                        DeviceInstance(
                            name=f"{pb.block_id}_{c_obj.inst_path.replace('/', '_')}_u{uid}",
                            kind="mim_cap",
                            x0=x0, y0=y0, x1=x1, y1=y1,
                            orientation="MX" if flip_y_std else "R0",
                            is_dummy=False, group=pb.block_id, member=c_obj.inst_path, device_role="ACTIVE",
                            params={
                                "w_um": c_obj.unit_w_um, "l_um": c_obj.unit_l_um, "model": c_obj.model,
                                "terminal_layers": {"PLUS": top_plate, "MINUS": bot_plate},
                            },
                            # Disjoint overhang tab terminal bboxes so Gate 2 never sees M5 inside PLUS or M6 inside MINUS!
                            terminals={
                                "PLUS": plus_term_bb,
                                "MINUS": minus_term_bb,
                            },
                            nets={"PLUS": p_net, "MINUS": m_net},
                        )
                    )
                    total_device_pins += 2
                    cap_tiles_by_nets[(p_net, m_net)].append((px_via, py_via, mx_via, my_via, x0, x1))

                # Level 1: Direct top_plate / bot_plate parallel bridges + ONE clean PDK via stack down to M3!
                for (p_net, m_net), tlist in sorted(cap_tiles_by_nets.items()):
                    anchor = min(tlist, key=lambda t: abs(t[0] - cand.symmetry_axis_x))
                    apx, apy, amx, amy, _, _ = anchor
                    p_cuts = max(4, pwr_cuts_vdd) if p_net in supply_set else 2
                    m_cuts = max(4, pwr_cuts_vss) if m_net in supply_set else 2
                    add_via_stack(cell, pdk, "M3", top_plate, apx, apy, net=p_net, role="power" if p_net in supply_set else "mim", min_cuts=p_cuts)
                    add_via_stack(cell, pdk, "M3", bot_plate, amx, amy, net=m_net, role="power" if m_net in supply_set else "mim", min_cuts=m_cuts)
                    _rec_pin(p_net, apx, apy, "M3", min_cuts=p_cuts)
                    _rec_pin(m_net, amx, amy, "M3", min_cuts=m_cuts)

                    for px, py, mx, my, tx0, tx1 in tlist:
                        if (px, py) == (apx, apy):
                            continue
                        w_top = max(top_min_w, 2.60 if top_plate == "M6" else 0.80)
                        if abs(py - apy) > 0.05:
                            add_wire_v(cell, pdk, top_plate, px, min(py, apy) - 0.5 * w_top, max(py, apy) + 0.5 * w_top, w_top, net=p_net, role="mim")
                        if abs(px - apx) > 0.05:
                            add_wire_h(cell, pdk, top_plate, min(px, apx) - 0.5 * w_top, max(px, apx) + 0.5 * w_top, apy, w_top, net=p_net, role="mim")
                        w_bot = max(0.80, pdk.min_width(bot_plate))
                        if abs(mx - amx) > 0.05:
                            add_wire_h(cell, pdk, bot_plate, min(mx, amx) - 0.4, max(mx, amx) + 0.4, my, w_bot, net=m_net, role="mim")
                        if abs(my - amy) > 0.05:
                            edge_x = pdk.snap(tx0 + 0.45) if pb.wing_side != "right" else pdk.snap(tx1 - 0.45)
                            add_wire_h(cell, pdk, bot_plate, min(mx, edge_x) - 0.3, max(mx, edge_x) + 0.3, my, w_bot, net=m_net, role="mim")
                            add_wire_v(cell, pdk, bot_plate, edge_x, min(my, amy) - 0.3, max(my, amy) + 0.3, w_bot, net=m_net, role="mim")
                            add_wire_h(cell, pdk, bot_plate, min(amx, edge_x) - 0.3, max(amx, edge_x) + 0.3, amy, w_bot, net=m_net, role="mim")
                        local_connected_pins += 2

            # Add CMP Metal-Fill Keepout over precision MIM array (protects C_mim from random fill coupling!)
            blk_lyrs = [ly for ly in ("M1B", "M2B", "M3B", "M4B", "M5B", "M6B") if ly in pdk.layers]
            if blk_lyrs and cap_tiles_by_nets:
                cap_devs_here = [d for d in cell.devices if d.group == pb.block_id and d.kind == "mim_cap"]
                if cap_devs_here:
                    cell.fill_keepouts.append(
                        FillKeepout(
                            name=f"{pb.block_id}_FILL_KEEPOUT",
                            x0=pdk.snap(min(d.x0 for d in cap_devs_here) - 0.30),
                            y0=pdk.snap(min(d.y0 for d in cap_devs_here) - 0.30),
                            x1=pdk.snap(max(d.x1 for d in cap_devs_here) + 0.30),
                            y1=pdk.snap(max(d.y1 for d in cap_devs_here) + 0.30),
                            layers=blk_lyrs,
                        )
                    )

        # ==============================================================
        # 4. BJT COMMON-CENTROID ARRAY (General Arbitrary Ratios, Zero 3x3 Hardcoding!)
        # ==============================================================
        elif pb.flavor == "bjt":
            q_devs = [ndev_map[dn] for dn in pb.devices if dn in ndev_map and not ndev_map[dn].is_dummy]
            if not q_devs:
                continue
            tot_q = sum(max(1, q.unit_count) for q in q_devs)
            rows, cols = max(1, pb.variant.rows), max(1, pb.variant.cols)
            while rows * cols < tot_q:
                cols += 1
            assignment = _build_concentric_bjt_assignment(q_devs, rows, cols)

            quw = q_devs[0].unit_w_um
            quh = q_devs[0].unit_l_um
            pitch = 0.70
            lgr_in = 1.45 if fblk.local_guard_ring else 0.25
            arr_w = cols * quw + (cols - 1) * pitch
            arr_h = rows * quh + (rows - 1) * pitch
            ox0 = pdk.snap(pb.cx - 0.5 * arr_w)
            oy0 = pdk.snap(pb.y0 + lgr_in)

            q_unit_idx: Dict[str, int] = defaultdict(int)
            q_member_units: Dict[str, List[str]] = defaultdict(list)
            emitter_pts_by_net: Dict[str, List[Tuple[float, float, int, int]]] = defaultdict(list)
            base_pts_by_net: Dict[str, List[Tuple[float, float]]] = defaultdict(list)

            for (r_i, c_i), q_obj in sorted(assignment.items()):
                x0 = pdk.snap(ox0 + c_i * (quw + pitch))
                y0 = pdk.snap(oy0 + r_i * (quh + pitch))
                x1 = pdk.snap(x0 + quw)
                y1 = pdk.snap(y0 + quh)
                e_net = q_obj.terminals["E"]
                b_net = q_obj.terminals["B"]
                c_net = q_obj.terminals["C"]

                em_x0, em_y0, em_x1, em_y1 = pdk.snap(x0 + 1.50), pdk.snap(y0 + 1.50), pdk.snap(x1 - 1.50), pdk.snap(y1 - 1.50)
                cell.add_rect("DIFF", em_x0, em_y0, em_x1, em_y1, net=e_net, role="device")
                cell.add_rect("M1", pdk.snap(em_x0 + 0.30), pdk.snap(em_y0 + 0.30), pdk.snap(em_x1 - 0.30), pdk.snap(em_y1 - 0.30), net=e_net, role="device")
                ecx, ecy = pdk.snap(0.5 * (em_x0 + em_x1)), pdk.snap(0.5 * (em_y0 + em_y1))
                add_via_array(cell, pdk, "LICON", ecx, ecy, rows=2, cols=2, net=e_net, role="device", add_metal_pads=False)

                # Distinct physical Base strip (bottom inner N-Well contact) and Collector strip (top outer P-Sub ring)
                # so Base and Collector NEVER alias to the same bounding box and Base opens/swaps are caught independently!
                base_bb = [pdk.snap(x0 + 0.35), y0, pdk.snap(x1 - 0.35), pdk.snap(y0 + 0.56)]
                coll_bb = [x0, pdk.snap(y1 - 0.56), x1, y1]
                cell.add_rect("TAP", base_bb[0], base_bb[1], base_bb[2], base_bb[3], net=b_net, role="device")
                cell.add_rect("M1", *base_bb, net=b_net, role="device")
                add_via_array(cell, pdk, "LICON", pdk.snap(0.5 * (base_bb[0] + base_bb[2])), pdk.snap(y0 + 0.28), rows=1, cols=3, net=b_net, role="device", add_metal_pads=False)

                cell.add_rect("TAP", coll_bb[0], coll_bb[1], coll_bb[2], coll_bb[3], net=c_net, role="device")
                cell.add_rect("M1", *coll_bb, net=c_net, role="device")
                add_via_array(cell, pdk, "LICON", pdk.snap(0.5 * (coll_bb[0] + coll_bb[2])), pdk.snap(y1 - 0.28), rows=1, cols=3, net=c_net, role="device", add_metal_pads=False)

                uid = q_unit_idx[q_obj.inst_path]
                q_unit_idx[q_obj.inst_path] += 1
                q_dname = f"{pb.block_id}_{q_obj.inst_path.replace('/', '_')}_u{uid}"
                q_member_units[q_obj.inst_path].append(q_dname)
                cell.devices.append(
                    DeviceInstance(
                        name=q_dname,
                        kind="bjt",
                        x0=x0, y0=y0, x1=x1, y1=y1,
                        is_dummy=False, group=pb.block_id, member=q_obj.inst_path, device_role="ACTIVE",
                        params={"area": 1.0, "model": q_obj.model, "terminal_layers": q_obj.terminal_layers},
                        terminals={
                            "E": [pdk.snap(em_x0 + 0.30), pdk.snap(em_y0 + 0.30), pdk.snap(em_x1 - 0.30), pdk.snap(em_y1 - 0.30)],
                            "B": base_bb,
                            "C": coll_bb,
                        },
                        nets={"E": e_net, "B": b_net, "C": c_net},
                    )
                )
                total_device_pins += 3
                emitter_pts_by_net[e_net].append((ecx, ecy, r_i, c_i))
                base_pts_by_net[b_net].append((pdk.snap(0.5 * (base_bb[0] + base_bb[2])), pdk.snap(y0 + 0.28)))
                base_pts_by_net[c_net].append((pdk.snap(0.5 * (coll_bb[0] + coll_bb[2])), pdk.snap(y1 - 0.28)))

            if len(q_member_units) >= 2:
                logical_match_moments[f"BJT_{pb.block_id}"] = _compute_logical_centroid_moments(cell, q_member_units)

            # Local continuous-contact P-Sub Guard Ring (>=0.90um width) isolating BJT collector/substrate currents from MOS & startup!
            if fblk.local_guard_ring and vss_net:
                bjt_in_bb = BBox(ox0, oy0, pdk.snap(ox0 + arr_w), pdk.snap(oy0 + arr_h))
                place_guard_ring(
                    cell, pdk, f"{pb.block_id}_LOCAL_GR", bjt_in_bb,
                    kind="PSUB", net=vss_net, ring_width_um=0.90, clearance_um=0.45,
                )
                # Ground local BJT guard ring at two symmetric bottom points so R_gnd stays low!
                lgr_bot_y = pdk.snap(bjt_in_bb.y0 - 0.90)
                supply_attach_pts[vss_net].append((pdk.snap(bjt_in_bb.x0), lgr_bot_y, "M1"))
                supply_attach_pts[vss_net].append((pdk.snap(bjt_in_bb.x1), lgr_bot_y, "M1"))

            # Level 1 B/C ring strap on M1 (symmetric left & right vertical rails for uniform base/collector impedance!)
            for b_net, bpts in sorted(base_pts_by_net.items()):
                by_y: Dict[float, List[float]] = defaultdict(list)
                for bx, by in bpts:
                    by_y[by].append(bx)
                ys_s = sorted(by_y.keys())
                for by in ys_s:
                    xs = by_y[by]
                    add_wire_h(cell, pdk, "M1", pdk.snap(ox0 + 0.20), pdk.snap(ox0 + arr_w - 0.20), by, 0.45, net=b_net, role="power" if b_net in supply_set else "route")
                if len(ys_s) >= 2:
                    add_wire_v(cell, pdk, "M1", pdk.snap(ox0 + 0.25), ys_s[0] - 0.20, ys_s[-1] + 0.20, 0.45, net=b_net, role="power" if b_net in supply_set else "route")
                    add_wire_v(cell, pdk, "M1", pdk.snap(ox0 + arr_w - 0.25), ys_s[0] - 0.20, ys_s[-1] + 0.20, 0.45, net=b_net, role="power" if b_net in supply_set else "route")
                local_connected_pins += max(0, len(bpts) - 1)
                _rec_pin(b_net, pdk.snap(ox0 + 0.25), ys_s[0], "M1")

            # Level 1 closed symmetric rectangular ring emitter strap on M2/M3 tapped at exact centerline cx_ring
            # (equalizes left/right series resistance across outer 8 units instead of tapping bottom-left corner!)
            for e_net, epts in sorted(emitter_pts_by_net.items()):
                if len(epts) == 1:
                    # Center 1x reference BJT: clean symmetric M1->M2 Kelvin sense takeoff!
                    _rec_pin(e_net, epts[0][0], epts[0][1], "M1")
                    continue
                by_col: Dict[int, List[Tuple[float, float, int]]] = defaultdict(list)
                for ex, ey, ri, ci in epts:
                    add_via_stack(cell, pdk, "M1", "M2", ex, ey, net=e_net, role="route", min_cuts=4)
                    by_col[ci].append((ex, ey, ri))
                col_keys = sorted(by_col.keys())
                top_row_pts: List[Tuple[float, float]] = []
                bot_row_pts: List[Tuple[float, float]] = []
                for ci in col_keys:
                    col_pts = sorted(by_col[ci], key=lambda t: t[1])
                    for a_p, b_p in zip(col_pts, col_pts[1:]):
                        if b_p[2] - a_p[2] == 1:
                            add_wire_v(cell, pdk, "M2", a_p[0], a_p[1] - 0.25, b_p[1] + 0.25, 0.56, net=e_net, role="route")
                            local_connected_pins += 1
                    bot_row_pts.append((col_pts[0][0], col_pts[0][1]))
                    top_row_pts.append((col_pts[-1][0], col_pts[-1][1]))
                tap_x, tap_y = bot_row_pts[len(bot_row_pts) // 2]
                if len(col_keys) >= 2:
                    for row_pts in (bot_row_pts, top_row_pts):
                        ys_r = {p[1] for p in row_pts}
                        if len(ys_r) == 1:
                            ry = row_pts[0][1]
                            xs_r = [p[0] for p in row_pts]
                            for px in xs_r:
                                add_via_stack(cell, pdk, "M2", "M3", px, ry, net=e_net, role="route", min_cuts=4)
                            add_wire_h(cell, pdk, "M3", min(xs_r) - 0.25, max(xs_r) + 0.25, ry, 0.56, net=e_net, role="route")
                            local_connected_pins += len(xs_r) - 1
                    # Symmetric centerline tap on top ring rail (equidistant from all left/right outer units & close to PTAT/op-amp!)
                    tap_x = pdk.snap(0.5 * (min(p[0] for p in top_row_pts) + max(p[0] for p in top_row_pts)))
                    tap_y = top_row_pts[0][1]
                _rec_pin(e_net, tap_x, tap_y, "M3", min_cuts=4)

    # ------------------------------------------------------------------
    # Silicon-IP Merged Contiguous N-Well + Shared Horizontal N-Tap / P-Tap Bands
    # (Replaces bloated per-row vertical side tap ears with real silicon horizontal tap bands
    #  while guaranteeing <= 13.5um latch-up tap distance for EVERY active MOS device!)
    # ------------------------------------------------------------------
    def _rect_clear_of_other_nets(x0: float, y0: float, x1: float, y1: float, pad: float = 0.20, skip_net: str = "") -> bool:
        for r in cell.rects:
            if r.layer in ("DIFF", "M1", "POLY", "NW") and r.net != skip_net:
                if r.x0 < x1 + pad and x0 < r.x1 + pad and r.y0 < y1 + pad and y0 < r.y1 + pad:
                    return False
        return True

    def _rect_clear_for_tap(x0: float, y0: float, x1: float, y1: float, pad: float, skip_net: str, allow_nw: bool = False) -> bool:
        chk_lyrs = ("DIFF", "M1", "POLY") if allow_nw else ("DIFF", "M1", "POLY", "NW")
        for r in cell.rects:
            if r.layer in chk_lyrs and r.net != skip_net:
                if r.x0 < x1 + pad and x0 < r.x1 + pad and r.y0 < y1 + pad and y0 < r.y1 + pad:
                    return False
        # Also stay strictly clear of non-MOS passive device footprints (MIM/resistor/BJT);
        # resistors with built-in P+ (SP) implants require >= 0.85um clearance from PSUB tap SP implant (prevents SP_2!).
        for d in cell.devices:
            if d.kind in ("mim_cap", "resistor", "bjt", "dummy_resistor"):
                d_pad = max(pad, 0.85) if d.kind in ("resistor", "dummy_resistor") else pad
                if d.x0 < x1 + d_pad and x0 < d.x1 + d_pad and d.y0 < y1 + d_pad and y0 < d.y1 + d_pad:
                    return False
        # Also stay strictly clear of already-recorded M1 signal terminal lift pads (prevents 0.13um guard vs signal_critical_pad!)
        pin_clr = pad + 0.36
        for pnet, plist in net_terminals.items():
            if pnet == skip_net:
                continue
            for tp in plist:
                if tp.layer == "M1":
                    if (tp.cx - pin_clr) < x1 and x0 < (tp.cx + pin_clr) and (tp.cy - pin_clr) < y1 and y0 < (tp.cy + pin_clr):
                        return False
        return True

    def _pick_clear_tap_x(ty_c: float, x_lo: float, x_hi: float, net_ok: str, n_taps: int = 2) -> List[float]:
        """Find 1..n_taps symmetric X coordinates along a horizontal tap strip clear of other-net M2/M3."""
        span = x_hi - x_lo
        if span < 0.70:
            return []
        if n_taps <= 1 or span < 4.5:
            raw_xs = [pdk.snap(0.5 * (x_lo + x_hi))]
        elif n_taps == 2 or span < 18.0:
            # For symmetric horizontal taps centered on X=0, pick a STRICTLY mirrored pair (-cx, +cx)
            # so M2/M3 tap risers NEVER break differential mirror co-routing symmetry!
            if abs(x_lo + x_hi) <= 0.20:
                half_sp = 0.5 * span
                for inset in (0.55, 1.25, 1.95, 2.65):
                    cx_r = pdk.snap(half_sp - inset)
                    if cx_r < 0.80:
                        break
                    ok_pair = all(
                        not any(
                            r.layer in ("M2", "M3") and r.net and r.net != net_ok
                            and r.x0 < cx_s + 0.75 and cx_s - 0.75 < r.x1
                            and r.y0 < ty_c + 0.75 and ty_c - 0.75 < r.y1
                            for r in cell.rects
                        )
                        for cx_s in (-cx_r, cx_r)
                    )
                    if ok_pair:
                        return [-cx_r, cx_r]
            raw_xs = [pdk.snap(x_lo + 0.55), pdk.snap(x_hi - 0.55)]
        else:
            raw_xs = [pdk.snap(x_lo + 0.55), pdk.snap(0.5 * (x_lo + x_hi)), pdk.snap(x_hi - 0.55)]
        chosen: List[float] = []
        for rx in raw_xs:
            # Try exact rx, then tiny local nudge if an M2/M3 wire crosses right there
            found_x = None
            for dx_n in (0.0, 0.70, -0.70, 1.40, -1.40):
                cx_t = pdk.snap(rx + dx_n)
                if cx_t < x_lo + 0.42 or cx_t > x_hi - 0.42:
                    continue
                if any(abs(cx_t - prev) < 1.50 for prev in chosen):
                    continue
                if not any(
                    r.layer in ("M2", "M3") and r.net and r.net != net_ok
                    and r.x0 < cx_t + 0.75 and cx_t - 0.75 < r.x1
                    and r.y0 < ty_c + 0.75 and ty_c - 0.75 < r.y1
                    for r in cell.rects
                ):
                    found_x = cx_t
                    break
            if found_x is not None:
                chosen.append(found_x)
        return chosen

    def _pick_clear_tap_y(tx_c: float, y_lo: float, y_hi: float, net_ok: str, prefer_top: bool) -> Optional[float]:
        span = y_hi - y_lo
        if span < 0.70:
            return None
        cand_ys = [pdk.snap(0.5 * (y_lo + y_hi))]
        n_steps = max(2, int(span / 0.60))
        step_y = (span - 0.90) / max(1, n_steps) if span > 1.0 else 0.0
        if step_y > 0.05:
            pts_scan = [pdk.snap(y_lo + 0.45 + k * step_y) for k in range(n_steps + 1)]
            if prefer_top:
                pts_scan.reverse()
            cand_ys = pts_scan + cand_ys
        for cy_t in cand_ys:
            if not any(
                r.layer in ("M2", "M3") and r.net and r.net != net_ok
                and r.x0 < tx_c + 0.80 and tx_c - 0.80 < r.x1
                and r.y0 < cy_t + 0.80 and cy_t - 0.80 < r.y1
                for r in cell.rects
            ):
                return cy_t
        return None

    def _place_horiz_tap_band(
        x_lo: float, x_hi: float, y0_t: float, y1_t: float, tnet: str, kind_t: str
    ) -> List[BBox]:
        """Emit unobstructed horizontal tap strip(s) along [x_lo, x_hi] x [y0_t, y1_t] (auto-split around obstacles)."""
        placed_strips: List[BBox] = []
        if x_hi - x_lo < 0.80:
            return placed_strips
        allow_nw_flag = (kind_t == "NW")
        # Fast path: full continuous strip clear!
        if _rect_clear_for_tap(x_lo, y0_t, x_hi, y1_t, pad=tap_m1_pad, skip_net=tnet, allow_nw=allow_nw_flag):
            add_well_tap_strip(cell, pdk, x_lo, y0_t, x_hi, y1_t, net=tnet, kind=kind_t)
            ty_c = pdk.snap(0.5 * (y0_t + y1_t))
            t_xs = _pick_clear_tap_x(ty_c, x_lo, x_hi, tnet, n_taps=3 if (x_hi - x_lo) >= 18.0 else 2)
            for tx_c in (t_xs or [pdk.snap(0.5 * (x_lo + x_hi))]):
                well_tap_attach.append((tnet, tx_c, ty_c))
            placed_strips.append(BBox(x_lo, y0_t, x_hi, y1_t))
            return placed_strips
        # Carve clear horizontal sub-intervals around any crossing non-supply M1/DIFF/POLY obstacle
        chk_lyrs = ("DIFF", "M1", "POLY") if allow_nw_flag else ("DIFF", "M1", "POLY", "NW")
        blocked: List[Tuple[float, float]] = []
        for r in cell.rects:
            if r.layer in chk_lyrs and r.net != tnet:
                if r.y0 < y1_t + tap_m1_pad and y0_t < r.y1 + tap_m1_pad and r.x0 < x_hi + tap_m1_pad and x_lo < r.x1 + tap_m1_pad:
                    blocked.append((r.x0 - tap_m1_pad - 0.05, r.x1 + tap_m1_pad + 0.05))
        for d in cell.devices:
            if d.kind in ("mim_cap", "resistor", "bjt", "dummy_resistor"):
                d_pad_b = max(tap_m1_pad, 0.85) if d.kind in ("resistor", "dummy_resistor") else tap_m1_pad
                if d.y0 < y1_t + d_pad_b and y0_t < d.y1 + d_pad_b and d.x0 < x_hi + d_pad_b and x_lo < d.x1 + d_pad_b:
                    blocked.append((d.x0 - d_pad_b - 0.05, d.x1 + d_pad_b + 0.05))
        pin_clr_b = tap_m1_pad + 0.36
        for pnet_b, plist_b in net_terminals.items():
            if pnet_b == tnet:
                continue
            for tp_b in plist_b:
                if tp_b.layer == "M1" and (tp_b.cy - pin_clr_b) < y1_t and y0_t < (tp_b.cy + pin_clr_b):
                    if (tp_b.cx - pin_clr_b) < x_hi and x_lo < (tp_b.cx + pin_clr_b):
                        blocked.append((tp_b.cx - pin_clr_b - 0.05, tp_b.cx + pin_clr_b + 0.05))
        blocked.sort()
        segs: List[Tuple[float, float]] = []
        cur = x_lo
        for bx0, bx1 in blocked:
            if bx0 > cur + 1.00:
                segs.append((pdk.snap(cur), pdk.snap(min(x_hi, bx0))))
            cur = max(cur, bx1)
        if x_hi > cur + 1.00:
            segs.append((pdk.snap(cur), pdk.snap(x_hi)))
        for sx0, sx1 in segs:
            if sx1 - sx0 >= 1.00 and _rect_clear_for_tap(sx0, y0_t, sx1, y1_t, pad=tap_m1_pad, skip_net=tnet, allow_nw=allow_nw_flag):
                add_well_tap_strip(cell, pdk, sx0, y0_t, sx1, y1_t, net=tnet, kind=kind_t)
                ty_c = pdk.snap(0.5 * (y0_t + y1_t))
                t_xs = _pick_clear_tap_x(ty_c, sx0, sx1, tnet, n_taps=2 if (sx1 - sx0) >= 8.0 else 1)
                for tx_c in (t_xs or [pdk.snap(0.5 * (sx0 + sx1))]):
                    well_tap_attach.append((tnet, tx_c, ty_c))
                placed_strips.append(BBox(sx0, y0_t, sx1, y1_t))
        return placed_strips

    def _max_dist_to_taps(dev_bb: BBox, tap_bbs: Sequence[BBox]) -> float:
        if not tap_bbs:
            return 1e9
        worst = 0.0
        for px in (dev_bb.x0, dev_bb.cx, dev_bb.x1):
            for py in (dev_bb.y0, dev_bb.cy, dev_bb.y1):
                nearest = min(
                    math.hypot(max(0.0, tb.x0 - px, px - tb.x1), max(0.0, tb.y0 - py, py - tb.y1))
                    for tb in tap_bbs
                )
                worst = max(worst, nearest)
        return worst

    pmos_by_blk: Dict[str, List[BBox]] = defaultdict(list)
    for bid, rbb in pmos_blocks_bbs:
        pmos_by_blk[bid].append(rbb)
    nmos_by_blk: Dict[str, List[BBox]] = defaultdict(list)
    for bid, rbb in nmos_blocks_bbs:
        nmos_by_blk[bid].append(rbb)

    tap_m1_pad = pdk.snap_up(max(0.26, pdk.layer_spacing("M1") + 0.03))
    well_tap_attach: List[Tuple[str, float, float]] = []
    placed_block_taps: Dict[Tuple[str, str], Tuple[float, float, float]] = {}
    placed_nw_taps: List[BBox] = []
    placed_psub_taps: List[BBox] = []
    all_pmos_bbs_flat = [b for _, b in pmos_blocks_bbs]
    all_nmos_bbs_flat = [b for _, b in nmos_blocks_bbs]
    bjt_bbs_flat = [d.bbox for d in cell.devices if d.kind == "bjt"]
    non_pmos_obs_bbs = all_nmos_bbs_flat + bjt_bbs_flat

    # 1. MERGED CONTIGUOUS N-WELL + SHARED HORIZONTAL N-TAP BANDS (zero per-row side tap ears!)
    merged_nw_bbs: List[BBox] = []
    nw_tie_net = vdd_net or next(
        (d.nets.get("B") for d in cell.devices if d.kind in ("pmos", "rf_pmos") and d.nets.get("B")),
        primary_tie_net,
    )
    if all_pmos_bbs_flat:
        px0_u = pdk.snap(min(b.x0 for b in all_pmos_bbs_flat) - 0.50)
        px1_u = pdk.snap(max(b.x1 for b in all_pmos_bbs_flat) + 0.50)
        py0_u = pdk.snap(min(b.y0 for b in all_pmos_bbs_flat) - 0.45)
        py1_u = pdk.snap(max(b.y1 for b in all_pmos_bbs_flat) + 0.45)
        # Check if ONE contiguous N-Well encloses ALL PMOS without hitting any NMOS/BJT active region,
        # OR whether a multi-ratio 2D PMOS block requires its own vertically symmetric WPE N-Well!
        cand_nw = BBox(px0_u, py0_u, px1_u, py1_u)
        clashes_nmos = any(cand_nw.expand(0.42).intersects(nb) for nb in non_pmos_obs_bbs)
        needs_split_wpe_nw = (
            len(pmos_by_blk) >= 2
            and any(
                blk_map.get(bid_p) and blk_map[bid_p].unit_params.get("needs_dedicated_wpe_nwell")
                for bid_p in pmos_by_blk
            )
        )
        if not clashes_nmos and not needs_split_wpe_nw:
            # Find highest M1/DIFF/POLY top + M1 signal pin pads inside PMOS zone so Top Horizontal N-Tap clears ALL cleanly!
            top_m1_p = max(
                (
                    r.y1 for r in cell.rects
                    if r.layer in ("M1", "DIFF", "POLY") and r.net != nw_tie_net
                    and r.x0 < px1_u and px0_u < r.x1 and r.y0 >= py0_u - 0.5
                ),
                default=max(b.y1 for b in all_pmos_bbs_flat),
            )
            pin_clr_tp = tap_m1_pad + 0.38
            top_pin_p = max(
                (
                    tp.cy + pin_clr_tp
                    for pnet_t, plist_t in net_terminals.items()
                    if pnet_t != nw_tie_net
                    for tp in plist_t
                    if tp.layer == "M1" and (px0_u - 0.5) <= tp.cx <= (px1_u + 0.5) and tp.cy >= py0_u - 0.5
                ),
                default=top_m1_p,
            )
            ntap_y0 = pdk.snap(max(max(b.y1 for b in all_pmos_bbs_flat) + 0.42, top_m1_p + 0.42, top_pin_p + 0.04))
            ntap_y1 = pdk.snap(ntap_y0 + 0.72)
            nw_top_y1 = pdk.snap(ntap_y1 + 0.35)
            # Balance merged N-Well horizontal margin symmetrically for enclosed 2D PMOS matched quads
            # (prevents outer-unit X-edge < top-Y-edge corner WPE asymmetry when a bias row sits above a 2x4 quad!).
            sym_nw_x = float(cand.symmetry_axis_x)
            nw_half = max(sym_nw_x - px0_u, px1_u - sym_nw_x)
            dmap_nw = {d.name: d for d in cell.devices}
            passive_obs_nw = [
                d.bbox for d in cell.devices if d.kind in ("mim_cap", "resistor", "bjt", "dummy_resistor")
            ]
            for mg_w in cell.matching_groups:
                m_devs = [
                    dmap_nw[dn] for dl in mg_w.members.values() for dn in dl
                    if dn in dmap_nw and not dmap_nw[dn].is_dummy and dmap_nw[dn].kind in ("pmos", "rf_pmos")
                ]
                if len(m_devs) >= 8:
                    x_radii = {round(abs(d.cx - sym_nw_x), 2) for d in m_devs}
                    if len(x_radii) < 2:
                        continue
                    q_x_out = max(max(abs(d.x0 - sym_nw_x), abs(d.x1 - sym_nw_x)) for d in m_devs)
                    q_y_top = max(d.y1 for d in m_devs)
                    d_top_y = nw_top_y1 - q_y_top
                    if d_top_y > 0.50 and (nw_half - q_x_out) < d_top_y:
                        req_half = pdk.snap_up(q_x_out + d_top_y + 0.05)
                        if (req_half - nw_half) <= 3.0:
                            cand_exp = BBox(pdk.snap(sym_nw_x - req_half), py0_u, pdk.snap(sym_nw_x + req_half), nw_top_y1)
                            if (
                                not any(cand_exp.expand(0.45).intersects(nb) for nb in non_pmos_obs_bbs)
                                and not any(cand_exp.expand(0.25).intersects(pb_o) for pb_o in passive_obs_nw)
                            ):
                                nw_half = req_half
            px0_u = pdk.snap(sym_nw_x - nw_half)
            px1_u = pdk.snap(sym_nw_x + nw_half)
            merged_nw = BBox(px0_u, py0_u, px1_u, nw_top_y1)
            cell.add_rect("NW", merged_nw.x0, merged_nw.y0, merged_nw.x1, merged_nw.y1, net=nw_tie_net, role="well")
            merged_nw_bbs.append(merged_nw)
            placed_nw_taps.extend(_place_horiz_tap_band(pdk.snap(px0_u + 0.25), pdk.snap(px1_u - 0.25), ntap_y0, ntap_y1, nw_tie_net, "NW"))

            # If PMOS vertical span > 13.0um (e.g. Miller OTA bias + 2x4 quad), add an inter-row or bottom horizontal N-Tap!
            if (max(b.y1 for b in all_pmos_bbs_flat) - min(b.y0 for b in all_pmos_bbs_flat)) > 13.0:
                p_sorted_y = sorted(all_pmos_bbs_flat, key=lambda b: b.y0)
                added_mid_ntap = False
                for ba, bb_next in zip(p_sorted_y, p_sorted_y[1:]):
                    gap_y_p = bb_next.y0 - ba.y1
                    if gap_y_p >= 1.55:
                        my0 = pdk.snap(0.5 * (ba.y1 + bb_next.y0) - 0.36)
                        my1 = pdk.snap(my0 + 0.72)
                        res_t = _place_horiz_tap_band(pdk.snap(px0_u + 0.25), pdk.snap(px1_u - 0.25), my0, my1, nw_tie_net, "NW")
                        if res_t:
                            placed_nw_taps.extend(res_t)
                            added_mid_ntap = True
                            break
                if not added_mid_ntap:
                    # Try placing a bottom horizontal N-Tap strip inside NW clear of NMOS >= 0.45um
                    nmos_top_y = max((nb.y1 for nb in non_pmos_obs_bbs if nb.x0 < px1_u + 0.5 and px0_u < nb.x1 + 0.5 and nb.y1 <= py0_u + 0.5), default=-1e9)
                    bot_m1_p = min(
                        (
                            r.y0 for r in cell.rects
                            if r.layer in ("M1", "DIFF", "POLY") and r.net != nw_tie_net
                            and r.x0 < px1_u and px0_u < r.x1 and r.y0 >= py0_u - 0.8 and r.y1 <= py1_u
                        ),
                        default=min(b.y0 for b in all_pmos_bbs_flat),
                    )
                    bt_y1 = pdk.snap(min(min(b.y0 for b in all_pmos_bbs_flat), bot_m1_p) - 0.42)
                    bt_y0 = pdk.snap(bt_y1 - 0.72)
                    if bt_y0 - 0.35 >= nmos_top_y + 0.45:
                        cell.add_rect("NW", px0_u, pdk.snap(bt_y0 - 0.35), px1_u, py0_u + 0.20, net=nw_tie_net, role="well")
                        merged_nw_bbs[-1] = BBox(px0_u, pdk.snap(bt_y0 - 0.35), px1_u, nw_top_y1)
                        placed_nw_taps.extend(_place_horiz_tap_band(pdk.snap(px0_u + 0.25), pdk.snap(px1_u - 0.25), bt_y0, bt_y1, nw_tie_net, "NW"))
        else:
            # Per-block symmetric N-Well (used for multi-ratio 2D WPE isolation OR multi-column interleaved topology!)
            sym_nw_x_s = float(cand.symmetry_axis_x)
            for bid_p, bbs in sorted(pmos_by_blk.items(), key=lambda kv: min(b.y0 for b in kv[1])):
                raw_x0, raw_x1 = min(b.x0 for b in bbs) - 0.50, max(b.x1 for b in bbs) + 0.50
                raw_y0, raw_y1 = min(b.y0 for b in bbs), max(b.y1 for b in bbs)
                if needs_split_wpe_nw:
                    hw_s = pdk.snap_up(max(sym_nw_x_s - raw_x0, raw_x1 - sym_nw_x_s))
                    bx0, bx1 = pdk.snap(sym_nw_x_s - hw_s), pdk.snap(sym_nw_x_s + hw_s)
                else:
                    bx0, bx1 = pdk.snap(raw_x0), pdk.snap(raw_x1)
                by0 = pdk.snap(raw_y0 - 0.45)
                top_m1_b = max(
                    (
                        r.y1 for r in cell.rects
                        if r.layer in ("M1", "DIFF", "POLY") and r.net != nw_tie_net
                        and r.x0 < bx1 and bx0 < r.x1 and r.y0 >= by0 - 0.3 and r.y1 <= raw_y1 + 0.85
                    ),
                    default=raw_y1,
                )
                ty0 = pdk.snap(max(raw_y1 + 0.42, top_m1_b + 0.42))
                ty1 = pdk.snap(ty0 + 0.72)
                by1 = pdk.snap(ty1 + 0.35)
                for nbb in non_pmos_obs_bbs:
                    if nbb.y0 < by1 + 0.45 and by0 < nbb.y1 + 0.45:
                        if nbb.x1 <= min(b.x0 for b in bbs) + 0.05:
                            bx0 = max(bx0, pdk.snap(nbb.x1 + 0.45))
                        elif nbb.x0 >= max(b.x1 for b in bbs) - 0.05:
                            bx1 = min(bx1, pdk.snap(nbb.x0 - 0.45))
                        elif nbb.y1 <= min(b.y0 for b in bbs) + 0.05:
                            by0 = max(by0, pdk.snap(nbb.y1 + 0.45))
                        elif nbb.y0 >= max(b.y1 for b in bbs) - 0.05:
                            by1 = min(by1, pdk.snap(nbb.y0 - 0.45))
                cell.add_rect("NW", bx0, by0, bx1, by1, net=nw_tie_net, role="well")
                merged_nw_bbs.append(BBox(bx0, by0, bx1, by1))
                if ty1 <= by1 - 0.25:
                    placed_nw_taps.extend(_place_horiz_tap_band(pdk.snap(bx0 + 0.25), pdk.snap(bx1 - 0.25), ty0, ty1, nw_tie_net, "NW"))

        # Safety latch-up check: if ANY PMOS block is still > 13.5um from all horizontal N-Taps, add a compact local side tap!
        for bid_p, bbs in sorted(pmos_by_blk.items()):
            blk_bb_p = BBox(min(b.x0 for b in bbs), min(b.y0 for b in bbs), max(b.x1 for b in bbs), max(b.y1 for b in bbs))
            if _max_dist_to_taps(blk_bb_p, placed_nw_taps) <= 13.5:
                continue
            is_ext_p = (str(pdk.devices.get("pmos", {}).get("mos_sd_style", "internal")) == "external_both")
            pad_s = (2.15 if is_ext_p else 2.05) if (bid_p in quad_drain_blocks) else (1.38 if is_ext_p else 1.15)
            nw_ex0, nw_ex1 = pdk.snap(blk_bb_p.x0 - pad_s), pdk.snap(blk_bb_p.x1 + pad_s)
            ty0_s, ty1_s = pdk.snap(blk_bb_p.y0 - 0.10), pdk.snap(blk_bb_p.y1 + 0.10)
            for side_t, (tx0, tx1) in (("L", (nw_ex0 + 0.12, nw_ex0 + 0.88)), ("R", (nw_ex1 - 0.88, nw_ex1 - 0.12))):
                if any(BBox(tx0 - 0.35, ty0_s - 0.35, tx1 + 0.35, ty1_s + 0.35).intersects(nb) for nb in non_pmos_obs_bbs):
                    continue
                if _rect_clear_for_tap(tx0, ty0_s, tx1, ty1_s, pad=tap_m1_pad, skip_net=nw_tie_net, allow_nw=True):
                    tx_c = pdk.snap(0.5 * (tx0 + tx1))
                    ty_c = _pick_clear_tap_y(tx_c, ty0_s, ty1_s, nw_tie_net, prefer_top=True)
                    if ty_c is not None:
                        cell.add_rect("NW", pdk.snap(min(tx0 - 0.18, blk_bb_p.x0)), pdk.snap(ty0_s - 0.35), pdk.snap(max(tx1 + 0.18, blk_bb_p.x1)), pdk.snap(ty1_s + 0.35), net=nw_tie_net, role="well")
                        add_well_tap_strip(cell, pdk, tx0, ty0_s, tx1, ty1_s, net=nw_tie_net, kind="NW")
                        well_tap_attach.append((nw_tie_net, tx_c, ty_c))
                        placed_nw_taps.append(BBox(tx0, ty0_s, tx1, ty1_s))
                        placed_block_taps[(bid_p, side_t)] = (tx_c, ty0_s, ty1_s)

        # Same-net NW_2a spacing bridge: merge any same-net NW islands closer than PDK NW min_spacing
        # (ensuring bridge dims >= nw_min_w and clearing all NMOS/PSUB obstacles by >= 0.42um!)
        nw_min_sp = float(pdk.layer_spacing("NW")) if "NW" in pdk.layers else 0.60
        nw_min_w = float(pdk.min_width("NW")) if "NW" in pdk.layers else 0.86
        seen_nw_b: Set[Tuple[float, float, float, float]] = set()
        for _nw_pass in range(3):
            nw_well_rects = [r for r in cell.rects if r.layer == "NW" and r.net == nw_tie_net and r.role == "well"]
            nw_bridges: List[Tuple[float, float, float, float]] = []
            for ii in range(len(nw_well_rects)):
                ra = nw_well_rects[ii]
                for jj in range(ii + 1, len(nw_well_rects)):
                    rb = nw_well_rects[jj]
                    ox0, ox1 = max(ra.x0, rb.x0), min(ra.x1, rb.x1)
                    if ox1 - ox0 >= nw_min_w:
                        lo_n, hi_n = (ra, rb) if ra.y1 <= rb.y0 else (rb, ra)
                        gy = hi_n.y0 - lo_n.y1
                        if 1e-4 < gy < nw_min_sp - 1e-4:
                            bx0_n, bx1_n = pdk.snap(ox0), pdk.snap(ox1)
                            span_y = max(gy + 0.24, nw_min_w + 0.04)
                            mid_y_n = 0.5 * (lo_n.y1 + hi_n.y0)
                            by0_n = pdk.snap(max(lo_n.y0, mid_y_n - 0.5 * span_y))
                            by1_n = pdk.snap(min(hi_n.y1, by0_n + span_y))
                            by0_n = pdk.snap(max(lo_n.y0, by1_n - span_y))
                            if (by1_n - by0_n) >= nw_min_w - 1e-4 and not any(
                                BBox(bx0_n, by0_n, bx1_n, by1_n).expand(0.42).intersects(nb) for nb in non_pmos_obs_bbs
                            ):
                                nw_bridges.append((bx0_n, by0_n, bx1_n, by1_n))
                    oy0, oy1 = max(ra.y0, rb.y0), min(ra.y1, rb.y1)
                    if oy1 - oy0 >= nw_min_w:
                        lt_n, rt_n = (ra, rb) if ra.x1 <= rb.x0 else (rb, ra)
                        gx = rt_n.x0 - lt_n.x1
                        if 1e-4 < gx < nw_min_sp - 1e-4:
                            by0_n, by1_n = pdk.snap(oy0), pdk.snap(oy1)
                            span_x = max(gx + 0.24, nw_min_w + 0.04)
                            mid_x_n = 0.5 * (lt_n.x1 + rt_n.x0)
                            bx0_n = pdk.snap(max(lt_n.x0, mid_x_n - 0.5 * span_x))
                            bx1_n = pdk.snap(min(rt_n.x1, bx0_n + span_x))
                            bx0_n = pdk.snap(max(lt_n.x0, bx1_n - span_x))
                            if (bx1_n - bx0_n) >= nw_min_w - 1e-4 and not any(
                                BBox(bx0_n, by0_n, bx1_n, by1_n).expand(0.42).intersects(nb) for nb in non_pmos_obs_bbs
                            ):
                                nw_bridges.append((bx0_n, by0_n, bx1_n, by1_n))
            new_b = [b for b in set(nw_bridges) if b not in seen_nw_b]
            if not new_b:
                break
            for nb_b in new_b:
                seen_nw_b.add(nb_b)
                cell.add_rect("NW", nb_b[0], nb_b[1], nb_b[2], nb_b[3], net=nw_tie_net, role="well")

    # 2. SHARED HORIZONTAL P-TAP BANDS (bottom band right above AVSS + well-seam isolation band!)
    psub_tie_net = vss_net or next(
        (d.nets.get("B") for d in cell.devices if d.kind in ("nmos", "rf_nmos") and d.nets.get("B")),
        primary_tie_net,
    )
    if all_nmos_bbs_flat:
        nx0_u = pdk.snap(min(b.x0 for b in all_nmos_bbs_flat))
        nx1_u = pdk.snap(max(b.x1 for b in all_nmos_bbs_flat))
        ny0_u = pdk.snap(min(b.y0 for b in all_nmos_bbs_flat))
        ny1_u = pdk.snap(max(b.y1 for b in all_nmos_bbs_flat))
        # Bottom horizontal P-Tap band right below lowest NMOS M1/DIFF + M1 signal pin pads
        bot_m1_n = min(
            (
                r.y0 for r in cell.rects
                if r.layer in ("M1", "DIFF", "POLY") and r.net != psub_tie_net
                and r.x0 < nx1_u + 0.3 and nx0_u - 0.3 < r.x1 and r.y0 <= ny0_u + 0.5 and r.y1 >= ny0_u - 1.0
            ),
            default=ny0_u,
        )
        pin_clr_bn = tap_m1_pad + 0.38
        bot_pin_n = min(
            (
                tp.cy - pin_clr_bn
                for pnet_t, plist_t in net_terminals.items()
                if pnet_t != psub_tie_net
                for tp in plist_t
                if tp.layer == "M1" and (nx0_u - 0.5) <= tp.cx <= (nx1_u + 0.5) and tp.cy <= ny0_u + 1.0
            ),
            default=bot_m1_n,
        )
        ptap_y1 = pdk.snap(min(ny0_u - 0.42, bot_m1_n - 0.42, bot_pin_n - 0.04))
        ptap_y0 = pdk.snap(ptap_y1 - 0.72)
        placed_psub_taps.extend(_place_horiz_tap_band(nx0_u, nx1_u, ptap_y0, ptap_y1, psub_tie_net, "PSUB"))

        # Well-Seam Horizontal P-Tap Isolation Strip (between top NMOS and bottom N-Well!)
        if merged_nw_bbs:
            min_nw_y0 = min(nb.y0 for nb in merged_nw_bbs)
            is_ext_n_seam = (str(pdk.devices.get("nmos", {}).get("mos_sd_style", "internal")) == "external_both")
            top_m1_n = max(
                (
                    r.y1 for r in cell.rects
                    if r.layer in ("M1", "DIFF", "POLY") and r.net != psub_tie_net
                    and r.x0 < nx1_u + 0.3 and nx0_u - 0.3 < r.x1 and r.y1 <= min_nw_y0 and r.y0 >= ny1_u - 1.5
                ),
                default=ny1_u,
            )
            # Clear external_both PCell internal M1 straps above ny1_u by >=0.62um (prevents Calibre M1_2!)
            # AND clear any PMOS source bus protruding slightly below min_nw_y0 (internal SD style)!
            bot_m1_above = min(
                (
                    r.y0 for r in cell.rects
                    if r.layer in ("M1", "DIFF", "POLY") and r.net != psub_tie_net
                    and r.x0 < nx1_u + 0.3 and nx0_u - 0.3 < r.x1 and r.y0 > ny1_u + 0.6 and r.y0 <= min_nw_y0 + 0.5
                ),
                default=min_nw_y0,
            )
            seam_lo = pdk.snap(max(ny1_u + (0.62 if is_ext_n_seam else 0.42), top_m1_n + 0.34))
            seam_hi = pdk.snap(min(min_nw_y0 - 0.42, bot_m1_above - 0.46))
            if seam_hi - seam_lo >= 0.72:
                sy0_t = pdk.snap(0.5 * (seam_lo + seam_hi) - 0.36)
                sy1_t = pdk.snap(sy0_t + 0.72)
                placed_psub_taps.extend(_place_horiz_tap_band(nx0_u, nx1_u, sy0_t, sy1_t, psub_tie_net, "PSUB"))

        # Safety latch-up check: ONLY add a side P-Tap if an NMOS block is still > 13.5um from all placed P-Taps!
        for bid_n, bbs in sorted(nmos_by_blk.items()):
            blk_bb_n = BBox(min(b.x0 for b in bbs), min(b.y0 for b in bbs), max(b.x1 for b in bbs), max(b.y1 for b in bbs))
            if _max_dist_to_taps(blk_bb_n, placed_psub_taps) <= 13.5:
                continue
            is_ext_n = (str(pdk.devices.get("nmos", {}).get("mos_sd_style", "internal")) == "external_both")
            nb_pad_x = (1.60 if is_ext_n else 1.55) if (bid_n in quad_drain_blocks) else (1.25 if is_ext_n else 1.05)
            nb_x0 = pdk.snap(blk_bb_n.x0 - nb_pad_x)
            nb_x1 = pdk.snap(blk_bb_n.x1 + nb_pad_x)
            if blk_bb_n.height >= 0.70:
                for side_t, (tx0, tx1) in (("L", (nb_x0 - 0.36, nb_x0 + 0.36)), ("R", (nb_x1 - 0.36, nb_x1 + 0.36))):
                    if _rect_clear_for_tap(tx0, blk_bb_n.y0, tx1, blk_bb_n.y1, pad=tap_m1_pad, skip_net=psub_tie_net, allow_nw=False):
                        tx_c = pdk.snap(0.5 * (tx0 + tx1))
                        ty_c = _pick_clear_tap_y(tx_c, blk_bb_n.y0, blk_bb_n.y1, psub_tie_net, prefer_top=False)
                        if ty_c is not None:
                            add_well_tap_strip(cell, pdk, tx0, blk_bb_n.y0, tx1, blk_bb_n.y1, net=psub_tie_net, kind="PSUB")
                            well_tap_attach.append((psub_tie_net, tx_c, ty_c))
                            placed_psub_taps.append(BBox(tx0, blk_bb_n.y0, tx1, blk_bb_n.y1))
                            placed_block_taps[(bid_n, side_t)] = (tx_c, blk_bb_n.y0, blk_bb_n.y1)

    # ------------------------------------------------------------------
    # M1.6: Propagate PMOS WPE Symmetry + Physical 2nd-Order Moment Constraints onto EVERY MatchingGroup!
    # ------------------------------------------------------------------
    dev_by_name_post = {d.name: d for d in cell.devices}
    nw_rects_all = [r.bbox for r in cell.rects if r.layer == "NW"]
    intent_limits_cfg = intent.get("limits", {}) if isinstance(intent, dict) else {}
    intent_mg_cfg = intent.get("match_limits", {}) if isinstance(intent, dict) else {}
    for mg in cell.matching_groups:
        act_devs_mg = [dev_by_name_post[dn] for dlist in mg.members.values() for dn in dlist if dn in dev_by_name_post]
        if not act_devs_mg:
            continue
        # 1. PMOS WPE symmetry: ALWAYS enable require_wpe_symmetry + bind actual enclosing NW bbox!
        pmos_devs_mg = [d for d in act_devs_mg if d.kind in ("pmos", "rf_pmos")]
        if pmos_devs_mg:
            mg.require_wpe_symmetry = True
            mg_bb = BBox(
                min(d.x0 for d in pmos_devs_mg),
                min(d.y0 for d in pmos_devs_mg),
                max(d.x1 for d in pmos_devs_mg),
                max(d.y1 for d in pmos_devs_mg),
            )
            enc_nws = [
                wb for wb in (merged_nw_bbs + nw_rects_all)
                if wb.x0 <= mg_bb.x0 + 1e-4 and wb.x1 >= mg_bb.x1 - 1e-4
                and wb.y0 <= mg_bb.y0 + 1e-4 and wb.y1 >= mg_bb.y1 - 1e-4
            ]
            if enc_nws:
                # Choose tightest enclosing N-Well
                best_wb = min(enc_nws, key=lambda b: b.area)
                mg.well_bbox = [best_wb.x0, best_wb.y0, best_wb.x1, best_wb.y1]
            elif nw_rects_all:
                # Union of overlapping NW rects
                ov_nws = [wb for wb in nw_rects_all if wb.intersects(mg_bb)]
                if ov_nws:
                    mg.well_bbox = [
                        min(b.x0 for b in ov_nws),
                        min(b.y0 for b in ov_nws),
                        max(b.x1 for b in ov_nws),
                        max(b.y1 for b in ov_nws),
                    ]
        # 2. Explicit intent limits take absolute priority (never weakened or dropped!)
        g_ovr = intent_mg_cfg.get(mg.name, {}) if isinstance(intent_mg_cfg, dict) else {}
        if g_ovr.get("max_centroid_err_um") is not None:
            mg.max_centroid_err_um = float(g_ovr["max_centroid_err_um"])
        elif intent_limits_cfg.get("max_centroid_um") is not None:
            mg.max_centroid_err_um = float(intent_limits_cfg["max_centroid_um"])
        if g_ovr.get("max_rms_ratio") is not None:
            mg.max_rms_ratio = float(g_ovr["max_rms_ratio"])
            mg.second_order_applicability = "APPLICABLE"
            mg.second_order_reason = "explicit intent max_rms_ratio"
        if g_ovr.get("max_cov_xy_delta_um2") is not None:
            mg.max_cov_xy_delta_um2 = float(g_ovr["max_cov_xy_delta_um2"])
        # 3. Physics-based 2nd-order moment applicability for auto-generated arrays (honest classification!)
        if mg.max_rms_ratio is None:
            counts = [len(ulist) for ulist in mg.members.values()]
            n_rows_mg = len({round(d.cy, 1) for d in act_devs_mg})
            if min(counts) < 2:
                mg.second_order_applicability = "NOT_APPLICABLE"
                mg.second_order_reason = "single-unit member has zero spatial spread (rms=0); split unit for 2nd-order cancellation"
            elif n_rows_mg >= 2:
                mg.max_rms_ratio = 1.25 if len(set(counts)) == 1 else 1.50
                mg.second_order_applicability = "APPLICABLE"
                mg.second_order_reason = f"2D {n_rows_mg}-row multi-unit matched array"
                if min(counts) >= 4 and len(set(counts)) == 1 and mg.max_cov_xy_delta_um2 is None:
                    mg.max_cov_xy_delta_um2 = 0.50
            else:
                # 1D multi-unit array: check if actual unit count supports 2nd-order spread equality (e.g. >=4/member)
                # Without forcing unphysical 1.25 on a 1D 2+2 ABBA (whose physical minimum is 3.00), mark NOT_CHECKED honestly!
                mg.second_order_applicability = "NOT_CHECKED"
                mg.second_order_reason = "1D single-row array cancels 1st-order centroid only; 2nd-order quadratic spread requires 2D quad or >=4-unit compensated sequence"

    # Tie pending non-supply-S edge dummies directly on M1 to nearest unobstructed same-net horizontal/side tap (0 extra width!)
    for bid_d, tnet_d, side_d, outer_dx, tie_dy, _ in pending_dummy_ties:
        tap_info = placed_block_taps.get((bid_d, side_d))
        if tap_info is not None:
            tap_cx, tap_y_lo, tap_y_hi = tap_info
            y_tie_use = pdk.snap(max(tap_y_lo + 0.20, min(tap_y_hi - 0.20, tie_dy)))
            hx0, hx1 = min(outer_dx, tap_cx), max(outer_dx, tap_cx)
            m1_clear = not any(
                r.layer == "M1" and r.net and r.net != tnet_d
                and r.x0 < hx1 + tap_m1_pad and hx0 < r.x1 + tap_m1_pad
                and r.y0 < y_tie_use + 0.16 + tap_m1_pad and (y_tie_use - 0.16) < r.y1 + tap_m1_pad
                for r in cell.rects
            )
            if m1_clear:
                add_wire_h(cell, pdk, "M1", hx0 - 0.14, hx1 + 0.14, y_tie_use, 0.28, net=tnet_d, role="guard")
                continue
        # Try clean direct vertical M1 tie to nearest horizontal same-net tap band right above/below outer_dx!
        cand_htaps = [tb for tb in (placed_nw_taps if tnet_d == vdd_net else placed_psub_taps) if tb.x0 - 0.10 <= outer_dx <= tb.x1 + 0.10]
        tied_vert = False
        for tb in sorted(cand_htaps, key=lambda b: abs(b.cy - tie_dy)):
            vy0, vy1 = min(tie_dy, tb.cy), max(tie_dy, tb.cy)
            if vy1 - vy0 > 14.0:
                continue
            m1_v_clear = not any(
                r.layer == "M1" and r.net and r.net != tnet_d
                and r.x0 < outer_dx + 0.16 + tap_m1_pad and (outer_dx - 0.16) < r.x1 + tap_m1_pad
                and r.y0 < vy1 + tap_m1_pad and vy0 < r.y1 + tap_m1_pad
                for r in cell.rects
            )
            if m1_v_clear:
                add_wire_v(cell, pdk, "M1", outer_dx, vy0 - 0.14, vy1 + 0.14, 0.28, net=tnet_d, role="guard")
                # Fill any tiny same-net M1_2 notch (< min_spacing + 0.05um) against nearby same-net M1 (well-tap V1 pads or adjacent-row dummy M1!)
                m1_notch_lim = pdk.layer_spacing("M1") + 0.05
                tie_x0, tie_x1 = pdk.snap(outer_dx - 0.14), pdk.snap(outer_dx + 0.14)
                tie_y0, tie_y1 = pdk.snap(vy0 - 0.14), pdk.snap(vy1 + 0.14)
                same_net_m1_boxes = [
                    r.bbox for r in cell.rects
                    if r.layer == "M1" and r.net == tnet_d
                    and r.y0 < tie_y1 and tie_y0 < r.y1
                ]
                for d_ex in cell.devices:
                    if d_ex.is_dummy and d_ex.nets.get("G") == tnet_d:
                        for tk_e in ("G", "S", "D"):
                            tb_e = d_ex.terminals.get(tk_e)
                            if tb_e and tb_e[1] < tie_y1 and tie_y0 < tb_e[3]:
                                same_net_m1_boxes.append(BBox(*tb_e))
                for sb_m1 in same_net_m1_boxes:
                    h_gap = max(sb_m1.x0 - tie_x1, tie_x0 - sb_m1.x1)
                    if 0.0 < h_gap < m1_notch_lim:
                        fy0 = pdk.snap(max(tie_y0, sb_m1.y0))
                        fy1 = pdk.snap(min(tie_y1, sb_m1.y1))
                        fx0 = pdk.snap(min(tie_x0, sb_m1.x0))
                        fx1 = pdk.snap(max(tie_x1, sb_m1.x1))
                        if fy1 - fy0 >= 0.02 and not any(
                            r.layer == "M1" and r.net and r.net != tnet_d
                            and r.x0 < fx1 + tap_m1_pad and fx0 < r.x1 + tap_m1_pad
                            and r.y0 < fy1 + tap_m1_pad and fy0 < r.y1 + tap_m1_pad
                            for r in cell.rects
                        ):
                            cell.add_rect("M1", fx0, fy0, fx1, fy1, net=tnet_d, role="guard")
                for wt_n, wt_x, wt_y in well_tap_attach:
                    if wt_n == tnet_d and abs(wt_y - tb.cy) < 0.20:
                        gap_nx = abs(outer_dx - wt_x) - 0.59
                        if 0.0 < gap_nx < m1_notch_lim:
                            bx_l = pdk.snap(min(outer_dx - 0.14, wt_x - 0.45))
                            bx_r = pdk.snap(max(outer_dx + 0.14, wt_x + 0.45))
                            cell.add_rect("M1", bx_l, pdk.snap(wt_y - 0.45), bx_r, pdk.snap(wt_y + 0.45), net=tnet_d, role="guard")
                tied_vert = True
                break
        if not tied_vert:
            supply_attach_pts[tnet_d].append((outer_dx, tie_dy, "M1"))

    for bar in cand.isolation_bars:
        bx0, by0, bx1, by1 = bar["bbox"]
        if vss_net and _rect_clear_for_tap(bx0, by0, bx1, by1, pad=tap_m1_pad, skip_net=vss_net, allow_nw=False):
            add_well_tap_strip(cell, pdk, bx0, by0, bx1, by1, net=vss_net, kind="PSUB")
            well_tap_attach.append((vss_net, pdk.snap(0.5 * (bx0 + bx1)), pdk.snap(0.5 * (by0 + by1))))

    implant_merge_info: Dict[str, Any] = {"enabled": bool(merge_implants), "clusters_merged": 0, "devices_covered": 0}
    if merge_implants:
        implant_merge_info = {"enabled": True, **merge_contiguous_implants(cell, pdk)}

    # ------------------------------------------------------------------
    # Compact Perimeter Guard Ring + Decoupled Centered M3 Power Rails (ONLY for REAL CDL supplies!) + ALL Top-Level CDL Ports!
    # ------------------------------------------------------------------
    clk_ports_list = [
        pt for pt in circuit.ports
        if pt not in supply_set and topo.net_constraints.get(pt) and topo.net_constraints[pt].role == "clock"
    ]
    real_core_bb = cell.bbox()
    clk_needs_bot = False
    clk_needs_top = False
    for cpt in clk_ports_list:
        c_tpts = net_terminals.get(cpt, [])
        c_avgy = (sum(t.cy for t in c_tpts) / len(c_tpts)) if c_tpts else 0.5 * (real_core_bb.y0 + real_core_bb.y1)
        if c_avgy <= 0.5 * (real_core_bb.y0 + real_core_bb.y1):
            clk_needs_bot = True
        else:
            clk_needs_top = True
    # Tight silicon perimeter frame (horizontal taps already inside core -> saves 3-5um in both X & Y;
    # reserve clean 4.35um M3 channel ONLY on the exact edge where a centered CLK port exits!)
    top_margin = (4.35 if clk_needs_top else (2.85 if vdd_net else 2.20))
    bot_margin = (4.35 if clk_needs_bot else (2.85 if vss_net else 2.20))
    ob = BBox(
        pdk.snap(real_core_bb.x0 - 1.85),
        pdk.snap(real_core_bb.y0 - bot_margin),
        pdk.snap(real_core_bb.x1 + 1.85),
        pdk.snap(real_core_bb.y1 + top_margin),
    )
    inner_gr = BBox(pdk.snap(ob.x0 + 1.38), pdk.snap(ob.y0 + 1.38), pdk.snap(ob.x1 - 1.38), pdk.snap(ob.y1 - 1.38))
    gr_net = vss_net or vdd_net
    gr_kind = "PSUB" if vss_net else "NW"
    if gr_net:
        place_guard_ring(cell, pdk, "PERIMETER_GR", inner_gr, kind=gr_kind, net=gr_net, ring_width_um=1.32, clearance_um=0.06)

    vdd_y = pdk.snap(ob.y1 - 1.80)
    vss_y = pdk.snap(ob.y0 + 1.80)
    w_rail_vdd = pdk.snap_up(max(1.60, i_vdd / j_m3 + 0.50))
    w_rail_vss = pdk.snap_up(max(1.60, i_vss / j_m3 + 0.50))
    if vdd_net:
        add_power_rail(cell, pdk, "M3", ob.x0 + 1.65, ob.x1 - 1.65, vdd_y, net=vdd_net, i_rms_mA=i_vdd, min_width_um=w_rail_vdd)
    if vss_net:
        add_power_rail(cell, pdk, "M3", ob.x0 + 1.65, ob.x1 - 1.65, vss_y, net=vss_net, i_rms_mA=i_vss, min_width_um=w_rail_vss)

    # Low-impedance 4-point perimeter guard-ring tie to its REAL supply rail (vss_net at bottom, or vdd_net at top if PMOS-only!)
    gr_left_x = pdk.snap(ob.x0 + 0.68)
    gr_right_x = pdk.snap(ob.x1 - 0.68)
    px_mid = pdk.snap(0.5 * (ob.x0 + ob.x1))
    placed_rail_v2_xs: Dict[str, List[float]] = defaultdict(list)
    if gr_net:
        gr_is_bot = (gr_net == vss_net)
        gr_edge_y = pdk.snap(ob.y0 + 0.68) if gr_is_bot else pdk.snap(ob.y1 - 0.68)
        gr_tie_y = pdk.snap(ob.y0 + 1.48) if gr_is_bot else pdk.snap(ob.y1 - 1.48)
        gr_far_y = pdk.snap(ob.y1 - 0.68) if gr_is_bot else pdk.snap(ob.y0 + 0.68)
        gr_cuts = pwr_cuts_vss if gr_is_bot else pwr_cuts_vdd
        for gx_tie in (pdk.snap(ob.x0 + 2.05), pdk.snap(ob.x1 - 2.05)):
            add_wire_h(cell, pdk, "M1", min(gr_left_x, gx_tie) if gx_tie < ob.cx else gx_tie, gx_tie if gx_tie < ob.cx else gr_right_x, gr_tie_y, 0.90, net=gr_net, role="guard")
            add_via_stack(cell, pdk, "M1", "M3", gx_tie, gr_tie_y, net=gr_net, role="guard", min_cuts=gr_cuts)
            placed_rail_v2_xs[gr_net].append(gx_tie)
        add_wire_v(cell, pdk, "M1", px_mid, min(gr_edge_y, gr_tie_y), max(gr_edge_y, gr_tie_y), 0.90, net=gr_net, role="guard")
        add_via_stack(cell, pdk, "M1", "M3", px_mid, gr_tie_y, net=gr_net, role="guard", min_cuts=gr_cuts)
        placed_rail_v2_xs[gr_net].append(px_mid)
        for gx_side in (gr_left_x, gr_right_x):
            add_via_stack(cell, pdk, "M1", "M2", gx_side, gr_tie_y, net=gr_net, role="guard", min_cuts=4)
            add_wire_v(cell, pdk, "M2", gx_side, min(gr_tie_y, gr_far_y), max(gr_tie_y, gr_far_y), 0.44, net=gr_net, role="guard")
            add_via_stack(cell, pdk, "M1", "M2", gx_side, pdk.snap(0.5 * (vss_y + vdd_y)), net=gr_net, role="guard", min_cuts=4)
            add_via_stack(cell, pdk, "M1", "M2", gx_side, gr_far_y, net=gr_net, role="guard", min_cuts=4)

    if vdd_net:
        cell.add_pin(vdd_net, "M3", pdk.snap(px_mid - 3.0), pdk.snap(vdd_y - 0.65), pdk.snap(px_mid + 3.0), pdk.snap(vdd_y + 0.65), direction="power")
        cell.net_budgets.append(
            CriticalNetBudget(net=vdd_net, role="POWER", max_c_total_fF=300.0, max_r_ohm=12.0, i_rms_mA=i_vdd)
        )
    if vss_net:
        cell.add_pin(vss_net, "M3", pdk.snap(px_mid - 3.0), pdk.snap(vss_y - 0.65), pdk.snap(px_mid + 3.0), pdk.snap(vss_y + 0.65), direction="ground")
        cell.net_budgets.append(
            CriticalNetBudget(net=vss_net, role="GROUND", max_c_total_fF=300.0, max_r_ohm=12.0, i_rms_mA=i_vss)
        )

    # Materialize EVERY non-supply top-level CDL `.SUBCKT` port using Physics-Driven Analog Port-Edge Assignment:
    #   1. Differential pairs (VINP/VINN, VOUTP/VOUTN) are ALWAYS locked strictly symmetrically (same Y when L/R,
    #      or quiet-left symmetric pair when a single-ended output occupies the right edge!).
    #   2. Single-ended clocks exit on the symmetry centerline (X = sym_axis_x) -> equidistant from VINP & VINN!
    #   3. Single-ended high-swing outputs exit on the right edge adjacent to their driving stage, far from diff_in!
    sig_ports = [pt for pt in circuit.ports if pt not in supply_set]
    placed_port_boxes: List[BBox] = []
    handled_ports: Set[str] = set()
    parallel_quad_pairs: Set[Tuple[str, str]] = set()
    has_single_ended_out = any(
        topo.net_constraints.get(pt) and topo.net_constraints[pt].role == "output" for pt in sig_ports
    )

    def _port_box_free(px: float, py: float, pad: float = 0.55) -> bool:
        cb = BBox(px - pad, py - pad, px + pad, py + pad)
        if any(cb.overlap_area(BBox(b.x0 - 0.45, b.y0 - 0.45, b.x1 + 0.45, b.y1 + 0.45)) > 0 for b in placed_port_boxes):
            return False
        # Avoid overlapping existing power rails or supply pins
        if abs(py - vdd_y) < 1.35 or abs(py - vss_y) < 1.35:
            return False
        return True

    for na, nb in topo.diff_net_pairs:
        if na in sig_ports and nb in sig_ports and na not in handled_ports and nb not in handled_ports:
            pts_a = net_terminals.get(na, [])
            pts_b = net_terminals.get(nb, [])
            role_a = topo.net_constraints[na].role if na in topo.net_constraints else "diff_in"
            is_diff_in = (role_a == "diff_in")
            pdir_d = "input" if is_diff_in else "output"
            avg_y = 0.5 * (
                (sum(t.cy for t in pts_a) / len(pts_a) if pts_a else 0.5 * (ob.y0 + ob.y1))
                + (sum(t.cy for t in pts_b) / len(pts_b) if pts_b else 0.5 * (ob.y0 + ob.y1))
            )
            sym_x = cand.symmetry_axis_x
            half_span = pdk.snap(min(sym_x - (ob.x0 + 2.00), (ob.x1 - 2.00) - sym_x))
            if half_span < 3.0:
                half_span = 3.0

            q_ex = direct_quad_exits.get((na, nb)) or direct_quad_exits.get((nb, na))
            # Case A: 2D Quad diff_in + single-ended output on RIGHT -> exit BOTH diff_in straight LEFT on equal-length M3!
            if is_diff_in and has_single_ended_out and q_ex is not None and len(pts_a) == 1 and len(pts_b) == 1:
                l_net, r_net = (na, nb) if (na, nb) in direct_quad_exits else (nb, na)
                x_ol, y_la, x_or, y_rb = q_ex
                px_left = pdk.snap(ob.x0 + 2.00)
                parallel_quad_pairs.add((na, nb))
                parallel_quad_pairs.add((nb, na))
                # Shift net_b's terminal to x_ol (both M3 quad channel bars already span [x_ol, x_or]!) -> EXACT 0.00% length mismatch!
                for pn, py_p_cur in ((l_net, y_la), (r_net, y_rb)):
                    pbb = BBox(pdk.snap(px_left - 0.40), pdk.snap(py_p_cur - 0.40), pdk.snap(px_left + 0.40), pdk.snap(py_p_cur + 0.40))
                    placed_port_boxes.append(pbb)
                    cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pn, role="pin")
                    cell.add_pin(pn, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction="input")
                    if not any(
                        r.layer == "M3" and r.net and r.net != pn
                        and r.x0 < max(px_left, x_ol) + 0.30 and min(px_left, x_ol) < r.x1 + 0.30
                        and r.y0 < py_p_cur + 0.48 and py_p_cur - 0.48 < r.y1
                        for r in cell.rects
                    ):
                        add_wire_h(cell, pdk, "M3", min(px_left, x_ol) - 0.18, max(px_left, x_ol) + 0.18, py_p_cur, 0.36, net=pn, role="route")
                        net_terminals[pn] = []
                        local_connected_pins += 1
                    else:
                        net_terminals[pn].append(TerminalPin(pn, px_left, py_p_cur, "M3", prefer_horizontal=True))
                    handled_ports.add(pn)
                continue

            # Case B: Pure symmetric 2D Quad diff_in (no single-ended right output) -> mirrored L/R direct equal-length M3!
            if q_ex is not None and len(pts_a) == 1 and len(pts_b) == 1:
                l_net, r_net = (na, nb) if (na, nb) in direct_quad_exits else (nb, na)
                x_ol, y_la, x_or, y_rb = q_ex
                px_l = pdk.snap(sym_x - half_span)
                px_r = pdk.snap(sym_x + half_span)
                for pn, px_p, py_p_cur, x_tap in ((l_net, px_l, y_la, x_ol), (r_net, px_r, y_rb, x_or)):
                    pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_p_cur - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_p_cur + 0.40))
                    placed_port_boxes.append(pbb)
                    cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pn, role="pin")
                    cell.add_pin(pn, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction=pdir_d)
                    if not any(
                        r.layer == "M3" and r.net and r.net != pn
                        and r.x0 < max(px_p, x_tap) + 0.30 and min(px_p, x_tap) < r.x1 + 0.30
                        and r.y0 < py_p_cur + 0.48 and py_p_cur - 0.48 < r.y1
                        for r in cell.rects
                    ):
                        add_wire_h(cell, pdk, "M3", min(px_p, x_tap) - 0.18, max(px_p, x_tap) + 0.18, py_p_cur, 0.36, net=pn, role="route")
                        net_terminals[pn] = []
                        local_connected_pins += 1
                    else:
                        net_terminals[pn].append(TerminalPin(pn, px_p, py_p_cur, "M3", prefer_horizontal=True))
                    handled_ports.add(pn)
                continue

            # Case C: General differential pair (VINP/VINN or VOUTP/VOUTN) -> STRICTLY MIRRORED (EXACT SAME Y!)
            ax_mean = sum(t.cx for t in pts_a) / len(pts_a) if pts_a else (sym_x - 1.0)
            bx_mean = sum(t.cx for t in pts_b) / len(pts_b) if pts_b else (sym_x + 1.0)
            left_n, right_n = (na, nb) if ax_mean <= bx_mean else (nb, na)
            px_l = pdk.snap(sym_x - half_span)
            px_r = pdk.snap(sym_x + half_span)
            py_sym = pdk.snap(max(vss_y + 2.8, min(vdd_y - 2.8, avg_y)))
            def _asym_m3_graze(y_chk: float) -> bool:
                hl = any(r.layer == "M3" and r.net == left_n and r.y0 - 0.26 <= y_chk <= r.y1 + 0.26 for r in cell.rects)
                hr = any(r.layer == "M3" and r.net == right_n and r.y0 - 0.26 <= y_chk <= r.y1 + 0.26 for r in cell.rects)
                return hl != hr
            # Keep BOTH sides strictly locked to identical py_sym; avoid collisions AND one-sided M3 bar grazing
            # (which creates asymmetric parallel MNA resistance shortcuts on only one branch!)
            if not (_port_box_free(px_l, py_sym) and _port_box_free(px_r, py_sym) and not _asym_m3_graze(py_sym)):
                for step_k in range(1, 20):
                    for sgn in (-1, 1):
                        cand_y = pdk.snap(py_sym + sgn * step_k * 0.65)
                        if (
                            (vss_y + 2.4) <= cand_y <= (vdd_y - 2.4)
                            and _port_box_free(px_l, cand_y)
                            and _port_box_free(px_r, cand_y)
                            and not _asym_m3_graze(cand_y)
                        ):
                            py_sym = cand_y
                            break
                    else:
                        continue
                    break
            for pn, px_p in ((left_n, px_l), (right_n, px_r)):
                pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_sym - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_sym + 0.40))
                placed_port_boxes.append(pbb)
                cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pn, role="pin")
                cell.add_pin(pn, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction=pdir_d)
                net_terminals[pn].append(TerminalPin(pn, px_p, py_sym, "M3", prefer_horizontal=True))
                handled_ports.add(pn)

    for p_idx, pname in enumerate(sig_ports):
        if pname in handled_ports:
            continue
        pts = net_terminals.get(pname, [])
        nc = topo.net_constraints.get(pname)
        role_p = nc.role if nc else "signal"
        avg_x = sum(t.cx for t in pts) / len(pts) if pts else px_mid
        avg_y = sum(t.cy for t in pts) / len(pts) if pts else 0.5 * (ob.y0 + ob.y1)
        if role_p == "clock":
            # Clock aggressor ALWAYS exits on symmetry centerline X = sym_axis_x cleanly centered between
            # core edge and AVSS/AVDD M3 rail (>=0.50um clear of BOTH -> zero rail short & equidistant from VINP/VINN!)
            px_p = pdk.snap(cand.symmetry_axis_x)
            use_bottom = avg_y <= 0.5 * (real_core_bb.y0 + real_core_bb.y1)
            if use_bottom:
                py_p = pdk.snap(0.5 * ((vss_y + 0.5 * w_rail_vss) + real_core_bb.y0))
            else:
                py_p = pdk.snap(0.5 * ((vdd_y - 0.5 * w_rail_vdd) + real_core_bb.y1))
            for s_off in (0.0, 1.40, -1.40, 2.80, -2.80):
                cx_t = pdk.snap(px_p + s_off)
                if _port_box_free(cx_t, py_p) and not any(
                    r.layer in ("M2", "M3") and r.net and r.net != pname
                    and r.x0 < cx_t + 0.65 and cx_t - 0.65 < r.x1
                    and r.y0 < py_p + 0.65 and py_p - 0.65 < r.y1
                    for r in cell.rects
                ):
                    px_p = cx_t
                    break
            pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_p - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_p + 0.40))
            placed_port_boxes.append(pbb)
            cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pname, role="pin")
            cell.add_pin(pname, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction="input")
            net_terminals[pname].append(TerminalPin(pname, px_p, py_p, "M3"))
            handled_ports.add(pname)
            continue
        elif role_p == "output":
            # Single-ended output exits on RIGHT edge adjacent to its driving gain/output stage (maximally away from left diff_in!)
            drv_ys = [
                pb_i.cy for pb_i in cand.placed_blocks
                if pb_i.block_type == "gain_stage" and pname in pb_i.nets
            ]
            target_out_y = (sum(drv_ys) / len(drv_ys)) if drv_ys else avg_y
            px_p = pdk.snap(ob.x1 - 2.00)
            py_p = pdk.snap(max(vss_y + 2.6, min(vdd_y - 2.6, target_out_y)))
        elif (role_p == "diff_in" and len(pts) != 1) or avg_x <= px_mid:
            px_p = pdk.snap(ob.x0 + 2.00)
            py_p = pdk.snap(max(vss_y + 2.6, min(vdd_y - 2.6, avg_y)))
        else:
            px_p = pdk.snap(ob.x1 - 2.00)
            py_p = pdk.snap(max(vss_y + 2.6, min(vdd_y - 2.6, avg_y)))
        for _ in range(12):
            if _port_box_free(px_p, py_p):
                break
            py_p = pdk.snap(py_p + 1.80)
            if py_p > vdd_y - 2.4:
                py_p = pdk.snap(vss_y + 2.6 + (p_idx % 5) * 1.50)
        pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_p - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_p + 0.40))
        placed_port_boxes.append(pbb)
        cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pname, role="pin")
        # Pure-gate bias/control ports (connecting ONLY to MOS G terminals) are ALWAYS electrical inputs!
        port_dev_terms = {
            tname for nd in norm_devs if not nd.is_dummy for tname, tnet in nd.terminals.items() if tnet == pname
        }
        if port_dev_terms == {"G"}:
            pdir = "input"
        else:
            pdir = "output" if role_p == "output" else ("input" if role_p in ("diff_in", "clock", "bias") else "inout")
        cell.add_pin(pname, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction=pdir)
        # If this non-paired single-pin port sits on the exact same M3 track as its sole M3 device exit
        # with an unobstructed straight horizontal corridor, connect directly on M3 (prevents self-bar deadlocks!)
        if (
            len(pts) == 1
            and pts[0].layer == "M3"
            and abs(pts[0].cy - py_p) <= 0.05
            and not any(
                r.layer == "M3" and r.net and r.net != pname
                and r.x0 < max(px_p, pts[0].cx) + 0.30 and min(px_p, pts[0].cx) < r.x1 + 0.30
                and r.y0 < py_p + 0.48 and py_p - 0.48 < r.y1
                for r in cell.rects
            )
        ):
            add_wire_h(cell, pdk, "M3", min(px_p, pts[0].cx) - 0.18, max(px_p, pts[0].cx) + 0.18, py_p, 0.36, net=pname, role="route")
            net_terminals[pname] = []
            local_connected_pins += 1
        else:
            net_terminals[pname].append(TerminalPin(pname, px_p, py_p, "M3"))

    # ------------------------------------------------------------------
    # GUARANTEED Supply Connectivity (EM-sized M2 Trunks + 2x2 >=4-Cut Power Vias!)
    # ------------------------------------------------------------------
    def _m2_trunk_clear(tx: float, y_lo: float, y_hi: float, net_ok: str, half_w: float = 0.45) -> bool:
        for dev in cell.devices:
            if dev.is_dummy:
                continue
            if dev.x0 - half_w < tx < dev.x1 + half_w and dev.y0 - 0.25 < y_hi and y_lo < dev.y1 + 0.25:
                return False
        for r in cell.rects:
            if r.layer == "M2" and r.net and r.net != net_ok:
                if r.x0 - 0.35 < tx + half_w and tx - half_w < r.x1 + 0.35 and r.y0 < y_hi and y_lo < r.y1:
                    return False
        for tnet_w, wx_w, wy_w in well_tap_attach:
            if tnet_w != net_ok and abs(tx - wx_w) < half_w + 0.90 and (y_lo - 0.90) <= wy_w <= (y_hi + 0.90):
                return False
        for snet_a, pts_a in supply_attach_pts.items():
            if snet_a != net_ok:
                for ax, ay, _ in pts_a:
                    if abs(tx - ax) < half_w + 0.90 and (y_lo - 0.90) <= ay <= (y_hi + 0.90):
                        return False
        return True

    def _place_dedup_rail_v2(rsn: str, tx: float, rail_y: float, rows_v2: int, cols_v2: int, role_v2: str, w_bridge: float = 0.90) -> None:
        """Drop a rail V2 array ONLY when >= 1.35um clear of every existing same-net V2 on this rail;
        otherwise bridge flush on M2 into the nearest existing V2 array (eliminates V2_1/V2_2 overlap DRC!)."""
        existing = placed_rail_v2_xs[rsn]
        near = min(existing, key=lambda ex: abs(ex - tx)) if existing else None
        if near is not None and abs(near - tx) < 1.35:
            if abs(near - tx) > 0.02:
                add_wire_h(cell, pdk, "M2", min(near, tx) - 0.35, max(near, tx) + 0.35, rail_y, max(w_bridge, 0.90), net=rsn, role=role_v2)
            return
        add_via_array(cell, pdk, "V2", tx, rail_y, rows=rows_v2, cols=cols_v2, net=rsn, role=role_v2)
        existing.append(tx)

    placed_m2_trunks: Dict[str, List[Tuple[float, float, float, float]]] = defaultdict(list)  # net -> (tx, y_lo, y_hi, hw)

    for rsn, rbb, y_sbus, sbus_lyr in supply_row_taps:
        rail_y = vdd_y if rsn == vdd_net else vss_y
        w_m2_use = w_m2_vdd if rsn == vdd_net else w_m2_vss
        w_m1_use = w_sbus_vdd if rsn == vdd_net else w_sbus_vss
        cuts_use = pwr_cuts_vdd if rsn == vdd_net else pwr_cuts_vss
        y_lo, y_hi = min(y_sbus, rail_y), max(y_sbus, rail_y)
        chosen_xs: List[float] = []
        for cand_x in (pdk.snap(rbb.x0 - 0.85), pdk.snap(rbb.x1 + 0.85)):
            if not _m2_trunk_clear(cand_x, y_lo, y_hi, rsn, half_w=0.5 * w_m2_use + 0.25):
                continue
            if sbus_lyr == "M2" or _rect_clear_of_other_nets(
                cand_x - 0.48, y_sbus - 0.48, cand_x + 0.48, y_sbus + 0.48, pad=0.05, skip_net=rsn
            ):
                chosen_xs.append(cand_x)
        connected_direct = False
        for tx in chosen_xs:
            # Reuse existing same-net trunk X if within 0.80um (prevents narrow parallel M2_2 notch!)
            for ex_tx, ex_y0, ex_y1, _ in placed_m2_trunks[rsn]:
                if abs(ex_tx - tx) < 0.80 and ex_y0 <= y_hi + 0.5 and y_lo <= ex_y1 + 0.5:
                    tx = ex_tx
                    break
            x_edge = rbb.x0 + 0.20 if tx < rbb.cx else rbb.x1 - 0.20
            hx0, hx1 = min(tx, x_edge), max(tx, x_edge)
            if sbus_lyr == "M2":
                if not any(
                    r.layer == "M2" and r.net and r.net != rsn
                    and r.x0 < hx1 + 0.35 and hx0 < r.x1 + 0.35
                    and r.y0 < y_sbus + 0.5 * w_m2_use + 0.35 and y_sbus - 0.5 * w_m2_use - 0.35 < r.y1
                    for r in cell.rects
                ):
                    add_wire_h(cell, pdk, "M2", hx0 - 0.15, hx1 + 0.15, y_sbus, max(w_m2_use, 0.90), net=rsn, role="power")
                    add_wire_v(cell, pdk, "M2", tx, y_lo - 0.45, y_hi + 0.45, w_m2_use, net=rsn, role="power")
                    _place_dedup_rail_v2(rsn, tx, rail_y, 3, 2, "power", w_bridge=w_m2_use)
                    placed_m2_trunks[rsn].append((tx, y_lo, y_hi, 0.5 * w_m2_use))
                    connected_direct = True
            elif _rect_clear_of_other_nets(hx0, y_sbus - 0.5 * w_m1_use, hx1, y_sbus + 0.5 * w_m1_use, pad=0.05, skip_net=rsn):
                add_wire_h(cell, pdk, "M1", hx0 - 0.15, hx1 + 0.15, y_sbus, w_m1_use, net=rsn, role="power")
                add_via_stack(cell, pdk, "M1", "M2", tx, y_sbus, net=rsn, role="power", min_cuts=cuts_use)
                add_wire_v(cell, pdk, "M2", tx, y_lo - 0.45, y_hi + 0.45, w_m2_use, net=rsn, role="power")
                _place_dedup_rail_v2(rsn, tx, rail_y, 3, 2, "power", w_bridge=w_m2_use)
                placed_m2_trunks[rsn].append((tx, y_lo, y_hi, 0.5 * w_m2_use))
                connected_direct = True
        if not connected_direct:
            # Dual-fed left + right attachment at outer ends of y_sbus (cuts worst-case M1/via IR drop in half!)
            supply_attach_pts[rsn].append((pdk.snap(rbb.x0 + 0.25), y_sbus, sbus_lyr))
            if rbb.width >= 6.0:
                supply_attach_pts[rsn].append((pdk.snap(rbb.x1 - 0.25), y_sbus, sbus_lyr))

    for tnet, tx, ty in well_tap_attach:
        rail_y = vdd_y if tnet == vdd_net else vss_y
        cuts_use = pwr_cuts_vdd if tnet == vdd_net else pwr_cuts_vss
        y_lo, y_hi = min(ty, rail_y), max(ty, rail_y)
        # Check if an existing same-net vertical M2 trunk runs right next to (tx, ty) -> bridge cleanly into it!
        near_tr = None
        for ex_tx, ex_y0, ex_y1, ex_hw in placed_m2_trunks[tnet]:
            if abs(ex_tx - tx) <= 1.20 and ex_y0 - 0.5 <= ty <= ex_y1 + 0.5:
                near_tr = (ex_tx, ex_y0, ex_y1, ex_hw)
                break
        if near_tr is not None:
            ex_tx = near_tr[0]
            add_via_stack(cell, pdk, "M1", "M2", tx, ty, net=tnet, role="guard", min_cuts=cuts_use)
            add_wire_h(cell, pdk, "M2", min(tx, ex_tx) - 0.45, max(tx, ex_tx) + 0.45, ty, 0.90, net=tnet, role="guard")
            continue
        if _m2_trunk_clear(tx, y_lo, y_hi, tnet):
            add_via_stack(cell, pdk, "M1", "M2", tx, ty, net=tnet, role="guard", min_cuts=cuts_use)
            add_wire_v(cell, pdk, "M2", tx, y_lo, y_hi, 0.56, net=tnet, role="guard")
            _place_dedup_rail_v2(tnet, tx, rail_y, 2, 2, "guard", w_bridge=0.90)
            placed_m2_trunks[tnet].append((tx, y_lo, y_hi, 0.28))
        else:
            supply_attach_pts[tnet].append((tx, ty, "M1"))

    for snet, pts in sorted(supply_attach_pts.items()):
        if not pts:
            continue
        rail_y = vdd_y if snet == vdd_net else vss_y
        cuts_use = pwr_cuts_vdd if snet == vdd_net else pwr_cuts_vss
        tp_list: List[TerminalPin] = []
        for sx, sy, slyr in pts:
            tp_list.append(TerminalPin(snet, sx, sy, slyr, min_cuts=cuts_use))
            rx_anc = pdk.snap(max(ob.x0 + 2.5, min(ob.x1 - 2.5, sx)))
            # Snap anchor to Engine 5 1.20um grid multiples around symmetry_axis_x AND keep >= 1.80um clear of every
            # direct power trunk V2 on rail_y (eliminates V2_1/V2_2 overlap after Engine 5 snaps terminal to grid!)
            g_pitch_est = 1.20
            sym_ax = cand.symmetry_axis_x
            best_rx = None
            best_dist = 1e9
            k_lo = int(math.ceil((ob.x0 + 2.4 - sym_ax) / g_pitch_est))
            k_hi = int(math.floor((ob.x1 - 2.4 - sym_ax) / g_pitch_est))
            for k_g in range(k_lo, k_hi + 1):
                cand_rx = pdk.snap(sym_ax + k_g * g_pitch_est)
                if all(abs(cand_rx - ex) >= 1.80 for ex in placed_rail_v2_xs[snet]):
                    d_c = abs(cand_rx - sx)
                    if d_c < best_dist:
                        best_dist = d_c
                        best_rx = cand_rx
            if best_rx is not None:
                rx_anc = best_rx
            placed_rail_v2_xs[snet].append(rx_anc)
            tp_list.append(TerminalPin(snet, rx_anc, rail_y, "M3", min_cuts=cuts_use))
        net_terminals[snet].extend(tp_list)

    # ------------------------------------------------------------------
    # Build Engine 5 Physics-Driven RoutingSpecs (Net-Class Aware J_route!)
    # ------------------------------------------------------------------
    width_ovr = net_width_overrides or {}
    routing_specs: List[RoutingSpec] = []
    # Track mirror-gate & tail nets for realistic analog net budgets across ANY circuit!
    gate_fanout: Dict[str, int] = defaultdict(int)
    tail_nets: Set[str] = set()
    for d_n in norm_devs:
        if d_n.is_dummy or d_n.kind not in ("nmos", "pmos"):
            continue
        gn = d_n.terminals.get("G", "")
        if gn and gn not in supply_set:
            gate_fanout[gn] += 1
    for fb in topo.blocks:
        if fb.block_type == "diff_pair":
            for dn in fb.devices:
                dn_o = ndev_map.get(dn)
                if dn_o and not dn_o.is_dummy:
                    sn = dn_o.terminals.get("S", "")
                    if sn and sn not in supply_set:
                        tail_nets.add(sn)

    # Level-1 Symmetric Centerline M4 Clock Spine:
    # When ALL terminals of a `clock` net sit on the symmetry axis `X = sym_x` (e.g. StrongARM TAIL_5, SWCH_4 & CLK pin),
    # route one laser-straight vertical M4 spine directly along X = sym_x so CLK NEVER detours asymmetrically over VINN/N_DN!
    sym_x_clk = pdk.snap(cand.symmetry_axis_x)
    m4_sp_clk = pdk.layer_spacing("M4") + 0.06
    m3_sp_clk = pdk.layer_spacing("M3") + 0.06
    m2_sp_clk = pdk.layer_spacing("M2") + 0.06
    for net_ck, tpins_ck in list(net_terminals.items()):
        nc_ck = topo.net_constraints.get(net_ck)
        if not (nc_ck and nc_ck.role == "clock" and len(tpins_ck) >= 2):
            continue
        if isinstance(plan, dict) and isinstance(plan.get("nets"), dict):
            pcfg_ck = plan["nets"].get(net_ck)
            if isinstance(pcfg_ck, dict) and pcfg_ck.get("allowed_layers") and "M4" not in {str(l).upper() for l in pcfg_ck["allowed_layers"]}:
                continue
        if not all(abs(tp.cx - sym_x_clk) <= 0.25 for tp in tpins_ck):
            continue
        y_lo_ck = min(tp.cy for tp in tpins_ck)
        y_hi_ck = max(tp.cy for tp in tpins_ck)
        m4_clear_ck = not any(
            r.layer == "M4" and r.net and r.net != net_ck
            and r.x0 < sym_x_clk + 0.48 + m4_sp_clk and (sym_x_clk - 0.48 - m4_sp_clk) < r.x1
            and r.y0 < y_hi_ck + 0.48 + m4_sp_clk and (y_lo_ck - 0.48 - m4_sp_clk) < r.y1
            for r in cell.rects
        )
        taps_clear_ck = m4_clear_ck
        if taps_clear_ck:
            for tp in tpins_ck:
                hx_c = 0.46 if tp.prefer_horizontal else 0.24
                hy_c = 0.24 if tp.prefer_horizontal else 0.46
                if tp.layer == "M1":
                    for lyr_c, sp_c in (("M2", m2_sp_clk), ("M3", m3_sp_clk)):
                        if any(
                            r.layer == lyr_c and r.net and r.net != net_ck
                            and r.x0 < sym_x_clk + hx_c + sp_c and (sym_x_clk - hx_c - sp_c) < r.x1
                            and r.y0 < tp.cy + hy_c + sp_c and (tp.cy - hy_c - sp_c) < r.y1
                            for r in cell.rects
                        ):
                            taps_clear_ck = False
                            break
                elif tp.layer == "M2":
                    if any(
                        r.layer == "M3" and r.net and r.net != net_ck
                        and r.x0 < sym_x_clk + hx_c + m3_sp_clk and (sym_x_clk - hx_c - m3_sp_clk) < r.x1
                        and r.y0 < tp.cy + hy_c + m3_sp_clk and (tp.cy - hy_c - m3_sp_clk) < r.y1
                        for r in cell.rects
                    ):
                        taps_clear_ck = False
                if not taps_clear_ck:
                    break
        if taps_clear_ck:
            for tp in tpins_ck:
                if tp.layer != "M4":
                    add_via_stack(cell, pdk, tp.layer, "M4", sym_x_clk, tp.cy, net=net_ck, role="signal_critical", min_cuts=2, prefer_horizontal=tp.prefer_horizontal)
                if abs(tp.cx - sym_x_clk) > 0.02:
                    add_wire_h(cell, pdk, tp.layer, min(tp.cx, sym_x_clk) - 0.16, max(tp.cx, sym_x_clk) + 0.16, tp.cy, 0.34, net=net_ck, role="route")
            add_wire_v(cell, pdk, "M4", sym_x_clk, y_lo_ck - 0.22, y_hi_ck + 0.22, 0.44, net=net_ck, role="route")
            local_connected_pins += len(tpins_ck) - 1
            net_terminals[net_ck] = []

    budgeted_nets = {nb.net for nb in cell.net_budgets}
    for net, tpins in sorted(net_terminals.items()):
        if len(tpins) < 2:
            continue
        nc = topo.net_constraints.get(net)
        role_cls = nc.role if nc else ("power" if net in topo.power_nets else ("ground" if net in topo.ground_nets else "signal"))
        is_pwr = role_cls in ("power", "ground")
        is_low_r_analog = (role_cls in ("output", "high_current", "high_z", "bias", "diff_in", "diff_out")) or (net in tail_nets)
        default_w = (
            (w_route_pwr_vdd if net == vdd_net else w_route_pwr_vss) if is_pwr
            else (0.42 if role_cls == "regen" else (0.58 if is_low_r_analog else 0.44))
        )
        w = max(width_ovr.get(net, default_w), pdk.min_width("M2"))
        if is_pwr:
            w = min(w, 0.90)  # Keep PathFinder-routed power tracks <= 0.90um so 1.20um grid has >= 0.30um spacing!
        allowed = ["M2", "M3", "M4"]
        # Honor frozen plan.json per-net allowed_layers so Engine 5 NEVER routes onto a forbidden layer!
        if isinstance(plan, dict) and isinstance(plan.get("nets"), dict):
            pnet_cfg = plan["nets"].get(net)
            if isinstance(pnet_cfg, dict) and pnet_cfg.get("allowed_layers"):
                p_all = {str(l).upper() for l in pnet_cfg["allowed_layers"]}
                filt_l = [l for l in ["M2", "M3", "M4", "M5"] if l in p_all]
                if filt_l:
                    allowed = filt_l
        # Use 4 cuts on M2->M3/M3->M4 for critical/bias/tail/output nets (low R_via!), while keeping regen/device lifts compact at 2 cuts!
        m_cuts = (
            (pwr_cuts_vdd if net == vdd_net else pwr_cuts_vss) if is_pwr
            else (2 if role_cls == "regen" else (4 if is_low_r_analog else 2))
        )
        if net_min_cuts_overrides and net in net_min_cuts_overrides:
            m_cuts = max(m_cuts, int(net_min_cuts_overrides[net]))
        routing_specs.append(
            RoutingSpec(
                net=net,
                terminals=tpins,
                width_um=w,
                priority=nc.hpwl_weight if nc else (2.5 if is_pwr else 1.0),
                net_class=role_cls,
                allowed_layers=allowed,
                shield_net=nc.shield_net if (nc and nc.shield_requested) else None,
                diff_partner=nc.diff_partner if nc else None,
                min_cuts=m_cuts,
                role="power" if is_pwr else "route",
            )
        )
        if net not in budgeted_nets:
            dev_touch_cnt = sum(1 for d in norm_devs if not d.is_dummy and net in d.terminals.values())
            is_cap_comp = (
                any(d.kind == "mim_cap" and net in d.terminals.values() for d in norm_devs)
                and net not in sig_ports
                and dev_touch_cnt <= 5
                and gate_fanout.get(net, 0) == 0
            )
            if role_cls == "diff_in":
                max_r_d = 50.0 if net in sig_ports else 85.0
                max_c_d = 45.0 if net in sig_ports else 55.0
                cell.net_budgets.append(CriticalNetBudget(net=net, role="DIFF", max_c_total_fF=max_c_d, max_r_ohm=max_r_d, i_rms_mA=0.05))
                budgeted_nets.add(net)
            elif role_cls == "regen":
                cell.net_budgets.append(CriticalNetBudget(net=net, role="REGEN", max_c_total_fF=45.0, max_r_ohm=75.0, i_rms_mA=0.10))
                budgeted_nets.add(net)
            elif is_cap_comp:
                cell.net_budgets.append(CriticalNetBudget(net=net, role="HIGH_Z", max_c_total_fF=60.0, max_r_ohm=60.0, i_rms_mA=0.05))
                budgeted_nets.add(net)
            elif role_cls in ("high_z", "diff_out"):
                cell.net_budgets.append(CriticalNetBudget(net=net, role="HIGH_Z", max_c_total_fF=55.0, max_r_ohm=90.0, i_rms_mA=0.05))
                budgeted_nets.add(net)
            elif role_cls == "bias" or (gate_fanout.get(net, 0) >= 2 and net in sig_ports):
                cell.net_budgets.append(CriticalNetBudget(net=net, role="BIAS", max_c_total_fF=50.0, max_r_ohm=45.0, i_rms_mA=0.05))
                budgeted_nets.add(net)
            elif gate_fanout.get(net, 0) >= 2:
                cell.net_budgets.append(CriticalNetBudget(net=net, role="BIAS", max_c_total_fF=55.0, max_r_ohm=90.0, i_rms_mA=0.05))
                budgeted_nets.add(net)
            elif net in tail_nets:
                cell.net_budgets.append(CriticalNetBudget(net=net, role="TAIL", max_c_total_fF=50.0, max_r_ohm=60.0, i_rms_mA=0.10))
                budgeted_nets.add(net)
            elif role_cls == "output":
                cell.net_budgets.append(CriticalNetBudget(net=net, role="OUTPUT", max_c_total_fF=100.0, max_r_ohm=80.0, i_rms_mA=float(b_cur.get(net, nc.estimated_current_mA if nc else 0.10))))
                budgeted_nets.add(net)

    # Register CriticalNetBudgets even for Level-1-completed differential/output ports (so plan/intent budgets stay 100% locked!)
    for net in sorted(set(net_terminals.keys()) | set(handled_ports)):
        if net in budgeted_nets or net in supply_set:
            continue
        nc = topo.net_constraints.get(net)
        role_cls = nc.role if nc else "signal"
        if role_cls == "diff_in":
            cell.net_budgets.append(CriticalNetBudget(net=net, role="DIFF", max_c_total_fF=45.0, max_r_ohm=50.0, i_rms_mA=0.05))
            budgeted_nets.add(net)
        elif role_cls == "output":
            cell.net_budgets.append(CriticalNetBudget(net=net, role="OUTPUT", max_c_total_fF=100.0, max_r_ohm=80.0, i_rms_mA=float(b_cur.get(net, nc.estimated_current_mA if nc else 0.10))))
            budgeted_nets.add(net)
        elif role_cls == "bias" or (net in sig_ports and any(nd.terminals.get("G") == net for nd in ndev_map.values() if not nd.is_dummy)):
            cell.net_budgets.append(CriticalNetBudget(net=net, role="BIAS", max_c_total_fF=50.0, max_r_ohm=60.0, i_rms_mA=0.05))
            budgeted_nets.add(net)

    # Apply explicit user plan.json & intent.json net budgets (tightening defaults, NEVER relaxing!)
    plan_net_budgets: Dict[str, Dict[str, Any]] = {}
    if isinstance(plan, dict) and isinstance(plan.get("nets"), dict):
        for pnet, pncfg in plan["nets"].items():
            if isinstance(pncfg, dict) and (pncfg.get("max_c_total_fF") is not None or pncfg.get("max_r_ohm") is not None):
                plan_net_budgets[pnet] = pncfg
    for src_bmap in (plan_net_budgets, (intent.get("budgets") if isinstance(intent, dict) and isinstance(intent.get("budgets"), dict) else {})):
        b_idx = {nb.net: nb for nb in cell.net_budgets}
        for inet, icfg in src_bmap.items():
            if not isinstance(icfg, dict):
                continue
            imax_c = float(icfg["max_c_total_fF"]) if icfg.get("max_c_total_fF") is not None else None
            imax_r = float(icfg["max_r_ohm"]) if icfg.get("max_r_ohm") is not None else None
            i_cur_i = float(icfg.get("i_rms_mA", b_cur.get(inet, 0.05)))
            if inet in b_idx:
                nb_ex = b_idx[inet]
                if imax_c is not None:
                    nb_ex.max_c_total_fF = min(nb_ex.max_c_total_fF, imax_c) if nb_ex.max_c_total_fF is not None else imax_c
                if imax_r is not None:
                    nb_ex.max_r_ohm = min(nb_ex.max_r_ohm, imax_r) if nb_ex.max_r_ohm is not None else imax_r
            else:
                cell.net_budgets.append(
                    CriticalNetBudget(
                        net=inet,
                        role=str(icfg.get("role", icfg.get("class", "CRITICAL"))).upper(),
                        max_c_total_fF=imax_c,
                        max_r_ohm=imax_r,
                        i_rms_mA=i_cur_i,
                    )
                )
                budgeted_nets.add(inet)

    # Register EVERY topologically symmetric differential pair (plus any user-declared intent diff_pairs)
    # into cell.diff_pairs — decoupled from require_mirror_symmetry so electrical L/C/R/via matching is
    # ALWAYS checked even on non-mirrored or 2D-parallel routes!
    # Exclude only topologically non-isomorphic single-ended feedback/sensing nodes (e.g. LDO external VREF pin
    # vs internal 16-resistor divider tap N_FB, or Bandgap BJT emitter vs PTAT resistor bank) whose schematic
    # fanout graphs cannot physically have equal via counts/lengths.
    from collections import Counter as _Counter
    explicit_intent_dps: Set[Tuple[str, str]] = set()
    if isinstance(intent, dict):
        for dp_item in (intent.get("diff_pairs") or []):
            if isinstance(dp_item, (list, tuple)) and len(dp_item) == 2:
                explicit_intent_dps.add((str(dp_item[0]), str(dp_item[1])))
                explicit_intent_dps.add((str(dp_item[1]), str(dp_item[0])))
            elif isinstance(dp_item, dict) and dp_item.get("net_p") and dp_item.get("net_n"):
                explicit_intent_dps.add((str(dp_item["net_p"]), str(dp_item["net_n"])))
                explicit_intent_dps.add((str(dp_item["net_n"]), str(dp_item["net_p"])))

    def _net_topo_sig(net_name: str) -> Tuple[bool, Tuple[Tuple[str, str, int], ...]]:
        c_end = _Counter(
            (nd.kind, tname)
            for nd in ndev_map.values()
            if not nd.is_dummy
            for tname, tnet in nd.terminals.items()
            if tnet == net_name
        )
        return (net_name in sig_ports, tuple(sorted((k, t, cnt) for (k, t), cnt in c_end.items())))

    asymmetric_sense_pairs: List[Tuple[str, str]] = []
    for na, nb in topo.diff_net_pairs:
        sig_a = _net_topo_sig(na)
        sig_b = _net_topo_sig(nb)
        if sig_a != sig_b and (na, nb) not in explicit_intent_dps:
            asymmetric_sense_pairs.append((na, nb))
            continue
        pts_a = net_terminals.get(na, [])
        pts_b = net_terminals.get(nb, [])
        is_direct_quad = ((na, nb) in direct_quad_exits or (nb, na) in direct_quad_exits) and (na in handled_ports and nb in handled_ports)
        geom_mirrored = False
        if len(pts_a) == len(pts_b) and len(pts_a) >= 2 and ((na in sig_ports) == (nb in sig_ports)):
            used_mb: Set[int] = set()
            all_pair_ok = True
            for tpa in pts_a:
                mx_t = 2.0 * cand.symmetry_axis_x - tpa.cx
                best_j = min(
                    (j for j in range(len(pts_b)) if j not in used_mb),
                    key=lambda j: math.hypot(pts_b[j].cx - mx_t, pts_b[j].cy - tpa.cy),
                )
                if math.hypot(pts_b[best_j].cx - mx_t, pts_b[best_j].cy - tpa.cy) > 1.80:
                    all_pair_ok = False
                    break
                used_mb.add(best_j)
            geom_mirrored = all_pair_ok
        is_parallel_quad = (na, nb) in parallel_quad_pairs
        is_sym_pair = is_direct_quad or geom_mirrored
        # Top-level differential ports & explicit user-intent pairs enforce full strict zero-via/mirror lock;
        # ALL topologically isomorphic internal differential pairs (e.g. FDIFF N_M1/N_M2, StrongARM N_DN/N_DP)
        # are UNCONDITIONALLY registered into cell.diff_pairs with independent MNA resistance limit <= 10.0%!
        is_strict_dp = (na in sig_ports) or (nb in sig_ports) or ((na, nb) in explicit_intent_dps)
        cell.diff_pairs.append(
            DifferentialPairSpec(
                name=f"DIFF_{na}_{nb}",
                net_p=na,
                net_n=nb,
                max_length_mismatch_pct=5.0 if is_strict_dp else 8.0,
                max_cap_mismatch_pct=6.0 if is_strict_dp else 8.0,
                max_res_mismatch_pct=6.0 if is_strict_dp else 8.0,
                max_mna_res_mismatch_pct=10.0,
                require_equal_vias=is_strict_dp,
                symmetry_axis_x=cand.symmetry_axis_x,
                require_mirror_symmetry=bool(is_strict_dp and is_sym_pair and not is_parallel_quad),
            )
        )

    extra_stats = {
        "total_device_pins": total_device_pins,
        "level1_local_connected_pins": local_connected_pins,
        "level1_local_share_pct": round(100.0 * local_connected_pins / max(total_device_pins, 1), 1),
        "logical_match_moments": logical_match_moments,
        "asymmetric_diff_sense_pairs": asymmetric_sense_pairs,
        "implant_merge": implant_merge_info,
    }
    return cell, routing_specs, extra_stats


def _compute_real_cell_compactness(cell: LayoutCell) -> Dict[str, float]:
    """Compute TRUE final-cell bbox area, active area, device footprint, device-only void & guard overhead."""
    bb = cell.bbox()
    if bb.area <= 1e-6:
        return {
            "outer_width_um": 0.0, "outer_height_um": 0.0, "outer_area_um2": 0.0,
            "aspect_ratio": 1.0, "active_area_ratio_pct": 0.0,
            "device_footprint_ratio_pct": 0.0, "device_only_void_pct": 100.0,
            "guard_ring_overhead_pct": 0.0,
        }
    dev_boxes = [BBox(d.x0, d.y0, d.x1, d.y1) for d in cell.devices]
    act_area = sum(r.area for r in cell.rects if r.layer in ("DIFF", "POLY", "MIM", "TAP"))
    gr_area = sum(r.area for r in cell.rects if r.role == "guard" and r.layer == "M1")
    dev_fp_area = sum(b.area for b in dev_boxes) + gr_area

    # Purpose-classified blank-space grid: separate device/guard vs legitimate routing/isolation vs unexplained empty void!
    grid_n = 28
    dx, dy = bb.width / grid_n, bb.height / grid_n
    occ_dev = [[False] * grid_n for _ in range(grid_n)]
    occ_any = [[False] * grid_n for _ in range(grid_n)]
    solid_boxes = list(dev_boxes) + [
        BBox(r.x0, r.y0, r.x1, r.y1) for r in cell.rects if r.role in ("guard", "power") and r.layer in ("M1", "M3")
    ]
    route_iso_boxes = [
        BBox(r.x0 - 0.30, r.y0 - 0.30, r.x1 + 0.30, r.y1 + 0.30)
        for r in cell.rects
        if r.layer in ("M1", "M2", "M3", "M4", "NW", "DNW", "TAP") and r.role in ("route", "shield", "guard", "power", "mim")
    ]
    for sb in solid_boxes:
        i0 = max(0, int((sb.x0 - bb.x0) / max(dx, 1e-9)))
        i1 = min(grid_n - 1, int((sb.x1 - bb.x0) / max(dx, 1e-9)))
        j0 = max(0, int((sb.y0 - bb.y0) / max(dy, 1e-9)))
        j1 = min(grid_n - 1, int((sb.y1 - bb.y0) / max(dy, 1e-9)))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                occ_dev[j][i] = True
                occ_any[j][i] = True
    for rb in route_iso_boxes:
        i0 = max(0, int((rb.x0 - bb.x0) / max(dx, 1e-9)))
        i1 = min(grid_n - 1, int((rb.x1 - bb.x0) / max(dx, 1e-9)))
        j0 = max(0, int((rb.y0 - bb.y0) / max(dy, 1e-9)))
        j1 = min(grid_n - 1, int((rb.y1 - bb.y0) / max(dy, 1e-9)))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                occ_any[j][i] = True
    heights = [0] * grid_n
    max_empty = 0
    for j in range(grid_n):
        for i in range(grid_n):
            heights[i] = 0 if occ_dev[j][i] else (heights[i] + 1)
        stack: List[int] = []
        for i in range(grid_n + 1):
            cur_h = heights[i] if i < grid_n else 0
            while stack and heights[stack[-1]] > cur_h:
                h = heights[stack.pop()]
                w = i if not stack else i - stack[-1] - 1
                max_empty = max(max_empty, h * w)
            stack.append(i)

    tot_cells = float(grid_n * grid_n)
    n_dev_cells = sum(1 for j in range(grid_n) for i in range(grid_n) if occ_dev[j][i])
    n_rt_iso_cells = sum(1 for j in range(grid_n) for i in range(grid_n) if (not occ_dev[j][i]) and occ_any[j][i])
    n_unexp_cells = int(tot_cells) - n_dev_cells - n_rt_iso_cells

    return {
        "outer_width_um": round(bb.width, 2),
        "outer_height_um": round(bb.height, 2),
        "outer_area_um2": round(bb.area, 1),
        "aspect_ratio": round(bb.width / max(bb.height, 1e-6), 3),
        "active_area_ratio_pct": round(min(100.0, 100.0 * act_area / bb.area), 2),
        "device_footprint_ratio_pct": round(min(100.0, 100.0 * dev_fp_area / bb.area), 2),
        "device_only_void_pct": round(100.0 * max_empty / tot_cells, 2),
        "routing_and_isolation_channel_pct": round(100.0 * n_rt_iso_cells / tot_cells, 2),
        "unexplained_empty_space_pct": round(100.0 * n_unexp_cells / tot_cells, 2),
        "guard_ring_overhead_pct": round(min(100.0, 100.0 * gr_area / bb.area), 2),
    }


def extract_final_per_net_metrics(
    cell: LayoutCell,
    pdk: PDKProfile,
) -> Dict[str, Any]:
    """Unified final-geometry per-net metric extractor covering ALL metal/via shapes
    (Level-1 local direct straps, PathFinder routes, shields, device taps, and post-route fill).

    Uses the exact same `_estimate_net_rc` model as Gate 4/5 so candidate selection,
    routing feedback diagnosis, and final verification share ONE consistent metric scope!
    """
    from ..verifier import _estimate_net_rc

    metal_layers = {"LI1", "M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9"}
    all_nets = sorted({r.net for r in cell.rects if r.net and r.layer in metal_layers} | {p.name for p in cell.pins})
    per_net: Dict[str, Dict[str, Any]] = {}
    tot_len = 0.0
    tot_c = 0.0
    tot_r = 0.0
    tot_vias = 0
    len_by_layer: Dict[str, float] = defaultdict(float)

    for net in all_nets:
        erc = _estimate_net_rc(cell, pdk, net)
        net_rects = erc.get("rects", [])
        n_by_lyr: Dict[str, float] = defaultdict(float)
        for r in net_rects:
            n_by_lyr[r.layer] += r.max_dim
            len_by_layer[r.layer] += r.max_dim
        m4p_len = sum(v for ly, v in n_by_lyr.items() if ly in ("M4", "M5", "M6", "M7", "M8", "M9"))
        n_len = float(erc.get("length_um", 0.0))
        n_c = float(erc.get("c_total_fF", 0.0))
        n_r = float(erc.get("r_ohm", 0.0))
        n_v = int(erc.get("via_cuts", 0))
        per_net[net] = {
            "length_um": round(n_len, 3),
            "length_by_layer_um": {k: round(v, 3) for k, v in sorted(n_by_lyr.items())},
            "m4_plus_length_um": round(m4p_len, 3),
            "r_ohm": round(n_r, 3),
            "c_total_fF": round(n_c, 3),
            "via_cuts": n_v,
            "rect_count": len(net_rects),
        }
        tot_len += n_len
        tot_c += n_c
        tot_r += n_r
        tot_vias += n_v

    # Complete-geometry differential pair metrics matching Gate 4 exactly!
    final_diff_pairs: Dict[str, Dict[str, Any]] = {}
    for dp in cell.diff_pairs:
        ep = per_net.get(dp.net_p, {})
        en = per_net.get(dp.net_n, {})
        lp, ln = float(ep.get("length_um", 0.0)), float(en.get("length_um", 0.0))
        cp, cn = float(ep.get("c_total_fF", 0.0)), float(en.get("c_total_fF", 0.0))
        rp, rn = float(ep.get("r_ohm", 0.0)), float(en.get("r_ohm", 0.0))
        vp, vn = int(ep.get("via_cuts", 0)), int(en.get("via_cuts", 0))
        dl = 100.0 * abs(lp - ln) / max(lp, ln, 1e-6) if max(lp, ln) > 0 else 0.0
        dc = 100.0 * abs(cp - cn) / max(cp, cn, 1e-6) if max(cp, cn) > 0 else 0.0
        dr = 100.0 * abs(rp - rn) / max(rp, rn, 1e-6) if max(rp, rn) > 0 else 0.0
        final_diff_pairs[f"{dp.net_p}/{dp.net_n}"] = {
            "len_p_um": round(lp, 3),
            "len_n_um": round(ln, 3),
            "length_mismatch_pct": round(dl, 2),
            "c_p_fF": round(cp, 3),
            "c_n_fF": round(cn, 3),
            "cap_mismatch_pct": round(dc, 2),
            "r_p_ohm": round(rp, 3),
            "r_n_ohm": round(rn, 3),
            "res_mismatch_pct": round(dr, 2),
            "via_cuts_p": vp,
            "via_cuts_n": vn,
            "via_mismatch": abs(vp - vn),
        }

    m1_m3_len = sum(len_by_layer.get(ly, 0.0) for ly in ("LI1", "M1", "M2", "M3"))
    return {
        "per_net": per_net,
        "total_length_um": round(tot_len, 3),
        "total_c_fF": round(tot_c, 3),
        "total_r_ohm": round(tot_r, 3),
        "total_via_cuts": tot_vias,
        "length_by_layer_um": {k: round(v, 3) for k, v in sorted(len_by_layer.items())},
        "m1_to_m3_share_pct": round(100.0 * m1_m3_len / max(tot_len, 1e-6), 2) if tot_len > 0 else 100.0,
        "final_diff_pair_metrics": final_diff_pairs,
    }


def _build_constraint_tier_records(
    topo: TopologyAnalysis,
    intent: Optional[Dict[str, Any]] = None,
    plan: Optional[Dict[str, Any]] = None,
) -> List[Dict[str, Any]]:
    """Build explicit L0-L3 constraint tier records separating source, applicability, and severity."""
    recs: List[ConstraintTierRecord] = [
        ConstraintTierRecord("pdk_drc_rules", "L0_HARD", "pdk_rule", "APPLICABLE", "HARD", "Min width/spacing/via enclosure/grid"),
        ConstraintTierRecord("cdl_ir_gds_equivalence", "L0_HARD", "electrical_equivalence", "APPLICABLE", "HARD", "Ports, active topology/models/W_eff, explicit CDL dummies"),
        ConstraintTierRecord("em_ir_reliability", "L0_HARD", "pdk_rule", "APPLICABLE", "HARD", "Local segment/via EM & IR checks"),
        ConstraintTierRecord("bulk_well_latchup_taps", "L0_HARD", "pdk_rule", "APPLICABLE", "HARD", "Substrate/N-Well tap distance & continuous guard rings"),
    ]
    if plan:
        recs.append(ConstraintTierRecord("frozen_plan_matching_and_layers", "L0_HARD", "user_frozen_spec", "APPLICABLE", "HARD", f"Frozen plan.json match_groups={len(plan.get('match_groups') or [])}, nets={len(plan.get('nets') or {})}"))
    if intent:
        recs.append(ConstraintTierRecord("frozen_intent_budgets_and_limits", "L1_PERFORMANCE", "user_intent", "APPLICABLE", "REQUIRED", f"Frozen intent.json budgets={len(intent.get('budgets') or {})}, diff_pairs={len(intent.get('diff_pairs') or [])}"))
    recs.append(ConstraintTierRecord("diff_pair_parasitic_symmetry", "L1_PERFORMANCE", "circuit_analysis", "APPLICABLE" if topo.diff_net_pairs else "NOT_APPLICABLE", "REQUIRED", f"Auto-detected isomorphic diff pairs={len(topo.diff_net_pairs)}"))
    recs.append(ConstraintTierRecord("2d_matching_and_sd_sharing", "L2_SOFT_TRADEOFF", "design_strategy", "APPLICABLE", "SOFT", "2D common-centroid vs 1D abutment & S/D sharing tradeoff when unfrozen"))
    recs.append(ConstraintTierRecord("aspect_ratio_and_void_compactness", "L2_SOFT_TRADEOFF", "design_strategy", "APPLICABLE", "SOFT", "Area compactness & aspect ratio (never overrides electrical performance)"))
    recs.append(ConstraintTierRecord("floorplan_family_search_hints", "L3_HEURISTIC", "agent_heuristic", "APPLICABLE", "ADVISORY", "Multi-family SA seed & candidate exploration hints"))
    return [asdict(r) for r in recs]


def _diagnose_routing_feedback(
    cell: LayoutCell,
    topo: TopologyAnalysis,
    rrep: RoutingReport,
    pdk: Optional[PDKProfile] = None,
    final_geom_metrics: Optional[Dict[str, Any]] = None,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Inspect real post-routing electrical bottlenecks using unified final-cell geometry metrics."""
    net_mult: Dict[str, float] = {}
    pair_boost: Dict[Tuple[str, str], float] = {}
    issues: List[str] = []

    expected_crit_nets = sorted(
        net for net, nc in topo.net_constraints.items()
        if nc.role in ("regen", "high_z", "diff_in", "diff_out")
    )
    router_covered_crit: List[str] = []
    router_uncovered_crit: List[str] = []
    missing_geom_crit: List[str] = []
    per_net_final_crit: Dict[str, Dict[str, Any]] = {}

    crit_m4_um = 0.0
    crit_tot_um = 0.0
    crit_c_fF = 0.0
    fgm = final_geom_metrics if final_geom_metrics is not None else (extract_final_per_net_metrics(cell, pdk) if pdk is not None else None)
    fgm_per_net = fgm["per_net"] if fgm else {}

    for net in expected_crit_nets:
        nc = topo.net_constraints[net]
        in_rrep = net in rrep.per_net
        if in_rrep:
            router_covered_crit.append(net)
        else:
            router_uncovered_crit.append(net)
        # ALWAYS read from unified final complete cell geometry when PDK is available so locally routed
        # nets (e.g. VINP/VINN), device straps, shields, and PathFinder routes use ONE identical metric scope!
        if net in fgm_per_net:
            finfo = fgm_per_net[net]
            tlen = float(finfo["length_um"])
            m4_l = float(finfo["m4_plus_length_um"])
            est_c = float(finfo["c_total_fF"])
            src_tag = "final_cell_geometry" if not in_rrep else "unified_final_geometry"
        elif in_rrep:
            info = rrep.per_net[net]
            tlen = float(info.get("total_length_um", 0.0))
            m4_l = float(info.get("length_by_layer_um", {}).get("M4", 0.0))
            est_c = float(info.get("est_c_fF", 0.0))
            src_tag = "router_per_net"
        else:
            tlen, m4_l, est_c = 0.0, 0.0, 0.0
            src_tag = "missing_no_geometry"
        if tlen <= 1e-6 and est_c <= 1e-6:
            missing_geom_crit.append(net)
        per_net_final_crit[net] = {
            "source": src_tag,
            "total_length_um": round(tlen, 3),
            "m4_length_um": round(m4_l, 3),
            "est_c_fF": round(est_c, 3),
        }
        crit_tot_um += tlen
        crit_m4_um += m4_l
        crit_c_fF += est_c
        if nc.role == "regen" and (tlen > 36.0 or (tlen > 6.0 and m4_l / max(tlen, 1e-6) > 0.35)):
            net_mult[net] = 2.6
            issues.append(f"regen_net:{net}(L={tlen:.1f}um,M4={m4_l:.1f}um)")
        elif nc.role == "high_z" and (tlen > 55.0 or (tlen > 10.0 and m4_l / max(tlen, 1e-6) > 0.45)):
            net_mult[net] = 2.2
            issues.append(f"high_z_net:{net}(L={tlen:.1f}um,M4={m4_l:.1f}um)")

    # Check actual aggressor-victim geometric proximity (parallel/adjacent metal separation!)
    av_violations = 0
    av_min_gap = 99.0
    by_net_rects: Dict[str, List[BBox]] = defaultdict(list)
    for r in cell.rects:
        if r.net and r.layer in ("M1", "M2", "M3", "M4"):
            by_net_rects[r.net].append(r.bbox)
    for av in topo.aggressor_victim_pairs:
        ra = by_net_rects.get(av.aggressor_net, [])
        rv = by_net_rects.get(av.victim_net, [])
        if not ra or not rv:
            continue
        mgap = min(a.gap_to(b) for a in ra for b in rv)
        av_min_gap = min(av_min_gap, mgap)
        if mgap < av.min_sep_um * 0.55:
            av_violations += 1
            net_mult[av.victim_net] = max(net_mult.get(av.victim_net, 1.0), 1.8)
            issues.append(f"av_close:{av.aggressor_net}<->{av.victim_net}({mgap:.2f}um)")

    # Boost affinity edges touching bottleneck nets
    if net_mult:
        for aff in topo.block_affinities:
            if any(n in net_mult for n in aff.shared_nets):
                pair_boost[(aff.block_a, aff.block_b)] = 2.2

    cov_status = (
        "NOT_APPLICABLE"
        if not expected_crit_nets
        else ("INCOMPLETE" if missing_geom_crit else ("COMPLETE_WITH_GEOM_FALLBACK" if router_uncovered_crit else "COMPLETE"))
    )
    diag = {
        "crit_tot_length_um": round(crit_tot_um, 2),
        "crit_m4_length_um": round(crit_m4_um, 2),
        "crit_m4_share_pct": round(100.0 * crit_m4_um / max(crit_tot_um, 1e-6), 1) if crit_tot_um > 0 else 0.0,
        "crit_wire_c_fF": round(crit_c_fF, 2),
        "expected_critical_nets": expected_crit_nets,
        "router_covered_critical_nets": router_covered_crit,
        "router_uncovered_critical_nets": router_uncovered_crit,
        "missing_critical_nets": missing_geom_crit,
        "critical_net_coverage_status": cov_status,
        "critical_per_net": per_net_final_crit,
        "av_min_gap_um": round(av_min_gap if av_min_gap < 90.0 else 20.0, 2),
        "av_close_pairs": av_violations,
        "bottlenecks": issues,
    }
    feedback = {"net_weight_multipliers": net_mult, "block_pair_boost": pair_boost} if (net_mult or pair_boost) else {}
    return diag, feedback


def _compute_coupling_proximity_proxies(cell: LayoutCell, topo: TopologyAnalysis) -> Dict[str, Any]:
    """Compute pure-geometry aggressor-victim proximity & differential coupling imbalance proxies (M1-M6)."""
    by_net_metal: Dict[str, List[Tuple[str, BBox]]] = defaultdict(list)
    lyr_idx = {"LI1": 0, "M1": 1, "M2": 2, "M3": 3, "M4": 4, "M5": 5, "M6": 6}
    for r in cell.rects:
        if r.net and r.layer in lyr_idx:
            by_net_metal[r.net].append((r.layer, r.bbox))

    def _pair_proxy(net_a: str, net_b: str) -> Tuple[float, float]:
        ra = by_net_metal.get(net_a, [])
        rb = by_net_metal.get(net_b, [])
        if not ra or not rb:
            return 99.0, 0.0
        min_gap = 99.0
        proxy = 0.0
        for la, ba in ra:
            ia = lyr_idx[la]
            for lb, bb in rb:
                ib = lyr_idx[lb]
                gap = ba.gap_to(bb)
                if gap < min_gap:
                    min_gap = gap
                if ia == ib:
                    # Same-layer lateral parallel run within 2.0um
                    if gap < 2.0:
                        ov_x = max(0.0, min(ba.x1, bb.x1) - max(ba.x0, bb.x0))
                        ov_y = max(0.0, min(ba.y1, bb.y1) - max(ba.y0, bb.y0))
                        run = max(ov_x, ov_y)
                        if run > 1e-4:
                            proxy += run / (gap + 0.25)
                elif abs(ia - ib) == 1:
                    # Adjacent-layer vertical overlap (parallel-plate coupling!)
                    ov_a = ba.overlap_area(bb)
                    if ov_a > 1e-4:
                        proxy += 4.0 * ov_a
        return round(min_gap, 3), round(proxy, 4)

    av_pairs: Dict[str, Dict[str, float]] = {}
    av_min_gap = 99.0
    av_close_pairs = 0
    for av in topo.aggressor_victim_pairs:
        mg, prx = _pair_proxy(av.aggressor_net, av.victim_net)
        key = f"{av.aggressor_net}<->{av.victim_net}"
        av_pairs[key] = {"min_gap_um": mg, "coupling_proxy": prx}
        if mg < av_min_gap:
            av_min_gap = mg
        if mg < av.min_sep_um * 0.55:
            av_close_pairs += 1

    # Also track differential aggressor-to-(P, N) coupling proxy asymmetry for every diff pair
    diff_agg_asym: Dict[str, float] = {}
    agg_nets = sorted({av.aggressor_net for av in topo.aggressor_victim_pairs} | {
        n for n, nc in topo.net_constraints.items() if nc.role in ("output", "clock")
    })
    for np_n, nn_n in topo.diff_net_pairs:
        for ag in agg_nets:
            if ag in (np_n, nn_n):
                continue
            _, pp = _pair_proxy(ag, np_n)
            _, pn = _pair_proxy(ag, nn_n)
            if pp > 0.0 or pn > 0.0:
                diff_agg_asym[f"{ag}->{np_n}/{nn_n}"] = round(abs(pp - pn), 4)

    return {
        "av_min_gap_um": round(av_min_gap if av_min_gap < 90.0 else 20.0, 3),
        "av_close_pairs": av_close_pairs,
        "av_pairs": av_pairs,
        "diff_agg_asym": diff_agg_asym,
    }


def _evaluate_cleanup_degradation(
    pre_ok: bool,
    post_ok: bool,
    pre_fgm: Dict[str, Any],
    post_fgm: Dict[str, Any],
    pre_coup: Dict[str, Any],
    post_coup: Dict[str, Any],
    critical_nets: Sequence[str],
    post_paud_status: str = "PASS",
    post_verify_level: str = "INTERNAL_CHECK_PASS",
    max_total_dc_fF: float = 0.15,
    max_crit_net_dc_fF: float = 0.08,
    max_diff_rc_mis_delta_pct: float = 0.25,
    max_coupling_proxy_delta: float = 0.25,
    guard_via_inflation: bool = True,
) -> Dict[str, Any]:
    """Classify post-route cleanup deltas cleanly into L0_hard, L1_performance, and L2_preferences."""
    dc_tot = round(float(post_fgm["total_c_fF"]) - float(pre_fgm["total_c_fF"]), 4)
    dl_tot = round(float(post_fgm["total_length_um"]) - float(pre_fgm["total_length_um"]), 4)
    dvias_tot = int(post_fgm["total_via_cuts"]) - int(pre_fgm["total_via_cuts"])

    pre_pn = pre_fgm.get("per_net", {})
    post_pn = post_fgm.get("per_net", {})
    per_crit_dc: Dict[str, float] = {}
    per_crit_dvias: Dict[str, int] = {}
    crit_c_breaches: List[str] = []
    for n in sorted(set(critical_nets)):
        c0 = float(pre_pn.get(n, {}).get("c_total_fF", 0.0))
        c1 = float(post_pn.get(n, {}).get("c_total_fF", 0.0))
        v0 = int(pre_pn.get(n, {}).get("via_cuts", 0))
        v1 = int(post_pn.get(n, {}).get("via_cuts", 0))
        dc = round(c1 - c0, 4)
        dv = v1 - v0
        per_crit_dc[n] = dc
        per_crit_dvias[n] = dv
        if dc > max_crit_net_dc_fF:
            crit_c_breaches.append(f"{n}(+{dc:.3f}fF>{max_crit_net_dc_fF:.2f})")

    diff_rc_deltas: Dict[str, Dict[str, float]] = {}
    diff_rc_breaches: List[str] = []
    pre_dp = pre_fgm.get("final_diff_pair_metrics", {})
    post_dp = post_fgm.get("final_diff_pair_metrics", {})
    for pk in sorted(set(pre_dp.keys()) | set(post_dp.keys())):
        a = pre_dp.get(pk, {})
        b = post_dp.get(pk, {})
        dlm = round(float(b.get("length_mismatch_pct", 0.0)) - float(a.get("length_mismatch_pct", 0.0)), 3)
        dcm = round(float(b.get("cap_mismatch_pct", 0.0)) - float(a.get("cap_mismatch_pct", 0.0)), 3)
        drm = round(float(b.get("res_mismatch_pct", 0.0)) - float(a.get("res_mismatch_pct", 0.0)), 3)
        dvm = int(b.get("via_mismatch", 0)) - int(a.get("via_mismatch", 0))
        diff_rc_deltas[pk] = {
            "d_len_mis_pct": dlm,
            "d_cap_mis_pct": dcm,
            "d_res_mis_pct": drm,
            "d_via_mis": dvm,
        }
        if dlm > max_diff_rc_mis_delta_pct:
            diff_rc_breaches.append(f"{pk}:dL_mis(+{dlm:.2f}%)")
        if dcm > max_diff_rc_mis_delta_pct:
            diff_rc_breaches.append(f"{pk}:dC_mis(+{dcm:.2f}%)")
        if drm > max_diff_rc_mis_delta_pct:
            diff_rc_breaches.append(f"{pk}:dR_mis(+{drm:.2f}%)")
        if dvm > 0:
            diff_rc_breaches.append(f"{pk}:dVia_mis(+{dvm})")

    av_gap_delta = round(float(post_coup["av_min_gap_um"]) - float(pre_coup["av_min_gap_um"]), 3)
    av_close_delta = int(post_coup["av_close_pairs"]) - int(pre_coup["av_close_pairs"])
    av_proxy_deltas: Dict[str, float] = {}
    diff_asym_deltas: Dict[str, float] = {}
    coupling_breaches: List[str] = []
    if av_close_delta > 0:
        coupling_breaches.append(f"av_close_pairs(+{av_close_delta})")
    if av_gap_delta < -0.05:
        coupling_breaches.append(f"av_min_gap({av_gap_delta:+.3f}um)")
    for k in sorted(set(pre_coup.get("av_pairs", {}).keys()) | set(post_coup.get("av_pairs", {}).keys())):
        p0 = float(pre_coup.get("av_pairs", {}).get(k, {}).get("coupling_proxy", 0.0))
        p1 = float(post_coup.get("av_pairs", {}).get(k, {}).get("coupling_proxy", 0.0))
        dp = round(p1 - p0, 4)
        av_proxy_deltas[k] = dp
        if dp > max_coupling_proxy_delta:
            coupling_breaches.append(f"{k}:proxy(+{dp:.3f})")
    for k in sorted(set(pre_coup.get("diff_agg_asym", {}).keys()) | set(post_coup.get("diff_agg_asym", {}).keys())):
        a0 = float(pre_coup.get("diff_agg_asym", {}).get(k, 0.0))
        a1 = float(post_coup.get("diff_agg_asym", {}).get(k, 0.0))
        da = round(a1 - a0, 4)
        diff_asym_deltas[k] = da
        if da > max_coupling_proxy_delta:
            coupling_breaches.append(f"{k}:asym(+{da:.3f})")

    l0_failures: List[str] = []
    if pre_ok and not post_ok:
        l0_failures.append(f"hard_verify_regressed(paud={post_paud_status}, verify={post_verify_level})")

    l1_failures: List[str] = []
    if crit_c_breaches:
        l1_failures.append("critical_net_c_regressed:" + ",".join(crit_c_breaches))
    if diff_rc_breaches:
        l1_failures.append("diff_rc_regressed:" + ",".join(diff_rc_breaches))
    if coupling_breaches:
        l1_failures.append("coupling_regressed:" + ",".join(coupling_breaches))
    if dc_tot > max_total_dc_fF:
        l1_failures.append(f"total_wire_c_regressed(+{dc_tot:.3f}fF>{max_total_dc_fF:.2f})")
    if guard_via_inflation and dvias_tot > 0:
        l1_failures.append(f"cleanup_via_cuts_inflated(+{dvias_tot})")

    rollback_reason = ""
    if l0_failures:
        rollback_reason = "L0_HARD:" + "; ".join(l0_failures)
    elif l1_failures:
        rollback_reason = "L1_PERFORMANCE:" + "; ".join(l1_failures)

    return {
        "rollback_reason": rollback_reason,
        "delta_wire_c_fF": round(dc_tot, 3),
        "delta_wire_l_um": round(dl_tot, 3),
        "delta_via_cuts": dvias_tot,
        "per_critical_net_dc_fF": per_crit_dc,
        "per_critical_net_dvias": per_crit_dvias,
        "diff_rc_deltas": diff_rc_deltas,
        "coupling_proxy_deltas": {
            "av_min_gap_delta_um": av_gap_delta,
            "av_close_pairs_delta": av_close_delta,
            "av_pair_proxy_deltas": av_proxy_deltas,
            "diff_aggressor_asym_deltas": diff_asym_deltas,
        },
        "tier_checks": {
            "L0_hard": {
                "passed": not l0_failures,
                "failures": l0_failures,
                "policy": "MUST_PASS_NEVER_WAIVED",
            },
            "L1_performance": {
                "passed": not l1_failures,
                "failures": l1_failures,
                "policy": "GUARDED_BY_DEFAULT_CIRCUIT_SENSITIVE",
            },
            "L2_preferences": {
                "delta_wire_l_um": round(dl_tot, 3),
                "delta_via_cuts": dvias_tot,
                "policy": "RECORDED_TRADEOFF_NOT_HARD_BLOCKER",
            },
        },
    }


def cleanup_routing_geometry(
    cell: LayoutCell,
    pdk: PDKProfile,
    circuit: ParsedCircuit,
    topo: TopologyAnalysis,
    branch_currents_mA: Optional[Dict[str, float]] = None,
    current_source: str = "ESTIMATED",
) -> Tuple[LayoutCell, Dict[str, Any]]:
    """Post-route geometry cleanup (collinear route merge + contained-fragment & duplicate-via prune)
    guarded by tiered L0 (DRC/LVS) and L1 (per-critical-net C, diff RC, coupling proxy, via inflation) rollback.
    """
    from ..verifier import verify_layout

    pre_fgm = extract_final_per_net_metrics(cell, pdk)
    pre_coup = _compute_coupling_proximity_proxies(cell, topo)
    pre_srep = verify_layout(cell, pdk, branch_currents_mA=branch_currents_mA, current_source=current_source)
    pre_paud = audit_physical_equivalence(
        cell, circuit, pdk, power_nets=topo.power_nets, ground_nets=topo.ground_nets, check_drc_spacing=True
    )
    crit_nets = sorted({
        n for n, nc in topo.net_constraints.items()
        if nc.role in ("diff", "high_z", "regen", "clock", "output")
    } | {n for pair in topo.diff_net_pairs for n in pair})

    cand = copy.deepcopy(cell)
    rects_before = len(cand.rects)
    vias_before = len(cand.vias)

    # 1. Deduplicate identical-location vias (keep highest cut count)
    via_best: Dict[Tuple[str, int, int, str], Any] = {}
    via_order: List[Tuple[str, int, int, str]] = []
    for va in cand.vias:
        vk = (va.via_type, int(round(va.cx * 1000)), int(round(va.cy * 1000)), va.net)
        if vk not in via_best:
            via_best[vk] = va
            via_order.append(vk)
        elif (va.rows * va.cols) > (via_best[vk].rows * via_best[vk].cols):
            via_best[vk] = va
    cand.vias = [via_best[k] for k in via_order]
    vias_pruned = vias_before - len(cand.vias)

    # 2. Merge touching/overlapping collinear `role=="route"` rectangles on identical (layer, net)
    metal_lyrs = {"LI1", "M1", "M2", "M3", "M4", "M5", "M6"}
    keep_rects = []
    route_groups: Dict[Tuple[str, str], List[Any]] = defaultdict(list)
    for r in cand.rects:
        if r.role == "route" and r.layer in metal_lyrs and r.net:
            route_groups[(r.layer, r.net)].append(r)
        else:
            keep_rects.append(r)

    merged_route_rects = []
    for (lyr, net), rlist in route_groups.items():
        # Pass A: merge horizontal runs with identical (y0, y1)
        by_y: Dict[Tuple[int, int], List[Any]] = defaultdict(list)
        for r in rlist:
            by_y[(int(round(r.y0 * 1000)), int(round(r.y1 * 1000)))].append(r)
        after_h = []
        for _, grp in by_y.items():
            grp.sort(key=lambda rr: (rr.x0, rr.x1))
            cur = grp[0]
            for nxt in grp[1:]:
                if nxt.x0 <= cur.x1 + 1e-4:
                    cur.x1 = max(cur.x1, nxt.x1)
                else:
                    after_h.append(cur)
                    cur = nxt
            after_h.append(cur)

        # Pass B: merge vertical runs with identical (x0, x1)
        by_x: Dict[Tuple[int, int], List[Any]] = defaultdict(list)
        for r in after_h:
            by_x[(int(round(r.x0 * 1000)), int(round(r.x1 * 1000)))].append(r)
        after_v = []
        for _, grp in by_x.items():
            grp.sort(key=lambda rr: (rr.y0, rr.y1))
            cur = grp[0]
            for nxt in grp[1:]:
                if nxt.y0 <= cur.y1 + 1e-4:
                    cur.y1 = max(cur.y1, nxt.y1)
                else:
                    after_v.append(cur)
                    cur = nxt
            after_v.append(cur)

        # Pass C: drop strictly contained duplicate route fragments
        pruned = []
        for i, ri in enumerate(after_v):
            contained = False
            for j, rj in enumerate(after_v):
                if i == j:
                    continue
                if (
                    rj.x0 <= ri.x0 + 1e-5
                    and rj.y0 <= ri.y0 + 1e-5
                    and rj.x1 >= ri.x1 - 1e-5
                    and rj.y1 >= ri.y1 - 1e-5
                ):
                    if (rj.area > ri.area + 1e-7) or (j < i):
                        contained = True
                        break
            if not contained:
                pruned.append(ri)
        merged_route_rects.extend(pruned)

    cand.rects = keep_rects + merged_route_rects
    rects_removed = rects_before - len(cand.rects)

    pre_ok = (pre_paud.status == "PASS" and pre_srep.verification_level == "INTERNAL_CHECK_PASS")
    if rects_removed == 0 and vias_pruned == 0:
        eval_noop = _evaluate_cleanup_degradation(
            pre_ok, pre_ok, pre_fgm, pre_fgm, pre_coup, pre_coup, crit_nets,
            post_paud_status=pre_paud.status, post_verify_level=pre_srep.verification_level,
        )
        return cell, {
            "applied": True,
            "rolled_back": False,
            "reason": "no_redundant_route_shapes",
            "rects_removed": 0,
            "vias_pruned": 0,
            **{k: v for k, v in eval_noop.items() if k != "rollback_reason"},
        }

    # 3. Tiered L0/L1/L2 Verification + Electrical Degradation Rollback Guard
    post_fgm = extract_final_per_net_metrics(cand, pdk)
    post_coup = _compute_coupling_proximity_proxies(cand, topo)
    post_srep = verify_layout(cand, pdk, branch_currents_mA=branch_currents_mA, current_source=current_source)
    post_paud = audit_physical_equivalence(
        cand, circuit, pdk, power_nets=topo.power_nets, ground_nets=topo.ground_nets, check_drc_spacing=True
    )
    post_ok = (post_paud.status == "PASS" and post_srep.verification_level == "INTERNAL_CHECK_PASS")

    ev = _evaluate_cleanup_degradation(
        pre_ok, post_ok, pre_fgm, post_fgm, pre_coup, post_coup, crit_nets,
        post_paud_status=post_paud.status, post_verify_level=post_srep.verification_level,
    )
    rollback_reason = ev["rollback_reason"]
    payload = {k: v for k, v in ev.items() if k != "rollback_reason"}

    if rollback_reason:
        return cell, {
            "applied": False,
            "rolled_back": True,
            "reason": rollback_reason,
            "rects_removed": 0,
            "vias_pruned": 0,
            **payload,
        }

    return cand, {
        "applied": True,
        "rolled_back": False,
        "reason": "cleaned_and_verified",
        "rects_removed": rects_removed,
        "vias_pruned": vias_pruned,
        **payload,
    }


def _parse_strategy_toggle(val: Any, key_name: str) -> Optional[str]:
    """Normalize bool/str strategy override to 'on' | 'off' | 'auto' | None."""
    if val is None:
        return None
    if isinstance(val, bool):
        return "on" if val else "off"
    s = str(val).strip().lower()
    if s in ("on", "true", "1", "yes", "enable", "enabled"):
        return "on"
    if s in ("off", "false", "0", "no", "disable", "disabled"):
        return "off"
    if s == "auto":
        return "auto"
    raise ValueError(f"Invalid optimization strategy toggle for '{key_name}': {val!r} (expected on|off|auto|bool)")


def resolve_optimization_strategies(
    topo: TopologyAnalysis,
    circuit: ParsedCircuit,
    *,
    strategy_preset: str = "off",
    merge_implants: Optional[Any] = None,
    share_diff_common_source: Optional[Any] = None,
    cleanup_routing: Optional[Any] = None,
    avoid_aggressor_overflight: Optional[Any] = None,
    plan: Optional[Dict[str, Any]] = None,
    intent: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Resolve independent M2 optimization switches with strict precedence:
      1. Explicit caller/CLI override (`on` | `off` | `auto` | bool)
      2. Frozen `plan.json["optimization_strategy"]`
      3. Frozen `intent.json["optimization_strategy"]`
      4. `strategy_preset` (`auto` | `off`)

    Auto-decisions are strictly grounded in circuit topology and verified silicon tradeoffs:
      - `merge_implants`: auto-ON when matched MOS arrays exist (0 area/via/DRC cost, L0 legality-guarded).
      - `cleanup_routing`: auto-ON (redundant collinear/fragment/duplicate-via cleanup under L0/L1 rollback guard).
      - `share_diff_common_source`: auto-OFF (real silicon tradeoff: area/vias/VINP-VINN mutual C/CMRR@10M -> opt-in).
      - `avoid_aggressor_overflight`: auto-ON only on symmetric differential output topologies; auto-OFF on
        single-ended asymmetric outputs (prevents single-sided output-to-input coupling asymmetry widening).
    """
    preset_norm = str(strategy_preset or "off").strip().lower()
    if preset_norm not in ("auto", "off"):
        raise ValueError(f"Unsupported strategy_preset={strategy_preset!r} (expected 'auto' or 'off')")

    plan_strat = plan.get("optimization_strategy") if isinstance(plan, dict) and isinstance(plan.get("optimization_strategy"), dict) else {}
    intent_strat = intent.get("optimization_strategy") if isinstance(intent, dict) and isinstance(intent.get("optimization_strategy"), dict) else {}

    has_matched_mos = any(
        b.flavor in ("nmos", "pmos") and b.matching_policy != "NONE"
        for b in topo.blocks
    )
    port_set = set(circuit.ports)
    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    # Detect symmetric differential output pair (both nets of a diff pair are non-supply output/regen ports
    # driven by drains rather than pure input gates).
    drain_nets = {
        d.terminals.get("D", "")
        for d in circuit.devices
        if d.terminals.get("D", "") and d.terminals.get("D", "") not in supply_set
    }
    sym_diff_outputs = [
        (a, b) for a, b in topo.diff_net_pairs
        if a in port_set and b in port_set and a in drain_nets and b in drain_nets
    ]

    def _auto_decide(key: str) -> Tuple[bool, str]:
        if key == "merge_implants":
            if has_matched_mos:
                return True, "auto: matched MOS arrays present; SN/SP merge has 0 area/via cost and L0 legality guard"
            return False, "auto: no matched MOS arrays present"
        if key == "cleanup_routing":
            return True, "auto: post-route collinear/fragment/duplicate-via cleanup guarded by tiered L0/L1 rollback"
        if key == "share_diff_common_source":
            return False, "auto: L2 area/via/mutual-C/CMRR tradeoff (silicon-verified); opt-in via explicit flag/config"
        if key == "avoid_aggressor_overflight":
            if sym_diff_outputs:
                return True, f"auto: symmetric differential output ports {sym_diff_outputs} support balanced overflight avoidance"
            return False, "auto: single-ended/asymmetric output topology; avoid widening single-sided output-to-input coupling asymmetry"
        return False, "auto: default off"

    caller_map = {
        "merge_implants": merge_implants,
        "share_diff_common_source": share_diff_common_source,
        "cleanup_routing": cleanup_routing,
        "avoid_aggressor_overflight": avoid_aggressor_overflight,
    }
    decisions: Dict[str, Dict[str, Any]] = {}
    effective: Dict[str, bool] = {}

    for key in ("merge_implants", "share_diff_common_source", "cleanup_routing", "avoid_aggressor_overflight"):
        c_tok = _parse_strategy_toggle(caller_map[key], key)
        p_tok = _parse_strategy_toggle(plan_strat.get(key), f"plan.optimization_strategy.{key}") if key in plan_strat else None
        i_tok = _parse_strategy_toggle(intent_strat.get(key), f"intent.optimization_strategy.{key}") if key in intent_strat else None

        if c_tok is not None:
            req_mode, src = c_tok, "caller_override"
        elif p_tok is not None:
            req_mode, src = p_tok, "plan_config"
        elif i_tok is not None:
            req_mode, src = i_tok, "intent_config"
        else:
            req_mode, src = preset_norm, f"preset:{preset_norm}"

        if req_mode == "on":
            eff, rationale = True, f"explicitly enabled via {src}"
        elif req_mode == "off":
            eff, rationale = False, f"explicitly disabled via {src}"
        else:
            eff, rationale = _auto_decide(key)

        effective[key] = eff
        decisions[key] = {
            "requested": req_mode,
            "effective": eff,
            "source": src,
            "auto_resolved": (req_mode == "auto"),
            "rationale": rationale,
        }

    return {
        "preset": preset_norm,
        "precedence_order": ["caller_override", "plan_config", "intent_config", f"preset:{preset_norm}"],
        "symmetric_diff_output_pairs": [list(p) for p in sym_diff_outputs],
        "effective": effective,
        "decisions": decisions,
    }


def synthesize_from_cdl(
    cdl_path: str | Path,
    top_cell: str,
    pdk: PDKProfile,
    n_sa_iters: int = 180,
    seed: int = 2026,
    max_em_repair_iters: int = 2,
    x_mos_models: Sequence[str] = ("n18_ckt", "p18_ckt", "n33_ckt", "p33_ckt"),
    branch_currents_mA: Optional[Dict[str, float]] = None,
    current_source: str = "ESTIMATED",  # ESTIMATED | SPEC_BOUNDED | DC_OP_VERIFIED | TRANSIENT_VERIFIED
    hierarchy_tier: str = "block",
    evaluate_all_candidates: bool = True,
    candidate_hooks: Optional[Dict[str, Any]] = None,
    max_feedback_iters: int = 1,
    intent: Optional[Dict[str, Any]] = None,
    plan: Optional[Dict[str, Any]] = None,
    merge_implants: Optional[Any] = None,
    share_diff_common_source: Optional[Any] = None,
    cleanup_routing: Optional[Any] = None,
    avoid_aggressor_overflight: Optional[Any] = None,
    strategy_preset: str = "off",
    lod_strategy: str = "baseline_1d",
) -> SynthesisResult:
    """End-to-end verification-driven analog layout synthesis with closed-loop routing-feedback restructuring."""
    eff_lod_strategy = str(lod_strategy or "baseline_1d").strip().lower()
    if eff_lod_strategy not in ("baseline_1d", "2d_quad", "extended_dummy", "isolated_od", "auto"):
        raise ValueError(
            f"Unsupported lod_strategy={lod_strategy!r} "
            "(expected baseline_1d|2d_quad|extended_dummy|isolated_od|auto)"
        )
    circuit = parse_cdl_subckt(cdl_path, top_cell, x_mos_models=x_mos_models)
    norm_devs, unsupported_errs = normalize_circuit(circuit, pdk)
    topo = analyze_circuit_topology(circuit, intent=intent, plan=plan)
    strat_report = resolve_optimization_strategies(
        topo,
        circuit,
        strategy_preset=strategy_preset,
        merge_implants=merge_implants,
        share_diff_common_source=share_diff_common_source,
        cleanup_routing=cleanup_routing,
        avoid_aggressor_overflight=avoid_aggressor_overflight,
        plan=plan,
        intent=intent,
    )
    eff_merge_implants = bool(strat_report["effective"]["merge_implants"])
    eff_share_diff_source = bool(strat_report["effective"]["share_diff_common_source"])
    eff_cleanup_routing = bool(strat_report["effective"]["cleanup_routing"])
    eff_avoid_overflight = bool(strat_report["effective"]["avoid_aggressor_overflight"])
    overflight_auto_selected = bool(strat_report["decisions"]["avoid_aggressor_overflight"]["auto_resolved"])
    # Fail closed if vertical substrate PNP in PDK has non-substrate collector connection
    if pdk.devices.get("bjt", {}).get("collector_must_be_substrate", False) and topo.ground_nets:
        gnd_s = set(topo.ground_nets)
        for nd in norm_devs:
            if nd.kind == "bjt" and nd.terminals.get("C") not in gnd_s:
                unsupported_errs.append(
                    f"BJT_UNSUPPORTED_COLLECTOR_CONNECTION: '{nd.inst_path}' ({nd.model}) C='{nd.terminals.get('C')}' "
                    f"must tie to substrate {list(topo.ground_nets)} in PDK '{pdk.name}'."
                )
    if unsupported_errs:
        empty_cell = LayoutCell(top_cell, pdk.name)
        empty_route = RoutingReport("GRID_ROUTING_FAIL", "GRID_ROUTING_FAIL", 0, 0, 0, 0, 0.0, {}, 0.0, 0, 0.0, 0.0, {}, {}, [])
        empty_paud = PhysicalAuditReport("FAIL", "PHYSICAL_ROUTING_FAIL", [], {"unsupported_devices": len(unsupported_errs)})
        empty_geom = GeometryExtractionReport("FAIL", {}, [])
        empty_res = ResistiveAuditReport("FAIL", {"current_source": "INCOMPLETE"}, {}, {}, {}, [])
        return SynthesisResult(
            top_cell=top_cell, selected_candidate="UNSUPPORTED", selected_family="UNSUPPORTED",
            topology=topo, candidates=[], candidate_evaluations=[],
            cell=empty_cell, routing=empty_route, physical_audit=empty_paud,
            geometry_audit=empty_geom, resistive_audit=empty_res, strict_report=None,
            em_auto_repairs=0, unsupported_devices=unsupported_errs,
            summary={"status": "UNSUPPORTED", "unsupported_devices": unsupported_errs},
        )

    # Adaptive routing pitch derived directly from PDK via footprint + metal spacing (guarantees zero grid DRC collisions!)
    v2_fp2 = pdk.via_footprint("V2", 2, 2) if "V2" in pdk.vias else (0.90, 0.90, 0.90, 0.90)
    adaptive_pitch = pdk.snap_up(max(1.20, max(v2_fp2) + pdk.layer_spacing("M3") + 0.02))
    av_tuples = [(av.aggressor_net, av.victim_net) for av in topo.aggressor_victim_pairs]

    def _eval_cand_batch(cands_in: List[FloorplanCandidate]) -> List[Tuple[CandidateEvaluation, LayoutCell, RoutingReport, PhysicalAuditReport, GeometryExtractionReport, ResistiveAuditReport, SignoffReport, int, Dict[str, Any]]]:
        recs = []
        for cand in cands_in:
            net_width_ovr: Dict[str, float] = {}
            net_cuts_ovr: Dict[str, int] = {}
            em_repairs = 0
            best_pack = None
            prev_em_sig: Optional[Tuple[Tuple[str, ...], Tuple[str, ...]]] = None

            for rep_iter in range(max_em_repair_iters + 1):
                cell, rspecs, l1_stats = _materialize_candidate(
                    circuit, norm_devs, topo, cand, pdk,
                    net_width_overrides=net_width_ovr,
                    net_min_cuts_overrides=net_cuts_ovr,
                    branch_currents_mA=branch_currents_mA,
                    intent=intent,
                    plan=plan,
                    merge_implants=eff_merge_implants,
                    share_diff_common_source=eff_share_diff_source,
                    lod_strategy=eff_lod_strategy,
                )
                if candidate_hooks and cand.name in candidate_hooks:
                    candidate_hooks[cand.name](cell, rspecs)

                # Separate whole-routing-strategy guard (`avoid_aggressor_overflight`) from post-route cleanup!
                routing_strategy_guard: Dict[str, Any] = {
                    "strategy": "avoid_aggressor_overflight",
                    "enabled": bool(eff_avoid_overflight),
                    "applied": False,
                    "rolled_back": False,
                    "reason": "disabled" if not eff_avoid_overflight else "evaluated",
                }
                if eff_avoid_overflight:
                    base_cell = copy.deepcopy(cell)
                    base_rspecs = copy.deepcopy(rspecs)
                    rrep_base = route_analog_nets(
                        base_cell, pdk, base_rspecs,
                        symmetry_axis_x=cand.symmetry_axis_x,
                        pitch_um=adaptive_pitch,
                        max_iters=14,
                        allow_m4_fallback=True,
                        hierarchy_tier=hierarchy_tier,
                        aggressor_victim_pairs=av_tuples,
                        avoid_aggressor_overflight=False,
                    )
                    rrep_ov = route_analog_nets(
                        cell, pdk, rspecs,
                        symmetry_axis_x=cand.symmetry_axis_x,
                        pitch_um=adaptive_pitch,
                        max_iters=14,
                        allow_m4_fallback=True,
                        hierarchy_tier=hierarchy_tier,
                        aggressor_victim_pairs=av_tuples,
                        avoid_aggressor_overflight=True,
                    )
                    from ..verifier import verify_layout as _verify_layout_guard
                    b_fgm = extract_final_per_net_metrics(base_cell, pdk)
                    o_fgm = extract_final_per_net_metrics(cell, pdk)
                    b_coup = _compute_coupling_proximity_proxies(base_cell, topo)
                    o_coup = _compute_coupling_proximity_proxies(cell, topo)
                    b_paud = audit_physical_equivalence(base_cell, circuit, pdk, power_nets=topo.power_nets, ground_nets=topo.ground_nets, check_drc_spacing=True)
                    o_paud = audit_physical_equivalence(cell, circuit, pdk, power_nets=topo.power_nets, ground_nets=topo.ground_nets, check_drc_spacing=True)
                    b_srep = _verify_layout_guard(base_cell, pdk, branch_currents_mA=branch_currents_mA, current_source=current_source)
                    o_srep = _verify_layout_guard(cell, pdk, branch_currents_mA=branch_currents_mA, current_source=current_source)
                    base_ok = (b_paud.status == "PASS" and b_srep.verification_level == "INTERNAL_CHECK_PASS" and rrep_base.grid_status == "GRID_ROUTING_PASS")
                    ov_ok = (o_paud.status == "PASS" and o_srep.verification_level == "INTERNAL_CHECK_PASS" and rrep_ov.grid_status == "GRID_ROUTING_PASS")
                    crit_nets_g = sorted({
                        n for n, nc in topo.net_constraints.items()
                        if nc.role in ("diff", "high_z", "regen", "clock", "output")
                    } | {n for pair in topo.diff_net_pairs for n in pair})
                    ev_rs = _evaluate_cleanup_degradation(
                        base_ok, ov_ok, b_fgm, o_fgm, b_coup, o_coup, crit_nets_g,
                        post_paud_status=o_paud.status, post_verify_level=o_srep.verification_level,
                        max_total_dc_fF=0.50, max_crit_net_dc_fF=0.35,
                        max_diff_rc_mis_delta_pct=0.50, max_coupling_proxy_delta=0.25,
                        guard_via_inflation=False,
                    )
                    rs_payload = {k: v for k, v in ev_rs.items() if k != "rollback_reason"}
                    l0_failed = not ev_rs["tier_checks"]["L0_hard"]["passed"]
                    l1_failed = not ev_rs["tier_checks"]["L1_performance"]["passed"]
                    if l0_failed:
                        cell, rrep = base_cell, rrep_base
                        routing_strategy_guard = {
                            "strategy": "avoid_aggressor_overflight",
                            "enabled": True,
                            "applied": False,
                            "rolled_back": True,
                            "reason": ev_rs["rollback_reason"],
                            **rs_payload,
                        }
                    elif l1_failed and overflight_auto_selected:
                        cell, rrep = base_cell, rrep_base
                        routing_strategy_guard = {
                            "strategy": "avoid_aggressor_overflight",
                            "enabled": True,
                            "applied": False,
                            "rolled_back": True,
                            "reason": ev_rs["rollback_reason"],
                            **rs_payload,
                        }
                    else:
                        rrep = rrep_ov
                        routing_strategy_guard = {
                            "strategy": "avoid_aggressor_overflight",
                            "enabled": True,
                            "applied": True,
                            "rolled_back": False,
                            "reason": ("applied_with_l1_tradeoff_warnings" if l1_failed else "applied_and_verified"),
                            **rs_payload,
                        }
                else:
                    rrep = route_analog_nets(
                        cell, pdk, rspecs,
                        symmetry_axis_x=cand.symmetry_axis_x,
                        pitch_um=adaptive_pitch,
                        max_iters=14,
                        allow_m4_fallback=True,
                        hierarchy_tier=hierarchy_tier,
                        aggressor_victim_pairs=av_tuples,
                        avoid_aggressor_overflight=False,
                    )
                l1_stats["routing_strategy_guard"] = routing_strategy_guard

                cleanup_info: Dict[str, Any] = {"enabled": bool(eff_cleanup_routing), "applied": False, "rolled_back": False}
                if eff_cleanup_routing:
                    cell, c_res = cleanup_routing_geometry(
                        cell, pdk, circuit, topo,
                        branch_currents_mA=branch_currents_mA,
                        current_source=current_source,
                    )
                    cleanup_info = {"enabled": True, **c_res}
                l1_stats["routing_cleanup"] = cleanup_info
                paud = audit_physical_equivalence(
                    cell, circuit, pdk,
                    power_nets=topo.power_nets,
                    ground_nets=topo.ground_nets,
                    check_drc_spacing=True,
                )
                res_rep = audit_resistive_networks(
                    cell, pdk,
                    branch_currents_mA=branch_currents_mA,
                    current_source=current_source,
                )
                em_seg_bad = set()
                em_via_bad = set()
                for v in res_rep.violations:
                    vcode = v.get("code") if isinstance(v, dict) else getattr(v, "code", "")
                    vnet = v.get("net") if isinstance(v, dict) else getattr(v, "net", "")
                    if vcode in ("LOCAL_SEGMENT_EM_VIOLATION", "STATIC_IR_DROP_EXCEEDED") and vnet:
                        em_seg_bad.add(vnet)
                    if vcode == "LOCAL_VIA_EM_BOTTLENECK" and vnet:
                        em_via_bad.add(vnet)
                grep = extract_and_audit_geometry(cell, pdk, strict_bulk_tap=True)
                from ..verifier import verify_layout
                srep = verify_layout(
                    cell, pdk,
                    branch_currents_mA=branch_currents_mA,
                    current_source=current_source,
                )
                # Also auto-widen single-ended/bias nets exceeding Gate 5 series resistance budget (`RES_BUDGET_EXCEEDED`)!
                g5_res = srep.gates.get("gate5_parasitics")
                if g5_res:
                    import re as _re_g5
                    for gv5 in g5_res.violations:
                        if getattr(gv5, "code", "") == "RES_BUDGET_EXCEEDED":
                            m_n = _re_g5.search(r"Net '([^']+)'", getattr(gv5, "message", ""))
                            if m_n:
                                em_seg_bad.add(m_n.group(1))
                cur_sig = (tuple(sorted(em_seg_bad)), tuple(sorted(em_via_bad)))
                if (em_seg_bad or em_via_bad) and rep_iter < max_em_repair_iters and cur_sig != prev_em_sig:
                    prev_em_sig = cur_sig
                    for bn in em_seg_bad:
                        net_width_ovr[bn] = round(min(4.0, net_width_ovr.get(bn, 0.44) * 1.80), 3)
                        em_repairs += 1
                    for bn in em_via_bad:
                        net_cuts_ovr[bn] = min(16, max(4, net_cuts_ovr.get(bn, 4) * 2))
                        em_repairs += 1
                    continue
                best_pack = (cell, rrep, paud, grep, res_rep, srep, l1_stats)
                break

            assert best_pack is not None
            cell, rrep, paud, grep, res_rep, srep, l1_stats = best_pack
            comp = _compute_real_cell_compactness(cell)
            fgm = extract_final_per_net_metrics(cell, pdk)
            fb_diag, _ = _diagnose_routing_feedback(cell, topo, rrep, pdk=pdk, final_geom_metrics=fgm)
            cr_rep = audit_layout_structure(cell, pdk)
            geom_fp = compute_layout_geometry_fingerprint(cell)

            feasible = (
                paud.status == "PASS"
                and rrep.grid_status == "GRID_ROUTING_PASS"
                and grep.status == "PASS"
                and res_rep.status == "PASS"
                and srep.verification_level == "INTERNAL_CHECK_PASS"
            )
            hard_v_cnt = len([v for v in paud.violations if v.severity in ("CRITICAL", "HIGH")]) + sum(
                len(g.violations) for g in srep.gates.values()
            )
            ar_pen = (math.log(max(comp["aspect_ratio"], 0.1))) ** 2
            # Physics-First Unified Ranking: electrical quality (unified final-geometry wire C/L, critical net C,
            # complete-geometry diff mismatch, EM/IR, structural isolation) strictly outranks soft visual void!
            diff_mis_sum = sum(
                float(dm.get("length_mismatch_pct", 0.0)) + 0.8 * float(dm.get("cap_mismatch_pct", 0.0))
                for dm in fgm["final_diff_pair_metrics"].values()
            )
            max_diff_rc_mis = 0.0
            for dm in fgm["final_diff_pair_metrics"].values():
                max_diff_rc_mis = max(
                    max_diff_rc_mis,
                    float(dm.get("length_mismatch_pct", 0.0)),
                    float(dm.get("cap_mismatch_pct", 0.0)),
                    float(dm.get("res_mismatch_pct", 0.0)),
                )
            for dm_r in res_rep.diff_r_eq_ohm.values():
                max_diff_rc_mis = max(max_diff_rc_mis, float(dm_r.get("mismatch_pct", 0.0)))
            c_score = (
                (0.0 if feasible else (1e5 + 1000.0 * hard_v_cnt))
                + (0.0 if res_rep.status == "PASS" else 200.0)
                + 80.0 * cr_rep.well_interleaved_pairs
                + 12.0 * cr_rep.well_interleaving_um
                + 45.0 * cr_rep.power_under_passive_count
                + 2.00 * cr_rep.power_under_passive_area_um2
                + 6.00 * max(0, cr_rep.nwell_island_count - 1)
                + 1.50 * cr_rep.sensitive_mos_m4_overflight_um
                + 0.35 * max(0.0, cr_rep.quadrant_density_spread_pct - 22.0)
                + 0.50 * cr_rep.inter_block_dead_void_pct
                + 8.0 * cr_rep.row_width_cv
                + 2.40 * fb_diag["crit_wire_c_fF"]
                + 0.45 * fb_diag["crit_m4_length_um"]
                + 6.00 * fb_diag["av_close_pairs"]
                + 0.90 * diff_mis_sum
                + 0.004 * comp["outer_area_um2"]
                - 0.25 * comp["device_footprint_ratio_pct"]
                + 0.55 * comp["device_only_void_pct"]
                + 14.0 * ar_pen
                + 0.07 * fgm["total_length_um"]
                + 0.65 * fgm["total_c_fF"]
                + 0.22 * fgm["total_via_cuts"]
                + 12.0 * res_rep.metrics.get("worst_ir_drop_mV", 0.0)
                + 14.0 * res_rep.metrics.get("worst_seg_em_ratio", 0.0)
            )
            ev = CandidateEvaluation(
                name=cand.name,
                family=cand.family,
                feasible=feasible,
                real_width_um=comp["outer_width_um"],
                real_height_um=comp["outer_height_um"],
                real_area_um2=comp["outer_area_um2"],
                real_aspect_ratio=comp["aspect_ratio"],
                device_footprint_ratio_pct=comp["device_footprint_ratio_pct"],
                device_only_void_pct=comp["device_only_void_pct"],
                grid_routing_status=rrep.grid_status,
                physical_routing_status=paud.physical_routing_status,
                physical_audit_status=paud.status,
                strict_verify_level=srep.verification_level,
                engine1_status=grep.status,
                engine2_status=res_rep.status,
                total_wire_length_um=rrep.total_length_um,
                total_vias=rrep.total_vias,
                estimated_wire_c_fF=rrep.estimated_wire_c_fF,
                worst_ir_mV=res_rep.metrics.get("worst_ir_drop_mV", 0.0),
                worst_em_ratio=res_rep.metrics.get("worst_seg_em_ratio", 0.0),
                composite_score=round(c_score, 3),
                geometry_fingerprint=geom_fp,
                final_total_wire_length_um=fgm["total_length_um"],
                final_wire_c_fF=fgm["total_c_fF"],
                final_total_via_cuts=fgm["total_via_cuts"],
                quality_score=srep.quality_score,
                crit_wire_c_fF=float(fb_diag["crit_wire_c_fF"]),
                max_diff_rc_mismatch_pct=round(max_diff_rc_mis, 2),
            )
            recs.append((ev, cell, rrep, paud, grep, res_rep, srep, em_repairs, {**comp, **l1_stats, "routing_diag": fb_diag, "structural_critic": cr_rep.to_dict(), "final_geom_metrics": fgm}))
        return recs

    candidates = solve_floorplans(
        topo, pdk, n_sa_iters=n_sa_iters, seed=seed, top_k=3,
        share_diff_common_source=eff_share_diff_source,
        lod_strategy=eff_lod_strategy,
    )
    cands_to_eval = candidates if evaluate_all_candidates else candidates[:1]
    eval_records = _eval_cand_batch(cands_to_eval)
    # Cross-candidate physical geometry deduplication (records exact duplicate geometry fingerprints!)
    seen_fps: Dict[str, str] = {}
    dup_cands: List[Dict[str, str]] = []
    for rec in eval_records:
        fp_r = rec[0].geometry_fingerprint
        if fp_r in seen_fps:
            rec[0].duplicate_of = seen_fps[fp_r]
            dup_cands.append({"candidate": rec[0].name, "duplicate_of": seen_fps[fp_r], "fingerprint": fp_r[:12]})
        else:
            seen_fps[fp_r] = rec[0].name
    eval_records.sort(key=lambda rec: rec[0].composite_score)

    # Closed-Loop Routing-Feedback Restructuring with physical-fingerprint deduplication & electrical rollback guard!
    fb_trace: Dict[str, Any] = {
        "triggered": False,
        "improved": False,
        "rolled_back": False,
        "rollback_reason": "",
        "pass1_score": eval_records[0][0].composite_score,
        "pass2_duplicates_skipped": 0,
    }
    if max_feedback_iters > 0 and not candidate_hooks:
        p1_diag, fb_payload = _diagnose_routing_feedback(
            eval_records[0][1], topo, eval_records[0][2], pdk=pdk,
            final_geom_metrics=eval_records[0][8].get("final_geom_metrics"),
        )
        fb_trace["pass1_bottlenecks"] = p1_diag["bottlenecks"]
        # If Pass 1 is infeasible and failed Gate 3 occupancy/void density, activate compactness_boost on Pass 2!
        p1_g3 = eval_records[0][6].gates.get("gate3_density")
        if (not eval_records[0][0].feasible) and p1_g3 and any(
            getattr(v, "code", "") in ("LOW_EFFECTIVE_OCCUPANCY", "LARGE_EMPTY_VOID", "LARGE_DEVICE_ONLY_VOID")
            for v in p1_g3.violations
        ):
            fb_payload = dict(fb_payload or {})
            fb_payload["compactness_boost"] = True
            fb_trace["pass1_bottlenecks"] = list(fb_trace["pass1_bottlenecks"]) + ["GATE3_COMPACTNESS_BOOST"]
        if fb_payload:
            fb_trace["triggered"] = True
            fb_cands = solve_floorplans(
                topo, pdk, n_sa_iters=max(80, n_sa_iters // 2), seed=seed + 17, top_k=2,
                routing_feedback=fb_payload,
                share_diff_common_source=eff_share_diff_source,
                lod_strategy=eff_lod_strategy,
            )
            fb_recs = _eval_cand_batch(fb_cands)
            unique_fb_recs = []
            for fbr in fb_recs:
                fp_f = fbr[0].geometry_fingerprint
                if fp_f in seen_fps:
                    fbr[0].duplicate_of = seen_fps[fp_f]
                    fb_trace["pass2_duplicates_skipped"] += 1
                    dup_cands.append({"candidate": f"pass2:{fbr[0].name}", "duplicate_of": seen_fps[fp_f], "fingerprint": fp_f[:12]})
                else:
                    seen_fps[fp_f] = f"pass2:{fbr[0].name}"
                    unique_fb_recs.append(fbr)
            if unique_fb_recs:
                unique_fb_recs.sort(key=lambda rec: rec[0].composite_score)
                best_fb = unique_fb_recs[0]
                best_p1 = eval_records[0]
                fb_trace["pass2_score"] = best_fb[0].composite_score
                # Electrical baseline protection: NEVER accept Pass-2 if it degrades feasible Pass-1 key electrical metrics!
                p1_crit_c = float(best_p1[8]["routing_diag"]["crit_wire_c_fF"])
                fb_crit_c = float(best_fb[8]["routing_diag"]["crit_wire_c_fF"])
                electrical_regressed = (
                    best_p1[0].feasible
                    and (
                        fb_crit_c > p1_crit_c * 1.15 + 1.5
                        or best_fb[0].worst_em_ratio > max(best_p1[0].worst_em_ratio * 1.25, best_p1[0].worst_em_ratio + 0.10)
                    )
                )
                if best_fb[0].feasible and (
                    not best_p1[0].feasible
                    or (best_fb[0].composite_score < best_p1[0].composite_score - 1.0 and not electrical_regressed)
                ):
                    fb_trace["improved"] = True
                    # Retain ALL physically distinct Pass-2 candidates in the multi-objective Pareto pool!
                    eval_records.extend(unique_fb_recs)
                    candidates = list(fb_cands) + [c for c in candidates if c.name not in {fc.name for fc in fb_cands}]
                elif electrical_regressed:
                    fb_trace["rolled_back"] = True
                    fb_trace["rollback_reason"] = (
                        f"Pass-2 regressed electrical baseline (crit_C {fb_crit_c:.2f} vs {p1_crit_c:.2f}fF, "
                        f"EM {best_fb[0].worst_em_ratio:.3f} vs {best_p1[0].worst_em_ratio:.3f})"
                    )
                else:
                    # Keep distinct feasible Pass-2 alternatives in archive so Pareto frontier sees full diversity
                    for urec in unique_fb_recs:
                        if urec[0].feasible:
                            urec[0].name = f"FB_{urec[0].name}"
                            eval_records.append(urec)

    # Multi-Objective Pareto Frontier Selection (strictly deduplicated by physical geometry_fingerprint!):
    # NEVER allow a Pareto-dominated candidate (worse on real electrical + area metrics) to defeat a
    # dominating feasible candidate due to soft visual penalties like `device_only_void_pct`!
    pareto_inputs = [
        {
            "id": rec[0].name,
            "family": rec[0].family,
            "feasible": rec[0].feasible,
            "geometry_fingerprint": rec[0].geometry_fingerprint,
            "real_area_um2": rec[0].real_area_um2,
            "crit_wire_c_fF": rec[0].crit_wire_c_fF,
            "max_diff_rc_mismatch_pct": rec[0].max_diff_rc_mismatch_pct,
            "final_wire_c_fF": rec[0].final_wire_c_fF,
            "worst_ir_mV": rec[0].worst_ir_mV,
            "worst_em_ratio": rec[0].worst_em_ratio,
            "final_total_wire_length_um": rec[0].final_total_wire_length_um,
            "final_total_via_cuts": rec[0].final_total_via_cuts,
            "quality_score": rec[0].quality_score,
            "composite_score": rec[0].composite_score,
        }
        for rec in eval_records
    ]
    pareto_report = compute_pareto_frontier(pareto_inputs)
    pareto_by_id = {c["id"]: c for c in pareto_report["candidates"]}
    for rec in eval_records:
        pr_info = pareto_by_id.get(rec[0].name, {})
        rec[0].pareto_rank = pr_info.get("pareto_rank")
        rec[0].is_pareto_optimal = bool(pr_info.get("is_pareto_optimal", False))
        rec[0].dominated_by = list(pr_info.get("dominated_by", []))

    # Primary sort: (feasible desc, unique desc, pareto_rank asc [rank 1 non-dominated strictly first!],
    # structural silicon-IP invariants [well interleaving & power-under-passive = 0], electrical tie-breaker)
    def _pareto_winner_key(rec: Any) -> Tuple[Any, ...]:
        ev_r = rec[0]
        p_rk = ev_r.pareto_rank if ev_r.pareto_rank is not None else 999
        sc_d = rec[8].get("structural_critic") or {}
        struct_bad = int(sc_d.get("well_interleaved_pairs", 0)) + int(sc_d.get("power_under_passive_count", 0))
        return (
            0 if ev_r.feasible else 1,
            0 if not ev_r.duplicate_of else 1,
            p_rk,
            struct_bad,
            round(ev_r.crit_wire_c_fF * 2.0 + ev_r.final_wire_c_fF * 0.8 + ev_r.max_diff_rc_mismatch_pct * 1.5 + ev_r.worst_em_ratio * 20.0 + ev_r.real_area_um2 * 0.005, 4),
            ev_r.composite_score,
            ev_r.name,
        )

    eval_records.sort(key=_pareto_winner_key)
    pareto_cells_map: Dict[str, LayoutCell] = {
        rec[0].name: rec[1]
        for rec in eval_records
        if rec[0].is_pareto_optimal and not rec[0].duplicate_of
    }

    win_ev, win_cell, win_route, win_paud, win_geom, win_res, win_srep, win_repairs, win_extra = eval_records[0]
    win_fgm = win_extra["final_geom_metrics"]
    for loser_ev, *_ in eval_records[1:]:
        if not loser_ev.feasible and win_ev.feasible:
            loser_ev.rejected_reason = (
                f"Infeasible physical verification (phys={loser_ev.physical_audit_status}, "
                f"strict={loser_ev.strict_verify_level}, grid={loser_ev.grid_routing_status}, e1={loser_ev.engine1_status})."
            )
        elif loser_ev.duplicate_of:
            loser_ev.rejected_reason = f"Physically identical geometry duplicate of {loser_ev.duplicate_of} (deduplicated)."
        elif loser_ev.dominated_by:
            loser_ev.rejected_reason = (
                f"Pareto-dominated by {loser_ev.dominated_by} (rank={loser_ev.pareto_rank}): "
                f"area={loser_ev.real_area_um2:.1f} vs {win_ev.real_area_um2:.1f} um2, "
                f"final_wire_C={loser_ev.final_wire_c_fF:.2f} vs {win_ev.final_wire_c_fF:.2f} fF, "
                f"EM={loser_ev.worst_em_ratio:.3f} vs {win_ev.worst_em_ratio:.3f}."
            )
        else:
            loser_ev.rejected_reason = (
                f"Pareto non-dominated alternative (rank={loser_ev.pareto_rank}; preserved for real PEX/post-sim selection): "
                f"area={loser_ev.real_area_um2:.1f} vs {win_ev.real_area_um2:.1f} um2, "
                f"crit_C={loser_ev.crit_wire_c_fF:.2f} vs {win_ev.crit_wire_c_fF:.2f} fF, "
                f"final_wire_C={loser_ev.final_wire_c_fF:.2f} vs {win_ev.final_wire_c_fF:.2f} fF."
            )

    summary = {
        "synthesis_maturity": "EXPERIMENTAL_AUTO_SYNTHESIS",
        "overall_feasible": win_ev.feasible,
        "strict_verify_level": win_srep.verification_level,
        "quality_score": win_srep.quality_score,
        "quality_breakdown": win_srep.quality_breakdown,
        "active_devices": topo.active_device_count,
        "blocks_detected": len(topo.blocks),
        "block_types": [b.block_type for b in topo.blocks],
        "diff_net_pairs": topo.diff_net_pairs,
        "candidates_physically_evaluated": len(eval_records),
        "unique_physical_candidates": pareto_report["unique_physical_count"],
        "duplicate_candidates": pareto_report["duplicates"],
        "pareto_frontier": pareto_report,
        "geometry_fingerprint": win_ev.geometry_fingerprint,
        "constraint_tiers": _build_constraint_tier_records(topo, intent=intent, plan=plan),
        "outer_width_um": win_extra["outer_width_um"],
        "outer_height_um": win_extra["outer_height_um"],
        "outer_area_um2": win_extra["outer_area_um2"],
        "aspect_ratio": win_extra["aspect_ratio"],
        "active_area_ratio_pct": win_extra["active_area_ratio_pct"],
        "device_footprint_ratio_pct": win_extra["device_footprint_ratio_pct"],
        "device_only_void_pct": win_extra["device_only_void_pct"],
        "routing_and_isolation_channel_pct": win_extra.get("routing_and_isolation_channel_pct", 0.0),
        "unexplained_empty_space_pct": win_extra.get("unexplained_empty_space_pct", 0.0),
        "guard_ring_overhead_pct": win_extra["guard_ring_overhead_pct"],
        "matched_metal_coverage": win_paud.metrics.get("matched_metal_coverage", {}),
        "level1_local_pin_share_pct": win_extra["level1_local_share_pct"],
        "logical_match_moments": win_extra["logical_match_moments"],
        "grid_routing_status": win_route.grid_status,
        "physical_routing_status": win_paud.physical_routing_status,
        "physical_audit_status": win_paud.status,
        "routing_status": win_paud.physical_routing_status,
        "m1_to_m3_share_pct": win_route.m1_to_m3_share_pct,
        "final_m1_to_m3_share_pct": win_fgm["m1_to_m3_share_pct"],
        "total_wire_length_um": win_route.total_length_um,
        "final_total_wire_length_um": win_fgm["total_length_um"],
        "estimated_wire_r_ohm": win_route.estimated_wire_r_ohm,
        "estimated_wire_c_fF": win_route.estimated_wire_c_fF,
        "final_wire_c_fF": win_fgm["total_c_fF"],
        "total_vias": win_route.total_vias,
        "final_total_via_cuts": win_fgm["total_via_cuts"],
        "diff_pair_metrics": win_route.diff_pair_metrics,
        "final_diff_pair_metrics": win_fgm["final_diff_pair_metrics"],
        "final_per_net_metrics": win_fgm["per_net"],
        "bjt_unit_counts": win_paud.bjt_unit_counts,
        "resistor_unit_counts": win_paud.resistor_unit_counts,
        "capacitor_unit_counts": win_paud.capacitor_unit_counts,
        "engine1_status": win_geom.status,
        "engine1_fingers": win_geom.metrics.get("extracted_fingers", 0),
        "engine1_sd_shares": win_geom.metrics.get("shared_sd_junctions", 0),
        "engine2_status": win_res.status,
        "current_source": win_res.metrics.get("current_source", current_source),
        "em_ir_signoff_grade": win_res.metrics.get("em_ir_signoff_grade", False),
        "engine2_worst_ir_mV": win_res.metrics.get("worst_ir_drop_mV", 0.0),
        "engine2_worst_em_ratio": win_res.metrics.get("worst_seg_em_ratio", 0.0),
        "routing_diag": win_extra.get("routing_diag", {}),
        "structural_critic": win_extra.get("structural_critic", {}),
        "routing_feedback_loop": fb_trace,
        "optimization_strategy": strat_report,
        "implant_merge": win_extra.get("implant_merge", {}),
        "routing_strategy_guard": win_extra.get("routing_strategy_guard", {}),
        "routing_cleanup": win_extra.get("routing_cleanup", {}),
    }

    return SynthesisResult(
        top_cell=top_cell,
        selected_candidate=win_ev.name,
        selected_family=win_ev.family,
        topology=topo,
        candidates=candidates,
        candidate_evaluations=[rec[0] for rec in eval_records],
        cell=win_cell,
        routing=win_route,
        physical_audit=win_paud,
        geometry_audit=win_geom,
        resistive_audit=win_res,
        strict_report=win_srep,
        em_auto_repairs=win_repairs,
        summary=summary,
        unsupported_devices=[],
        pareto_candidate_cells=pareto_cells_map,
    )
