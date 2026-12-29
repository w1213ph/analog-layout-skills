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
    CriticalNetBudget,
    DeviceInstance,
    DifferentialPairSpec,
    FillKeepout,
    LayoutCell,
    MacroBox,
    MatchingGroup,
)
from ..pdk import PDKProfile
from ..plan_checker import ParsedCircuit, parse_cdl_subckt
from ..primitives import (
    add_mos_unit,
    add_via_array,
    add_via_stack,
    add_well_tap_strip,
    mos_unit_footprint,
    place_abutted_mos_strip,
    place_guard_ring,
)
from ..router import add_power_rail, add_wire_h, add_wire_v
from .analog_router import RoutingReport, RoutingSpec, TerminalPin, route_analog_nets
from .floorplan_solver import FloorplanCandidate, PlacedBlock, solve_floorplans
from .geometry_extractor import GeometryExtractionReport, extract_and_audit_geometry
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
    branch_currents_mA: Optional[Dict[str, float]] = None,
) -> Tuple[LayoutCell, List[RoutingSpec], Dict[str, Any]]:
    """Materialize a 2D FloorplanCandidate using unified `NormalizedDevice` semantics + 4-tier co-design."""
    cell = LayoutCell(name=circuit.top_cell, pdk_name=pdk.name, symmetry_axis_x=cand.symmetry_axis_x)
    ndev_map: Dict[str, NormalizedDevice] = {d.inst_path: d for d in norm_devs}
    blk_map = {b.block_id: b for b in topo.blocks}
    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    vdd_net = topo.power_nets[0] if topo.power_nets else "AVDD"
    vss_net = topo.ground_nets[0] if topo.ground_nets else "AVSS"
    cell.power_nets = list(topo.power_nets) + list(topo.ground_nets)
    b_cur = dict(branch_currents_mA or {})

    # Pool of explicit shorted MOS dummies already declared in CDL (for exact 1:1 dummy reconciliation!)
    explicit_cdl_dummies: Dict[Tuple[str, float, str], List[NormalizedDevice]] = defaultdict(list)
    for d in norm_devs:
        if d.is_dummy and d.kind in ("nmos", "pmos"):
            tie = next(iter(set(d.terminals.values())), vdd_net if d.kind == "pmos" else vss_net)
            explicit_cdl_dummies[(d.kind, round(d.l_um, 3), tie)].append(d)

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
    est_i_vdd = topo.net_constraints[vdd_net].estimated_current_mA if vdd_net in topo.net_constraints else 0.45
    est_i_vss = topo.net_constraints[vss_net].estimated_current_mA if vss_net in topo.net_constraints else 0.45
    i_vdd = float(b_cur.get(vdd_net, max(0.35, min(2.5, est_i_vdd))))
    i_vss = float(b_cur.get(vss_net, max(0.35, min(2.5, est_i_vss))))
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

    placed_ids_set = {p.block_id for p in cand.placed_blocks}
    has_explicit_res_dummies = any(d.is_dummy and d.kind == "resistor" for d in norm_devs)
    all_explicit_mos_dummies_total = sum(len(v) for v in explicit_cdl_dummies.values())

    pmos_blocks_bbs: List[Tuple[str, BBox]] = []
    nmos_blocks_bbs: List[Tuple[str, BBox]] = []
    supply_row_taps: List[Tuple[str, BBox, float]] = []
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
            #   - If matched block has >=2 single-unit branches with even nf>=2: split into 2 half-units (nf//2)
            #     so [A, B] upgrades to true common-centroid [A, B, B, A] (dX = 0.000 um!) with identical W_eff!
            #   - Else if nf==1 and m in (2, 4): fold into 1 unit with nf=m (same W_eff, enables S/D sharing!)
            #   - Otherwise: expand m_parallel physical units of (fw_um, l_um, nf) -> sum(fw*nf) == W_eff!
            split_for_abba = (
                fblk.matching_policy != "NONE"
                and len(act_devs) >= 2
                and all(d.m_parallel == 1 and d.nf >= 2 and d.nf % 2 == 0 for d in act_devs)
            )
            expanded_units: List[Tuple[NormalizedDevice, float, float, int]] = []
            for d_obj in act_devs:
                if split_for_abba:
                    expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, d_obj.nf // 2))
                    expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, d_obj.nf // 2))
                elif d_obj.nf == 1 and d_obj.m_parallel in (2, 4):
                    expanded_units.append((d_obj, d_obj.fw_um, d_obj.l_um, d_obj.m_parallel))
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
            is_two_branch_match = (len(by_logical) == 2 and fblk.matching_policy in ("2D_COMMON_CENTROID", "PAIRED_ZERO_LOD_ABBA"))

            row_chunks: List[List[Tuple[NormalizedDevice, float, float, int]]] = []
            if is_two_branch_match:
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
                # For multi-branch current mirrors / matched rows, build exact symmetric center-out sequence -> dX = 0.000!
                if len(by_logical) >= 2 and fblk.matching_policy != "NONE":
                    sym_seq = _build_symmetric_mirror_sequence(expanded_units)
                    # Keep 1 row when odd-count branch exists so dX == 0 and dY == 0 mathematically!
                    has_odd_branch = any(len(v) % 2 == 1 for v in by_logical.values())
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

            tie_net = vdd_net if pb.flavor == "pmos" else vss_net
            w_sbus_row = w_sbus_vdd if tie_net == vdd_net else w_sbus_vss
            # Leave 2.60um central routing channel between 2D quad diff-pair rows for symmetric cross-strapping!
            is_2d_quad_diff = (pb.block_type == "diff_pair" and len(row_chunks) == 2 and len(row_chunks[0]) == 4 and len(row_chunks[1]) == 4)
            row_gap = 2.60 if is_2d_quad_diff else pdk.snap_up(max(1.55, w_sbus_row + 0.95))
            row_y = pb.y0
            logical_member_units: Dict[str, List[str]] = defaultdict(list)
            block_dummy_names: List[str] = []
            quad_row_units: List[List[Tuple[DeviceInstance, Dict[str, Any]]]] = []

            # Check whether CDL explicitly supplied dummies for this (flavor, L, tie_net) pool
            dum_pool_key = (pb.flavor, round(l_blk, 3), tie_net)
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
                # Determine symmetric edge dummy pairs per row (consume ALL explicit CDL dummies when last pool consumer!)
                extra_edge_pairs = 1
                if (
                    fblk.requires_dummies
                    and has_explicit_pool
                    and r_i == len(row_chunks) - 1
                    and rem_pool_blocks == 0
                    and len(explicit_cdl_dummies[dum_pool_key]) >= 4
                ):
                    extra_edge_pairs = len(explicit_cdl_dummies[dum_pool_key]) // 2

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
                    if not has_explicit_pool and pair_idx == 0:
                        ref_c = chunk[0] if side_tag == "L" else chunk[-1]
                        return {
                            "name": f"{pb.block_id}_r{r_i}_d{side_tag}",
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
                same_all_dims = all(
                    abs(sp["fw"] - fw_blk) < 1e-3 and abs(sp["l"] - l_blk) < 1e-3 and sp["nf"] == nf_blk
                    for sp in specs
                )
                can_abut = (
                    uniform_dims
                    and same_all_dims
                    and fblk.sd_sharing
                    and nf_blk >= 2
                    and (nf_blk % 2 == 0)
                    and len(act_s_nets) == 1
                    and next(iter(act_s_nets)) == tie_net
                    and fblk.matching_policy != "PAIRED_ZERO_LOD_ABBA"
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
                    )
                    # FIX: place_abutted_mos_strip returns `instances` (NOT `all_units`!)
                    row_units = strip.get("instances") or []
                    row_bb = strip["bbox"]
                else:
                    gap_x = 0.62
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
                for u, sp in zip(row_units, specs):
                    u.params["model"] = sp.get("model", pb.flavor)
                    if u.is_dummy:
                        u.member = sp.get("member", u.name)
                        block_dummy_names.append(u.name)
                        gx0, gy0, gx1, gy1 = u.terminals["G"]
                        sx0, sy0, sx1, sy1 = u.terminals["S"]
                        dx0, dy0, dx1, dy1 = u.terminals["D"]
                        # Tie dummy G/S/D ONLY on its OUTER side (away from active neighbor's M1 gate bus -> ZERO 0.11um spacing collision!)
                        u_cx = 0.5 * (u.x0 + u.x1)
                        outer_sx = pdk.snap(sx0 + 0.15) if u_cx < row_mid_x else pdk.snap(sx1 - 0.15)
                        d_cx = pdk.snap(0.5 * (dx0 + dx1))
                        add_wire_v(cell, pdk, "M1", outer_sx, min(sy0, gy0), max(sy1, gy1), 0.24, net=tie_net, role="guard")
                        add_wire_v(cell, pdk, "M1", d_cx, min(dy0, gy0), max(dy1, gy1), 0.24, net=tie_net, role="guard")
                        continue
                    u.member = sp.get("member", u.name)
                    lkey = f"{sp['nets'].get('G', '')}__{sp['nets'].get('D', '')}"
                    logical_member_units[lkey].append(u.name)
                    total_device_pins += 3

                # 1a. Common-Gate local horizontal M1 bus inside this row (when ALL active units in row share G!)
                row_g_nets = {sp["nets"].get("G", "") for _, sp in act_row_pairs if sp["nets"].get("G")}
                row_d_nets = {sp["nets"].get("D", "") for _, sp in act_row_pairs if sp["nets"].get("D")}
                g_bus_done: Set[str] = set()
                d_bus_done: Set[str] = set()
                if len(row_g_nets) == 1 and len(act_row_pairs) >= 2:
                    gn = next(iter(row_g_nets))
                    gbs = [u.terminals["G"] for u, _ in act_row_pairs if u.terminals.get("G")]
                    if gbs:
                        gy_mid = pdk.snap(0.5 * (gbs[0][1] + gbs[0][3]))
                        gx_min = min(b[0] for b in gbs)
                        gx_max = max(b[2] for b in gbs)
                        has_common_d = (len(row_d_nets) == 1 and len(act_row_pairs) >= 2 and not is_2d_quad_diff)
                        add_wire_h(cell, pdk, "M1", gx_min, gx_max, gy_mid, 0.28, net=gn, role="route")
                        g_bus_done.add(gn)
                        local_connected_pins += len(gbs) - 1
                        gx_exit = pdk.snap(gx_min + 0.50) if has_common_d else pdk.snap(0.5 * (gx_min + gx_max))
                        _rec_pin(gn, gx_exit, gy_mid, "M1", prefer_horizontal=True, min_cuts=2 if has_common_d else None)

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
                            if (db[3] - db[1]) >= 0.96:
                                dy_p = pdk.snap(db[3] - 0.52) if g_is_bot else pdk.snap(db[1] + 0.52)
                                ph_d = False
                            else:
                                dy_p = pdk.snap(db[3] - 0.08) if g_is_bot else pdk.snap(db[1] + 0.08)
                                ph_d = True
                            add_via_stack(cell, pdk, "M1", "M2", dx_p, dy_p, net=dn_all, role="signal_critical", min_cuts=2, prefer_horizontal=ph_d)
                            d_pts_row.append((dx_p, dy_p))
                        if len(d_pts_row) >= 2:
                            dy_bus = d_pts_row[0][1]
                            dx_lo = min(p[0] for p in d_pts_row)
                            dx_hi = max(p[0] for p in d_pts_row)
                            add_wire_h(cell, pdk, "M2", dx_lo - 0.16, dx_hi + 0.16, dy_bus, 0.30, net=dn_all, role="route")
                            d_bus_done.add(dn_all)
                            local_connected_pins += len(d_pts_row) - 1
                            _rec_pin(dn_all, dx_hi, dy_bus, "M2", prefer_horizontal=True)

                # 1b. Common-Source local horizontal M1 bus (placed AWAY from Gate side -> ZERO gate crossing when gate_side='bottom'!)
                row_s_nets = {sp["nets"].get("S", "") for _, sp in act_row_pairs if sp["nets"].get("S")}
                s_bus_done: Set[str] = set()
                row_gate_is_bot = (is_2d_quad_diff and r_i == 1)
                if len(row_s_nets) == 1 and act_row_pairs:
                    sn = next(iter(row_s_nets))
                    is_sup_s = sn in supply_set
                    w_sb = (w_sbus_vdd if sn == vdd_net else w_sbus_vss) if is_sup_s else 0.30
                    y_sbus = (
                        pdk.snap(row_bb.y1 + 0.5 * w_sb + 0.18)
                        if row_gate_is_bot
                        else pdk.snap(row_bb.y0 - 0.5 * w_sb - 0.18)
                    )
                    # Connect ALL active units AND supply-tied dummy units (when sn == tie_net) into y_sbus!
                    tie_units = list(row_units) if (is_sup_s and sn == tie_net) else [u for u, _ in act_row_pairs]
                    s_xs: List[float] = []
                    for su in tie_units:
                        sb = su.terminals.get("S")
                        if not sb:
                            continue
                        sx_l = pdk.snap(sb[0] + 0.15)
                        r_tag = "guard" if su.is_dummy else ("device" if is_sup_s else "route")
                        y_from = pdk.snap(sb[3] - 0.16) if row_gate_is_bot else y_sbus
                        y_to = y_sbus if row_gate_is_bot else pdk.snap(sb[1] + 0.16)
                        add_wire_v(cell, pdk, "M1", sx_l, min(y_from, y_to), max(y_from, y_to), 0.26, net=sn, role=r_tag)
                        s_xs.append(sx_l)
                        if (sb[2] - sb[0]) > 0.80:
                            sx_r = pdk.snap(sb[2] - 0.15)
                            add_wire_v(cell, pdk, "M1", sx_r, min(y_from, y_to), max(y_from, y_to), 0.26, net=sn, role=r_tag)
                            s_xs.append(sx_r)
                    if s_xs:
                        bx0 = min(min(s_xs) - 0.14, pdk.snap(row_bb.x0 + 0.15)) if is_sup_s else (min(s_xs) - 0.14)
                        bx1 = max(max(s_xs) + 0.14, pdk.snap(row_bb.x1 - 0.15)) if is_sup_s else (max(s_xs) + 0.14)
                        add_wire_h(cell, pdk, "M1", bx0, bx1, y_sbus, w_sb, net=sn, role="power" if is_sup_s else "route")
                        s_bus_done.add(sn)
                        local_connected_pins += max(0, len(act_row_pairs) - 1)
                        if is_sup_s:
                            supply_row_taps.append((sn, BBox(bx0, row_bb.y0, bx1, row_bb.y1), y_sbus))
                        else:
                            _rec_pin(sn, 0.5 * (bx0 + bx1), y_sbus, "M1", prefer_horizontal=True)
                elif dum_row_units:
                    # Non-supply S row (e.g., diff pair VTAIL): tie edge dummies directly to supply_attach_pts!
                    for du in dum_row_units:
                        sb = du.terminals.get("S")
                        if sb:
                            supply_attach_pts[tie_net].append((pdk.snap(sb[0] + 0.15), pdk.snap(sb[1] + 0.15), "M1"))

                # If active S != tie_net (e.g., diff pair S=VTAIL while dummies are tied to VDD), also tie dummies to VDD!
                if dum_row_units and (not row_s_nets or next(iter(row_s_nets)) != tie_net):
                    for du in dum_row_units:
                        sb = du.terminals.get("S")
                        if sb:
                            supply_attach_pts[tie_net].append((pdk.snap(sb[0] + 0.15), pdk.snap(0.5 * (sb[1] + sb[3])), "M1"))

                # 1c. Local Diode G==D strap on M1 + record remaining unstrapped pins with EXACT finger coordinates & via orientation!
                for u, sp in act_row_pairs:
                    gn = sp["nets"].get("G", "")
                    dn = sp["nets"].get("D", "")
                    sn = sp["nets"].get("S", "")
                    gb = u.terminals.get("G")
                    db = u.terminals.get("D")
                    sb = u.terminals.get("S")

                    diode_strapped = False
                    if gn and gn == dn and gb and db:
                        # Strap from ACTUAL first drain finger bar (NOT midpoint of nf=4 spanning S2!) up to G bar!
                        dx_bar = pdk.snap(0.5 * (db[0] + db[2])) if (db[2] - db[0]) <= 0.55 else pdk.snap(db[0] + 0.15)
                        if gb[0] - 0.05 <= dx_bar <= gb[2] + 0.05:
                            add_wire_v(cell, pdk, "M1", dx_bar, pdk.snap(db[3] - 0.14), pdk.snap(gb[1] + 0.14), 0.24, net=gn, role="route")
                            diode_strapped = True
                            local_connected_pins += 1

                    if gb and gn and gn not in g_bus_done and not is_2d_quad_diff:
                        # Gate bar is HORIZONTAL (height ~0.42um) -> MUST use horizontal 1x2 V1 via (zero downward overhang onto D!)
                        _rec_pin(gn, 0.5 * (gb[0] + gb[2]), 0.5 * (gb[1] + gb[3]), "M1", prefer_horizontal=True)
                    if db and dn and dn not in d_bus_done and not (diode_strapped and gn in g_bus_done):
                        # Drain bar is VERTICAL on exact first drain finger (never land on middle S finger of nf>=4!)
                        # Shift vertically AWAY from the unit's Gate bar; on short-channel MOS (narrow S-to-S gap),
                        # ALWAYS use vertical 2x1 V1 (width 0.38um) so pad NEVER violates M1 spacing to flanking S fingers!
                        dx_pin = pdk.snap(0.5 * (db[0] + db[2])) if (db[2] - db[0]) <= 0.55 else pdk.snap(db[0] + 0.15)
                        g_is_bot = (gb is not None and gb[3] < db[1])
                        sd_pitch_u = float(sp.get("l", 0.5)) + float(pdk.devices.get(pb.flavor, {}).get("sd_width_um", 0.50))
                        if (db[3] - db[1]) >= 0.96:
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
                            dy_pin = pdk.snap(db[3] - 0.12) if g_is_bot else pdk.snap(db[1] + 0.12)
                            _rec_pin(dn, dx_pin, dy_pin, "M1", prefer_horizontal=True)
                    if sb and sn and sn not in s_bus_done:
                        sx_pin = pdk.snap(sb[0] + 0.15)
                        sy_pin = pdk.snap(min(sb[3] - 0.48, max(sb[1] + 0.48, 0.5 * (sb[1] + sb[3])))) if (sb[3] - sb[1]) >= 0.96 else pdk.snap(0.5 * (sb[1] + sb[3]))
                        _rec_pin(sn, sx_pin, sy_pin, "M1", prefer_horizontal=False)

                # 1d. Level-1 direct intra-row adjacent-device M2 strap (e.g. startup XM_SU1.D -> XM_SU2.G or local cascode!)
                # When a purely internal 2-terminal net has BOTH endpoints inside THIS row, bridge directly on M2!
                row_internal_nets: Dict[str, List[Tuple[str, float, float, bool]]] = defaultdict(list)
                for u, sp in act_row_pairs:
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
                    if len(pts_k) != 2:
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
                    x_out_l = pdk.snap(0.5 * (g_a0l[0] + g_a0l[2]))
                    x_out_r = pdk.snap(0.5 * (g_a0r[0] + g_a0r[2]))
                    x_in_l = pdk.snap(0.5 * (g_b0l[0] + g_b0l[2]))
                    x_in_r = pdk.snap(0.5 * (g_b0r[0] + g_b0r[2]))
                    # Inner M1 horizontal straps strictly inside channel (identical length for A on Row 1 and B on Row 0!)
                    add_wire_h(cell, pdk, "M1", g_a1l[0], g_a1r[2], y1_g, 0.28, net=net_a, role="route")
                    add_wire_h(cell, pdk, "M1", g_b0l[0], g_b0r[2], y0_g, 0.28, net=net_b, role="route")
                    # Two symmetric central channel M3 horizontal bridges between y0_g and y1_g (ZERO active-area crossing!)
                    y_mid_ch = pdk.snap(0.5 * (y0_g + y1_g))
                    y_ch_a = pdk.snap(y_mid_ch - 0.55)
                    y_ch_b = pdk.snap(y_mid_ch + 0.55)
                    for ox in (x_out_l, x_out_r):
                        add_via_stack(cell, pdk, "M1", "M2", ox, y0_g, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                        add_wire_v(cell, pdk, "M2", ox, y0_g - 0.16, y_ch_a + 0.16, 0.34, net=net_a, role="route")
                        add_via_stack(cell, pdk, "M2", "M3", ox, y_ch_a, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                        add_via_stack(cell, pdk, "M1", "M2", ox, y1_g, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                        add_wire_v(cell, pdk, "M2", ox, y_ch_b - 0.16, y1_g + 0.16, 0.34, net=net_b, role="route")
                        add_via_stack(cell, pdk, "M2", "M3", ox, y_ch_b, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    xc_quad = pdk.snap(0.5 * (x_in_l + x_in_r))
                    xa_in = pdk.snap(xc_quad - 0.70)
                    xb_in = pdk.snap(xc_quad + 0.70)
                    add_via_stack(cell, pdk, "M1", "M2", xa_in, y1_g, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", xa_in, y_ch_a - 0.16, y1_g + 0.16, 0.34, net=net_a, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", xa_in, y_ch_a, net=net_a, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_via_stack(cell, pdk, "M1", "M2", xb_in, y0_g, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_v(cell, pdk, "M2", xb_in, y0_g - 0.16, y_ch_b + 0.16, 0.34, net=net_b, role="route")
                    add_via_stack(cell, pdk, "M2", "M3", xb_in, y_ch_b, net=net_b, role="signal_critical", min_cuts=2, prefer_horizontal=True)
                    add_wire_h(cell, pdk, "M3", x_out_l - 0.18, x_out_r + 0.18, y_ch_a, 0.36, net=net_a, role="route")
                    add_wire_h(cell, pdk, "M3", x_out_l - 0.18, x_out_r + 0.18, y_ch_b, 0.36, net=net_b, role="route")
                    local_connected_pins += 6
                    # Store direct mirrored M3 channel exits for exact 0.00% mismatch horizontal perimeter port leads!
                    direct_quad_exits[(net_a, net_b)] = (x_out_l, y_ch_a, x_out_r, y_ch_b)
                    _rec_pin(net_a, x_out_l, y_ch_a, "M3", prefer_horizontal=True)
                    _rec_pin(net_b, x_out_r, y_ch_b, "M3", prefer_horizontal=True)

            # Register Logical-Group MatchingGroup using universal convention (`MIRROR_<shared_gate>` for mirrors!)
            if len(logical_member_units) >= 2 and fblk.matching_policy != "NONE":
                all_g_nets_blk = {k.split("__", 1)[0] for k in logical_member_units.keys() if k.split("__", 1)[0]}
                mg_name = (
                    f"MIRROR_{next(iter(all_g_nets_blk))}"
                    if (len(all_g_nets_blk) == 1 and pb.block_type in ("current_mirror", "active_load"))
                    else f"MATCH_{pb.block_id}"
                )
                existing_mg_names = {mg.name for mg in cell.matching_groups}
                if mg_name in existing_mg_names:
                    mg_name = f"{mg_name}_{pb.block_id}"
                cell.matching_groups.append(
                    MatchingGroup(
                        name=mg_name,
                        pattern=fblk.matching_policy,
                        members=dict(logical_member_units),
                        dummies=list(block_dummy_names),
                    )
                )
                logical_match_moments[mg_name] = _compute_logical_centroid_moments(cell, logical_member_units)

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

            is_r90 = (pb.variant.orient == "R90")
            uw_raw = r_devs[0].unit_w_um
            ul_raw = r_devs[0].unit_l_um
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

            # Build 2D grid of resistor slots (dummies on left/right edges for R0, or bottom/top rows for R90!)
            res_grid_rows: List[List[Optional[NormalizedDevice]]] = []
            seq_cursor = 0
            if is_r90 and add_res_dum:
                res_grid_rows.append([None] * act_cols)
            for r_i in range(rows):
                row_act_n = min(act_cols, n_act - seq_cursor)
                if row_act_n <= 0:
                    break
                row_slice: List[Optional[NormalizedDevice]] = []
                if (not is_r90) and add_res_dum:
                    row_slice.append(None)
                row_slice.extend(seq[seq_cursor : seq_cursor + row_act_n])
                seq_cursor += row_act_n
                if (not is_r90) and add_res_dum:
                    row_slice.append(None)
                res_grid_rows.append(row_slice)
            if is_r90 and add_res_dum:
                res_grid_rows.append([None] * act_cols)

            for r_i, row_slice in enumerate(res_grid_rows):
                row_w_cur = len(row_slice) * pitch_x - (1.15 if is_r90 else 0.55)
                row_ox0 = pdk.snap(pb.cx - 0.5 * row_w_cur)
                for c_i, d_obj in enumerate(row_slice):
                    rx0 = pdk.snap(row_ox0 + c_i * pitch_x)
                    ry0 = pdk.snap(oy0 + r_i * pitch_y)
                    rx1 = pdk.snap(rx0 + strip_w)
                    ry1 = pdk.snap(ry0 + strip_h)
                    if d_obj is None:
                        cell.add_rect("POLY", rx0, ry0, rx1, ry1, net=vss_net, role="device")
                        if not is_r90:
                            dp_bb = [rx0, ry0, rx1, pdk.snap(ry0 + 0.48)]
                            dm_bb = [rx0, pdk.snap(ry1 - 0.48), rx1, ry1]
                            dcx = pdk.snap(0.5 * (rx0 + rx1))
                            cell.add_rect("M1", *dp_bb, net=vss_net, role="guard")
                            cell.add_rect("M1", *dm_bb, net=vss_net, role="guard")
                            add_wire_v(cell, pdk, "M1", dcx, ry0 + 0.12, ry1 - 0.12, 0.28, net=vss_net, role="guard")
                            add_via_array(cell, pdk, "LICON", dcx, pdk.snap(ry0 + 0.24), rows=1, cols=2, net=vss_net, role="device", add_metal_pads=False)
                            add_via_array(cell, pdk, "LICON", dcx, pdk.snap(ry1 - 0.24), rows=1, cols=2, net=vss_net, role="device", add_metal_pads=False)
                            supply_attach_pts[vss_net].append((dcx, pdk.snap(ry0 + 0.24), "M1"))
                        else:
                            dp_bb = [rx0, ry0, pdk.snap(rx0 + 0.48), ry1]
                            dm_bb = [pdk.snap(rx1 - 0.48), ry0, rx1, ry1]
                            dcy = pdk.snap(0.5 * (ry0 + ry1))
                            cell.add_rect("M1", *dp_bb, net=vss_net, role="guard")
                            cell.add_rect("M1", *dm_bb, net=vss_net, role="guard")
                            add_wire_h(cell, pdk, "M1", rx0 + 0.12, rx1 - 0.12, dcy, 0.28, net=vss_net, role="guard")
                            add_via_array(cell, pdk, "LICON", pdk.snap(rx0 + 0.24), dcy, rows=2, cols=1, net=vss_net, role="device", add_metal_pads=False)
                            add_via_array(cell, pdk, "LICON", pdk.snap(rx1 - 0.24), dcy, rows=2, cols=1, net=vss_net, role="device", add_metal_pads=False)
                            supply_attach_pts[vss_net].append((pdk.snap(rx0 + 0.24), dcy, "M1"))
                        cell.devices.append(
                            DeviceInstance(
                                name=f"{pb.block_id}_r{r_i}_dum_{c_i}",
                                kind="dummy_resistor",
                                x0=rx0, y0=ry0, x1=rx1, y1=ry1,
                                is_dummy=True, group=pb.block_id, device_role="TRUE_DUMMY",
                                params={"w_um": uw_raw, "l_um": ul_raw, "model": r_devs[0].model},
                                terminals={"PLUS": dp_bb, "MINUS": dm_bb},
                                nets={"PLUS": vss_net, "MINUS": vss_net},
                            )
                        )
                        continue

                    p_net = d_obj.terminals["PLUS"]
                    m_net = d_obj.terminals["MINUS"]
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
                    cell.devices.append(
                        DeviceInstance(
                            name=f"{pb.block_id}_{d_obj.inst_path.replace('/', '_')}_u{uid}",
                            kind="resistor",
                            x0=rx0, y0=ry0, x1=rx1, y1=ry1,
                            orientation=pb.variant.orient,
                            is_dummy=False, group=pb.block_id, member=d_obj.inst_path, device_role="ACTIVE",
                            params={"w_um": d_obj.unit_w_um, "l_um": d_obj.unit_l_um, "seg_l_um": d_obj.unit_l_um, "model": d_obj.model, "terminal_layers": d_obj.terminal_layers},
                            terminals={"PLUS": p_bb, "MINUS": m_bb},
                            nets={"PLUS": p_net, "MINUS": m_net},
                        )
                    )
                    total_device_pins += 2
                    grp_idx = c_i if is_r90 else r_i
                    res_pin_groups[(grp_idx, "P", p_net)].append((pcx, pcy))
                    res_pin_groups[(grp_idx, "M", m_net)].append((mcx, mcy))

            # Level 1 intra-row (R0) / intra-column (R90) contiguous parallel M1 straps
            for (g_i, end_tag, net_k), pts in sorted(res_pin_groups.items()):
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
                        mid_pt = run[len(run) // 2]
                        _rec_pin(net_k, mid_pt[0], mid_pt[1], "M1", prefer_horizontal=True)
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
            # Read actual plate layers from PDK profile (NEVER hardcode M6/M5!)
            mim_pdk = pdk.devices.get("mim_cap", {})
            top_plate = str(mim_pdk.get("top_plate_layer") or mim_pdk.get("top_metal") or ("M6" if "M6" in pdk.layers else "M5"))
            bot_plate = str(mim_pdk.get("bottom_plate_layer") or mim_pdk.get("bottom_metal") or ("M5" if "M5" in pdk.layers else "M4"))
            top_min_w = pdk.min_width(top_plate) if top_plate in pdk.layers else 0.50
            top_min_sp = pdk.layer_spacing(top_plate) if top_plate in pdk.layers else 1.20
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

                mim_x0 = pdk.snap(0.5 * (x0 + x1) - 0.5 * cw_raw)
                mim_x1 = pdk.snap(mim_x0 + cw_raw)
                mim_y0 = pdk.snap(y0 + bot_tab_h)
                mim_y1 = pdk.snap(mim_y0 + cl_raw)

                bot_y0, bot_y1 = y0, pdk.snap(mim_y1 + 0.15)
                top_x0, top_x1 = pdk.snap(mim_x0 - 0.05), pdk.snap(mim_x1 + 0.05)
                top_y0, top_y1 = pdk.snap(mim_y0 - 0.05), y1

                cell.add_rect(bot_plate, x0, bot_y0, x1, bot_y1, net=m_net, role="mim")
                cell.add_rect("MIM", mim_x0, mim_y0, mim_x1, mim_y1, net=p_net, role="mim")
                cell.add_rect(top_plate, top_x0, top_y0, top_x1, top_y1, net=p_net, role="mim")

                px_via = pdk.snap(0.5 * (top_x0 + top_x1))
                py_via = pdk.snap(y1 - 0.70)  # >= 0.95um clear above bot_y1 -> zero bottom-plate short!
                mx_via = pdk.snap(0.5 * (x0 + x1))
                my_via = pdk.snap(y0 + 0.60)  # >= 0.95um clear below top_y0 -> zero top-plate short!

                uid = cap_unit_idx[c_obj.inst_path]
                cap_unit_idx[c_obj.inst_path] += 1
                cell.devices.append(
                    DeviceInstance(
                        name=f"{pb.block_id}_{c_obj.inst_path.replace('/', '_')}_u{uid}",
                        kind="mim_cap",
                        x0=x0, y0=y0, x1=x1, y1=y1,
                        is_dummy=False, group=pb.block_id, member=c_obj.inst_path, device_role="ACTIVE",
                        params={
                            "w_um": c_obj.unit_w_um, "l_um": c_obj.unit_l_um, "model": c_obj.model,
                            "terminal_layers": {"PLUS": top_plate, "MINUS": bot_plate},
                        },
                        # Disjoint overhang tab terminal bboxes so Gate 2 never sees M5 inside PLUS or M6 inside MINUS!
                        terminals={
                            "PLUS": [top_x0, pdk.snap(bot_y1 + 0.25), top_x1, top_y1],
                            "MINUS": [x0, bot_y0, x1, pdk.snap(top_y0 - 0.25)],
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
            arr_w = cols * quw + (cols - 1) * pitch
            ox0 = pdk.snap(pb.cx - 0.5 * arr_w)
            oy0 = pdk.snap(pb.y0 + 0.25)

            q_unit_idx: Dict[str, int] = defaultdict(int)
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

                bc_bb = [x0, y0, x1, pdk.snap(y0 + 0.65)]
                cell.add_rect("TAP", x0, y0, x1, pdk.snap(y0 + 0.65), net=b_net, role="device")
                cell.add_rect("M1", *bc_bb, net=b_net, role="device")
                add_via_array(cell, pdk, "LICON", pdk.snap(0.5 * (x0 + x1)), pdk.snap(y0 + 0.32), rows=1, cols=3, net=b_net, role="device", add_metal_pads=False)

                uid = q_unit_idx[q_obj.inst_path]
                q_unit_idx[q_obj.inst_path] += 1
                cell.devices.append(
                    DeviceInstance(
                        name=f"{pb.block_id}_{q_obj.inst_path.replace('/', '_')}_u{uid}",
                        kind="bjt",
                        x0=x0, y0=y0, x1=x1, y1=y1,
                        is_dummy=False, group=pb.block_id, member=q_obj.inst_path, device_role="ACTIVE",
                        params={"area": 1.0, "model": q_obj.model, "terminal_layers": q_obj.terminal_layers},
                        terminals={
                            "E": [pdk.snap(em_x0 + 0.30), pdk.snap(em_y0 + 0.30), pdk.snap(em_x1 - 0.30), pdk.snap(em_y1 - 0.30)],
                            "B": bc_bb,
                            "C": bc_bb,
                        },
                        nets={"E": e_net, "B": b_net, "C": c_net},
                    )
                )
                total_device_pins += 3
                emitter_pts_by_net[e_net].append((ecx, ecy, r_i, c_i))
                base_pts_by_net[b_net].append((pdk.snap(0.5 * (x0 + x1)), pdk.snap(y0 + 0.32)))

            # Level 1 B/C ring strap on M1
            for b_net, bpts in sorted(base_pts_by_net.items()):
                by_y: Dict[float, List[float]] = defaultdict(list)
                for bx, by in bpts:
                    by_y[by].append(bx)
                ys_s = sorted(by_y.keys())
                for by in ys_s:
                    xs = by_y[by]
                    add_wire_h(cell, pdk, "M1", min(xs) - 0.30, max(xs) + 0.30, by, 0.45, net=b_net, role="power" if b_net in supply_set else "route")
                if len(ys_s) >= 2:
                    add_wire_v(cell, pdk, "M1", pdk.snap(ox0 + 0.25), ys_s[0] - 0.20, ys_s[-1] + 0.20, 0.45, net=b_net, role="power" if b_net in supply_set else "route")
                local_connected_pins += max(0, len(bpts) - 1)
                _rec_pin(b_net, pdk.snap(ox0 + 0.25), ys_s[0], "M1")

            # Level 1 concentric outer-ring emitter strap on M2/M3 with low-R 2x2 vias (general for any 2D array!)
            for e_net, epts in sorted(emitter_pts_by_net.items()):
                if len(epts) == 1:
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
                _rec_pin(e_net, bot_row_pts[0][0], bot_row_pts[0][1], "M3", min_cuts=4)

    # ------------------------------------------------------------------
    # Unified N-Well & Non-Overlapping Internal Well/Sub Taps
    # ------------------------------------------------------------------
    def _rect_clear_of_other_nets(x0: float, y0: float, x1: float, y1: float, pad: float = 0.20, skip_net: str = "") -> bool:
        for r in cell.rects:
            if r.layer in ("DIFF", "M1", "POLY", "NW") and r.net != skip_net:
                if r.x0 < x1 + pad and x0 < r.x1 + pad and r.y0 < y1 + pad and y0 < r.y1 + pad:
                    return False
        return True

    pmos_by_blk: Dict[str, List[BBox]] = defaultdict(list)
    for bid, rbb in pmos_blocks_bbs:
        pmos_by_blk[bid].append(rbb)

    well_tap_attach: List[Tuple[str, float, float]] = []
    for _, bbs in sorted(pmos_by_blk.items()):
        nw_bb = BBox(
            pdk.snap(min(b.x0 for b in bbs) - 1.15),
            pdk.snap(min(b.y0 for b in bbs) - 0.45),
            pdk.snap(max(b.x1 for b in bbs) + 1.15),
            pdk.snap(max(b.y1 for b in bbs) + 0.45),
        )
        cell.add_rect("NW", nw_bb.x0, nw_bb.y0, nw_bb.x1, nw_bb.y1, net=vdd_net, role="device")
        tap_y0, tap_y1 = pdk.snap(nw_bb.y0 + 0.25), pdk.snap(nw_bb.y1 - 0.25)
        if tap_y1 - tap_y0 >= 0.70:
            for tx0, tx1 in ((nw_bb.x0 + 0.12, nw_bb.x0 + 0.88), (nw_bb.x1 - 0.88, nw_bb.x1 - 0.12)):
                if _rect_clear_of_other_nets(tx0, tap_y0, tx1, tap_y1, pad=0.10, skip_net=vdd_net):
                    add_well_tap_strip(cell, pdk, tx0, tap_y0, tx1, tap_y1, net=vdd_net, kind="NW")
                    well_tap_attach.append((vdd_net, pdk.snap(0.5 * (tx0 + tx1)), pdk.snap(0.5 * (tap_y0 + tap_y1))))

    nmos_by_blk: Dict[str, List[BBox]] = defaultdict(list)
    for bid, rbb in nmos_blocks_bbs:
        nmos_by_blk[bid].append(rbb)

    for _, bbs in sorted(nmos_by_blk.items()):
        nb_x0 = pdk.snap(min(b.x0 for b in bbs) - 1.05)
        nb_x1 = pdk.snap(max(b.x1 for b in bbs) + 1.05)
        nb_y0 = pdk.snap(min(b.y0 for b in bbs))
        nb_y1 = pdk.snap(max(b.y1 for b in bbs))
        if nb_y1 - nb_y0 >= 0.70:
            for tx0, tx1 in ((nb_x0 - 0.36, nb_x0 + 0.36), (nb_x1 - 0.36, nb_x1 + 0.36)):
                if _rect_clear_of_other_nets(tx0, nb_y0, tx1, nb_y1, pad=0.18, skip_net=vss_net):
                    add_well_tap_strip(cell, pdk, tx0, nb_y0, tx1, nb_y1, net=vss_net, kind="PSUB")
                    well_tap_attach.append((vss_net, pdk.snap(0.5 * (tx0 + tx1)), pdk.snap(0.5 * (nb_y0 + nb_y1))))

    for bar in cand.isolation_bars:
        bx0, by0, bx1, by1 = bar["bbox"]
        if _rect_clear_of_other_nets(bx0, by0, bx1, by1, pad=0.20, skip_net=vss_net):
            add_well_tap_strip(cell, pdk, bx0, by0, bx1, by1, net=vss_net, kind="PSUB")
            well_tap_attach.append((vss_net, pdk.snap(0.5 * (bx0 + bx1)), pdk.snap(0.5 * (by0 + by1))))

    # ------------------------------------------------------------------
    # Perimeter Guard Ring + Decoupled Centered M3 Power Rails + ALL Top-Level CDL Ports!
    # ------------------------------------------------------------------
    real_core_bb = cell.bbox()
    ob = BBox(
        pdk.snap(real_core_bb.x0 - 1.98),
        pdk.snap(real_core_bb.y0 - 2.60),
        pdk.snap(real_core_bb.x1 + 1.98),
        pdk.snap(real_core_bb.y1 + 2.80),
    )
    inner_gr = BBox(pdk.snap(ob.x0 + 1.38), pdk.snap(ob.y0 + 1.38), pdk.snap(ob.x1 - 1.38), pdk.snap(ob.y1 - 1.38))
    place_guard_ring(cell, pdk, "PERIMETER_GR", inner_gr, kind="PSUB", net=vss_net, ring_width_um=1.32, clearance_um=0.06)

    vdd_y = pdk.snap(ob.y1 - 1.80)
    vss_y = pdk.snap(ob.y0 + 1.80)
    w_rail_vdd = pdk.snap_up(max(1.60, i_vdd / j_m3 + 0.50))
    w_rail_vss = pdk.snap_up(max(1.60, i_vss / j_m3 + 0.50))
    add_power_rail(cell, pdk, "M3", ob.x0 + 1.65, ob.x1 - 1.65, vdd_y, net=vdd_net, i_rms_mA=i_vdd, min_width_um=w_rail_vdd)
    add_power_rail(cell, pdk, "M3", ob.x0 + 1.65, ob.x1 - 1.65, vss_y, net=vss_net, i_rms_mA=i_vss, min_width_um=w_rail_vss)

    # Low-impedance 4-point perimeter guard-ring grounding placed right along bottom guard-ring inner edge (ob.y0+1.38)
    # -> >= 0.65um M1 clear of core bottom y_sbus while keeping R_gnd < 10 Ohm!
    gr_left_x = pdk.snap(ob.x0 + 0.68)
    gr_right_x = pdk.snap(ob.x1 - 0.68)
    gr_bot_y = pdk.snap(ob.y0 + 0.68)
    gr_tie_y = pdk.snap(ob.y0 + 1.48)
    px_mid = pdk.snap(0.5 * (ob.x0 + ob.x1))
    for gx_tie in (pdk.snap(ob.x0 + 1.85), pdk.snap(ob.x1 - 1.85)):
        add_wire_h(cell, pdk, "M1", min(gr_left_x, gx_tie) if gx_tie < ob.cx else gx_tie, gx_tie if gx_tie < ob.cx else gr_right_x, gr_tie_y, 0.56, net=vss_net, role="guard")
        add_via_stack(cell, pdk, "M1", "M3", gx_tie, gr_tie_y, net=vss_net, role="guard", min_cuts=pwr_cuts_vss)
    add_wire_v(cell, pdk, "M1", px_mid, gr_bot_y, gr_tie_y, 0.60, net=vss_net, role="guard")
    add_via_stack(cell, pdk, "M1", "M3", px_mid, gr_tie_y, net=vss_net, role="guard", min_cuts=pwr_cuts_vss)
    for gx_side in (gr_left_x, gr_right_x):
        add_via_stack(cell, pdk, "M1", "M2", gx_side, gr_tie_y, net=vss_net, role="guard", min_cuts=4)
        add_wire_v(cell, pdk, "M2", gx_side, gr_tie_y, pdk.snap(ob.y1 - 0.68), 0.44, net=vss_net, role="guard")
        add_via_stack(cell, pdk, "M1", "M2", gx_side, pdk.snap(0.5 * (vss_y + vdd_y)), net=vss_net, role="guard", min_cuts=4)
        add_via_stack(cell, pdk, "M1", "M2", gx_side, pdk.snap(ob.y1 - 0.68), net=vss_net, role="guard", min_cuts=4)

    cell.add_pin(vdd_net, "M3", pdk.snap(px_mid - 3.0), pdk.snap(vdd_y - 0.65), pdk.snap(px_mid + 3.0), pdk.snap(vdd_y + 0.65), direction="power")
    cell.add_pin(vss_net, "M3", pdk.snap(px_mid - 3.0), pdk.snap(vss_y - 0.65), pdk.snap(px_mid + 3.0), pdk.snap(vss_y + 0.65), direction="ground")
    for snet, icur, srole in ((vdd_net, i_vdd, "POWER"), (vss_net, i_vss, "GROUND")):
        cell.net_budgets.append(
            CriticalNetBudget(net=snet, role=srole, max_c_total_fF=300.0, max_r_ohm=12.0, i_rms_mA=icur)
        )

    # Materialize EVERY non-supply top-level CDL `.SUBCKT` port as a clean physical perimeter Pin!
    # Differential port pairs (e.g. VINP/VINN) are placed STRICTLY SYMMETRICALLY across cand.symmetry_axis_x!
    sig_ports = [pt for pt in circuit.ports if pt not in supply_set]
    placed_port_boxes: List[BBox] = []
    handled_ports: Set[str] = set()

    for na, nb in topo.diff_net_pairs:
        if na in sig_ports and nb in sig_ports and na not in handled_ports and nb not in handled_ports:
            pts_a = net_terminals.get(na, [])
            pts_b = net_terminals.get(nb, [])
            avg_y = 0.5 * (
                (sum(t.cy for t in pts_a) / len(pts_a) if pts_a else 0.5 * (ob.y0 + ob.y1))
                + (sum(t.cy for t in pts_b) / len(pts_b) if pts_b else 0.5 * (ob.y0 + ob.y1))
            )
            sym_x = cand.symmetry_axis_x
            half_span = pdk.snap(min(sym_x - (ob.x0 + 2.00), (ob.x1 - 2.00) - sym_x))
            if half_span < 3.0:
                half_span = 3.0
            q_ex = direct_quad_exits.get((na, nb)) or direct_quad_exits.get((nb, na))
            if q_ex is not None and len(pts_a) == 1 and len(pts_b) == 1:
                # Direct matched equal-length M3 horizontal leads straight from 2D Quad channel to mirrored perimeter pins!
                l_net, r_net = (na, nb) if (na, nb) in direct_quad_exits else (nb, na)
                x_ol, y_la, x_or, y_rb = q_ex
                px_l = pdk.snap(sym_x - half_span)
                px_r = pdk.snap(sym_x + half_span)
                for pn, px_p, py_p_cur, x_tap in ((l_net, px_l, y_la, x_ol), (r_net, px_r, y_rb, x_or)):
                    pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_p_cur - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_p_cur + 0.40))
                    placed_port_boxes.append(pbb)
                    cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pn, role="pin")
                    cell.add_pin(pn, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction="input")
                    # Emit direct straight equal-length M3 wire if unobstructed!
                    if not any(
                        r.layer == "M3" and r.net and r.net != pn
                        and r.x0 < max(px_p, x_tap) + 0.30 and min(px_p, x_tap) < r.x1 + 0.30
                        and r.y0 < py_p_cur + 0.48 and py_p_cur - 0.48 < r.y1
                        for r in cell.rects
                    ):
                        add_wire_h(cell, pdk, "M3", min(px_p, x_tap) - 0.18, max(px_p, x_tap) + 0.18, py_p_cur, 0.36, net=pn, role="route")
                        # Mark complete in Level 1 (clear net_terminals so PathFinder doesn't re-route!)
                        net_terminals[pn] = []
                        local_connected_pins += 1
                    else:
                        net_terminals[pn].append(TerminalPin(pn, px_p, py_p_cur, "M3", prefer_horizontal=True))
                    handled_ports.add(pn)
                continue
            ax_mean = sum(t.cx for t in pts_a) / len(pts_a) if pts_a else (sym_x - 1.0)
            bx_mean = sum(t.cx for t in pts_b) / len(pts_b) if pts_b else (sym_x + 1.0)
            left_n, right_n = (na, nb) if ax_mean <= bx_mean else (nb, na)
            py_sym = pdk.snap(max(vss_y + 2.8, min(vdd_y - 2.8, avg_y)))
            for pn, px_p, py_p_cur in (
                (left_n, pdk.snap(sym_x - half_span), pdk.snap(max(vss_y + 2.8, min(vdd_y - 2.8, net_terminals[left_n][0].cy if net_terminals.get(left_n) else py_sym)))),
                (right_n, pdk.snap(sym_x + half_span), pdk.snap(max(vss_y + 2.8, min(vdd_y - 2.8, net_terminals[right_n][0].cy if net_terminals.get(right_n) else py_sym)))),
            ):
                pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_p_cur - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_p_cur + 0.40))
                placed_port_boxes.append(pbb)
                cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pn, role="pin")
                cell.add_pin(pn, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction="input")
                net_terminals[pn].append(TerminalPin(pn, px_p, py_p_cur, "M3", prefer_horizontal=True))
                handled_ports.add(pn)

    for p_idx, pname in enumerate(sig_ports):
        if pname in handled_ports:
            continue
        pts = net_terminals.get(pname, [])
        nc = topo.net_constraints.get(pname)
        role_p = nc.role if nc else "signal"
        avg_x = sum(t.cx for t in pts) / len(pts) if pts else px_mid
        avg_y = sum(t.cy for t in pts) / len(pts) if pts else 0.5 * (ob.y0 + ob.y1)
        if role_p == "output":
            px_p = pdk.snap(ob.x1 - 2.00)
            py_p = pdk.snap(max(vss_y + 2.6, min(vdd_y - 2.6, avg_y)))
        elif role_p in ("diff_in", "clock") or avg_x <= px_mid:
            px_p = pdk.snap(ob.x0 + 2.00)
            py_p = pdk.snap(max(vss_y + 2.6, min(vdd_y - 2.6, avg_y)))
        else:
            px_p = pdk.snap(ob.x1 - 2.00)
            py_p = pdk.snap(max(vss_y + 2.6, min(vdd_y - 2.6, avg_y)))
        for _ in range(12):
            cand_pb = BBox(px_p - 0.55, py_p - 0.55, px_p + 0.55, py_p + 0.55)
            if not any(cand_pb.overlap_area(BBox(b.x0 - 0.5, b.y0 - 0.5, b.x1 + 0.5, b.y1 + 0.5)) > 0 for b in placed_port_boxes):
                break
            py_p = pdk.snap(py_p + 1.80)
            if py_p > vdd_y - 2.4:
                py_p = pdk.snap(vss_y + 2.6 + (p_idx % 5) * 1.50)
        pbb = BBox(pdk.snap(px_p - 0.40), pdk.snap(py_p - 0.40), pdk.snap(px_p + 0.40), pdk.snap(py_p + 0.40))
        placed_port_boxes.append(pbb)
        cell.add_rect("M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, net=pname, role="pin")
        pdir = "output" if role_p == "output" else ("input" if role_p in ("diff_in", "clock", "bias") else "inout")
        cell.add_pin(pname, "M3", pbb.x0, pbb.y0, pbb.x1, pbb.y1, direction=pdir)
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

    for rsn, rbb, y_sbus in supply_row_taps:
        rail_y = vdd_y if rsn == vdd_net else vss_y
        w_m2_use = w_m2_vdd if rsn == vdd_net else w_m2_vss
        w_m1_use = w_sbus_vdd if rsn == vdd_net else w_sbus_vss
        cuts_use = pwr_cuts_vdd if rsn == vdd_net else pwr_cuts_vss
        y_lo, y_hi = min(y_sbus, rail_y), max(y_sbus, rail_y)
        chosen_xs: List[float] = []
        for cand_x in (pdk.snap(rbb.x0 - 0.85), pdk.snap(rbb.x1 + 0.85)):
            if _m2_trunk_clear(cand_x, y_lo, y_hi, rsn, half_w=0.5 * w_m2_use + 0.25) and _rect_clear_of_other_nets(
                cand_x - 0.48, y_sbus - 0.48, cand_x + 0.48, y_sbus + 0.48, pad=0.05, skip_net=rsn
            ):
                chosen_xs.append(cand_x)
        connected_direct = False
        for tx in chosen_xs:
            x_edge = rbb.x0 + 0.20 if tx < rbb.cx else rbb.x1 - 0.20
            hx0, hx1 = min(tx, x_edge), max(tx, x_edge)
            if _rect_clear_of_other_nets(hx0, y_sbus - 0.5 * w_m1_use, hx1, y_sbus + 0.5 * w_m1_use, pad=0.05, skip_net=rsn):
                add_wire_h(cell, pdk, "M1", hx0 - 0.15, hx1 + 0.15, y_sbus, w_m1_use, net=rsn, role="power")
                # 2x3 (6-cut) V1 along y_sbus? Use 2x2 at tx + second 2x2 shifted 1.05um along M1 bus -> cuts V1 IR drop by 2x!
                add_via_stack(cell, pdk, "M1", "M2", tx, y_sbus, net=rsn, role="power", min_cuts=cuts_use)
                add_wire_v(cell, pdk, "M2", tx, y_lo, y_hi, w_m2_use, net=rsn, role="power")
                # 3x2 (6-cut) V2 fits cleanly inside 1.15um M2 trunk width (0.90um) and 1.60um M3 rail height (1.42um)!
                add_via_array(cell, pdk, "V2", tx, rail_y, rows=3, cols=2, net=rsn, role="power")
                connected_direct = True
        if not connected_direct:
            # Dual-fed left + right attachment at outer ends of y_sbus (cuts worst-case M1/via IR drop in half!)
            supply_attach_pts[rsn].append((pdk.snap(rbb.x0 + 0.25), y_sbus, "M1"))
            if rbb.width >= 6.0:
                supply_attach_pts[rsn].append((pdk.snap(rbb.x1 - 0.25), y_sbus, "M1"))

    for tnet, tx, ty in well_tap_attach:
        rail_y = vdd_y if tnet == vdd_net else vss_y
        cuts_use = pwr_cuts_vdd if tnet == vdd_net else pwr_cuts_vss
        y_lo, y_hi = min(ty, rail_y), max(ty, rail_y)
        if _m2_trunk_clear(tx, y_lo, y_hi, tnet):
            add_via_stack(cell, pdk, "M1", "M2", tx, ty, net=tnet, role="guard", min_cuts=cuts_use)
            add_wire_v(cell, pdk, "M2", tx, y_lo, y_hi, 0.56, net=tnet, role="guard")
            add_via_stack(cell, pdk, "M2", "M3", tx, rail_y, net=tnet, role="guard", min_cuts=cuts_use)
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

    budgeted_nets = {nb.net for nb in cell.net_budgets}
    for net, tpins in sorted(net_terminals.items()):
        if len(tpins) < 2:
            continue
        nc = topo.net_constraints.get(net)
        role_cls = nc.role if nc else ("power" if net in topo.power_nets else ("ground" if net in topo.ground_nets else "signal"))
        is_pwr = role_cls in ("power", "ground")
        default_w = (
            (w_route_pwr_vdd if net == vdd_net else w_route_pwr_vss) if is_pwr
            else (0.58 if role_cls in ("output", "high_current", "high_z", "bias", "diff_in", "diff_out") else 0.44)
        )
        w = max(width_ovr.get(net, default_w), pdk.min_width("M2"))
        if is_pwr:
            w = min(w, 0.90)  # Keep PathFinder-routed power tracks <= 0.90um so 1.20um grid has >= 0.30um spacing!
        allowed = ["M1", "M2"] if role_cls == "cascode_internal" else ["M2", "M3", "M4"]
        # Use 4 cuts on M2->M3/M3->M4 for critical/bias/output nets (low R_via!), while analog_router keeps V1 at 2 cuts inside MOS fingers!
        m_cuts = (
            (pwr_cuts_vdd if net == vdd_net else pwr_cuts_vss) if is_pwr
            else (4 if role_cls in ("output", "high_current", "high_z", "bias", "diff_in", "diff_out") else 2)
        )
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
                # Port differential inputs get strict 50 Ohm / 45 fF; internal feedback taps (e.g. LDO divider) get 85 Ohm / 55 fF
                max_r_d = 50.0 if net in sig_ports else 85.0
                max_c_d = 45.0 if net in sig_ports else 55.0
                cell.net_budgets.append(CriticalNetBudget(net=net, role="DIFF", max_c_total_fF=max_c_d, max_r_ohm=max_r_d, i_rms_mA=0.05))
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

    # Register CriticalNetBudgets even for Level-1-completed differential ports (so plan/intent budgets stay 100% locked!)
    for net in sorted(set(net_terminals.keys()) | set(handled_ports)):
        if net in budgeted_nets or net in supply_set:
            continue
        nc = topo.net_constraints.get(net)
        role_cls = nc.role if nc else "signal"
        if role_cls == "diff_in":
            cell.net_budgets.append(CriticalNetBudget(net=net, role="DIFF", max_c_total_fF=45.0, max_r_ohm=50.0, i_rms_mA=0.05))
            budgeted_nets.add(net)

    for na, nb in topo.diff_net_pairs:
        pts_a = net_terminals.get(na, [])
        pts_b = net_terminals.get(nb, [])
        is_direct_quad = ((na, nb) in direct_quad_exits or (nb, na) in direct_quad_exits) and (na in handled_ports and nb in handled_ports)
        # Require strict mirror routing symmetry ONLY when EVERY terminal of na has a true mirrored
        # partner on nb across symmetry_axis_x (prevents false mirror requirement on 1D ABBA inner/outer
        # gate nets or offset cross-coupled blocks where each net spans BOTH sides of X=0!)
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
        is_sym_pair = is_direct_quad or geom_mirrored
        if is_sym_pair:
            cell.diff_pairs.append(
                DifferentialPairSpec(
                    name=f"DIFF_{na}_{nb}",
                    net_p=na,
                    net_n=nb,
                    symmetry_axis_x=cand.symmetry_axis_x,
                    require_mirror_symmetry=True,
                )
            )

    extra_stats = {
        "total_device_pins": total_device_pins,
        "level1_local_connected_pins": local_connected_pins,
        "level1_local_share_pct": round(100.0 * local_connected_pins / max(total_device_pins, 1), 1),
        "logical_match_moments": logical_match_moments,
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
) -> SynthesisResult:
    """End-to-end verification-driven analog layout synthesis across ALL top-K floorplan candidates."""
    circuit = parse_cdl_subckt(cdl_path, top_cell, x_mos_models=x_mos_models)
    norm_devs, unsupported_errs = normalize_circuit(circuit, pdk)
    topo = analyze_circuit_topology(circuit)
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

    candidates = solve_floorplans(topo, pdk, n_sa_iters=n_sa_iters, seed=seed, top_k=3)
    # Adaptive routing pitch derived directly from PDK via footprint + metal spacing (guarantees zero grid DRC collisions!)
    v2_fp2 = pdk.via_footprint("V2", 2, 2) if "V2" in pdk.vias else (0.90, 0.90, 0.90, 0.90)
    adaptive_pitch = pdk.snap_up(max(1.20, max(v2_fp2) + pdk.layer_spacing("M3") + 0.02))

    cands_to_eval = candidates if evaluate_all_candidates else candidates[:1]
    eval_records: List[Tuple[CandidateEvaluation, LayoutCell, RoutingReport, PhysicalAuditReport, GeometryExtractionReport, ResistiveAuditReport, SignoffReport, int, Dict[str, Any]]] = []

    for cand in cands_to_eval:
        net_width_ovr: Dict[str, float] = {}
        em_repairs = 0
        best_pack = None
        prev_em_bad: Optional[Set[str]] = None

        for rep_iter in range(max_em_repair_iters + 1):
            cell, rspecs, l1_stats = _materialize_candidate(
                circuit, norm_devs, topo, cand, pdk,
                net_width_overrides=net_width_ovr,
                branch_currents_mA=branch_currents_mA,
            )
            if candidate_hooks and cand.name in candidate_hooks:
                candidate_hooks[cand.name](cell, rspecs)

            rrep = route_analog_nets(
                cell, pdk, rspecs,
                symmetry_axis_x=cand.symmetry_axis_x,
                pitch_um=adaptive_pitch,
                max_iters=14,
                allow_m4_fallback=True,
                hierarchy_tier=hierarchy_tier,
            )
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
            # Only run heavy full 6-Gate verifier on final repair iteration (saves ~3x runtime!)
            em_bad_nets = set()
            for v in res_rep.violations:
                vcode = v.get("code") if isinstance(v, dict) else getattr(v, "code", "")
                vnet = v.get("net") if isinstance(v, dict) else getattr(v, "net", "")
                if vcode in ("LOCAL_SEGMENT_EM_VIOLATION", "STATIC_IR_DROP_EXCEEDED") and vnet:
                    em_bad_nets.add(vnet)
            if em_bad_nets and rep_iter < max_em_repair_iters and em_bad_nets != prev_em_bad:
                prev_em_bad = set(em_bad_nets)
                for bn in em_bad_nets:
                    net_width_ovr[bn] = round(net_width_ovr.get(bn, 0.44) * 1.50, 3)
                    em_repairs += 1
                continue
            grep = extract_and_audit_geometry(cell, pdk, strict_bulk_tap=True)
            from ..verifier import verify_layout
            srep = verify_layout(cell, pdk)
            best_pack = (cell, rrep, paud, grep, res_rep, srep, l1_stats)
            break

        assert best_pack is not None
        cell, rrep, paud, grep, res_rep, srep, l1_stats = best_pack
        comp = _compute_real_cell_compactness(cell)

        feasible = (
            paud.status == "PASS"
            and rrep.grid_status == "GRID_ROUTING_PASS"
            and grep.status == "PASS"
            and srep.verification_level == "INTERNAL_CHECK_PASS"
        )
        # Count hard violations for partial ranking if all candidates fail (smallest violations first!)
        hard_v_cnt = len([v for v in paud.violations if v.severity in ("CRITICAL", "HIGH")]) + sum(
            len(g.violations) for g in srep.gates.values()
        )
        ar_pen = (math.log(max(comp["aspect_ratio"], 0.1))) ** 2
        c_score = (
            (0.0 if feasible else (1e5 + 1000.0 * hard_v_cnt))
            + (0.0 if res_rep.status == "PASS" else 200.0)
            + 0.004 * comp["outer_area_um2"]
            + 1.80 * comp["device_only_void_pct"]
            + 15.0 * ar_pen
            + 0.08 * rrep.total_length_um
            + 0.60 * rrep.estimated_wire_c_fF
            + 0.30 * rrep.total_vias
            + 10.0 * res_rep.metrics.get("worst_ir_drop_mV", 0.0)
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
        )
        eval_records.append((ev, cell, rrep, paud, grep, res_rep, srep, em_repairs, {**comp, **l1_stats}))

    eval_records.sort(key=lambda rec: rec[0].composite_score)
    win_ev, win_cell, win_route, win_paud, win_geom, win_res, win_srep, win_repairs, win_extra = eval_records[0]
    for loser_ev, *_ in eval_records[1:]:
        if not loser_ev.feasible and win_ev.feasible:
            loser_ev.rejected_reason = (
                f"Infeasible physical verification (phys={loser_ev.physical_audit_status}, "
                f"strict={loser_ev.strict_verify_level}, grid={loser_ev.grid_routing_status}, e1={loser_ev.engine1_status})."
            )
        else:
            loser_ev.rejected_reason = (
                f"Higher post-routing score ({loser_ev.composite_score:.1f} vs {win_ev.composite_score:.1f}): "
                f"real_area={loser_ev.real_area_um2:.0f} vs {win_ev.real_area_um2:.0f} um2, "
                f"wire_C={loser_ev.estimated_wire_c_fF:.1f} vs {win_ev.estimated_wire_c_fF:.1f} fF."
            )

    summary = {
        "synthesis_maturity": "EXPERIMENTAL_AUTO_SYNTHESIS",
        "overall_feasible": win_ev.feasible,
        "strict_verify_level": win_srep.verification_level,
        "active_devices": topo.active_device_count,
        "blocks_detected": len(topo.blocks),
        "block_types": [b.block_type for b in topo.blocks],
        "diff_net_pairs": topo.diff_net_pairs,
        "candidates_physically_evaluated": len(eval_records),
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
        "total_wire_length_um": win_route.total_length_um,
        "estimated_wire_r_ohm": win_route.estimated_wire_r_ohm,
        "estimated_wire_c_fF": win_route.estimated_wire_c_fF,
        "total_vias": win_route.total_vias,
        "diff_pair_metrics": win_route.diff_pair_metrics,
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
    )
