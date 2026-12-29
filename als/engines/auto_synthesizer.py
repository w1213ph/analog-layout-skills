"""Closed-Loop General Analog Layout Auto-Synthesizer (Engines 3 -> 4 -> 5 + In-the-Loop Engines 1 & 2).

Takes ANY raw SPICE/CDL netlist (`cdl_path`, `top_cell`) + `PDKProfile` with ZERO
circuit-specific hardcoding and executes the full senior-engineer synthesis loop:

  1. Engine 3 (`analyze_circuit_topology`): Graph-based extraction of matching groups,
     ratios, S/D sharing, dummies, isolation walls, high-Z nets & power/GR policy.
  2. Engine 4 (`solve_floorplans`): Soft-module shape-curve 2D search across 3 distinct
     families (Symmetric Spine+Wings, Single-Side Passive Flow, 2D Slicing Interlock SA).
  3. Materializer: Instantiates real DRC-safe matched arrays (`place_abutted_mos_strip`,
     `place_common_centroid_ratio`, folded resistors, MIM banks, decoupled M3 power rails,
     continuous-contact M1/M2 perimeter Guard Ring & internal well/substrate taps).
  4. Engine 5 (`route_analog_nets`): PathFinder negotiated-congestion A* with M1-M3
     priority, mirror-symmetric differential pair co-routing & coaxial shielding.
  5. In-the-Loop Verification & Repair (Engines 1 & 2): Runs physical geometry extraction
     (`extract_and_audit_geometry`) + MNA resistive/EM/IR solver (`audit_resistive_networks`);
     if Engine 2 flags any local EM or IR violation, automatically widens the offending
     net and re-routes before scoring and selecting the best first-pass candidate!
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..ir import (
    BBox,
    CriticalNetBudget,
    DifferentialPairSpec,
    LayoutCell,
    MacroBox,
    MatchingGroup,
)
from ..pdk import PDKProfile
from ..plan_checker import ParsedCircuit, parse_cdl_subckt
from ..primitives import (
    add_mos_unit,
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
from .resistive_network import ResistiveAuditReport, audit_resistive_networks
from .topology_analyzer import FunctionalBlock, TopologyAnalysis, analyze_circuit_topology


@dataclass
class SynthesisResult:
    top_cell: str
    selected_candidate: str
    selected_family: str
    topology: TopologyAnalysis
    candidates: List[FloorplanCandidate]
    cell: LayoutCell
    routing: RoutingReport
    geometry_audit: GeometryExtractionReport
    resistive_audit: ResistiveAuditReport
    em_auto_repairs: int
    summary: Dict[str, Any]

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "top_cell": self.top_cell,
            "selected_candidate": self.selected_candidate,
            "selected_family": self.selected_family,
            "em_auto_repairs": self.em_auto_repairs,
            "summary": self.summary,
            "candidates": [c.to_dict() for c in self.candidates],
            "routing": self.routing.to_dict(),
            "geometry_audit": self.geometry_audit.to_dict(),
            "resistive_audit": self.resistive_audit.to_dict(),
        }


def _materialize_candidate(
    circuit: ParsedCircuit,
    topo: TopologyAnalysis,
    cand: FloorplanCandidate,
    pdk: PDKProfile,
    net_width_overrides: Optional[Dict[str, float]] = None,
) -> Tuple[LayoutCell, List[RoutingSpec]]:
    """Materialize a 2D Engine-4 FloorplanCandidate into real `LayoutCell` primitives + routing specs."""
    cell = LayoutCell(name=f"{circuit.top_cell}_{cand.family.lower()}", pdk_name=pdk.name)
    dev_map = {d.inst_path: d for d in circuit.devices}
    blk_map = {b.block_id: b for b in topo.blocks}
    supply_set = set(topo.power_nets) | set(topo.ground_nets)
    vdd_net = topo.power_nets[0] if topo.power_nets else "AVDD"
    vss_net = topo.ground_nets[0] if topo.ground_nets else "AVSS"

    # Collect physical terminal pins per net for Engine 5 routing
    net_terminals: Dict[str, List[TerminalPin]] = {}

    def _rec_pin(net: str, cx: float, cy: float, layer: str = "M1") -> None:
        if not net or net in supply_set:
            return
        net_terminals.setdefault(net, []).append(TerminalPin(net, pdk.snap(cx), pdk.snap(cy), layer))

    pmos_blocks_bbs: List[Tuple[str, BBox]] = []
    nmos_blocks_bbs: List[Tuple[str, BBox]] = []
    supply_row_taps: List[Tuple[str, BBox, float]] = []  # (net, row_bb, s_y_mid)

    for pb in cand.placed_blocks:
        base_id = pb.block_id.rsplit("_", 1)[0] if (pb.block_id.endswith(("_L", "_R")) and pb.block_id not in blk_map) else pb.block_id
        fblk = blk_map.get(base_id)
        if fblk is None:
            continue
        cell.macros.append(MacroBox(pb.block_id, pb.x0, pb.y0, pb.x1, pb.y1, domain=pb.well_domain.lower()))

        if pb.flavor in ("nmos", "pmos"):
            fw = float(fblk.unit_params.get("fw_um", 2.0))
            l_um = float(fblk.unit_params.get("l_um", 0.5))
            nf = max(1, int(round(fblk.unit_params.get("nf", 2))))
            # Map active circuit devices into symmetric ordered rows!
            act_devs = [dev_map[dn] for dn in pb.devices if dn in dev_map]
            if not act_devs:
                continue
            n_rows = max(1, min(pb.variant.rows, len(act_devs)))
            per_row = int(math.ceil(len(act_devs) / n_rows))
            uw, uh = mos_unit_footprint(pdk, pb.flavor, fw, l_um, nf)
            row_gap = 1.65
            tie_net = vdd_net if pb.flavor == "pmos" else vss_net
            row_y = pb.y0

            all_placed_names: List[str] = []
            member_names: Dict[str, List[str]] = {}
            for r_i in range(n_rows):
                chunk = act_devs[r_i * per_row : (r_i + 1) * per_row]
                if not chunk:
                    continue
                # Symmetrize 1D/2D order (e.g., ABBA / BAAB for diff pairs & active loads!)
                if len(chunk) == 2 and fblk.matching_policy in ("2D_COMMON_CENTROID", "PAIRED_ZERO_LOD_ABBA"):
                    # Place cleanly as 2 units or mirrored order on odd rows
                    if r_i % 2 == 1:
                        chunk = list(reversed(chunk))
                specs: List[Dict[str, Any]] = []
                if fblk.requires_dummies:
                    specs.append({
                        "name": f"{pb.block_id}_r{r_i}_dL",
                        "is_dummy": True,
                        "nets": {"S": tie_net, "D": tie_net, "G": tie_net, "B": tie_net},
                        "role": "TRUE_DUMMY",
                    })
                for idx_c, d_obj in enumerate(chunk):
                    t = dict(d_obj.terminals)
                    t.setdefault("B", tie_net)
                    # Determine if S/D sharing is legal with previous entry (same S net, active, same bulk!)
                    specs.append({
                        "name": f"{pb.block_id}_r{r_i}_{d_obj.inst_path.replace('/', '_')}_{idx_c}",
                        "is_dummy": False,
                        "nets": t,
                        "role": "ACTIVE",
                        "member": d_obj.inst_path,
                        "model": d_obj.model,
                    })
                if fblk.requires_dummies:
                    specs.append({
                        "name": f"{pb.block_id}_r{r_i}_dR",
                        "is_dummy": True,
                        "nets": {"S": tie_net, "D": tie_net, "G": tie_net, "B": tie_net},
                        "role": "TRUE_DUMMY",
                    })

                # Decide whether strip can share S/D cleanly (even nf>=2 + all active devices share same S net!)
                act_s_nets = {sp["nets"].get("S", "") for sp in specs if not sp["is_dummy"]}
                can_abut = (
                    fblk.sd_sharing
                    and nf >= 2
                    and (nf % 2 == 0)
                    and len(act_s_nets) == 1
                    and fblk.matching_policy != "PAIRED_ZERO_LOD_ABBA"
                )
                # Ensure abutting dummies tie to the SAME net as active S to satisfy Engine 1 pre-guard!
                if can_abut and next(iter(act_s_nets)) != tie_net:
                    can_abut = False

                if can_abut:
                    strip = place_abutted_mos_strip(
                        cell, pdk,
                        group_name=f"{pb.block_id}_r{r_i}",
                        kind=pb.flavor,
                        specs=specs,
                        center_x=pb.cx,
                        y0=row_y,
                        fw_um=fw,
                        l_um=l_um,
                        nf_per_unit=nf,
                        add_nwell=(pb.flavor == "pmos"),
                        domain="analog",
                    )
                    row_units = strip.get("all_units") or strip.get("units") or []
                    row_bb = strip["bbox"]
                else:
                    # Clean spaced row (symmetric STI break — preserves exact identical SA/SB for zero-LOD!)
                    gap_x = 0.72
                    tot_w = len(specs) * uw + max(0, len(specs) - 1) * gap_x
                    sx = pdk.snap(pb.cx - 0.5 * tot_w)
                    row_units = []
                    for sp in specs:
                        du = add_mos_unit(
                            cell, pdk, sp["name"], pb.flavor,
                            x0=sx, y0=row_y, fw_um=fw, l_um=l_um, nf=nf,
                            nets=sp["nets"], is_dummy=sp["is_dummy"],
                            add_nwell=(pb.flavor == "pmos"),
                            group=pb.block_id, device_role=sp["role"],
                        )
                        row_units.append(du)
                        sx = pdk.snap(sx + uw + gap_x)
                    row_bb = BBox(min(u.x0 for u in row_units), min(u.y0 for u in row_units),
                                  max(u.x1 for u in row_units), max(u.y1 for u in row_units))

                if pb.flavor == "pmos":
                    pmos_blocks_bbs.append((pb.block_id, row_bb))
                else:
                    nmos_blocks_bbs.append((pb.block_id, row_bb))

                # Record row-level supply S bus cleanly BELOW row_bb (never crosses D fingers even for nf=1!)
                row_supply_nets = {
                    sp["nets"].get("S", "")
                    for u, sp in zip(row_units, specs)
                    if (not u.is_dummy) and sp["nets"].get("S", "") in (vdd_net, vss_net)
                }
                for rsn in sorted(row_supply_nets):
                    s_units = [u for u, sp in zip(row_units, specs) if (not u.is_dummy) and sp["nets"].get("S", "") == rsn]
                    if s_units and s_units[0].terminals.get("S"):
                        # Place horizontal M1 S collection bar cleanly below diff_y0 so it NEVER touches D fingers!
                        y_sbus = pdk.snap(row_bb.y0 - 0.22)
                        s_xs: List[float] = []
                        for su in s_units:
                            sb = su.terminals.get("S")
                            if not sb:
                                continue
                            # Tap the leftmost S finger X (guaranteed S, never center D!) down to y_sbus
                            sx_tap = pdk.snap(sb[0] + 0.15)
                            add_wire_v(cell, pdk, "M1", sx_tap, y_sbus, pdk.snap(sb[1] + 0.14), 0.24, net=rsn, role="power")
                            s_xs.append(sx_tap)
                            if (sb[2] - sb[0]) > 0.80:
                                sx_tap_r = pdk.snap(sb[2] - 0.15)
                                add_wire_v(cell, pdk, "M1", sx_tap_r, y_sbus, pdk.snap(sb[1] + 0.14), 0.24, net=rsn, role="power")
                                s_xs.append(sx_tap_r)
                        if s_xs:
                            add_wire_h(cell, pdk, "M1", min(s_xs) - 0.12, max(s_xs) + 0.12, y_sbus, 0.24, net=rsn, role="power")
                            supply_row_taps.append((rsn, row_bb, y_sbus))

                # Record terminal pins for Engine 5 routing & tie supply S/B terminals cleanly!
                for u, sp in zip(row_units, specs):
                    if u.is_dummy:
                        # Short dummy G/D/S safely on M1 to tie_net
                        gx0, gy0, gx1, gy1 = u.terminals["G"]
                        sx0, sy0, sx1, sy1 = u.terminals["S"]
                        add_wire_v(cell, pdk, "M1", pdk.snap(0.5 * (sx0 + sx1)), min(sy0, gy0), max(sy1, gy1), 0.28, net=tie_net, role="guard")
                        continue
                    all_placed_names.append(u.name)
                    mem = sp.get("member", u.name)
                    member_names.setdefault(mem, []).append(u.name)
                    for tname in ("G", "D", "S"):
                        tnet = sp["nets"].get(tname, "")
                        tb = u.terminals.get(tname)
                        if tb and tnet:
                            _rec_pin(tnet, 0.5 * (tb[0] + tb[2]), 0.5 * (tb[1] + tb[3]), "M1")

                row_y = pdk.snap(row_bb.y1 + row_gap)

            if len(member_names) >= 2 and fblk.matching_policy != "NONE":
                cell.matching_groups.append(
                    MatchingGroup(
                        name=f"MATCH_{pb.block_id}",
                        pattern=fblk.matching_policy,
                        members=member_names,
                        dummies=[u.name for u in cell.devices if u.is_dummy and u.name.startswith(pb.block_id)],
                    )
                )

        elif pb.flavor == "resistor":
            # Place exact count of active + dummy resistor strips inside pb.bbox!
            r_devs = [dev_map[dn] for dn in pb.devices if dn in dev_map]
            n_act = max(1, int(fblk.unit_params.get("total_units", len(r_devs))))
            n_draw = n_act + (2 if fblk.requires_dummies else 0)
            rows, cols = max(1, pb.variant.rows), max(1, pb.variant.cols)
            sw = (pb.width - 0.8) / max(cols, 1)
            sh = (pb.height - 0.8) / max(rows, 1)
            idx_r = 0
            for r_i in range(rows):
                for c_i in range(cols):
                    if idx_r >= n_draw:
                        break
                    rx0 = pdk.snap(pb.x0 + 0.4 + c_i * sw)
                    ry0 = pdk.snap(pb.y0 + 0.4 + r_i * sh)
                    rx1 = pdk.snap(rx0 + max(0.6, sw - 0.5))
                    ry1 = pdk.snap(ry0 + max(0.8, sh - 0.6))
                    is_dum = fblk.requires_dummies and (idx_r == 0 or idx_r == n_draw - 1)
                    d_obj = None if is_dum else r_devs[min(max(0, idx_r - (1 if fblk.requires_dummies else 0)), len(r_devs) - 1)]
                    p_net = vss_net if is_dum else (d_obj.terminals.get("PLUS", vss_net) if d_obj else vss_net)
                    m_net = vss_net if is_dum else (d_obj.terminals.get("MINUS", vss_net) if d_obj else vss_net)
                    cell.add_rect("POLY", rx0, ry0, rx1, ry1, net="" if is_dum else p_net, role="device")
                    cell.add_rect("M1", rx0, ry0, rx1, pdk.snap(ry0 + 0.36), net=p_net, role="device")
                    cell.add_rect("M1", rx0, pdk.snap(ry1 - 0.36), rx1, ry1, net=m_net, role="device")
                    if not is_dum:
                        _rec_pin(p_net, 0.5 * (rx0 + rx1), ry0 + 0.18, "M1")
                        _rec_pin(m_net, 0.5 * (rx0 + rx1), ry1 - 0.18, "M1")
                    idx_r += 1

        elif pb.flavor == "capacitor":
            # Place compact MIM capacitor unit tiles (M5 bottom / M6 top) cleanly inside pb.bbox!
            c_devs = [dev_map[dn] for dn in pb.devices if dn in dev_map]
            p_net = c_devs[0].terminals.get("PLUS", "") if c_devs else (pb.nets[0] if pb.nets else "")
            m_net = c_devs[0].terminals.get("MINUS", "") if c_devs else (pb.nets[-1] if len(pb.nets) > 1 else "")
            rows, cols = max(1, pb.variant.rows), max(1, pb.variant.cols)
            cw = (pb.width - 1.0) / max(cols, 1)
            ch = (pb.height - 1.0) / max(rows, 1)
            for r_i in range(rows):
                for c_i in range(cols):
                    x0 = pdk.snap(pb.x0 + 0.5 + c_i * cw)
                    y0 = pdk.snap(pb.y0 + 0.5 + r_i * ch)
                    x1 = pdk.snap(x0 + max(1.5, cw - 1.2))
                    y1 = pdk.snap(y0 + max(1.5, ch - 1.2))
                    cell.add_rect("M5", x0, y0, x1, y1, net=m_net, role="mim")
                    cell.add_rect("MIM", pdk.snap(x0 + 0.3), pdk.snap(y0 + 0.3), pdk.snap(x1 - 0.3), pdk.snap(y1 - 0.3), net=p_net, role="mim")
                    cell.add_rect("M6", pdk.snap(x0 + 0.4), pdk.snap(y0 + 0.4), pdk.snap(x1 - 0.4), pdk.snap(y1 - 0.4), net=p_net, role="mim")
                    # Drop clean M3 landing taps near inner edge facing core
                    tx = pdk.snap(x0 + 0.6) if pb.wing_side == "right" else pdk.snap(x1 - 0.6)
                    _rec_pin(p_net, tx, pdk.snap(0.5 * (y0 + y1)), "M3")
                    _rec_pin(m_net, pdk.snap(0.5 * (x0 + x1)), pdk.snap(y0 + 0.6), "M3")

        elif pb.flavor == "bjt":
            # Place compact 2D common-centroid BJT array inside pb.bbox!
            q_devs = [dev_map[dn] for dn in pb.devices if dn in dev_map]
            rows, cols = max(1, pb.variant.rows), max(1, pb.variant.cols)
            qw = (pb.width - 0.8) / max(cols, 1)
            qh = (pb.height - 0.8) / max(rows, 1)
            center_rc = (rows // 2, cols // 2)
            for r_i in range(rows):
                for c_i in range(cols):
                    x0 = pdk.snap(pb.x0 + 0.4 + c_i * qw)
                    y0 = pdk.snap(pb.y0 + 0.4 + r_i * qh)
                    x1 = pdk.snap(x0 + max(2.0, qw - 0.8))
                    y1 = pdk.snap(y0 + max(2.0, qh - 0.8))
                    # Center unit = reference Q (ratio 1), outer ring = mirrored Q (ratio N)!
                    q_obj = q_devs[0] if ((r_i, c_i) == center_rc or len(q_devs) == 1) else q_devs[-1]
                    e_net = q_obj.terminals.get("E", "")
                    b_net = q_obj.terminals.get("B", vss_net)
                    cell.add_rect("DIFF", x0, y0, x1, y1, net=e_net, role="device")
                    cell.add_rect("M1", pdk.snap(x0 + 0.5), pdk.snap(y0 + 0.5), pdk.snap(x1 - 0.5), pdk.snap(y1 - 0.5), net=e_net, role="device")
                    _rec_pin(e_net, 0.5 * (x0 + x1), 0.5 * (y0 + y1), "M1")
                    _rec_pin(b_net, x0 + 0.25, y0 + 0.25, "M1")

    # ------------------------------------------------------------------
    # Per-Block Isolated N-Well + Non-Overlapping Internal Well/Substrate Taps + Decoupled M3 Rails + 1.4um Guard Ring!
    # ------------------------------------------------------------------
    def _rect_clear_of_devices(x0: float, y0: float, x1: float, y1: float, pad: float = 0.20, skip_net: str = "") -> bool:
        for r in cell.rects:
            if r.layer in ("DIFF", "M1", "POLY", "NW") and r.net != skip_net:
                if r.x0 < x1 + pad and x0 < r.x1 + pad and r.y0 < y1 + pad and y0 < r.y1 + pad:
                    return False
        return True

    pmos_by_blk: Dict[str, List[BBox]] = {}
    for bid, rbb in pmos_blocks_bbs:
        pmos_by_blk.setdefault(bid, []).append(rbb)

    nw_islands_bbs: List[BBox] = []
    for _, bbs in sorted(pmos_by_blk.items()):
        nw_bb = BBox(
            pdk.snap(min(b.x0 for b in bbs) - 1.25),
            pdk.snap(min(b.y0 for b in bbs) - 0.50),
            pdk.snap(max(b.x1 for b in bbs) + 1.25),
            pdk.snap(max(b.y1 for b in bbs) + 0.50),
        )
        nw_islands_bbs.append(nw_bb)
        cell.add_rect("NW", nw_bb.x0, nw_bb.y0, nw_bb.x1, nw_bb.y1, net=vdd_net, role="device")
        # Flanking dense N+ well taps bounded strictly inside this block's N-Well (collision-checked!)
        tap_y0, tap_y1 = pdk.snap(nw_bb.y0 + 0.30), pdk.snap(nw_bb.y1 - 0.30)
        if tap_y1 - tap_y0 >= 0.80:
            for tx0, tx1 in ((nw_bb.x0 + 0.15, nw_bb.x0 + 0.95), (nw_bb.x1 - 0.95, nw_bb.x1 - 0.15)):
                if _rect_clear_of_devices(tx0, tap_y0, tx1, tap_y1, pad=0.12, skip_net=vdd_net):
                    add_well_tap_strip(cell, pdk, tx0, tap_y0, tx1, tap_y1, net=vdd_net, kind="NW")

    nmos_by_blk: Dict[str, List[BBox]] = {}
    for bid, rbb in nmos_blocks_bbs:
        nmos_by_blk.setdefault(bid, []).append(rbb)

    for _, bbs in sorted(nmos_by_blk.items()):
        nb_x0 = pdk.snap(min(b.x0 for b in bbs) - 1.15)
        nb_x1 = pdk.snap(max(b.x1 for b in bbs) + 1.15)
        nb_y0 = pdk.snap(min(b.y0 for b in bbs))
        nb_y1 = pdk.snap(max(b.y1 for b in bbs))
        if nb_y1 - nb_y0 >= 0.80:
            for tx0, tx1 in ((nb_x0 - 0.40, nb_x0 + 0.40), (nb_x1 - 0.40, nb_x1 + 0.40)):
                if _rect_clear_of_devices(tx0, nb_y0, tx1, nb_y1, pad=0.18, skip_net=vss_net):
                    add_well_tap_strip(cell, pdk, tx0, nb_y0, tx1, nb_y1, net=vss_net, kind="PSUB")

    # Inter-stage substrate isolation bars emitted directly from Engine 4 (collision-checked against NW & devices!)
    for bar in cand.isolation_bars:
        bx0, by0, bx1, by1 = bar["bbox"]
        if _rect_clear_of_devices(bx0, by0, bx1, by1, pad=0.20, skip_net=vss_net):
            add_well_tap_strip(cell, pdk, bx0, by0, bx1, by1, net=vss_net, kind="PSUB")

    # Continuous-contact 1.4um Perimeter Guard Ring + Decoupled Wide Centered M3 Power Rails!
    # Derive outer envelope strictly OUTSIDE actual materialized devices + N-Wells + flanking taps (zero edge collision!)
    real_bb = cell.bbox()
    ob = BBox(
        pdk.snap(min(cand.outer_bbox.x0, real_bb.x0 - 2.40)),
        pdk.snap(min(cand.outer_bbox.y0, real_bb.y0 - 4.40)),
        pdk.snap(max(cand.outer_bbox.x1, real_bb.x1 + 2.40)),
        pdk.snap(max(cand.outer_bbox.y1, real_bb.y1 + 4.80)),
    )
    inner_gr = BBox(pdk.snap(ob.x0 + 1.50), pdk.snap(ob.y0 + 1.50), pdk.snap(ob.x1 - 1.50), pdk.snap(ob.y1 - 1.50))
    place_guard_ring(cell, pdk, "PERIMETER_GR", inner_gr, kind="PSUB", net=vss_net, ring_width_um=1.40, clearance_um=0.10)

    vdd_y = pdk.snap(ob.y1 - 2.60)
    vss_y = pdk.snap(ob.y0 + 2.60)
    add_power_rail(cell, pdk, "M3", ob.x0 + 1.80, ob.x1 - 1.80, vdd_y, net=vdd_net, i_rms_mA=2.0, min_width_um=2.00)
    add_power_rail(cell, pdk, "M3", ob.x0 + 1.80, ob.x1 - 1.80, vss_y, net=vss_net, i_rms_mA=2.0, min_width_um=2.00)

    # Symmetric centered top-level AVDD & AVSS pins (zero left/right single-sided feed gradient!)
    px_mid = cand.symmetry_axis_x
    cell.add_pin(vdd_net, "M3", pdk.snap(px_mid - 4.0), pdk.snap(vdd_y - 0.8), pdk.snap(px_mid + 4.0), pdk.snap(vdd_y + 0.8), direction="power")
    cell.add_pin(vss_net, "M3", pdk.snap(px_mid - 4.0), pdk.snap(vss_y - 0.8), pdk.snap(px_mid + 4.0), pdk.snap(vss_y + 0.8), direction="ground")

    # Dual-sided symmetric flanking M2 supply trunks outside active MOS columns (collision-checked against all devices!)
    def _m2_trunk_clear(tx: float, y_lo: float, y_hi: float, net_ok: str) -> bool:
        for dev in cell.devices:
            if dev.is_dummy:
                continue
            if dev.x0 - 0.50 < tx < dev.x1 + 0.50 and dev.y0 - 0.30 < y_hi and y_lo < dev.y1 + 0.30:
                return False
        for r in cell.rects:
            if r.layer == "M2" and r.net and r.net != net_ok:
                if r.x0 - 0.35 < tx + 0.25 and tx - 0.25 < r.x1 + 0.35 and r.y0 < y_hi and y_lo < r.y1:
                    return False
        return True

    for rsn, rbb, y_sbus in supply_row_taps:
        rail_y = vdd_y if rsn == vdd_net else vss_y
        y_lo, y_hi = min(y_sbus, rail_y), max(y_sbus, rail_y)
        # Try clean flanking trunks just outside rbb first; if another 2D block blocks straight M2 path, shift outward cleanly!
        chosen_xs: List[float] = []
        for cand_x in (pdk.snap(rbb.x0 - 0.80), pdk.snap(rbb.x1 + 0.80)):
            if _m2_trunk_clear(cand_x, y_lo, y_hi, rsn) and _rect_clear_of_devices(cand_x - 0.30, y_sbus - 0.18, cand_x + 0.30, y_sbus + 0.18, pad=0.05, skip_net=rsn):
                chosen_xs.append(cand_x)
        if not chosen_xs:
            # Fallback to unobstructed outer vertical power corridor inside guard ring!
            for cand_x in (pdk.snap(ob.x0 + 2.35), pdk.snap(ob.x1 - 2.35)):
                if _m2_trunk_clear(cand_x, y_lo, y_hi, rsn):
                    chosen_xs.append(cand_x)
                    break
        for tx in chosen_xs:
            # Connect y_sbus horizontally to tx on M1 (if direct) or M3 (if spanning another block)
            x_edge = rbb.x0 + 0.25 if tx < rbb.cx else rbb.x1 - 0.25
            hx0, hx1 = min(tx, x_edge), max(tx, x_edge)
            if _rect_clear_of_devices(hx0, y_sbus - 0.14, hx1, y_sbus + 0.14, pad=0.05, skip_net=rsn):
                add_wire_h(cell, pdk, "M1", hx0, hx1, y_sbus, 0.26, net=rsn, role="power")
                add_via_stack(cell, pdk, "M1", "M2", tx, y_sbus, net=rsn, role="power", min_cuts=2)
                add_wire_v(cell, pdk, "M2", tx, y_lo, y_hi, 0.44, net=rsn, role="power")
                add_via_stack(cell, pdk, "M2", "M3", tx, rail_y, net=rsn, role="power", min_cuts=4)
            else:
                # Lift directly at row edge on M1->M2->M3 and bridge cleanly on M3 over intervening blocks!
                add_via_stack(cell, pdk, "M1", "M3", x_edge, y_sbus, net=rsn, role="power", min_cuts=1)
                add_wire_h(cell, pdk, "M3", hx0, hx1, y_sbus, 0.44, net=rsn, role="power")
                add_via_stack(cell, pdk, "M2", "M3", tx, y_sbus, net=rsn, role="power", min_cuts=2)
                add_wire_v(cell, pdk, "M2", tx, y_lo, y_hi, 0.44, net=rsn, role="power")
                add_via_stack(cell, pdk, "M2", "M3", tx, rail_y, net=rsn, role="power", min_cuts=4)

    # Build Engine 5 RoutingSpecs + register CriticalNetBudgets & DiffPairs from Engine 3!
    width_ovr = net_width_overrides or {}
    routing_specs: List[RoutingSpec] = []
    for net, tpins in sorted(net_terminals.items()):
        nc = topo.net_constraints.get(net)
        role = nc.role if nc else "signal"
        w = max(width_ovr.get(net, 0.30), pdk.min_width("M2"))
        # Avoid M1 routing over dense MOS fingers: allow M2/M3 (and M4 fallback) for clean inter-block routes
        allowed = ["M2", "M3", "M4"]
        if nc and nc.role == "cascode_internal":
            allowed = ["M1", "M2"]
        routing_specs.append(
            RoutingSpec(
                net=net,
                terminals=tpins,
                width_um=w,
                priority=nc.hpwl_weight if nc else 1.0,
                allowed_layers=allowed,
                shield_net=nc.shield_net if (nc and nc.shield_requested) else None,
                diff_partner=nc.diff_partner if nc else None,
                min_cuts=2,
                role="route",
            )
        )
        if nc and nc.role in ("high_z", "diff_in", "diff_out", "output"):
            cell.net_budgets.append(
                CriticalNetBudget(
                    net=net,
                    role="DIFF" if "diff" in nc.role else ("HIGH_Z" if nc.role == "high_z" else "OUTPUT"),
                    max_c_total_fF=60.0,
                    max_r_ohm=80.0,
                    i_rms_mA=nc.estimated_current_mA,
                )
            )

    for na, nb in topo.diff_net_pairs:
        cell.diff_pairs.append(
            DifferentialPairSpec(
                name=f"DIFF_{na}_{nb}",
                net_p=na,
                net_n=nb,
                symmetry_axis_x=cand.symmetry_axis_x,
                require_mirror_symmetry=True,
            )
        )

    return cell, routing_specs


def synthesize_from_cdl(
    cdl_path: str | Path,
    top_cell: str,
    pdk: PDKProfile,
    n_sa_iters: int = 180,
    seed: int = 2026,
    max_em_repair_iters: int = 2,
    x_mos_models: Sequence[str] = ("n18_ckt", "p18_ckt", "n33_ckt", "p33_ckt"),
) -> SynthesisResult:
    """End-to-end first-pass synthesis for ANY unfamiliar analog circuit CDL/SPICE netlist!"""
    circuit = parse_cdl_subckt(cdl_path, top_cell, x_mos_models=x_mos_models)
    topo = analyze_circuit_topology(circuit)
    candidates = solve_floorplans(topo, pdk, n_sa_iters=n_sa_iters, seed=seed, top_k=3)
    winner = candidates[0]

    net_width_ovr: Dict[str, float] = {}
    em_repairs = 0
    best_cell: Optional[LayoutCell] = None
    best_route: Optional[RoutingReport] = None
    best_geom: Optional[GeometryExtractionReport] = None
    best_res: Optional[ResistiveAuditReport] = None

    for rep_iter in range(max_em_repair_iters + 1):
        cell, rspecs = _materialize_candidate(circuit, topo, winner, pdk, net_width_overrides=net_width_ovr)
        rrep = route_analog_nets(
            cell, pdk, rspecs,
            symmetry_axis_x=winner.symmetry_axis_x,
            pitch_um=0.95,
            max_iters=14,
            allow_m4_fallback=True,
        )
        grep = extract_and_audit_geometry(cell, pdk, strict_bulk_tap=False)
        res_rep = audit_resistive_networks(cell, pdk)

        best_cell, best_route, best_geom, best_res = cell, rrep, grep, res_rep

        # In-the-loop Engine 2 EM/IR auto-repair: widen any net flagged by MNA G*V=I!
        em_bad_nets = set()
        for v in res_rep.violations:
            vcode = v.get("code") if isinstance(v, dict) else getattr(v, "code", "")
            vnet = v.get("net") if isinstance(v, dict) else getattr(v, "net", "")
            if vcode in ("LOCAL_SEGMENT_EM_VIOLATION", "STATIC_IR_DROP_EXCEEDED") and vnet:
                em_bad_nets.add(vnet)
        if not em_bad_nets or rep_iter == max_em_repair_iters:
            break
        for bn in em_bad_nets:
            net_width_ovr[bn] = round(net_width_ovr.get(bn, 0.30) * 1.65, 3)
            em_repairs += 1

    assert best_cell is not None and best_route is not None and best_geom is not None and best_res is not None

    summary = {
        "active_devices": topo.active_device_count,
        "blocks_detected": len(topo.blocks),
        "block_types": [b.block_type for b in topo.blocks],
        "diff_net_pairs": topo.diff_net_pairs,
        "isomorphic_tile_groups": topo.isomorphic_tile_groups,
        "cascode_uncontacted_nodes": topo.cascode_uncontacted_nodes,
        "outer_width_um": round(winner.outer_bbox.width, 2),
        "outer_height_um": round(winner.outer_bbox.height, 2),
        "outer_area_um2": round(winner.outer_bbox.area, 1),
        "aspect_ratio": round(winner.metrics["aspect_ratio"], 3),
        "device_footprint_ratio_pct": round(winner.metrics["device_footprint_ratio_pct"], 2),
        "device_only_void_pct": round(winner.metrics["device_only_void_pct"], 2),
        "weighted_hpwl_um": round(winner.metrics["weighted_hpwl_um"], 2),
        "routing_status": best_route.status,
        "m1_to_m3_share_pct": best_route.m1_to_m3_share_pct,
        "total_vias": best_route.total_vias,
        "engine1_status": best_geom.status,
        "engine1_fingers": best_geom.metrics.get("extracted_fingers", 0),
        "engine1_sd_shares": best_geom.metrics.get("shared_sd_junctions", 0),
        "engine2_status": best_res.status,
        "engine2_worst_ir_mV": best_res.metrics.get("worst_ir_drop_mV", 0.0),
        "engine2_worst_em_ratio": best_res.metrics.get("worst_seg_em_ratio", 0.0),
    }

    return SynthesisResult(
        top_cell=top_cell,
        selected_candidate=winner.name,
        selected_family=winner.family,
        topology=topo,
        candidates=candidates,
        cell=best_cell,
        routing=best_route,
        geometry_audit=best_geom,
        resistive_audit=best_res,
        em_auto_repairs=em_repairs,
        summary=summary,
    )
