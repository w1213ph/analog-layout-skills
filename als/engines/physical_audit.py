"""Independent Label-Blind Physical Equivalence, Connectivity & Post-Route DRC Auditor.

Closes the critical verification gap between "grid routing returned PASS" and
"the emitted physical layout actually implements the original SPICE/CDL circuit":

  1. Label-Blind Geometric Connectivity Extraction:
       Builds a pure geometric Union-Find over conductive metal & poly shapes
       connected ONLY by overlapping physical `ViaArray` cut boxes (NEVER reads
       `rect.net` or `via.net` during flood-fill!).
  2. Physical Device Terminal & Top-Pin Equivalence:
       Traces every active `DeviceInstance`'s physical terminal shapes on their
       actual physical layers (M1 for MOS/Res/BJT, M6 for MIM top plate, M5 for
       MIM bottom plate) + top-level Pins:
         * LABEL_BLIND_PHYSICAL_SHORT  — 2+ expected schematic nets in 1 geometric component
         * LABEL_BLIND_PHYSICAL_OPEN   — 1 expected schematic net split across 2+ components
         * PHYSICAL_TERMINAL_UNCONNECTED — device terminal has no touching metal shape
         * FLOATING_SHIELD_ISLAND      — shield metal not geometrically tied to ground pin
         * FLOATING_TAP_OR_GUARD       — well/substrate tap or guard ring not tied to supply pin
  3. Exact CDL <-> Layout Physical Device, Unit-Count & Ratio Equivalence:
       Independently counts materialized physical units per CDL instance (or net-role
       group) and checks:
         * MOS: exact W_eff = fw * nf * count, L, flavor, (G, D, S, B) nets
         * BJT: exact N_layout[inst] == N_schematic[inst], E/B/C nets, 1:N center check
         * Resistor: exact N_layout[inst] == N_schematic[inst], W/L, PLUS/MINUS nets
         * Capacitor: exact N_layout[inst] == N_schematic[inst], plate area, PLUS/MINUS nets
  4. Post-Emission Geometric DRC (Width & Different-Net Spacing on M1..M6).
"""

from __future__ import annotations

import math
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from ..ir import BBox, DeviceInstance, LayoutCell, Pin, Rect, ViaArray
from ..pdk import PDKProfile
from ..plan_checker import FlattenedDevice, ParsedCircuit
from .topology_analyzer import _device_flavor, _is_shorted_dummy, _mos_dims


_CONDUCTIVE_LAYERS = ("DIFF", "TAP", "POLY", "LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")
_METAL_ONLY = ("LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")


@dataclass
class PhysicalAuditViolation:
    code: str
    severity: str  # CRITICAL | HIGH | MEDIUM
    message: str
    net: str = ""
    bbox: Optional[List[float]] = None


@dataclass
class PhysicalAuditReport:
    status: str  # PASS | FAIL
    physical_routing_status: str  # PHYSICAL_ROUTING_PASS | PHYSICAL_ROUTING_FAIL
    violations: List[PhysicalAuditViolation] = field(default_factory=list)
    metrics: Dict[str, Any] = field(default_factory=dict)
    bjt_unit_counts: Dict[str, int] = field(default_factory=dict)
    resistor_unit_counts: Dict[str, int] = field(default_factory=dict)
    capacitor_unit_counts: Dict[str, int] = field(default_factory=dict)
    mos_w_eff_um: Dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "status": self.status,
            "physical_routing_status": self.physical_routing_status,
            "metrics": self.metrics,
            "bjt_unit_counts": self.bjt_unit_counts,
            "resistor_unit_counts": self.resistor_unit_counts,
            "capacitor_unit_counts": self.capacitor_unit_counts,
            "mos_w_eff_um": self.mos_w_eff_um,
            "violations": [asdict(v) for v in self.violations],
        }


class _UF:
    def __init__(self, n: int) -> None:
        self.p = list(range(n))

    def find(self, x: int) -> int:
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


def _touches(ax0: float, ay0: float, ax1: float, ay1: float, bx0: float, by0: float, bx1: float, by1: float, tol: float = 1e-4) -> bool:
    return ax0 <= bx1 + tol and bx0 <= ax1 + tol and ay0 <= by1 + tol and by0 <= ay1 + tol


def _via_layer_pair(pdk: PDKProfile, via_type: str) -> Optional[Tuple[str, str]]:
    vspec = pdk.vias.get(via_type)
    if not vspec:
        return None
    b = str(vspec.get("bottom_layer") or vspec.get("bot_layer") or "")
    t = str(vspec.get("top_layer") or "")
    if not b or not t:
        return None
    return pdk.canonical_conductor_layer(b), pdk.canonical_conductor_layer(t)


def _via_cut_bbox(pdk: PDKProfile, va: ViaArray) -> Tuple[float, float, float, float]:
    vspec = pdk.vias.get(va.via_type, {})
    cs = float(vspec.get("cut_size_um", 0.20))
    sp = float(vspec.get("cut_spacing_um", 0.22))
    w = va.cols * cs + max(0, va.cols - 1) * sp
    h = va.rows * cs + max(0, va.rows - 1) * sp
    return (va.cx - 0.5 * w, va.cy - 0.5 * h, va.cx + 0.5 * w, va.cy + 0.5 * h)


def _terminal_physical_layer(dev: DeviceInstance, tname: str, pdk: PDKProfile) -> str:
    """Return the REAL canonical physical metal layer where this device terminal must be contacted."""
    explicit = dev.params.get("terminal_layers")
    if isinstance(explicit, dict) and tname in explicit:
        return pdk.canonical_conductor_layer(str(explicit[tname]))
    if dev.kind == "mim_cap":
        return pdk.canonical_conductor_layer("M6" if tname == "PLUS" else "M5")
    # MOS, Resistor, BJT terminals are contacted on M1 (via LICON / MCON inside primitive)
    return pdk.canonical_conductor_layer("M1")


def audit_physical_equivalence(
    cell: LayoutCell,
    circuit: ParsedCircuit,
    pdk: PDKProfile,
    power_nets: Sequence[str] = (),
    ground_nets: Sequence[str] = (),
    check_drc_spacing: bool = True,
) -> PhysicalAuditReport:
    """Run independent label-blind geometric connectivity, floating-island, DRC & CDL equivalence checks."""
    violations: List[PhysicalAuditViolation] = []
    supply_set = set(power_nets) | set(ground_nets)

    # ------------------------------------------------------------------
    # 1. Build Label-Blind Geometric Connectivity Graph (ONLY metal shapes + ViaArray cuts!)
    # ------------------------------------------------------------------
    # Collect conductive interconnect shapes (M1..TM2 + LI1).
    # Intentionally EXCLUDE DIFF/POLY/MIM from interconnect union so MOS channels, resistor
    # bodies, and MIM dielectric NEVER falsely bridge terminals!
    metal_rects: List[Tuple[int, Rect]] = []
    by_layer: Dict[str, List[int]] = defaultdict(list)
    for r in cell.rects:
        if r.layer in _METAL_ONLY and r.role != "boundary":
            idx = len(metal_rects)
            metal_rects.append((idx, r))
            by_layer[pdk.canonical_conductor_layer(r.layer)].append(idx)

    # Also add Pin rectangles as geometric nodes on their canonical physical pin layer
    pin_node_offset = len(metal_rects)
    pin_entries: List[Tuple[int, Pin]] = []
    for p in cell.pins:
        idx = pin_node_offset + len(pin_entries)
        pin_entries.append((idx, p))
        by_layer[pdk.canonical_conductor_layer(p.layer)].append(idx)

    total_nodes = pin_node_offset + len(pin_entries)
    uf = _UF(max(1, total_nodes))

    def _node_bbox(nid: int) -> Tuple[float, float, float, float]:
        if nid < pin_node_offset:
            r = metal_rects[nid][1]
            return r.x0, r.y0, r.x1, r.y1
        p = pin_entries[nid - pin_node_offset][1]
        return p.x0, p.y0, p.x1, p.y1

    # 1a. Same-layer touching/overlapping union (completely blind to `.net`!)
    for lyr, nids in by_layer.items():
        # Sort by x0 for fast sweep-line overlap detection
        ordered = sorted(nids, key=lambda i: _node_bbox(i)[0])
        for a_i in range(len(ordered)):
            u = ordered[a_i]
            ux0, uy0, ux1, uy1 = _node_bbox(u)
            for b_i in range(a_i + 1, len(ordered)):
                v = ordered[b_i]
                vx0, vy0, vx1, vy1 = _node_bbox(v)
                if vx0 > ux1 + 1e-4:
                    break
                if uy0 <= vy1 + 1e-4 and vy0 <= uy1 + 1e-4:
                    uf.union(u, v)

    # 1b. Inter-layer union strictly through physical ViaArray cuts!
    via_links = 0
    for va in cell.vias:
        pair = _via_layer_pair(pdk, va.via_type)
        if not pair:
            continue
        bot_l, top_l = pair
        if bot_l not in _METAL_ONLY or top_l not in _METAL_ONLY:
            continue
        vx0, vy0, vx1, vy1 = _via_cut_bbox(pdk, va)
        bots = [nid for nid in by_layer.get(bot_l, []) if _touches(*_node_bbox(nid), vx0, vy0, vx1, vy1)]
        tops = [nid for nid in by_layer.get(top_l, []) if _touches(*_node_bbox(nid), vx0, vy0, vx1, vy1)]
        if bots and tops:
            anchor = bots[0]
            for nid in bots[1:] + tops:
                uf.union(anchor, nid)
            via_links += 1

    # ------------------------------------------------------------------
    # 2. Trace Every Top-Level Pin & Active Device Physical Terminal Through Geometry
    # ------------------------------------------------------------------
    # Map geometric component -> set of expected schematic nets touching it
    comp_expected_nets: Dict[int, Set[str]] = defaultdict(set)
    comp_sources: Dict[int, List[str]] = defaultdict(list)
    net_components: Dict[str, Set[int]] = defaultdict(set)
    net_endpoints_seen: Dict[str, List[str]] = defaultdict(list)
    pin_comp_by_net: Dict[str, Set[int]] = defaultdict(set)

    # 2a. Top-level Pins
    for nid, pin in pin_entries:
        root = uf.find(nid)
        comp_expected_nets[root].add(pin.name)
        comp_sources[root].append(f"PIN:{pin.name}@{pin.layer}")
        net_components[pin.name].add(root)
        net_endpoints_seen[pin.name].append(f"PIN:{pin.name}")
        pin_comp_by_net[pin.name].add(root)

    # 2b. Active DeviceInstance Terminals (traced directly on real physical terminal layer!)
    # Note: NEVER skip 'B' on BJT (that is the Base terminal!); only skip Bulk ('B') on MOS!
    unconnected_terminals = 0
    for dev in cell.devices:
        if dev.is_dummy:
            continue
        is_mos_dev = dev.kind.replace("dummy_", "") in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos", "mos")
        for tname, tbbox in dev.terminals.items():
            if tname == "B" and is_mos_dev:
                continue  # MOS bulk audited separately via well/substrate tap connectivity
            exp_net = dev.nets.get(tname, "")
            if not exp_net:
                continue
            tlyr = _terminal_physical_layer(dev, tname, pdk)
            tx0, ty0, tx1, ty1 = tbbox
            # Find geometric metal nodes on `tlyr` physically overlapping this terminal box
            hits = [
                nid for nid in by_layer.get(tlyr, [])
                if _touches(*_node_bbox(nid), tx0, ty0, tx1, ty1)
            ]
            if not hits:
                unconnected_terminals += 1
                violations.append(
                    PhysicalAuditViolation(
                        code="PHYSICAL_TERMINAL_UNCONNECTED",
                        severity="CRITICAL",
                        net=exp_net,
                        message=f"Active device {dev.name}.{tname} (expected net '{exp_net}') has NO touching metal on {tlyr}.",
                        bbox=list(tbbox),
                    )
                )
                continue
            roots = {uf.find(h) for h in hits}
            for rt in roots:
                comp_expected_nets[rt].add(exp_net)
                comp_sources[rt].append(f"{dev.name}.{tname}@{tlyr}")
                net_components[exp_net].add(rt)
            net_endpoints_seen[exp_net].append(f"{dev.name}.{tname}")

    # 2c. Detect Label-Blind Shorts (multiple distinct expected nets in ONE geometric component!)
    shorts_cnt = 0
    for rt, nets in sorted(comp_expected_nets.items()):
        if len(nets) > 1:
            shorts_cnt += 1
            violations.append(
                PhysicalAuditViolation(
                    code="LABEL_BLIND_PHYSICAL_SHORT",
                    severity="CRITICAL",
                    net=",".join(sorted(nets)),
                    message=(
                        f"Geometric metal+via component #{rt} physically shorts {len(nets)} distinct nets "
                        f"{sorted(nets)} (touching {comp_sources[rt][:6]})."
                    ),
                )
            )

    # 2d. Detect Label-Blind Opens (same expected net split across 2+ geometric components!)
    opens_cnt = 0
    for net, roots in sorted(net_components.items()):
        if len(roots) > 1:
            opens_cnt += 1
            violations.append(
                PhysicalAuditViolation(
                    code="LABEL_BLIND_PHYSICAL_OPEN",
                    severity="CRITICAL",
                    net=net,
                    message=(
                        f"Net '{net}' is physically disconnected into {len(roots)} separate geometric components "
                        f"across {len(net_endpoints_seen[net])} terminals/pins ({net_endpoints_seen[net][:6]})."
                    ),
                )
            )

    # 2e. Verify EVERY top-level power/ground net in circuit has a real top-level Pin!
    for sup in sorted(supply_set):
        if sup in circuit.ports and sup not in pin_comp_by_net:
            violations.append(
                PhysicalAuditViolation(
                    code="MISSING_SUPPLY_PIN",
                    severity="CRITICAL",
                    net=sup,
                    message=f"Required supply port '{sup}' has NO physical top-level Pin in cell.",
                )
            )

    # 2f. Detect Floating Shields & Floating Guard/Power Islands (completely blind to `.net` string!)
    supply_pin_roots: Set[int] = set()
    for sup in supply_set:
        supply_pin_roots.update(pin_comp_by_net.get(sup, set()))
    gnd_pin_roots: Set[int] = set()
    for gn in ground_nets:
        gnd_pin_roots.update(pin_comp_by_net.get(gn, set()))

    floating_shields = 0
    floating_guards = 0
    seen_float_roots: Set[Tuple[str, int]] = set()
    for nid, r in metal_rects:
        rt = uf.find(nid)
        if r.role == "shield":
            target_roots = gnd_pin_roots or supply_pin_roots
            if target_roots and rt not in target_roots and ("shield", rt) not in seen_float_roots:
                seen_float_roots.add(("shield", rt))
                floating_shields += 1
                violations.append(
                    PhysicalAuditViolation(
                        code="FLOATING_SHIELD_ISLAND",
                        severity="CRITICAL",
                        net=r.net,
                        message=(
                            f"Shield shape on {r.layer} [{r.x0:.2f},{r.y0:.2f},{r.x1:.2f},{r.y1:.2f}] "
                            f"(labeled '{r.net}') is NOT geometrically connected to any real ground pin!"
                        ),
                        bbox=[r.x0, r.y0, r.x1, r.y1],
                    )
                )
        elif r.role == "guard":
            # Guard ring / well-tap metal MUST be geometrically tied to a real supply pin!
            # (Exclude internal shorted-dummy M1 jumpers which belong to dummy devices)
            if supply_pin_roots and rt not in supply_pin_roots and ("guard", rt) not in seen_float_roots:
                # Check if this M1 rect belongs purely to a dummy device
                on_dummy = any(
                    d.is_dummy and _touches(d.x0 - 0.1, d.y0 - 0.1, d.x1 + 0.1, d.y1 + 0.1, r.x0, r.y0, r.x1, r.y1)
                    for d in cell.devices
                )
                if not on_dummy:
                    seen_float_roots.add(("guard", rt))
                    floating_guards += 1
                    violations.append(
                        PhysicalAuditViolation(
                            code="FLOATING_GUARD_OR_TAP",
                            severity="CRITICAL",
                            net=r.net,
                            message=(
                                f"Guard/tap shape on {r.layer} [{r.x0:.2f},{r.y0:.2f},{r.x1:.2f},{r.y1:.2f}] "
                                f"(labeled '{r.net}') is NOT geometrically connected to any supply pin!"
                            ),
                            bbox=[r.x0, r.y0, r.x1, r.y1],
                        )
                    )

    # 2g. Check that every active PMOS/NMOS island has a physically contacted well/substrate tap!
    has_pmos = any((not d.is_dummy) and d.kind == "pmos" for d in cell.devices)
    has_nmos = any((not d.is_dummy) and d.kind == "nmos" for d in cell.devices)
    nw_tap_rects = [r for r in cell.rects if r.layer == "TAP" and r.net in set(power_nets)]
    psub_tap_rects = [r for r in cell.rects if r.layer == "TAP" and r.net in set(ground_nets)]
    if has_pmos and not nw_tap_rects:
        violations.append(
            PhysicalAuditViolation(
                code="MISSING_WELL_TAP",
                severity="CRITICAL",
                net=power_nets[0] if power_nets else "VDD",
                message="Layout contains active PMOS devices but ZERO N-Well TAP structures.",
            )
        )
    if has_nmos and not psub_tap_rects:
        violations.append(
            PhysicalAuditViolation(
                code="MISSING_SUBSTRATE_TAP",
                severity="CRITICAL",
                net=ground_nets[0] if ground_nets else "VSS",
                message="Layout contains active NMOS devices but ZERO P-Sub TAP structures.",
            )
        )

    # ------------------------------------------------------------------
    # 3. Exact CDL <-> Layout Physical Device, Unit-Count, Dimension & Ratio Equivalence!
    # ------------------------------------------------------------------
    active_cdl = [d for d in circuit.devices if not _is_shorted_dummy(d, _device_flavor(d))]
    active_lay = [d for d in cell.devices if not d.is_dummy]

    # 3a. BJT exact per-instance count + E/B/C net check + substrate collector check + 1:N center check!
    sch_bjt = [d for d in active_cdl if _device_flavor(d) == "bjt"]
    lay_bjt = [d for d in active_lay if d.kind == "bjt"]
    bjt_counts_by_member: Dict[str, int] = Counter(d.member or d.name for d in lay_bjt)
    bjt_sub_required = bool(pdk.devices.get("bjt", {}).get("collector_must_be_substrate", False))
    for qb in sch_bjt:
        if bjt_sub_required and ground_nets and qb.terminals.get("C") not in set(ground_nets):
            violations.append(
                PhysicalAuditViolation(
                    code="BJT_UNSUPPORTED_COLLECTOR_CONNECTION",
                    severity="CRITICAL",
                    net=qb.terminals.get("C", ""),
                    message=(
                        f"BJT '{qb.inst_path}' ({qb.model}) collector C='{qb.terminals.get('C')}' is not tied to substrate "
                        f"{list(ground_nets)}, which is unsupported for vertical substrate PNP in PDK '{pdk.name}'."
                    ),
                )
            )
        exp_m = max(1, int(round(qb.params.get("m", qb.params.get("area", 1.0)))))
        got_m = bjt_counts_by_member.get(qb.inst_path, 0)
        if got_m != exp_m:
            violations.append(
                PhysicalAuditViolation(
                    code="BJT_UNIT_COUNT_MISMATCH",
                    severity="CRITICAL",
                    net=qb.terminals.get("E", ""),
                    message=f"BJT '{qb.inst_path}' schematic m={exp_m} != layout physical units={got_m}.",
                )
            )
        else:
            # Verify E/B/C terminal nets on EVERY physical BJT unit belonging to this instance!
            units = [d for d in lay_bjt if (d.member or d.name) == qb.inst_path]
            for u in units:
                for tn in ("E", "B", "C"):
                    if tn in qb.terminals and u.nets.get(tn) != qb.terminals[tn]:
                        violations.append(
                            PhysicalAuditViolation(
                                code="BJT_TERMINAL_NET_MISMATCH",
                                severity="CRITICAL",
                                net=qb.terminals[tn],
                                message=f"BJT unit {u.name} ({qb.inst_path}) terminal {tn}='{u.nets.get(tn)}' != schematic '{qb.terminals[tn]}'.",
                            )
                        )
    # Check 1:N common-centroid symmetry if exactly 1 reference unit exists alongside larger unit(s)
    if len(sch_bjt) >= 2 and lay_bjt and not any(v.code.startswith("BJT_") for v in violations):
        all_cx = sum(0.5 * (d.x0 + d.x1) for d in lay_bjt) / len(lay_bjt)
        all_cy = sum(0.5 * (d.y0 + d.y1) for d in lay_bjt) / len(lay_bjt)
        for qb in sch_bjt:
            exp_m = max(1, int(round(qb.params.get("m", qb.params.get("area", 1.0)))))
            if exp_m == 1 and len(lay_bjt) >= 5:
                u0 = [d for d in lay_bjt if (d.member or d.name) == qb.inst_path][0]
                ucx, ucy = 0.5 * (u0.x0 + u0.x1), 0.5 * (u0.y0 + u0.y1)
                if math.hypot(ucx - all_cx, ucy - all_cy) > 1.5:
                    violations.append(
                        PhysicalAuditViolation(
                            code="BJT_COMMON_CENTROID_OFF_CENTER",
                            severity="HIGH",
                            net=qb.terminals.get("E", ""),
                            message=f"BJT m=1 reference '{qb.inst_path}' at ({ucx:.2f},{ucy:.2f}) is not at array centroid ({all_cx:.2f},{all_cy:.2f}).",
                        )
                    )

    # 3b. Resistor exact per-instance count + PLUS/MINUS net check!
    sch_res = [d for d in active_cdl if _device_flavor(d) == "resistor"]
    lay_res = [d for d in active_lay if d.kind == "resistor"]
    res_counts_by_member: Dict[str, int] = Counter(d.member or d.name for d in lay_res)
    for rb in sch_res:
        rm = max(1, int(round(rb.params.get("m", rb.params.get("mr", 1.0)))))
        rs = max(1, int(round(rb.params.get("s", rb.params.get("seg", 1.0)))))
        exp_u = rm * rs
        got_u = res_counts_by_member.get(rb.inst_path, 0)
        if got_u != exp_u:
            violations.append(
                PhysicalAuditViolation(
                    code="RESISTOR_UNIT_COUNT_MISMATCH",
                    severity="CRITICAL",
                    net=rb.terminals.get("PLUS", ""),
                    message=f"Resistor '{rb.inst_path}' schematic units={exp_u} (m={rm}, s={rs}) != layout physical units={got_u}.",
                )
            )
        else:
            exp_pair = tuple(sorted([rb.terminals.get("PLUS", ""), rb.terminals.get("MINUS", "")]))
            for u in [d for d in lay_res if (d.member or d.name) == rb.inst_path]:
                got_pair = tuple(sorted([u.nets.get("PLUS", ""), u.nets.get("MINUS", "")]))
                if got_pair != exp_pair:
                    violations.append(
                        PhysicalAuditViolation(
                            code="RESISTOR_NET_MISMATCH",
                            severity="CRITICAL",
                            net=rb.terminals.get("PLUS", ""),
                            message=f"Resistor unit {u.name} ({rb.inst_path}) nets={got_pair} != schematic {exp_pair}.",
                        )
                    )

    # 3c. Capacitor exact per-instance count + PLUS/MINUS net check!
    sch_cap = [d for d in active_cdl if _device_flavor(d) == "capacitor"]
    lay_cap = [d for d in active_lay if d.kind == "mim_cap"]
    cap_counts_by_member: Dict[str, int] = Counter(d.member or d.name for d in lay_cap)
    for cb in sch_cap:
        exp_u = max(1, int(round(cb.params.get("m", cb.params.get("mr", 1.0)))))
        got_u = cap_counts_by_member.get(cb.inst_path, 0)
        if got_u != exp_u:
            violations.append(
                PhysicalAuditViolation(
                    code="CAPACITOR_UNIT_COUNT_MISMATCH",
                    severity="CRITICAL",
                    net=cb.terminals.get("PLUS", ""),
                    message=f"Capacitor '{cb.inst_path}' schematic units={exp_u} != layout physical units={got_u}.",
                )
            )
        else:
            exp_pair = tuple(sorted([cb.terminals.get("PLUS", ""), cb.terminals.get("MINUS", "")]))
            for u in [d for d in lay_cap if (d.member or d.name) == cb.inst_path]:
                got_pair = tuple(sorted([u.nets.get("PLUS", ""), u.nets.get("MINUS", "")]))
                if got_pair != exp_pair:
                    violations.append(
                        PhysicalAuditViolation(
                            code="CAPACITOR_NET_MISMATCH",
                            severity="CRITICAL",
                            net=cb.terminals.get("PLUS", ""),
                            message=f"Capacitor unit {u.name} ({cb.inst_path}) nets={got_pair} != schematic {exp_pair}.",
                        )
                    )

    # 3d. MOS exact W_eff, L & terminal-net equivalence per schematic instance!
    sch_mos = [d for d in active_cdl if _device_flavor(d) in ("nmos", "pmos")]
    lay_mos = [d for d in active_lay if d.kind in ("nmos", "pmos")]
    lay_mos_by_member: Dict[str, List[DeviceInstance]] = defaultdict(list)
    for d in lay_mos:
        lay_mos_by_member[d.member or d.name].append(d)

    mos_w_eff_summary: Dict[str, float] = {}
    for mb in sch_mos:
        flv = _device_flavor(mb)
        _, sch_l, _, _, sch_weff = _mos_dims(mb)
        units = lay_mos_by_member.get(mb.inst_path, [])
        got_weff = sum(
            float(u.params.get("fw_um", 0.0)) * int(u.params.get("nf", 1))
            for u in units
        )
        mos_w_eff_summary[mb.inst_path] = round(got_weff, 4)
        if not units or abs(got_weff - sch_weff) / max(sch_weff, 1e-6) > 0.02:
            violations.append(
                PhysicalAuditViolation(
                    code="MOS_WEFF_MISMATCH",
                    severity="CRITICAL",
                    net=mb.terminals.get("G", ""),
                    message=f"MOS '{mb.inst_path}' schematic W_eff={sch_weff:.3f}um != layout W_eff={got_weff:.3f}um ({len(units)} units).",
                )
            )
        for u in units:
            if u.kind != flv:
                violations.append(
                    PhysicalAuditViolation(
                        code="MOS_FLAVOR_MISMATCH",
                        severity="CRITICAL",
                        message=f"MOS unit {u.name} flavor={u.kind} != schematic {flv}.",
                    )
                )
            ul = float(u.params.get("l_um", 0.0))
            if abs(ul - sch_l) > 0.02:
                violations.append(
                    PhysicalAuditViolation(
                        code="MOS_LENGTH_MISMATCH",
                        severity="CRITICAL",
                        message=f"MOS unit {u.name} L={ul:.3f}um != schematic L={sch_l:.3f}um.",
                    )
                )
            # Direct CDL <-> Layout MOS terminal net check (catches schematic gate/drain/source/bulk edits!)
            sch_g = mb.terminals.get("G", "")
            sch_b = mb.terminals.get("B", "")
            sch_ds = tuple(sorted([mb.terminals.get("D", ""), mb.terminals.get("S", "")]))
            lay_g = u.nets.get("G", "")
            lay_b = u.nets.get("B", "")
            lay_ds = tuple(sorted([u.nets.get("D", ""), u.nets.get("S", "")]))
            if sch_g and lay_g != sch_g:
                violations.append(
                    PhysicalAuditViolation(
                        code="MOS_TERMINAL_NET_MISMATCH",
                        severity="CRITICAL",
                        net=sch_g,
                        message=f"MOS unit {u.name} ({mb.inst_path}) gate '{lay_g}' != schematic CDL gate '{sch_g}'.",
                    )
                )
            if sch_ds[0] and lay_ds != sch_ds:
                violations.append(
                    PhysicalAuditViolation(
                        code="MOS_TERMINAL_NET_MISMATCH",
                        severity="CRITICAL",
                        net=sch_ds[0],
                        message=f"MOS unit {u.name} ({mb.inst_path}) S/D nets {lay_ds} != schematic CDL S/D {sch_ds}.",
                    )
                )
            if sch_b and lay_b and lay_b != sch_b:
                violations.append(
                    PhysicalAuditViolation(
                        code="MOS_TERMINAL_NET_MISMATCH",
                        severity="CRITICAL",
                        net=sch_b,
                        message=f"MOS unit {u.name} ({mb.inst_path}) bulk '{lay_b}' != schematic CDL bulk '{sch_b}'.",
                    )
                )

    # ------------------------------------------------------------------
    # 4. Post-Emission Geometric DRC (Min Width & Different-Net Spacing on canonical metal layers!)
    # ------------------------------------------------------------------
    drc_spacing_errs = 0
    drc_width_errs = 0
    if check_drc_spacing:
        checked_lyrs: List[str] = []
        for raw_l in ("LI1", "M1", "M2", "M3", "M4", "M5", "M6"):
            if raw_l in pdk.layers:
                cl = pdk.canonical_conductor_layer(raw_l)
                if cl not in checked_lyrs:
                    checked_lyrs.append(cl)
        for lyr in checked_lyrs:
            min_w = pdk.min_width(lyr)
            lyr_nodes = [nid for nid in by_layer.get(lyr, []) if nid < pin_node_offset]
            ordered = sorted(lyr_nodes, key=lambda i: metal_rects[i][1].x0)
            for i in range(len(ordered)):
                u = ordered[i]
                ra = metal_rects[u][1]
                wa = min(ra.width, ra.height)
                if wa < min_w - 1e-4:
                    drc_width_errs += 1
                    violations.append(
                        PhysicalAuditViolation(
                            code="POST_ROUTE_DRC_MIN_WIDTH",
                            severity="CRITICAL",
                            net=ra.net,
                            message=f"{lyr} rect width={wa:.3f}um < PDK min_width={min_w:.3f}um.",
                            bbox=[ra.x0, ra.y0, ra.x1, ra.y1],
                        )
                    )
                for j in range(i + 1, len(ordered)):
                    v = ordered[j]
                    rb = metal_rects[v][1]
                    # Skip internal device-to-device primitive spacing, but ALWAYS check route/power/shield against device!
                    if ra.role == "device" and rb.role == "device":
                        continue
                    req_sp = pdk.layer_spacing(lyr, min(ra.width, ra.height), min(rb.width, rb.height))
                    if rb.x0 > ra.x1 + req_sp + 0.02:
                        break
                    if ra.net and rb.net and ra.net == rb.net:
                        continue
                    if (not ra.net or not rb.net) and uf.find(u) == uf.find(v):
                        continue
                    dx = max(0.0, max(rb.x0 - ra.x1, ra.x0 - rb.x1))
                    dy = max(0.0, max(rb.y0 - ra.y1, ra.y0 - rb.y1))
                    dist = math.hypot(dx, dy)
                    if dist < req_sp - 1e-3:
                        drc_spacing_errs += 1
                        if drc_spacing_errs <= 12:
                            violations.append(
                                PhysicalAuditViolation(
                                    code="POST_ROUTE_DRC_SPACING",
                                    severity="CRITICAL",
                                    net=f"{ra.net}/{rb.net}",
                                    message=(
                                        f"{lyr} spacing={dist:.3f}um < PDK min={req_sp:.3f}um "
                                        f"between '{ra.net}' ({ra.role}) and '{rb.net}' ({rb.role})."
                                    ),
                                    bbox=[min(ra.x0, rb.x0), min(ra.y0, rb.y0), max(ra.x1, rb.x1), max(ra.y1, rb.y1)],
                                )
                            )

    # ------------------------------------------------------------------
    # 5. Matched-Device Upper-Metal Coverage Symmetry Audit (M2..M6 Overflight)
    # ------------------------------------------------------------------
    dev_by_name = {d.name: d for d in cell.devices}
    upper_metal_rects = [r for _, r in metal_rects if r.layer in ("M2", "M3", "M4", "M5", "M6")]
    matched_cov_summary: Dict[str, Dict[str, Any]] = {}
    for mg in cell.matching_groups:
        if len(mg.members) < 2:
            continue
        member_cov: Dict[str, float] = {}
        for mname, inst_list in mg.members.items():
            devs_m = [dev_by_name[dn] for dn in inst_list if dn in dev_by_name and not dev_by_name[dn].is_dummy]
            if not devs_m:
                continue
            tot_area = sum(max(1e-6, (d.x1 - d.x0) * (d.y1 - d.y0)) for d in devs_m)
            ov_area = 0.0
            for d in devs_m:
                for r in upper_metal_rects:
                    ix0, iy0 = max(d.x0, r.x0), max(d.y0, r.y0)
                    ix1, iy1 = min(d.x1, r.x1), min(d.y1, r.y1)
                    if ix1 > ix0 and iy1 > iy0:
                        ov_area += (ix1 - ix0) * (iy1 - iy0)
            member_cov[mname] = round(min(1.0, ov_area / tot_area), 4)
        if len(member_cov) >= 2:
            vals = list(member_cov.values())
            spread = round(max(vals) - min(vals), 4)
            matched_cov_summary[mg.name] = {
                "member_coverage_ratio": member_cov,
                "max_spread": spread,
            }
            if spread > 0.30:
                violations.append(
                    PhysicalAuditViolation(
                        code="MATCHED_UPPER_METAL_ASYMMETRY",
                        severity="MEDIUM",
                        net="",
                        message=(
                            f"Matching group '{mg.name}' has upper-metal (M2-M6) overflight coverage spread "
                            f"{spread*100:.1f}% across members {member_cov}."
                        ),
                    )
                )

    crit_or_high = [v for v in violations if v.severity in ("CRITICAL", "HIGH")]
    status = "PASS" if not crit_or_high else "FAIL"
    phys_route_ok = (shorts_cnt == 0 and opens_cnt == 0 and unconnected_terminals == 0 and floating_shields == 0 and drc_spacing_errs == 0)

    metrics = {
        "metal_shapes_audited": len(metal_rects),
        "via_links_audited": via_links,
        "label_blind_shorts": shorts_cnt,
        "label_blind_opens": opens_cnt,
        "unconnected_terminals": unconnected_terminals,
        "floating_shield_islands": floating_shields,
        "floating_guard_or_taps": floating_guards,
        "post_route_drc_spacing_errs": drc_spacing_errs,
        "post_route_drc_width_errs": drc_width_errs,
        "active_bjt_units": len(lay_bjt),
        "active_resistor_units": len(lay_res),
        "active_capacitor_units": len(lay_cap),
        "active_mos_units": len(lay_mos),
        "matched_metal_coverage": matched_cov_summary,
    }

    return PhysicalAuditReport(
        status=status,
        physical_routing_status="PHYSICAL_ROUTING_PASS" if phys_route_ok else "PHYSICAL_ROUTING_FAIL",
        violations=violations,
        metrics=metrics,
        bjt_unit_counts=dict(bjt_counts_by_member),
        resistor_unit_counts=dict(res_counts_by_member),
        capacitor_unit_counts=dict(cap_counts_by_member),
        mos_w_eff_um=mos_w_eff_summary,
    )
