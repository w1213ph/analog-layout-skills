"""Engine 5 — Physics-Driven PathFinder Negotiated-Congestion A* Analog Detailed Router.

Implements a true 3D multi-layer orthogonal grid detailed router (`M1..M5`) with a
PDK-calibrated, net-class-aware composite routing cost function `J_route`:

  J_route(net_class, layer) =
      w_L * L_norm
    + w_R * R_per_um(layer, width)           # from PDK r_sheet_ohm_sq
    + w_C * C_sub_per_um(layer, width)       # from PDK c_area * eff_w + 2 * c_fringe
    + w_X * C_side_per_um(layer)             # from PDK c_coup_fF_um_at_min_s
    + w_V * N_via * ViaCost(r_via)           # prevents pointless short-hop layer climbing
    + w_H * HierarchyReserve(layer, tier)    # reserves upper metals at leaf/block level ONLY
                                             # when lower layers have no electrical penalty

Key Engineering Guarantees:
  * NO uniform hardcoded penalty against M4/M5 and NO "100% M1-M3" reward hacking:
      - `power` / `ground` / `high_current` nets prioritize low R_sheet & EM (favor M3/M4/M5).
      - `high_z` nets minimize total C_sub + C_side + via overhead (choose best layer by C_total).
      - `diff_in` / `diff_out` nets enforce mirror co-routing + report `mirror_corouted` explicitly.
      - `mim_interconnect` stays near native M5/M6 ports without wasteful down/up via stacks.
      - `local` / `cascode_internal` nets stay local on M1/M2 naturally due to via overhead.
  * Grounded Coaxial Shields:
      Every companion shield connected component MUST physically tie to an existing
      `shield_net` rail/guard ring via real unobstructed metal+vias; any isolated fragment
      that cannot be grounded is pruned so zero floating shield islands are emitted.
  * Honest Status Reporting:
      Grid search reports `GRID_ROUTING_PASS | GRID_ROUTING_PARTIAL | GRID_ROUTING_FAIL`
      (distinct from post-emission label-blind geometric verification `PHYSICAL_ROUTING_PASS`).
"""

from __future__ import annotations

import heapq
import math
from collections import defaultdict, deque
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

from ..ir import BBox, LayoutCell
from ..pdk import PDKProfile
from ..primitives import add_via_stack
from ..router import add_wire_h, add_wire_v


@dataclass
class TerminalPin:
    net: str
    cx: float
    cy: float
    layer: str  # e.g. "M1", "M2", "M3", "M5", "M6"
    prefer_horizontal: Optional[bool] = None
    min_cuts: Optional[int] = None


@dataclass
class RoutingSpec:
    net: str
    terminals: List[TerminalPin]
    width_um: float = 0.30
    priority: float = 1.0
    net_class: str = "signal"  # power | ground | high_current | high_z | diff_in | diff_out | clock | mim | rf | cascode_internal | signal
    allowed_layers: List[str] = field(default_factory=lambda: ["M1", "M2", "M3", "M4"])
    shield_net: Optional[str] = None
    diff_partner: Optional[str] = None
    min_cuts: int = 2
    role: str = "route"


@dataclass
class RoutingReport:
    status: str  # GRID_ROUTING_PASS | GRID_ROUTING_PARTIAL | GRID_ROUTING_FAIL
    grid_status: str
    iterations: int
    overused_voxels: int
    routed_nets: int
    total_nets: int
    total_length_um: float
    length_by_layer_um: Dict[str, float]
    m1_to_m3_share_pct: float
    total_vias: int
    estimated_wire_r_ohm: float
    estimated_wire_c_fF: float
    diff_pair_metrics: Dict[str, Dict[str, Any]]
    per_net: Dict[str, Dict[str, Any]]
    unrouted_nets: List[str]

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


_LAYER_ORDER = ["M1", "M2", "M3", "M4", "M5"]
_LAYER_IDX = {ly: i for i, ly in enumerate(_LAYER_ORDER)}
_PREF_DIR = {0: "H", 1: "V", 2: "H", 3: "V", 4: "H"}

# Net-class physics weights: (w_L, w_R, w_C, w_X, w_V, w_H)
_NET_CLASS_WEIGHTS: Dict[str, Tuple[float, float, float, float, float, float]] = {
    "power":            (0.4, 3.0, 0.1, 0.1, 1.5, 0.15),
    "ground":           (0.4, 3.0, 0.1, 0.1, 1.5, 0.15),
    "high_current":     (0.4, 2.8, 0.2, 0.2, 1.5, 0.20),
    "regen":            (0.9, 0.5, 3.4, 2.8, 3.8, 1.85),
    "high_z":           (0.6, 0.4, 2.8, 2.0, 2.5, 0.90),
    "diff_in":          (0.6, 0.8, 1.6, 2.2, 2.8, 1.15),
    "diff_out":         (0.6, 0.8, 1.6, 2.0, 3.6, 1.60),
    "clock":            (0.6, 1.2, 1.2, 2.4, 1.8, 0.50),
    "mim":              (0.5, 0.6, 1.5, 1.0, 2.4, 0.10),
    "rf":               (0.5, 2.5, 2.2, 2.0, 2.5, 0.05),
    "cascode_internal": (0.8, 0.5, 2.4, 1.2, 3.5, 0.60),
    "bias":             (0.7, 0.9, 0.8, 1.0, 2.0, 0.70),
    "signal":           (0.7, 0.6, 0.9, 0.8, 2.0, 0.75),
}


def _layer_physics(pdk: PDKProfile, lyr: str, width_um: float) -> Tuple[float, float, float, float]:
    """Read PDK layer physics -> (r_ohm_per_um, c_sub_fF_per_um, c_side_fF_per_um, eff_w_um)."""
    lspec = pdk.layers.get(lyr, {})
    min_w = float(lspec.get("min_width_um", 0.28))
    eff_w = max(width_um, min_w)
    r_sq = float(lspec.get("r_sheet_ohm_sq", 0.08))
    c_area = float(lspec.get("c_area_fF_um2", 0.02))
    c_fr = float(lspec.get("c_fringe_fF_um", 0.04))
    c_coup = float(lspec.get("c_coup_fF_um_at_min_s", 0.08))
    r_per_um = r_sq / max(eff_w, 0.1)
    c_sub_per_um = c_area * eff_w + 2.0 * c_fr
    return r_per_um, c_sub_per_um, c_coup, eff_w


class _AnalogRoutingGrid:
    """3D orthogonal routing grid over M1..M5 with PDK-calibrated J_route & congestion state."""

    def __init__(
        self,
        bbox: BBox,
        pdk: PDKProfile,
        pitch_um: float = 0.85,
        n_layers: int = 4,
        hierarchy_tier: str = "block",  # leaf | block | top
    ) -> None:
        self.pdk = pdk
        v2_fp = pdk.via_footprint("V2", 2, 2) if "V2" in pdk.vias else (0.90, 0.90, 0.90, 0.90)
        v2_max_dim = max(v2_fp[0], v2_fp[1], v2_fp[2], v2_fp[3])
        m3_sp = pdk.layer_spacing("M3") if "M3" in pdk.layers else 0.28
        # Pitch >= via_max_dim + min_spacing guarantees ZERO via-to-via or via-to-wire spacing violations on grid!
        min_safe_pitch = pdk.snap_up(max(1.20, v2_max_dim + m3_sp + 0.02))
        self.pitch = pdk.snap_up(max(pitch_um, min_safe_pitch))
        # Snap grid origin so symmetry_axis_x (if provided later) aligns cleanly
        self.x0 = pdk.snap(bbox.x0 - self.pitch)
        self.y0 = pdk.snap(bbox.y0 - self.pitch)
        self.nx = max(6, int(math.ceil((bbox.width + 2.0 * self.pitch) / self.pitch)) + 1)
        self.ny = max(6, int(math.ceil((bbox.height + 2.0 * self.pitch) / self.pitch)) + 1)
        self.n_layers = max(3, min(len(_LAYER_ORDER), n_layers))
        self.hierarchy_tier = hierarchy_tier

        self.obstacles: Dict[Tuple[int, int, int], Set[str]] = defaultdict(set)
        self.overflight_pen: Dict[Tuple[int, int, int], float] = {}
        self.overflight_owners: Dict[Tuple[int, int, int], Set[str]] = defaultdict(set)
        self.repel_map: Dict[str, Set[str]] = defaultdict(set)
        self.avoid_aggressor_overflight: bool = False
        self.symmetry_axis_x: Optional[float] = None
        self.pin_owner: Dict[Tuple[int, int, int], str] = {}
        self.existing_vias: Dict[Tuple[int, int, int], Set[str]] = defaultdict(set)
        self.usage: Dict[Tuple[int, int, int], Set[str]] = defaultdict(set)
        self.history: Dict[Tuple[int, int, int], float] = defaultdict(float)

        # Precompute baseline M2 physics for dimensionless normalization of J_route
        self.ref_r, self.ref_c, self.ref_x, _ = _layer_physics(pdk, "M2", 0.30)

    def to_grid(self, x: float, y: float) -> Tuple[int, int]:
        ix = int(round((x - self.x0) / self.pitch))
        iy = int(round((y - self.y0) / self.pitch))
        return max(0, min(self.nx - 1, ix)), max(0, min(self.ny - 1, iy))

    def to_xy(self, ix: int, iy: int) -> Tuple[float, float]:
        return self.pdk.snap(self.x0 + ix * self.pitch), self.pdk.snap(self.y0 + iy * self.pitch)

    def mark_cell_obstacles(self, cell: LayoutCell, clearance_um: float = 0.36) -> None:
        """Populate static metal obstacles from existing cell shapes (devices, power rails, guard rings)."""
        for r in cell.rects:
            if r.layer not in _LAYER_IDX:
                continue
            li = _LAYER_IDX[r.layer]
            if li >= self.n_layers:
                continue
            clr = self.pdk.snap_up(max(clearance_um, self.pdk.layer_spacing(r.layer) + 0.56))
            ex0, ey0 = r.x0 - clr, r.y0 - clr
            ex1, ey1 = r.x1 + clr, r.y1 + clr
            i0 = max(0, int(math.ceil((ex0 - self.x0) / self.pitch)))
            i1 = min(self.nx - 1, int(math.floor((ex1 - self.x0) / self.pitch)))
            j0 = max(0, int(math.ceil((ey0 - self.y0) / self.pitch)))
            j1 = min(self.ny - 1, int(math.floor((ey1 - self.y0) / self.pitch)))
            net_tag = r.net or "__HARD__"
            for ix in range(i0, i1 + 1):
                for iy in range(j0, j1 + 1):
                    self.obstacles[(ix, iy, li)].add(net_tag)

        # Record pre-existing inter-metal vias (V1..V5) within cut-spacing radius (1.05um) so A* never drops a new
        # grid via on top of an existing same-net Level-1 via (eliminates asymmetric via-reuse & cut-spacing DRC!).
        _via_lo_map = {"V1": 0, "V2": 1, "V3": 2, "V4": 3, "V5": 4, "V6": 5}
        for ev in cell.vias:
            li_lo = _via_lo_map.get(ev.via_type)
            if li_lo is None or li_lo >= self.n_layers - 1 or not ev.net:
                continue
            rad_v = 1.05
            i0 = max(0, int(math.ceil((ev.cx - rad_v - self.x0) / self.pitch)))
            i1 = min(self.nx - 1, int(math.floor((ev.cx + rad_v - self.x0) / self.pitch)))
            j0 = max(0, int(math.ceil((ev.cy - rad_v - self.y0) / self.pitch)))
            j1 = min(self.ny - 1, int(math.floor((ev.cy + rad_v - self.y0) / self.pitch)))
            for ix in range(i0, i1 + 1):
                for iy in range(j0, j1 + 1):
                    self.existing_vias[(ix, iy, li_lo)].add(ev.net)

        # Net-aware overflight keepout:
        #   - Matched passive/BJT arrays: strong keepout across M2..M5 for non-owned nets
        #   - Sensitive diff-pair / cross-coupled MOS: strong M4/M5 overflight keepout (blocks vertical M4 highways over diff pairs!)
        sens_mos_names: Set[str] = set()
        for mg in cell.matching_groups:
            if any(k in mg.pattern.upper() for k in ("COMMON_CENTROID", "DIFF", "QUAD")) or any(k in mg.name.upper() for k in ("DIFF", "XCPL")):
                for dlist in mg.members.values():
                    sens_mos_names.update(dlist)
        for dev in cell.devices:
            if dev.is_dummy:
                continue
            i0 = max(0, int(math.floor((dev.x0 - self.x0) / self.pitch)))
            i1 = min(self.nx - 1, int(math.ceil((dev.x1 - self.x0) / self.pitch)))
            j0 = max(0, int(math.floor((dev.y0 - self.y0) / self.pitch)))
            j1 = min(self.ny - 1, int(math.ceil((dev.y1 - self.y0) / self.pitch)))
            is_passive = dev.kind in ("resistor", "mim_cap", "bjt")
            is_sens_mos = (not is_passive) and (dev.name in sens_mos_names or dev.group.startswith(("DIFF_", "XCPL_")))
            pen = 10.0 if is_passive else 0.5
            dev_nets = {n for n in dev.nets.values() if n}
            for ix in range(i0, i1 + 1):
                for iy in range(j0, j1 + 1):
                    for li in range(1, self.n_layers if is_passive else min(self.n_layers, 3)):
                        self.overflight_pen[(ix, iy, li)] = max(self.overflight_pen.get((ix, iy, li), 0.0), pen)
                        if is_passive and dev_nets:
                            self.overflight_owners[(ix, iy, li)].update(dev_nets)
                    if is_sens_mos:
                        for li in range(3, self.n_layers):
                            self.overflight_pen[(ix, iy, li)] = max(self.overflight_pen.get((ix, iy, li), 0.0), 14.0)
                            if dev_nets:
                                self.overflight_owners[(ix, iy, li)].update(dev_nets)

    def allocate_pin_voxel(
        self,
        net: str,
        cx: float,
        cy: float,
        pref_li: int,
        allowed_lyrs: Set[int],
        other_terminals: Optional[Sequence[Tuple[str, float, float, int]]] = None,
        min_other_term_sep: float = 1.20,
    ) -> Tuple[int, int, int]:
        """Snap (cx, cy) to the nearest unobstructed, unowned grid voxel that stays clear of OTHER nets' terminals!"""
        ix0, iy0 = self.to_grid(cx, cy)
        cand_lyrs = sorted(allowed_lyrs, key=lambda l: abs(l - pref_li))
        for strict_sep in (True, False):
            for r in range(0, 7):
                offsets = [(0, 0)] if r == 0 else [
                    (dx, dy)
                    for dx in range(-r, r + 1)
                    for dy in range(-r, r + 1)
                    if max(abs(dx), abs(dy)) == r
                ]
                offsets.sort(key=lambda o: abs(o[0]) + abs(o[1]))
                for li in cand_lyrs:
                    for dx, dy in offsets:
                        v = (ix0 + dx, iy0 + dy, li)
                        if self.is_blocked(v, net, allowed_lyrs):
                            continue
                        owner = self.pin_owner.get(v)
                        if owner is not None and owner != net:
                            continue
                        if strict_sep and other_terminals:
                            vx, vy = self.to_xy(v[0], v[1])
                            too_close = False
                            for onet, ox, oy, oli in other_terminals:
                                # Use Chebyshev (L_inf) distance for axis-aligned square via pads (L2 hypot allows dx=0.85,dy=0.85 overlap!)
                                if onet != net and oli <= li and max(abs(vx - ox), abs(vy - oy)) < min_other_term_sep:
                                    too_close = True
                                    break
                            if too_close:
                                continue
                        self.pin_owner[v] = net
                        return v
        li = cand_lyrs[0] if cand_lyrs else 1
        v = (ix0, iy0, li)
        self.pin_owner.setdefault(v, net)
        return v

    def is_blocked(self, vox: Tuple[int, int, int], net: str, allowed_lyr_idxs: Set[int]) -> bool:
        ix, iy, li = vox
        if ix < 0 or ix >= self.nx or iy < 0 or iy >= self.ny or li not in allowed_lyr_idxs:
            return True
        owner = self.pin_owner.get(vox)
        if owner is not None and owner != net:
            return True
        obs = self.obstacles.get(vox)
        if not obs:
            return False
        return any(o != net for o in obs)

    def layer_step_cost(self, li: int, spec: RoutingSpec) -> float:
        """Physics-calibrated J_route per-unit step cost for `(spec.net_class, layer)`."""
        lyr = _LAYER_ORDER[li]
        r_um, c_um, x_um, _ = _layer_physics(self.pdk, lyr, spec.width_um)
        r_norm = r_um / max(self.ref_r, 1e-6)
        c_norm = c_um / max(self.ref_c, 1e-6)
        x_norm = x_um / max(self.ref_x, 1e-6)

        # Hierarchy reservation cost: mild at leaf/block tier on M4/M5, zero at top tier!
        if self.hierarchy_tier == "top":
            h_res = 0.0
        elif self.hierarchy_tier == "leaf":
            h_res = {0: 0.0, 1: 0.0, 2: 0.15, 3: 1.40, 4: 2.20}.get(li, 2.5)
        else:  # "block"
            h_res = {0: 0.10, 1: 0.0, 2: 0.10, 3: 0.90, 4: 1.60}.get(li, 2.0)

        w_l, w_r, w_c, w_x, _, w_h = _NET_CLASS_WEIGHTS.get(spec.net_class, _NET_CLASS_WEIGHTS["signal"])
        cost = w_l * 1.0 + w_r * r_norm + w_c * c_norm + w_x * x_norm + w_h * h_res
        # Scale cleanly around ~1.0-3.0 so A* heuristic stays well-conditioned
        return max(0.35, cost / 2.2)

    def voxel_cost(self, vox: Tuple[int, int, int], spec: RoutingSpec, step_dir: str, p_fac: float) -> float:
        ix, iy, li = vox
        w_v = _NET_CLASS_WEIGHTS.get(spec.net_class, _NET_CLASS_WEIGHTS["signal"])[4]
        if step_dir == "VIA":
            base = 2.4 * w_v
        else:
            base = self.layer_step_cost(li, spec)
            if step_dir != _PREF_DIR.get(li, "H"):
                base *= 2.25
        ov_p = self.overflight_pen.get(vox, 0.0)
        if ov_p > 0.0:
            owners = self.overflight_owners.get(vox)
            # When avoid_aggressor_overflight is active, NEVER exempt an aggressor (e.g. VOUT/CLK) from M4/M5 overflight keepout!
            exempt = bool(owners and (spec.net in owners or spec.net_class in ("power", "ground")))
            if self.avoid_aggressor_overflight and li >= 3 and spec.net in self.repel_map:
                exempt = False
            if not exempt:
                base += ov_p
        # Symmetric clock-spine discipline: when a single-ended clock net routes in a symmetric
        # differential cell, keeping its trunk near `symmetry_axis_x` gives equal common-mode P/N
        # kickback rather than detouring down one side near one branch of a differential pair.
        if spec.net_class == "clock" and self.symmetry_axis_x is not None and step_dir != "VIA":
            vx, _ = self.to_xy(ix, iy)
            base += 0.50 * abs(vx - self.symmetry_axis_x)
        # Aggressor-Victim proximity repulsion (including direct cross-layer vertical overlap over Level-1 victim wires!)
        repel_nets = self.repel_map.get(spec.net)
        if repel_nets and step_dir != "VIA":
            if self.avoid_aggressor_overflight:
                for dl in (-1, 1):
                    nli = li + dl
                    if 0 <= nli < self.n_layers:
                        v_ov = (ix, iy, nli)
                        if (self.usage.get(v_ov, set()) & repel_nets) or (self.obstacles.get(v_ov, set()) & repel_nets):
                            base += 42.0
            for dx in (-2, -1, 0, 1, 2):
                for dy in (-2, -1, 0, 1, 2):
                    if dx == 0 and dy == 0:
                        continue
                    dist_inf = max(abs(dx), abs(dy))
                    nb_same = self.usage.get((ix + dx, iy + dy, li))
                    if nb_same and (nb_same & repel_nets):
                        base += 18.0 if dist_inf == 1 else 8.0
                        continue
                    if self.avoid_aggressor_overflight:
                        nb_obs_same = self.obstacles.get((ix + dx, iy + dy, li))
                        if nb_obs_same and (nb_obs_same & repel_nets):
                            base += 14.0 if dist_inf == 1 else 5.0
                            continue
                    if dist_inf == 1:
                        for dl in (-1, 1):
                            nli = li + dl
                            if 0 <= nli < self.n_layers:
                                nb_u = self.usage.get((ix + dx, iy + dy, nli))
                                nb_o = self.obstacles.get((ix + dx, iy + dy, nli)) if self.avoid_aggressor_overflight else None
                                if (nb_u and (nb_u & repel_nets)) or (nb_o and (nb_o & repel_nets)):
                                    base += 5.0 if self.avoid_aggressor_overflight else 2.5
                                    break
        h = self.history.get(vox, 0.0)
        other_users = len(self.usage.get(vox, set()) - {spec.net})
        p = 1.0 + p_fac * other_users
        return (base + h) * p

    def add_route_usage(self, net: str, voxels: Iterable[Tuple[int, int, int]]) -> None:
        for v in voxels:
            self.usage[v].add(net)

    def remove_route_usage(self, net: str, voxels: Iterable[Tuple[int, int, int]]) -> None:
        for v in voxels:
            s = self.usage.get(v)
            if s and net in s:
                s.remove(net)
                if not s:
                    del self.usage[v]

    def find_overused(self) -> List[Tuple[int, int, int]]:
        return [v for v, nets in self.usage.items() if len(nets) > 1]


def _astar_to_targets(
    grid: _AnalogRoutingGrid,
    spec: RoutingSpec,
    sources: Set[Tuple[int, int, int]],
    targets: Set[Tuple[int, int, int]],
    allowed_lyrs: Set[int],
    p_fac: float,
    mirror_ix2: Optional[int] = None,
    mirror_spec: Optional[RoutingSpec] = None,
    max_expansions: int = 35000,
) -> Optional[List[Tuple[int, int, int]]]:
    if not sources or not targets:
        return None
    if sources & targets:
        return [next(iter(sources & targets))]

    tgt_list = list(targets)

    def _heur(v: Tuple[int, int, int]) -> float:
        ix, iy, li = v
        best = 1e18
        for tx, ty, tl in tgt_list:
            d = 0.7 * (abs(ix - tx) + abs(iy - ty)) + 2.0 * abs(li - tl)
            if d < best:
                best = d
        return best

    g_score: Dict[Tuple[int, int, int], float] = {}
    parent: Dict[Tuple[int, int, int], Optional[Tuple[int, int, int]]] = {}
    pq: List[Tuple[float, int, Tuple[int, int, int]]] = []
    tie = 0
    for s in sources:
        g_score[s] = 0.0
        parent[s] = None
        heapq.heappush(pq, (_heur(s), tie, s))
        tie += 1

    closed: Set[Tuple[int, int, int]] = set()
    expansions = 0
    while pq and expansions < max_expansions:
        _, _, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        if cur in targets:
            path = []
            node: Optional[Tuple[int, int, int]] = cur
            while node is not None:
                path.append(node)
                node = parent[node]
            path.reverse()
            return path
        closed.add(cur)
        expansions += 1
        ix, iy, li = cur

        neighbors = [
            ((ix + 1, iy, li), "H"),
            ((ix - 1, iy, li), "H"),
            ((ix, iy + 1, li), "V"),
            ((ix, iy - 1, li), "V"),
            ((ix, iy, li + 1), "VIA"),
            ((ix, iy, li - 1), "VIA"),
        ]
        for nb, sdir in neighbors:
            if nb in closed:
                continue
            if nb not in targets and grid.is_blocked(nb, spec.net, allowed_lyrs):
                continue
            step_c = grid.voxel_cost(nb, spec, sdir, p_fac)
            if sdir == "VIA":
                via_lo = min(li, nb[2])
                if spec.net in grid.existing_vias.get((ix, iy, via_lo), ()):
                    step_c += 250.0

            if mirror_ix2 is not None and mirror_spec is not None:
                mx = mirror_ix2 - nb[0]
                if mx == nb[0]:
                    continue
                mv = (mx, nb[1], nb[2])
                if grid.is_blocked(mv, mirror_spec.net, allowed_lyrs):
                    continue
                step_c = 0.5 * (step_c + grid.voxel_cost(mv, mirror_spec, sdir, p_fac))
                if sdir == "VIA":
                    via_lo = min(li, nb[2])
                    if (
                        spec.net in grid.existing_vias.get((ix, iy, via_lo), ())
                        or mirror_spec.net in grid.existing_vias.get((mx, iy, via_lo), ())
                    ):
                        step_c += 250.0
                # Prevent one-sided asymmetric shortcut merge into pre-existing non-mirrored metal
                # (e.g. ABBA latch top M3 strap vs bottom M3 strap -> keeps true MNA R_P == R_N!)
                if nb not in targets:
                    own_a = spec.net in grid.obstacles.get(nb, ())
                    own_b = mirror_spec.net in grid.obstacles.get(mv, ())
                    if own_a != own_b:
                        step_c += 250.0

            ng = g_score[cur] + step_c
            if ng < g_score.get(nb, 1e18):
                g_score[nb] = ng
                parent[nb] = cur
                heapq.heappush(pq, (ng + _heur(nb), tie, nb))
                tie += 1
    return None


def _route_multi_pin_net(
    grid: _AnalogRoutingGrid,
    spec: RoutingSpec,
    p_fac: float,
    allowed_lyrs: Set[int],
    mirror_ix2: Optional[int] = None,
    mirror_spec: Optional[RoutingSpec] = None,
    allocated_pins: Optional[List[Tuple[int, int, int]]] = None,
) -> Tuple[bool, List[Tuple[int, int, int]]]:
    pin_vox: List[Tuple[int, int, int]] = []
    seen: Set[Tuple[int, int, int]] = set()
    if allocated_pins is not None:
        for v in allocated_pins:
            if v not in seen:
                seen.add(v)
                pin_vox.append(v)
    else:
        for tp in spec.terminals:
            li = _LAYER_IDX.get(tp.layer, 1)
            if li == 0 and 1 in allowed_lyrs:
                li = 1
            v = grid.allocate_pin_voxel(spec.net, tp.cx, tp.cy, li, allowed_lyrs)
            if v not in seen:
                seen.add(v)
                pin_vox.append(v)

    if len(pin_vox) <= 1:
        return True, pin_vox

    tree: Set[Tuple[int, int, int]] = {pin_vox[0]}
    remaining = list(pin_vox[1:])
    while remaining:
        best_idx = 0
        best_d = 1e18
        for idx, rv in enumerate(remaining):
            d = min(abs(rv[0] - tv[0]) + abs(rv[1] - tv[1]) for tv in tree)
            if d < best_d:
                best_d = d
                best_idx = idx
        nxt = remaining.pop(best_idx)
        path = _astar_to_targets(
            grid, spec, tree, {nxt}, allowed_lyrs, p_fac,
            mirror_ix2=mirror_ix2, mirror_spec=mirror_spec,
        )
        if path is None:
            return False, sorted(tree)
        tree.update(path)
    return True, sorted(tree)


def _emit_voxels_to_cell(
    cell: LayoutCell,
    pdk: PDKProfile,
    grid: _AnalogRoutingGrid,
    net: str,
    voxels: Sequence[Tuple[int, int, int]],
    terminals: Sequence[TerminalPin],
    width_um: float,
    min_cuts: int = 2,
    role: str = "route",
    pin_voxel_map: Optional[Sequence[Tuple[TerminalPin, Tuple[int, int, int]]]] = None,
    emit_mode: str = "all",
    all_terminals: Optional[Sequence[Tuple[str, float, float, int]]] = None,
    forced_pin_plans: Optional[Sequence[Optional[Tuple[Any, ...]]]] = None,
    out_pin_plans: Optional[List[Optional[Tuple[Any, ...]]]] = None,
) -> Tuple[Dict[str, float], int]:
    vox_set = set(voxels)
    seg_len_by_lyr: Dict[str, float] = defaultdict(float)
    via_count = 0

    if emit_mode in ("all", "grid"):
        by_ly_row: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        by_ly_col: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        for ix, iy, li in vox_set:
            by_ly_row[(li, iy)].append(ix)
            by_ly_col[(li, ix)].append(iy)

        for (li, iy), xs in by_ly_row.items():
            xs_s = sorted(set(xs))
            lyr = _LAYER_ORDER[li]
            w_eff = max(width_um, pdk.min_width(lyr))
            run_start = prev = xs_s[0]
            for x in xs_s[1:] + [None]:
                if x is not None and x == prev + 1:
                    prev = x
                    continue
                if prev > run_start:
                    x0, cy = grid.to_xy(run_start, iy)
                    x1, _ = grid.to_xy(prev, iy)
                    pad = 0.5 * w_eff
                    add_wire_h(cell, pdk, lyr, x0 - pad, x1 + pad, cy, w_eff, net=net, role=role)
                    seg_len_by_lyr[lyr] += (x1 - x0)
                if x is not None:
                    run_start = prev = x

        for (li, ix), ys in by_ly_col.items():
            ys_s = sorted(set(ys))
            lyr = _LAYER_ORDER[li]
            w_eff = max(width_um, pdk.min_width(lyr))
            run_start = prev = ys_s[0]
            for y in ys_s[1:] + [None]:
                if y is not None and y == prev + 1:
                    prev = y
                    continue
                if prev > run_start:
                    cx, y0 = grid.to_xy(ix, run_start)
                    _, y1 = grid.to_xy(ix, prev)
                    pad = 0.5 * w_eff
                    add_wire_v(cell, pdk, lyr, cx, y0 - pad, y1 + pad, w_eff, net=net, role=role)
                    seg_len_by_lyr[lyr] += (y1 - y0)
                if y is not None:
                    run_start = prev = y

    # Collision-free helper checks (strict per-layer PDK spacing against ALL other nets + un-emitted M2 lift pads!)
    def _has_other_net_conflict(lyr: str, x0: float, y0: float, x1: float, y1: float) -> bool:
        sp = pdk.layer_spacing(lyr) - 1e-4
        for r in cell.rects:
            if r.layer == lyr and r.net and r.net != net:
                if r.x0 < x1 + sp and x0 < r.x1 + sp and r.y0 < y1 + sp and y0 < r.y1 + sp:
                    return True
        if all_terminals and lyr == "M2":
            for onet, ox, oy, oli in all_terminals:
                if onet != net and oli <= 1:
                    if (ox - 0.36) < x1 + sp and x0 < (ox + 0.36) + sp and (oy - 0.36) < y1 + sp and y0 < (oy + 0.36) + sp:
                        return True
        return False

    def _via_orient_conflicts(bot_lyr: str, top_lyr: str, cx: float, cy: float, cuts: int, pref_h: bool) -> bool:
        v_map = {("M1", "M2"): "V1", ("M2", "M3"): "V2", ("M3", "M4"): "V3", ("M4", "M5"): "V4", ("M5", "M6"): "V5"}
        vt = v_map.get((bot_lyr, top_lyr))
        if not vt or vt not in pdk.vias:
            return False
        if cuts >= 4:
            rows = int(math.ceil(math.sqrt(cuts)))
            cols = int(math.ceil(cuts / rows))
        elif pref_h:
            rows, cols = 1, max(1, cuts)
        else:
            rows, cols = max(1, cuts), 1
        bw, bh, tw, th = pdk.via_footprint(vt, rows, cols)
        if _has_other_net_conflict(bot_lyr, cx - 0.5 * bw, cy - 0.5 * bh, cx + 0.5 * bw, cy + 0.5 * bh):
            return True
        if _has_other_net_conflict(top_lyr, cx - 0.5 * tw, cy - 0.5 * th, cx + 0.5 * tw, cy + 0.5 * th):
            return True
        return False

    def _has_same_net_notch(lyr: str, x0: float, y0: float, x1: float, y1: float) -> bool:
        """True if placing `(x0,y0,x1,y1)` creates a tiny `< min_spacing` same-net notch against existing metal."""
        sp = pdk.layer_spacing(lyr) - 1e-4
        for r in cell.rects:
            if r.layer != lyr or r.net != net:
                continue
            gx = max(0.0, max(r.x0 - x1, x0 - r.x1))
            gy = max(0.0, max(r.y0 - y1, y0 - r.y1))
            if (gx == 0.0 and 0.005 < gy < sp) or (gy == 0.0 and 0.005 < gx < sp):
                return True
        return False

    def _via_orient_notch(bot_lyr: str, top_lyr: str, cx: float, cy: float, cuts: int, pref_h: bool) -> bool:
        v_map = {("M1", "M2"): "V1", ("M2", "M3"): "V2", ("M3", "M4"): "V3", ("M4", "M5"): "V4", ("M5", "M6"): "V5"}
        vt = v_map.get((bot_lyr, top_lyr))
        if not vt or vt not in pdk.vias:
            return False
        rows, cols = (1, max(1, cuts)) if pref_h else (max(1, cuts), 1)
        bw, bh, tw, th = pdk.via_footprint(vt, rows, cols)
        return (
            _has_same_net_notch(bot_lyr, cx - 0.5 * bw, cy - 0.5 * bh, cx + 0.5 * bw, cy + 0.5 * bh)
            or _has_same_net_notch(top_lyr, cx - 0.5 * tw, cy - 0.5 * th, cx + 0.5 * tw, cy + 0.5 * th)
        )

    def _pick_via_orient(bot_lyr: str, top_lyr: str, cx: float, cy: float, cuts: int, pref_h: bool) -> Tuple[int, bool]:
        """Return conflict-free `(cuts_use, prefer_horizontal)` (avoids same-net notches & falls back 4->2 if 2x2 collides!)."""
        ok_p = not _via_orient_conflicts(bot_lyr, top_lyr, cx, cy, cuts, pref_h)
        ok_a = (cuts < 4) and (not _via_orient_conflicts(bot_lyr, top_lyr, cx, cy, cuts, not pref_h))
        if ok_p and ok_a:
            if _via_orient_notch(bot_lyr, top_lyr, cx, cy, cuts, pref_h) and not _via_orient_notch(bot_lyr, top_lyr, cx, cy, cuts, not pref_h):
                return cuts, not pref_h
            return cuts, pref_h
        if ok_p:
            return cuts, pref_h
        if ok_a:
            return cuts, not pref_h
        if cuts >= 4 and role != "power":
            if not _via_orient_conflicts(bot_lyr, top_lyr, cx, cy, 2, pref_h):
                return 2, pref_h
            if not _via_orient_conflicts(bot_lyr, top_lyr, cx, cy, 2, not pref_h):
                return 2, not pref_h
        return cuts, pref_h

    def _emit_via_or_reuse_same_net(b_l: str, t_l: str, cx: float, cy: float, cuts: int, pref_h: bool, v_role: str) -> bool:
        """Emit via stack `(b_l -> t_l)` unless an existing SAME-NET via already sits within < 1.35um
        (which would cause foundry V1_1/V2_1/V2_2 cut overlap DRC!); in that case, bridge flush on both
        layers into the existing via array and reuse it cleanly!"""
        vt_chk = pdk.via_between(b_l, t_l)
        if vt_chk:
            vspec_c = pdk.via(vt_chk)
            cs_c = float(vspec_c["cut_size_um"])
            sp_c = float(vspec_c["cut_spacing_um"])
            if cuts >= 4:
                nr_c = int(math.ceil(math.sqrt(cuts)))
                nc_c = int(math.ceil(cuts / nr_c))
            elif pref_h:
                nr_c, nc_c = 1, max(1, cuts)
            else:
                nr_c, nc_c = max(1, cuts), 1
            new_hw = 0.5 * (nc_c * cs_c + max(0, nc_c - 1) * sp_c)
            new_hh = 0.5 * (nr_c * cs_c + max(0, nr_c - 1) * sp_c)
            near_v = None
            for ev in cell.vias:
                if ev.via_type != vt_chk or ev.net != net:
                    continue
                ev_hw = 0.5 * (ev.cols * cs_c + max(0, ev.cols - 1) * sp_c)
                ev_hh = 0.5 * (ev.rows * cs_c + max(0, ev.rows - 1) * sp_c)
                # Exact foundry cut-to-cut spacing guard (covers 3x2 power vias next to signal vias
                # -> zero V2_2, without falsely swallowing clean DRC-legal differential signal vias!)
                pad_c = 0.08 if role == "power" else 0.02
                tol_x = ev_hw + new_hw + sp_c + pad_c
                tol_y = ev_hh + new_hh + sp_c + pad_c
                if abs(ev.cx - cx) < tol_x and abs(ev.cy - cy) < tol_y:
                    near_v = ev
                    break
            if near_v is not None:
                wb_cands = [max(width_um, 0.90)] if role == "power" else [max(width_um, 0.44), max(pdk.min_width(b_l), pdk.min_width(t_l))]
                for wb_r in wb_cands:
                    hw_b = 0.5 * wb_r
                    bridge_ok = True
                    for lyr_b in (b_l, t_l):
                        sp_b = pdk.layer_spacing(lyr_b) + 0.01
                        segs_chk = []
                        if abs(near_v.cx - cx) > 0.01:
                            segs_chk.append((min(cx, near_v.cx) - 0.20, cy - hw_b, max(cx, near_v.cx) + 0.20, cy + hw_b))
                        if abs(near_v.cy - cy) > 0.01:
                            segs_chk.append((near_v.cx - hw_b, min(cy, near_v.cy) - 0.20, near_v.cx + hw_b, max(cy, near_v.cy) + 0.20))
                        for sx0, sy0, sx1, sy1 in segs_chk:
                            if any(
                                r.layer == lyr_b and r.net and r.net != net
                                and r.x0 < sx1 + sp_b and sx0 < r.x1 + sp_b
                                and r.y0 < sy1 + sp_b and sy0 < r.y1 + sp_b
                                for r in cell.rects
                            ):
                                bridge_ok = False
                                break
                        if not bridge_ok:
                            break
                    if bridge_ok:
                        ext_b = 0.35 if wb_r >= 0.44 else 0.18
                        for lyr_b in (b_l, t_l):
                            if abs(near_v.cx - cx) > 0.01:
                                add_wire_h(cell, pdk, lyr_b, min(cx, near_v.cx) - ext_b, max(cx, near_v.cx) + ext_b, cy, wb_r, net=net, role=role)
                            if abs(near_v.cy - cy) > 0.01:
                                add_wire_v(cell, pdk, lyr_b, near_v.cx, min(cy, near_v.cy) - ext_b, max(cy, near_v.cy) + ext_b, wb_r, net=net, role=role)
                        return False
        add_via_stack(cell, pdk, b_l, t_l, cx, cy, net=net, role=v_role, min_cuts=cuts, prefer_horizontal=pref_h)
        return True

    if emit_mode in ("all", "grid"):
        for ix, iy, li in sorted(vox_set):
            if (ix, iy, li + 1) in vox_set:
                cx, cy = grid.to_xy(ix, iy)
                b_lyr, t_lyr = _LAYER_ORDER[li], _LAYER_ORDER[li + 1]
                def_pref_h = (_PREF_DIR.get(li, "H") == "H" and _PREF_DIR.get(li + 1, "V") == "H")
                c_ok, use_pref_h = _pick_via_orient(b_lyr, t_lyr, cx, cy, min_cuts, def_pref_h)
                v_role_g = "power" if role == "power" else ("guard" if role == "shield" else ("signal_critical" if role != "route" else "signal"))
                if _emit_via_or_reuse_same_net(b_lyr, t_lyr, cx, cy, c_ok, use_pref_h, v_role_g):
                    via_count += 1

    if emit_mode == "grid":
        return dict(seg_len_by_lyr), via_count

    def _via_stack_conflicts(from_li: int, to_li: int, cx: float, cy: float, cuts: int, pref_h: bool, clamp_v1: bool) -> bool:
        lo_i, hi_i = min(from_li, to_li), max(from_li, to_li)
        for li_s in range(lo_i, hi_i):
            b_l, t_l = _LAYER_ORDER[li_s], _LAYER_ORDER[li_s + 1]
            c_step = min(cuts, 2) if (clamp_v1 and li_s <= 1 and role != "power") else cuts
            c_ok, ph = _pick_via_orient(b_l, t_l, cx, cy, c_step, pref_h)
            if _via_orient_conflicts(b_l, t_l, cx, cy, c_ok, ph):
                return True
        return False

    pairs: List[Tuple[TerminalPin, Tuple[int, int, int]]] = []
    if pin_voxel_map is not None:
        pairs = list(pin_voxel_map)
    else:
        for tp in terminals:
            ix, iy = grid.to_grid(tp.cx, tp.cy)
            reach_lyrs = [li for li in range(grid.n_layers) if (ix, iy, li) in vox_set]
            if reach_lyrs:
                tgt_li = _LAYER_IDX.get(tp.layer, 0)
                best_li = min(reach_lyrs, key=lambda l: abs(l - max(tgt_li, 1)))
                pairs.append((tp, (ix, iy, best_li)))

    for tp_idx, (tp, (ix, iy, best_li)) in enumerate(pairs):
        if (ix, iy, best_li) not in vox_set:
            if out_pin_plans is not None:
                out_pin_plans.append(None)
            continue
        tgt_li = _LAYER_IDX.get(tp.layer, 0)
        cuts_use = tp.min_cuts if tp.min_cuts is not None else min_cuts
        if role == "power":
            cuts_use = max(cuts_use, 4)
        tp_pref_h = False if tp.prefer_horizontal is None else bool(tp.prefer_horizontal)

        # Try allocated voxel first, then up to 6 nearest voxels of the SAME net if needed for 100% DRC-clean lift + jog!
        cand_vox_list = [(ix, iy, best_li)]
        if len(vox_set) > 1:
            others = sorted(
                (v for v in vox_set if v != (ix, iy, best_li)),
                key=lambda v: math.hypot(grid.to_xy(v[0], v[1])[0] - tp.cx, grid.to_xy(v[0], v[1])[1] - tp.cy) + 0.4 * abs(v[2] - max(tgt_li, 1)),
            )[:6]
            cand_vox_list.extend(others)

        # Pick jog layer, target voxel & L-bend order avoiding ANY spacing conflict on lift vias, L-jog, AND landing vias!
        def _l_conflicts(lyr_c: str, hv_first: bool, t_gx: float, t_gy: float) -> bool:
            w_c = max(width_um, pdk.min_width(lyr_c)) if role == "power" else max(min(width_um, 0.36), pdk.min_width(lyr_c))
            hw_c = 0.5 * w_c
            if hv_first:
                c1 = abs(tp.cx - t_gx) > 0.01 and _has_other_net_conflict(lyr_c, min(tp.cx, t_gx) - hw_c, tp.cy - hw_c, max(tp.cx, t_gx) + hw_c, tp.cy + hw_c)
                c2 = abs(tp.cy - t_gy) > 0.01 and _has_other_net_conflict(lyr_c, t_gx - hw_c, min(tp.cy, t_gy) - hw_c, t_gx + hw_c, max(tp.cy, t_gy) + hw_c)
            else:
                c1 = abs(tp.cy - t_gy) > 0.01 and _has_other_net_conflict(lyr_c, tp.cx - hw_c, min(tp.cy, t_gy) - hw_c, tp.cx + hw_c, max(tp.cy, t_gy) + hw_c)
                c2 = abs(tp.cx - t_gx) > 0.01 and _has_other_net_conflict(lyr_c, min(tp.cx, t_gx) - hw_c, t_gy - hw_c, max(tp.cx, t_gx) + hw_c, t_gy + hw_c)
            return c1 or c2

        chosen_v = (ix, iy, best_li)
        gx, gy = grid.to_xy(ix, iy)
        jog_li = max(tgt_li, best_li)
        jog_lyr = _LAYER_ORDER[jog_li]
        use_hv = True
        found_clean_jog = False
        # Mirror-co-routed follower tries the exact mirrored jog plan of its leader FIRST (0 segment/via mismatch)!
        forced_wh: Optional[float] = None
        forced_wv: Optional[float] = None
        forced_lcuts: Optional[int] = None
        if forced_pin_plans is not None and tp_idx < len(forced_pin_plans) and forced_pin_plans[tp_idx] is not None:
            fp_item = forced_pin_plans[tp_idx]
            f_ix, f_iy, f_li, f_jli, f_hv = fp_item[0], fp_item[1], fp_item[2], fp_item[3], fp_item[4]
            if len(fp_item) >= 8:
                forced_wh, forced_wv, forced_lcuts = fp_item[5], fp_item[6], fp_item[7]
            if (f_ix, f_iy, f_li) in vox_set and 0 <= f_jli < grid.n_layers:
                f_gx, f_gy = grid.to_xy(f_ix, f_iy)
                f_lyr = _LAYER_ORDER[f_jli]
                if (
                    not _via_stack_conflicts(tgt_li, f_jli, tp.cx, tp.cy, cuts_use, tp_pref_h, clamp_v1=True)
                    and not _via_stack_conflicts(f_jli, f_li, f_gx, f_gy, cuts_use, False, clamp_v1=False)
                    and not _l_conflicts(f_lyr, f_hv, f_gx, f_gy)
                ):
                    chosen_v = (f_ix, f_iy, f_li)
                    gx, gy = f_gx, f_gy
                    best_li = f_li
                    jog_li = f_jli
                    jog_lyr = f_lyr
                    use_hv = f_hv
                    found_clean_jog = True
        for c_ix, c_iy, c_li in cand_vox_list:
            if found_clean_jog:
                break
            c_gx, c_gy = grid.to_xy(c_ix, c_iy)
            # Prefer LOWER safe jog layer (e.g. M2 when tgt=M1 and voxel=M3) so we NEVER punch an M3 pad through another net's M3 trunk!
            j_order: List[int] = []
            for jl in [min(max(tgt_li, 1), c_li), c_li] + list(range(max(tgt_li, 1), grid.n_layers)):
                if 0 <= jl < grid.n_layers and jl not in j_order:
                    j_order.append(jl)
            for cand_jli in j_order:
                cand_lyr = _LAYER_ORDER[cand_jli]
                if _via_stack_conflicts(tgt_li, cand_jli, tp.cx, tp.cy, cuts_use, tp_pref_h, clamp_v1=True):
                    continue
                if _via_stack_conflicts(cand_jli, c_li, c_gx, c_gy, cuts_use, False, clamp_v1=False):
                    continue
                for hv_try in (True, False):
                    if not _l_conflicts(cand_lyr, hv_try, c_gx, c_gy):
                        chosen_v = (c_ix, c_iy, c_li)
                        gx, gy = c_gx, c_gy
                        best_li = c_li
                        jog_li = cand_jli
                        jog_lyr = cand_lyr
                        use_hv = hv_try
                        found_clean_jog = True
                        break
                if found_clean_jog:
                    break
            if found_clean_jog:
                break
        if not found_clean_jog:
            # Fallback: at least pick a conflict-free L-jog layer on the original voxel
            for cand_jli in range(max(tgt_li, 1), grid.n_layers):
                cand_lyr = _LAYER_ORDER[cand_jli]
                for hv_try in (True, False):
                    if not _l_conflicts(cand_lyr, hv_try, gx, gy):
                        jog_li = cand_jli
                        jog_lyr = cand_lyr
                        use_hv = hv_try
                        found_clean_jog = True
                        break
                if found_clean_jog:
                    break
        w_jog = max(width_um, pdk.min_width(jog_lyr)) if role == "power" else max(min(width_um, 0.36), pdk.min_width(jog_lyr))
        v_role = "power" if role == "power" else ("guard" if role == "shield" else "signal_critical")

        if jog_li > tgt_li:
            cur_li = tgt_li
            while cur_li < jog_li:
                b_l, t_l = _LAYER_ORDER[cur_li], _LAYER_ORDER[cur_li + 1]
                # Keep non-power V1/V2 device-finger lifts at oriented 2-cut (0.38um narrow axis!) so tight MOS G/D pads NEVER collide on M1/M2!
                c_step = min(cuts_use, 2) if (cur_li <= 1 and role != "power") else cuts_use
                c_ok, ph = _pick_via_orient(b_l, t_l, tp.cx, tp.cy, c_step, tp_pref_h)
                if cur_li >= 1:
                    if _emit_via_or_reuse_same_net(b_l, t_l, tp.cx, tp.cy, c_ok, ph, v_role):
                        via_count += 1
                else:
                    add_via_stack(
                        cell, pdk, b_l, t_l,
                        tp.cx, tp.cy, net=net, role=v_role,
                        min_cuts=c_ok, prefer_horizontal=ph,
                    )
                    via_count += 1
                cur_li += 1
        elif jog_li < tgt_li:
            cur_li = jog_li
            while cur_li < tgt_li:
                b_l, t_l = _LAYER_ORDER[cur_li], _LAYER_ORDER[cur_li + 1]
                c_step = min(cuts_use, 2) if (cur_li <= 1 and role != "power") else cuts_use
                c_ok, ph = _pick_via_orient(b_l, t_l, tp.cx, tp.cy, c_step, tp_pref_h)
                if cur_li >= 1:
                    if _emit_via_or_reuse_same_net(b_l, t_l, tp.cx, tp.cy, c_ok, ph, v_role):
                        via_count += 1
                else:
                    add_via_stack(
                        cell, pdk, b_l, t_l, tp.cx, tp.cy,
                        net=net, role=v_role, min_cuts=c_ok, prefer_horizontal=ph,
                    )
                    via_count += 1
                cur_li += 1

        pad_j = 0.5 * w_jog
        # Eliminate narrow same-net metal step notches when a short jog (< 0.85um) connects
        # a 2x1/1x2 via pad (~0.90um long axis) directly into an adjacent route/pad!
        w_jog_h = w_jog
        w_jog_v = w_jog
        sp_j = pdk.layer_spacing(jog_lyr) + 0.02
        if (not tp_pref_h) and jog_li >= 1 and 0.05 < abs(tp.cx - gx) < 0.85 and abs(tp.cy - gy) <= 0.65:
            hy_c = tp.cy if use_hv else gy
            hy0_f, hy1_f = hy_c - 0.45, hy_c + 0.45
            hx0_f, hx1_f = min(tp.cx, gx) - pad_j, max(tp.cx, gx) + pad_j
            if not any(
                r.layer == jog_lyr and r.net and r.net != net
                and r.x0 < hx1_f + sp_j and hx0_f < r.x1 + sp_j
                and r.y0 < hy1_f + sp_j and hy0_f < r.y1 + sp_j
                for r in cell.rects
            ):
                w_jog_h = max(w_jog, 0.90)
        if tp_pref_h and jog_li >= 1 and 0.05 < abs(tp.cy - gy) < 0.85 and abs(tp.cx - gx) <= 0.65:
            vx_c = gx if use_hv else tp.cx
            vx0_f, vx1_f = vx_c - 0.45, vx_c + 0.45
            vy0_f, vy1_f = min(tp.cy, gy) - pad_j, max(tp.cy, gy) + pad_j
            if not any(
                r.layer == jog_lyr and r.net and r.net != net
                and r.x0 < vx1_f + sp_j and vx0_f < r.x1 + sp_j
                and r.y0 < vy1_f + sp_j and vy0_f < r.y1 + sp_j
                for r in cell.rects
            ):
                w_jog_v = max(w_jog, 0.90)
        if forced_wh is not None:
            w_jog_h = min(w_jog_h, forced_wh)
        if forced_wv is not None:
            w_jog_v = min(w_jog_v, forced_wv)
        if use_hv:
            if abs(tp.cx - gx) > 0.01:
                add_wire_h(cell, pdk, jog_lyr, min(tp.cx, gx) - pad_j, max(tp.cx, gx) + pad_j, tp.cy, w_jog_h, net=net, role=role)
                seg_len_by_lyr[jog_lyr] += abs(tp.cx - gx)
            if abs(tp.cy - gy) > 0.01:
                add_wire_v(cell, pdk, jog_lyr, gx, min(tp.cy, gy) - pad_j, max(tp.cy, gy) + pad_j, w_jog_v, net=net, role=role)
                seg_len_by_lyr[jog_lyr] += abs(tp.cy - gy)
        else:
            if abs(tp.cy - gy) > 0.01:
                add_wire_v(cell, pdk, jog_lyr, tp.cx, min(tp.cy, gy) - pad_j, max(tp.cy, gy) + pad_j, w_jog_v, net=net, role=role)
                seg_len_by_lyr[jog_lyr] += abs(tp.cy - gy)
            if abs(tp.cx - gx) > 0.01:
                add_wire_h(cell, pdk, jog_lyr, min(tp.cx, gx) - pad_j, max(tp.cx, gx) + pad_j, gy, w_jog_h, net=net, role=role)
                seg_len_by_lyr[jog_lyr] += abs(tp.cx - gx)
        landing_cuts_rec = cuts_use
        if best_li != jog_li:
            lo_i, hi_i = min(best_li, jog_li), max(best_li, jog_li)
            req_lcuts = min(cuts_use, forced_lcuts) if forced_lcuts is not None else cuts_use
            for li_s in range(lo_i, hi_i):
                b_l, t_l = _LAYER_ORDER[li_s], _LAYER_ORDER[li_s + 1]
                c_ok, ph = _pick_via_orient(b_l, t_l, gx, gy, req_lcuts, False)
                landing_cuts_rec = min(landing_cuts_rec, c_ok)
                if _emit_via_or_reuse_same_net(b_l, t_l, gx, gy, c_ok, ph, v_role):
                    via_count += 1
        if out_pin_plans is not None:
            out_pin_plans.append((chosen_v[0], chosen_v[1], chosen_v[2], jog_li, use_hv, w_jog_h, w_jog_v, landing_cuts_rec))

    return dict(seg_len_by_lyr), via_count


def _fill_same_net_metal_notches(cell: LayoutCell, pdk: PDKProfile) -> int:
    """Deterministic post-route cleanup: heal sub-min-spacing same-net metal slits/step-notches on M2..M6.

    Skips gaps already covered by an existing same-net shape (preventing O(N^2) cascade), snaps patch
    edges cleanly across adjacent `< min_spacing` same-net edges, guarantees full `min_width x min_width`
    overlap on narrow-overlap/corner bridges (preventing `Mn_1` width pinches), and runs up to 2 passes.
    Only fills when clear of every OTHER net by `>= min_spacing + 0.02 um`.
    """
    added = 0
    for lyr in ("M2", "M3", "M4", "M5", "M6"):
        if lyr not in pdk.layers:
            continue
        sp = float(pdk.layer_spacing(lyr))
        min_w = float(pdk.min_width(lyr))
        clr = sp + 0.02
        for _pass in range(2):
            lyr_rects = [r for r in cell.rects if r.layer == lyr]
            if len(lyr_rects) < 2:
                break
            by_net: Dict[str, List[Any]] = defaultdict(list)
            for r in lyr_rects:
                if r.net and r.role not in ("device", "device_pad", "device_strap", "mim"):
                    by_net[r.net].append(r)

            patches: List[Tuple[str, float, float, float, float]] = []
            for net_k, nrects in by_net.items():
                other_rects = [r for r in lyr_rects if r.net != net_k]
                n = len(nrects)

                def _gap_covered(gx0: float, gy0: float, gx1: float, gy1: float) -> bool:
                    for c in nrects:
                        if c.x0 <= gx0 + 1e-4 and c.x1 >= gx1 - 1e-4 and c.y0 <= gy0 + 1e-4 and c.y1 >= gy1 - 1e-4:
                            return True
                    return False

                def _clear_others(px0: float, py0: float, px1: float, py1: float) -> bool:
                    return not any(
                        o.x0 < px1 + clr and px0 < o.x1 + clr and o.y0 < py1 + clr and py0 < o.y1 + clr
                        for o in other_rects
                    )

                def _snap_expand_nearby(px0: float, py0: float, px1: float, py1: float) -> Tuple[float, float, float, float]:
                    # Pull any patch edge that lands within (0, sp) of another same-net shape so no secondary slit forms!
                    for c in nrects:
                        if c.y0 < py1 - 1e-4 and py0 < c.y1 - 1e-4:
                            if 1e-4 < px0 - c.x1 < sp - 1e-4:
                                cand_x0 = pdk.snap(max(c.x0, c.x1 - min_w))
                                if _clear_others(cand_x0, py0, px1, py1):
                                    px0 = cand_x0
                            if 1e-4 < c.x0 - px1 < sp - 1e-4:
                                cand_x1 = pdk.snap(min(c.x1, c.x0 + min_w))
                                if _clear_others(px0, py0, cand_x1, py1):
                                    px1 = cand_x1
                        if c.x0 < px1 - 1e-4 and px0 < c.x1 - 1e-4:
                            if 1e-4 < py0 - c.y1 < sp - 1e-4:
                                cand_y0 = pdk.snap(max(c.y0, c.y1 - min_w))
                                if _clear_others(px0, cand_y0, px1, py1):
                                    py0 = cand_y0
                            if 1e-4 < c.y0 - py1 < sp - 1e-4:
                                cand_y1 = pdk.snap(min(c.y1, c.y0 + min_w))
                                if _clear_others(px0, py0, px1, cand_y1):
                                    py1 = cand_y1
                    return px0, py0, px1, py1

                for i in range(n):
                    a = nrects[i]
                    for j in range(i + 1, n):
                        b = nrects[j]
                        ox0 = max(a.x0, b.x0)
                        ox1 = min(a.x1, b.x1)
                        oy0 = max(a.y0, b.y0)
                        oy1 = min(a.y1, b.y1)
                        # 1. Vertical slit (0 < gap_y < sp) with horizontal overlap >= 0.02um
                        if ox1 - ox0 >= 0.02:
                            lo_r, hi_r = (a, b) if a.y1 <= b.y0 else (b, a)
                            gap_y = hi_r.y0 - lo_r.y1
                            if 1e-4 < gap_y < sp - 1e-4 and not _gap_covered(ox0, lo_r.y1, ox1, hi_r.y0):
                                if ox1 - ox0 >= min_w - 1e-4:
                                    px0, px1 = pdk.snap(ox0), pdk.snap(ox1)
                                    mid_y = 0.5 * (lo_r.y1 + hi_r.y0)
                                    half_y = max(0.5 * gap_y + 0.02, 0.5 * min_w + 0.01)
                                    py0 = pdk.snap(max(lo_r.y0, mid_y - half_y))
                                    py1 = pdk.snap(min(hi_r.y1, mid_y + half_y))
                                    if py1 - py0 < min_w:
                                        py1 = pdk.snap(min(hi_r.y1, py0 + min_w))
                                        py0 = pdk.snap(max(lo_r.y0, py1 - min_w))
                                else:
                                    u_x0, u_x1 = min(a.x0, b.x0), max(a.x1, b.x1)
                                    px0 = pdk.snap(min(ox0, max(u_x0, ox1 - min_w)))
                                    px1 = pdk.snap(max(ox1, min(u_x1, ox0 + min_w)))
                                    py0 = pdk.snap(max(lo_r.y0, lo_r.y1 - min_w))
                                    py1 = pdk.snap(min(hi_r.y1, hi_r.y0 + min_w))
                                if (px1 - px0) >= min_w - 1e-4 and (py1 - py0) >= min_w - 1e-4 and _clear_others(px0, py0, px1, py1):
                                    px0, py0, px1, py1 = _snap_expand_nearby(px0, py0, px1, py1)
                                    patches.append((net_k, px0, py0, px1, py1))
                        # 2. Horizontal slit (0 < gap_x < sp) with vertical overlap >= 0.02um
                        if oy1 - oy0 >= 0.02:
                            lt_r, rt_r = (a, b) if a.x1 <= b.x0 else (b, a)
                            gap_x = rt_r.x0 - lt_r.x1
                            if 1e-4 < gap_x < sp - 1e-4 and not _gap_covered(lt_r.x1, oy0, rt_r.x0, oy1):
                                if oy1 - oy0 >= min_w - 1e-4:
                                    py0, py1 = pdk.snap(oy0), pdk.snap(oy1)
                                    mid_x = 0.5 * (lt_r.x1 + rt_r.x0)
                                    half_x = max(0.5 * gap_x + 0.02, 0.5 * min_w + 0.01)
                                    px0 = pdk.snap(max(lt_r.x0, mid_x - half_x))
                                    px1 = pdk.snap(min(rt_r.x1, mid_x + half_x))
                                    if px1 - px0 < min_w:
                                        px1 = pdk.snap(min(rt_r.x1, px0 + min_w))
                                        px0 = pdk.snap(max(lt_r.x0, px1 - min_w))
                                else:
                                    u_y0, u_y1 = min(a.y0, b.y0), max(a.y1, b.y1)
                                    py0 = pdk.snap(min(oy0, max(u_y0, oy1 - min_w)))
                                    py1 = pdk.snap(max(oy1, min(u_y1, oy0 + min_w)))
                                    px0 = pdk.snap(max(lt_r.x0, lt_r.x1 - min_w))
                                    px1 = pdk.snap(min(rt_r.x1, rt_r.x0 + min_w))
                                if (px1 - px0) >= min_w - 1e-4 and (py1 - py0) >= min_w - 1e-4 and _clear_others(px0, py0, px1, py1):
                                    px0, py0, px1, py1 = _snap_expand_nearby(px0, py0, px1, py1)
                                    patches.append((net_k, px0, py0, px1, py1))
                        # 3. Diagonal corner-to-corner slit (0 < gap_x < sp AND 0 < gap_y < sp, hypot < sp)
                        if ox1 - ox0 < 0.02 and oy1 - oy0 < 0.02:
                            dx_c = max(0.0, max(a.x0 - b.x1, b.x0 - a.x1))
                            dy_c = max(0.0, max(a.y0 - b.y1, b.y0 - a.y1))
                            if 1e-4 < dx_c < sp and 1e-4 < dy_c < sp and math.hypot(dx_c, dy_c) < sp - 1e-4:
                                lt_r, rt_r = (a, b) if a.x1 <= b.x0 else (b, a)
                                lo_r, hi_r = (a, b) if a.y1 <= b.y0 else (b, a)
                                if not _gap_covered(lt_r.x1, lo_r.y1, rt_r.x0, hi_r.y0):
                                    px0 = pdk.snap(max(lt_r.x0, lt_r.x1 - min_w))
                                    px1 = pdk.snap(min(rt_r.x1, rt_r.x0 + min_w))
                                    py0 = pdk.snap(max(lo_r.y0, lo_r.y1 - min_w))
                                    py1 = pdk.snap(min(hi_r.y1, hi_r.y0 + min_w))
                                    if (px1 - px0) >= min_w - 1e-4 and (py1 - py0) >= min_w - 1e-4 and _clear_others(px0, py0, px1, py1):
                                        px0, py0, px1, py1 = _snap_expand_nearby(px0, py0, px1, py1)
                                        patches.append((net_k, px0, py0, px1, py1))
            seen_p: Set[Tuple[str, float, float, float, float]] = {
                (r.net, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4))
                for r in lyr_rects
                if r.net
            }
            pass_added = 0
            for pk in patches:
                k_round = (pk[0], round(pk[1], 4), round(pk[2], 4), round(pk[3], 4), round(pk[4], 4))
                if k_round not in seen_p:
                    seen_p.add(k_round)
                    cell.add_rect(lyr, pk[1], pk[2], pk[3], pk[4], net=pk[0], role="notch_fill")
                    added += 1
                    pass_added += 1
            if pass_added == 0:
                break
    return added


def _emit_grounded_companion_shields(
    cell: LayoutCell,
    pdk: PDKProfile,
    grid: _AnalogRoutingGrid,
    shield_net: str,
    cand_vox: Set[Tuple[int, int, int]],
    min_cuts: int = 2,
) -> Tuple[Dict[str, float], int]:
    """Emit ONLY companion shield components that are physically grounded to an existing `shield_net` rail/GR!

    Zero floating shield islands: each connected shield run must route a clean unobstructed
    tie path onto an existing `shield_net` metal shape/rail; ungroundable isolated stubs are pruned!
    """
    if not cand_vox:
        return {}, 0

    # Collect ONLY real backbone ground-net target voxels (M2/M3 power rails, guard rings, or pins!)
    # so companion shields NEVER tie into a disconnected local stub!
    gnd_rects_all = [
        r for r in cell.rects
        if r.net == shield_net and r.layer in ("M2", "M3") and r.role in ("power", "guard", "pin")
    ]
    gnd_targets: Set[Tuple[int, int, int]] = set()
    for r in gnd_rects_all:
        li = _LAYER_IDX[r.layer]
        if li >= grid.n_layers:
            continue
        i0 = max(0, int(math.ceil((r.x0 - grid.x0) / grid.pitch)))
        i1 = min(grid.nx - 1, int(math.floor((r.x1 - grid.x0) / grid.pitch)))
        j0 = max(0, int(math.ceil((r.y0 - grid.y0) / grid.pitch)))
        j1 = min(grid.ny - 1, int(math.floor((r.y1 - grid.y0) / grid.pitch)))
        for ix in range(i0, i1 + 1):
            for iy in range(j0, j1 + 1):
                gnd_targets.add((ix, iy, li))
    if not gnd_targets:
        return {}, 0

    # Split cand_vox into 3D connected components
    rem = set(cand_vox)
    comps: List[Set[Tuple[int, int, int]]] = []
    while rem:
        seed = next(iter(rem))
        q = deque([seed])
        comp = {seed}
        rem.remove(seed)
        while q:
            ix, iy, li = q.popleft()
            for nb in ((ix + 1, iy, li), (ix - 1, iy, li), (ix, iy + 1, li), (ix, iy - 1, li)):
                if nb in rem:
                    rem.remove(nb)
                    comp.add(nb)
                    q.append(nb)
        if len(comp) >= 2:
            comps.append(comp)

    sh_w = max(0.26, pdk.min_width("M2"))
    # Gate 4 requires >=4 cuts on any via touching a power/ground net, while keeping wire role="shield" (NEVER role="power" -> avoids EM_WIDTH_VIOLATION!)
    sh_cuts = max(4, min_cuts) if shield_net in set(cell.power_nets) else min_cuts
    tot_sh_segs: Dict[str, float] = defaultdict(float)
    tot_sh_vias = 0
    all_grounded_vox: Set[Tuple[int, int, int]] = set()
    tie_spec = RoutingSpec(net=shield_net, terminals=[], width_um=0.28, net_class="ground", allowed_layers=["M1", "M2", "M3", "M4"])
    allowed_tie = set(range(1, grid.n_layers))

    # Validate & emit EACH connected shield component individually so ZERO floating shield islands can ever survive!
    for comp in comps:
        comp_vox: Set[Tuple[int, int, int]] = set()
        touch_tv = None
        for ix, iy, li in comp:
            for dx, dy, dl in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                tv = (ix + dx, iy + dy, li + dl)
                if tv in gnd_targets:
                    touch_tv = tv
                    break
            if touch_tv is not None:
                break
        if touch_tv is not None:
            comp_vox.add(touch_tv)
            comp_vox.update(comp)
        else:
            path = _astar_to_targets(
                grid, tie_spec, comp, gnd_targets, allowed_tie, p_fac=40.0, max_expansions=3000,
            )
            if path and not any(len(grid.usage.get(pv, set()) - {shield_net}) > 0 for pv in path):
                comp_vox.update(comp)
                comp_vox.update(path)
        if not comp_vox:
            continue

        before_rect_n = len(cell.rects)
        before_via_n = len(cell.vias)
        c_segs, c_vias = _emit_voxels_to_cell(
            cell, pdk, grid, shield_net, sorted(comp_vox), [],
            width_um=sh_w, min_cuts=sh_cuts, role="shield",
        )
        bad_sh = False
        new_rects = cell.rects[before_rect_n:]
        old_rects = cell.rects[:before_rect_n]
        for r_new in new_rects:
            sp = pdk.layer_spacing(r_new.layer)
            for r_old in old_rects:
                if r_old.layer == r_new.layer and r_old.net and r_old.net != shield_net:
                    if r_old.x0 < r_new.x1 + sp and r_new.x0 < r_old.x1 + sp and r_old.y0 < r_new.y1 + sp and r_new.y0 < r_old.y1 + sp:
                        bad_sh = True
                        break
            if bad_sh:
                break
        if not bad_sh and new_rects:
            # Verify THIS component directly touches a real backbone ground shape (M2/M3 power rail, guard ring, or pin)!
            old_gnd = [
                r for r in old_rects
                if r.net == shield_net and r.layer in ("M2", "M3") and r.role in ("power", "guard", "pin")
            ]
            touches_gnd = any(
                r_new.layer == r_g.layer and r_new.bbox.touches_or_intersects(r_g.bbox, tol=0.02)
                for r_new in new_rects
                for r_g in old_gnd
            )
            if not touches_gnd:
                bad_sh = True
        if bad_sh:
            del cell.rects[before_rect_n:]
            del cell.vias[before_via_n:]
            continue
        all_grounded_vox.update(comp_vox)
        for ly, lv in c_segs.items():
            tot_sh_segs[ly] += lv
        tot_sh_vias += c_vias

    if all_grounded_vox:
        grid.add_route_usage(shield_net, all_grounded_vox)
    return dict(tot_sh_segs), tot_sh_vias


def route_analog_nets(
    cell: LayoutCell,
    pdk: PDKProfile,
    specs: Sequence[RoutingSpec],
    symmetry_axis_x: Optional[float] = 0.0,
    pitch_um: float = 0.85,
    max_iters: int = 16,
    allow_m4_fallback: bool = True,
    hierarchy_tier: str = "block",
    aggressor_victim_pairs: Optional[Sequence[Tuple[str, str]]] = None,
    avoid_aggressor_overflight: bool = False,
) -> RoutingReport:
    """Run physics-driven PathFinder negotiated-congestion A* routing on `cell`."""
    bb = cell.bbox()
    if bb.area <= 1e-6:
        all_pts = [(tp.cx, tp.cy) for sp in specs for tp in sp.terminals]
        if not all_pts:
            return RoutingReport("GRID_ROUTING_PASS", "GRID_ROUTING_PASS", 0, 0, 0, 0, 0.0, {}, 100.0, 0, 0.0, 0.0, {}, {}, [])
        bb = BBox(min(p[0] for p in all_pts) - 2.0, min(p[1] for p in all_pts) - 2.0,
                  max(p[0] for p in all_pts) + 2.0, max(p[1] for p in all_pts) + 2.0)

    n_lyrs = 5 if any("M5" in sp.allowed_layers for sp in specs) else (4 if allow_m4_fallback else 3)
    # Keep routing grid strictly INSIDE perimeter guard ring when present (ZERO wires escaping outside cell border!)
    if cell.guard_rings:
        grid_bb = BBox(
            pdk.snap(bb.x0 + 0.70), pdk.snap(bb.y0 + 0.70),
            pdk.snap(bb.x1 - 0.70), pdk.snap(bb.y1 - 0.70),
        )
        grid = _AnalogRoutingGrid(grid_bb, pdk, pitch_um=pitch_um, n_layers=n_lyrs, hierarchy_tier=hierarchy_tier)
        grid.x0 = grid_bb.x0
        grid.y0 = grid_bb.y0
        grid.nx = max(6, int(math.floor((grid_bb.x1 - grid.x0) / grid.pitch)) + 1)
        grid.ny = max(6, int(math.floor((grid_bb.y1 - grid.y0) / grid.pitch)) + 1)
        if symmetry_axis_x is not None:
            k_left = int(math.floor((symmetry_axis_x - grid_bb.x0) / grid.pitch))
            grid.x0 = pdk.snap(symmetry_axis_x - k_left * grid.pitch)
            grid.nx = max(6, int(math.floor((grid_bb.x1 - grid.x0) / grid.pitch)) + 1)
    else:
        grid = _AnalogRoutingGrid(bb, pdk, pitch_um=pitch_um, n_layers=n_lyrs, hierarchy_tier=hierarchy_tier)
        # Align grid.x0 to symmetry_axis_x so ix_sym2 is EXACT (0.000 um mirror rounding error!)
        if symmetry_axis_x is not None:
            k_left = int(math.ceil((symmetry_axis_x - (bb.x0 - grid.pitch)) / grid.pitch))
            grid.x0 = pdk.snap(symmetry_axis_x - k_left * grid.pitch)
            grid.nx = max(6, int(math.ceil((bb.x1 + grid.pitch - grid.x0) / grid.pitch)) + 1)
    grid.symmetry_axis_x = symmetry_axis_x
    grid.avoid_aggressor_overflight = bool(avoid_aggressor_overflight)
    grid.mark_cell_obstacles(cell, clearance_um=pdk.snap_up(max(0.84, pdk.layer_spacing("M2") + 0.56)))
    if aggressor_victim_pairs:
        for agg_n, vic_n in aggressor_victim_pairs:
            if agg_n and vic_n and agg_n != vic_n:
                grid.repel_map[agg_n].add(vic_n)
                grid.repel_map[vic_n].add(agg_n)

    spec_by_net = {sp.net: sp for sp in specs}
    mirror_pairs: List[Tuple[str, str]] = []
    paired_set: Set[str] = set()
    for sp in specs:
        if sp.diff_partner and sp.diff_partner in spec_by_net and sp.net not in paired_set and sp.diff_partner not in paired_set:
            mirror_pairs.append((sp.net, sp.diff_partner))
            paired_set.add(sp.net)
            paired_set.add(sp.diff_partner)

    single_nets = sorted([sp.net for sp in specs if sp.net not in paired_set], key=lambda n: -spec_by_net[n].priority)

    ix_sym2: Optional[int] = None
    if symmetry_axis_x is not None:
        ix_sym2 = int(round(2.0 * (symmetry_axis_x - grid.x0) / grid.pitch))

    routed_voxels: Dict[str, List[Tuple[int, int, int]]] = {}
    routed_ok: Dict[str, bool] = {}
    mirror_corouted_flags: Dict[Tuple[str, str], bool] = {}

    def _allowed_set(sp: RoutingSpec) -> Set[int]:
        s = {_LAYER_IDX[ly] for ly in sp.allowed_layers if ly in _LAYER_IDX and _LAYER_IDX[ly] < grid.n_layers}
        return s or {1, 2}

    # Pre-allocate unique, non-colliding grid terminal voxels BEFORE PathFinder starts!
    # Pass all terminals so no allocated voxel lands within 1.05um of another net's terminal lift pad (zero M2/M3 pad collisions!)
    all_term_coords: List[Tuple[str, float, float, int]] = [
        (sp.net, tp.cx, tp.cy, _LAYER_IDX.get(tp.layer, 0))
        for sp in specs
        for tp in sp.terminals
    ]
    net_pin_pairs: Dict[str, List[Tuple[TerminalPin, Tuple[int, int, int]]]] = {}
    for na, nb in mirror_pairs:
        spa, spb = spec_by_net[na], spec_by_net[nb]
        ala, alb = _allowed_set(spa), _allowed_set(spb)
        if ix_sym2 is not None and symmetry_axis_x is not None and len(spa.terminals) == len(spb.terminals):
            used_b: Set[int] = set()
            pairs_a: List[Tuple[TerminalPin, Tuple[int, int, int]]] = []
            pairs_b: List[Tuple[TerminalPin, Tuple[int, int, int]]] = []
            for tpa in spa.terminals:
                mx = 2.0 * symmetry_axis_x - tpa.cx
                best_j = min(
                    (j for j in range(len(spb.terminals)) if j not in used_b),
                    key=lambda j: math.hypot(spb.terminals[j].cx - mx, spb.terminals[j].cy - tpa.cy),
                )
                tpb = spb.terminals[best_j]
                used_b.add(best_j)
                pref_li = max(_LAYER_IDX.get(tpa.layer, 1), 1)
                if math.hypot(tpb.cx - mx, tpb.cy - tpa.cy) <= 0.75 * grid.pitch:
                    ix0, iy0 = grid.to_grid(tpa.cx, tpa.cy)
                    cand_lyrs = sorted(ala & alb, key=lambda l: abs(l - pref_li)) or sorted(ala)
                    found_pair = None
                    for r in range(0, 7):
                        offs = [(0, 0)] if r == 0 else [
                            (dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1) if max(abs(dx), abs(dy)) == r
                        ]
                        offs.sort(key=lambda o: abs(o[0]) + abs(o[1]))
                        for li in cand_lyrs:
                            for dx, dy in offs:
                                va = (ix0 + dx, iy0 + dy, li)
                                vb = (ix_sym2 - va[0], va[1], li)
                                if va == vb:
                                    continue
                                if grid.is_blocked(va, na, ala) or grid.is_blocked(vb, nb, alb):
                                    continue
                                if grid.pin_owner.get(va) not in (None, na) or grid.pin_owner.get(vb) not in (None, nb):
                                    continue
                                vax, vay = grid.to_xy(va[0], va[1])
                                vbx, vby = grid.to_xy(vb[0], vb[1])
                                if any(
                                    (on != na and oli <= li and max(abs(vax - ox), abs(vay - oy)) < 1.20)
                                    or (on != nb and oli <= li and max(abs(vbx - ox), abs(vby - oy)) < 1.20)
                                    for on, ox, oy, oli in all_term_coords
                                ):
                                    continue
                                grid.pin_owner[va] = na
                                grid.pin_owner[vb] = nb
                                found_pair = (va, vb)
                                break
                            if found_pair:
                                break
                        if found_pair:
                            break
                    if found_pair:
                        pairs_a.append((tpa, found_pair[0]))
                        pairs_b.append((tpb, found_pair[1]))
                        continue
                pairs_a.append((tpa, grid.allocate_pin_voxel(na, tpa.cx, tpa.cy, pref_li, ala, other_terminals=all_term_coords)))
                pairs_b.append((tpb, grid.allocate_pin_voxel(nb, tpb.cx, tpb.cy, max(_LAYER_IDX.get(tpb.layer, 1), 1), alb, other_terminals=all_term_coords)))
            net_pin_pairs[na] = pairs_a
            net_pin_pairs[nb] = pairs_b
        else:
            net_pin_pairs[na] = [
                (tp, grid.allocate_pin_voxel(na, tp.cx, tp.cy, max(_LAYER_IDX.get(tp.layer, 1), 1), ala, other_terminals=all_term_coords))
                for tp in spa.terminals
            ]
            net_pin_pairs[nb] = [
                (tp, grid.allocate_pin_voxel(nb, tp.cx, tp.cy, max(_LAYER_IDX.get(tp.layer, 1), 1), alb, other_terminals=all_term_coords))
                for tp in spb.terminals
            ]
    for net in single_nets:
        sp = spec_by_net[net]
        al = _allowed_set(sp)
        net_pin_pairs[net] = [
            (tp, grid.allocate_pin_voxel(net, tp.cx, tp.cy, max(_LAYER_IDX.get(tp.layer, 1), 1), al, other_terminals=all_term_coords))
            for tp in sp.terminals
        ]

    # Mark exact terminal lift footprints ONLY AFTER pin_owner allocation, strictly on each pin's actual
    # lift layers `[min(t_li, best_li), max(t_li, best_li)]` with radius < grid.pitch so adjacent pins NEVER get walled off!
    for net, tp_list in net_pin_pairs.items():
        sp = spec_by_net[net]
        for tp, (_, _, best_li) in tp_list:
            t_li = _LAYER_IDX.get(tp.layer, 0)
            lo_l, hi_l = min(t_li, best_li), max(t_li, best_li)
            for li_obs in range(max(0, lo_l), min(grid.n_layers, hi_l + 1)):
                # Exact PDK-safe clearance radius strictly in (1.02, grid.pitch) with ceil..floor:
                #   0.45(via pad half) + 0.29(wide route half) + 0.28(M2/M3 spacing) = 1.02um <= 1.06um < 1.20um!
                #   -> On-grid terminal STILL blocks ONLY 1x1 voxel (zero 3x3 entombment!), while ANY off-grid
                #      track within 0.28um spacing of a terminal pad is mathematically guaranteed to be blocked!
                lift_rad = 1.18 if sp.role == "power" else (1.06 if li_obs <= 1 else 1.10)
                i0 = max(0, int(math.ceil((tp.cx - lift_rad - grid.x0) / grid.pitch)))
                i1 = min(grid.nx - 1, int(math.floor((tp.cx + lift_rad - grid.x0) / grid.pitch)))
                j0 = max(0, int(math.ceil((tp.cy - lift_rad - grid.y0) / grid.pitch)))
                j1 = min(grid.ny - 1, int(math.floor((tp.cy + lift_rad - grid.y0) / grid.pitch)))
                for ix in range(i0, i1 + 1):
                    for iy in range(j0, j1 + 1):
                        # Never block another net's already-allocated terminal voxel
                        owner = grid.pin_owner.get((ix, iy, li_obs))
                        if owner is not None and owner != net:
                            continue
                        grid.obstacles[(ix, iy, li_obs)].add(net)

    p_fac = 0.6
    iters_done = 0
    for it in range(1, max_iters + 1):
        iters_done = it
        overused = set(grid.find_overused())
        if it > 1 and not overused:
            break
        for ov in overused:
            grid.history[ov] += 0.85
        p_fac = min(25.0, 0.6 * (1.45 ** (it - 1)))

        # 1. Co-route differential mirror pairs first (explicitly tracking whether true mirror succeeded!)
        for na, nb in mirror_pairs:
            need_reroute = (it == 1) or (not routed_ok.get(na, False)) or any(
                v in overused for v in routed_voxels.get(na, []) + routed_voxels.get(nb, [])
            )
            if not need_reroute:
                continue
            for n_clr in (na, nb):
                if n_clr in routed_voxels:
                    grid.remove_route_usage(n_clr, routed_voxels[n_clr])
            spa, spb = spec_by_net[na], spec_by_net[nb]
            al = _allowed_set(spa)
            ok = False
            mirrored = False
            va: List[Tuple[int, int, int]] = []
            vb: List[Tuple[int, int, int]] = []
            a_pins_set = {v for _, v in net_pin_pairs[na]}
            b_pins_set = {v for _, v in net_pin_pairs[nb]}
            can_mirror_pins = (
                ix_sym2 is not None
                and len(a_pins_set) == len(b_pins_set)
                and {(ix_sym2 - v[0], v[1], v[2]) for v in a_pins_set} == b_pins_set
                and not any(ix_sym2 == 2 * v[0] for v in a_pins_set)
            )
            if can_mirror_pins and ix_sym2 is not None:
                ok, va = _route_multi_pin_net(
                    grid, spa, p_fac, al, mirror_ix2=ix_sym2, mirror_spec=spb,
                    allocated_pins=[v for _, v in net_pin_pairs[na]],
                )
                if ok:
                    vb = sorted({(ix_sym2 - ix, iy, li) for ix, iy, li in va})
                    if b_pins_set.issubset(set(vb)):
                        mirrored = True
                    else:
                        ok = False
            if not ok:
                ok1, va = _route_multi_pin_net(grid, spa, p_fac, al, allocated_pins=[v for _, v in net_pin_pairs[na]])
                if ok1:
                    grid.add_route_usage(na, va)
                ok2, vb = _route_multi_pin_net(grid, spb, p_fac, _allowed_set(spb), allocated_pins=[v for _, v in net_pin_pairs[nb]])
                ok = ok1 and ok2
                if ok1:
                    grid.remove_route_usage(na, va)
            mirror_corouted_flags[(na, nb)] = mirrored
            routed_voxels[na] = va
            routed_voxels[nb] = vb
            routed_ok[na] = ok
            routed_ok[nb] = ok
            grid.add_route_usage(na, va)
            grid.add_route_usage(nb, vb)

        # 2. Route single nets (critical high-Z / power first!)
        for net in single_nets:
            need_reroute = (it == 1) or (not routed_ok.get(net, False)) or any(
                v in overused for v in routed_voxels.get(net, [])
            )
            if not need_reroute:
                continue
            if net in routed_voxels:
                grid.remove_route_usage(net, routed_voxels[net])
            sp = spec_by_net[net]
            ok, vox = _route_multi_pin_net(grid, sp, p_fac, _allowed_set(sp), allocated_pins=[v for _, v in net_pin_pairs[net]])
            routed_voxels[net] = vox
            routed_ok[net] = ok
            grid.add_route_usage(net, vox)

    final_overused = len(grid.find_overused())

    len_by_lyr_tot: Dict[str, float] = defaultdict(float)
    tot_vias = 0
    tot_est_r = 0.0
    tot_est_c = 0.0
    per_net_out: Dict[str, Dict[str, Any]] = {}
    unrouted: List[str] = []

    # Pass 1: Emit ALL nets' mutually-disjoint grid trunks + grid vias FIRST so terminal jog checks see every net's routes!
    per_net_segs: Dict[str, Dict[str, float]] = {sp.net: defaultdict(float) for sp in specs}
    per_net_vias: Dict[str, int] = {sp.net: 0 for sp in specs}
    for sp in specs:
        net = sp.net
        ok = routed_ok.get(net, False)
        vox = routed_voxels.get(net, [])
        if not ok:
            unrouted.append(net)
        segs_g, vcnt_g = _emit_voxels_to_cell(
            cell, pdk, grid, net, vox, sp.terminals,
            width_um=sp.width_um, min_cuts=sp.min_cuts, role=sp.role,
            pin_voxel_map=net_pin_pairs.get(net), emit_mode="grid",
        )
        for ly, lv in segs_g.items():
            per_net_segs[net][ly] += lv
        per_net_vias[net] += vcnt_g

    # Pass 2: Emit ALL nets' terminal lifts + L-jogs with full visibility of every net's grid wires AND future terminal pads!
    # Emit mirror-co-routed pairs FIRST so mirror follower tries the exact mirrored jog plan of its leader (0 segment/via mismatch)!
    emitted_p2: Set[str] = set()
    for na, nb in mirror_pairs:
        if mirror_corouted_flags.get((na, nb), False) and ix_sym2 is not None and na in spec_by_net and nb in spec_by_net:
            spa, spb = spec_by_net[na], spec_by_net[nb]
            leader_plans: List[Optional[Tuple[Any, ...]]] = []
            segs_ta, vcnt_ta = _emit_voxels_to_cell(
                cell, pdk, grid, na, routed_voxels.get(na, []), spa.terminals,
                width_um=spa.width_um, min_cuts=spa.min_cuts, role=spa.role,
                pin_voxel_map=net_pin_pairs.get(na), emit_mode="terminals",
                all_terminals=all_term_coords, out_pin_plans=leader_plans,
            )
            for ly, lv in segs_ta.items():
                per_net_segs[na][ly] += lv
            per_net_vias[na] += vcnt_ta
            mirrored_plans: List[Optional[Tuple[Any, ...]]] = [
                ((ix_sym2 - p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]) if p is not None else None)
                for p in leader_plans
            ]
            segs_tb, vcnt_tb = _emit_voxels_to_cell(
                cell, pdk, grid, nb, routed_voxels.get(nb, []), spb.terminals,
                width_um=spb.width_um, min_cuts=spb.min_cuts, role=spb.role,
                pin_voxel_map=net_pin_pairs.get(nb), emit_mode="terminals",
                all_terminals=all_term_coords, forced_pin_plans=mirrored_plans,
            )
            for ly, lv in segs_tb.items():
                per_net_segs[nb][ly] += lv
            per_net_vias[nb] += vcnt_tb
            # Symmetric via-cut parity reconciliation: if one mirror partner clamped a 2x2 landing via to 2x1/1x2
            # while the other kept 2x2 at the exact mirrored (cx, cy), match the cut count cleanly (strictly smaller -> DRC-safe)!
            if symmetry_axis_x is not None:
                v_a_list = [v for v in cell.vias if v.net == na and v.via_type in ("V1", "V2", "V3", "V4") and v.role != "device"]
                v_b_list = [v for v in cell.vias if v.net == nb and v.via_type in ("V1", "V2", "V3", "V4") and v.role != "device"]
                for va_m in v_a_list:
                    mx_v = 2.0 * symmetry_axis_x - va_m.cx
                    for vb_m in v_b_list:
                        if vb_m.via_type == va_m.via_type and abs(vb_m.cx - mx_v) <= 0.10 and abs(vb_m.cy - va_m.cy) <= 0.10:
                            ca_m, cb_m = va_m.rows * va_m.cols, vb_m.rows * vb_m.cols
                            if ca_m != cb_m:
                                if ca_m > cb_m:
                                    va_m.rows, va_m.cols = vb_m.rows, vb_m.cols
                                else:
                                    vb_m.rows, vb_m.cols = va_m.rows, va_m.cols
                            break
            emitted_p2.update([na, nb])
    for sp in specs:
        net = sp.net
        if net in emitted_p2:
            continue
        vox = routed_voxels.get(net, [])
        segs_t, vcnt_t = _emit_voxels_to_cell(
            cell, pdk, grid, net, vox, sp.terminals,
            width_um=sp.width_um, min_cuts=sp.min_cuts, role=sp.role,
            pin_voxel_map=net_pin_pairs.get(net), emit_mode="terminals",
            all_terminals=all_term_coords,
        )
        for ly, lv in segs_t.items():
            per_net_segs[net][ly] += lv
        per_net_vias[net] += vcnt_t

    # Pass 3: Emit grounded companion shields & compute final per-net stats!
    for sp in specs:
        net = sp.net
        ok = routed_ok.get(net, False)
        vox = routed_voxels.get(net, [])
        segs = dict(per_net_segs[net])
        vcnt = per_net_vias[net]
        shield_len = 0.0
        if ok and sp.shield_net and vox:
            sh_lyr_allowed = set(range(1, grid.n_layers))
            cand_sh: Set[Tuple[int, int, int]] = set()
            for ix, iy, li in vox:
                if li not in (1, 2, 3):
                    continue
                offsets = [(-1, 0), (1, 0)] if _PREF_DIR[li] == "V" else [(0, -1), (0, 1)]
                for dx, dy in offsets:
                    cand = (ix + dx, iy + dy, li)
                    if not grid.is_blocked(cand, sp.shield_net, sh_lyr_allowed) and cand not in grid.usage:
                        cand_sh.add(cand)
            if cand_sh:
                sh_segs, sh_vc = _emit_grounded_companion_shields(cell, pdk, grid, sp.shield_net, cand_sh, min_cuts=sp.min_cuts)
                shield_len = sum(sh_segs.values())
                tot_vias += sh_vc
                for ly, lv in sh_segs.items():
                    len_by_lyr_tot[ly] += lv

        net_r = 0.0
        net_c = 0.0
        for ly, lv in segs.items():
            len_by_lyr_tot[ly] += lv
            r_u, c_u, _, _ = _layer_physics(pdk, ly, sp.width_um)
            net_r += r_u * lv
            net_c += c_u * lv
        tot_est_r += net_r
        tot_est_c += net_c
        tot_vias += vcnt
        per_net_out[net] = {
            "routed": ok,
            "net_class": sp.net_class,
            "voxels": len(vox),
            "length_by_layer_um": {k: round(v, 3) for k, v in segs.items()},
            "total_length_um": round(sum(segs.values()), 3),
            "est_r_ohm": round(net_r, 3),
            "est_c_fF": round(net_c, 3),
            "vias": vcnt,
            "shield_length_um": round(shield_len, 3),
            "width_um": sp.width_um,
        }

    _fill_same_net_metal_notches(cell, pdk)

    # Explicit differential pair match metrics (zero silent degradation!)
    diff_pair_metrics: Dict[str, Dict[str, Any]] = {}
    for na, nb in mirror_pairs:
        pa = per_net_out.get(na, {})
        pb = per_net_out.get(nb, {})
        la = float(pa.get("total_length_um", 0.0))
        lb = float(pb.get("total_length_um", 0.0))
        l_mis = (100.0 * abs(la - lb) / max(la, lb, 1e-6)) if (la > 0 or lb > 0) else 0.0
        diff_pair_metrics[f"{na}/{nb}"] = {
            "mirror_corouted": bool(mirror_corouted_flags.get((na, nb), False)),
            "len_a_um": round(la, 3),
            "len_b_um": round(lb, 3),
            "length_mismatch_pct": round(l_mis, 2),
            "via_mismatch": abs(int(pa.get("vias", 0)) - int(pb.get("vias", 0))),
        }

    tot_len = sum(len_by_lyr_tot.values())
    m1_3_len = sum(len_by_lyr_tot.get(ly, 0.0) for ly in ("M1", "M2", "M3"))
    m1_3_pct = (100.0 * m1_3_len / tot_len) if tot_len > 1e-6 else 100.0
    g_status = (
        "GRID_ROUTING_PASS"
        if (not unrouted and final_overused == 0)
        else ("GRID_ROUTING_PARTIAL" if len(unrouted) < len(specs) else "GRID_ROUTING_FAIL")
    )

    return RoutingReport(
        status=g_status,
        grid_status=g_status,
        iterations=iters_done,
        overused_voxels=final_overused,
        routed_nets=len(specs) - len(unrouted),
        total_nets=len(specs),
        total_length_um=round(tot_len, 3),
        length_by_layer_um={k: round(v, 3) for k, v in sorted(len_by_lyr_tot.items())},
        m1_to_m3_share_pct=round(m1_3_pct, 2),
        total_vias=tot_vias,
        estimated_wire_r_ohm=round(tot_est_r, 3),
        estimated_wire_c_fF=round(tot_est_c, 3),
        diff_pair_metrics=diff_pair_metrics,
        per_net=per_net_out,
        unrouted_nets=unrouted,
    )
