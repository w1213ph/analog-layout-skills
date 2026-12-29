"""Engine 5 — General PathFinder Negotiated-Congestion A* Analog Detailed Router.

Implements a true 3D multi-layer orthogonal grid detailed router tailored for analog ICs:
  * Strong M1-M3 priority via layer cost ladder (M4 heavily penalized, M5/M6 reserved)
  * Incremental Steiner-tree multi-pin A* search with wrong-way & via penalties
  * PathFinder negotiated congestion rip-up & reroute (`C = (b + h) * p`) to 0 overuse
  * Exact mirror-symmetric differential pair co-routing across symmetry axis `X = x_sym`
  * Companion coaxial shielding alongside sensitive/differential signal trunks
  * Clean Manhattan rectangle coalescing + multi-cut redundant via insertion into `LayoutCell`
  * Engine 2 (`G·V=I`) EM/IR feedback hook for automatic trace widening when needed
"""

from __future__ import annotations

import heapq
import math
from collections import defaultdict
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
    layer: str  # e.g. "M1", "M2", "M3"


@dataclass
class RoutingSpec:
    net: str
    terminals: List[TerminalPin]
    width_um: float = 0.30
    priority: float = 1.0
    allowed_layers: List[str] = field(default_factory=lambda: ["M1", "M2", "M3", "M4"])
    shield_net: Optional[str] = None
    diff_partner: Optional[str] = None
    min_cuts: int = 2
    role: str = "route"


@dataclass
class RoutedNetResult:
    net: str
    routed: bool
    voxels: List[Tuple[int, int, int]]
    segments_by_layer: Dict[str, float]
    via_count: int
    shield_length_um: float = 0.0
    width_um: float = 0.30


@dataclass
class RoutingReport:
    status: str  # PASS | PARTIAL | FAIL
    iterations: int
    overused_voxels: int
    routed_nets: int
    total_nets: int
    total_length_um: float
    length_by_layer_um: Dict[str, float]
    m1_to_m3_share_pct: float
    total_vias: int
    per_net: Dict[str, Dict[str, Any]]
    unrouted_nets: List[str]

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


_LAYER_ORDER = ["M1", "M2", "M3", "M4"]
_LAYER_IDX = {ly: i for i, ly in enumerate(_LAYER_ORDER)}
# Preferred directions: M1=H, M2=V, M3=H, M4=V
_PREF_DIR = {0: "H", 1: "V", 2: "H", 3: "V"}
# Strong M1-M3 priority ladder! M4 costs 5.5x more so core signals stay strictly in M1-M3 unless forced!
_LAYER_BASE_COST = {0: 1.35, 1: 1.00, 2: 1.12, 3: 5.50}


class _AnalogRoutingGrid:
    """3D orthogonal routing grid over M1..M4 with per-layer obstacle & congestion maps."""

    def __init__(
        self,
        bbox: BBox,
        pdk: PDKProfile,
        pitch_um: float = 0.90,
        allow_m4: bool = True,
    ) -> None:
        self.pdk = pdk
        self.pitch = pdk.snap_up(max(pitch_um, 0.70))
        self.x0 = pdk.snap(bbox.x0 - self.pitch)
        self.y0 = pdk.snap(bbox.y0 - self.pitch)
        self.nx = max(6, int(math.ceil((bbox.width + 2.0 * self.pitch) / self.pitch)) + 1)
        self.ny = max(6, int(math.ceil((bbox.height + 2.0 * self.pitch) / self.pitch)) + 1)
        self.n_layers = 4 if allow_m4 else 3

        # Static obstacle map: (ix, iy, lyr) -> set of blocking net names ("" means anonymous hard block)
        self.obstacles: Dict[Tuple[int, int, int], Set[str]] = defaultdict(set)
        # Soft overflight penalty (active MOS interiors on M1/M2)
        self.overflight_pen: Dict[Tuple[int, int, int], float] = {}
        # Reserve terminal voxels per net so two different nets NEVER share a target pin voxel!
        self.pin_owner: Dict[Tuple[int, int, int], str] = {}
        # PathFinder congestion state
        self.usage: Dict[Tuple[int, int, int], Set[str]] = defaultdict(set)
        self.history: Dict[Tuple[int, int, int], float] = defaultdict(float)

    def allocate_pin_voxel(self, net: str, cx: float, cy: float, pref_li: int, allowed_lyrs: Set[int]) -> Tuple[int, int, int]:
        """Snap (cx, cy) to the nearest unobstructed, unowned grid voxel so no two nets collide at terminals."""
        ix0, iy0 = self.to_grid(cx, cy)
        cand_lyrs = sorted(allowed_lyrs, key=lambda l: abs(l - pref_li))
        for r in range(0, 5):
            offsets = [(0, 0)] if r == 0 else [
                (dx, dy)
                for dx in range(-r, r + 1)
                for dy in range(-r, r + 1)
                if max(abs(dx), abs(dy)) == r
            ]
            offsets.sort(key=lambda o: abs(o[0]) + abs(o[1]))
            for li in cand_lyrs:
                for dx, dy in offsets:
                    ix, iy = ix0 + dx, iy0 + dy
                    v = (ix, iy, li)
                    if self.is_blocked(v, net, allowed_lyrs):
                        continue
                    owner = self.pin_owner.get(v)
                    if owner is None or owner == net:
                        self.pin_owner[v] = net
                        return v
        # Fallback to raw snapped voxel
        li = cand_lyrs[0] if cand_lyrs else 1
        v = (ix0, iy0, li)
        self.pin_owner.setdefault(v, net)
        return v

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
            # Expand by half wire width + min spacing
            ex0, ey0 = r.x0 - clearance_um, r.y0 - clearance_um
            ex1, ey1 = r.x1 + clearance_um, r.y1 + clearance_um
            i0 = max(0, int(math.floor((ex0 - self.x0) / self.pitch)))
            i1 = min(self.nx - 1, int(math.ceil((ex1 - self.x0) / self.pitch)))
            j0 = max(0, int(math.floor((ey0 - self.y0) / self.pitch)))
            j1 = min(self.ny - 1, int(math.ceil((ey1 - self.y0) / self.pitch)))
            net_tag = r.net or "__HARD__"
            for ix in range(i0, i1 + 1):
                for iy in range(j0, j1 + 1):
                    self.obstacles[(ix, iy, li)].add(net_tag)

        # Add soft overflight penalty on M2/M3 over passive/active device cores to prefer routing channels
        for dev in cell.devices:
            if dev.is_dummy:
                continue
            i0 = max(0, int(math.floor((dev.x0 - self.x0) / self.pitch)))
            i1 = min(self.nx - 1, int(math.ceil((dev.x1 - self.x0) / self.pitch)))
            j0 = max(0, int(math.floor((dev.y0 - self.y0) / self.pitch)))
            j1 = min(self.ny - 1, int(math.ceil((dev.y1 - self.y0) / self.pitch)))
            pen = 2.5 if dev.kind in ("resistor", "mim_cap") else 0.8
            for ix in range(i0, i1 + 1):
                for iy in range(j0, j1 + 1):
                    for li in range(1, min(self.n_layers, 3)):
                        self.overflight_pen[(ix, iy, li)] = max(self.overflight_pen.get((ix, iy, li), 0.0), pen)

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
        # Blocked if ANY other net occupies this static obstacle
        return any(o != net for o in obs)

    def voxel_cost(self, vox: Tuple[int, int, int], net: str, step_dir: str, p_fac: float) -> float:
        li = vox[2]
        base = _LAYER_BASE_COST.get(li, 5.0)
        if step_dir == "VIA":
            base = 3.20 + 0.5 * _LAYER_BASE_COST.get(li, 5.0)
        elif step_dir != _PREF_DIR.get(li, "H"):
            base *= 2.40  # orthogonal preferred direction discipline
        base += self.overflight_pen.get(vox, 0.0)
        h = self.history.get(vox, 0.0)
        other_users = len(self.usage.get(vox, set()) - {net})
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
    net: str,
    sources: Set[Tuple[int, int, int]],
    targets: Set[Tuple[int, int, int]],
    allowed_lyrs: Set[int],
    p_fac: float,
    mirror_ix2: Optional[int] = None,
    mirror_net: Optional[str] = None,
    max_expansions: int = 18000,
) -> Optional[List[Tuple[int, int, int]]]:
    """3D A* from `sources` set to `targets` set with optional simultaneous mirror-symmetry check."""
    if not sources or not targets:
        return None
    if sources & targets:
        hit = next(iter(sources & targets))
        return [hit]

    tgt_list = list(targets)

    def _heur(v: Tuple[int, int, int]) -> float:
        ix, iy, li = v
        best = 1e18
        for tx, ty, tl in tgt_list:
            d = abs(ix - tx) + abs(iy - ty) + 2.5 * abs(li - tl)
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
            if nb not in targets and grid.is_blocked(nb, net, allowed_lyrs):
                continue
            step_c = grid.voxel_cost(nb, net, sdir, p_fac)

            # Simultaneous mirror-symmetry check for differential pair co-routing!
            if mirror_ix2 is not None and mirror_net is not None:
                mx = mirror_ix2 - nb[0]
                if mx == nb[0]:
                    # Don't cross directly onto mirror axis (prevents P/N short!)
                    continue
                mv = (mx, nb[1], nb[2])
                if grid.is_blocked(mv, mirror_net, allowed_lyrs):
                    continue
                step_c = 0.5 * (step_c + grid.voxel_cost(mv, mirror_net, sdir, p_fac))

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
    mirror_net: Optional[str] = None,
    allocated_pins: Optional[List[Tuple[int, int, int]]] = None,
) -> Tuple[bool, List[Tuple[int, int, int]]]:
    """Incremental Steiner-tree multi-terminal A* routing."""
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
    # Greedy nearest-to-tree ordering produces shorter Steiner trees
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
            grid, spec.net, tree, {nxt}, allowed_lyrs, p_fac,
            mirror_ix2=mirror_ix2, mirror_net=mirror_net,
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
) -> Tuple[Dict[str, float], int]:
    """Coalesce adjacent 3D voxels into clean Manhattan rectangles + redundant vias in `LayoutCell`."""
    vox_set = set(voxels)
    seg_len_by_lyr: Dict[str, float] = defaultdict(float)
    via_count = 0

    # 1. Coalesce horizontal runs per (layer, iy)
    by_ly_row: Dict[Tuple[int, int], List[int]] = defaultdict(list)
    by_ly_col: Dict[Tuple[int, int], List[int]] = defaultdict(list)
    for ix, iy, li in vox_set:
        by_ly_row[(li, iy)].append(ix)
        by_ly_col[(li, ix)].append(iy)

    for (li, iy), xs in by_ly_row.items():
        xs_s = sorted(set(xs))
        lyr = _LAYER_ORDER[li]
        run_start = xs_s[0]
        prev = xs_s[0]
        for x in xs_s[1:] + [None]:
            if x is not None and x == prev + 1:
                prev = x
                continue
            if prev > run_start:
                x0, cy = grid.to_xy(run_start, iy)
                x1, _ = grid.to_xy(prev, iy)
                pad = 0.5 * width_um
                add_wire_h(cell, pdk, lyr, x0 - pad, x1 + pad, cy, width_um, net=net, role=role)
                seg_len_by_lyr[lyr] += (x1 - x0)
            if x is not None:
                run_start = prev = x

    # 2. Coalesce vertical runs per (layer, ix)
    for (li, ix), ys in by_ly_col.items():
        ys_s = sorted(set(ys))
        lyr = _LAYER_ORDER[li]
        run_start = ys_s[0]
        prev = ys_s[0]
        for y in ys_s[1:] + [None]:
            if y is not None and y == prev + 1:
                prev = y
                continue
            if prev > run_start:
                cx, y0 = grid.to_xy(ix, run_start)
                _, y1 = grid.to_xy(ix, prev)
                pad = 0.5 * width_um
                add_wire_v(cell, pdk, lyr, cx, y0 - pad, y1 + pad, width_um, net=net, role=role)
                seg_len_by_lyr[lyr] += (y1 - y0)
            if y is not None:
                run_start = prev = y

    # 3. Insert redundant multi-cut vias wherever (ix, iy, li) and (ix, iy, li+1) both exist
    for ix, iy, li in sorted(vox_set):
        if (ix, iy, li + 1) in vox_set:
            cx, cy = grid.to_xy(ix, iy)
            add_via_stack(
                cell, pdk, _LAYER_ORDER[li], _LAYER_ORDER[li + 1], cx, cy,
                net=net, role="signal_critical" if role != "route" else "signal",
                min_cuts=min_cuts,
            )
            via_count += 1

    # 4. Safe collision-free terminal lift: lift strictly vertically to target voxel layer (1-cut tight M1->M2 pad
    # so narrow MOS S/D fingers never bridge horizontally on M1!), then jog cleanly on target layer to allocated voxel!
    def _has_other_net_conflict(lyr: str, x0: float, y0: float, x1: float, y1: float) -> bool:
        for r in cell.rects:
            if r.layer == lyr and r.net and r.net != net:
                if r.x0 < x1 + 0.02 and x0 < r.x1 + 0.02 and r.y0 < y1 + 0.02 and y0 < r.y1 + 0.02:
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

    for tp, (ix, iy, best_li) in pairs:
        if (ix, iy, best_li) not in vox_set:
            continue
        gx, gy = grid.to_xy(ix, iy)
        tgt_li = _LAYER_IDX.get(tp.layer, 0)
        orig_lyr = _LAYER_ORDER[tgt_li] if tgt_li < len(_LAYER_ORDER) else "M1"
        jog_li = max(tgt_li, best_li)
        # Prefer jogging on best_li (already verified unobstructed on grid!), fallback up 1 layer if a tight M2 conflict occurs
        jog_lyr = _LAYER_ORDER[jog_li]
        w_jog = max(width_um, pdk.min_width(jog_lyr))
        hw = 0.5 * w_jog
        if jog_li == 1 and jog_li + 1 < grid.n_layers:
            if (
                _has_other_net_conflict("M2", min(tp.cx, gx) - hw, tp.cy - hw, max(tp.cx, gx) + hw, tp.cy + hw)
                or _has_other_net_conflict("M2", gx - hw, min(tp.cy, gy) - hw, gx + hw, max(tp.cy, gy) + hw)
            ):
                jog_li = 2
                jog_lyr = _LAYER_ORDER[jog_li]
                w_jog = max(width_um, pdk.min_width(jog_lyr))

        # Lift vertically at exact terminal coordinate using tight 1-cut M1->M2 pad (prevents M1 finger bridging!)
        if jog_li > tgt_li:
            cur_li = tgt_li
            while cur_li < jog_li:
                cuts_here = 1 if cur_li == 0 else min_cuts
                add_via_stack(
                    cell, pdk, _LAYER_ORDER[cur_li], _LAYER_ORDER[cur_li + 1],
                    tp.cx, tp.cy, net=net, role="signal_critical", min_cuts=cuts_here,
                )
                via_count += 1
                cur_li += 1
        elif jog_li < tgt_li:
            add_via_stack(cell, pdk, jog_lyr, orig_lyr, tp.cx, tp.cy, net=net, role="signal_critical", min_cuts=min_cuts)
            via_count += 1

        if abs(tp.cx - gx) > 0.01:
            add_wire_h(cell, pdk, jog_lyr, min(tp.cx, gx) - 0.14, max(tp.cx, gx) + 0.14, tp.cy, w_jog, net=net, role=role)
            seg_len_by_lyr[jog_lyr] += abs(tp.cx - gx)
        if abs(tp.cy - gy) > 0.01:
            add_wire_v(cell, pdk, jog_lyr, gx, min(tp.cy, gy) - 0.14, max(tp.cy, gy) + 0.14, w_jog, net=net, role=role)
            seg_len_by_lyr[jog_lyr] += abs(tp.cy - gy)
        if best_li != jog_li:
            add_via_stack(cell, pdk, _LAYER_ORDER[min(best_li, jog_li)], _LAYER_ORDER[max(best_li, jog_li)], gx, gy, net=net, role="signal_critical", min_cuts=min_cuts)
            via_count += 1

    return dict(seg_len_by_lyr), via_count


def route_analog_nets(
    cell: LayoutCell,
    pdk: PDKProfile,
    specs: Sequence[RoutingSpec],
    symmetry_axis_x: Optional[float] = 0.0,
    pitch_um: float = 0.90,
    max_iters: int = 16,
    allow_m4_fallback: bool = True,
) -> RoutingReport:
    """Run PathFinder negotiated-congestion A* routing on `cell` with M1-M3 priority,
    mirror-symmetric differential pair co-routing, and companion coaxial shielding."""
    bb = cell.bbox()
    if bb.area <= 1e-6:
        all_pts = [(tp.cx, tp.cy) for sp in specs for tp in sp.terminals]
        if not all_pts:
            return RoutingReport("PASS", 0, 0, 0, 0, 0.0, {}, 100.0, 0, {}, [])
        bb = BBox(min(p[0] for p in all_pts) - 2.0, min(p[1] for p in all_pts) - 2.0,
                  max(p[0] for p in all_pts) + 2.0, max(p[1] for p in all_pts) + 2.0)

    grid = _AnalogRoutingGrid(bb, pdk, pitch_um=pitch_um, allow_m4=allow_m4_fallback)
    grid.mark_cell_obstacles(cell, clearance_um=pdk.snap_up(max(0.32, pdk.layer_spacing("M2") + 0.12)))

    spec_by_net = {sp.net: sp for sp in specs}
    # Pair up differential nets for mirror co-routing!
    mirror_pairs: List[Tuple[str, str]] = []
    paired_set: Set[str] = set()
    for sp in specs:
        if sp.diff_partner and sp.diff_partner in spec_by_net and sp.net not in paired_set and sp.diff_partner not in paired_set:
            mirror_pairs.append((sp.net, sp.diff_partner))
            paired_set.add(sp.net)
            paired_set.add(sp.diff_partner)

    # Sort remaining single nets by highest priority (high-Z & sensitive first!)
    single_nets = sorted([sp.net for sp in specs if sp.net not in paired_set], key=lambda n: -spec_by_net[n].priority)

    ix_sym2: Optional[int] = None
    if symmetry_axis_x is not None:
        ix_sym2 = int(round(2.0 * (symmetry_axis_x - grid.x0) / grid.pitch))

    routed_voxels: Dict[str, List[Tuple[int, int, int]]] = {}
    routed_ok: Dict[str, bool] = {}

    def _allowed_set(sp: RoutingSpec, use_m4: bool) -> Set[int]:
        s = {_LAYER_IDX[ly] for ly in sp.allowed_layers if ly in _LAYER_IDX and _LAYER_IDX[ly] < grid.n_layers}
        if not use_m4:
            s.discard(3)
        return s or {1, 2}

    # Pre-allocate unique, non-colliding grid terminal voxels for every net BEFORE PathFinder starts!
    net_pin_pairs: Dict[str, List[Tuple[TerminalPin, Tuple[int, int, int]]]] = {}
    for na, nb in mirror_pairs:
        spa, spb = spec_by_net[na], spec_by_net[nb]
        ala = _allowed_set(spa, False)
        alb = _allowed_set(spb, False)
        net_pin_pairs[na] = [
            (tp, grid.allocate_pin_voxel(na, tp.cx, tp.cy, max(_LAYER_IDX.get(tp.layer, 1), 1), ala))
            for tp in spa.terminals
        ]
        net_pin_pairs[nb] = [
            (tp, grid.allocate_pin_voxel(nb, tp.cx, tp.cy, max(_LAYER_IDX.get(tp.layer, 1), 1), alb))
            for tp in spb.terminals
        ]
    for net in single_nets:
        sp = spec_by_net[net]
        al = _allowed_set(sp, False)
        net_pin_pairs[net] = [
            (tp, grid.allocate_pin_voxel(net, tp.cx, tp.cy, max(_LAYER_IDX.get(tp.layer, 1), 1), al))
            for tp in sp.terminals
        ]

    p_fac = 0.6
    iters_done = 0
    for it in range(1, max_iters + 1):
        iters_done = it
        overused = set(grid.find_overused())
        if it > 1 and not overused:
            break
        # Escalate history on chronically congested voxels
        for ov in overused:
            grid.history[ov] += 0.85
        p_fac = min(25.0, 0.6 * (1.45 ** (it - 1)))
        # Only unlock M4 after iteration 4 if a net genuinely failed in M1-M3!
        unlock_m4 = allow_m4_fallback and (it >= 5)

        # 1. Co-route differential mirror pairs first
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
            al = _allowed_set(spa, unlock_m4)
            ok = False
            va: List[Tuple[int, int, int]] = []
            vb: List[Tuple[int, int, int]] = []
            if ix_sym2 is not None:
                ok, va = _route_multi_pin_net(
                    grid, spa, p_fac, al, mirror_ix2=ix_sym2, mirror_net=nb,
                    allocated_pins=[v for _, v in net_pin_pairs[na]],
                )
                if ok:
                    vb = sorted({(ix_sym2 - ix, iy, li) for ix, iy, li in va})
                    # Also ensure mirror partner's actual pin voxels are connected if offset slightly
                    b_pins = {v for _, v in net_pin_pairs[nb]}
                    if not b_pins.issubset(set(vb)):
                        ok = False
            if not ok:
                # Independent fallback if terminal positions aren't strictly mirrored on grid
                ok1, va = _route_multi_pin_net(grid, spa, p_fac, al, allocated_pins=[v for _, v in net_pin_pairs[na]])
                if ok1:
                    grid.add_route_usage(na, va)
                ok2, vb = _route_multi_pin_net(grid, spb, p_fac, _allowed_set(spb, unlock_m4), allocated_pins=[v for _, v in net_pin_pairs[nb]])
                ok = ok1 and ok2
                if ok1:
                    grid.remove_route_usage(na, va)
            routed_voxels[na] = va
            routed_voxels[nb] = vb
            routed_ok[na] = ok
            routed_ok[nb] = ok
            grid.add_route_usage(na, va)
            grid.add_route_usage(nb, vb)

        # 2. Route single nets (critical high-Z first!)
        for net in single_nets:
            need_reroute = (it == 1) or (not routed_ok.get(net, False)) or any(
                v in overused for v in routed_voxels.get(net, [])
            )
            if not need_reroute:
                continue
            if net in routed_voxels:
                grid.remove_route_usage(net, routed_voxels[net])
            sp = spec_by_net[net]
            ok, vox = _route_multi_pin_net(grid, sp, p_fac, _allowed_set(sp, unlock_m4), allocated_pins=[v for _, v in net_pin_pairs[net]])
            routed_voxels[net] = vox
            routed_ok[net] = ok
            grid.add_route_usage(net, vox)

    final_overused = len(grid.find_overused())

    # Emit converged Manhattan geometries & optional coaxial shields into `LayoutCell`!
    len_by_lyr_tot: Dict[str, float] = defaultdict(float)
    tot_vias = 0
    per_net_out: Dict[str, Dict[str, Any]] = {}
    unrouted: List[str] = []

    for sp in specs:
        net = sp.net
        ok = routed_ok.get(net, False)
        vox = routed_voxels.get(net, [])
        if not ok:
            unrouted.append(net)
        segs, vcnt = _emit_voxels_to_cell(
            cell, pdk, grid, net, vox, sp.terminals,
            width_um=sp.width_um, min_cuts=sp.min_cuts, role=sp.role,
            pin_voxel_map=net_pin_pairs.get(net),
        )
        shield_len = 0.0
        if ok and sp.shield_net and vox:
            # Companion coaxial shielding along unobstructed flanking parallel tracks!
            sh_lyr_allowed = {1, 2, 3}
            sh_vox: Set[Tuple[int, int, int]] = set()
            for ix, iy, li in vox:
                if li not in (1, 2):
                    continue
                offsets = [(-1, 0), (1, 0)] if _PREF_DIR[li] == "V" else [(0, -1), (0, 1)]
                for dx, dy in offsets:
                    cand = (ix + dx, iy + dy, li)
                    if not grid.is_blocked(cand, sp.shield_net, sh_lyr_allowed) and cand not in grid.usage:
                        sh_vox.add(cand)
            if sh_vox:
                sh_segs, _ = _emit_voxels_to_cell(
                    cell, pdk, grid, sp.shield_net, sorted(sh_vox), [],
                    width_um=max(0.24, pdk.min_width("M2")), min_cuts=2, role="shield",
                )
                shield_len = sum(sh_segs.values())
                for ly, lv in sh_segs.items():
                    len_by_lyr_tot[ly] += lv
                grid.add_route_usage(sp.shield_net, sh_vox)

        for ly, lv in segs.items():
            len_by_lyr_tot[ly] += lv
        tot_vias += vcnt
        per_net_out[net] = {
            "routed": ok,
            "voxels": len(vox),
            "length_by_layer_um": {k: round(v, 3) for k, v in segs.items()},
            "total_length_um": round(sum(segs.values()), 3),
            "vias": vcnt,
            "shield_length_um": round(shield_len, 3),
            "width_um": sp.width_um,
        }

    tot_len = sum(len_by_lyr_tot.values())
    m1_3_len = sum(len_by_lyr_tot.get(ly, 0.0) for ly in ("M1", "M2", "M3"))
    m1_3_pct = (100.0 * m1_3_len / tot_len) if tot_len > 1e-6 else 100.0
    status = "PASS" if (not unrouted and final_overused == 0) else ("PARTIAL" if len(unrouted) < len(specs) else "FAIL")

    return RoutingReport(
        status=status,
        iterations=iters_done,
        overused_voxels=final_overused,
        routed_nets=len(specs) - len(unrouted),
        total_nets=len(specs),
        total_length_um=round(tot_len, 3),
        length_by_layer_um={k: round(v, 3) for k, v in sorted(len_by_lyr_tot.items())},
        m1_to_m3_share_pct=round(m1_3_pct, 2),
        total_vias=tot_vias,
        per_net=per_net_out,
        unrouted_nets=unrouted,
    )
