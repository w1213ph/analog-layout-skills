"""Engine 2 — Resistive Mesh Extraction & Modified Nodal Analysis (G·V = I) Solver.

Replaces naive bounding-box/single-trunk EM and resistance approximations with a real
multi-layer resistive network extracted directly from Layout IR metal rectangles, vias,
pins, device terminals, guard rings, and shields.

Capabilities:
1. Exact Orthogonal Resistive Mesh Extraction:
   - Splits every metal rect into piecewise segments at same-layer intersections,
     via landings, pin ports, and active device terminal taps.
   - Models exact sheet resistance R = R_sheet * L / W and per-via-cluster R = R_via / N_cuts.
2. Modified Nodal Analysis (G · V = I):
   - Pure-Python linear solver (Gaussian elimination with partial pivoting; uses numpy when
     available for large meshes) with zero mandatory heavy dependencies.
   - Solves exact node voltages V_i (mV), branch currents I_e (mA), and via currents I_v (mA).
   - Computes exact Thevenin point-to-point equivalent resistance R_eq(A, B) across arbitrary
     parallel/meshed multi-layer routes (for true resistance matching & guard-ring/shield impedance).
3. Physics-Based Audits (Checklist #28, #34-#41, #43, #48):
   - LOCAL_SEGMENT_EM_VIOLATION: catches narrow neck / branch EM bottlenecks.
   - LOCAL_VIA_EM_BOTTLENECK: catches single/overloaded via clusters even when total net vias are high.
   - CURRENT_CROWDING_RISK: catches abrupt narrow necks carrying high current density.
   - STATIC_IR_DROP_EXCEEDED: worst-case pin-to-device IR drop on supply/bias rails.
   - SOURCE_IR_MISMATCH: Source equipotential delta across matched current-mirror / diff-pair units.
   - GUARD_RING_HIGH_IMPEDANCE / SHIELD_HIGH_IMPEDANCE: actual MNA grounding impedance R_gnd.
   - DIFF_RESISTANCE_MISMATCH: true MNA R_eq comparison between P and N differential branches.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from ..ir import BBox, DeviceInstance, LayoutCell, Pin, Rect, ViaArray
from ..pdk import PDKProfile

_METAL_LAYERS = ("LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")
_CORNER_SQUARES = 0.56  # Classic rectangular 90-deg bend sheet-square factor


@dataclass
class ResNode:
    node_id: int
    layer: str
    x: float
    y: float
    kind: str = "junction"  # pin | terminal | via | junction | guard_far | shield_far
    label: str = ""
    device_name: Optional[str] = None
    terminal_name: Optional[str] = None


@dataclass
class ResEdge:
    u: int
    v: int
    r_ohm: float
    kind: str  # metal | via | bridge
    layer: str
    width_um: float
    length_um: float
    i_max_mA: float
    cuts: int = 0
    bbox: Optional[List[float]] = None
    via_type: Optional[str] = None


@dataclass
class ResistiveNetGraph:
    net: str
    nodes: List[ResNode]
    edges: List[ResEdge]
    pin_node_ids: List[int]
    terminal_node_ids: Dict[Tuple[str, str], int]  # (device_name, term_name) -> node_id
    guard_node_ids: List[int]
    shield_node_ids: List[int]


@dataclass
class Engine2Violation:
    gate: str
    code: str
    severity: str
    message: str
    bbox: Optional[List[float]] = None
    net: str = ""


@dataclass
class NetElectricalResult:
    net: str
    node_count: int
    edge_count: int
    total_i_mA: float
    max_ir_drop_mV: float
    r_eq_worst_ohm: float
    max_seg_em_ratio: float
    max_via_em_ratio: float
    guard_r_max_ohm: Optional[float] = None
    shield_r_max_ohm: Optional[float] = None
    device_voltages_mV: Dict[str, float] = field(default_factory=dict)


@dataclass
class ResistiveAuditReport:
    status: str  # PASS | FAIL
    metrics: Dict[str, Any] = field(default_factory=dict)
    net_results: Dict[str, NetElectricalResult] = field(default_factory=dict)
    source_equipotential_mV: Dict[str, float] = field(default_factory=dict)
    diff_r_eq_ohm: Dict[str, Dict[str, float]] = field(default_factory=dict)
    violations: List[Engine2Violation] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "status": self.status,
            "metrics": self.metrics,
            "net_results": {k: asdict(v) for k, v in self.net_results.items()},
            "source_equipotential_mV": self.source_equipotential_mV,
            "diff_r_eq_ohm": self.diff_r_eq_ohm,
            "violations": [asdict(v) for v in self.violations],
        }


# ---------------------------------------------------------------------------
# Pure-Python Exact Dense Linear Solver (Gaussian Elimination w/ Partial Pivot)
# ---------------------------------------------------------------------------

def _solve_linear_system(a: List[List[float]], b: List[float]) -> Optional[List[float]]:
    """Solve A·x = b with partial pivoting (uses numpy if installed and n >= 80, pure Python otherwise)."""
    n = len(b)
    if n == 0:
        return []
    if n >= 80:
        try:
            import numpy as np  # type: ignore

            sol = np.linalg.solve(np.asarray(a, dtype=float), np.asarray(b, dtype=float))
            if not np.all(np.isfinite(sol)):
                return None
            return [float(v) for v in sol]
        except Exception:
            pass

    mat = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        piv = col
        max_v = abs(mat[col][col])
        for row in range(col + 1, n):
            av = abs(mat[row][col])
            if av > max_v:
                max_v = av
                piv = row
        if max_v < 1e-15:
            return None
        if piv != col:
            mat[col], mat[piv] = mat[piv], mat[col]
        diag = mat[col][col]
        inv_d = 1.0 / diag
        row_c = mat[col]
        for j in range(col, n + 1):
            row_c[j] *= inv_d
        for row in range(col + 1, n):
            fac = mat[row][col]
            if abs(fac) < 1e-18:
                continue
            row_r = mat[row]
            for j in range(col, n + 1):
                row_r[j] -= fac * row_c[j]

    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = mat[i][n]
        row_i = mat[i]
        for j in range(i + 1, n):
            s -= row_i[j] * x[j]
        x[i] = s
    if not all(math.isfinite(v) for v in x):
        return None
    return x


def solve_mna_voltages(
    n_nodes: int,
    edges: Sequence[ResEdge],
    ref_nodes: Sequence[int],
    currents_mA: Dict[int, float],
) -> Tuple[Dict[int, float], Dict[int, float]]:
    """Solve G · V = I on the connected component(s) reaching `ref_nodes`.

    - Reference nodes are fixed at V = 0.0 mV.
    - `currents_mA[node]`: positive = current leaving node to ground/load (so V_node < 0 or
      we solve for positive voltage drop magnitude: injecting +I_mA at load nodes yields
      V_node [mV] = I_mA * R_ohm directly!).
    Returns:
      (node_voltage_drop_mV, edge_current_mA) where edge_current_mA[edge_idx] = (V[u] - V[v]) / R.
    """
    if n_nodes == 0 or not ref_nodes:
        return {}, {}

    adj: List[List[Tuple[int, float]]] = [[] for _ in range(n_nodes)]
    for e in edges:
        if e.u == e.v:
            continue
        r = max(e.r_ohm, 1e-6)
        g = 1.0 / r
        adj[e.u].append((e.v, g))
        adj[e.v].append((e.u, g))

    # BFS from ref_nodes to find all electrically connected nodes (disconnected islands are excluded cleanly)
    ref_set = {r for r in ref_nodes if 0 <= r < n_nodes}
    visited: Set[int] = set(ref_set)
    queue = list(ref_set)
    while queue:
        cur = queue.pop()
        for nb, _g in adj[cur]:
            if nb not in visited:
                visited.add(nb)
                queue.append(nb)

    unknowns = sorted(visited - ref_set)
    if not unknowns:
        return {r: 0.0 for r in ref_set}, {i: 0.0 for i in range(len(edges))}

    idx_map = {nid: idx for idx, nid in enumerate(unknowns)}
    m = len(unknowns)
    g_mat = [[0.0] * m for _ in range(m)]
    rhs = [0.0] * m

    for nid in unknowns:
        i = idx_map[nid]
        rhs[i] = float(currents_mA.get(nid, 0.0))
        diag = 0.0
        for nb, g_val in adj[nid]:
            diag += g_val
            if nb in idx_map:
                g_mat[i][idx_map[nb]] -= g_val
        g_mat[i][i] += diag

    sol = _solve_linear_system(g_mat, rhs)
    if sol is None:
        return {r: 0.0 for r in ref_set}, {}

    v_mV: Dict[int, float] = {r: 0.0 for r in ref_set}
    for nid, idx in idx_map.items():
        v_mV[nid] = sol[idx]

    edge_i_mA: Dict[int, float] = {}
    for eidx, e in enumerate(edges):
        if e.u in v_mV and e.v in v_mV:
            edge_i_mA[eidx] = (v_mV[e.u] - v_mV[e.v]) / max(e.r_ohm, 1e-6)
    return v_mV, edge_i_mA


def batch_equivalent_resistances_ohm(
    graph: ResistiveNetGraph,
    src_nodes: Sequence[int],
    dst_nodes: Sequence[int],
) -> Dict[int, float]:
    """Compute exact Thevenin R_eq (Ohm) from `src_nodes` to ALL `dst_nodes` in ONE matrix factorization!"""
    n_nodes = len(graph.nodes)
    if n_nodes == 0 or not src_nodes or not dst_nodes:
        return {}
    ref_set = {r for r in src_nodes if 0 <= r < n_nodes}
    out: Dict[int, float] = {}
    targets = []
    for d in dst_nodes:
        if d in ref_set:
            out[d] = 0.0
        elif 0 <= d < n_nodes and d not in out:
            targets.append(d)
    if not targets:
        return out

    adj: List[List[Tuple[int, float]]] = [[] for _ in range(n_nodes)]
    for e in graph.edges:
        if e.u == e.v:
            continue
        g = 1.0 / max(e.r_ohm, 1e-6)
        adj[e.u].append((e.v, g))
        adj[e.v].append((e.u, g))

    visited: Set[int] = set(ref_set)
    q = list(ref_set)
    while q:
        cur = q.pop()
        for nb, _ in adj[cur]:
            if nb not in visited:
                visited.add(nb)
                q.append(nb)

    unknowns = sorted(visited - ref_set)
    if not unknowns:
        return out
    idx_map = {nid: i for i, nid in enumerate(unknowns)}
    reach_tgts = [d for d in dict.fromkeys(targets) if d in idx_map]
    if not reach_tgts:
        return out

    m = len(unknowns)
    # Fast batched solve via numpy when available (100x+ speedup on large power/ground meshes!)
    try:
        import numpy as np  # type: ignore

        g_np = np.zeros((m, m), dtype=float)
        for nid in unknowns:
            i = idx_map[nid]
            diag = 0.0
            for nb, gv in adj[nid]:
                diag += gv
                if nb in idx_map:
                    g_np[i, idx_map[nb]] -= gv
            g_np[i, i] += diag
        rhs_np = np.zeros((m, len(reach_tgts)), dtype=float)
        for col, d in enumerate(reach_tgts):
            rhs_np[idx_map[d], col] = 1.0
        sol = np.linalg.solve(g_np, rhs_np)
        for col, d in enumerate(reach_tgts):
            v = float(sol[idx_map[d], col])
            if math.isfinite(v):
                out[d] = max(0.0, v)
        return out
    except Exception:
        pass

    # Pure-Python fallback when numpy is unavailable
    for d in reach_tgts:
        v = equivalent_resistance_ohm(graph, src_nodes, d)
        if v is not None:
            out[d] = v
    return out


def equivalent_resistance_ohm(
    graph: ResistiveNetGraph,
    src_nodes: Sequence[int],
    dst_node: int,
) -> Optional[float]:
    """Compute exact Thevenin equivalent resistance (Ohm) between reference `src_nodes` and `dst_node`."""
    if not src_nodes or dst_node < 0 or dst_node >= len(graph.nodes):
        return None
    if dst_node in set(src_nodes):
        return 0.0
    v_mV, _ = solve_mna_voltages(len(graph.nodes), graph.edges, src_nodes, {dst_node: 1.0})
    if dst_node not in v_mV:
        return None
    return max(0.0, float(v_mV[dst_node]))


# ---------------------------------------------------------------------------
# Resistive Mesh Extractor from LayoutCell IR
# ---------------------------------------------------------------------------

def _via_bbox(va: ViaArray, pdk: PDKProfile) -> BBox:
    vspec = pdk.via(va.via_type)
    cs = float(vspec["cut_size_um"])
    sp = float(vspec["cut_spacing_um"])
    w = va.cols * cs + max(0, va.cols - 1) * sp
    h = va.rows * cs + max(0, va.rows - 1) * sp
    return BBox(va.cx - 0.5 * w, va.cy - 0.5 * h, va.cx + 0.5 * w, va.cy + 0.5 * h)


def extract_net_resistive_graph(
    cell: LayoutCell,
    pdk: PDKProfile,
    net_name: str,
    tol: float = 0.03,
) -> ResistiveNetGraph:
    """Extract a multi-layer orthogonal resistive graph for `net_name` directly from LayoutCell geometry."""
    metal_set = set(_METAL_LAYERS)
    rects = [r for r in cell.rects if r.net == net_name and r.layer in metal_set]
    vias = [v for v in cell.vias if v.net == net_name]
    pins = [p for p in cell.pins if p.name == net_name and p.layer in metal_set]

    nodes: List[ResNode] = []
    edges: List[ResEdge] = []
    pin_node_ids: List[int] = []
    terminal_node_ids: Dict[Tuple[str, str], int] = {}
    guard_node_ids: List[int] = []
    shield_node_ids: List[int] = []

    if not rects:
        return ResistiveNetGraph(net_name, nodes, edges, pin_node_ids, terminal_node_ids, guard_node_ids, shield_node_ids)

    def _add_node(
        layer: str, x: float, y: float, kind: str = "junction", label: str = "",
        dev: Optional[str] = None, term: Optional[str] = None,
    ) -> int:
        nid = len(nodes)
        nodes.append(ResNode(nid, layer, round(x, 4), round(y, 4), kind, label, dev, term))
        return nid

    # Collect active device terminal bboxes on this net
    dev_terms: List[Tuple[DeviceInstance, str, BBox]] = []
    for d in cell.devices:
        if d.is_dummy:
            continue
        for tname, nname in d.nets.items():
            if nname == net_name and tname in d.terminals:
                dev_terms.append((d, tname, BBox(*d.terminals[tname])))

    # Per-rect station registry: list of (axis_coord, x, y, kind, label, dev, term, key_tag)
    rect_stations: List[List[Tuple[float, float, float, str, str, Optional[str], Optional[str], Optional[Tuple[str, Any]]]]] = [
        [] for _ in range(len(rects))
    ]
    rect_horiz: List[bool] = [r.width >= r.height for r in rects]

    def _push_station(
        ridx: int, x: float, y: float, kind: str, label: str,
        dev: Optional[str] = None, term: Optional[str] = None,
        tag: Optional[Tuple[str, Any]] = None,
    ) -> None:
        r = rects[ridx]
        xc = min(max(x, r.x0), r.x1)
        yc = min(max(y, r.y0), r.y1)
        coord = xc if rect_horiz[ridx] else yc
        rect_stations[ridx].append((coord, xc, yc, kind, label, dev, term, tag))

    # 1. Endpoints for guard rings & shields so we measure impedance all the way to the farthest tip!
    for i, r in enumerate(rects):
        rcx, rcy = r.bbox.cx, r.bbox.cy
        if r.role == "guard":
            if rect_horiz[i]:
                _push_station(i, r.x0 + 0.05, rcy, "guard_far", "guard_end")
                _push_station(i, rcx, rcy, "guard_far", "guard_mid")
                _push_station(i, r.x1 - 0.05, rcy, "guard_far", "guard_end")
            else:
                _push_station(i, rcx, r.y0 + 0.05, "guard_far", "guard_end")
                _push_station(i, rcx, rcy, "guard_far", "guard_mid")
                _push_station(i, rcx, r.y1 - 0.05, "guard_far", "guard_end")
        elif r.role == "shield":
            if rect_horiz[i]:
                _push_station(i, r.x0 + 0.05, rcy, "shield_far", "shield_end")
                _push_station(i, r.x1 - 0.05, rcy, "shield_far", "shield_end")
            else:
                _push_station(i, rcx, r.y0 + 0.05, "shield_far", "shield_end")
                _push_station(i, rcx, r.y1 - 0.05, "shield_far", "shield_end")

    # 2. Same-layer rectangle intersections (canonical physical conductor layers so LI1==M1 on SMIC18!)
    overlap_pairs: List[Tuple[int, int, float, float]] = []
    by_layer: Dict[str, List[int]] = {}
    for i, r in enumerate(rects):
        by_layer.setdefault(pdk.canonical_conductor_layer(r.layer), []).append(i)

    for lyr, idxs in by_layer.items():
        for a_i in range(len(idxs)):
            i = idxs[a_i]
            bi = rects[i].bbox
            for b_i in range(a_i + 1, len(idxs)):
                j = idxs[b_i]
                bj = rects[j].bbox
                if bi.touches_or_intersects(bj, tol=tol):
                    ox0 = max(bi.x0, bj.x0)
                    oy0 = max(bi.y0, bj.y0)
                    ox1 = min(bi.x1, bj.x1)
                    oy1 = min(bi.y1, bj.y1)
                    cx = 0.5 * (ox0 + ox1)
                    cy = 0.5 * (oy0 + oy1)
                    pid = len(overlap_pairs)
                    overlap_pairs.append((i, j, cx, cy))
                    _push_station(i, cx, cy, "junction", f"ov_{pid}", tag=("ov", pid))
                    _push_station(j, cx, cy, "junction", f"ov_{pid}", tag=("ov", pid))

    # 3. Via landings (distribute elongated via arrays along their span so guard-ring/bus arrays model real 2D ties!)
    via_links: List[Tuple[int, int, int, int, float]] = []  # (link_id, via_idx, bot_rect_idx, top_rect_idx, frac_cuts)
    for vidx, va in enumerate(vias):
        vspec = pdk.via(va.via_type)
        bl = pdk.canonical_conductor_layer(vspec["bottom_layer"])
        tl = pdk.canonical_conductor_layer(vspec["top_layer"])
        if bl not in metal_set or tl not in metal_set:
            continue
        vbb = _via_bbox(va, pdk)
        b_cands = [i for i in by_layer.get(bl, []) if rects[i].bbox.touches_or_intersects(vbb, tol=tol)]
        t_cands = [i for i in by_layer.get(tl, []) if rects[i].bbox.touches_or_intersects(vbb, tol=tol)]
        if b_cands and t_cands:
            # Prefer non-pad route/power rects over tiny via pads when both exist
            b_pick = sorted(b_cands, key=lambda idx: (rects[idx].role.endswith("_pad"), -rects[idx].area))[0]
            t_pick = sorted(t_cands, key=lambda idx: (rects[idx].role.endswith("_pad"), -rects[idx].area))[0]
            span = max(vbb.width, vbb.height)
            if span > 2.0 and va.total_cuts >= 4:
                n_taps = min(va.total_cuts, max(3, int(math.ceil(span / 2.0)) + 1))
                horiz_v = vbb.width >= vbb.height
                pts = [
                    (vbb.x0 + vbb.width * k / (n_taps - 1), va.cy) if horiz_v else (va.cx, vbb.y0 + vbb.height * k / (n_taps - 1))
                    for k in range(n_taps)
                ]
            else:
                pts = [(va.cx, va.cy)]
            frac = 1.0 / len(pts)
            for px, py in pts:
                lid = len(via_links)
                via_links.append((lid, vidx, b_pick, t_pick, frac))
                _push_station(b_pick, px, py, "via", va.via_type, tag=("via_b", lid))
                _push_station(t_pick, px, py, "via", va.via_type, tag=("via_t", lid))

    # 4. Top-level Pins
    for pidx, p in enumerate(pins):
        pbb = p.bbox
        p_cands = [i for i in by_layer.get(pdk.canonical_conductor_layer(p.layer), []) if rects[i].bbox.touches_or_intersects(pbb, tol=tol)]
        if p_cands:
            pick = sorted(p_cands, key=lambda idx: -rects[idx].area)[0]
            _push_station(pick, pbb.cx, pbb.cy, "pin", p.name, tag=("pin", pidx))

    # 5. Active Device Terminals — distribute multi-finger MOS S/D currents across ALL parallel touching device fingers!
    for dt_idx, (dev, tname, tbb) in enumerate(dev_terms):
        pref_lyrs = ("M6", "M5", "M4", "M3") if dev.kind == "mim_cap" else ("M1", "LI1", "M2", "M3", "M4")
        if dev.kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos") and tname in ("S", "D"):
            # Find all parallel vertical device fingers touching this S/D terminal bar on M1/LI1
            finger_rects = [
                i for lyr in ("M1", "LI1")
                for i in by_layer.get(lyr, [])
                if rects[i].role == "device" and not rect_horiz[i] and rects[i].bbox.touches_or_intersects(tbb, tol=0.05)
            ]
            if len(finger_rects) >= 2:
                for f_k, r_idx in enumerate(sorted(finger_rects, key=lambda idx: rects[idx].bbox.cx)):
                    fr = rects[r_idx]
                    _push_station(
                        r_idx, fr.bbox.cx, fr.bbox.cy, "terminal", f"{dev.name}.{tname}#f{f_k}",
                        dev=dev.name, term=f"{tname}#f{f_k}", tag=("term", (dt_idx, f_k)),
                    )
                continue
        picked_r: Optional[int] = None
        for lyr in pref_lyrs:
            cands = [i for i in by_layer.get(lyr, []) if rects[i].bbox.touches_or_intersects(tbb, tol=0.05)]
            if cands:
                picked_r = sorted(cands, key=lambda idx: (rects[idx].role.endswith("_pad"), -rects[idx].area))[0]
                break
        if picked_r is not None:
            _push_station(picked_r, tbb.cx, tbb.cy, "terminal", f"{dev.name}.{tname}", dev=dev.name, term=tname, tag=("term", dt_idx))

    # 6. Build nodes & piecewise resistive metal segments for every rectangle
    tag_to_node: Dict[Tuple[str, Any, int], int] = {}
    for ridx, r in enumerate(rects):
        sts = rect_stations[ridx]
        if not sts:
            continue
        sts.sort(key=lambda s: s[0])
        lspec = pdk.layer(r.layer)
        r_sq = float(lspec.get("r_sheet_ohm_sq", 0.1))
        j_max = float(lspec.get("j_max_mA_um", 1.0))
        w_um = max(r.min_dim, 0.05)
        i_max_seg = j_max * w_um

        # Cluster stations within 0.02um along axis into ONE node (preserving highest-priority kind)
        prio = {"pin": 5, "terminal": 4, "via": 3, "guard_far": 2, "shield_far": 2, "junction": 1}
        clusters: List[List[Any]] = []
        for s in sts:
            if clusters and abs(s[0] - clusters[-1][-1][0]) <= 0.02:
                clusters[-1].append(s)
            else:
                clusters.append([s])

        cluster_nids: List[Tuple[float, int]] = []
        for cl in clusters:
            best = max(cl, key=lambda s: prio.get(s[3], 0))
            cx = sum(s[1] for s in cl) / len(cl)
            cy = sum(s[2] for s in cl) / len(cl)
            nid = _add_node(r.layer, cx, cy, kind=best[3], label=best[4], dev=best[5], term=best[6])
            cluster_nids.append((best[0], nid))
            for s in cl:
                if s[3] == "pin" and nid not in pin_node_ids:
                    pin_node_ids.append(nid)
                if s[3] == "guard_far" and nid not in guard_node_ids:
                    guard_node_ids.append(nid)
                if s[3] == "shield_far" and nid not in shield_node_ids:
                    shield_node_ids.append(nid)
                if s[5] is not None and s[6] is not None:
                    terminal_node_ids[(s[5], s[6])] = nid
                if s[7] is not None:
                    tag_to_node[(s[7][0], s[7][1], ridx)] = nid

        # Connect consecutive stations along this rectangle with exact R = R_sheet * dL / W
        for (c0, u), (c1, v) in zip(cluster_nids, cluster_nids[1:]):
            seg_len = max(abs(c1 - c0), 0.01)
            r_seg = max(r_sq * (seg_len / w_um), 1e-4)
            nu, nv = nodes[u], nodes[v]
            if rect_horiz[ridx]:
                sbb = [min(nu.x, nv.x), r.y0, max(nu.x, nv.x), r.y1]
            else:
                sbb = [r.x0, min(nu.y, nv.y), r.x1, max(nu.y, nv.y)]
            edges.append(
                ResEdge(
                    u=u, v=v, r_ohm=r_seg, kind="metal", layer=r.layer,
                    width_um=w_um, length_um=seg_len, i_max_mA=i_max_seg, bbox=sbb,
                )
            )

    # 7. Connect same-layer overlap pairs (include 90-deg corner square factor when orthogonal!)
    for pid, (i, j, cx, cy) in enumerate(overlap_pairs):
        u = tag_to_node.get(("ov", pid, i))
        v = tag_to_node.get(("ov", pid, j))
        if u is None or v is None or u == v:
            continue
        lspec = pdk.layer(rects[i].layer)
        r_sq = float(lspec.get("r_sheet_ohm_sq", 0.1))
        j_max = float(lspec.get("j_max_mA_um", 1.0))
        w_min = max(min(rects[i].min_dim, rects[j].min_dim), 0.05)
        r_junc = (_CORNER_SQUARES * r_sq) if (rect_horiz[i] != rect_horiz[j]) else max(0.05 * r_sq, 1e-4)
        edges.append(
            ResEdge(
                u=u, v=v, r_ohm=r_junc, kind="bridge", layer=rects[i].layer,
                width_um=w_min, length_um=w_min, i_max_mA=j_max * w_min,
                bbox=[cx - 0.5 * w_min, cy - 0.5 * w_min, cx + 0.5 * w_min, cy + 0.5 * w_min],
            )
        )

    # 8. Connect inter-layer ViaArray clusters with exact R_via / N_cuts & per-cluster EM limit!
    for lid, vidx, b_pick, t_pick, frac in via_links:
        u = tag_to_node.get(("via_b", lid, b_pick))
        v = tag_to_node.get(("via_t", lid, t_pick))
        if u is None or v is None or u == v:
            continue
        va = vias[vidx]
        vspec = pdk.via(va.via_type)
        cuts_eff = max(1.0, float(va.total_cuts) * frac)
        r_via = float(vspec.get("r_via_ohm", 3.5)) / cuts_eff
        i_max_via = float(vspec.get("i_max_mA_per_cut", 0.25)) * cuts_eff
        vbb = _via_bbox(va, pdk)
        edges.append(
            ResEdge(
                u=u, v=v, r_ohm=max(r_via, 1e-4), kind="via", layer=va.via_type,
                width_um=min(vbb.width, vbb.height), length_um=0.0,
                i_max_mA=i_max_via, cuts=max(1, int(round(cuts_eff))), bbox=vbb.to_list(), via_type=va.via_type,
            )
        )

    return ResistiveNetGraph(
        net=net_name,
        nodes=nodes,
        edges=edges,
        pin_node_ids=pin_node_ids,
        terminal_node_ids=terminal_node_ids,
        guard_node_ids=guard_node_ids,
        shield_node_ids=shield_node_ids,
    )


# ---------------------------------------------------------------------------
# Full Cell Engine 2 Audit (IR Drop, Local EM, Via Bottleneck, Source Delta, Guard/Shield R)
# ---------------------------------------------------------------------------

def audit_resistive_networks(
    cell: LayoutCell,
    pdk: PDKProfile,
    device_currents_mA: Optional[Dict[Tuple[str, str], float]] = None,
    branch_currents_mA: Optional[Dict[str, float]] = None,
    current_source: str = "HEURISTIC",  # HEURISTIC | SPEC_BOUNDED | SIMULATED
    max_ir_drop_mV: float = 5.0,
    max_source_delta_mV: float = 1.0,
    max_guard_r_ohm: float = 25.0,
    max_shield_r_ohm: float = 40.0,
    max_diff_r_mismatch_pct: float = 10.0,
) -> ResistiveAuditReport:
    """Run full Engine 2 (G·V = I) electrical analysis across budgeted nets, mirrors, shields, and guard rings."""
    viols: List[Engine2Violation] = []
    net_results: Dict[str, NetElectricalResult] = {}
    source_deltas: Dict[str, float] = {}
    diff_r_map: Dict[str, Dict[str, float]] = {}

    dev_map = {d.name: d for d in cell.devices}
    budget_map = {nb.net: nb for nb in cell.net_budgets}
    branch_cur = dict(branch_currents_mA or {})

    # Determine all nets to extract & solve
    target_nets: Set[str] = set(budget_map.keys()) | set(cell.power_nets) | set(branch_cur.keys())
    for dp in cell.diff_pairs:
        target_nets.add(dp.net_p)
        target_nets.add(dp.net_n)
    for gr in cell.guard_rings:
        if gr.net:
            target_nets.add(gr.net)
    for r in cell.rects:
        if r.role == "shield" and r.net:
            target_nets.add(r.net)

    graphs: Dict[str, ResistiveNetGraph] = {}
    for net in sorted(target_nets):
        if net:
            graphs[net] = extract_net_resistive_graph(cell, pdk, net)

    # Helper: distribute declared net I_rms across active device terminals proportionally to W_eff
    def _build_current_vector(g: ResistiveNetGraph, total_i_mA: float) -> Dict[int, float]:
        # Use explicit per-(device, term) currents if provided
        cur_vec: Dict[int, float] = {}
        if device_currents_mA:
            for (dn, tn), nid in g.terminal_node_ids.items():
                if (dn, tn) in device_currents_mA:
                    cur_vec[nid] = cur_vec.get(nid, 0.0) + float(device_currents_mA[(dn, tn)])
        if cur_vec or total_i_mA <= 0.0:
            return cur_vec

        # Only active conducting S/D/PLUS/MINUS terminals carry DC branch current
        # (MOS Gate 'G', Bulk 'B', and shorted-SD MOSCAPs draw ~0 DC current!)
        # Multi-finger MOS terminals (`S#f0..S#fk`) share that device's total W_eff equally across fingers!
        dev_finger_counts: Dict[Tuple[str, str], int] = {}
        sd_items = []
        for (dn, tn), nid in g.terminal_node_ids.items():
            base_tn = tn.split("#")[0]
            if base_tn not in ("S", "D", "PLUS", "MINUS") or dn not in dev_map:
                continue
            d_obj = dev_map[dn]
            if d_obj.is_dummy:
                continue
            if d_obj.kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos"):
                if d_obj.nets.get("S") and d_obj.nets.get("S") == d_obj.nets.get("D"):
                    continue  # MOSCAP (S==D shorted) carries 0 DC current
            dev_finger_counts[(dn, base_tn)] = dev_finger_counts.get((dn, base_tn), 0) + 1
            sd_items.append(((dn, tn), nid))
        if not sd_items:
            return cur_vec
        items = sd_items

        weights: List[Tuple[int, float]] = []
        for (dn, tn), nid in items:
            d = dev_map.get(dn)
            w = 1.0
            if d and "fw_um" in d.params:
                w = max(0.1, float(d.params.get("fw_um", 1.0)) * float(d.params.get("nf", 1.0)) * float(d.params.get("m", 1.0)))
            fc = max(1, dev_finger_counts.get((dn, tn.split("#")[0]), 1))
            weights.append((nid, w / fc))
        w_sum = sum(w for _, w in weights) or 1.0
        for nid, w in weights:
            cur_vec[nid] = cur_vec.get(nid, 0.0) + total_i_mA * (w / w_sum)
        return cur_vec

    local_em_errs = 0
    local_via_em_errs = 0
    crowding_errs = 0
    ir_drop_errs = 0
    source_eq_errs = 0
    guard_shield_r_errs = 0
    diff_r_errs = 0

    for net, g in graphs.items():
        if not g.nodes:
            continue
        nb = budget_map.get(net)
        # Reference node(s): Pin(s) on this net, or if internal net (no top pin), highest-degree/source terminal
        ref_nodes = list(g.pin_node_ids)
        if not ref_nodes and g.terminal_node_ids:
            # Internal signal net: pick driver drain terminal (or first terminal) as reference
            drv_terms = [nid for (_dn, tn), nid in g.terminal_node_ids.items() if tn == "D"]
            ref_nodes = [drv_terms[0]] if drv_terms else [next(iter(g.terminal_node_ids.values()))]

        total_i = float(branch_cur[net]) if net in branch_cur else (float(nb.i_rms_mA) if nb else 0.0)
        cur_vec = _build_current_vector(g, total_i)
        v_mV, edge_i = solve_mna_voltages(len(g.nodes), g.edges, ref_nodes, cur_vec) if (ref_nodes and cur_vec) else ({}, {})

        max_ir = max((abs(v) for v in v_mV.values()), default=0.0)
        max_seg_ratio = 0.0
        max_via_ratio = 0.0

        # 1. Per-segment local EM & per-via-cluster bottleneck checks!
        if edge_i:
            for eidx, e in enumerate(g.edges):
                i_abs = abs(edge_i.get(eidx, 0.0))
                if i_abs <= 1e-9:
                    continue
                ratio = i_abs / max(e.i_max_mA, 1e-6)
                if e.kind == "metal":
                    max_seg_ratio = max(max_seg_ratio, ratio)
                    if ratio > 1.0 + 1e-6:
                        local_em_errs += 1
                        viols.append(
                            Engine2Violation(
                                "gate4_beyond_drc",
                                "LOCAL_SEGMENT_EM_VIOLATION",
                                "CRITICAL",
                                f"Net '{net}' {e.layer} segment (w={e.width_um:.2f}um) carries solved I={i_abs:.3f}mA > EM limit {e.i_max_mA:.3f}mA (ratio={ratio:.2f}x)",
                                e.bbox,
                                net=net,
                            )
                        )
                elif e.kind == "via":
                    max_via_ratio = max(max_via_ratio, ratio)
                    if ratio > 1.0 + 1e-6:
                        local_via_em_errs += 1
                        viols.append(
                            Engine2Violation(
                                "gate4_beyond_drc",
                                "LOCAL_VIA_EM_BOTTLENECK",
                                "CRITICAL",
                                f"Net '{net}' via cluster {e.via_type} ({e.cuts} cuts) carries solved I={i_abs:.3f}mA > local limit {e.i_max_mA:.3f}mA (ratio={ratio:.2f}x)",
                                e.bbox,
                                net=net,
                            )
                        )

            # 2. Current crowding check at abrupt width necks (W_wide / W_narrow >= 3.0 & load >= 65% of narrow EM limit)
            # Check BOTH direct shared-node transitions AND same-layer overlap bridges!
            node_inc_w: Dict[int, List[Tuple[float, float, ResEdge]]] = {}
            for eidx, e in enumerate(g.edges):
                if e.kind != "metal":
                    continue
                ia = abs(edge_i.get(eidx, 0.0))
                node_inc_w.setdefault(e.u, []).append((e.width_um, ia, e))
                node_inc_w.setdefault(e.v, []).append((e.width_um, ia, e))
            crowded = False
            for nid, inc in node_inc_w.items():
                if len(inc) < 2:
                    continue
                w_max = max(x[0] for x in inc)
                narrow = min(inc, key=lambda x: x[0])
                w_min, i_nar, e_nar = narrow
                if w_min > 0 and (w_max / w_min) >= 3.0 and i_nar >= 0.65 * e_nar.i_max_mA and i_nar > 0.15:
                    crowding_errs += 1
                    crowded = True
                    viols.append(
                        Engine2Violation(
                            "gate4_beyond_drc",
                            "CURRENT_CROWDING_RISK",
                            "HIGH",
                            f"Net '{net}' abrupt width neck {w_max:.2f}um -> {w_min:.2f}um on {e_nar.layer} carries {i_nar:.3f}mA ({100.0 * i_nar / max(e_nar.i_max_mA, 1e-6):.0f}% of EM limit)",
                            e_nar.bbox,
                            net=net,
                        )
                    )
                    break
            if not crowded:
                for eidx, e in enumerate(g.edges):
                    if e.kind != "bridge":
                        continue
                    inc_both = node_inc_w.get(e.u, []) + node_inc_w.get(e.v, [])
                    if len(inc_both) < 2:
                        continue
                    w_max = max(x[0] for x in inc_both)
                    narrow = min(inc_both, key=lambda x: x[0])
                    w_min, i_nar, e_nar = narrow
                    if w_min > 0 and (w_max / w_min) >= 3.0 and i_nar >= 0.65 * e_nar.i_max_mA and i_nar > 0.15:
                        crowding_errs += 1
                        viols.append(
                            Engine2Violation(
                                "gate4_beyond_drc",
                                "CURRENT_CROWDING_RISK",
                                "HIGH",
                                f"Net '{net}' abrupt overlap width step {w_max:.2f}um -> {w_min:.2f}um on {e_nar.layer} carries {i_nar:.3f}mA ({100.0 * i_nar / max(e_nar.i_max_mA, 1e-6):.0f}% of EM limit)",
                                e_nar.bbox,
                                net=net,
                            )
                        )
                        break

        # 3. Static IR Drop check (for supply/bias rails with pin reference & declared current)
        if nb and nb.role in ("POWER", "GROUND") and g.pin_node_ids and total_i > 0.0:
            ir_lim = float(getattr(nb, "max_ir_drop_mV", None) or max_ir_drop_mV)
            if max_ir > ir_lim + 1e-6:
                ir_drop_errs += 1
                viols.append(
                    Engine2Violation(
                        "gate4_beyond_drc",
                        "STATIC_IR_DROP_EXCEEDED",
                        "HIGH",
                        f"Supply net '{net}' solved worst-case static IR drop={max_ir:.3f}mV > limit {ir_lim:.2f}mV (I={total_i:.2f}mA)",
                        net=net,
                    )
                )

        # 4. Exact worst point-to-point Thevenin R_eq (single batched factorization per net!)
        r_eq_worst = 0.0
        batch_tgts: List[int] = []
        if ref_nodes and g.terminal_node_ids:
            batch_tgts.extend(g.terminal_node_ids.values())
        if g.pin_node_ids:
            batch_tgts.extend(g.guard_node_ids)
            batch_tgts.extend(g.shield_node_ids)

        req_from_ref = batch_equivalent_resistances_ohm(g, ref_nodes, list(g.terminal_node_ids.values())) if (ref_nodes and g.terminal_node_ids) else {}
        if req_from_ref:
            r_eq_worst = max(req_from_ref.values())

        # 5. Guard Ring & Shield grounding impedance (from top supply pin to farthest guard/shield point)
        req_from_pin = (
            req_from_ref
            if (ref_nodes == g.pin_node_ids and not (set(g.guard_node_ids) | set(g.shield_node_ids)) - set(req_from_ref.keys()))
            else batch_equivalent_resistances_ohm(g, g.pin_node_ids, list(g.guard_node_ids) + list(g.shield_node_ids))
            if (g.pin_node_ids and (g.guard_node_ids or g.shield_node_ids))
            else {}
        )
        guard_r_max: Optional[float] = None
        if g.guard_node_ids and g.pin_node_ids:
            finite_gr = [req_from_pin[gnid] for gnid in g.guard_node_ids if gnid in req_from_pin]
            if finite_gr:
                guard_r_max = max(finite_gr)
                if guard_r_max > max_guard_r_ohm + 1e-6:
                    guard_shield_r_errs += 1
                    viols.append(
                        Engine2Violation(
                            "gate4_beyond_drc",
                            "GUARD_RING_HIGH_IMPEDANCE",
                            "HIGH",
                            f"Guard ring on '{net}' has farthest-point grounding resistance R_gnd={guard_r_max:.2f} Ohm > limit {max_guard_r_ohm:.1f} Ohm",
                            net=net,
                        )
                    )

        shield_r_max: Optional[float] = None
        if g.shield_node_ids and g.pin_node_ids:
            finite_sh = [req_from_pin[snid] for snid in g.shield_node_ids if snid in req_from_pin]
            if finite_sh:
                shield_r_max = max(finite_sh)
                if shield_r_max > max_shield_r_ohm + 1e-6:
                    guard_shield_r_errs += 1
                    viols.append(
                        Engine2Violation(
                            "gate4_beyond_drc",
                            "SHIELD_HIGH_IMPEDANCE",
                            "HIGH",
                            f"Shield wire on '{net}' has farthest-point grounding resistance R_gnd={shield_r_max:.2f} Ohm > limit {max_shield_r_ohm:.1f} Ohm",
                            net=net,
                        )
                    )

        dev_v: Dict[str, float] = {}
        dev_v_multi: Dict[str, List[float]] = {}
        for (dn, tn), tnid in g.terminal_node_ids.items():
            if tnid in v_mV:
                val = v_mV[tnid]
                dev_v[f"{dn}.{tn}"] = round(val, 4)
                base_k = f"{dn}.{tn.split('#')[0]}"
                dev_v_multi.setdefault(base_k, []).append(val)
        for bk, vals in dev_v_multi.items():
            if bk not in dev_v and vals:
                dev_v[bk] = round(sum(vals) / len(vals), 4)
        net_results[net] = NetElectricalResult(
            net=net,
            node_count=len(g.nodes),
            edge_count=len(g.edges),
            total_i_mA=round(total_i, 4),
            max_ir_drop_mV=round(max_ir, 4),
            r_eq_worst_ohm=round(r_eq_worst, 3),
            max_seg_em_ratio=round(max_seg_ratio, 4),
            max_via_em_ratio=round(max_via_ratio, 4),
            guard_r_max_ohm=round(guard_r_max, 3) if guard_r_max is not None else None,
            shield_r_max_ohm=round(shield_r_max, 3) if shield_r_max is not None else None,
            device_voltages_mV=dev_v,
        )

    # 6. Current-Mirror / Diff-Pair Source Equipotential Delta across MatchingGroups!
    for mg in cell.matching_groups:
        # Collect common Source net shared by all active devices in this matching group
        src_nets: Set[str] = set()
        member_devs: Dict[str, List[str]] = {}
        for mname, dnames in mg.members.items():
            valid_d = [dn for dn in dnames if dn in dev_map and not dev_map[dn].is_dummy]
            if valid_d:
                member_devs[mname] = valid_d
                for dn in valid_d:
                    sn = dev_map[dn].nets.get("S", "")
                    if sn:
                        src_nets.add(sn)
        if len(src_nets) != 1 or len(member_devs) < 2:
            continue
        snet = next(iter(src_nets))
        nres = net_results.get(snet)
        if not nres or not nres.device_voltages_mV:
            continue
        member_avg_v: Dict[str, float] = {}
        for mname, dnames in member_devs.items():
            vs = [nres.device_voltages_mV[f"{dn}.S"] for dn in dnames if f"{dn}.S" in nres.device_voltages_mV]
            if vs:
                member_avg_v[mname] = sum(vs) / len(vs)
        if len(member_avg_v) >= 2:
            dv_s = max(member_avg_v.values()) - min(member_avg_v.values())
            source_deltas[mg.name] = round(dv_s, 4)
            if dv_s > max_source_delta_mV + 1e-6:
                source_eq_errs += 1
                viols.append(
                    Engine2Violation(
                        "gate4_beyond_drc",
                        "SOURCE_IR_MISMATCH",
                        "HIGH",
                        f"MatchingGroup '{mg.name}' on Source net '{snet}' has inter-member IR drop delta dV_S={dv_s:.3f}mV > limit {max_source_delta_mV:.2f}mV ({ {k: round(v, 3) for k, v in member_avg_v.items()} })",
                        net=snet,
                    )
                )

    # 7. Differential Pair True Equivalent Resistance Matching (Independent MNA Thevenin R_eq!)
    for dp in cell.diff_pairs:
        rp = net_results.get(dp.net_p)
        rn = net_results.get(dp.net_n)
        if rp and rn and (rp.r_eq_worst_ohm > 0.5 or rn.r_eq_worst_ohm > 0.5):
            r_max = max(rp.r_eq_worst_ohm, rn.r_eq_worst_ohm, 1e-6)
            dr_pct = 100.0 * abs(rp.r_eq_worst_ohm - rn.r_eq_worst_ohm) / r_max
            # Strictly independent MNA resistance mismatch limit (NEVER widened by dp.max_length_mismatch_pct!)
            dp_mna_lim = getattr(dp, "max_mna_res_mismatch_pct", None)
            lim = (
                min(float(max_diff_r_mismatch_pct), float(dp_mna_lim))
                if dp_mna_lim is not None
                else float(max_diff_r_mismatch_pct)
            )
            diff_r_map[dp.name] = {
                "r_p_ohm": rp.r_eq_worst_ohm,
                "r_n_ohm": rn.r_eq_worst_ohm,
                "mismatch_pct": round(dr_pct, 2),
                "limit_pct": round(lim, 2),
            }
            if dr_pct > lim + 1e-6 and abs(rp.r_eq_worst_ohm - rn.r_eq_worst_ohm) > 1.0:
                diff_r_errs += 1
                viols.append(
                    Engine2Violation(
                        "gate4_beyond_drc",
                        "DIFF_RESISTANCE_MISMATCH",
                        "HIGH",
                        f"Diff pair '{dp.name}' true MNA equivalent resistance R_P={rp.r_eq_worst_ohm:.2f} Ohm vs R_N={rn.r_eq_worst_ohm:.2f} Ohm (mismatch={dr_pct:.1f}% > independent MNA limit {lim:.1f}%)",
                        net=dp.net_p,
                    )
                )

    # Honest current-excitation completeness check: if any declared power net had 0.0 mA, flag INCOMPLETE!
    zero_power_nets = [
        pn for pn in cell.power_nets
        if pn in net_results and net_results[pn].total_i_mA <= 1e-9
    ]
    eff_source = "INCOMPLETE" if zero_power_nets else current_source

    metrics = {
        "current_source": eff_source,
        "em_ir_signoff_grade": eff_source in ("SPEC_BOUNDED", "DC_OP_VERIFIED", "TRANSIENT_VERIFIED", "SIMULATED"),
        "zero_current_power_nets": zero_power_nets,
        "solved_nets": len(net_results),
        "local_em_errs": local_em_errs,
        "local_via_em_errs": local_via_em_errs,
        "crowding_errs": crowding_errs,
        "ir_drop_errs": ir_drop_errs,
        "source_eq_errs": source_eq_errs,
        "guard_shield_r_errs": guard_shield_r_errs,
        "diff_r_errs": diff_r_errs,
        "worst_ir_drop_mV": round(max((r.max_ir_drop_mV for r in net_results.values()), default=0.0), 4),
        "worst_seg_em_ratio": round(max((r.max_seg_em_ratio for r in net_results.values()), default=0.0), 4),
        "worst_via_em_ratio": round(max((r.max_via_em_ratio for r in net_results.values()), default=0.0), 4),
        "worst_source_delta_mV": round(max(source_deltas.values(), default=0.0), 4),
    }
    return ResistiveAuditReport(
        status="PASS" if not viols else "FAIL",
        metrics=metrics,
        net_results=net_results,
        source_equipotential_mV=source_deltas,
        diff_r_eq_ohm=diff_r_map,
        violations=viols,
    )
