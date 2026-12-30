"""Engine 1 — Device & Physical Geometry Extractor (AA + POLY + CONT + M1 + NW + TAP).

Moves verification beyond bounding-box/label checks to true polygon-level physics:
1. Active Diffusion Island & Gate-Finger Extraction (Checklist #5, #12):
   - Merges touching/overlapping DIFF polygons into continuous active islands.
   - Extracts every physical POLY-over-DIFF gate channel (excluding RESID poly resistors).
   - Flags unintended/parasitic FETs (`UNINTENDED_PARASITIC_FET`) and missing fingers.
   - Traces EVERY individual gate finger through POLY -> LICON/CONT -> LI1/M1..M6 via
     geometric Union-Find (`UNCONNECTED_MOS_FINGER`).
2. Cross-Instance Source/Drain Sharing & Per-Finger Contact Verification (#5, #7-#12):
   - Slices every continuous DIFF island by its gate channels into physical S/D regions.
   - Detects cross-instance shared S/D junctions (common-source diff pairs, mirrors, cascode).
   - Catches illegal net conflicts across shared diffusion (`ILLEGAL_SD_SHARING_NET_CONFLICT`),
     physical S/D contact shorts (`SHARED_SD_DIFFUSION_SHORT`), and uncontacted active S/D
     regions (`UNCONNECTED_SD_DIFFUSION_FINGER`, while permitting intentional uncontacted
     internal cascode shared nodes).
3. Diffusion Break Matching & Per-Device LOD (`sa`/`sb`) Audit (#11, #23):
   - Computes exact left/right active-edge distances (`sa_um`, `sb_um`) and boundary context
     (`SHARED_ACTIVE` | `SHARED_DUMMY` | `STI_BREAK`) for every MOS unit.
   - Flags asymmetric STI breaks across matched members (`DIFFUSION_BREAK_MISMATCH`).
4. True Bulk / Well / Tap Physical Connectivity & Max Tap Distance Audit (#4, #45):
   - Merges NW and DNW polygons into continuous well islands.
   - Verifies every PMOS sits inside a continuous NW island that contains at least one
     physically contacted N+ tap tied to the device's declared `B` net within `max_tap_dist`.
   - Verifies every NMOS sits outside NW and has a physically contacted P+ substrate tap
     in the same substrate/DNW domain tied to its declared `B` net within `max_tap_dist`.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple

from ..ir import BBox, DeviceInstance, LayoutCell, Rect, ViaArray
from ..pdk import PDKProfile

_COND_LAYERS = ("TAP", "POLY", "LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")


class _UnionFind:
    def __init__(self, n: int) -> None:
        self.parent = list(range(n))

    def find(self, x: int) -> int:
        while self.parent[x] != x:
            self.parent[x] = self.parent[self.parent[x]]
            x = self.parent[x]
        return x

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[ra] = rb


@dataclass
class ExtractedFinger:
    island_id: int
    x0: float
    y0: float
    x1: float
    y1: float
    l_um: float
    w_um: float
    device_name: str
    finger_index_in_dev: int
    poly_nets: List[str]
    contacted_to_metal: bool

    @property
    def cx(self) -> float:
        return 0.5 * (self.x0 + self.x1)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y0 + self.y1)


@dataclass
class ExtractedSDRegion:
    island_id: int
    x0: float
    y0: float
    x1: float
    y1: float
    left_device: Optional[str]
    left_term: Optional[str]
    right_device: Optional[str]
    right_term: Optional[str]
    is_cross_instance_shared: bool
    contact_count: int
    contact_nets: List[str]
    expected_nets: List[str]


@dataclass
class GeometryViolation:
    gate: str
    code: str
    severity: str  # CRITICAL | HIGH | MEDIUM | INFO
    message: str
    bbox: Optional[List[float]] = None


@dataclass
class GeometryExtractionReport:
    status: str  # PASS | FAIL
    metrics: Dict[str, Any] = field(default_factory=dict)
    fingers: List[ExtractedFinger] = field(default_factory=list)
    sd_regions: List[ExtractedSDRegion] = field(default_factory=list)
    device_lod: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    violations: List[GeometryViolation] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "status": self.status,
            "metrics": self.metrics,
            "fingers": [asdict(f) for f in self.fingers],
            "sd_regions": [asdict(s) for s in self.sd_regions],
            "device_lod": self.device_lod,
            "violations": [asdict(v) for v in self.violations],
        }


def _via_cut_bbox(v: ViaArray, pdk: PDKProfile) -> BBox:
    vspec = pdk.via(v.via_type)
    cs = float(vspec["cut_size_um"])
    sp = float(vspec["cut_spacing_um"])
    cw = v.cols * cs + max(0, v.cols - 1) * sp
    ch = v.rows * cs + max(0, v.rows - 1) * sp
    return BBox(v.cx - 0.5 * cw, v.cy - 0.5 * ch, v.cx + 0.5 * cw, v.cy + 0.5 * ch)


def _point_to_bbox_dist(px: float, py: float, bb: BBox) -> float:
    dx = max(0.0, bb.x0 - px, px - bb.x1)
    dy = max(0.0, bb.y0 - py, py - bb.y1)
    return math.hypot(dx, dy)


def _bbox_max_corner_to_nearest_tap(dev_bb: BBox, tap_bbs: List[BBox], step_um: float = 1.0) -> float:
    """Dense-grid max distance from ANY point inside a MOS active region to its nearest valid well/sub tap."""
    nx = max(2, int(math.ceil(dev_bb.width / max(step_um, 0.25))) + 1)
    ny = max(2, int(math.ceil(dev_bb.height / max(step_um, 0.25))) + 1)
    xs = [dev_bb.x0 + dev_bb.width * i / (nx - 1) for i in range(nx)]
    ys = [dev_bb.y0 + dev_bb.height * j / (ny - 1) for j in range(ny)]
    worst = 0.0
    for px in xs:
        for py in ys:
            nearest = min(_point_to_bbox_dist(px, py, tb) for tb in tap_bbs)
            if nearest > worst:
                worst = nearest
    return worst


def _rect_fully_covered_by_union(target: BBox, rects: List[Rect], tol: float = 0.005) -> bool:
    """Exact orthogonal 2D rectangle-union containment test via X-strip decomposition."""
    if not rects:
        return False
    xs_set: Set[float] = {target.x0, target.x1}
    for r in rects:
        if r.x1 > target.x0 - tol and r.x0 < target.x1 + tol and r.y1 > target.y0 - tol and r.y0 < target.y1 + tol:
            if target.x0 < r.x0 < target.x1:
                xs_set.add(r.x0)
            if target.x0 < r.x1 < target.x1:
                xs_set.add(r.x1)
    xs = sorted(xs_set)
    for x_a, x_b in zip(xs, xs[1:]):
        if x_b - x_a <= 1e-6:
            continue
        xm = 0.5 * (x_a + x_b)
        y_ivals: List[Tuple[float, float]] = []
        for r in rects:
            if r.x0 - tol <= xm <= r.x1 + tol and r.y1 > target.y0 - tol and r.y0 < target.y1 + tol:
                y_ivals.append((max(target.y0, r.y0 - tol), min(target.y1, r.y1 + tol)))
        if not y_ivals:
            return False
        y_ivals.sort()
        cur_lo, cur_hi = y_ivals[0]
        if cur_lo > target.y0 + tol:
            return False
        for lo, hi in y_ivals[1:]:
            if lo > cur_hi + tol:
                return False
            if hi > cur_hi:
                cur_hi = hi
        if cur_hi < target.y1 - tol:
            return False
    return True


def _cluster_bboxes(rects: List[Rect], tol: float = 0.005) -> List[List[Rect]]:
    n = len(rects)
    if n == 0:
        return []
    uf = _UnionFind(n)
    bbs = [r.bbox for r in rects]
    for i in range(n):
        bi = bbs[i]
        for j in range(i + 1, n):
            if bi.touches_or_intersects(bbs[j], tol=tol):
                uf.union(i, j)
    groups: Dict[int, List[Rect]] = {}
    for i, r in enumerate(rects):
        groups.setdefault(uf.find(i), []).append(r)
    return list(groups.values())


def _union_bbox(rects: List[Rect]) -> BBox:
    return BBox(
        min(r.x0 for r in rects),
        min(r.y0 for r in rects),
        max(r.x1 for r in rects),
        max(r.y1 for r in rects),
    )


def _dev_finger_side_term(dev: DeviceInstance, local_sd_idx: int) -> str:
    """Return 'S' or 'D' for the local S/D index (0..nf) of a MOS device."""
    sw = bool(dev.params.get("switch_sd", False))
    is_even = (local_sd_idx % 2 == 0)
    if sw:
        return "D" if is_even else "S"
    return "S" if is_even else "D"


def extract_and_audit_geometry(
    cell: LayoutCell,
    pdk: PDKProfile,
    *,
    strict_bulk_tap: bool = True,
    max_tap_distance_um: Optional[float] = None,
) -> GeometryExtractionReport:
    """Run Engine 1 physical geometry extraction and auditing on a LayoutCell."""
    viols: List[GeometryViolation] = []
    tol = max(0.005, pdk.mfg_grid_um)

    # ------------------------------------------------------------------
    # 1. Build physical conductor connectivity graph (TAP, POLY, LI1, M1..M6 + Vias)
    #    Exclude POLY resistor bodies (covered by RESID) so two-terminal poly resistors
    #    never falsely short their PLUS and MINUS terminals in conductor extraction!
    # ------------------------------------------------------------------
    res_body_bbs: List[BBox] = [r.bbox for r in cell.rects if r.layer == "RESID"] + [
        d.bbox for d in cell.devices if d.kind.replace("dummy_", "") in ("resistor", "res")
    ]
    cond_rects: List[Rect] = [
        r for r in cell.rects
        if r.layer in _COND_LAYERS
        and not (r.layer == "POLY" and any(r.bbox.intersects(rb, tol=0.01) for rb in res_body_bbs))
    ]
    n_cond = len(cond_rects)
    uf = _UnionFind(n_cond)
    by_layer: Dict[str, List[int]] = {}
    for idx, r in enumerate(cond_rects):
        by_layer.setdefault(pdk.canonical_conductor_layer(r.layer), []).append(idx)

    # Same-layer touching/overlapping shapes merge (uses canonical physical conductor layer!)
    for lyr, idxs in by_layer.items():
        m = len(idxs)
        for a in range(m):
            ia = idxs[a]
            ba = cond_rects[ia].bbox
            for b in range(a + 1, m):
                ib = idxs[b]
                if ba.touches_or_intersects(cond_rects[ib].bbox, tol=tol):
                    uf.union(ia, ib)

    # Distinct LI1 vs unified M1 contact layer handling (SKY130 vs SMIC18)
    has_li1 = (
        "LI1" in pdk.layers
        and "M1" in pdk.layers
        and pdk.canonical_conductor_layer("LI1") != pdk.canonical_conductor_layer("M1")
    )

    licon_vias: List[Tuple[ViaArray, BBox]] = []
    # Link layers across every ViaArray
    for v in cell.vias:
        vspec = pdk.via(v.via_type)
        vbb = _via_cut_bbox(v, pdk)
        bot_l = pdk.canonical_conductor_layer(vspec["bottom_layer"])
        top_l = pdk.canonical_conductor_layer(vspec["top_layer"])

        if v.via_type == "LICON":
            licon_vias.append((v, vbb))
            bot_candidates = ("POLY", "TAP")
            top_candidates = ("LI1", "M1") if has_li1 else ("M1", "LI1")
        elif v.via_type == "MCON":
            bot_candidates = ("LI1", "POLY", "TAP") if has_li1 else ("M1", "POLY", "TAP")
            top_candidates = ("M1",)
        else:
            bot_candidates = (bot_l,)
            top_candidates = (top_l,)

        bot_hits = [
            i for bl in bot_candidates for i in by_layer.get(bl, [])
            if cond_rects[i].bbox.touches_or_intersects(vbb, tol=0.02)
        ]
        top_hits = [
            i for tl in top_candidates for i in by_layer.get(tl, [])
            if cond_rects[i].bbox.touches_or_intersects(vbb, tol=0.02)
        ]
        for bi in bot_hits:
            for ti in top_hits:
                uf.union(bi, ti)

    # Component -> metal-backed nets and whether component contains any M1+/LI1 metal
    comp_metal_nets: Dict[int, Set[str]] = {}
    comp_all_nets: Dict[int, Set[str]] = {}
    comp_has_metal: Dict[int, bool] = {}
    for idx, r in enumerate(cond_rects):
        rt = uf.find(idx)
        if r.net:
            comp_all_nets.setdefault(rt, set()).add(r.net)
        if r.layer not in ("POLY", "TAP"):
            comp_has_metal[rt] = True
            if r.net:
                comp_metal_nets.setdefault(rt, set()).add(r.net)

    # Also fold Pin labels on metal layers into comp_metal_nets
    for pin in cell.pins:
        pbb = pin.bbox
        for idx in by_layer.get(pin.layer, []):
            if cond_rects[idx].bbox.touches_or_intersects(pbb, tol=0.02):
                rt = uf.find(idx)
                comp_has_metal[rt] = True
                comp_metal_nets.setdefault(rt, set()).add(pin.name)

    # ------------------------------------------------------------------
    # 2. Active Diffusion Island, Gate-Finger & Cross-Instance S/D Extraction
    # ------------------------------------------------------------------
    mos_devices: List[DeviceInstance] = [
        d for d in cell.devices if d.kind.replace("dummy_", "") in ("nmos", "pmos")
    ]
    res_bboxes: List[BBox] = [
        r.bbox for r in cell.rects if r.layer == "RESID"
    ] + [
        d.bbox for d in cell.devices if d.kind.replace("dummy_", "") in ("resistor", "res")
    ]

    diff_rects = [r for r in cell.rects if r.layer == "DIFF"]
    diff_islands = _cluster_bboxes(diff_rects, tol=tol)

    poly_indices = by_layer.get("POLY", [])
    non_res_polys: List[Tuple[int, Rect]] = []
    for pidx in poly_indices:
        pr = cond_rects[pidx]
        if any(pr.bbox.intersects(rb, tol=0.01) for rb in res_bboxes):
            continue
        non_res_polys.append((pidx, pr))

    extracted_fingers: List[ExtractedFinger] = []
    extracted_sds: List[ExtractedSDRegion] = []
    dev_fingers_map: Dict[str, List[ExtractedFinger]] = {d.name: [] for d in mos_devices}
    dev_island_map: Dict[str, int] = {}
    dev_lod: Dict[str, Dict[str, Any]] = {}

    unintended_fets = 0
    unconnected_fingers = 0
    illegal_sd_shares = 0
    sd_shorts = 0
    unconnected_sd_fingers = 0
    shared_sd_junctions = 0
    uncontacted_cascode_junctions = 0

    port_set = set(cell.expected_ports) | {p.name for p in cell.pins}

    for isl_id, isl_rects in enumerate(diff_islands):
        isl_bb = _union_bbox(isl_rects)
        # Extract every POLY crossing this DIFF island (true vertical gate fingers crossing horizontal DIFF strip)
        raw_crossings: List[Tuple[float, float, float, float, int]] = []
        for pidx, pr in non_res_polys:
            if not pr.bbox.intersects(isl_bb, tol=0.005):
                continue
            # Check exact intersection with island DIFF rectangles
            ix0 = max(pr.x0, isl_bb.x0)
            ix1 = min(pr.x1, isl_bb.x1)
            iy0 = max(pr.y0, isl_bb.y0)
            iy1 = min(pr.y1, isl_bb.y1)
            if (ix1 - ix0) <= 0.01 or (iy1 - iy0) <= 0.01:
                continue
            # Must span most of the active height and extend beyond at least one DIFF edge (gate finger, not stray patch)
            if (iy1 - iy0) >= 0.75 * isl_bb.height and (pr.y0 < isl_bb.y0 - 0.01 or pr.y1 > isl_bb.y1 + 0.01):
                raw_crossings.append((ix0, iy0, ix1, iy1, pidx))

        # Merge overlapping crossings along X (e.g. if a finger was drawn in two stacked POLY segments)
        raw_crossings.sort(key=lambda t: (t[0], t[2]))
        merged_gates: List[Dict[str, Any]] = []
        for x0, y0, x1, y1, pidx in raw_crossings:
            if merged_gates and x0 <= merged_gates[-1]["x1"] + tol:
                mg = merged_gates[-1]
                mg["x0"] = min(mg["x0"], x0)
                mg["y0"] = min(mg["y0"], y0)
                mg["x1"] = max(mg["x1"], x1)
                mg["y1"] = max(mg["y1"], y1)
                mg["pidxs"].append(pidx)
            else:
                merged_gates.append({"x0": x0, "y0": y0, "x1": x1, "y1": y1, "pidxs": [pidx]})

        # Match each physical gate channel to a declared MOS device
        island_fingers: List[Tuple[ExtractedFinger, Optional[DeviceInstance]]] = []
        for mg in merged_gates:
            gx0, gy0, gx1, gy1 = mg["x0"], mg["y0"], mg["x1"], mg["y1"]
            gcx, gcy = 0.5 * (gx0 + gx1), 0.5 * (gy0 + gy1)
            owner: Optional[DeviceInstance] = None
            for d in mos_devices:
                if d.x0 - 0.02 <= gcx <= d.x1 + 0.02 and d.y0 - 0.02 <= gcy <= d.y1 + 0.02:
                    owner = d
                    break

            p_roots = {uf.find(pi) for pi in mg["pidxs"]}
            metal_nets = sorted({n for rt in p_roots for n in comp_metal_nets.get(rt, set())})
            has_metal = any(comp_has_metal.get(rt, False) for rt in p_roots)

            if owner is None:
                unintended_fets += 1
                viols.append(
                    GeometryViolation(
                        "gate2_lvs_lite",
                        "UNINTENDED_PARASITIC_FET",
                        "CRITICAL",
                        f"Unintended POLY-over-DIFF crossing at X=[{gx0:.3f},{gx1:.3f}], Y=[{gy0:.3f},{gy1:.3f}] outside any declared MOS device",
                        [gx0, gy0, gx1, gy1],
                    )
                )
                ef = ExtractedFinger(
                    island_id=isl_id, x0=gx0, y0=gy0, x1=gx1, y1=gy1,
                    l_um=round(gx1 - gx0, 4), w_um=round(gy1 - gy0, 4),
                    device_name="", finger_index_in_dev=-1,
                    poly_nets=metal_nets, contacted_to_metal=has_metal,
                )
                extracted_fingers.append(ef)
                island_fingers.append((ef, None))
                continue

            fidx = len(dev_fingers_map[owner.name])
            ef = ExtractedFinger(
                island_id=isl_id, x0=gx0, y0=gy0, x1=gx1, y1=gy1,
                l_um=round(gx1 - gx0, 4), w_um=round(gy1 - gy0, 4),
                device_name=owner.name, finger_index_in_dev=fidx,
                poly_nets=metal_nets, contacted_to_metal=has_metal,
            )
            extracted_fingers.append(ef)
            dev_fingers_map[owner.name].append(ef)
            dev_island_map[owner.name] = isl_id
            island_fingers.append((ef, owner))

            # Per-finger gate connectivity check (#5): EVERY gate finger of active MOS must physically reach metal on G net!
            decl_g = owner.nets.get("G", "")
            if not owner.is_dummy and decl_g:
                if (not has_metal) or (decl_g not in metal_nets):
                    unconnected_fingers += 1
                    viols.append(
                        GeometryViolation(
                            "gate2_lvs_lite",
                            "UNCONNECTED_MOS_FINGER",
                            "CRITICAL",
                            f"MOS '{owner.name}' gate finger #{fidx} at X=[{gx0:.3f},{gx1:.3f}] is not physically connected to metal on G net '{decl_g}' (reaches {metal_nets})",
                            [gx0, gy0, gx1, gy1],
                        )
                    )

        # Slice the continuous DIFF island into k+1 physical S/D regions around the sorted gate channels
        k = len(island_fingers)
        if k == 0:
            continue

        # Also record per-device LOD sa/sb & boundary context inside this island
        devs_in_island: Dict[str, List[int]] = {}
        for idx_f, (ef, ow) in enumerate(island_fingers):
            if ow is not None:
                devs_in_island.setdefault(ow.name, []).append(idx_f)

        for dname, f_idxs in devs_in_island.items():
            first_i, last_i = min(f_idxs), max(f_idxs)
            first_f = island_fingers[first_i][0]
            last_f = island_fingers[last_i][0]
            sa_um = round(max(0.0, first_f.x0 - isl_bb.x0), 4)
            sb_um = round(max(0.0, isl_bb.x1 - last_f.x1), 4)
            if first_i == 0:
                left_ctx = "STI_BREAK"
            else:
                left_nb = island_fingers[first_i - 1][1]
                left_ctx = "SHARED_DUMMY" if (left_nb and left_nb.is_dummy) else "SHARED_ACTIVE"
            if last_i == k - 1:
                right_ctx = "STI_BREAK"
            else:
                right_nb = island_fingers[last_i + 1][1]
                right_ctx = "SHARED_DUMMY" if (right_nb and right_nb.is_dummy) else "SHARED_ACTIVE"
            dev_lod[dname] = {
                "island_id": isl_id,
                "sa_um": sa_um,
                "sb_um": sb_um,
                "left_context": left_ctx,
                "right_context": right_ctx,
                "sti_break_sides": int(left_ctx == "STI_BREAK") + int(right_ctx == "STI_BREAK"),
                "island_width_um": round(isl_bb.width, 4),
            }

        for j in range(k + 1):
            sd_x0 = isl_bb.x0 if j == 0 else island_fingers[j - 1][0].x1
            sd_x1 = isl_bb.x1 if j == k else island_fingers[j][0].x0
            sd_bb = BBox(sd_x0, isl_bb.y0, sd_x1, isl_bb.y1)
            if sd_bb.width <= 1e-4:
                continue

            left_dev = island_fingers[j - 1][1] if j > 0 else None
            right_dev = island_fingers[j][1] if j < k else None
            left_term = (
                _dev_finger_side_term(left_dev, island_fingers[j - 1][0].finger_index_in_dev + 1)
                if left_dev is not None
                else None
            )
            right_term = (
                _dev_finger_side_term(right_dev, island_fingers[j][0].finger_index_in_dev)
                if right_dev is not None
                else None
            )
            is_cross = (
                left_dev is not None
                and right_dev is not None
                and left_dev.name != right_dev.name
            )
            if is_cross:
                shared_sd_junctions += 1

            exp_nets_list: List[str] = []
            if left_dev is not None and left_term:
                ln = left_dev.nets.get(left_term, "")
                if ln:
                    exp_nets_list.append(ln)
            if right_dev is not None and right_term:
                rn = right_dev.nets.get(right_term, "")
                if rn and rn not in exp_nets_list:
                    exp_nets_list.append(rn)

            # Check 2D: Illegal net conflict across cross-instance shared diffusion!
            if is_cross and len(exp_nets_list) > 1:
                illegal_sd_shares += 1
                viols.append(
                    GeometryViolation(
                        "gate2_lvs_lite",
                        "ILLEGAL_SD_SHARING_NET_CONFLICT",
                        "CRITICAL",
                        f"Cross-instance shared S/D between '{left_dev.name}.{left_term}' ({left_dev.nets.get(left_term)}) and '{right_dev.name}.{right_term}' ({right_dev.nets.get(right_term)}) shorts distinct nets {exp_nets_list}!",
                        sd_bb.to_list(),
                    )
                )

            # Find all LICON contacts physically landing inside this S/D diffusion region
            c_count = 0
            c_nets: Set[str] = set()
            for v, vbb in licon_vias:
                # Contact center must lie inside sd_bb (avoids bleeding across gate into adjacent S/D!)
                if sd_bb.x0 - 0.01 <= v.cx <= sd_bb.x1 + 0.01 and sd_bb.y0 - 0.01 <= v.cy <= sd_bb.y1 + 0.01:
                    c_count += v.total_cuts
                    # Trace which metal rects touch this LICON
                    top_lyrs = ("LI1", "M1") if has_li1 else ("M1", "LI1")
                    for tl in top_lyrs:
                        for midx in by_layer.get(tl, []):
                            if cond_rects[midx].bbox.touches_or_intersects(vbb, tol=0.02):
                                rt = uf.find(midx)
                                c_nets.update(comp_metal_nets.get(rt, set()))

            c_nets_sorted = sorted(c_nets)
            extracted_sds.append(
                ExtractedSDRegion(
                    island_id=isl_id,
                    x0=round(sd_x0, 4), y0=round(isl_bb.y0, 4),
                    x1=round(sd_x1, 4), y1=round(isl_bb.y1, 4),
                    left_device=left_dev.name if left_dev else None,
                    left_term=left_term,
                    right_device=right_dev.name if right_dev else None,
                    right_term=right_term,
                    is_cross_instance_shared=is_cross,
                    contact_count=c_count,
                    contact_nets=c_nets_sorted,
                    expected_nets=exp_nets_list,
                )
            )

            # Check 2E: Physical short on S/D diffusion contacts
            if len(c_nets_sorted) > 1 or (exp_nets_list and c_nets_sorted and not (set(c_nets_sorted) <= set(exp_nets_list))):
                sd_shorts += 1
                viols.append(
                    GeometryViolation(
                        "gate2_lvs_lite",
                        "SHARED_SD_DIFFUSION_SHORT",
                        "CRITICAL",
                        f"S/D diffusion region X=[{sd_x0:.3f},{sd_x1:.3f}] expected {exp_nets_list} but contacts tie to {c_nets_sorted}",
                        sd_bb.to_list(),
                    )
                )

            # Check 2F: Missing contact on active MOS S/D finger (allow ONLY strictly fanout==2 internal cascode!)
            has_active_owner = (left_dev is not None and not left_dev.is_dummy) or (right_dev is not None and not right_dev.is_dummy)
            if has_active_owner and c_count == 0:
                cand_cascode = (
                    is_cross
                    and left_dev is not None
                    and right_dev is not None
                    and (not left_dev.is_dummy)
                    and (not right_dev.is_dummy)
                    and len(exp_nets_list) == 1
                    and (exp_nets_list[0] not in port_set)
                    and (
                        bool(left_dev.params.get("right_abut") == 2)
                        or bool(right_dev.params.get("left_abut") == 2)
                        or bool(left_dev.params.get("cascode_shared", False))
                        or bool(right_dev.params.get("cascode_shared", False))
                    )
                )
                if cand_cascode:
                    # Global fanout verification: check if ANY OTHER terminal (e.g. M3.G, another S/D, R/C, pin) uses this net!
                    c_net = exp_nets_list[0]
                    allowed_owners = {(left_dev.name, left_term), (right_dev.name, right_term)}
                    ext_terms = [
                        f"{d_any.name}.{t_any}"
                        for d_any in cell.devices
                        for t_any, n_any in d_any.nets.items()
                        if n_any == c_net and (d_any.name, t_any) not in allowed_owners
                    ]
                    if ext_terms:
                        unconnected_sd_fingers += 1
                        viols.append(
                            GeometryViolation(
                                "gate2_lvs_lite",
                                "UNCONTACTED_NODE_HAS_EXTERNAL_FANOUT",
                                "CRITICAL",
                                f"Uncontacted cascode diffusion ({left_dev.name}.{left_term}/{right_dev.name}.{right_term}, net='{c_net}') has external fanout {ext_terms} that cannot be reached without contacts!",
                                sd_bb.to_list(),
                            )
                        )
                    else:
                        uncontacted_cascode_junctions += 1
                else:
                    unconnected_sd_fingers += 1
                    owners_str = "/".join(
                        s for s in [
                            f"{left_dev.name}.{left_term}" if left_dev else "",
                            f"{right_dev.name}.{right_term}" if right_dev else "",
                        ] if s
                    )
                    viols.append(
                        GeometryViolation(
                            "gate2_lvs_lite",
                            "UNCONNECTED_SD_DIFFUSION_FINGER",
                            "CRITICAL",
                            f"Active S/D diffusion finger ({owners_str}, net={exp_nets_list}) at X=[{sd_x0:.3f},{sd_x1:.3f}] has 0 physical contacts",
                            sd_bb.to_list(),
                        )
                    )

    # Check declared nf vs extracted finger count per MOS device (when DIFF exists inside cell)
    missing_finger_devs = 0
    if diff_rects:
        for d in mos_devices:
            exp_nf = d.params.get("nf")
            if isinstance(exp_nf, (int, float)) and not isinstance(exp_nf, bool) and int(round(float(exp_nf))) > 0:
                exp_nf_i = int(round(float(exp_nf)))
                got_nf = len(dev_fingers_map.get(d.name, []))
                # Only check when device actually has DIFF geometry drawn inside it
                has_drawn_diff = any(r.bbox.intersects(d.bbox, tol=0.01) for r in diff_rects)
                if has_drawn_diff and got_nf != exp_nf_i:
                    if got_nf > exp_nf_i:
                        unintended_fets += (got_nf - exp_nf_i)
                        viols.append(
                            GeometryViolation(
                                "gate2_lvs_lite",
                                "UNINTENDED_PARASITIC_FET",
                                "CRITICAL",
                                f"MOS '{d.name}' has {got_nf} physical POLY-over-DIFF channels > declared nf={exp_nf_i}",
                                d.bbox.to_list(),
                            )
                        )
                    else:
                        missing_finger_devs += 1
                        viols.append(
                            GeometryViolation(
                                "gate2_lvs_lite",
                                "MISSING_MOS_FINGER",
                                "CRITICAL",
                                f"MOS '{d.name}' has only {got_nf} extracted physical fingers < declared nf={exp_nf_i}",
                                d.bbox.to_list(),
                            )
                        )

    # ------------------------------------------------------------------
    # 3. Diffusion Break Matching Audit across MatchingGroups (Checklist #11)
    # ------------------------------------------------------------------
    diff_break_errs = 0
    dev_by_name = {d.name: d for d in cell.devices}
    for mg in cell.matching_groups:
        member_break_ratios: Dict[str, float] = {}
        member_sa_min: Dict[str, float] = {}
        member_counts: Dict[str, int] = {}
        for mname, dnames in mg.members.items():
            lods = [dev_lod[dn] for dn in dnames if dn in dev_lod]
            if not lods:
                continue
            member_counts[mname] = len(lods)
            member_break_ratios[mname] = sum(x["sti_break_sides"] for x in lods) / (2.0 * len(lods))
            member_sa_min[mname] = sum(min(x["sa_um"], x["sb_um"]) for x in lods) / len(lods)

        if len(member_break_ratios) >= 2:
            br_vals = list(member_break_ratios.values())
            if (max(br_vals) - min(br_vals)) > 0.01:
                diff_break_errs += 1
                viols.append(
                    GeometryViolation(
                        "gate4_beyond_drc",
                        "DIFFUSION_BREAK_MISMATCH",
                        "HIGH",
                        f"MatchingGroup '{mg.name}' has asymmetric STI diffusion-break exposure across members: { {k: round(v, 3) for k, v in member_break_ratios.items()} }",
                    )
                )
            # For 1:1 matched pairs with close unbuffered STI edge (< 1.5um), also enforce sa/sb LOD proximity symmetry
            elif len(set(member_counts.values())) == 1:
                sa_vals = list(member_sa_min.values())
                if min(sa_vals) < 1.50 and (max(sa_vals) - min(sa_vals)) > 0.35:
                    diff_break_errs += 1
                    viols.append(
                        GeometryViolation(
                            "gate4_beyond_drc",
                            "DIFFUSION_BREAK_MISMATCH",
                            "HIGH",
                            f"MatchingGroup '{mg.name}' has asymmetric close-edge LOD distance min(sa,sb) across 1:1 members: { {k: round(v, 3) for k, v in member_sa_min.items()} }",
                        )
                    )

    # ------------------------------------------------------------------
    # 4. True Bulk / Well / Tap Physical Connectivity & Max Tap Distance (#4, #45)
    # ------------------------------------------------------------------
    nw_rects = [r for r in cell.rects if r.layer == "NW"]
    dnw_rects = [r for r in cell.rects if r.layer == "DNW"]
    nsdm_rects = [r for r in cell.rects if r.layer == "NSDM"]
    psdm_rects = [r for r in cell.rects if r.layer == "PSDM"]

    nw_islands = _cluster_bboxes(nw_rects, tol=tol)
    dnw_islands = _cluster_bboxes(dnw_rects, tol=tol)

    def _find_containing_island(bb: BBox, islands: List[List[Rect]]) -> Optional[int]:
        """Return island index ONLY when `bb` is 100% covered by the orthogonal union of that well island."""
        for idx_i, rects_i in enumerate(islands):
            if _rect_fully_covered_by_union(bb, rects_i, tol=tol):
                return idx_i
        return None

    def _overlaps_any_island(bb: BBox, islands: List[List[Rect]]) -> Optional[int]:
        for idx_i, rects_i in enumerate(islands):
            for rr in rects_i:
                if rr.bbox.intersects(bb, tol=tol):
                    return idx_i
        return None

    # Build list of PHYSICALLY CONTACTED taps (TAP rect + LICON contact + metal net!)
    ntaps_by_nw: Dict[int, List[Tuple[BBox, Set[str]]]] = {}
    ptaps_by_dnw: Dict[Optional[int], List[Tuple[BBox, Set[str]]]] = {}
    total_valid_taps = 0
    uncontacted_taps = 0

    for tidx in by_layer.get("TAP", []):
        tr = cond_rects[tidx]
        tbb = tr.bbox
        # Must actually carry >= 1 LICON contact inside TAP rect AND connect to metal!
        tap_has_licon = any(
            tbb.touches_or_intersects(vbb, tol=0.02)
            for _v, vbb in licon_vias
        )
        rt = uf.find(tidx)
        t_nets = set(comp_metal_nets.get(rt, set()))
        if not tap_has_licon or not comp_has_metal.get(rt, False) or not t_nets:
            uncontacted_taps += 1
            continue

        total_valid_taps += 1
        nw_id = _find_containing_island(tbb, nw_islands)
        has_nsdm = any(nr.bbox.intersects(tbb, tol=tol) for nr in nsdm_rects)
        has_psdm = any(pr.bbox.intersects(tbb, tol=tol) for pr in psdm_rects)

        if nw_id is not None and not has_psdm:
            ntaps_by_nw.setdefault(nw_id, []).append((tbb, t_nets))
        elif nw_id is None and not has_nsdm:
            dnw_id = _find_containing_island(tbb, dnw_islands)
            ptaps_by_dnw.setdefault(dnw_id, []).append((tbb, t_nets))

    max_tap_d = float(
        max_tap_distance_um
        if max_tap_distance_um is not None
        else pdk.reliability.get("max_well_tap_distance_um", 35.0 if pdk.node_nm >= 180 else 20.0)
    )

    bulk_tap_errs = 0
    worst_tap_dist_um = 0.0

    # Enforce Bulk/Well/Tap connectivity whenever the cell is a routed/guarded macro (or strict_bulk_tap=True and cell has TAP/guard_rings/pins)
    # Note: Even in strict mode, if a minimal test cell has NO guard_rings AND NO TAP AND NO pins (e.g. standalone add_mos_unit fuzz),
    # callers can pass strict_bulk_tap=False; for real verify_layout() macros (with pins or guard rings or >0 TAP), always enforce!
    enforce_bulk = strict_bulk_tap and bool(diff_rects)
    if enforce_bulk:
        for d in mos_devices:
            # Find device's active bbox (tighter than total device bbox)
            d_diffs = [r for r in diff_rects if r.bbox.intersects(d.bbox, tol=tol)]
            if not d_diffs:
                continue
            # Clip intersecting diff rects to device X bounds (handles continuous abutted strips!)
            dx0 = max(min(r.x0 for r in d_diffs), d.x0)
            dx1 = min(max(r.x1 for r in d_diffs), d.x1)
            dy0 = min(r.y0 for r in d_diffs)
            dy1 = max(r.y1 for r in d_diffs)
            act_bb = BBox(dx0, dy0, dx1, dy1)

            base_kind = d.kind.replace("dummy_", "")
            bulk_net = d.nets.get("B", "")
            if base_kind == "pmos":
                nw_id = _find_containing_island(act_bb, nw_islands)
                if nw_id is None:
                    bulk_tap_errs += 1
                    partial_nw = _overlaps_any_island(act_bb, nw_islands)
                    if partial_nw is not None:
                        viols.append(
                            GeometryViolation(
                                "gate2_lvs_lite",
                                "PMOS_DIFF_OUTSIDE_NWELL",
                                "CRITICAL",
                                f"PMOS '{d.name}' active diffusion partially extends outside NW island #{partial_nw} polygon union!",
                                act_bb.to_list(),
                            )
                        )
                    else:
                        viols.append(
                            GeometryViolation(
                                "gate2_lvs_lite",
                                "PMOS_MISSING_NWELL",
                                "CRITICAL",
                                f"PMOS '{d.name}' active region is not enclosed by any NW polygon",
                                act_bb.to_list(),
                            )
                        )
                    continue
                valid_taps = [
                    tbb for tbb, tnets in ntaps_by_nw.get(nw_id, [])
                    if (not bulk_net) or (bulk_net in tnets)
                ]
                if not valid_taps:
                    found_nets = sorted({n for _, tn in ntaps_by_nw.get(nw_id, []) for n in tn})
                    bulk_tap_errs += 1
                    viols.append(
                        GeometryViolation(
                            "gate2_lvs_lite",
                            "FLOATING_NWELL_OR_WRONG_BULK_TIE",
                            "CRITICAL",
                            f"PMOS '{d.name}' (B='{bulk_net}') sits in NW island #{nw_id} with NO contacted N+ well tap tied to '{bulk_net}' (found tap nets: {found_nets})",
                            act_bb.to_list(),
                        )
                    )
                    continue
                tdist = _bbox_max_corner_to_nearest_tap(act_bb, valid_taps)
                worst_tap_dist_um = max(worst_tap_dist_um, tdist)
                if tdist > max_tap_d + 1e-6:
                    bulk_tap_errs += 1
                    viols.append(
                        GeometryViolation(
                            "gate4_beyond_drc",
                            "WELL_TAP_DISTANCE_EXCEEDED",
                            "HIGH",
                            f"PMOS '{d.name}' max distance to nearest contacted N+ well tap is {tdist:.2f}um > limit {max_tap_d:.2f}um",
                            act_bb.to_list(),
                        )
                    )
            elif base_kind == "nmos":
                bad_nw = _overlaps_any_island(act_bb, nw_islands)
                if bad_nw is not None:
                    bulk_tap_errs += 1
                    viols.append(
                        GeometryViolation(
                            "gate2_lvs_lite",
                            "NMOS_INSIDE_NWELL",
                            "CRITICAL",
                            f"NMOS '{d.name}' active region overlaps NW island #{bad_nw}",
                            act_bb.to_list(),
                        )
                    )
                    continue
                dnw_id = _find_containing_island(act_bb, dnw_islands)
                valid_taps = [
                    tbb for tbb, tnets in ptaps_by_dnw.get(dnw_id, [])
                    if (not bulk_net) or (bulk_net in tnets)
                ]
                if not valid_taps:
                    found_nets = sorted({n for _, tn in ptaps_by_dnw.get(dnw_id, []) for n in tn})
                    bulk_tap_errs += 1
                    viols.append(
                        GeometryViolation(
                            "gate2_lvs_lite",
                            "FLOATING_SUBSTRATE_OR_WRONG_BULK_TIE",
                            "CRITICAL",
                            f"NMOS '{d.name}' (B='{bulk_net}', dnw={dnw_id}) has NO contacted P+ substrate tap tied to '{bulk_net}' (found tap nets: {found_nets})",
                            act_bb.to_list(),
                        )
                    )
                    continue
                tdist = _bbox_max_corner_to_nearest_tap(act_bb, valid_taps)
                worst_tap_dist_um = max(worst_tap_dist_um, tdist)
                if tdist > max_tap_d + 1e-6:
                    bulk_tap_errs += 1
                    viols.append(
                        GeometryViolation(
                            "gate4_beyond_drc",
                            "SUBSTRATE_TAP_DISTANCE_EXCEEDED",
                            "HIGH",
                            f"NMOS '{d.name}' max distance to nearest contacted P+ substrate tap is {tdist:.2f}um > limit {max_tap_d:.2f}um",
                            act_bb.to_list(),
                        )
                    )

    metrics = {
        "diff_islands": len(diff_islands),
        "extracted_fingers": len(extracted_fingers),
        "extracted_sd_regions": len(extracted_sds),
        "shared_sd_junctions": shared_sd_junctions,
        "uncontacted_cascode_junctions": uncontacted_cascode_junctions,
        "unintended_parasitic_fets": unintended_fets,
        "missing_finger_devs": missing_finger_devs,
        "unconnected_mos_fingers": unconnected_fingers,
        "illegal_sd_shares": illegal_sd_shares,
        "sd_diffusion_shorts": sd_shorts,
        "unconnected_sd_fingers": unconnected_sd_fingers,
        "diff_break_errs": diff_break_errs,
        "nw_islands": len(nw_islands),
        "valid_contacted_taps": total_valid_taps,
        "uncontacted_taps": uncontacted_taps,
        "bulk_tap_errs": bulk_tap_errs,
        "worst_tap_dist_um": round(worst_tap_dist_um, 3),
        "max_tap_dist_limit_um": round(max_tap_d, 3),
    }
    return GeometryExtractionReport(
        status="PASS" if not viols else "FAIL",
        metrics=metrics,
        fingers=extracted_fingers,
        sd_regions=extracted_sds,
        device_lod=dev_lod,
        violations=viols,
    )
