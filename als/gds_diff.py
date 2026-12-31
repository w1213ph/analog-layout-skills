"""Two-GDS Mask Diff, Frozen-Region / Edit-Window Guard & Hierarchical Array Auditor.

Clean-room pure-Python GDSII audit engine (zero mandatory external dependencies,
automatically upgrades to exact KLayout boolean Region XOR when `klayout.db` is installed!):
- Compares baseline vs candidate binary GDSII files on identical DBU
- Scans every polygon vertex against `mfg_grid_um` for newly introduced off-grid coordinates
- Enforces `--freeze L/D` (zero edits permitted on frozen layers)
- Enforces `--allow-window L/D@x0,y0,x1,y1` (in um; forbids ANY edits outside declared edit boxes!)
- Audits hierarchical regular arrays (`SREF`/`AREF` grid origin, pitch, missing/duplicate sites,
  orientation uniformity, AND flags child cells drawing polygons on parent-reserved bus layers!)
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

# GDSII record type constants
_UNITS = 0x0305
_ENDLIB = 0x0400
_BGNSTR = 0x0502
_STRNAME = 0x0606
_ENDSTR = 0x0700
_BOUNDARY = 0x0800
_PATH = 0x0900
_SREF = 0x0A00
_AREF = 0x0B00
_TEXT = 0x0C00
_LAYER = 0x0D02
_DATATYPE = 0x0E02
_WIDTH = 0x0F03
_XY = 0x1003
_ENDEL = 0x1100
_SNAME = 0x1206
_COLROW = 0x1302
_TEXTTYPE = 0x1602
_STRING = 0x1906
_STRANS = 0x1A01
_MAG = 0x1B05
_ANGLE = 0x1C05
_PATHTYPE = 0x2102
_BOX = 0x2D00
_BOXTYPE = 0x2E02
_BGNEXTN = 0x3003
_ENDEXTN = 0x3103


def _gds_real8(b: bytes) -> float:
    sign = -1.0 if (b[0] & 0x80) else 1.0
    exp = (b[0] & 0x7F) - 64
    mant = int.from_bytes(b[1:8], "big") / float(1 << 56)
    return sign * mant * (16.0 ** exp)


def _read_gds_structures(path: str | Path) -> Dict[str, Any]:
    """Pure-Python binary GDSII parser extracting DBU, per-cell BOUNDARY/BOX/PATH shapes (incl. WIDTH/PATHTYPE), and SREF/AREF."""
    p = Path(path)
    raw = p.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    pos = 0
    n = len(raw)

    dbu_um = 0.001
    cells: Dict[str, Dict[str, Any]] = {}
    cur_cell: Optional[Dict[str, Any]] = None
    elem_kind: Optional[str] = None
    elem_layer = 0
    elem_dtype = 0
    elem_width = 0
    elem_pathtype = 0
    elem_bgnextn = 0
    elem_endextn = 0
    elem_xy: List[Tuple[int, int]] = []
    elem_sname = ""
    elem_str = ""
    elem_strans = 0
    elem_mag = 1.0
    elem_angle = 0.0
    elem_colrow = (1, 1)
    unsupported: List[str] = []

    while pos + 4 <= n:
        rlen, rtype = struct.unpack(">HH", raw[pos : pos + 4])
        if rlen < 4 or pos + rlen > n:
            raise ValueError(f"Corrupt GDSII record at byte {pos}")
        payload = raw[pos + 4 : pos + rlen]
        pos += rlen

        if rtype == _ENDLIB:
            # Official Calma GDSII v6.0 stream files (e.g. Cadence strmout) pad with 0x00 to a 2048-byte block after ENDLIB.
            if any(b != 0 for b in raw[pos:]):
                raise ValueError(f"Unexpected non-zero trailing data after ENDLIB at byte {pos}")
            break
        elif rtype == _UNITS and len(payload) == 16:
            _user_unit = _gds_real8(payload[0:8])
            dbu_m = _gds_real8(payload[8:16])
            dbu_um = round(dbu_m * 1e6, 12)
        elif rtype == _BGNSTR:
            cur_cell = {"name": "", "polys": defaultdict(list), "texts": defaultdict(list), "refs": []}
        elif rtype == _STRNAME and cur_cell is not None:
            cur_cell["name"] = payload.rstrip(b"\x00").decode("ascii", errors="replace")
            cells[cur_cell["name"]] = cur_cell
        elif rtype == _ENDSTR:
            cur_cell = None
        elif rtype in (_BOUNDARY, _PATH, _BOX, _SREF, _AREF, _TEXT):
            elem_kind = {
                _BOUNDARY: "BOUNDARY",
                _PATH: "PATH",
                _BOX: "BOX",
                _SREF: "SREF",
                _AREF: "AREF",
                _TEXT: "TEXT",
            }[rtype]
            elem_layer, elem_dtype, elem_width, elem_pathtype, elem_bgnextn, elem_endextn = 0, 0, 0, 0, 0, 0
            elem_xy, elem_sname, elem_str, elem_strans, elem_mag, elem_angle, elem_colrow = [], "", "", 0, 1.0, 0.0, (1, 1)
        elif rtype == _LAYER and len(payload) == 2:
            elem_layer = struct.unpack(">h", payload)[0]
        elif rtype in (_DATATYPE, _BOXTYPE, _TEXTTYPE) and len(payload) == 2:
            elem_dtype = struct.unpack(">h", payload)[0]
        elif rtype == _STRING:
            elem_str = payload.rstrip(b"\x00").decode("ascii", errors="replace")
        elif rtype == _WIDTH and len(payload) == 4:
            elem_width = struct.unpack(">i", payload)[0]
        elif rtype == _PATHTYPE and len(payload) == 2:
            elem_pathtype = struct.unpack(">h", payload)[0]
        elif rtype == _BGNEXTN and len(payload) == 4:
            elem_bgnextn = struct.unpack(">i", payload)[0]
        elif rtype == _ENDEXTN and len(payload) == 4:
            elem_endextn = struct.unpack(">i", payload)[0]
        elif rtype == _SNAME:
            elem_sname = payload.rstrip(b"\x00").decode("ascii", errors="replace")
        elif rtype == _STRANS and len(payload) == 2:
            elem_strans = struct.unpack(">H", payload)[0]
        elif rtype == _MAG and len(payload) == 8:
            elem_mag = _gds_real8(payload)
        elif rtype == _ANGLE and len(payload) == 8:
            elem_angle = _gds_real8(payload)
        elif rtype == _COLROW and len(payload) == 4:
            elem_colrow = struct.unpack(">hh", payload)
        elif rtype == _XY:
            cnt = len(payload) // 8
            ints = struct.unpack(f">{cnt * 2}i", payload)
            elem_xy = [(ints[2 * i], ints[2 * i + 1]) for i in range(cnt)]
        elif rtype == _ENDEL and cur_cell is not None and elem_kind is not None:
            if elem_kind in ("BOUNDARY", "BOX", "PATH") and elem_xy:
                cur_cell["polys"][f"{elem_layer}/{elem_dtype}"].append(
                    {
                        "kind": elem_kind,
                        "pts": tuple(elem_xy),
                        "width": elem_width,
                        "pathtype": elem_pathtype,
                        "bgnextn": elem_bgnextn,
                        "endextn": elem_endextn,
                    }
                )
            elif elem_kind == "TEXT" and elem_xy:
                cur_cell["texts"][f"{elem_layer}/{elem_dtype}"].append(
                    {"text": elem_str, "x": elem_xy[0][0], "y": elem_xy[0][1]}
                )
            elif elem_kind in ("SREF", "AREF") and elem_sname and elem_xy:
                if abs(elem_mag - 1.0) > 1e-6:
                    unsupported.append(f"NON_UNIT_MAG({elem_sname}: mag={elem_mag})")
                if abs(elem_angle - round(elem_angle / 90.0) * 90.0) > 1e-4:
                    unsupported.append(f"NON_ORTHOGONAL_ANGLE({elem_sname}: angle={elem_angle})")
                mirror_x = bool(elem_strans & 0x8000)
                ang = int(round(elem_angle)) % 360
                orient_map = {
                    (False, 0): "R0", (False, 90): "R90", (False, 180): "R180", (False, 270): "R270",
                    (True, 0): "MX", (True, 90): "MXR90", (True, 180): "MY", (True, 270): "MYR90",
                }
                orient = orient_map.get((mirror_x, ang), f"M{int(mirror_x)}_A{ang}")
                if elem_kind == "SREF":
                    cur_cell["refs"].append({"sname": elem_sname, "x": elem_xy[0][0], "y": elem_xy[0][1], "orient": orient})
                else:
                    cols, rows = elem_colrow
                    x0, y0 = elem_xy[0]
                    dx = (elem_xy[1][0] - x0) // max(cols, 1) if len(elem_xy) >= 2 else 0
                    dy = (elem_xy[2][1] - y0) // max(rows, 1) if len(elem_xy) >= 3 else 0
                    for r in range(rows):
                        for c in range(cols):
                            cur_cell["refs"].append({"sname": elem_sname, "x": x0 + c * dx, "y": y0 + r * dy, "orient": orient})
            elem_kind = None

    return {"file": p.name, "sha256": sha, "dbu_um": dbu_um, "cells": cells, "unsupported": unsupported}


_ORIENT_MAT: Dict[str, Tuple[int, int, int, int]] = {
    "R0": (1, 0, 0, 1),
    "R90": (0, -1, 1, 0),
    "R180": (-1, 0, 0, -1),
    "R270": (0, 1, -1, 0),
    "MX": (1, 0, 0, -1),
    "MY": (-1, 0, 0, 1),
    "MXR90": (0, 1, 1, 0),
    "MYR90": (0, -1, -1, 0),
}
_MAT_ORIENT: Dict[Tuple[int, int, int, int], str] = {v: k for k, v in _ORIENT_MAT.items()}


def _compose_orient(outer: str, inner: str) -> str:
    a, b, c, d = _ORIENT_MAT.get(outer, (1, 0, 0, 1))
    e, f, g, h = _ORIENT_MAT.get(inner, (1, 0, 0, 1))
    prod = (a * e + b * g, a * f + b * h, c * e + d * g, c * f + d * h)
    return _MAT_ORIENT.get(prod, outer)


def _transform_pts(pts: Sequence[Tuple[int, int]], dx: int, dy: int, orient: str) -> Tuple[Tuple[int, int], ...]:
    a, b, c, d = _ORIENT_MAT.get(orient, (1, 0, 0, 1))
    return tuple((a * x + b * y + dx, c * x + d * y + dy) for x, y in pts)


def _flatten_cell_texts(cells: Dict[str, Any], top_name: str) -> Counter:
    """Flatten all GDS TEXT labels (layer/texttype, text, x, y) through hierarchy transforms."""
    if top_name not in cells:
        raise ValueError(f"Top cell '{top_name}' not found in GDS (available: {sorted(cells.keys())})")
    out: Counter = Counter()

    def _walk(cname: str, dx: int, dy: int, orient: str, depth: int) -> None:
        if depth > 64 or cname not in cells:
            return
        c = cells[cname]
        for lyr, tlist in c.get("texts", {}).items():
            for t in tlist:
                tx, ty = _transform_pts([(t["x"], t["y"])], dx, dy, orient)[0]
                out[(lyr, t["text"], tx, ty)] += 1
        for ref in c["refs"]:
            rx, ry = _transform_pts([(ref["x"], ref["y"])], dx, dy, orient)[0]
            _walk(ref["sname"], rx, ry, _compose_orient(orient, ref["orient"]), depth + 1)

    _walk(top_name, 0, 0, "R0", 0)
    return out


def _flatten_cell_polys(cells: Dict[str, Any], top_name: str) -> Dict[str, List[Dict[str, Any]]]:
    if top_name not in cells:
        raise ValueError(f"Top cell '{top_name}' not found in GDS (available: {sorted(cells.keys())})")
    flat: Dict[str, List[Dict[str, Any]]] = defaultdict(list)

    def _rec(cname: str, dx: int, dy: int, orient: str, depth: int) -> None:
        if depth > 64 or cname not in cells:
            return
        c = cells[cname]
        for lkey, slist in c["polys"].items():
            for sh in slist:
                flat[lkey].append(
                    {
                        "kind": sh["kind"],
                        "pts": _transform_pts(sh["pts"], dx, dy, orient),
                        "width": sh["width"],
                        "pathtype": sh["pathtype"],
                        "bgnextn": sh["bgnextn"],
                        "endextn": sh["endextn"],
                    }
                )
        for ref in c["refs"]:
            rx, ry = _transform_pts([(ref["x"], ref["y"])], dx, dy, orient)[0]
            _rec(ref["sname"], rx, ry, _compose_orient(orient, ref["orient"]), depth + 1)

    _rec(top_name, 0, 0, "R0", 0)
    return flat


def _shape_bbox(sh: Dict[str, Any]) -> Tuple[int, int, int, int]:
    pts = sh["pts"]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    x0, y0, x1, y1 = min(xs), min(ys), max(xs), max(ys)
    if sh["kind"] == "PATH":
        hw = abs(int(sh["width"])) // 2
        ext = max(
            hw if sh["pathtype"] in (1, 2) else 0,
            abs(int(sh["bgnextn"])),
            abs(int(sh["endextn"])),
        )
        pad = max(hw, ext)
        return (x0 - pad, y0 - pad, x1 + pad, y1 + pad)
    return (x0, y0, x1, y1)


def _shape_area_dbu2(sh: Dict[str, Any]) -> float:
    pts = sh["pts"]
    if sh["kind"] == "PATH":
        w = abs(int(sh["width"]))
        if w <= 0 or len(pts) < 2:
            return 0.0
        length = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))
        if sh["pathtype"] in (1, 2):
            length += w
        elif sh["pathtype"] == 4:
            length += max(0, int(sh["bgnextn"])) + max(0, int(sh["endextn"]))
        return length * w
    area2 = 0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        area2 += x1 * y2 - x2 * y1
    return abs(area2) * 0.5


def _canon_shape_sig(sh: Dict[str, Any]) -> Tuple[Any, ...]:
    """Canonical signature for BOUNDARY/BOX (vertex ring) and PATH (centerline + WIDTH + PATHTYPE + EXTN)."""
    pts = sh["pts"]
    if sh["kind"] == "PATH":
        p_fwd = tuple(pts)
        p_rev = tuple(reversed(pts))
        if p_rev < p_fwd:
            canon_pts = p_rev
            bext, eext = int(sh["endextn"]), int(sh["bgnextn"])
        else:
            canon_pts = p_fwd
            bext, eext = int(sh["bgnextn"]), int(sh["endextn"])
        return ("PATH", int(sh["width"]), int(sh["pathtype"]), bext, eext, canon_pts)
    ring = list(pts[:-1]) if (len(pts) >= 2 and pts[0] == pts[-1]) else list(pts)
    if not ring:
        return ("POLY", ())
    min_i = min(range(len(ring)), key=lambda i: ring[i])
    rot = tuple(ring[min_i:] + ring[:min_i])
    rev_ring = list(reversed(ring))
    min_r = min(range(len(rev_ring)), key=lambda i: rev_ring[i])
    rot_rev = tuple(rev_ring[min_r:] + rev_ring[:min_r])
    return ("POLY", min(rot, rot_rev))


def _try_klayout_layer_xor(
    old_gds: str | Path,
    new_gds: str | Path,
    old_top: str,
    new_top: str,
    all_layers: Sequence[str],
    wins: Optional[Dict[str, Optional[List[Tuple[int, int, int, int]]]]],
) -> Optional[Dict[str, Any]]:
    """Use exact KLayout boolean Region XOR when klayout.db is installed."""
    try:
        import klayout.db as kdb  # type: ignore[import-not-found]
    except Exception:
        return None
    l_old, l_new = kdb.Layout(), kdb.Layout()
    l_old.read(str(old_gds))
    l_new.read(str(new_gds))
    c_old = l_old.cell(old_top)
    c_new = l_new.cell(new_top)
    if c_old is None or c_new is None:
        return None
    out: Dict[str, Any] = {}
    for lyr in all_layers:
        gl, gd = (int(x) for x in lyr.split("/"))
        li_o = l_old.find_layer(gl, gd)
        li_n = l_new.find_layer(gl, gd)
        reg_o = kdb.Region(c_old.begin_shapes_rec(li_o)) if li_o is not None else kdb.Region()
        reg_n = kdb.Region(c_new.begin_shapes_rec(li_n)) if li_n is not None else kdb.Region()
        xor_reg = reg_o ^ reg_n
        outside_cnt = 0
        first_out_bb = None
        if not xor_reg.is_empty() and wins is not None and lyr in wins and wins[lyr] is not None:
            allow_reg = kdb.Region()
            for x0, y0, x1, y1 in wins[lyr]:  # type: ignore[union-attr]
                allow_reg.insert(kdb.Box(x0, y0, x1, y1))
            out_reg = xor_reg - allow_reg
            outside_cnt = out_reg.count()
            if outside_cnt > 0:
                bb = out_reg.bbox()
                first_out_bb = (bb.left, bb.bottom, bb.right, bb.top)
        out[lyr] = {
            "xor_count": xor_reg.count(),
            "xor_area_dbu2": float(xor_reg.area()),
            "outside_count": outside_cnt,
            "first_out_bb": first_out_bb,
        }
    return out


def _parse_windows(specs: Sequence[str], dbu_um: float) -> Optional[Dict[str, Optional[List[Tuple[int, int, int, int]]]]]:
    if not specs:
        return None
    if list(specs) == ["none"]:
        return {}
    wins: Dict[str, Optional[List[Tuple[int, int, int, int]]]] = {}
    for spec in specs:
        lkey, sep, coords = spec.partition("@")
        if not sep:
            wins[lkey] = None
            continue
        vals = [float(v.strip()) for v in coords.split(",")]
        if len(vals) != 4 or vals[0] >= vals[2] or vals[1] >= vals[3]:
            raise ValueError(f"Invalid allow-window spec {spec!r}; expected L/D@x0,y0,x1,y1 (in um)")
        box_dbu = tuple(int(round(v / dbu_um)) for v in vals)
        wins.setdefault(lkey, [])
        assert wins[lkey] is not None
        wins[lkey].append(box_dbu)  # type: ignore[arg-type]
    return wins


def _bbox_inside_any(bb: Tuple[int, int, int, int], boxes: Sequence[Tuple[int, int, int, int]]) -> bool:
    return any(bb[0] >= b[0] and bb[1] >= b[1] and bb[2] <= b[2] and bb[3] <= b[3] for b in boxes)


def diff_gds_files(
    old_gds: str | Path,
    new_gds: str | Path,
    top_cell: str,
    old_top_cell: Optional[str] = None,
    mfg_grid_um: float = 0.005,
    freeze_layers: Sequence[str] = (),
    allow_windows: Sequence[str] = (),
    out_dir: Optional[str | Path] = None,
) -> Dict[str, Any]:
    """Compare two binary GDSII files with frozen-layer, allowed-edit-window, and off-grid vertex checks."""
    old_data = _read_gds_structures(old_gds)
    new_data = _read_gds_structures(new_gds)
    if abs(old_data["dbu_um"] - new_data["dbu_um"]) > 1e-12:
        raise ValueError(f"DBU mismatch: {old_data['dbu_um']} vs {new_data['dbu_um']} um")
    dbu_um = old_data["dbu_um"]
    step_dbu = int(round(mfg_grid_um / dbu_um))
    if step_dbu < 1 or abs(step_dbu * dbu_um - mfg_grid_um) > 1e-9:
        raise ValueError(f"mfg_grid_um={mfg_grid_um} is not an integral multiple of DBU={dbu_um}")

    old_flat = _flatten_cell_polys(old_data["cells"], old_top_cell or top_cell)
    new_flat = _flatten_cell_polys(new_data["cells"], top_cell)
    old_texts = _flatten_cell_texts(old_data["cells"], old_top_cell or top_cell)
    new_texts = _flatten_cell_texts(new_data["cells"], top_cell)
    all_layers = sorted(set(old_flat.keys()) | set(new_flat.keys()))
    wins = _parse_windows(allow_windows, dbu_um)

    klayout_xor = _try_klayout_layer_xor(old_gds, new_gds, old_top_cell or top_cell, top_cell, all_layers, wins)
    unsupported_features = list(old_data.get("unsupported", [])) + list(new_data.get("unsupported", []))
    if klayout_xor is None and unsupported_features:
        raise NotImplementedError(
            f"UNSUPPORTED_GDS_TRANSFORM without klayout.db: {unsupported_features[:5]} (install klayout for exact boolean Region XOR!)"
        )

    freeze_set = set(freeze_layers)
    changed_layers: List[str] = []
    frozen_violations: List[str] = []
    window_violations: Dict[str, Any] = {}
    layer_stats: Dict[str, Any] = {}
    extra_offgrid_total = 0

    for lyr in all_layers:
        old_shapes = old_flat.get(lyr, [])
        new_shapes = new_flat.get(lyr, [])
        old_map: Dict[Tuple[Any, ...], List[Dict[str, Any]]] = defaultdict(list)
        new_map: Dict[Tuple[Any, ...], List[Dict[str, Any]]] = defaultdict(list)
        for sh in old_shapes:
            old_map[_canon_shape_sig(sh)].append(sh)
        for sh in new_shapes:
            new_map[_canon_shape_sig(sh)].append(sh)

        old_c = Counter({k: len(v) for k, v in old_map.items()})
        new_c = Counter({k: len(v) for k, v in new_map.items()})
        added_sigs = list((new_c - old_c).elements())
        removed_sigs = list((old_c - new_c).elements())
        added_shapes = [new_map[s][0] for s in added_sigs]
        removed_shapes = [old_map[s][0] for s in removed_sigs]

        old_off = sum(1 for sh in old_shapes for x, y in sh["pts"] if (x % step_dbu or y % step_dbu))
        new_off = sum(1 for sh in new_shapes for x, y in sh["pts"] if (x % step_dbu or y % step_dbu))
        extra_off = max(0, new_off - old_off)
        extra_offgrid_total += extra_off

        if klayout_xor is not None:
            kx = klayout_xor[lyr]
            has_change = kx["xor_count"] > 0
            if has_change:
                changed_layers.append(lyr)
                if lyr in freeze_set:
                    frozen_violations.append(lyr)
                if wins is not None:
                    if lyr not in wins:
                        window_violations[lyr] = {"reason": "UNLISTED_LAYER_MODIFIED", "xor_count": kx["xor_count"]}
                    elif wins[lyr] is not None and kx["outside_count"] > 0:
                        bb = kx["first_out_bb"]
                        window_violations[lyr] = {
                            "reason": "EDIT_OUTSIDE_ALLOWED_WINDOW",
                            "count": kx["outside_count"],
                            "first_bbox_um": [round(c * dbu_um, 4) for c in bb] if bb else None,
                        }
        else:
            if added_shapes or removed_shapes:
                changed_layers.append(lyr)
                if lyr in freeze_set:
                    frozen_violations.append(lyr)
                if wins is not None:
                    if lyr not in wins:
                        window_violations[lyr] = {"reason": "UNLISTED_LAYER_MODIFIED", "added": len(added_shapes), "removed": len(removed_shapes)}
                    elif wins[lyr] is not None:
                        out_boxes = []
                        for sh in added_shapes + removed_shapes:
                            bb = _shape_bbox(sh)
                            if not _bbox_inside_any(bb, wins[lyr]):  # type: ignore[arg-type]
                                out_boxes.append([round(c * dbu_um, 4) for c in bb])
                        if out_boxes:
                            window_violations[lyr] = {"reason": "EDIT_OUTSIDE_ALLOWED_WINDOW", "count": len(out_boxes), "first_bbox_um": out_boxes[0]}

        scale_a = dbu_um * dbu_um
        layer_stats[lyr] = {
            "old_polygons": len(old_shapes),
            "new_polygons": len(new_shapes),
            "added_polygons": len(added_shapes),
            "removed_polygons": len(removed_shapes),
            "added_area_um2": round(sum(_shape_area_dbu2(sh) for sh in added_shapes) * scale_a, 4),
            "removed_area_um2": round(sum(_shape_area_dbu2(sh) for sh in removed_shapes) * scale_a, 4),
            "old_offgrid": old_off,
            "new_offgrid": new_off,
            "extra_offgrid": extra_off,
        }
        if klayout_xor is not None:
            layer_stats[lyr]["klayout_xor_area_um2"] = round(klayout_xor[lyr]["xor_area_dbu2"] * scale_a, 4)

    added_texts = [
        {"layer": lyr, "text": txt, "x_um": round(tx * dbu_um, 4), "y_um": round(ty * dbu_um, 4), "x_dbu": tx, "y_dbu": ty}
        for (lyr, txt, tx, ty) in (new_texts - old_texts).elements()
    ]
    removed_texts = [
        {"layer": lyr, "text": txt, "x_um": round(tx * dbu_um, 4), "y_um": round(ty * dbu_um, 4), "x_dbu": tx, "y_dbu": ty}
        for (lyr, txt, tx, ty) in (old_texts - new_texts).elements()
    ]
    text_violations: List[Dict[str, Any]] = []
    if (added_texts or removed_texts) and (freeze_set or wins is not None):
        for kind_tag, tlist in (("ADDED_OR_RENAMED_TEXT", added_texts), ("REMOVED_OR_RENAMED_TEXT", removed_texts)):
            for t_item in tlist:
                t_lyr = t_item["layer"]
                t_pt_bb = (t_item["x_dbu"], t_item["y_dbu"], t_item["x_dbu"], t_item["y_dbu"])
                viol = (t_lyr in freeze_set) or (
                    wins is not None
                    and (t_lyr not in wins or (wins[t_lyr] is not None and not _bbox_inside_any(t_pt_bb, wins[t_lyr])))  # type: ignore[arg-type]
                )
                if viol:
                    text_violations.append({"kind": kind_tag, "layer": t_lyr, "text": t_item["text"], "x_um": t_item["x_um"], "y_um": t_item["y_um"]})

    ok = not (frozen_violations or window_violations or extra_offgrid_total or text_violations)
    new_total_offgrid = sum(int(st["new_offgrid"]) for st in layer_stats.values())
    report: Dict[str, Any] = {
        "status": "PASS" if ok else "FAIL",
        "scope": "GDS_MASK_AND_TEXT_DIFF",
        "engine": "klayout_boolean_xor" if klayout_xor is not None else "pure_python_exact_elements",
        "old_file": old_data["file"],
        "old_sha256": old_data["sha256"],
        "new_file": new_data["file"],
        "new_sha256": new_data["sha256"],
        "added_texts": [{"layer": t["layer"], "text": t["text"], "x_um": t["x_um"], "y_um": t["y_um"]} for t in added_texts],
        "removed_texts": [{"layer": t["layer"], "text": t["text"], "x_um": t["x_um"], "y_um": t["y_um"]} for t in removed_texts],
        "text_violations": text_violations,
        "dbu_um": dbu_um,
        "mfg_grid_um": mfg_grid_um,
        "changed_layers": changed_layers,
        "frozen_violations": frozen_violations,
        "window_violations": window_violations,
        "extra_offgrid_vertices": extra_offgrid_total,
        "new_total_offgrid_vertices": new_total_offgrid,
        "layers": layer_stats,
    }
    if out_dir is not None:
        od = Path(out_dir)
        od.mkdir(parents=True, exist_ok=True)
        (od / "gds_diff.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def inspect_gds_integrity(
    gds_path: str | Path,
    top_cell: str,
    mfg_grid_um: float = 0.005,
) -> Dict[str, Any]:
    """Single-file GDS integrity audit: top cell presence, non-empty geometry, and ABSOLUTE off-grid vertex count == 0."""
    data = _read_gds_structures(gds_path)
    dbu_um = data["dbu_um"]
    step_dbu = int(round(mfg_grid_um / dbu_um))
    if step_dbu < 1 or abs(step_dbu * dbu_um - mfg_grid_um) > 1e-9:
        raise ValueError(f"mfg_grid_um={mfg_grid_um} is not an integral multiple of DBU={dbu_um}")
    if top_cell not in data["cells"]:
        return {
            "status": "FAIL",
            "reason": f"TOP_CELL_MISSING('{top_cell}' not in {sorted(data['cells'].keys())})",
            "file": data["file"],
            "sha256": data["sha256"],
            "dbu_um": dbu_um,
            "mfg_grid_um": mfg_grid_um,
            "total_shapes": 0,
            "total_offgrid_vertices": 0,
            "layers": {},
        }
    flat = _flatten_cell_polys(data["cells"], top_cell)
    total_shapes = 0
    total_offgrid = 0
    layers_summary: Dict[str, Dict[str, Any]] = {}
    scale_a = dbu_um * dbu_um
    for lyr, shapes in sorted(flat.items()):
        off = sum(1 for sh in shapes for x, y in sh["pts"] if (x % step_dbu or y % step_dbu))
        total_shapes += len(shapes)
        total_offgrid += off
        layers_summary[lyr] = {
            "shapes": len(shapes),
            "area_um2": round(sum(_shape_area_dbu2(sh) for sh in shapes) * scale_a, 4),
            "offgrid_vertices": off,
        }
    ok = (total_shapes > 0) and (total_offgrid == 0)
    reason = "OK" if ok else ("EMPTY_GDS" if total_shapes == 0 else f"ABSOLUTE_OFFGRID_VERTICES({total_offgrid})")
    texts_out = sorted({t["text"] for tlist in data["cells"][top_cell]["texts"].values() for t in tlist})
    return {
        "status": "PASS" if ok else "FAIL",
        "reason": reason,
        "file": data["file"],
        "sha256": data["sha256"],
        "top_cell": top_cell,
        "dbu_um": dbu_um,
        "mfg_grid_um": mfg_grid_um,
        "total_shapes": total_shapes,
        "total_offgrid_vertices": total_offgrid,
        "texts": texts_out,
        "layers": layers_summary,
    }


def audit_gds_hierarchy(
    gds_path: str | Path,
    parent_cell: str,
    unit_cell: str,
    expected_shape: Tuple[int, int],
    origin_um: Tuple[float, float],
    pitch_um: Tuple[float, float],
    expected_orient: str = "R0",
    tol_um: float = 0.005,
    parent_reserved_bus_layers: Sequence[str] = (),
) -> Dict[str, Any]:
    """Audit hierarchical regular array placement + child leakage onto parent-reserved bus layers."""
    data = _read_gds_structures(gds_path)
    dbu_um = data["dbu_um"]
    cells = data["cells"]
    if parent_cell not in cells:
        raise ValueError(f"Parent cell '{parent_cell}' not in GDS")
    if unit_cell not in cells:
        raise ValueError(f"Unit cell '{unit_cell}' not in GDS")

    nx, ny = expected_shape
    ox, oy = int(round(origin_um[0] / dbu_um)), int(round(origin_um[1] / dbu_um))
    px, py = int(round(pitch_um[0] / dbu_um)), int(round(pitch_um[1] / dbu_um))
    tol_dbu = int(round(tol_um / dbu_um))

    parent = cells[parent_cell]
    unit = cells[unit_cell]
    refs = [r for r in parent["refs"] if r["sname"] == unit_cell]
    if not refs:
        raise ValueError(f"Unit cell '{unit_cell}' is not directly instantiated inside '{parent_cell}'")

    occupied: Counter[int] = Counter()
    errors: Counter[str] = Counter()
    samples: List[Dict[str, Any]] = []

    for r in refs:
        ix = 0 if nx == 1 else min(nx - 1, max(0, (r["x"] - ox + px // 2) // max(px, 1)))
        iy = 0 if ny == 1 else min(ny - 1, max(0, (r["y"] - oy + py // 2) // max(py, 1)))
        err_x = r["x"] - (ox + ix * px)
        err_y = r["y"] - (oy + iy * py)
        max_err = max(abs(err_x), abs(err_y))
        probs = []
        if max_err > tol_dbu:
            probs.append("OFF_SITE")
        else:
            slot = iy * nx + ix
            occupied[slot] += 1
            if occupied[slot] > 1:
                probs.append("DUPLICATE_SITE")
        if r["orient"] != expected_orient:
            probs.append("ORIENT_MISMATCH")
        for pr in probs:
            errors[pr] += 1
        if probs and len(samples) < 8:
            samples.append({"col_row": [ix, iy], "delta_um": [round(err_x * dbu_um, 4), round(err_y * dbu_um, 4)], "orient": r["orient"], "issues": probs})

    missing_sites = nx * ny - len(occupied)
    if missing_sites > 0:
        errors["MISSING_SITE"] = missing_sites

    # Check child unit does NOT leak polygons onto parent-reserved bus layers!
    unit_flat = _flatten_cell_polys(cells, unit_cell)
    bus_leaks: Dict[str, int] = {}
    for blyr in parent_reserved_bus_layers:
        cnt = len(unit_flat.get(blyr, []))
        if cnt > 0:
            bus_leaks[blyr] = cnt

    ok = (not errors) and (not bus_leaks)
    return {
        "status": "PASS" if ok else "FAIL",
        "gds_sha256": data["sha256"],
        "parent": parent_cell,
        "unit": unit_cell,
        "expected_count": nx * ny,
        "actual_count": len(refs),
        "occupied_sites": len(occupied),
        "grid_errors": dict(errors),
        "error_samples": samples,
        "child_bus_layer_leaks": bus_leaks,
    }
