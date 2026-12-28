"""Pure-Python zero-dependency standard binary GDSII (v6.0) exporter and binary validator."""

from __future__ import annotations

import datetime
import math
import struct
from pathlib import Path
from typing import Dict, List, Tuple

from .ir import LayoutCell
from .pdk import PDKProfile


# GDSII record type constants
REC_HEADER   = 0x0002
REC_BGNLIB   = 0x0102
REC_LIBNAME  = 0x0206
REC_UNITS    = 0x0305
REC_ENDLIB   = 0x0400
REC_BGNSTR   = 0x0502
REC_STRNAME  = 0x0606
REC_ENDSTR   = 0x0700
REC_BOUNDARY = 0x0800
REC_TEXT     = 0x0C00
REC_LAYER    = 0x0D02
REC_DATATYPE = 0x0E02
REC_XY       = 0x1003
REC_ENDEL    = 0x1100
REC_TEXTTYPE = 0x1602
REC_STRING   = 0x1906


def _pack_record(rec_type: int, payload: bytes = b"") -> bytes:
    total_len = 4 + len(payload)
    return struct.pack(">HH", total_len, rec_type) + payload


def _pack_string(rec_type: int, text: str) -> bytes:
    raw = text.encode("ascii", errors="replace")
    if len(raw) % 2 == 1:
        raw += b"\x00"
    return _pack_record(rec_type, raw)


def _float_to_gds_real8(val: float) -> bytes:
    """Convert IEEE-754 float to GDSII 8-byte IBM base-16 floating-point format."""
    if val == 0.0:
        return b"\x00" * 8
    sign = 0x80 if val < 0 else 0x00
    val = abs(val)
    exp = 0
    while val >= 1.0:
        val /= 16.0
        exp += 1
    while val < 1.0 / 16.0:
        val *= 16.0
        exp -= 1
    mantissa = int(round(val * (2 ** 56)))
    if mantissa >= (2 ** 56):
        mantissa >>= 4
        exp += 1
    exp_byte = sign | ((exp + 64) & 0x7F)
    b = bytearray(8)
    b[0] = exp_byte
    for i in range(7, 0, -1):
        b[i] = mantissa & 0xFF
        mantissa >>= 8
    return bytes(b)


def _now_gds_timestamp() -> bytes:
    now = datetime.datetime.now(datetime.timezone.utc)
    vals = [now.year, now.month, now.day, now.hour, now.minute, now.second] * 2
    return struct.pack(">12H", *vals)


def _to_dbu(val_um: float, dbu_per_um: float) -> int:
    return int(round(val_um * dbu_per_um))


def _pack_boundary(layer: int, datatype: int, x0: int, y0: int, x1: int, y1: int) -> bytes:
    pts = [x0, y0, x1, y0, x1, y1, x0, y1, x0, y0]
    return (
        _pack_record(REC_BOUNDARY)
        + _pack_record(REC_LAYER, struct.pack(">H", layer))
        + _pack_record(REC_DATATYPE, struct.pack(">H", datatype))
        + _pack_record(REC_XY, struct.pack(">10i", *pts))
        + _pack_record(REC_ENDEL)
    )


def _pack_text(layer: int, texttype: int, x: int, y: int, label: str) -> bytes:
    return (
        _pack_record(REC_TEXT)
        + _pack_record(REC_LAYER, struct.pack(">H", layer))
        + _pack_record(REC_TEXTTYPE, struct.pack(">H", texttype))
        + _pack_record(REC_XY, struct.pack(">2i", x, y))
        + _pack_string(REC_STRING, label)
        + _pack_record(REC_ENDEL)
    )


def write_gds(cell: LayoutCell, pdk: PDKProfile, out_path: str | Path) -> Dict[str, int]:
    """Export a LayoutCell to a standard binary GDSII file readable by KLayout, Magic, and Virtuoso."""
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    dbu_per_um = pdk.gds_unit_m / pdk.gds_dbu_m  # e.g. 1000 DBU / um
    dbu_in_user = pdk.gds_dbu_m / pdk.gds_unit_m  # e.g. 1e-3

    chunks: List[bytes] = []
    chunks.append(_pack_record(REC_HEADER, struct.pack(">H", 600)))
    chunks.append(_pack_record(REC_BGNLIB, _now_gds_timestamp()))
    chunks.append(_pack_string(REC_LIBNAME, f"{cell.name}_LIB"))
    chunks.append(_pack_record(REC_UNITS, _float_to_gds_real8(dbu_in_user) + _float_to_gds_real8(pdk.gds_dbu_m)))
    chunks.append(_pack_record(REC_BGNSTR, _now_gds_timestamp()))
    chunks.append(_pack_string(REC_STRNAME, cell.name))

    n_boundaries = 0
    n_texts = 0

    # 1. All rectangles
    for r in cell.rects:
        lspec = pdk.layer(r.layer)
        gl, gd = int(lspec["gds_layer"]), int(lspec["gds_datatype"])
        x0, y0 = _to_dbu(r.x0, dbu_per_um), _to_dbu(r.y0, dbu_per_um)
        x1, y1 = _to_dbu(r.x1, dbu_per_um), _to_dbu(r.y1, dbu_per_um)
        if x1 > x0 and y1 > y0:
            chunks.append(_pack_boundary(gl, gd, x0, y0, x1, y1))
            n_boundaries += 1

    # 2. All individual via cuts expanded from ViaArrays
    for va in cell.vias:
        vspec = pdk.via(va.via_type)
        gl, gd = int(vspec["gds_layer"]), int(vspec["gds_datatype"])
        cs = float(vspec["cut_size_um"])
        sp = float(vspec["cut_spacing_um"])
        arr_w = va.cols * cs + max(0, va.cols - 1) * sp
        arr_h = va.rows * cs + max(0, va.rows - 1) * sp
        x_start = va.cx - 0.5 * arr_w
        y_start = va.cy - 0.5 * arr_h
        for ir in range(va.rows):
            cy0 = y_start + ir * (cs + sp)
            cy1 = cy0 + cs
            for ic in range(va.cols):
                cx0 = x_start + ic * (cs + sp)
                cx1 = cx0 + cs
                chunks.append(
                    _pack_boundary(
                        gl,
                        gd,
                        _to_dbu(cx0, dbu_per_um),
                        _to_dbu(cy0, dbu_per_um),
                        _to_dbu(cx1, dbu_per_um),
                        _to_dbu(cy1, dbu_per_um),
                    )
                )
                n_boundaries += 1

    # 3. All pins (pin rectangle on pin_datatype + TEXT label)
    for pin in cell.pins:
        lspec = pdk.layer(pin.layer)
        gl = int(lspec["gds_layer"])
        pin_dt = int(lspec.get("pin_datatype", lspec["gds_datatype"]))
        x0, y0 = _to_dbu(pin.x0, dbu_per_um), _to_dbu(pin.y0, dbu_per_um)
        x1, y1 = _to_dbu(pin.x1, dbu_per_um), _to_dbu(pin.y1, dbu_per_um)
        if x1 > x0 and y1 > y0:
            chunks.append(_pack_boundary(gl, pin_dt, x0, y0, x1, y1))
            n_boundaries += 1
        chunks.append(_pack_text(gl, pin_dt, _to_dbu(pin.cx, dbu_per_um), _to_dbu(pin.cy, dbu_per_um), pin.name))
        n_texts += 1

    chunks.append(_pack_record(REC_ENDSTR))
    chunks.append(_pack_record(REC_ENDLIB))

    blob = b"".join(chunks)
    out.write_bytes(blob)
    return {"bytes": len(blob), "boundaries": n_boundaries, "texts": n_texts}


def inspect_gds(path: str | Path) -> Dict[str, object]:
    """Read back a binary GDSII stream and verify structural record integrity."""
    raw = Path(path).read_bytes()
    pos = 0
    rec_count = 0
    boundaries = 0
    texts = 0
    str_names: List[str] = []
    saw_header = False
    saw_endlib = False
    while pos < len(raw):
        if pos + 4 > len(raw):
            raise ValueError(f"Truncated GDS record header at offset {pos}")
        rlen, rtype = struct.unpack(">HH", raw[pos : pos + 4])
        if rlen < 4 or pos + rlen > len(raw):
            raise ValueError(f"Invalid GDS record length {rlen} at offset {pos}")
        payload = raw[pos + 4 : pos + rlen]
        pos += rlen
        rec_count += 1
        if rtype == REC_HEADER:
            saw_header = True
        elif rtype == REC_ENDLIB:
            saw_endlib = True
            # Real EDA GDSII streams (e.g. Cadence strmout) pad with 0x00 to 2048-byte blocks after ENDLIB.
            if any(b != 0 for b in raw[pos:]):
                raise ValueError(f"Non-zero trailing bytes after ENDLIB at offset {pos}")
            break
        elif rtype == REC_BOUNDARY:
            boundaries += 1
        elif rtype == REC_TEXT:
            texts += 1
        elif rtype == REC_STRNAME:
            str_names.append(payload.rstrip(b"\x00").decode("ascii", errors="replace"))
    if not (saw_header and saw_endlib):
        raise ValueError("GDS stream missing HEADER or ENDLIB")
    return {
        "valid": True,
        "bytes": len(raw),
        "records": rec_count,
        "structures": str_names,
        "boundaries": boundaries,
        "texts": texts,
    }
