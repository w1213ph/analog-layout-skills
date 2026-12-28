"""PDK-agnostic Cadence Virtuoso SKILL emitter supporting BOTH native Foundry PCell mode and flat geometry mode."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Tuple

from .ir import DeviceInstance, LayoutCell
from .pdk import PDKProfile

_REQUIRED_PCELL_PARAMS: Dict[str, Tuple[str, ...]] = {
    "nmos": ("fw_um", "l_um", "nf"),
    "pmos": ("fw_um", "l_um", "nf"),
    "mim_cap": ("w_um", "l_um"),
    "resistor": ("w_um", "seg_l_um"),
}


def _validate_pcell_params(dev: DeviceInstance, base_kind: str) -> None:
    req = _REQUIRED_PCELL_PARAMS.get(base_kind, ())
    for rk in req:
        val = dev.params.get(rk)
        if rk == "seg_l_um" and val is None:
            val = dev.params.get("l_um")
        if val is None or isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)) or float(val) <= 0.0:
            raise ValueError(
                f"MISSING_REQUIRED_PCELL_PARAM: device '{dev.name}' ({base_kind}) missing or non-positive required parameter '{rk}' (got {val!r}; implicit PDK defaults are forbidden!)"
            )


def check_skill_paren_balance(code: str) -> None:
    """Verify SKILL code has strictly balanced parentheses (prevents Virtuoso -nograph hangs!)."""
    depth = 0
    in_str = False
    escaped = False
    for line_no, line in enumerate(code.splitlines(), start=1):
        for ch in line:
            if not in_str and ch == ";":
                break
            if in_str:
                if escaped:
                    escaped = False
                elif ch == "\\":
                    escaped = True
                elif ch == '"':
                    in_str = False
                continue
            if ch == '"':
                in_str = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth < 0:
                    raise ValueError(f"SKILL syntax error: extra ')' at line {line_no}")
    if in_str:
        raise ValueError("SKILL syntax error: unterminated string literal")
    if depth != 0:
        raise ValueError(f"SKILL syntax error: unbalanced parentheses (remaining depth={depth})")


def _format_pcell_param(cdf_name: str, val: Any, ptype: str) -> str:
    """Format a SKILL dbCreateParamInstByMasterName parameter triple: list(name type value)."""
    if ptype == "um_str":
        return f'list("{cdf_name}" "string" "{float(val):.4g}u")'
    if ptype == "m_float":
        return f'list("{cdf_name}" "float" {float(val) * 1e-6:.9e})'
    if ptype == "float":
        return f'list("{cdf_name}" "float" {float(val):.9g})'
    if ptype == "int":
        return f'list("{cdf_name}" "int" {int(round(float(val)))})'
    if ptype == "int_str":
        return f'list("{cdf_name}" "string" "{int(round(float(val)))}")'
    if ptype == "bool":
        return f'list("{cdf_name}" "boolean" {"t" if val else "nil"})'
    return f'list("{cdf_name}" "string" "{val}")'


def _device_to_pcell_call(dev: DeviceInstance, pdk: PDKProfile) -> str:
    base_kind = dev.kind.replace("dummy_", "")
    if base_kind == "res":
        base_kind = "resistor"
    _validate_pcell_params(dev, base_kind)
    dspec = pdk.devices.get(base_kind, {})
    pdk_lib = dspec.get("virtuoso_lib", "TARGET_PDK_LIB")
    pdk_cell = dspec.get("virtuoso_cell", base_kind)

    # Default parameter map (overridden per-PDK via devices.<kind>.pcell_param_map in local PDK JSON!)
    default_maps: Dict[str, Dict[str, List[str]]] = {
        "nmos": {"fw_um": ["w", "um_str"], "l_um": ["l", "um_str"], "nf": ["fingers", "int_str"]},
        "pmos": {"fw_um": ["w", "um_str"], "l_um": ["l", "um_str"], "nf": ["fingers", "int_str"]},
        "resistor": {"w_um": ["w", "um_str"], "seg_l_um": ["l", "um_str"]},
        "mim_cap": {"w_um": ["w", "um_str"], "l_um": ["l", "um_str"]},
    }
    pmap = dspec.get("pcell_param_map", default_maps.get(base_kind, {}))
    param_triples: List[str] = []
    for ir_key, spec in pmap.items():
        if ir_key in dev.params:
            cdf_name, ptype = spec[0], spec[1]
            param_triples.append(_format_pcell_param(cdf_name, dev.params[ir_key], ptype))
    for extra_k, extra_spec in dspec.get("extra_pcell_params", {}).items():
        param_triples.append(_format_pcell_param(extra_k, extra_spec["value"], extra_spec.get("type", "string")))

    plist_expr = f"list({' '.join(param_triples)})" if param_triples else "nil"
    return (
        f'    als_pcell_inst(cv "{dev.name}" "{pdk_lib}" "{pdk_cell}" '
        f'{dev.x0:.4f} {dev.y0:.4f} "{dev.orientation}" {plist_expr})'
    )


def emit_virtuoso_skill(
    cell: LayoutCell,
    pdk: PDKProfile,
    out_path: str | Path,
    lib_name: str = "ALS_DEMO_LIB",
    helper_load_path: str = "backends/virtuoso/analog_lay_lib.il",
    mode: str = "flat",  # "flat" | "pcell"
    view_name: str = "layout_ai_v001",
    allow_overwrite_baseline: bool = False,
    strict_vias: bool = True,
) -> Path:
    """Emit a Cadence Virtuoso SKILL builder script for the LayoutCell.

    mode="flat":
        Draws all geometry rectangles directly (ideal for open-source verification & geometry inspection).
    mode="pcell":
        Instantiates native Foundry PDK PCells (via dbCreateParamInstByMasterName) for every device,
        and emits SKILL geometry ONLY for metal interconnects, shields, guard-ring straps, native vias,
        pins, and prBoundary (required for commercial foundry tapeouts such as SMIC / TSMC).
    """
    if mode not in ("flat", "pcell"):
        raise ValueError(f"Unsupported Virtuoso emit mode '{mode}' (expected 'flat' or 'pcell')")

    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)

    lines: List[str] = []
    lines.append(f";; Auto-generated by analog-layout-skills (mode={mode}, PDK={pdk.name})")
    lines.append(f";; Cell: {cell.name} | IR SHA-256: {cell.sha256()[:16]}")
    lines.append(f";; Batch execution: virtuoso -nograph -replay <this_file.il>")
    lines.append("")
    lines.append(f'load("{helper_load_path}")')
    lines.append("")

    lines.append("als_reset_pdk()")
    for lyr, spec in pdk.layers.items():
        vname = spec.get("virtuoso_name", lyr)
        lines.append(f'als_reg_layer("{lyr}" "{vname}" "drawing")')
    for vname, vspec in pdk.vias.items():
        vdef = vspec.get("virtuoso_via_def", vname)
        lines.append(
            f'als_reg_via("{vname}" "{vdef}" {float(vspec["cut_size_um"]):.4f} {float(vspec["cut_spacing_um"]):.4f})'
        )
    lines.append("")

    lines.append(f"procedure(build_{cell.name}()")
    lines.append("  let((cv inst)")
    ow_flag = "t" if allow_overwrite_baseline else "nil"
    lines.append(f'    cv = als_open_cell("{lib_name}" "{cell.name}" "{view_name}" {ow_flag})')
    lines.append("")

    if mode == "pcell":
        lines.append("    ;; 1. Native Foundry PDK PCell device instances + deep OA bbox/terminal-shape readback verification")
        for dev in cell.devices:
            pcall = _device_to_pcell_call(dev, pdk).strip()
            exp_w = max(0.01, dev.x1 - dev.x0)
            exp_h = max(0.01, dev.y1 - dev.y0)
            term_names = [t for t in ("S", "D", "G", "TOP", "BOT", "PLUS", "MINUS") if t in dev.terminals]
            tlist_expr = ("list(" + " ".join(f'"{t}"' for t in term_names) + ")") if term_names else "nil"
            lines.append(f"    inst = {pcall}")
            lines.append(
                f'    als_verify_pcell_readback(inst "{dev.name}" {exp_w:.4f} {exp_h:.4f} {tlist_expr} 0.25 0.10 t)'
            )
        lines.append("")
        lines.append("    ;; 2. Interconnect, power rails, shields, guard-ring straps & prBoundary")
        for r in cell.rects:
            if r.layer == "PRB":
                lines.append(f"    als_pr_boundary(cv {r.x0:.4f} {r.y0:.4f} {r.x1:.4f} {r.y1:.4f})")
            elif r.role not in ("device", "device_pad", "mim"):
                lines.append(
                    f'    als_rect(cv "{r.layer}" {r.x0:.4f} {r.y0:.4f} {r.x1:.4f} {r.y1:.4f} "{r.net}")'
                )
        lines.append("")
        lines.append("    ;; 3. Native PDK redundant multi-cut via arrays (strict: aborts on missing ViaDef!)")
        sv_flag = "t" if strict_vias else "nil"
        for va in cell.vias:
            if va.role != "device":
                lines.append(
                    f'    als_via_array(cv "{va.via_type}" {va.cx:.4f} {va.cy:.4f} {va.rows} {va.cols} "{va.net}" {sv_flag})'
                )
    else:
        lines.append("    ;; 1. Flat geometry rectangles")
        for r in cell.rects:
            if r.layer == "PRB":
                lines.append(f"    als_pr_boundary(cv {r.x0:.4f} {r.y0:.4f} {r.x1:.4f} {r.y1:.4f})")
            else:
                lines.append(
                    f'    als_rect(cv "{r.layer}" {r.x0:.4f} {r.y0:.4f} {r.x1:.4f} {r.y1:.4f} "{r.net}")'
                )
        lines.append("")
        lines.append("    ;; 2. Redundant multi-cut via arrays (strict: aborts on missing ViaDef!)")
        sv_flag = "t" if strict_vias else "nil"
        for va in cell.vias:
            lines.append(
                f'    als_via_array(cv "{va.via_type}" {va.cx:.4f} {va.cy:.4f} {va.rows} {va.cols} "{va.net}" {sv_flag})'
            )

    lines.append("")
    lines.append("    ;; 4. Top-level pins & labels")
    for p in cell.pins:
        lines.append(
            f'    als_pin(cv "{p.layer}" "{p.name}" {p.x0:.4f} {p.y0:.4f} {p.x1:.4f} {p.y1:.4f} "{p.direction}")'
        )

    lines.append("")
    lines.append("    dbSave(cv)")
    lines.append("    dbClose(cv)")
    lines.append(f'    printf("[ALS] Built Virtuoso cell %s/%s (mode=%s).\\n" "{lib_name}" "{cell.name}" "{mode}")')
    lines.append("    t")
    lines.append("  )")
    lines.append(")")
    lines.append("")
    lines.append(f"build_{cell.name}()")
    lines.append("")

    code = "\n".join(lines)
    check_skill_paren_balance(code)
    out.write_text(code, encoding="utf-8")
    return out
