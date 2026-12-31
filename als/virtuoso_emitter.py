"""PDK-agnostic Cadence Virtuoso SKILL emitter supporting BOTH native Foundry PCell mode and flat geometry mode."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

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


def _device_to_pcell_meta(dev: DeviceInstance, pdk: PDKProfile) -> Tuple[str, str, str, str]:
    """Return `(skill_inst_call, pdk_lib, pdk_cell, plist_expr)` using EXACT PDK model lookup (zero silent downgrade!)."""
    base_kind = dev.kind.replace("dummy_", "")
    if base_kind == "res":
        base_kind = "resistor"
    _validate_pcell_params(dev, base_kind)
    req_model = str(dev.params.get("model") or "").strip()
    _, dspec = pdk.resolve_device_pcell_spec(base_kind, model=req_model)
    pdk_lib = str(dspec.get("virtuoso_lib", "TARGET_PDK_LIB"))
    pdk_cell = str(dspec.get("virtuoso_cell", base_kind))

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
        val = dev.params.get(ir_key)
        if ir_key == "seg_l_um" and val is None:
            val = dev.params.get("l_um")
        if val is not None:
            cdf_name, ptype = spec[0], spec[1]
            param_triples.append(_format_pcell_param(cdf_name, val, ptype))
    for extra_k, extra_spec in dspec.get("extra_pcell_params", {}).items():
        val_ex = extra_spec["value"]
        if extra_k == "connectGates":
            if bool(dev.params.get("double_sided_gate", False)):
                val_ex = "Both"
            elif str(dev.params.get("gate_side", "")).lower() == "bottom":
                val_ex = "Bottom"
        param_triples.append(_format_pcell_param(extra_k, val_ex, extra_spec.get("type", "string")))

    plist_expr = f"list({' '.join(param_triples)})" if param_triples else "nil"
    align_mode = str(dspec.get("pcell_align_mode", "origin"))
    orig_xy = dev.params.get("pcell_origin_xy")
    if align_mode == "gate0_origin" and isinstance(orig_xy, (list, tuple)) and len(orig_xy) == 2:
        call_str = (
            f'als_pcell_inst(cv "{dev.name}" "{pdk_lib}" "{pdk_cell}" '
            f'{float(orig_xy[0]):.4f} {float(orig_xy[1]):.4f} "{dev.orientation}" {plist_expr})'
        )
    elif align_mode != "origin":
        call_str = (
            f'als_pcell_inst_aligned(cv "{dev.name}" "{pdk_lib}" "{pdk_cell}" '
            f'{dev.x0:.4f} {dev.y0:.4f} {dev.x1:.4f} {dev.y1:.4f} "{dev.orientation}" {plist_expr} "{align_mode}" {float(pdk.mfg_grid_um):.4f})'
        )
    else:
        call_str = (
            f'als_pcell_inst(cv "{dev.name}" "{pdk_lib}" "{pdk_cell}" '
            f'{dev.x0:.4f} {dev.y0:.4f} "{dev.orientation}" {plist_expr})'
        )
    return call_str, pdk_lib, pdk_cell, plist_expr


def _device_to_pcell_call(dev: DeviceInstance, pdk: PDKProfile) -> str:
    call_str, _, _, _ = _device_to_pcell_meta(dev, pdk)
    return f"    {call_str}"


def emit_virtuoso_skill(
    cell: LayoutCell,
    pdk: PDKProfile,
    out_path: str | Path,
    lib_name: str = "ALS_DEMO_LIB",
    helper_load_path: str = "backends/virtuoso/analog_lay_lib.il",
    mode: str = "flat",  # "flat" | "pcell"
    view_name: Optional[str] = None,
    allow_overwrite_baseline: bool = False,
    strict_vias: bool = True,
) -> Path:
    """Emit a Cadence Virtuoso SKILL builder script for the LayoutCell.

    mode="flat":
        Draws all geometry rectangles directly (ideal for open-source verification & geometry inspection).
    mode="pcell":
        Instantiates native Foundry PDK PCells (via dbCreateParamInstByMasterName) with exact model lookup,
        emits SKILL geometry for shared wells (`role="well"`), metal interconnects, shields, guard-ring straps,
        native vias, pins, and prBoundary, and verifies live OA master/CDF/transformed-pin/terminal landing.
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
        ptxt = spec.get("pin_text_layer")
        if ptxt:
            lines.append(f'als_reg_pin_text_layer("{lyr}" "{ptxt}" "drawing")')
    for vname, vspec in pdk.vias.items():
        vdef = vspec.get("virtuoso_via_def", vname)
        lines.append(
            f'als_reg_via("{vname}" "{vdef}" {float(vspec["cut_size_um"]):.4f} {float(vspec["cut_spacing_um"]):.4f})'
        )
    lines.append("")

    lines.append(f"procedure(build_{cell.name}()")
    lines.append("  let((cv inst instTbl)")
    lines.append('    instTbl = makeTable("alsInstTbl" nil)')
    if not view_name or view_name == "auto":
        lines.append(f'    cv = als_open_candidate_cell("{lib_name}" "{cell.name}" "layout_ai_v")')
    else:
        ow_flag = "t" if allow_overwrite_baseline else "nil"
        lines.append(f'    cv = als_open_cell("{lib_name}" "{cell.name}" "{view_name}" {ow_flag})')
    lines.append("")

    if mode == "pcell":
        lines.append("    ;; 1. Native Foundry PDK PCell device instances + deep OA master/CDF/bbox/pin-shape readback verification")
        for dev in cell.devices:
            pcall, pdk_lib, pdk_cell, plist_expr = _device_to_pcell_meta(dev, pdk)
            base_kind = dev.kind.replace("dummy_", "")
            if base_kind == "res":
                base_kind = "resistor"
            _, dspec_r = pdk.resolve_device_pcell_spec(base_kind, model=str(dev.params.get("model") or "").strip())
            exp_w = max(0.01, (dev.x1 - dev.x0) + float(dspec_r.get("pcell_bbox_extra_w_um", 0.0)))
            if base_kind in ("nmos", "pmos"):
                imp_e = float(dspec_r.get("imp_enc_um", 0.0))
                if int(dev.params.get("left_abut", 0)) == 3:
                    exp_w += imp_e
                if int(dev.params.get("right_abut", 0)) == 3:
                    exp_w += imp_e
            exp_h = max(0.01, (dev.y1 - dev.y0) + float(dspec_r.get("pcell_bbox_extra_h_um", 0.0)))
            term_names = [t for t in ("S", "D", "G", "TOP", "BOT", "PLUS", "MINUS", "E", "B", "C") if t in dev.terminals]
            tlist_expr = ("list(" + " ".join(f'"{t}"' for t in term_names) + ")") if term_names else "nil"
            lines.append(f"    inst = {pcall}")
            lines.append(f'    instTbl["{dev.name}"] = inst')
            lines.append(
                f'    als_verify_pcell_readback(inst "{dev.name}" {exp_w:.4f} {exp_h:.4f} {tlist_expr} 0.25 0.10 t "{pdk_lib}" "{pdk_cell}" {plist_expr})'
            )
        lines.append("")
        lines.append("    ;; 2. Shared wells (NW/DNW), interconnect, power rails, shields, guard-ring straps & prBoundary")
        for r in cell.rects:
            if r.layer == "PRB":
                lines.append(f"    als_pr_boundary(cv {r.x0:.4f} {r.y0:.4f} {r.x1:.4f} {r.y1:.4f})")
            elif r.role == "well" or (r.layer in ("NW", "DNW") and r.role not in ("device_pad", "mim")) or r.role not in ("device", "device_pad", "device_strap", "mim") or (r.role == "device_pad" and r.layer in ("M1", "M2", "M3", "M4", "M5", "M6")):
                lines.append(
                    f'    als_rect(cv "{r.layer}" {r.x0:.4f} {r.y0:.4f} {r.x1:.4f} {r.y1:.4f} "{r.net}")'
                )
        lines.append("")
        lines.append("    ;; 3. Native PDK redundant multi-cut via arrays (strict: aborts on missing ViaDef!)")
        sv_flag = "t" if strict_vias else "nil"
        for va in cell.vias:
            # In native PCell mode, skip ONLY internal PCell contact/MIM-top-via models (role=='device' on LICON/MCON/CONT/V5)
            # — NEVER skip V1/V2/V3 interconnect vias!
            if va.role != "device" or va.via_type not in ("LICON", "MCON", "CONT", "V5", "VIA5"):
                lines.append(
                    f'    als_via_array(cv "{va.via_type}" {va.cx:.4f} {va.cy:.4f} {va.rows} {va.cols} "{va.net}" {sv_flag})'
                )
        lines.append("")
        lines.append("    ;; 3b. Live OA terminal-landing & net-connectivity verification on transformed PCell pin shapes")
        for dev in cell.devices:
            if dev.is_dummy:
                continue
            base_kind = dev.kind.replace("dummy_", "")
            if base_kind == "res":
                base_kind = "resistor"
            _, dspec_l = pdk.resolve_device_pcell_spec(base_kind, model=str(dev.params.get("model") or "").strip())
            pcell_pin_lyrs = dspec_l.get("pcell_pin_layers", {}) if isinstance(dspec_l.get("pcell_pin_layers"), dict) else {}
            tlyrs = dev.params.get("terminal_layers", {}) if isinstance(dev.params.get("terminal_layers"), dict) else {}
            is_mos = base_kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos")
            for tname in dev.terminals:
                if tname == "B" and is_mos:
                    continue
                tnet = dev.nets.get(tname, "")
                if not tnet:
                    continue
                tlyr = str(
                    pcell_pin_lyrs.get(tname)
                    or tlyrs.get(tname)
                    or ("M6" if (base_kind == "mim_cap" and tname == "PLUS") else ("M5" if (base_kind == "mim_cap" and tname == "MINUS") else "M1"))
                )
                lines.append(
                    f'    als_verify_terminal_landing(cv instTbl["{dev.name}"] "{dev.name}" "{tname}" "{tlyr}" "{tnet}" 0.02 t)'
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


def normalize_skill_effective_instructions(code: str) -> str:
    """Normalize a Virtuoso SKILL script to its comment-free, load-path-independent executable instructions.

    Strips `;;` comment lines, blank lines, and the `load("...")` helper path wrapper while preserving
    100% of executable PDK registrations, cell open/save calls, PCell instantiations, shapes, vias,
    pins, labels, and OA readback calls.
    """
    import re
    eff_lines: list[str] = []
    for raw in code.replace("\r\n", "\n").splitlines():
        s = raw.strip()
        if not s or s.startswith(";;"):
            continue
        if re.match(r'^load\(".*"\)$', s):
            continue
        eff_lines.append(s)
    return "\n".join(eff_lines) + "\n"


def extract_loaded_helper_paths(code: str) -> List[str]:
    """Return every helper SKILL path referenced via `load("...")` in order of appearance."""
    import re
    refs: List[str] = []
    for raw in code.replace("\r\n", "\n").splitlines():
        s = raw.strip()
        if not s or s.startswith(";;"):
            continue
        for m in re.finditer(r'\bload\(\s*"([^"]+)"\s*\)', s):
            ref = m.group(1).strip()
            if ref and ref not in refs:
                refs.append(ref)
    return refs


def compute_skill_hashes(code: str) -> dict[str, str]:
    """Return both raw LF-normalized SHA-256 and comment/load-path-normalized effective-instruction SHA-256."""
    import hashlib
    raw_lf = code.replace("\r\n", "\n").encode("utf-8")
    eff_lf = normalize_skill_effective_instructions(code).encode("utf-8")
    return {
        "raw_lf_sha256": hashlib.sha256(raw_lf).hexdigest(),
        "effective_instructions_sha256": hashlib.sha256(eff_lf).hexdigest(),
    }


def compute_skill_bundle_hashes(
    skill_path: str | Path,
    *,
    executed_skill_path: Optional[str | Path] = None,
    helper_skill_paths: Optional[List[str | Path]] = None,
) -> Dict[str, Any]:
    """Cryptographically bind a Virtuoso SKILL script together with EVERY loaded helper SKILL file.

    Prevents blind reliance on load-stripped effective-instruction hashes by explicitly hashing
    the actual file contents of every helper SKILL file (e.g., `analog_lay_lib.il`) alongside the
    uploaded script, executed script, and normalized executable instructions.
    """
    import hashlib

    sp = Path(skill_path)
    raw_code = sp.read_text(encoding="utf-8")
    up_h = compute_skill_hashes(raw_code)
    loaded_refs = extract_loaded_helper_paths(raw_code)

    exec_p = Path(executed_skill_path) if executed_skill_path else sp
    exec_code = exec_p.read_text(encoding="utf-8")
    ex_h = compute_skill_hashes(exec_code)
    for r in extract_loaded_helper_paths(exec_code):
        if r not in loaded_refs:
            loaded_refs.append(r)

    resolved_helpers: List[Dict[str, Any]] = []
    seen_hp: set[str] = set()
    cand_helper_paths: List[Path] = []
    if helper_skill_paths:
        cand_helper_paths.extend(Path(hp) for hp in helper_skill_paths)
    else:
        for ref in loaded_refs:
            rp = Path(ref)
            if rp.is_file():
                cand_helper_paths.append(rp)
            elif (sp.parent / ref).is_file():
                cand_helper_paths.append(sp.parent / ref)
            elif (sp.parent / Path(ref).name).is_file():
                cand_helper_paths.append(sp.parent / Path(ref).name)

    for hp in cand_helper_paths:
        if not hp.is_file():
            raise FileNotFoundError(f"MISSING_HELPER_SKILL_FILE: '{hp}' referenced for signoff bundle hash")
        rkey = str(hp.resolve())
        if rkey in seen_hp:
            continue
        seen_hp.add(rkey)
        h_text = hp.read_text(encoding="utf-8")
        h_raw_lf = h_text.replace("\r\n", "\n").encode("utf-8")
        h_exact = hp.read_bytes()
        resolved_helpers.append({
            "file": hp.name,
            "path": rkey,
            "sha256": hashlib.sha256(h_exact).hexdigest(),
            "raw_lf_sha256": hashlib.sha256(h_raw_lf).hexdigest(),
            "bytes": len(h_exact),
        })

    resolved_helpers.sort(key=lambda item: (item["file"], item["sha256"]))
    bundle_payload = (
        f"eff={ex_h['effective_instructions_sha256']}|"
        + "|".join(f"{h['file']}={h['raw_lf_sha256']}" for h in resolved_helpers)
    )
    combined_sha = hashlib.sha256(bundle_payload.encode("utf-8")).hexdigest()

    return {
        "uploaded_skill_file": sp.name,
        "uploaded_skill_path": str(sp.resolve()),
        "uploaded_skill_sha256": up_h["raw_lf_sha256"],
        "executed_skill_file": exec_p.name,
        "executed_skill_path": str(exec_p.resolve()),
        "executed_skill_sha256": ex_h["raw_lf_sha256"],
        "effective_instructions_sha256": ex_h["effective_instructions_sha256"],
        "effective_instructions_match": (up_h["effective_instructions_sha256"] == ex_h["effective_instructions_sha256"]),
        "loaded_helper_refs": loaded_refs,
        "helper_skills": resolved_helpers,
        "all_loaded_helpers_hashed": (len(resolved_helpers) >= len(loaded_refs)) if loaded_refs else True,
        "combined_bundle_sha256": combined_sha,
    }
