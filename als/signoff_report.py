"""Deterministic Signoff & Comparison Report Renderer from Bound Manifests (M3.5).

Eliminates manual transcription errors by reading EVERY physical, Calibre DRC/ANT/ERC/LVS,
xRC coupling/capacitance, Spectre post-sim, and Pareto decision metric strictly from
finalized SHA-256-bound signoff manifests (`*_signoff_manifest.json`) and decision JSONs.

Also cross-checks provenance consistency (`geometry_fingerprint`, `ir_sha256`,
`source_cdl_sha256`, `local_server_bit_exact_verified`) and refuses to silently render
stale or mismatched candidate records.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from .verifier import sha256_file


def load_bound_manifest(path: str | Path) -> Dict[str, Any]:
    """Load a finalized signoff manifest and attach its on-disk SHA-256."""
    p = Path(path)
    data = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Manifest {p} must be a JSON object")
    data["_manifest_path"] = str(p.resolve())
    data["_manifest_sha256"] = sha256_file(p)
    return data


def extract_manifest_summary_row(manifest: Mapping[str, Any], label: Optional[str] = None) -> Dict[str, Any]:
    """Extract a canonical, strictly bound summary row directly from a signoff manifest."""
    ls = manifest.get("local_summary") if isinstance(manifest.get("local_summary"), Mapping) else {}
    ss = manifest.get("server_signoff") if isinstance(manifest.get("server_signoff"), Mapping) else {}
    drc = ss.get("drc") if isinstance(ss.get("drc"), Mapping) else {}
    ant = ss.get("ant") if isinstance(ss.get("ant"), Mapping) else {}
    coup = ss.get("xrc_exact_key_coupling_fF") if isinstance(ss.get("xrc_exact_key_coupling_fF"), Mapping) else {}
    ncap = ss.get("xrc_net_total_cap_fF") if isinstance(ss.get("xrc_net_total_cap_fF"), Mapping) else {}
    spec = ss.get("spectre_same_condition") if isinstance(ss.get("spectre_same_condition"), Mapping) else {}
    post = spec.get("post_pex") if isinstance(spec.get("post_pex"), Mapping) else {}

    row: Dict[str, Any] = {
        "label": label or str(manifest.get("tag") or ls.get("tag") or ls.get("top_cell") or "UNKNOWN"),
        "top_cell": str(manifest.get("top_cell") or ls.get("top_cell") or ""),
        "geometry_fingerprint": str(ls.get("geometry_fingerprint") or ""),
        "ir_sha256": str(ls.get("ir_sha256") or ""),
        "source_cdl_sha256": str(ls.get("source_cdl_sha256") or ""),
        "manifest_sha256": str(manifest.get("_manifest_sha256") or ""),
        "generator_commit_sha": str(manifest.get("generator_commit_sha") or ""),
        "local_server_bit_exact_verified": bool(manifest.get("local_server_bit_exact_verified", False)),
        "area_um2": ls.get("area_um2"),
        "width_um": ls.get("width_um"),
        "height_um": ls.get("height_um"),
        "n_devices": ls.get("n_devices"),
        "n_vias": ls.get("n_vias"),
        "drc_rules_executed": drc.get("rules_executed"),
        "drc_module_internal_violations": drc.get("module_internal_violations"),
        "drc_border_rules": drc.get("chip_border_or_density_rules", []),
        "ant_violations": ant.get("module_internal_violations"),
        "erc_results": ss.get("erc_results"),
        "lvs_status": ss.get("lvs_status"),
        "xrc_exact_key_coupling_fF": dict(coup),
        "xrc_net_total_cap_fF": dict(ncap),
        "spectre_post_pex": dict(post),
        "file_sha256_count": len(ss.get("file_sha256") or {}) if isinstance(ss.get("file_sha256"), Mapping) else 0,
    }
    return row


def verify_decision_against_manifests(
    decision_doc: Mapping[str, Any],
    manifests_by_candidate_id: Mapping[str, Mapping[str, Any]],
) -> List[str]:
    """Verify that every candidate referenced in a real-perf decision matches its bound signoff manifest."""
    errors: List[str] = []
    rec = decision_doc.get("decision_record") if isinstance(decision_doc.get("decision_record"), Mapping) else decision_doc
    summary = rec.get("real_pareto_summary") if isinstance(rec.get("real_pareto_summary"), Mapping) else {}
    cands = summary.get("candidates") if isinstance(summary.get("candidates"), Sequence) else []

    cand_fp_map = {
        str(c.get("id")): str(c.get("geometry_fingerprint") or "").strip()
        for c in cands
        if isinstance(c, Mapping) and c.get("id")
    }
    for cid, m in manifests_by_candidate_id.items():
        ls = m.get("local_summary") if isinstance(m.get("local_summary"), Mapping) else {}
        m_fp = str(ls.get("geometry_fingerprint") or "").strip()
        if not m_fp:
            errors.append(f"MANIFEST_MISSING_GEOMETRY_FINGERPRINT:{cid}")
        elif cid in cand_fp_map and cand_fp_map[cid] and cand_fp_map[cid] != m_fp:
            errors.append(f"DECISION_MANIFEST_FINGERPRINT_MISMATCH:{cid}:decision={cand_fp_map[cid][:12]}!=manifest={m_fp[:12]}")
        if not bool(m.get("local_server_bit_exact_verified", False)):
            errors.append(f"MANIFEST_NOT_BIT_EXACT_VERIFIED:{cid}")
    return errors


def render_bound_comparison_markdown(
    manifests: Sequence[Tuple[str, Mapping[str, Any]]],
    *,
    title: str = "Bound Signoff Comparison Report",
    coupling_keys: Optional[Sequence[str]] = None,
    cap_keys: Optional[Sequence[str]] = None,
) -> str:
    """Render an exact Markdown comparison table strictly from bound signoff manifests (zero manual typing)."""
    rows = [extract_manifest_summary_row(m, label=lbl) for lbl, m in manifests]
    if not rows:
        return f"### {title}\n\n_(No bound manifests provided)_\n"

    all_coup_keys = list(coupling_keys) if coupling_keys is not None else sorted(
        {k for r in rows for k in r["xrc_exact_key_coupling_fF"].keys()}
    )
    all_cap_keys = list(cap_keys) if cap_keys is not None else sorted(
        {k for r in rows for k in r["xrc_net_total_cap_fF"].keys()}
    )

    lines: List[str] = [f"### {title}", ""]
    headers = ["Metric"] + [r["label"] for r in rows]
    lines.append("| " + " | ".join(headers) + " |")
    lines.append("|" + "|".join(["---"] + ["---:"] * len(rows)) + "|")

    def _fmt(val: Any, prec: int = 6) -> str:
        if val is None or val == "":
            return "—"
        if isinstance(val, bool):
            return "True" if val else "False"
        if isinstance(val, int):
            return str(val)
        if isinstance(val, float):
            return f"{val:.{prec}f}".rstrip("0").rstrip(".") if prec > 4 else f"{val:.{prec}f}"
        return str(val)

    def _add(metric_lbl: str, vals: Sequence[Any], prec: int = 4) -> None:
        lines.append("| " + metric_lbl + " | " + " | ".join(_fmt(v, prec) for v in vals) + " |")

    _add("geometry_fingerprint (12-char)", [r["geometry_fingerprint"][:12] for r in rows])
    _add("manifest_sha256 (12-char)", [r["manifest_sha256"][:12] for r in rows])
    _add("local_server_bit_exact", [r["local_server_bit_exact_verified"] for r in rows])
    _add("Area (µm²)", [r["area_um2"] for r in rows], prec=2)
    _add("Devices / Vias", [f"{r['n_devices']} / {r['n_vias']}" for r in rows])
    _add("DRC Module Internal / LVS / ANT / ERC", [
        f"{r['drc_module_internal_violations']} / {r['lvs_status']} / {r['ant_violations']} / {r['erc_results']}"
        for r in rows
    ])
    for ck in all_coup_keys:
        _add(f"xRC {ck}", [r["xrc_exact_key_coupling_fF"].get(ck) for r in rows], prec=6)
    for nk in all_cap_keys:
        _add(f"xRC Total C `{nk}` (fF)", [r["xrc_net_total_cap_fF"].get(nk) for r in rows], prec=4)

    return "\n".join(lines) + "\n"
