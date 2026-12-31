"""Multi-Objective Pareto Frontier & Real-Performance Decision Engine (M3 / M3.5).

Zero proxy-metric hijacking, zero duplicate-geometry inflation, zero name-dependent tie-breaking:
  1. Deduplicates candidates strictly by physical `geometry_fingerprint` before
     Pareto sorting (never counts duplicate floorplans/iterations twice).
  2. Performs exact non-dominated sorting (`pareto_rank = 1, 2, ...`) across
     real physical & electrical objectives (`area`, `crit_wire_c_fF`,
     `max_diff_rc_mismatch_pct`, `final_wire_c_fF`, `worst_ir_mV`,
     `worst_em_ratio`, `final_total_wire_length_um`).
  3. Explicitly separates synthesis-stage proxy ranking (`compute_pareto_frontier` /
     `select_candidate_by_proxy`) from real-silicon post-sim selection
     (`select_candidate_with_real_performance`):
       - `select_candidate_with_real_performance` NEVER falls back to proxy scores,
       - strictly enforces candidate `feasible` flag, strict boolean `drc_clean`/`lvs_clean`,
         exact `verification_standard`, finite guard/spec/objective metrics, and
         candidate ↔ signoff-manifest ↔ post-sim provenance binding (`geometry_fingerprint`,
         `ir_sha256`, `source_cdl_sha256`, `signoff_manifest_sha256`, `cell_name`),
       - resolves multi-objective Pareto trade-offs strictly via explicit engineering policy
         (`objective_weights`, `priority_order`, `target_specs`, or `circuit_profile`) —
         NEVER breaks ties by candidate name (`PARETO_TIE_REVIEW_REQUIRED` when unresolved!).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple


# Default synthesis-stage physical + electrical objectives: (key, direction, abs_tol)
# direction: "min" or "max"
DEFAULT_PARETO_OBJECTIVES: Tuple[Tuple[str, str, float], ...] = (
    ("real_area_um2", "min", 0.5),
    ("crit_wire_c_fF", "min", 0.05),
    ("max_diff_rc_mismatch_pct", "min", 0.10),
    ("final_wire_c_fF", "min", 0.05),
    ("worst_ir_mV", "min", 0.02),
    ("worst_em_ratio", "min", 0.005),
    ("final_total_wire_length_um", "min", 0.25),
)

# Known real post-sim metrics auto-discovered when `real_objectives` is omitted
_KNOWN_REAL_OBJECTIVES: Tuple[Tuple[str, str, float], ...] = (
    ("vos_abs_mV", "min", 0.05),
    ("vos_r0_abs_mV", "min", 0.02),
    ("vos_r1k_abs_mV", "min", 0.02),
    ("vos_r5k_abs_mV", "min", 0.02),
    ("av0_dB", "max", 0.2),
    ("pm_deg", "max", 0.5),
    ("ugbw_MHz", "max", 0.2),
    ("cmfb_pm_deg", "max", 0.5),
    ("cmfb_gm_dB", "max", 0.2),
    ("t_clk_to_q_ps", "min", 1.0),
    ("tcq_worst_ps", "min", 1.0),
    ("dtcq_abs_ps", "min", 0.5),
    ("noise_nV_rtHz", "min", 0.2),
    ("power_uW", "min", 1.0),
    ("idd_uA", "min", 0.5),
    ("area_um2", "min", 1.0),
)

# Metadata / proxy fields that MUST NEVER be treated as real post-sim performance metrics
_NON_REAL_PERF_KEYS = frozenset({
    "id", "name", "drc_clean", "lvs_clean", "ant_clean", "erc_clean",
    "verification_standard", "geometry_fingerprint", "ir_sha256",
    "source_cdl_sha256", "signoff_manifest_sha256", "signoff_manifest",
    "cell_name", "quality_score", "proxy_quality_score", "composite_score",
    "feasible", "family", "notes", "metadata", "spec_failures",
})

# Explicit auditable engineering selection profiles (circuit-intent driven, zero name bias!)
CIRCUIT_SELECTION_PROFILES: Dict[str, Dict[str, Any]] = {
    "high_speed_low_rsrc": {
        "description": "Low source-impedance dynamic comparator / high-speed latch (prioritizes R_src=0 offset, worst t_clk_to_q, and delay skew).",
        "objective_weights": {
            "vos_r0_abs_mV": 3.0,
            "tcq_worst_ps": 2.5,
            "dtcq_abs_ps": 2.5,
            "t_clk_to_q_ps": 2.5,
            "vos_r1k_abs_mV": 1.0,
            "vos_r5k_abs_mV": 0.5,
            "area_um2": 0.5,
        },
        "priority_order": ["vos_r0_abs_mV", "tcq_worst_ps", "dtcq_abs_ps", "t_clk_to_q_ps", "vos_r1k_abs_mV", "area_um2"],
    },
    "high_rsrc_precision": {
        "description": "High source-impedance / charge-redistribution comparator (prioritizes R_src=5k/1k kickback offset and compact area).",
        "objective_weights": {
            "vos_r5k_abs_mV": 3.5,
            "vos_r1k_abs_mV": 3.0,
            "vos_r0_abs_mV": 1.5,
            "area_um2": 1.5,
            "tcq_worst_ps": 1.0,
            "dtcq_abs_ps": 1.0,
        },
        "priority_order": ["vos_r5k_abs_mV", "vos_r1k_abs_mV", "area_um2", "vos_r0_abs_mV", "tcq_worst_ps"],
    },
    "precision_ota": {
        "description": "Precision analog OTA / amplifier (prioritizes input offset, phase margin, CMFB stability, gain, and UGBW).",
        "objective_weights": {
            "vos_abs_mV": 3.5,
            "pm_deg": 2.5,
            "cmfb_pm_deg": 2.5,
            "av0_dB": 2.0,
            "ugbw_MHz": 1.5,
            "area_um2": 0.5,
        },
        "priority_order": ["vos_abs_mV", "pm_deg", "cmfb_pm_deg", "av0_dB", "ugbw_MHz", "area_um2"],
    },
    "area_compact": {
        "description": "Area-constrained analog block while meeting all hard electrical specifications.",
        "objective_weights": {
            "area_um2": 3.0,
            "power_uW": 1.5,
            "vos_abs_mV": 1.0,
            "vos_r0_abs_mV": 1.0,
        },
        "priority_order": ["area_um2", "power_uW", "vos_abs_mV", "vos_r0_abs_mV"],
    },
}


def _extract_val(rec: Mapping[str, Any], key: str) -> Optional[float]:
    if key in rec and rec[key] is not None:
        v = rec[key]
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)):
            return float(v)
    objs = rec.get("objectives")
    if isinstance(objs, Mapping) and key in objs and objs[key] is not None:
        v = objs[key]
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)):
            return float(v)
    return None


def _dominates(
    a: Mapping[str, Any],
    b: Mapping[str, Any],
    objectives: Sequence[Tuple[str, str, float]],
) -> bool:
    """Return True iff `a` strictly Pareto-dominates `b` across `objectives`."""
    strictly_better = False
    comparable = 0
    for key, direction, tol in objectives:
        va = _extract_val(a, key)
        vb = _extract_val(b, key)
        if va is None or vb is None:
            continue
        comparable += 1
        if direction == "min":
            if va > vb + tol:
                return False
            if va < vb - tol:
                strictly_better = True
        elif direction == "max":
            if va < vb - tol:
                return False
            if va > vb + tol:
                strictly_better = True
        else:
            raise ValueError(f"Unsupported Pareto objective direction: {direction!r}")
    return comparable > 0 and strictly_better


def _compute_crowding_distances(
    front: Sequence[Mapping[str, Any]],
    objectives: Sequence[Tuple[str, str, float]],
) -> Dict[str, float]:
    """Standard NSGA-II normalized crowding distance for diverse Pareto front ordering."""
    n = len(front)
    dist: Dict[str, float] = {str(r["id"]): 0.0 for r in front}
    if n <= 2:
        for r in front:
            dist[str(r["id"])] = float("inf")
        return dist
    for key, _dir, _tol in objectives:
        vals = [(str(r["id"]), _extract_val(r, key)) for r in front]
        vals_ok = [(cid, v) for cid, v in vals if v is not None]
        if len(vals_ok) < 2:
            continue
        vals_ok.sort(key=lambda kv: kv[1])
        span = vals_ok[-1][1] - vals_ok[0][1]
        if span <= 1e-12:
            continue
        dist[vals_ok[0][0]] = float("inf")
        dist[vals_ok[-1][0]] = float("inf")
        for i in range(1, len(vals_ok) - 1):
            cid = vals_ok[i][0]
            if not math.isinf(dist[cid]):
                dist[cid] += (vals_ok[i + 1][1] - vals_ok[i - 1][1]) / span
    return dist


def compute_pareto_frontier(
    candidates: Sequence[Mapping[str, Any]],
    objectives: Sequence[Tuple[str, str, float]] = DEFAULT_PARETO_OBJECTIVES,
) -> Dict[str, Any]:
    """Compute physical-fingerprint-deduplicated multi-objective Pareto frontier.

    Each candidate dict must provide:
      - `id` (or `name`): unique label
      - `feasible` (bool, default True)
      - `geometry_fingerprint` (str, optional — identical non-empty fingerprints are deduplicated!)
      - numeric fields matching `objectives` (either top-level or inside `objectives` dict)

    Returns a JSON-serializable summary containing:
      - `unique_physical_count`, `duplicate_count`, `feasible_unique_count`
      - `feasible_frontier`: True if frontier consists of feasible candidates
      - `pareto_frontier_ids`: ordered IDs of rank-1 non-dominated unique candidates
      - `candidates`: per-candidate record with `pareto_rank`, `is_pareto_optimal`,
        `dominated_by`, `dominates`, `duplicate_of`, `crowding_distance`, `objectives`
    """
    seen_fp: Dict[str, str] = {}
    unique_recs: List[Dict[str, Any]] = []
    all_records: Dict[str, Dict[str, Any]] = {}
    duplicates: List[Dict[str, str]] = []

    for idx, raw in enumerate(candidates):
        cid = str(raw.get("id") or raw.get("name") or f"cand_{idx}")
        fp = str(raw.get("geometry_fingerprint") or "").strip()
        feas = bool(raw.get("feasible", True))
        obj_vals = {k: _extract_val(raw, k) for k, _, _ in objectives}
        rec: Dict[str, Any] = {
            "id": cid,
            "feasible": feas,
            "geometry_fingerprint": fp,
            "duplicate_of": "",
            "pareto_rank": None,
            "is_pareto_optimal": False,
            "dominated_by": [],
            "dominates": [],
            "crowding_distance": 0.0,
            "objectives": {k: (round(v, 4) if v is not None else None) for k, v in obj_vals.items()},
        }
        # Preserve optional proxy / auxiliary metadata for reporting
        for extra_k in ("family", "quality_score", "composite_score", "total_vias", "final_total_via_cuts"):
            if extra_k in raw:
                rec[extra_k] = raw[extra_k]
        all_records[cid] = rec
        if fp and fp in seen_fp:
            rec["duplicate_of"] = seen_fp[fp]
            duplicates.append({"candidate": cid, "duplicate_of": seen_fp[fp], "fingerprint": fp[:12]})
        else:
            if fp:
                seen_fp[fp] = cid
            unique_recs.append(rec)

    feasible_unique = [r for r in unique_recs if r["feasible"]]
    pool = feasible_unique if feasible_unique else list(unique_recs)
    feasible_frontier = len(feasible_unique) > 0

    for r in unique_recs:
        if feasible_frontier and not r["feasible"]:
            r["dominated_by"] = ["INFEASIBLE"]

    # Non-dominated sorting on `pool`
    n_pool = len(pool)
    dom_by: Dict[str, List[str]] = {r["id"]: [] for r in pool}
    dom_list: Dict[str, List[str]] = {r["id"]: [] for r in pool}
    for i in range(n_pool):
        for j in range(n_pool):
            if i == j:
                continue
            if _dominates(pool[i], pool[j], objectives):
                dom_list[pool[i]["id"]].append(pool[j]["id"])
                dom_by[pool[j]["id"]].append(pool[i]["id"])

    for r in pool:
        r["dominated_by"] = list(dom_by[r["id"]])
        r["dominates"] = list(dom_list[r["id"]])

    remaining = {r["id"]: r for r in pool}
    rank = 1
    front_ids: List[str] = []
    while remaining:
        cur_front = [
            r for r in remaining.values()
            if not any(d_id in remaining for d_id in dom_by[r["id"]])
        ]
        if not cur_front:
            # Safety guard against floating-point cycle
            cur_front = list(remaining.values())
        cd = _compute_crowding_distances(cur_front, objectives)
        for r in cur_front:
            r["pareto_rank"] = rank
            r["is_pareto_optimal"] = (rank == 1)
            cval = cd[r["id"]]
            r["crowding_distance"] = 999.0 if math.isinf(cval) else round(cval, 4)
            del remaining[r["id"]]
        if rank == 1:
            # Name-independent physical ordering on rank-1 frontier:
            # crowding distance desc, then physical geometry_fingerprint, then canonical objective vector,
            # falling back to id ONLY when two distinct records have identical physical/objective tuples.
            def _front_sort_key(r: Mapping[str, Any]) -> Tuple[Any, ...]:
                obj_sig = tuple(
                    (0, float(r["objectives"][k])) if r["objectives"].get(k) is not None else (1, 0.0)
                    for k, _d, _t in objectives
                )
                return (-float(r["crowding_distance"]), str(r.get("geometry_fingerprint") or ""), obj_sig, str(r["id"]))

            cur_front.sort(key=_front_sort_key)
            front_ids = [r["id"] for r in cur_front]
        rank += 1

    # Propagate rank/dominance metadata to duplicate aliases transparently without counting them in frontier!
    for cid, rec in all_records.items():
        if rec["duplicate_of"] and rec["duplicate_of"] in all_records:
            src = all_records[rec["duplicate_of"]]
            rec["pareto_rank"] = src["pareto_rank"]
            rec["is_pareto_optimal"] = False  # Duplicate never double-counted as distinct Pareto member!
            rec["dominated_by"] = [f"DUPLICATE_OF:{rec['duplicate_of']}"]

    return {
        "objectives": [{"name": k, "direction": d, "tol": t} for k, d, t in objectives],
        "total_candidates": len(candidates),
        "unique_physical_count": len(unique_recs),
        "duplicate_count": len(duplicates),
        "duplicates": duplicates,
        "feasible_unique_count": len(feasible_unique),
        "feasible_frontier": feasible_frontier,
        "pareto_frontier_count": len(front_ids),
        "pareto_frontier_ids": front_ids,
        "candidates": [all_records[str(raw.get("id") or raw.get("name") or f"cand_{i}")] for i, raw in enumerate(candidates)],
    }


def select_candidate_by_proxy(
    candidates: Sequence[Mapping[str, Any]],
    objectives: Sequence[Tuple[str, str, float]] = DEFAULT_PARETO_OBJECTIVES,
) -> Dict[str, Any]:
    """Explicit synthesis-stage proxy Pareto screening (NOT real-silicon signoff!).

    Clearly tags output with `selection_mode="SYNTHESIS_PROXY_ONLY"` so synthesis-stage
    geometric/estimated screening can NEVER be confused with real Calibre PEX / Spectre
    post-sim signoff selection (`select_candidate_with_real_performance`).
    """
    pf = compute_pareto_frontier(candidates, objectives=objectives)
    return {
        "selection_mode": "SYNTHESIS_PROXY_ONLY",
        "signoff_grade": False,
        "pareto_frontier": pf,
        "frontier_ids": list(pf["pareto_frontier_ids"]),
    }


def _is_strict_bool_true(val: Any) -> bool:
    """Return True strictly iff `val` is Python boolean True (rejects 1, 0, None, 'true', etc.)."""
    return isinstance(val, bool) and val is True


def _finite_number(val: Any) -> Optional[float]:
    """Return float(val) strictly iff `val` is a finite non-boolean numeric value, else None."""
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    fv = float(val)
    return fv if math.isfinite(fv) else None


def _check_verification_standard(
    perf: Mapping[str, Any],
    required_standard: str,
) -> Optional[str]:
    """When `required_standard` is non-empty, require an exact matching non-empty string standard."""
    req = required_standard.strip() if isinstance(required_standard, str) else ""
    if not req:
        return None
    raw_std = perf.get("verification_standard")
    if not isinstance(raw_std, str) or not raw_std.strip():
        return f"MISSING_VERIFICATION_STANDARD:required={req}"
    if raw_std.strip() != req:
        return f"VERIFICATION_STANDARD_MISMATCH:{raw_std.strip()}!={req}"
    return None


def _extract_provenance_fields(obj: Mapping[str, Any]) -> Tuple[Dict[str, str], List[str]]:
    """Extract canonical binding fields from a candidate or perf record (including nested `signoff_manifest`)."""
    fields: Dict[str, str] = {}
    errs: List[str] = []
    bind_keys = ("geometry_fingerprint", "ir_sha256", "source_cdl_sha256", "signoff_manifest_sha256", "cell_name")
    for k in bind_keys:
        if k in obj:
            raw = obj.get(k)
            if not isinstance(raw, str) or not raw.strip():
                errs.append(f"INVALID_PROVENANCE_FIELD:{k}")
            else:
                fields[k] = raw.strip()

    sm = obj.get("signoff_manifest")
    if "signoff_manifest" in obj:
        if not isinstance(sm, Mapping):
            errs.append("INVALID_PROVENANCE_FIELD:signoff_manifest")
        else:
            ls = sm.get("local_summary") if isinstance(sm.get("local_summary"), Mapping) else {}
            manifest_pairs = [
                ("geometry_fingerprint", sm.get("geometry_fingerprint") if "geometry_fingerprint" in sm else ls.get("geometry_fingerprint")),
                ("ir_sha256", sm.get("ir_sha256") if "ir_sha256" in sm else ls.get("ir_sha256")),
                ("source_cdl_sha256", sm.get("source_cdl_sha256") if "source_cdl_sha256" in sm else ls.get("source_cdl_sha256")),
                ("cell_name", sm.get("top_cell") if "top_cell" in sm else ls.get("top_cell")),
            ]
            for mk, mval in manifest_pairs:
                if mval is None:
                    continue
                if not isinstance(mval, str) or not mval.strip():
                    errs.append(f"INVALID_MANIFEST_PROVENANCE_FIELD:{mk}")
                    continue
                mv = mval.strip()
                if mk in fields and fields[mk] != mv:
                    errs.append(f"INTERNAL_MANIFEST_{mk.upper()}_MISMATCH:{fields[mk][:12]}!={mv[:12]}")
                elif mk not in fields:
                    fields[mk] = mv
    return fields, errs


def _check_provenance_binding(
    cand: Mapping[str, Any],
    perf: Mapping[str, Any],
    *,
    require_provenance_binding: bool = False,
    require_manifest_binding: bool = False,
) -> List[str]:
    """Verify strong provenance binding between candidate geometry, signoff manifest, and post-sim record."""
    cand_p, cand_errs = _extract_provenance_fields(cand)
    perf_p, perf_errs = _extract_provenance_fields(perf)
    errs: List[str] = list(cand_errs) + list(perf_errs)

    for k in ("geometry_fingerprint", "ir_sha256", "source_cdl_sha256", "signoff_manifest_sha256", "cell_name"):
        cv = cand_p.get(k)
        pv = perf_p.get(k)
        if cv and pv and cv != pv:
            errs.append(f"{k.upper()}_MISMATCH:cand={cv[:16]}!=perf={pv[:16]}")

    if require_provenance_binding:
        if not cand_p.get("geometry_fingerprint") or not perf_p.get("geometry_fingerprint"):
            errs.append("MISSING_REQUIRED_GEOMETRY_FINGERPRINT_BINDING")
    if require_manifest_binding:
        for req_k in ("geometry_fingerprint", "ir_sha256", "source_cdl_sha256"):
            if not perf_p.get(req_k):
                errs.append(f"MISSING_REQUIRED_MANIFEST_BINDING:{req_k}")
    return errs


def _check_hard_specs(
    perf: Mapping[str, Any],
    hard_specs: Mapping[str, Mapping[str, float]],
) -> Tuple[List[str], List[str]]:
    """Check real PEX/post-sim metrics against L0/L1 hard specification bounds.

    Returns `(evidence_errors, spec_failures)`:
      - `evidence_errors`: missing/non-boolean `drc_clean`/`lvs_clean` or missing/non-finite spec metrics
      - `spec_failures`: explicit `drc_clean=False`/`lvs_clean=False` or out-of-bound finite spec metrics
    """
    evidence_errors: List[str] = []
    spec_failures: List[str] = []

    drc_val = perf.get("drc_clean")
    if drc_val is False:
        spec_failures.append("L0_DRC_FAIL")
    elif not _is_strict_bool_true(drc_val):
        evidence_errors.append(f"L0_DRC_MISSING_OR_INVALID:{drc_val!r}")

    lvs_val = perf.get("lvs_clean")
    if lvs_val is False:
        spec_failures.append("L0_LVS_FAIL")
    elif not _is_strict_bool_true(lvs_val):
        evidence_errors.append(f"L0_LVS_MISSING_OR_INVALID:{lvs_val!r}")

    for metric, bounds in hard_specs.items():
        fv = _finite_number(perf.get(metric))
        if fv is None:
            evidence_errors.append(f"MISSING_OR_INVALID_SPEC_METRIC:{metric}")
            continue
        if "min" in bounds and fv < float(bounds["min"]) - 1e-9:
            spec_failures.append(f"SPEC_MIN_FAIL:{metric}={fv:.4g}<{float(bounds['min']):.4g}")
        if "max" in bounds and fv > float(bounds["max"]) + 1e-9:
            spec_failures.append(f"SPEC_MAX_FAIL:{metric}={fv:.4g}>{float(bounds['max']):.4g}")
        if "abs_max" in bounds and abs(fv) > float(bounds["abs_max"]) + 1e-9:
            spec_failures.append(f"SPEC_ABS_MAX_FAIL:|{metric}|={abs(fv):.4g}>{float(bounds['abs_max']):.4g}")
    return evidence_errors, spec_failures


def _check_guard_evidence(
    perf: Mapping[str, Any],
    guards: Mapping[str, Dict[str, Any]],
) -> List[str]:
    """Ensure EVERY metric declared in `regression_guards` has a valid finite numeric value."""
    missing: List[str] = []
    for metric in guards:
        if _finite_number(perf.get(metric)) is None:
            missing.append(f"MISSING_OR_INVALID_GUARD_METRIC:{metric}")
    return missing


def _has_any_real_perf_metric(
    perf: Mapping[str, Any],
    real_objectives: Sequence[Tuple[str, str, float]],
    hard_specs: Mapping[str, Mapping[str, float]],
    guards: Mapping[str, Dict[str, Any]],
) -> bool:
    """Return True iff `perf` supplies at least one valid finite real post-sim numeric metric."""
    if real_objectives:
        return all(_finite_number(perf.get(k)) is not None for k, _d, _t in real_objectives)
    allowed_keys = (
        {k for k, _d, _t in _KNOWN_REAL_OBJECTIVES}
        | set(hard_specs.keys())
        | set(guards.keys())
    )
    for k, v in perf.items():
        if k in _NON_REAL_PERF_KEYS:
            continue
        if k in allowed_keys and _finite_number(v) is not None:
            return True
    # Also accept custom numeric real post-sim metrics not in metadata/proxy keys
    for k, v in perf.items():
        if k not in _NON_REAL_PERF_KEYS and _finite_number(v) is not None:
            return True
    return False


def _infer_effective_real_objectives(
    passing: Sequence[Mapping[str, Any]],
    real_objectives: Sequence[Tuple[str, str, float]],
    hard_specs: Mapping[str, Mapping[str, float]],
    guards: Mapping[str, Dict[str, Any]],
) -> List[Tuple[str, str, float]]:
    """Determine real post-sim objectives strictly from real data (NEVER falls back to proxy scores!)."""
    if real_objectives:
        return list(real_objectives)
    eff_objs: List[Tuple[str, str, float]] = []
    seen: set[str] = set()
    for k, d, t in _KNOWN_REAL_OBJECTIVES:
        if any(k in p for p in passing):
            eff_objs.append((k, d, t))
            seen.add(k)
    for k, bounds in hard_specs.items():
        if k in seen or not any(k in p for p in passing):
            continue
        d = "max" if ("min" in bounds and "max" not in bounds and "abs_max" not in bounds) else "min"
        eff_objs.append((k, d, 1e-3))
        seen.add(k)
    for k, gcfg in guards.items():
        if k in seen or not any(k in p for p in passing):
            continue
        gd = str(gcfg.get("direction", "max"))
        d = "max" if gd == "max" else "min"
        eff_objs.append((k, d, 1e-3))
        seen.add(k)
    return eff_objs


def _build_tradeoff_summary(
    front_entries: Sequence[Mapping[str, Any]],
    eff_objs: Sequence[Tuple[str, str, float]],
) -> Dict[str, Any]:
    """Build an auditable per-objective winner & delta summary across tied Pareto-optimal candidates."""
    per_obj: Dict[str, Any] = {}
    win_counts: Dict[str, int] = {str(e["id"]): 0 for e in front_entries}
    wins_by_cand: Dict[str, List[str]] = {str(e["id"]): [] for e in front_entries}

    for k, d, tol in eff_objs:
        vals = [(str(e["id"]), float(e[k])) for e in front_entries if k in e]
        if not vals:
            continue
        best_v = min(v for _, v in vals) if d == "min" else max(v for _, v in vals)
        winners = [cid for cid, v in vals if abs(v - best_v) <= tol + 1e-12]
        if len(winners) == 1:
            win_counts[winners[0]] += 1
            wins_by_cand[winners[0]].append(k)
        per_obj[k] = {
            "direction": d,
            "tol": tol,
            "values": {cid: round(v, 6) for cid, v in vals},
            "best_value": round(best_v, 6),
            "leaders": winners,
        }

    guidance = [
        f"Select '{cid}' if engineering priorities favor: {', '.join(wins) if wins else 'balanced spec margins'}."
        for cid, wins in wins_by_cand.items()
    ]
    return {
        "per_objective": per_obj,
        "strict_win_counts": win_counts,
        "wins_by_candidate": wins_by_cand,
        "selection_guidance": guidance,
    }


def select_candidate_with_real_performance(
    candidates: Sequence[Mapping[str, Any]],
    real_perf_by_id: Mapping[str, Mapping[str, Any]],
    *,
    hard_specs: Optional[Mapping[str, Mapping[str, float]]] = None,
    real_objectives: Sequence[Tuple[str, str, float]] = (),
    baseline: Optional[Mapping[str, Any]] = None,
    verification_standard: str = "",
    regression_guards: Optional[Mapping[str, Dict[str, Any]]] = None,
    objective_weights: Optional[Mapping[str, float]] = None,
    priority_order: Optional[Sequence[str]] = None,
    target_specs: Optional[Mapping[str, Mapping[str, float]]] = None,
    circuit_profile: Optional[str] = None,
    require_provenance_binding: bool = False,
    require_manifest_binding: bool = False,
    tie_tol: float = 1e-6,
) -> Dict[str, Any]:
    """Select the winning layout candidate from physically distinct candidates using REAL PEX/post-sim data.

    Strict anti-false-pass & name-independence guarantees:
      1. Physical-fingerprint deduplication before decision.
      2. Respects candidate `feasible` flag (`feasible=False` or non-bool rejected!).
      3. Strict boolean `drc_clean is True` and `lvs_clean is True` required (missing, None, 0, 1, or str rejected!).
      4. Requires real post-sim numeric performance metrics (NEVER falls back to `proxy_quality_score`!).
      5. Strong candidate ↔ signoff-manifest ↔ post-sim provenance binding: any mismatch on
         `geometry_fingerprint`, `ir_sha256`, `source_cdl_sha256`, `signoff_manifest_sha256`, or `cell_name`
         immediately blocks selection (and `require_provenance_binding`/`require_manifest_binding` mandate presence).
      6. When `verification_standard` is specified, BOTH candidates and baseline MUST provide an exact
         matching non-empty `verification_standard` string.
      7. Every explicitly declared `regression_guards` metric MUST have valid finite numeric data in BOTH
         candidate and baseline.
      8. Name-independent Pareto resolution: uses explicit `objective_weights`, `priority_order`,
         `target_specs`, or `circuit_profile`. If 2+ non-dominated candidates remain tied without an
         engineering tie-breaker, returns `decision="PARETO_TIE_REVIEW_REQUIRED"` (`selected_id=None`)
         with a complete trade-off table — NEVER breaks ties alphabetically by candidate ID!
    """
    specs = hard_specs or {}
    guards = regression_guards or {}
    req_std = verification_standard.strip() if isinstance(verification_standard, str) else ""

    # Resolve explicit engineering selection policy (profile + explicit overrides)
    eff_weights: Dict[str, float] = {}
    eff_priority: List[str] = []
    policy_source = "equal_unweighted"
    if circuit_profile is not None:
        prof_key = str(circuit_profile).strip()
        if prof_key not in CIRCUIT_SELECTION_PROFILES:
            raise ValueError(
                f"Unknown circuit_profile={prof_key!r}. Valid profiles: {sorted(CIRCUIT_SELECTION_PROFILES.keys())}"
            )
        pdef = CIRCUIT_SELECTION_PROFILES[prof_key]
        eff_weights.update({k: float(v) for k, v in pdef.get("objective_weights", {}).items()})
        eff_priority.extend(str(k) for k in pdef.get("priority_order", []))
        policy_source = f"profile:{prof_key}"
    if objective_weights is not None:
        for wk, wv in objective_weights.items():
            fv = _finite_number(wv)
            if fv is None or fv <= 0.0:
                raise ValueError(f"Invalid objective weight for '{wk}': {wv!r} (must be finite > 0)")
            eff_weights[str(wk)] = fv
        policy_source = "explicit_weights" if policy_source == "equal_unweighted" else f"{policy_source}+explicit_weights"
    if priority_order is not None:
        eff_priority = [str(k) for k in priority_order]
        policy_source = "explicit_priority" if policy_source == "equal_unweighted" else f"{policy_source}+explicit_priority"
    if target_specs is not None:
        policy_source = "target_specs" if policy_source == "equal_unweighted" else f"{policy_source}+target_specs"

    # 1. Deduplicate candidates by geometry_fingerprint
    seen_fp: Dict[str, str] = {}
    unique_cands: List[Mapping[str, Any]] = []
    rejected: Dict[str, List[str]] = {}
    candidate_evidence_blocked: Dict[str, List[str]] = {}
    for idx, c in enumerate(candidates):
        cid = str(c.get("id") or c.get("name") or f"cand_{idx}")
        fp = str(c.get("geometry_fingerprint") or "").strip()
        if fp and fp in seen_fp:
            rejected[cid] = [f"DUPLICATE_GEOMETRY_OF:{seen_fp[fp]}"]
            continue
        if fp:
            seen_fp[fp] = cid
        unique_cands.append(c)

    # 2. Evaluate feasibility, provenance binding, real PEX/post-sim evidence & hard specs on every unique candidate
    passing: List[Dict[str, Any]] = []
    all_evals: Dict[str, Dict[str, Any]] = {}
    for idx, c in enumerate(unique_cands):
        cid = str(c.get("id") or c.get("name") or f"cand_{idx}")
        spec_fails: List[str] = []
        ev_errs: List[str] = []

        # 2a. Explicit candidate feasibility gate (NEVER select a candidate marked feasible=False!)
        if "feasible" in c:
            c_feas = c.get("feasible")
            if c_feas is False:
                spec_fails.append("CANDIDATE_MARKED_INFEASIBLE")
            elif not _is_strict_bool_true(c_feas):
                ev_errs.append(f"CANDIDATE_FEASIBILITY_INVALID:{c_feas!r}")

        perf = real_perf_by_id.get(cid)
        if not isinstance(perf, Mapping):
            ev_errs.append("MISSING_REAL_PEX_POSTSIM_DATA")
            all_fails = ev_errs + spec_fails
            rejected[cid] = all_fails
            candidate_evidence_blocked[cid] = list(ev_errs)
            continue

        # 2b. Provenance / fingerprint / manifest binding check (rejects cross-revision / wrong-layout metrics!)
        prov_errs = _check_provenance_binding(
            c,
            perf,
            require_provenance_binding=require_provenance_binding,
            require_manifest_binding=require_manifest_binding,
        )
        ev_errs.extend(prov_errs)

        # 2c. Verification standard + L0 DRC/LVS + L1 specs + regression guards
        std_err = _check_verification_standard(perf, req_std)
        if std_err:
            ev_errs.append(std_err)
        spec_ev_errs, h_spec_fails = _check_hard_specs(perf, specs)
        ev_errs.extend(spec_ev_errs)
        spec_fails.extend(h_spec_fails)
        guard_ev_errs = _check_guard_evidence(perf, guards)
        ev_errs.extend(guard_ev_errs)

        for obj_k, _obj_dir, _obj_tol in real_objectives:
            if _finite_number(perf.get(obj_k)) is None:
                ev_errs.append(f"MISSING_OR_INVALID_OBJECTIVE_METRIC:{obj_k}")

        # 2d. Strict real performance metric requirement (NEVER pass on flags-only + proxy score!)
        if not _has_any_real_perf_metric(perf, real_objectives, specs, guards):
            ev_errs.append("MISSING_REAL_PERFORMANCE_METRICS")

        all_fails = ev_errs + spec_fails
        finite_nums = {
            k: fv
            for k, v in perf.items()
            if k not in _NON_REAL_PERF_KEYS
            for fv in (_finite_number(v),)
            if fv is not None
        }
        entry = {
            "id": cid,
            "feasible": len(all_fails) == 0,
            "geometry_fingerprint": str(c.get("geometry_fingerprint") or ""),
            "proxy_quality_score": float(_finite_number(c.get("quality_score")) or 0.0),
            "spec_failures": all_fails,
            **finite_nums,
        }
        all_evals[cid] = entry
        if all_fails:
            rejected[cid] = all_fails
            if ev_errs:
                candidate_evidence_blocked[cid] = ev_errs
        else:
            passing.append(entry)

    # 3. Validate historical baseline eligibility under the EXACT SAME verification standard, hard specs & guards
    baseline_id = str(baseline.get("id") or "HISTORICAL_BASELINE") if isinstance(baseline, Mapping) else ""
    baseline_eligible = False
    baseline_ineligible_reason = ""
    baseline_evidence_insufficient = False
    baseline_guard_evidence_blocked = False
    if isinstance(baseline, Mapping):
        b_std_err = _check_verification_standard(baseline, req_std)
        if b_std_err:
            raw_b_std = baseline.get("verification_standard")
            if not isinstance(raw_b_std, str) or not raw_b_std.strip():
                baseline_evidence_insufficient = True
                baseline_ineligible_reason = (
                    f"BASELINE_MISSING_VERIFICATION_STANDARD: required='{req_std}' "
                    "(incomplete baseline cannot be trusted for rollback)"
                )
            else:
                baseline_ineligible_reason = (
                    f"BASELINE_STANDARD_MISMATCH: baseline='{raw_b_std.strip()}' != current='{req_std}' "
                    "(re-verification under current standard required before baseline protection applies)"
                )
        else:
            b_ev_errs, b_spec_fails = _check_hard_specs(baseline, specs)
            b_guard_errs = _check_guard_evidence(baseline, guards)
            if not _has_any_real_perf_metric(baseline, real_objectives, specs, guards):
                b_ev_errs.append("BASELINE_MISSING_REAL_PERFORMANCE_METRICS")
            if b_ev_errs or b_guard_errs:
                baseline_evidence_insufficient = True
                if b_guard_errs and not b_ev_errs and not b_spec_fails:
                    baseline_guard_evidence_blocked = True
                baseline_ineligible_reason = "BASELINE_INSUFFICIENT_EVIDENCE:" + ",".join(b_ev_errs + b_guard_errs)
            elif b_spec_fails:
                baseline_ineligible_reason = "BASELINE_FAILED_CURRENT_HARD_SPECS:" + ",".join(b_spec_fails)
            else:
                baseline_eligible = True

    # 4. Handle zero passing candidates (keep eligible baseline, BLOCKED on missing/conflicting evidence, or NO_FEASIBLE)
    if not passing:
        if baseline_eligible:
            return {
                "selection_mode": "REAL_POSTSIM_SIGNOFF",
                "decision": "KEEP_BASELINE_NO_FEASIBLE_CANDIDATE",
                "selected_id": baseline_id,
                "baseline_eligible": True,
                "baseline_ineligible_reason": "",
                "real_pareto_frontier_ids": [],
                "proxy_score_overridden": False,
                "selection_policy_used": policy_source,
                "rejected_reasons": rejected,
                "baseline_comparison": {"status": "kept_baseline_all_new_candidates_failed_specs_or_evidence"},
            }
        any_cand_ev_blocked = bool(candidate_evidence_blocked) or (len(unique_cands) == 0)
        if any_cand_ev_blocked or baseline_evidence_insufficient:
            return {
                "selection_mode": "REAL_POSTSIM_SIGNOFF",
                "decision": "BLOCKED",
                "selected_id": None,
                "baseline_eligible": False,
                "baseline_ineligible_reason": baseline_ineligible_reason,
                "real_pareto_frontier_ids": [],
                "proxy_score_overridden": False,
                "selection_policy_used": policy_source,
                "rejected_reasons": rejected,
                "baseline_comparison": {
                    "status": "blocked_insufficient_or_conflicting_evidence",
                    "candidate_evidence_errors": candidate_evidence_blocked,
                },
            }
        return {
            "selection_mode": "REAL_POSTSIM_SIGNOFF",
            "decision": "NO_FEASIBLE_CANDIDATE",
            "selected_id": None,
            "baseline_eligible": False,
            "baseline_ineligible_reason": baseline_ineligible_reason,
            "real_pareto_frontier_ids": [],
            "proxy_score_overridden": False,
            "selection_policy_used": policy_source,
            "rejected_reasons": rejected,
            "baseline_comparison": {},
        }

    # 4b. Same-standard baseline missing explicitly guarded metrics -> NEVER silently bypass protection -> BLOCKED!
    if baseline_guard_evidence_blocked:
        return {
            "selection_mode": "REAL_POSTSIM_SIGNOFF",
            "decision": "BLOCKED",
            "selected_id": None,
            "baseline_eligible": False,
            "baseline_ineligible_reason": baseline_ineligible_reason,
            "real_pareto_frontier_ids": [],
            "proxy_score_overridden": False,
            "selection_policy_used": policy_source,
            "rejected_reasons": rejected,
            "baseline_comparison": {
                "status": "blocked_baseline_missing_regression_guard_evidence",
                "reason": baseline_ineligible_reason,
            },
        }

    # 5. Compute real-performance Pareto frontier across all spec-passing candidates (NEVER proxy fallback!)
    eff_objs = _infer_effective_real_objectives(passing, real_objectives, specs, guards)
    if not eff_objs:
        return {
            "selection_mode": "REAL_POSTSIM_SIGNOFF",
            "decision": "BLOCKED",
            "selected_id": None,
            "baseline_eligible": baseline_eligible,
            "baseline_ineligible_reason": baseline_ineligible_reason,
            "real_pareto_frontier_ids": [],
            "proxy_score_overridden": False,
            "selection_policy_used": policy_source,
            "rejected_reasons": {**rejected, "__global__": ["NO_REAL_PERFORMANCE_OBJECTIVES_AVAILABLE"]},
            "baseline_comparison": {"status": "blocked_no_real_objectives"},
        }

    pf = compute_pareto_frontier(passing, objectives=eff_objs)
    front_set = set(pf["pareto_frontier_ids"])
    front_entries = [p for p in passing if p["id"] in front_set]

    # 6. Check regression guards against eligible historical baseline (strict finite numeric enforcement!)
    def _baseline_regressions(entry: Mapping[str, Any]) -> List[str]:
        if not baseline_eligible or not isinstance(baseline, Mapping):
            return []
        regs: List[str] = []
        for metric, gcfg in guards.items():
            b_val = _finite_number(baseline.get(metric))
            c_val = _finite_number(entry.get(metric))
            if b_val is None or c_val is None:
                regs.append(f"MISSING_OR_INVALID_GUARD_METRIC:{metric}")
                continue
            direction = str(gcfg.get("direction", "max"))
            max_reg = float(gcfg.get("max_regression", 0.0))
            if direction == "max" and c_val < b_val - max_reg - 1e-9:
                regs.append(f"{metric}:{c_val:.4g}<baseline({b_val:.4g})-{max_reg:.4g}")
            elif direction == "min" and c_val > b_val + max_reg + 1e-9:
                regs.append(f"{metric}:{c_val:.4g}>baseline({b_val:.4g})+{max_reg:.4g}")
            elif direction == "abs_min" and abs(c_val) > abs(b_val) + max_reg + 1e-9:
                regs.append(f"|{metric}|:{abs(c_val):.4g}>|baseline|({abs(b_val):.4g})+{max_reg:.4g}")
        return regs

    non_regressing = []
    regressing_notes: Dict[str, List[str]] = {}
    for fe in front_entries:
        regs = _baseline_regressions(fe)
        if regs:
            regressing_notes[fe["id"]] = regs
        else:
            non_regressing.append(fe)

    highest_proxy_id = max(passing, key=lambda e: (e["proxy_quality_score"], e["geometry_fingerprint"]))["id"]

    if baseline_eligible and not non_regressing:
        return {
            "selection_mode": "REAL_POSTSIM_SIGNOFF",
            "decision": "KEEP_BASELINE_ROLLBACK",
            "selected_id": baseline_id,
            "baseline_eligible": True,
            "baseline_ineligible_reason": "",
            "real_pareto_frontier_ids": pf["pareto_frontier_ids"],
            "real_pareto_summary": pf,
            "proxy_score_overridden": True,
            "highest_proxy_candidate": highest_proxy_id,
            "selection_policy_used": policy_source,
            "rejected_reasons": {**rejected, **{k: ["BASELINE_REGRESSION:" + ";".join(v)] for k, v in regressing_notes.items()}},
            "baseline_comparison": {
                "status": "rolled_back_to_baseline",
                "regressing_frontier_candidates": regressing_notes,
            },
        }

    pool_choose = non_regressing if non_regressing else front_entries
    tradeoff_summary = _build_tradeoff_summary(pool_choose, eff_objs)
    obj_meta = {k: (d, tol) for k, d, tol in eff_objs}

    # 7. Name-independent multi-objective resolution on the non-regressing real Pareto front
    def _weighted_norm_cost(entry: Mapping[str, Any]) -> float:
        acc = 0.0
        w_sum = 0.0
        for k, d, _t in eff_objs:
            vals = [float(e[k]) for e in pool_choose if k in e]
            if not vals or k not in entry:
                continue
            lo, hi = min(vals), max(vals)
            span = hi - lo
            if span <= 1e-12:
                continue
            w = float(eff_weights.get(k, 1.0))
            v = float(entry[k])
            norm = (v - lo) / span if d == "min" else (hi - v) / span
            acc += w * norm
            w_sum += w
        return acc / w_sum if w_sum > 0.0 else 0.0

    cost_by_id = {str(e["id"]): _weighted_norm_cost(e) for e in pool_choose}
    min_cost = min(cost_by_id.values())
    contenders = [e for e in pool_choose if abs(cost_by_id[str(e["id"])] - min_cost) <= tie_tol]

    tie_break_stage = "weighted_normalized_cost"

    # 7a. If tied and explicit `priority_order` was provided, resolve lexicographically along engineering priorities
    if len(contenders) > 1 and eff_priority:
        cur = list(contenders)
        for pk in eff_priority:
            if len(cur) <= 1 or pk not in obj_meta:
                continue
            pdir, ptol = obj_meta[pk]
            vals = [(e, _finite_number(e.get(pk))) for e in cur]
            if any(v is None for _, v in vals):
                continue
            best_v = min(float(v) for _, v in vals) if pdir == "min" else max(float(v) for _, v in vals)
            cur = [e for e, v in vals if abs(float(v) - best_v) <= ptol + 1e-12]
        if len(cur) < len(contenders):
            contenders = cur
            tie_break_stage = f"priority_order:{eff_priority}"

    # 7b. If still tied and explicit `target_specs` was provided, resolve by worst-case normalized spec margin
    if len(contenders) > 1 and target_specs:
        def _worst_target_margin(entry: Mapping[str, Any]) -> float:
            margins: List[float] = []
            for mk, tbounds in target_specs.items():
                fv = _finite_number(entry.get(mk))
                if fv is None:
                    continue
                if "max" in tbounds:
                    lim = float(tbounds["max"])
                    margins.append((lim - fv) / max(abs(lim), 1e-6))
                if "abs_max" in tbounds:
                    lim = float(tbounds["abs_max"])
                    margins.append((lim - abs(fv)) / max(abs(lim), 1e-6))
                if "min" in tbounds:
                    lim = float(tbounds["min"])
                    margins.append((fv - lim) / max(abs(lim), 1e-6))
            return min(margins) if margins else float("-inf")

        m_scores = {str(e["id"]): _worst_target_margin(e) for e in contenders}
        best_m = max(m_scores.values())
        cur = [e for e in contenders if abs(m_scores[str(e["id"])] - best_m) <= tie_tol]
        if len(cur) < len(contenders):
            contenders = cur
            tie_break_stage = "target_spec_margin"

    # 7c. Unresolved multi-objective tie -> NEVER break by candidate name! Surface full trade-off review!
    if len(contenders) > 1:
        # Order tied IDs in the exact same physical order as `pf["pareto_frontier_ids"]` (name-invariant!)
        f_order = {cid: i for i, cid in enumerate(pf["pareto_frontier_ids"])}
        contenders.sort(key=lambda e: f_order.get(str(e["id"]), 999999))
        return {
            "selection_mode": "REAL_POSTSIM_SIGNOFF",
            "decision": "PARETO_TIE_REVIEW_REQUIRED",
            "selected_id": None,
            "tied_candidate_ids": [str(e["id"]) for e in contenders],
            "normalized_costs": {k: round(v, 6) for k, v in cost_by_id.items()},
            "baseline_eligible": baseline_eligible,
            "baseline_ineligible_reason": baseline_ineligible_reason,
            "real_pareto_frontier_ids": pf["pareto_frontier_ids"],
            "real_pareto_summary": pf,
            "tradeoff_summary": tradeoff_summary,
            "selection_policy_used": policy_source,
            "tie_break_stage": "unresolved_tie_requires_engineering_preference",
            "proxy_score_overridden": False,
            "highest_proxy_candidate": highest_proxy_id,
            "rejected_reasons": {**rejected, **{k: ["BASELINE_REGRESSION:" + ";".join(v)] for k, v in regressing_notes.items()}},
            "baseline_comparison": {
                "status": "pareto_tie_all_improved_vs_baseline" if baseline_eligible else "pareto_tie_no_eligible_baseline",
                "regressing_frontier_candidates": regressing_notes,
            },
        }

    winner = contenders[0]
    wid = str(winner["id"])

    return {
        "selection_mode": "REAL_POSTSIM_SIGNOFF",
        "decision": "SELECT_CANDIDATE",
        "selected_id": wid,
        "normalized_costs": {k: round(v, 6) for k, v in cost_by_id.items()},
        "baseline_eligible": baseline_eligible,
        "baseline_ineligible_reason": baseline_ineligible_reason,
        "real_pareto_frontier_ids": pf["pareto_frontier_ids"],
        "real_pareto_summary": pf,
        "tradeoff_summary": tradeoff_summary,
        "selection_policy_used": policy_source,
        "tie_break_stage": tie_break_stage,
        "proxy_score_overridden": (wid != highest_proxy_id),
        "highest_proxy_candidate": highest_proxy_id,
        "rejected_reasons": {**rejected, **{k: ["BASELINE_REGRESSION:" + ";".join(v)] for k, v in regressing_notes.items()}},
        "baseline_comparison": {
            "status": "improved_or_parity_vs_baseline" if baseline_eligible else "no_eligible_baseline",
            "regressing_frontier_candidates": regressing_notes,
        },
    }
