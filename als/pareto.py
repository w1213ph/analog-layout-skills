"""Multi-Objective Pareto Frontier & Real-Performance Decision Engine (M3).

Zero proxy-metric hijacking, zero duplicate-geometry inflation:
  1. Deduplicates candidates strictly by physical `geometry_fingerprint` before
     Pareto sorting (never counts duplicate floorplans/iterations twice).
  2. Performs exact non-dominated sorting (`pareto_rank = 1, 2, ...`) across
     real physical & electrical objectives (`area`, `crit_wire_c_fF`,
     `max_diff_rc_mismatch_pct`, `final_wire_c_fF`, `worst_ir_mV`,
     `worst_em_ratio`, `final_total_wire_length_um`).
  3. Guarantees that a strictly Pareto-dominated candidate (e.g., worse in area,
     wire length, wire C, vias, AND EM than another feasible candidate) can NEVER
     win due to soft visual penalties like `device_only_void_pct`.
  4. Provides `select_candidate_with_real_performance(...)` for selecting among
     Pareto candidates using real Calibre PEX + Spectre post-sim metrics, with:
       - L0/L1 hard spec filtering,
       - identical-verification-standard historical baseline protection, and
       - automatic regression rollback (`KEEP_BASELINE_ROLLBACK`) even when a
         regressing candidate has a higher proxy `quality_score`.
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
            # Stable deterministic order on rank-1 frontier (crowding distance desc, then id)
            cur_front.sort(key=lambda r: (-r["crowding_distance"], r["id"]))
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


def select_candidate_with_real_performance(
    candidates: Sequence[Mapping[str, Any]],
    real_perf_by_id: Mapping[str, Mapping[str, Any]],
    *,
    hard_specs: Optional[Mapping[str, Mapping[str, float]]] = None,
    real_objectives: Sequence[Tuple[str, str, float]] = (),
    baseline: Optional[Mapping[str, Any]] = None,
    verification_standard: str = "",
    regression_guards: Optional[Mapping[str, Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """Select the winning layout candidate from physically distinct candidates using REAL PEX/post-sim data.

    Strict anti-false-pass guarantees:
      1. Physical-fingerprint deduplication before decision.
      2. Strict boolean `drc_clean is True` and `lvs_clean is True` required (missing, None, 0, 1, or str rejected!).
      3. When `verification_standard` is specified, BOTH candidates and baseline MUST provide an exact
         matching non-empty `verification_standard` string (omitting or empty string rejected!).
      4. Every explicitly declared `regression_guards` metric MUST have valid finite numeric data in BOTH
         candidate and baseline (missing, None, NaN, Inf, bool, or non-numeric NEVER skips protection!).
      5. Same-verification-standard historical baseline protection (`KEEP_BASELINE_ROLLBACK` /
         `KEEP_BASELINE_NO_FEASIBLE_CANDIDATE`), while an incomplete baseline is NEVER eligible for rollback.
      6. Explicit `decision="BLOCKED"` whenever candidates and baseline both lack sufficient valid evidence
         (or a same-standard baseline lacks valid guard evidence for explicitly declared `regression_guards`).
    """
    specs = hard_specs or {}
    guards = regression_guards or {}
    req_std = verification_standard.strip() if isinstance(verification_standard, str) else ""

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

    # 2. Evaluate real PEX/post-sim evidence & hard specs on every unique candidate
    passing: List[Dict[str, Any]] = []
    all_evals: Dict[str, Dict[str, Any]] = {}
    for idx, c in enumerate(unique_cands):
        cid = str(c.get("id") or c.get("name") or f"cand_{idx}")
        perf = real_perf_by_id.get(cid)
        if not isinstance(perf, Mapping):
            errs = ["MISSING_REAL_PEX_POSTSIM_DATA"]
            rejected[cid] = errs
            candidate_evidence_blocked[cid] = errs
            continue

        ev_errs: List[str] = []
        std_err = _check_verification_standard(perf, req_std)
        if std_err:
            ev_errs.append(std_err)
        spec_ev_errs, spec_fails = _check_hard_specs(perf, specs)
        ev_errs.extend(spec_ev_errs)
        guard_ev_errs = _check_guard_evidence(perf, guards)
        ev_errs.extend(guard_ev_errs)
        for obj_k, _obj_dir, _obj_tol in real_objectives:
            if _finite_number(perf.get(obj_k)) is None:
                ev_errs.append(f"MISSING_OR_INVALID_OBJECTIVE_METRIC:{obj_k}")

        all_fails = ev_errs + spec_fails
        finite_nums = {
            k: fv
            for k, v in perf.items()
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
            if b_ev_errs or b_guard_errs:
                baseline_evidence_insufficient = True
                if b_guard_errs and not b_ev_errs and not b_spec_fails:
                    baseline_guard_evidence_blocked = True
                baseline_ineligible_reason = "BASELINE_INSUFFICIENT_EVIDENCE:" + ",".join(b_ev_errs + b_guard_errs)
            elif b_spec_fails:
                baseline_ineligible_reason = "BASELINE_FAILED_CURRENT_HARD_SPECS:" + ",".join(b_spec_fails)
            else:
                baseline_eligible = True

    # 4. Handle zero passing candidates (either keep eligible baseline, BLOCKED on missing evidence, or NO_FEASIBLE)
    if not passing:
        if baseline_eligible:
            return {
                "decision": "KEEP_BASELINE_NO_FEASIBLE_CANDIDATE",
                "selected_id": baseline_id,
                "baseline_eligible": True,
                "baseline_ineligible_reason": "",
                "real_pareto_frontier_ids": [],
                "proxy_score_overridden": False,
                "rejected_reasons": rejected,
                "baseline_comparison": {"status": "kept_baseline_all_new_candidates_failed_specs_or_evidence"},
            }
        # If no candidate passed AND evidence was insufficient (no valid baseline to fall back to) -> BLOCKED!
        any_cand_ev_blocked = bool(candidate_evidence_blocked) or (len(unique_cands) == 0)
        if any_cand_ev_blocked or baseline_evidence_insufficient:
            return {
                "decision": "BLOCKED",
                "selected_id": None,
                "baseline_eligible": False,
                "baseline_ineligible_reason": baseline_ineligible_reason,
                "real_pareto_frontier_ids": [],
                "proxy_score_overridden": False,
                "rejected_reasons": rejected,
                "baseline_comparison": {
                    "status": "blocked_insufficient_evidence",
                    "candidate_evidence_errors": candidate_evidence_blocked,
                },
            }
        return {
            "decision": "NO_FEASIBLE_CANDIDATE",
            "selected_id": None,
            "baseline_eligible": False,
            "baseline_ineligible_reason": baseline_ineligible_reason,
            "real_pareto_frontier_ids": [],
            "proxy_score_overridden": False,
            "rejected_reasons": rejected,
            "baseline_comparison": {},
        }

    # 4b. If a same-standard baseline passed DRC/LVS/hard_specs yet is missing explicitly guarded metrics,
    #     NEVER silently skip regression protection -> return BLOCKED!
    if baseline_guard_evidence_blocked:
        return {
            "decision": "BLOCKED",
            "selected_id": None,
            "baseline_eligible": False,
            "baseline_ineligible_reason": baseline_ineligible_reason,
            "real_pareto_frontier_ids": [],
            "proxy_score_overridden": False,
            "rejected_reasons": rejected,
            "baseline_comparison": {
                "status": "blocked_baseline_missing_regression_guard_evidence",
                "reason": baseline_ineligible_reason,
            },
        }

    # 5. Compute real-performance Pareto frontier across all spec-passing candidates
    eff_objs = list(real_objectives)
    if not eff_objs:
        for k, d, t in (
            ("vos_abs_mV", "min", 0.05),
            ("av0_dB", "max", 0.2),
            ("pm_deg", "max", 0.5),
            ("ugbw_MHz", "max", 0.2),
            ("cmfb_pm_deg", "max", 0.5),
            ("t_clk_to_q_ps", "min", 1.0),
            ("area_um2", "min", 1.0),
        ):
            if any(k in p for p in passing):
                eff_objs.append((k, d, t))
    if not eff_objs:
        eff_objs = [("proxy_quality_score", "max", 0.1)]

    pf = compute_pareto_frontier(passing, objectives=eff_objs)
    front_set = set(pf["pareto_frontier_ids"])
    front_entries = [p for p in passing if p["id"] in front_set]

    # Normalized multi-objective score on the REAL Pareto front (never uses proxy quality_score!)
    def _real_norm_rank(entry: Mapping[str, Any]) -> Tuple[float, str]:
        acc = 0.0
        cnt = 0
        for k, d, _t in eff_objs:
            vals = [float(e[k]) for e in front_entries if k in e]
            if not vals or k not in entry:
                continue
            lo, hi = min(vals), max(vals)
            span = hi - lo
            if span <= 1e-12:
                continue
            v = float(entry[k])
            norm = (v - lo) / span if d == "min" else (hi - v) / span
            acc += norm
            cnt += 1
        return (acc / max(cnt, 1), str(entry["id"]))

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

    highest_proxy_id = max(passing, key=lambda e: (e["proxy_quality_score"], e["id"]))["id"]

    if baseline_eligible and not non_regressing:
        return {
            "decision": "KEEP_BASELINE_ROLLBACK",
            "selected_id": baseline_id,
            "baseline_eligible": True,
            "baseline_ineligible_reason": "",
            "real_pareto_frontier_ids": pf["pareto_frontier_ids"],
            "real_pareto_summary": pf,
            "proxy_score_overridden": True,
            "highest_proxy_candidate": highest_proxy_id,
            "rejected_reasons": {**rejected, **{k: ["BASELINE_REGRESSION:" + ";".join(v)] for k, v in regressing_notes.items()}},
            "baseline_comparison": {
                "status": "rolled_back_to_baseline",
                "regressing_frontier_candidates": regressing_notes,
            },
        }

    pool_choose = non_regressing if non_regressing else front_entries
    pool_choose.sort(key=_real_norm_rank)
    winner = pool_choose[0]
    wid = str(winner["id"])

    return {
        "decision": "SELECT_CANDIDATE",
        "selected_id": wid,
        "baseline_eligible": baseline_eligible,
        "baseline_ineligible_reason": baseline_ineligible_reason,
        "real_pareto_frontier_ids": pf["pareto_frontier_ids"],
        "real_pareto_summary": pf,
        "proxy_score_overridden": (wid != highest_proxy_id),
        "highest_proxy_candidate": highest_proxy_id,
        "rejected_reasons": {**rejected, **{k: ["BASELINE_REGRESSION:" + ";".join(v)] for k, v in regressing_notes.items()}},
        "baseline_comparison": {
            "status": "improved_or_parity_vs_baseline" if baseline_eligible else "no_eligible_baseline",
            "regressing_frontier_candidates": regressing_notes,
        },
    }
