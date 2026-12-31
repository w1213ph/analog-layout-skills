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


def _check_hard_specs(
    perf: Mapping[str, Any],
    hard_specs: Mapping[str, Mapping[str, float]],
) -> List[str]:
    """Check real PEX/post-sim metrics against L0/L1 hard specification bounds."""
    failures: List[str] = []
    if perf.get("drc_clean") is False:
        failures.append("L0_DRC_FAIL")
    if perf.get("lvs_clean") is False:
        failures.append("L0_LVS_FAIL")
    for metric, bounds in hard_specs.items():
        val = perf.get(metric)
        if val is None or isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            failures.append(f"MISSING_SPEC_METRIC:{metric}")
            continue
        fv = float(val)
        if "min" in bounds and fv < float(bounds["min"]) - 1e-9:
            failures.append(f"SPEC_MIN_FAIL:{metric}={fv:.4g}<{float(bounds['min']):.4g}")
        if "max" in bounds and fv > float(bounds["max"]) + 1e-9:
            failures.append(f"SPEC_MAX_FAIL:{metric}={fv:.4g}>{float(bounds['max']):.4g}")
        if "abs_max" in bounds and abs(fv) > float(bounds["abs_max"]) + 1e-9:
            failures.append(f"SPEC_ABS_MAX_FAIL:|{metric}|={abs(fv):.4g}>{float(bounds['abs_max']):.4g}")
    return failures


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

    Enforces:
      1. Physical-fingerprint deduplication before decision.
      2. L0/L1 hard spec filtering (`drc_clean`, `lvs_clean`, real post-sim specs).
      3. Multi-objective Pareto non-dominated screening over `real_objectives`.
      4. Same-verification-standard historical baseline protection:
         - If `baseline` exists, carries matching `verification_standard`, and passes all `hard_specs`,
           any candidate that regresses any metric in `regression_guards` beyond `max_regression`
           is rejected -> returns `decision="KEEP_BASELINE_ROLLBACK"` even if the candidate has
           a higher proxy `quality_score`!
         - If `baseline` fails the current `verification_standard` or `hard_specs` (e.g., an outdated
           baseline that skipped a newly enforced check), baseline protection is explicitly revoked
           (`baseline_eligible=False`) and re-verification is required!
    """
    specs = hard_specs or {}
    guards = regression_guards or {}

    # 1. Deduplicate candidates by geometry_fingerprint
    seen_fp: Dict[str, str] = {}
    unique_cands: List[Mapping[str, Any]] = []
    rejected: Dict[str, List[str]] = {}
    for idx, c in enumerate(candidates):
        cid = str(c.get("id") or c.get("name") or f"cand_{idx}")
        fp = str(c.get("geometry_fingerprint") or "").strip()
        if fp and fp in seen_fp:
            rejected[cid] = [f"DUPLICATE_GEOMETRY_OF:{seen_fp[fp]}"]
            continue
        if fp:
            seen_fp[fp] = cid
        unique_cands.append(c)

    # 2. Evaluate real PEX/post-sim specs on every unique candidate
    passing: List[Dict[str, Any]] = []
    all_evals: Dict[str, Dict[str, Any]] = {}
    for idx, c in enumerate(unique_cands):
        cid = str(c.get("id") or c.get("name") or f"cand_{idx}")
        perf = real_perf_by_id.get(cid)
        if not isinstance(perf, Mapping):
            rejected[cid] = ["MISSING_REAL_PEX_POSTSIM_DATA"]
            continue
        c_std = str(perf.get("verification_standard") or "")
        if verification_standard and c_std and c_std != verification_standard:
            rejected[cid] = [f"VERIFICATION_STANDARD_MISMATCH:{c_std}!={verification_standard}"]
            continue
        spec_fails = _check_hard_specs(perf, specs)
        entry = {
            "id": cid,
            "feasible": len(spec_fails) == 0,
            "geometry_fingerprint": str(c.get("geometry_fingerprint") or ""),
            "proxy_quality_score": float(c.get("quality_score") or 0.0),
            "spec_failures": spec_fails,
            **{k: v for k, v in perf.items() if isinstance(v, (int, float)) and not isinstance(v, bool)},
        }
        all_evals[cid] = entry
        if spec_fails:
            rejected[cid] = spec_fails
        else:
            passing.append(entry)

    # 3. Validate historical baseline eligibility under the EXACT SAME verification standard & hard specs
    baseline_id = str(baseline.get("id") or "HISTORICAL_BASELINE") if isinstance(baseline, Mapping) else ""
    baseline_eligible = False
    baseline_ineligible_reason = ""
    if isinstance(baseline, Mapping):
        b_std = str(baseline.get("verification_standard") or "")
        if verification_standard and b_std != verification_standard:
            baseline_ineligible_reason = (
                f"BASELINE_STANDARD_MISMATCH: baseline='{b_std}' != current='{verification_standard}' "
                "(re-verification under current standard required before baseline protection applies)"
            )
        else:
            b_fails = _check_hard_specs(baseline, specs)
            if b_fails:
                baseline_ineligible_reason = "BASELINE_FAILED_CURRENT_HARD_SPECS:" + ",".join(b_fails)
            else:
                baseline_eligible = True

    # 4. If no candidate passed real hard specs, fall back to eligible baseline or report NO_FEASIBLE_CANDIDATE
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
                "baseline_comparison": {"status": "kept_baseline_all_new_candidates_failed_specs"},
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

    # 5. Compute real-performance Pareto frontier across all spec-passing candidates
    eff_objs = list(real_objectives)
    if not eff_objs:
        # Infer sensible electrical objective directions from available keys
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

    # 6. Check regression guards against eligible historical baseline
    def _baseline_regressions(entry: Mapping[str, Any]) -> List[str]:
        if not baseline_eligible or not isinstance(baseline, Mapping):
            return []
        regs: List[str] = []
        for metric, gcfg in guards.items():
            if metric not in baseline or metric not in entry:
                continue
            b_val = float(baseline[metric])
            c_val = float(entry[metric])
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
