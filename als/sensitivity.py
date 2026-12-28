"""Performance-Sensitivity-Driven Parasitic Budget & Pre-vs-Post Simulation Auditor.

Bridges pre-layout simulation sensitivity analysis (S_{i,j} = dM_i / dP_j) directly
to per-net CriticalNetBudget constraints for analog/RF layout generation and
post-layout PEX closure verification.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .ir import CriticalNetBudget


@dataclass
class MetricMarginSpec:
    """Allowable post-layout degradation budget for a circuit performance metric."""
    name: str
    pre_value: float
    max_degradation_abs: Optional[float] = None
    max_degradation_pct: Optional[float] = None
    direction: str = "higher_is_better"  # higher_is_better | lower_is_better | target_exact

    def allowed_delta(self) -> float:
        cands: List[float] = []
        if self.max_degradation_abs is not None:
            cands.append(abs(self.max_degradation_abs))
        if self.max_degradation_pct is not None:
            cands.append(abs(self.pre_value) * abs(self.max_degradation_pct) / 100.0)
        return min(cands) if cands else 0.0


@dataclass
class NetSensitivityRow:
    """Measured small-perturbation sensitivities for a single electrical net."""
    net: str
    role: str = "SIGNAL"  # HIGH_Z | DIFF | POWER | GROUND | BIAS | CLOCK | SIGNAL
    i_rms_mA: float = 0.0
    d_metric_per_fF: Dict[str, float] = field(default_factory=dict)
    d_metric_per_ohm: Dict[str, float] = field(default_factory=dict)
    d_metric_per_fF_coup: Dict[str, float] = field(default_factory=dict)
    aggressor_nets: List[str] = field(default_factory=list)


def pole_shift_percent(r_out_ohm: float, c_base_fF: float, c_parasitic_fF: float) -> Tuple[float, float, float]:
    """First-order dominant/non-dominant pole shift due to added parasitic capacitance.

    Returns (f_pre_MHz, f_post_MHz, delta_pct).
    """
    c_pre = max(c_base_fF, 1e-6) * 1e-15
    c_post = max(c_base_fF + c_parasitic_fF, 1e-6) * 1e-15
    f_pre = 1.0 / (2.0 * math.pi * r_out_ohm * c_pre) / 1e6
    f_post = 1.0 / (2.0 * math.pi * r_out_ohm * c_post) / 1e6
    delta_pct = 100.0 * (f_post - f_pre) / f_pre
    return round(f_pre, 4), round(f_post, 4), round(delta_pct, 2)


def derive_budgets_from_sensitivity(
    margins: List[MetricMarginSpec],
    sensitivities: List[NetSensitivityRow],
    safety_factor: float = 0.50,
    max_ir_drop_mV_power: float = 5.0,
) -> List[CriticalNetBudget]:
    """Convert pre-layout metric sensitivities S_{i,j} into per-net CriticalNetBudget limits.

    Allocates each metric's total allowed degradation across sensitive nets with a conservative
    safety_factor (default 0.50) so cumulative multi-net parasitics do not exhaust post-layout margin.
    """
    margin_map = {m.name: m.allowed_delta() for m in margins}
    budgets: List[CriticalNetBudget] = []

    # Count ALL active sensitivity terms (C_gnd + R_series + C_coup) jointly per metric so
    # cumulative degradation across ALL nets and ALL parasitic types strictly satisfies:
    #   sum_{net, type} |s_{net,type}| * B_{net,type} <= allowed_delta(metric) * safety_factor
    n_total_terms: Dict[str, int] = {}
    for row in sensitivities:
        for dmap in (row.d_metric_per_fF, row.d_metric_per_ohm, row.d_metric_per_fF_coup):
            for mk, sv in dmap.items():
                if abs(sv) > 1e-12:
                    n_total_terms[mk] = n_total_terms.get(mk, 0) + 1

    for row in sensitivities:
        c_limits: List[float] = []
        r_limits: List[float] = []
        cc_limits: List[float] = []

        for mk, sv in row.d_metric_per_fF.items():
            if abs(sv) > 1e-12 and mk in margin_map:
                share = margin_map[mk] * safety_factor / max(1, n_total_terms.get(mk, 1))
                c_limits.append(share / abs(sv))

        for mk, sv in row.d_metric_per_ohm.items():
            if abs(sv) > 1e-12 and mk in margin_map:
                share = margin_map[mk] * safety_factor / max(1, n_total_terms.get(mk, 1))
                r_limits.append(share / abs(sv))

        for mk, sv in row.d_metric_per_fF_coup.items():
            if abs(sv) > 1e-12 and mk in margin_map:
                share = margin_map[mk] * safety_factor / max(1, n_total_terms.get(mk, 1))
                cc_limits.append(share / abs(sv))

        def _floor_budget(v: float) -> float:
            # Never round UP! Conservatively floor to 6 decimals (or preserve exact float for sub-micro values).
            if v >= 1e-4:
                return math.floor(v * 1e6) / 1e6
            return float(v)

        max_c = _floor_budget(min(c_limits)) if c_limits else None
        max_r = _floor_budget(min(r_limits)) if r_limits else None
        max_cc = _floor_budget(min(cc_limits)) if cc_limits else None
        max_ir = max_ir_drop_mV_power if row.role in ("POWER", "GROUND") else None

        warnings: List[str] = []
        if max_c is not None and max_c < 0.05:
            warnings.append(f"BELOW_EXTRACTION_RESOLUTION: max_c_total_fF={max_c:.6g} fF < 0.05 fF")
        if max_cc is not None and max_cc < 0.05:
            warnings.append(f"BELOW_EXTRACTION_RESOLUTION: max_c_coup_fF={max_cc:.6g} fF < 0.05 fF")
        if max_r is not None and max_r < 0.01:
            warnings.append(f"BELOW_EXTRACTION_RESOLUTION: max_r_ohm={max_r:.6g} ohm < 0.01 ohm")

        # Auto-enable bilateral shielding & 0-crossover protection for tight high-Z / ultra-sensitive nodes
        require_shield = (row.role == "HIGH_Z") or (max_c is not None and max_c <= 25.0) or (max_cc is not None and max_cc <= 2.0)
        forbid_cross = list(row.aggressor_nets) if require_shield else []

        budgets.append(
            CriticalNetBudget(
                net=row.net,
                role=row.role,
                max_c_total_fF=max_c,
                max_r_ohm=max_r,
                max_ir_drop_mV=max_ir,
                i_rms_mA=row.i_rms_mA,
                aggressor_nets=list(row.aggressor_nets),
                max_c_coup_fF=max_cc,
                forbid_crossover_nets=forbid_cross,
                require_shielded=require_shield,
                budget_warnings=warnings,
            )
        )
    return budgets


def compare_pre_post_metrics(
    margins: List[MetricMarginSpec],
    post_values: Dict[str, Any],
    sim_metadata: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Audit post-layout PEX simulation metrics against pre-layout baseline and allowable margins.

    Strictly rejects empty metric lists, NaN/Inf/missing measurements, and unconverged/incomplete simulations!
    """
    if not margins:
        return {
            "overall": "INVALID",
            "error": "EMPTY_METRIC_SPEC_LIST",
            "metrics": [],
        }

    sim_errors: List[str] = []
    if sim_metadata:
        if sim_metadata.get("converged") is False:
            sim_errors.append("SIM_NOT_CONVERGED")
        if sim_metadata.get("aborted") is True:
            sim_errors.append("SIM_ABORTED")
        if sim_metadata.get("missing_corners"):
            sim_errors.append(f"MISSING_CORNERS({sim_metadata['missing_corners']})")
        min_mc = sim_metadata.get("min_mc_samples")
        act_mc = sim_metadata.get("mc_samples")
        if min_mc is not None and (act_mc is None or int(act_mc) < int(min_mc)):
            sim_errors.append(f"INSUFFICIENT_MC_SAMPLES({act_mc}<{min_mc})")

    rows: List[Dict[str, Any]] = []
    all_pass = len(sim_errors) == 0
    for m in margins:
        if not isinstance(m.pre_value, (int, float)) or isinstance(m.pre_value, bool) or not math.isfinite(float(m.pre_value)):
            all_pass = False
            rows.append({
                "metric": m.name,
                "pre": m.pre_value,
                "post": post_values.get(m.name),
                "delta": None,
                "delta_pct": None,
                "degradation": None,
                "status": "INVALID",
                "reason": "NON_FINITE_PRE_VALUE",
            })
            continue
        if m.name not in post_values:
            all_pass = False
            rows.append({
                "metric": m.name,
                "pre": m.pre_value,
                "post": None,
                "delta": None,
                "delta_pct": None,
                "degradation": None,
                "status": "NOT RUN",
            })
            continue
        raw_pv = post_values[m.name]
        if raw_pv is None or isinstance(raw_pv, bool) or not isinstance(raw_pv, (int, float)) or not math.isfinite(float(raw_pv)):
            all_pass = False
            rows.append({
                "metric": m.name,
                "pre": round(float(m.pre_value), 6),
                "post": None if (raw_pv is None or not isinstance(raw_pv, (int, float))) else str(raw_pv),
                "delta": None,
                "delta_pct": None,
                "degradation": None,
                "status": "INVALID",
                "reason": "NON_FINITE_POST_MEASUREMENT",
            })
            continue

        pv = float(raw_pv)
        pre_v = float(m.pre_value)
        delta = pv - pre_v
        delta_pct = (100.0 * delta / pre_v) if abs(pre_v) > 1e-12 else 0.0
        # Compute degradation (positive = worse); NaN already rejected above!
        if m.direction == "higher_is_better":
            degr = max(0.0, pre_v - pv)
        elif m.direction == "lower_is_better":
            degr = max(0.0, pv - pre_v)
        else:
            degr = abs(pv - pre_v)

        allowed = m.allowed_delta()
        ok = math.isfinite(degr) and math.isfinite(allowed) and (degr <= allowed + 1e-9)
        if not ok:
            all_pass = False
        rows.append({
            "metric": m.name,
            "pre": round(pre_v, 6),
            "post": round(pv, 6),
            "delta": round(delta, 6),
            "delta_pct": round(delta_pct, 2),
            "degradation": round(degr, 6),
            "allowed_degradation": round(allowed, 6),
            "status": "PASS" if ok else "FAIL",
        })
    res: Dict[str, Any] = {"overall": "PASS" if all_pass else "FAIL", "metrics": rows}
    if sim_errors:
        res["sim_errors"] = sim_errors
    return res


def load_sensitivity_file(path: str | Path) -> Tuple[List[MetricMarginSpec], List[NetSensitivityRow]]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    margins = [MetricMarginSpec(**m) for m in data.get("margins", [])]
    sens = [NetSensitivityRow(**s) for s in data.get("sensitivities", [])]
    return margins, sens
