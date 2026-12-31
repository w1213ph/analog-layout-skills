"""M3 Regression Suite: Multi-Objective Pareto, Independent MNA Limit, FDIFF_2STAGE_CMFB, StrongARM & Helper SKILL Binding.

Covers positive and negative controls (zero proprietary paths, zero skips):
1. Physical `geometry_fingerprint` deduplication + multi-objective Pareto non-dominated sorting
   (including the Beta Multiplier single-scalar dominance counterexample).
2. Real-performance winner selection (`select_candidate_with_real_performance`): L0/L1 hard filtering,
   proxy-score override, same-standard `KEEP_BASELINE_ROLLBACK`, and stale-standard baseline revocation.
3. Truly independent `DifferentialPairSpec.max_mna_res_mismatch_pct` (decoupled from `max_length_mismatch_pct`).
4. End-to-end `FDIFF_2STAGE_CMFB` closure via generic CLI `--export-pareto-dir`: `INTERNAL_CHECK_PASS`,
   all 3 differential pairs (`VINN/VINP`, `N_M1/N_M2`, `VOUTN/VOUTP`) with MNA R <= 10.0%, and
   physically unique exported Pareto candidate files.
5. Short-channel `external_both` StrongARM centerline `X=0` M4 `CLK` spine & symmetric latch MNA R parity.
6. Helper SKILL (`analog_lay_lib.il`) content SHA-256 provenance binding & Gate 6 tamper rejection
   (`SKILL_HELPER_HASH_MISMATCH`, `MISSING_HELPER_SKILL_HASH`, `SKILL_EFFECTIVE_INSTRUCTIONS_MISMATCH`).
"""

from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from als.engines.auto_synthesizer import synthesize_from_cdl
from als.engines.resistive_network import audit_resistive_networks
from als.ir import (
    DeviceInstance,
    DifferentialPairSpec,
    LayoutCell,
    Pin,
    Rect,
    compute_layout_geometry_fingerprint,
)
from als.pareto import compute_pareto_frontier, select_candidate_with_real_performance
from als.pdk import load_pdk
from als.verifier import verify_layout
from als.virtuoso_emitter import compute_skill_bundle_hashes, emit_virtuoso_skill
from als.virtuoso_runner import build_external_signoff_ledger

ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK_PATH = ROOT / "profiles" / "smic18mmrf.json"
HELPER_SKILL_PATH = ROOT / "backends" / "virtuoso" / "analog_lay_lib.il"

FDIFF_2STAGE_CMFB_CDL = """\
* Fully-Differential Two-Stage Miller OTA with Resistive-Sense Active CMFB
.SUBCKT FDIFF_2STAGE_CMFB AVDD AVSS VINP VINN VOUTP VOUTN VCMREF VBIAS
XM_TAIL N_TAIL VBIAS  AVDD   AVDD p18_ckt w=6u l=0.6u nf=2 m=2
XM_IN1  N_M1   VINP   N_TAIL AVDD p18_ckt w=6u l=0.6u nf=2 m=4
XM_IN2  N_M2   VINN   N_TAIL AVDD p18_ckt w=6u l=0.6u nf=2 m=4
XM_L1   N_M1   VCMFB  AVSS   AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM_L2   N_M2   VCMFB  AVSS   AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM_G1   VOUTN  N_M1   AVSS   AVSS n18_ckt w=6u l=0.6u nf=2 m=4
XM_G2   VOUTP  N_M2   AVSS   AVSS n18_ckt w=6u l=0.6u nf=2 m=4
XM_P1   VOUTN  VBIAS  AVDD   AVDD p18_ckt w=6u l=0.6u nf=2 m=4
XM_P2   VOUTP  VBIAS  AVDD   AVDD p18_ckt w=6u l=0.6u nf=2 m=4
XR_CM1  VOUTP  N_VCM  rpposab_ckt w=2u l=10u m=2
XR_CM2  VOUTN  N_VCM  rpposab_ckt w=2u l=10u m=2
XM_CMT  N_CMT  VBIAS  AVDD   AVDD p18_ckt w=4u l=0.6u nf=2 m=1
XM_CM1  VCMFB  N_VCM  N_CMT  AVDD p18_ckt w=4u l=0.6u nf=2 m=2
XM_CM2  N_CMD  VCMREF N_CMT  AVDD p18_ckt w=4u l=0.6u nf=2 m=2
XM_CML1 VCMFB  VCMFB  AVSS   AVSS n18_ckt w=3u l=0.6u nf=2 m=2
XM_CML2 N_CMD  N_CMD  AVSS   AVSS n18_ckt w=3u l=0.6u nf=2 m=2
XC_M1   N_M1   VOUTN  mim2_ckt w=8u l=8u m=2
XC_M2   N_M2   VOUTP  mim2_ckt w=8u l=8u m=2
.ENDS FDIFF_2STAGE_CMFB
"""

STRONGARM_OA_CDL = """\
.SUBCKT strongarm_oa AVDD AVSS CLK VINP VINN VOUTP VOUTN
XM_TAIL N_TAIL CLK  AVSS   AVSS n18_ckt w=4u l=0.25u nf=2 m=2
XM_INP  N_DN   VINP N_TAIL AVSS n18_ckt w=4u l=0.25u nf=2 m=2
XM_INN  N_DP   VINN N_TAIL AVSS n18_ckt w=4u l=0.25u nf=2 m=2
XM_LN1  VOUTN  VOUTP N_DN  AVSS n18_ckt w=3u l=0.25u nf=2 m=2
XM_LN2  VOUTP  VOUTN N_DP  AVSS n18_ckt w=3u l=0.25u nf=2 m=2
XM_LP1  VOUTN  VOUTP AVDD  AVDD p18_ckt w=3u l=0.25u nf=2 m=2
XM_LP2  VOUTP  VOUTN AVDD  AVDD p18_ckt w=3u l=0.25u nf=2 m=2
XM_RP1  VOUTN  CLK   AVDD  AVDD p18_ckt w=2u l=0.25u nf=2 m=1
XM_RP2  VOUTP  CLK   AVDD  AVDD p18_ckt w=2u l=0.25u nf=2 m=1
XM_RN1  N_DN   CLK   AVDD  AVDD p18_ckt w=2u l=0.25u nf=2 m=1
XM_RN2  N_DP   CLK   AVDD  AVDD p18_ckt w=2u l=0.25u nf=2 m=1
.ENDS strongarm_oa
"""

BETA_MULT_CDL = """\
.SUBCKT BETA_MULTIPLIER AVDD AVSS VBP VBN
XM_P1 N_BN  VBP  AVDD AVDD p18_ckt w=6u l=1.0u nf=2 m=2
XM_P2 VBP   VBP  AVDD AVDD p18_ckt w=6u l=1.0u nf=2 m=2
XM_N1 N_BN  N_BN AVSS AVSS n18_ckt w=3u l=1.0u nf=2 m=1
XM_N2 VBP   N_BN N_RS AVSS n18_ckt w=3u l=1.0u nf=2 m=4
XM_BO VBN   VBP  AVDD AVDD p18_ckt w=6u l=1.0u nf=2 m=2
XM_NB VBN   N_BN AVSS AVSS n18_ckt w=3u l=1.0u nf=2 m=1
XR_BM N_RS  AVSS rpposab_ckt w=2u l=10u m=4
.ENDS BETA_MULTIPLIER
"""


def _make_oa_short_channel_pdk(tmp_dir: Path):
    prof = copy.deepcopy(json.loads(SMIC_PDK_PATH.read_text(encoding="utf-8")))
    prof["name"] = "smic18mmrf_oa_m3_test"
    prof["mfg_grid_um"] = 0.005
    for k in ("nmos", "pmos"):
        d = prof["devices"][k]
        d["sd_width_um"] = 0.54
        d["mos_sd_style"] = "external_both"
        d["pcell_align_mode"] = "gate0_origin"
        d["pcell_bbox_extra_w_um"] = 0.50 if k == "pmos" else 0.0
        d["pcell_bbox_extra_h_um"] = 0.0
    p = tmp_dir / "oa_m3.json"
    p.write_text(json.dumps(prof, indent=2), encoding="utf-8")
    return load_pdk(p)


class TestM3ParetoFdiffStrongARM(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk = load_pdk(SMIC_PDK_PATH)

    def test_01_pareto_frontier_dedup_and_beta_multiplier_dominance(self) -> None:
        # 1a. Exact Beta Multiplier single-scalar counterexample + physical duplicate exclusion
        cands = [
            {
                "id": "CAND_A",
                "feasible": True,
                "geometry_fingerprint": "fp_alpha_111",
                "real_area_um2": 1348.1,
                "crit_wire_c_fF": 5.2,
                "max_diff_rc_mismatch_pct": 0.0,
                "final_wire_c_fF": 25.83,
                "worst_ir_mV": 0.41,
                "worst_em_ratio": 0.3448,
                "final_total_wire_length_um": 304.40,
                "quality_score": 75.8,
            },
            {
                "id": "CAND_B_DUP_OF_A",
                "feasible": True,
                "geometry_fingerprint": "fp_alpha_111",  # Exact physical duplicate!
                "real_area_um2": 1348.1,
                "crit_wire_c_fF": 5.2,
                "max_diff_rc_mismatch_pct": 0.0,
                "final_wire_c_fF": 25.83,
                "worst_ir_mV": 0.41,
                "worst_em_ratio": 0.3448,
                "final_total_wire_length_um": 304.40,
                "quality_score": 75.8,
            },
            {
                "id": "CAND_C_DOMINATED",
                "feasible": True,
                "geometry_fingerprint": "fp_gamma_333",
                "real_area_um2": 1349.6,
                "crit_wire_c_fF": 5.8,
                "max_diff_rc_mismatch_pct": 0.0,
                "final_wire_c_fF": 28.49,
                "worst_ir_mV": 0.52,
                "worst_em_ratio": 0.4861,
                "final_total_wire_length_um": 332.58,
                "quality_score": 73.9,
            },
            {
                "id": "CAND_D_TRADEOFF",
                "feasible": True,
                "geometry_fingerprint": "fp_delta_444",
                "real_area_um2": 1220.0,  # Smaller area, slightly higher wire C -> genuine Pareto trade-off!
                "crit_wire_c_fF": 6.1,
                "max_diff_rc_mismatch_pct": 0.0,
                "final_wire_c_fF": 27.10,
                "worst_ir_mV": 0.45,
                "worst_em_ratio": 0.39,
                "final_total_wire_length_um": 318.0,
                "quality_score": 74.5,
            },
        ]
        pf = compute_pareto_frontier(cands)
        self.assertEqual(pf["total_candidates"], 4)
        self.assertEqual(pf["unique_physical_count"], 3)
        self.assertEqual(pf["duplicate_count"], 1)
        self.assertEqual(set(pf["pareto_frontier_ids"]), {"CAND_A", "CAND_D_TRADEOFF"})
        self.assertNotIn("CAND_B_DUP_OF_A", pf["pareto_frontier_ids"])
        self.assertNotIn("CAND_C_DOMINATED", pf["pareto_frontier_ids"])

        by_id = {c["id"]: c for c in pf["candidates"]}
        self.assertEqual(by_id["CAND_B_DUP_OF_A"]["duplicate_of"], "CAND_A")
        self.assertFalse(by_id["CAND_B_DUP_OF_A"]["is_pareto_optimal"])
        self.assertIn("CAND_A", by_id["CAND_C_DOMINATED"]["dominated_by"])
        self.assertEqual(by_id["CAND_C_DOMINATED"]["pareto_rank"], 2)

        # 1b. End-to-end BETA_MULTIPLIER synthesis MUST select a rank-1 Pareto candidate (never dominated!)
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "beta.cdl"
            cdl_p.write_text(BETA_MULT_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "BETA_MULTIPLIER", self.pdk, n_sa_iters=100, seed=2026)
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        pf_bm = res.summary.get("pareto_frontier", {})
        self.assertIn(res.selected_candidate, pf_bm.get("pareto_frontier_ids", []))
        # Exported Pareto cells must have strictly unique physical geometry fingerprints
        fps = [compute_layout_geometry_fingerprint(c) for c in res.pareto_candidate_cells.values()]
        self.assertEqual(len(fps), len(set(fps)), "Duplicate physical geometry exported in pareto_candidate_cells!")

    def test_02_real_performance_selection_override_and_baseline_rollback(self) -> None:
        cands = [
            {"id": "CAND_HIGH_PROXY", "geometry_fingerprint": "fp1", "quality_score": 95.8},
            {"id": "CAND_HIGH_PROXY_DUP", "geometry_fingerprint": "fp1", "quality_score": 95.8},
            {"id": "CAND_REAL_WIN", "geometry_fingerprint": "fp2", "quality_score": 82.8},
            {"id": "CAND_DRC_FAIL", "geometry_fingerprint": "fp3", "quality_score": 99.0},
        ]
        real_perf = {
            "CAND_HIGH_PROXY": {
                "verification_standard": "smic18_calibre_xrc_v3",
                "drc_clean": True,
                "lvs_clean": True,
                "vos_abs_mV": 2.10,
                "pm_deg": 61.0,
                "ugbw_MHz": 38.0,
            },
            "CAND_REAL_WIN": {
                "verification_standard": "smic18_calibre_xrc_v3",
                "drc_clean": True,
                "lvs_clean": True,
                "vos_abs_mV": 1.30,
                "pm_deg": 72.0,
                "ugbw_MHz": 45.0,
            },
            "CAND_DRC_FAIL": {
                "verification_standard": "smic18_calibre_xrc_v3",
                "drc_clean": False,
                "lvs_clean": True,
                "vos_abs_mV": 0.50,
                "pm_deg": 80.0,
                "ugbw_MHz": 60.0,
            },
        }
        hard_specs = {"pm_deg": {"min": 60.0}, "vos_abs_mV": {"max": 3.0}}
        objs = (("vos_abs_mV", "min", 0.05), ("pm_deg", "max", 0.5), ("ugbw_MHz", "max", 0.5))

        # 2a. Real performance overrides higher proxy quality_score & rejects DRC-failing/duplicate cands
        dec = select_candidate_with_real_performance(
            cands, real_perf, hard_specs=hard_specs, real_objectives=objs,
            verification_standard="smic18_calibre_xrc_v3",
        )
        self.assertEqual(dec["decision"], "SELECT_CANDIDATE")
        self.assertEqual(dec["selected_id"], "CAND_REAL_WIN")
        self.assertTrue(dec["proxy_score_overridden"])
        self.assertIn("L0_DRC_FAIL", dec["rejected_reasons"]["CAND_DRC_FAIL"])
        self.assertIn("DUPLICATE_GEOMETRY_OF:CAND_HIGH_PROXY", dec["rejected_reasons"]["CAND_HIGH_PROXY_DUP"])

        # 2b. Same-standard superior historical baseline triggers automatic KEEP_BASELINE_ROLLBACK
        good_baseline = {
            "id": "BASELINE_V1",
            "verification_standard": "smic18_calibre_xrc_v3",
            "drc_clean": True,
            "lvs_clean": True,
            "vos_abs_mV": 0.60,
            "pm_deg": 76.0,
            "ugbw_MHz": 48.0,
        }
        dec_rb = select_candidate_with_real_performance(
            cands, real_perf, hard_specs=hard_specs, real_objectives=objs,
            baseline=good_baseline, verification_standard="smic18_calibre_xrc_v3",
            regression_guards={"vos_abs_mV": {"direction": "min", "max_regression": 0.20}},
        )
        self.assertEqual(dec_rb["decision"], "KEEP_BASELINE_ROLLBACK")
        self.assertEqual(dec_rb["selected_id"], "BASELINE_V1")
        self.assertTrue(dec_rb["baseline_eligible"])

        # 2c. Stale verification_standard baseline MUST have protection revoked (no false retention!)
        stale_baseline = dict(good_baseline, verification_standard="legacy_unverified_v1")
        dec_stale = select_candidate_with_real_performance(
            cands, real_perf, hard_specs=hard_specs, real_objectives=objs,
            baseline=stale_baseline, verification_standard="smic18_calibre_xrc_v3",
            regression_guards={"vos_abs_mV": {"direction": "min", "max_regression": 0.20}},
        )
        self.assertEqual(dec_stale["decision"], "SELECT_CANDIDATE")
        self.assertEqual(dec_stale["selected_id"], "CAND_REAL_WIN")
        self.assertFalse(dec_stale["baseline_eligible"])
        self.assertIn("BASELINE_STANDARD_MISMATCH", dec_stale["baseline_ineligible_reason"])

    def test_03_independent_mna_res_mismatch_limit_decoupled_from_length_limit(self) -> None:
        def _build_pair_cell(w_n: float, max_len_pct: float, max_mna_pct: float) -> LayoutCell:
            cell = LayoutCell(name="mna_limit_unit", pdk_name=self.pdk.name)
            # Identical wire lengths (120 um on M1 so 5% mismatch gives |dR| > 1.0 Ohm), different width on N branch
            cell.rects.append(Rect("M1", 0.0, 0.0, 120.0, 0.40, net="SIGP", role="signal"))
            cell.rects.append(Rect("M1", 0.0, 4.0, 120.0, 4.0 + w_n, net="SIGN", role="signal"))
            cell.pins.append(Pin("SIGP", "M1", 0.0, 0.0, 0.40, 0.40, direction="inout"))
            cell.pins.append(Pin("SIGN", "M1", 0.0, 4.0, 0.40, 4.0 + w_n, direction="inout"))
            cell.devices.append(
                DeviceInstance(
                    name="XM1", kind="nmos", x0=119.6, y0=-0.5, x1=121.0, y1=0.9,
                    nets={"G": "SIGP"}, terminals={"G": [119.6, 0.0, 120.0, 0.40]},
                )
            )
            cell.devices.append(
                DeviceInstance(
                    name="XM2", kind="nmos", x0=119.6, y0=3.5, x1=121.0, y1=4.9,
                    nets={"G": "SIGN"}, terminals={"G": [119.6, 4.0, 120.0, 4.0 + w_n]},
                )
            )
            cell.diff_pairs.append(
                DifferentialPairSpec(
                    name="DIFF_SIG",
                    net_p="SIGP",
                    net_n="SIGN",
                    max_length_mismatch_pct=max_len_pct,
                    max_mna_res_mismatch_pct=max_mna_pct,
                )
            )
            return cell

        # Negative: max_length_mismatch_pct=8.0, max_mna_res_mismatch_pct=10.0, actual R mismatch ~14%
        # (Old bug multiplied 8.0 * 2.0 = 16.0% and FALSE-PASSED! Independent 10.0% MUST FAIL!)
        cell_fail = _build_pair_cell(w_n=0.35, max_len_pct=8.0, max_mna_pct=10.0)
        rep_fail = audit_resistive_networks(cell_fail, self.pdk)
        self.assertEqual(rep_fail.status, "FAIL", f"14% MNA R mismatch must FAIL independent 10% limit: {rep_fail.diff_r_eq_ohm}")
        self.assertTrue(any(v.code == "DIFF_RESISTANCE_MISMATCH" for v in rep_fail.violations))
        self.assertAlmostEqual(rep_fail.diff_r_eq_ohm["DIFF_SIG"]["limit_pct"], 10.0, places=2)

        # Positive: actual R mismatch ~5% <= 10.0% -> PASS
        cell_pass = _build_pair_cell(w_n=0.38, max_len_pct=8.0, max_mna_pct=10.0)
        rep_pass = audit_resistive_networks(cell_pass, self.pdk)
        self.assertEqual(rep_pass.status, "PASS", f"5% MNA R mismatch should PASS 10% limit: {rep_pass.violations}")

        # Negative: tightening ONLY max_mna_res_mismatch_pct to 3.0% rejects ~5% mismatch (with |dR| > 1.0 Ohm)
        cell_tight = _build_pair_cell(w_n=0.37, max_len_pct=8.0, max_mna_pct=3.0)
        rep_tight = audit_resistive_networks(cell_tight, self.pdk)
        self.assertEqual(rep_tight.status, "FAIL")
        self.assertAlmostEqual(rep_tight.diff_r_eq_ohm["DIFF_SIG"]["limit_pct"], 3.0, places=2)

    def test_04_fdiff_2stage_cmfb_full_pass_all_three_pairs_and_cli_pareto_export(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "FDIFF_2STAGE_CMFB.cdl"
            cdl_p.write_text(FDIFF_2STAGE_CMFB_CDL, encoding="utf-8")
            out_dir = tdir / "fdiff_out"
            pareto_dir = tdir / "fdiff_pareto"
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--top", "FDIFF_2STAGE_CMFB",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(out_dir),
                    "--export-pareto-dir", str(pareto_dir),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "180", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 0, f"FDIFF_2STAGE_CMFB CLI failed!\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}")

            summary = json.loads((out_dir / "FDIFF_2STAGE_CMFB_synthesis_report.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["physical_audit"]["status"], "PASS")
            self.assertEqual(summary["geometry_audit"]["status"], "PASS")
            self.assertEqual(summary["resistive_audit"]["status"], "PASS")

            diff_mna = summary["resistive_audit"]["diff_r_eq_ohm"]
            for pair_key in ("DIFF_VINN_VINP", "DIFF_N_M1_N_M2", "DIFF_VOUTN_VOUTP"):
                self.assertIn(pair_key, diff_mna, f"Missing MNA audit for {pair_key}: {diff_mna}")
                self.assertLessEqual(diff_mna[pair_key]["mismatch_pct"], 10.0, f"{pair_key} exceeded 10%: {diff_mna[pair_key]}")
                self.assertAlmostEqual(diff_mna[pair_key]["limit_pct"], 10.0, places=2)

            p_manifest = json.loads((pareto_dir / "pareto_frontier_manifest.json").read_text(encoding="utf-8"))
            self.assertTrue(p_manifest.get("pareto_frontier", {}).get("pareto_frontier_ids"))
            exported = p_manifest.get("exported_candidates", [])
            self.assertGreaterEqual(len(exported), 1)
            fps = [e["geometry_fingerprint"] for e in exported]
            self.assertEqual(len(fps), len(set(fps)), "Duplicate physical fingerprints in CLI Pareto export!")

    def test_05_strongarm_oa_centerline_clk_spine_and_latch_symmetry(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            pdk_oa = _make_oa_short_channel_pdk(tdir)
            cdl_p = tdir / "strongarm_oa.cdl"
            cdl_p.write_text(STRONGARM_OA_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "strongarm_oa", pdk_oa, n_sa_iters=140, seed=2026)

        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.geometry_audit.status, "PASS")
        self.assertEqual(res.resistive_audit.status, "PASS")

        # Verify M4 CLK centerline spine sits symmetrically along X = 0
        clk_m4 = [r for r in res.cell.rects if r.net == "CLK" and r.layer == "M4"]
        self.assertTrue(clk_m4, "StrongARM OA must route CLK on vertical M4 centerline spine!")
        long_spines = [r for r in clk_m4 if (r.y1 - r.y0) >= 8.0]
        self.assertTrue(long_spines, "Expected continuous vertical M4 CLK spine!")
        for sp in long_spines:
            cx = 0.5 * (sp.x0 + sp.x1)
            self.assertAlmostEqual(cx, 0.0, delta=0.20, msg=f"CLK M4 spine off centerline: cx={cx}")

        # Verify all 3 differential pairs pass independent MNA R <= 10.0% and N_DN/N_DP is tightly balanced
        diff_mna = res.resistive_audit.diff_r_eq_ohm
        for pk in ("DIFF_VINN_VINP", "DIFF_N_DN_N_DP", "DIFF_VOUTN_VOUTP"):
            self.assertIn(pk, diff_mna)
            self.assertLessEqual(diff_mna[pk]["mismatch_pct"], 10.0)
        self.assertLessEqual(diff_mna["DIFF_N_DN_N_DP"]["mismatch_pct"], 2.0)

    def test_06_helper_skill_content_sha256_binding_and_tamper_rejection(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "beta.cdl"
            cdl_p.write_text(BETA_MULT_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "BETA_MULTIPLIER", self.pdk, n_sa_iters=80, seed=2026)
            ir_p = res.cell.save_json(tdir / "beta.layout.json")

            # Copy helper SKILL into temp dir so we can safely test tampering!
            helper_copy = tdir / "analog_lay_lib.il"
            helper_copy.write_text(HELPER_SKILL_PATH.read_text(encoding="utf-8"), encoding="utf-8")
            skill_p = emit_virtuoso_skill(
                res.cell, self.pdk, tdir / "beta_pcell.il",
                lib_name="TEST_M3_LIB", helper_load_path=str(helper_copy), mode="pcell",
            )

            # 6a. Positive: compute_skill_bundle_hashes binds helper content SHA-256 and Gate 6 passes
            bh = compute_skill_bundle_hashes(skill_p, executed_skill_path=skill_p, helper_skill_paths=[helper_copy])
            self.assertTrue(bh["all_loaded_helpers_hashed"])
            self.assertTrue(bh["effective_instructions_match"])
            self.assertEqual(len(bh["helper_skills"]), 1)
            self.assertEqual(bh["helper_skills"][0]["file"], "analog_lay_lib.il")

            ledger_ok = build_external_signoff_ledger(
                ir_p, "BETA_MULTIPLIER",
                pcell_skill_path=skill_p, executed_skill_path=skill_p, helper_skill_paths=[helper_copy],
                out_path=tdir / "ledger_ok.json",
            )
            self.assertIn("skill_provenance", ledger_ok)
            rep_ok = verify_layout(res.cell, self.pdk, external_signoff_override=ledger_ok)
            g6_codes_ok = {v.code for v in rep_ok.gates["gate6_artifacts"].violations}
            self.assertNotIn("SKILL_HELPER_HASH_MISMATCH", g6_codes_ok)
            self.assertNotIn("MISSING_HELPER_SKILL_HASH", g6_codes_ok)

            # 6b. Negative: mutating 1 byte of analog_lay_lib.il on disk -> SKILL_HELPER_HASH_MISMATCH!
            helper_copy.write_text(helper_copy.read_text(encoding="utf-8") + "\n;; tampered\n", encoding="utf-8")
            rep_tamper = verify_layout(res.cell, self.pdk, external_signoff_override=ledger_ok)
            self.assertEqual(rep_tamper.verification_level, "FAIL")
            g6_codes_tamper = {v.code for v in rep_tamper.gates["gate6_artifacts"].violations}
            self.assertIn("SKILL_HELPER_HASH_MISMATCH", g6_codes_tamper)

            # 6c. Negative: stripping helper_skills while loaded_helper_refs is non-empty -> MISSING_HELPER_SKILL_HASH!
            ledger_missing = copy.deepcopy(ledger_ok)
            ledger_missing["skill_provenance"]["helper_skills"] = []
            ledger_missing["skill_provenance"]["all_loaded_helpers_hashed"] = False
            rep_missing = verify_layout(res.cell, self.pdk, external_signoff_override=ledger_missing)
            self.assertEqual(rep_missing.verification_level, "FAIL")
            self.assertIn(
                "MISSING_HELPER_SKILL_HASH",
                {v.code for v in rep_missing.gates["gate6_artifacts"].violations},
            )

            # 6d. Negative: mutating an executable line in executed SKILL -> SKILL_EFFECTIVE_INSTRUCTIONS_MISMATCH!
            exec_mut = tdir / "beta_exec_mut.il"
            exec_mut.write_text(
                skill_p.read_text(encoding="utf-8").replace('als_reset_pdk()', 'als_reset_pdk()\nprintf("HACK")'),
                encoding="utf-8",
            )
            helper_copy.write_text(HELPER_SKILL_PATH.read_text(encoding="utf-8"), encoding="utf-8")
            ledger_mut = build_external_signoff_ledger(
                ir_p, "BETA_MULTIPLIER",
                pcell_skill_path=skill_p, executed_skill_path=exec_mut, helper_skill_paths=[helper_copy],
                out_path=tdir / "ledger_mut.json",
            )
            self.assertFalse(ledger_mut["skill_provenance"]["effective_instructions_match"])
            rep_mut = verify_layout(res.cell, self.pdk, external_signoff_override=ledger_mut)
            self.assertEqual(rep_mut.verification_level, "FAIL")
            self.assertIn(
                "SKILL_EFFECTIVE_INSTRUCTIONS_MISMATCH",
                {v.code for v in rep_mut.gates["gate6_artifacts"].violations},
            )

    def test_07_m31_real_perf_selector_strict_evidence_and_blocked_controls(self) -> None:
        """M3.1 anti-false-pass regression suite covering all 5 review counterexamples + BLOCKED controls."""
        standard = "V1"
        base = {
            "verification_standard": standard,
            "drc_clean": True,
            "lvs_clean": True,
            "gain": 41.0,
            "delay": 10.0,
        }
        cands = [{"id": "new", "geometry_fingerprint": "a" * 64, "feasible": True}]
        good_baseline = dict(base, id="old", gain=40.0)
        hard_specs = {"gain": {"min": 40.0}}
        real_objs = [("gain", "max", 0.01)]
        guards = {"delay": {"direction": "min", "max_regression": 1.0}}

        def _run(perf_override=None, omit=(), baseline_override=good_baseline):
            perf = {k: v for k, v in base.items() if k not in omit}
            if perf_override:
                perf.update(perf_override)
            return select_candidate_with_real_performance(
                cands,
                {"new": perf},
                verification_standard=standard,
                hard_specs=hard_specs,
                real_objectives=real_objs,
                baseline=baseline_override,
                regression_guards=guards,
            )

        # 7a. Positive control: complete valid evidence -> SELECT_CANDIDATE("new")
        r_ok = _run()
        self.assertEqual(r_ok["decision"], "SELECT_CANDIDATE")
        self.assertEqual(r_ok["selected_id"], "new")

        # 7b. Original 4 negative controls + 5 review false-pass counterexamples + strict type/Inf controls
        #     With a valid baseline ("old"), EVERY one MUST refuse "new" and retain "old"!
        reject_cases = [
            ("explicit_drc_fail", (), {"drc_clean": False}),
            ("explicit_lvs_fail", (), {"lvs_clean": False}),
            ("wrong_standard", (), {"verification_standard": "V0"}),
            ("known_regression", (), {"delay": 15.0}),
            ("missing_drc_lvs", ("drc_clean", "lvs_clean"), {}),
            ("numeric_zero_flags", (), {"drc_clean": 0, "lvs_clean": 0}),
            ("numeric_one_flags", (), {"drc_clean": 1, "lvs_clean": 1}),
            ("string_true_flags", (), {"drc_clean": "true", "lvs_clean": "true"}),
            ("missing_requested_standard", ("verification_standard",), {}),
            ("empty_requested_standard", (), {"verification_standard": "   "}),
            ("missing_guarded_delay", ("delay",), {}),
            ("nan_guarded_delay", (), {"delay": float("nan")}),
            ("inf_guarded_delay", (), {"delay": float("inf")}),
            ("neg_inf_guarded_delay", (), {"delay": float("-inf")}),
            ("bool_guarded_delay", (), {"delay": True}),
            ("str_guarded_delay", (), {"delay": "10.0"}),
        ]
        for label, omit_k, edits in reject_cases:
            res = _run(perf_override=edits, omit=omit_k)
            self.assertNotEqual(res["selected_id"], "new", f"{label} falsely selected 'new': {res}")
            self.assertEqual(res["selected_id"], "old", f"{label} should fall back to valid baseline 'old': {res}")

        # 7c. Incomplete historical baseline MUST NOT be eligible for rollback AND insufficient evidence -> BLOCKED!
        #     Case 1: Both candidate and baseline lack DRC/LVS -> BLOCKED (selected_id=None)
        bad_base_no_drc = {k: v for k, v in good_baseline.items() if k not in ("drc_clean", "lvs_clean")}
        r_blk1 = _run(omit=("drc_clean", "lvs_clean"), baseline_override=bad_base_no_drc)
        self.assertEqual(r_blk1["decision"], "BLOCKED")
        self.assertIsNone(r_blk1["selected_id"])
        self.assertFalse(r_blk1["baseline_eligible"])

        #     Case 2: Same-standard baseline missing guarded 'delay' (even when candidate is valid!) -> BLOCKED!
        bad_base_no_delay = {k: v for k, v in good_baseline.items() if k != "delay"}
        r_blk2 = _run(baseline_override=bad_base_no_delay)
        self.assertEqual(r_blk2["decision"], "BLOCKED")
        self.assertIsNone(r_blk2["selected_id"])
        self.assertFalse(r_blk2["baseline_eligible"])

        #     Case 3: Same-standard baseline with NaN guarded 'delay' -> BLOCKED!
        bad_base_nan = dict(good_baseline, delay=float("nan"))
        r_blk3 = _run(baseline_override=bad_base_nan)
        self.assertEqual(r_blk3["decision"], "BLOCKED")
        self.assertIsNone(r_blk3["selected_id"])
        self.assertFalse(r_blk3["baseline_eligible"])

        #     Case 4: No baseline + candidate missing verification_standard -> BLOCKED!
        r_blk4 = _run(omit=("verification_standard",), baseline_override=None)
        self.assertEqual(r_blk4["decision"], "BLOCKED")
        self.assertIsNone(r_blk4["selected_id"])

        #     Case 5: No baseline + complete valid evidence that genuinely fails gain spec -> NO_FEASIBLE_CANDIDATE!
        r_nofeas = _run(perf_override={"gain": 35.0}, baseline_override=None)
        self.assertEqual(r_nofeas["decision"], "NO_FEASIBLE_CANDIDATE")
        self.assertIsNone(r_nofeas["selected_id"])


if __name__ == "__main__":
    unittest.main()
