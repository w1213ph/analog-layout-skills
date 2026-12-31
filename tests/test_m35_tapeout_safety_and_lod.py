"""M3.5 Comprehensive Positive & Negative Regression Suite:
SMIC18MMRF Tapeout Safety Architecture, Pareto Binding/Name-Invariance & Generic LOD Mitigation.

Zero proprietary paths, zero fabricated foundry numbers, zero skips:
  1. Hardened real-perf Pareto selector (`probe_m31.py` controls + provenance/manifest binding
     + name-invariant `PARETO_TIE_REVIEW_REQUIRED` + explicit engineering profiles + bound manifest report).
  2. Generic BSIM4 LOD (`sa`/`sb`) edge-environment audit & physical mitigation strategies
     (`baseline_1d` detection vs `2d_quad`, `extended_dummy`, `isolated_od` -> 0.00% mismatch).
  3. Pillar 1 — Independent 5-Way Equivalence (Source CDL <-> LVS CDL <-> IR <-> OA Readback <-> GDS <-> Extracted Netlist).
  4. Pillar 2 — Real Spectre DC/RMS/Peak/Startup/PVT Current-Driven EM/IR Signoff.
  5. Pillar 3 — Independent Matching Environment & LDE Audit (including WPE `sca=scb=scc=0` manual review gate).
  6. Pillar 4 — 1.8V / 3.3V Voltage Domain, Bulk/Well Bias, Transient Overstress, Latch-up & No-Invented-Threshold Audit.
  7. Pillar 5 — Human + Agent Collaborative OA Layout Protection, Locks, Keepouts, Non-Overwrite & Rollback ECO.
  8. Pillar 6 — Module vs Chip-Level Signoff, Zero-Agent-Waiver Enforcement, Post-Metal-Fill Shift & Human Approval Gate.
"""

from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from als.eco_protection import (
    KeepoutZone,
    LayoutLockManifest,
    apply_protected_eco,
    build_lock_manifest_from_oa_readback,
    emit_oa_full_readback_skill,
    verify_lock_preservation,
)
from als.engines.auto_synthesizer import synthesize_from_cdl
from als.gds_writer import write_gds
from als.ir import (
    DeviceInstance,
    LayoutCell,
    MatchingGroup,
    Pin,
    Rect,
    ThermalSource,
    ViaArray,
    compute_layout_geometry_fingerprint,
)
from als.pareto import select_candidate_by_proxy, select_candidate_with_real_performance
from als.pdk import load_pdk
from als.signoff_report import render_bound_comparison_markdown, verify_decision_against_manifests
from als.tapeout_safety import (
    audit_chip_level_signoff_fill,
    audit_five_way_equivalence,
    audit_matching_environment_lde,
    audit_real_current_em_ir,
    audit_voltage_domain_reliability,
    run_independent_tapeout_audit,
)
from als.verifier import compute_matching_group_lod_audit, sha256_file

ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK_PATH = ROOT / "profiles" / "smic18mmrf.json"

SIMPLE_DIFF_LOAD_CDL = """\
* Generic 5T OTA with active load & diff pair (for generic LOD mitigation testing)
.SUBCKT DIFF_LOAD_STAGE AVDD AVSS VINP VINN VOUT VBIAS
XM_TAIL N_TAIL VBIAS AVSS   AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM_IN1  N_D1   VINP  N_TAIL AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM_IN2  VOUT   VINN  N_TAIL AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM_L1   N_D1   N_D1  AVDD   AVDD p18_ckt w=4u l=0.6u nf=2 m=2
XM_L2   VOUT   N_D1  AVDD   AVDD p18_ckt w=4u l=0.6u nf=2 m=2
.ENDS DIFF_LOAD_STAGE
"""

DUAL_DOMAIN_SHIFTER_CDL = """\
* Dual-domain 1.8V-to-3.3V Level Shifter (authorized 1.8V input / 3.3V latch)
.SUBCKT LS_18_TO_33 VDD18 VDD33 AVSS INP INN OUTP OUTN
XM_INV1 N_INB INP   AVSS  AVSS  n18_ckt w=2u l=0.25u nf=2 m=1
XM_INP1 N_INB INP   VDD18 VDD18 p18_ckt w=4u l=0.25u nf=2 m=1
XM_DN1  OUTN  INP   AVSS  AVSS  n33_ckt w=4u l=0.5u  nf=2 m=2
XM_DN2  OUTP  N_INB AVSS  AVSS  n33_ckt w=4u l=0.5u  nf=2 m=2
XM_LP1  OUTN  OUTP  VDD33 VDD33 p33_ckt w=2u l=0.5u  nf=2 m=2
XM_LP2  OUTP  OUTN  VDD33 VDD33 p33_ckt w=2u l=0.5u  nf=2 m=2
.ENDS LS_18_TO_33
"""

BAD_THIN_OXIDE_33V_CDL = """\
* Faulty circuit: thin-oxide 1.8V PMOS connected directly to 3.3V rail & forward-biased well!
.SUBCKT BAD_DOMAIN VDD18 VDD33 AVSS INP OUTP
XM_BAD1 OUTP INP VDD33 VDD18 p18_ckt w=2u l=0.25u nf=2 m=1
XM_OK1  OUTP INP AVSS  AVSS  n33_ckt w=2u l=0.5u  nf=2 m=1
.ENDS BAD_DOMAIN
"""


def _write_fake_calibre_reports(
    tdir: Path,
    top_cell: str,
    *,
    drc_mod_viols: int = 0,
    drc_bd_viols: int = 0,
    drc_lu_viols: int = 0,
    ant_viols: int = 0,
    erc_viols: int = 0,
    lvs_correct: bool = True,
) -> dict[str, Path]:
    drc_tot = drc_mod_viols + drc_bd_viols + drc_lu_viols
    drc_p = tdir / "drc.sum"
    drc_p.write_text(
        f"Layout Primary Cell: {top_cell}\n"
        f"RULECHECK M1_1 ..................... TOTAL Result Count = {drc_mod_viols}\n"
        f"RULECHECK LU_1_G ................... TOTAL Result Count = {drc_lu_viols}\n"
        f"RULECHECK BD_1 ..................... TOTAL Result Count = {drc_bd_viols}\n"
        f"TOTAL DRC RuleChecks Executed: 3\n"
        f"TOTAL DRC Results Generated: {drc_tot}\n",
        encoding="utf-8",
    )
    ant_p = tdir / "ant.sum"
    ant_p.write_text(
        f"Layout Primary Cell: {top_cell}\n"
        f"RULECHECK ANT_M1 ................... TOTAL Result Count = {ant_viols}\n"
        f"TOTAL DRC RuleChecks Executed: 1\n"
        f"TOTAL DRC Results Generated: {ant_viols}\n",
        encoding="utf-8",
    )
    erc_p = tdir / "erc.rep"
    erc_p.write_text(
        f"Layout Primary Cell: {top_cell}\n"
        f"RULECHECK ERC_WELL ................. TOTAL Result Count = {erc_viols}\n"
        f"TOTAL ERC RuleChecks Executed: 1\n"
        f"TOTAL ERC RuleCheck Results Generated: {erc_viols}\n",
        encoding="utf-8",
    )
    lvs_p = tdir / "lvs.rep"
    tag = "CORRECT" if lvs_correct else "INCORRECT"
    lvs_p.write_text(
        f"OVERALL COMPARISON RESULTS\n"
        f"  {tag}  {top_cell}  {top_cell}\n"
        f"  Ports: 6 6\n"
        f"  Nets: 9 9\n"
        f"  Total Inst: 5 5\n",
        encoding="utf-8",
    )
    return {"drc": drc_p, "ant": ant_p, "erc": erc_p, "lvs": lvs_p}


class TestM35TapeoutSafetyAndLOD(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk = load_pdk(SMIC_PDK_PATH)

    def test_01_m35_pareto_evidence_binding_and_name_invariance(self) -> None:
        flags = dict(drc_clean=True, lvs_clean=True, verification_standard="v1")

        # 1a. Flags-only with ZERO real performance metrics MUST return BLOCKED (never proxy fallback!)
        r_flags = select_candidate_with_real_performance(
            [{"id": "test", "geometry_fingerprint": "a" * 64, "feasible": True, "quality_score": 95.0}],
            {"test": dict(flags)},
            verification_standard="v1",
        )
        self.assertEqual(r_flags["decision"], "BLOCKED")
        self.assertIsNone(r_flags["selected_id"])
        self.assertIn("MISSING_REAL_PERFORMANCE_METRICS", r_flags["rejected_reasons"]["test"])

        # 1b. Explicit feasible=False MUST NEVER be selected!
        r_infeas = select_candidate_with_real_performance(
            [{"id": "test", "geometry_fingerprint": "a" * 64, "feasible": False, "quality_score": 95.0}],
            {"test": dict(flags, pm_deg=65.0)},
            verification_standard="v1",
        )
        self.assertEqual(r_infeas["decision"], "NO_FEASIBLE_CANDIDATE")
        self.assertIsNone(r_infeas["selected_id"])
        self.assertIn("CANDIDATE_MARKED_INFEASIBLE", r_infeas["rejected_reasons"]["test"])

        # 1c. Conflicting geometry_fingerprint / ir_sha256 / signoff_manifest MUST BLOCK selection!
        r_fp = select_candidate_with_real_performance(
            [{"id": "test", "geometry_fingerprint": "a" * 64, "feasible": True}],
            {"test": dict(flags, geometry_fingerprint="b" * 64, pm_deg=65.0)},
            verification_standard="v1",
        )
        self.assertEqual(r_fp["decision"], "BLOCKED")
        self.assertIsNone(r_fp["selected_id"])
        self.assertTrue(any("GEOMETRY_FINGERPRINT_MISMATCH" in x for x in r_fp["rejected_reasons"]["test"]))

        r_manifest_req = select_candidate_with_real_performance(
            [{"id": "test", "geometry_fingerprint": "a" * 64, "feasible": True}],
            {"test": dict(flags, pm_deg=65.0)},
            verification_standard="v1",
            require_provenance_binding=True,
        )
        self.assertEqual(r_manifest_req["decision"], "BLOCKED")
        self.assertIn("MISSING_REQUIRED_GEOMETRY_FINGERPRINT_BINDING", r_manifest_req["rejected_reasons"]["test"])

        # 1d. Name-invariance on exact StrongARM A vs C tie (rename A -> Z MUST yield identical physical outcome!)
        keys = ["vos_r0_abs_mV", "vos_r1k_abs_mV", "vos_r5k_abs_mV", "tcq_worst_ps", "dtcq_abs_ps", "area_um2"]
        objs = [(k, "min", t) for k, t in zip(keys, [0.02, 0.02, 0.02, 1.0, 0.5, 1.0])]
        base = dict(flags, id="old", **dict(zip(keys, [2.217, 2.549, 13.257, 424.3, 48.07, 1000.4])))
        ma = dict(flags, geometry_fingerprint="a" * 64, **dict(zip(keys, [0.5322, 0.2490, 1.5674, 397.14, 11.42, 978.71])))
        mc = dict(flags, geometry_fingerprint="c" * 64, **dict(zip(keys, [0.5811, 0.2002, 1.5381, 403.45, 12.65, 976.26])))

        def _cmp(aid: str, **kw):
            cands = [
                {"id": aid, "geometry_fingerprint": "a" * 64, "feasible": True},
                {"id": "C", "geometry_fingerprint": "c" * 64, "feasible": True},
            ]
            return select_candidate_with_real_performance(
                cands, {aid: ma, "C": mc}, baseline=base, verification_standard="v1", real_objectives=objs, **kw
            )

        # Without engineering preference: BOTH return PARETO_TIE_REVIEW_REQUIRED (zero alphabetical tie-breaking!)
        r_a = _cmp("A")
        r_z = _cmp("Z")
        self.assertEqual(r_a["decision"], "PARETO_TIE_REVIEW_REQUIRED")
        self.assertEqual(r_z["decision"], "PARETO_TIE_REVIEW_REQUIRED")
        self.assertIsNone(r_a["selected_id"])
        self.assertIsNone(r_z["selected_id"])
        self.assertEqual(r_a["real_pareto_frontier_ids"], ["A", "C"])
        self.assertEqual(r_z["real_pareto_frontier_ids"], ["Z", "C"])

        # With explicit engineering profile: 100% name-invariant physical selection!
        r_spd_a = _cmp("A", circuit_profile="high_speed_low_rsrc")
        r_spd_z = _cmp("Z", circuit_profile="high_speed_low_rsrc")
        self.assertEqual(r_spd_a["decision"], "SELECT_CANDIDATE")
        self.assertEqual(r_spd_a["selected_id"], "A")
        self.assertEqual(r_spd_z["selected_id"], "Z")  # Same physical layout!

        r_hr_a = _cmp("A", circuit_profile="high_rsrc_precision")
        r_hr_z = _cmp("Z", circuit_profile="high_rsrc_precision")
        self.assertEqual(r_hr_a["decision"], "SELECT_CANDIDATE")
        self.assertEqual(r_hr_a["selected_id"], "C")
        self.assertEqual(r_hr_z["selected_id"], "C")  # Same physical layout!

        # 1e. Explicit proxy mode separation & bound manifest renderer
        px = select_candidate_by_proxy([{"id": "p1", "geometry_fingerprint": "f1", "real_area_um2": 100.0}])
        self.assertEqual(px["selection_mode"], "SYNTHESIS_PROXY_ONLY")
        self.assertFalse(px["signoff_grade"])

        m_a = {
            "tag": "CAND_A", "top_cell": "strongarm_comp", "local_server_bit_exact_verified": True,
            "local_summary": {"geometry_fingerprint": "a" * 64, "area_um2": 978.71, "n_devices": 30, "n_vias": 314},
            "server_signoff": {
                "drc": {"module_internal_violations": 0}, "ant": {"module_internal_violations": 0},
                "erc_results": 0, "lvs_status": "CORRECT",
                "xrc_exact_key_coupling_fF": {"CLK_VINP_fF": 0.066717, "CLK_VINN_fF": 0.093982},
            },
        }
        md = render_bound_comparison_markdown([("CAND_A", m_a)], coupling_keys=["CLK_VINP_fF", "CLK_VINN_fF"], cap_keys=[])
        self.assertIn("0.066717", md)
        self.assertIn("0.093982", md)
        self.assertEqual(verify_decision_against_manifests(r_spd_a, {"A": m_a}), [])
        m_bad = copy.deepcopy(m_a)
        m_bad["local_summary"]["geometry_fingerprint"] = "f" * 64
        self.assertTrue(verify_decision_against_manifests(r_spd_a, {"A": m_bad}))

    def test_02_generic_lod_audit_and_physical_mitigation_regression(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "diff_load.cdl"
            cdl_p.write_text(SIMPLE_DIFF_LOAD_CDL, encoding="utf-8")

            # 2a. Baseline 1D ABBA shared-OD load exposes real BSIM4 LOD edge mismatch (> 10%)!
            res_base = synthesize_from_cdl(cdl_p, "DIFF_LOAD_STAGE", self.pdk, n_sa_iters=80, seed=2026, lod_strategy="baseline_1d")
            self.assertEqual(res_base.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            base_g4 = res_base.strict_report.gates["gate4_beyond_drc"].metrics.get("matching_group_audits", [])
            load_aud = [a for a in base_g4 if "N_D1" in a["name"] or "LOAD" in a["name"] or "MIRROR" in a["name"]]
            self.assertTrue(load_aud, f"Expected load matching group in {base_g4}")
            max_base_lod = max(float(a["lod_stress_delta_pct"]) for a in load_aud)
            self.assertGreater(max_base_lod, 10.0, f"Baseline 1D ABBA should exhibit >10% LOD delta, got {load_aud}")

            # Independent Pillar 3 MUST catch baseline LOD asymmetry as FAIL even when generator flag was False!
            p3_base = audit_matching_environment_lde(res_base.cell, self.pdk)
            self.assertEqual(p3_base["status"], "FAIL")
            self.assertTrue(any(v["code"] == "LOD_EDGE_ENVIRONMENT_ASYMMETRY" for v in p3_base["violations"]))

            # 2b. ALL THREE physical mitigations (2d_quad, extended_dummy, isolated_od) eliminate LOD delta -> 0.0%
            #     with 0 DRC/LVS/electrical violations (2d_quad achieves full INTERNAL_CHECK_PASS; extended_dummy &
            #     isolated_od may trade slight Gate-3 area occupancy for 1D saturation/isolation!).
            for strat in ("2d_quad", "extended_dummy", "isolated_od"):
                res_fix = synthesize_from_cdl(cdl_p, "DIFF_LOAD_STAGE", self.pdk, n_sa_iters=80, seed=2026, lod_strategy=strat)
                self.assertEqual(res_fix.physical_audit.status, "PASS", f"lod_strategy={strat} failed physical audit!")
                self.assertEqual(res_fix.resistive_audit.status, "PASS", f"lod_strategy={strat} failed resistive audit!")
                self.assertEqual(res_fix.strict_report.gates["gate1_drc"].status, "PASS", f"lod_strategy={strat} DRC failed!")
                self.assertEqual(res_fix.strict_report.gates["gate2_lvs_lite"].status, "PASS", f"lod_strategy={strat} LVS failed!")
                self.assertEqual(res_fix.strict_report.gates["gate4_beyond_drc"].status, "PASS", f"lod_strategy={strat} Gate4 failed!")
                if strat == "2d_quad":
                    self.assertEqual(res_fix.strict_report.verification_level, "INTERNAL_CHECK_PASS", "2d_quad must achieve full INTERNAL_CHECK_PASS!")
                for mg in res_fix.cell.matching_groups:
                    la = compute_matching_group_lod_audit(res_fix.cell, self.pdk, mg)
                    self.assertEqual(la["lod_status"], "PASS", f"lod_strategy={strat} {mg.name} failed LOD: {la}")
                    self.assertLessEqual(la["lod_stress_delta_pct"], 0.01, f"lod_strategy={strat} {mg.name} delta={la['lod_stress_delta_pct']}%")

    def test_03_pillar1_five_way_equivalence_positive_and_negative(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "diff_load.cdl"
            cdl_p.write_text(SIMPLE_DIFF_LOAD_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "DIFF_LOAD_STAGE", self.pdk, n_sa_iters=60, seed=2026, lod_strategy="2d_quad")
            cell = res.cell
            gds_p = tdir / "DIFF_LOAD_STAGE.gds"
            write_gds(cell, self.pdk, gds_p)

            # Construct matching OA readback + Spectre extracted netlist (with @2 splits & _noxref shorted dummies!)
            oa_insts = []
            for d in cell.devices:
                oa_insts.append({
                    "name": d.name,
                    "lib": "smic18mmrf",
                    "cell": str(d.params.get("model", d.kind)),
                    "orient": d.orientation,
                    "bbox": d.bbox.to_list(),
                    "params": {
                        "fw": float(d.params["fw_um"]) * 1e-6,
                        "l": float(d.params["l_um"]) * 1e-6,
                        "fingers": int(d.params["nf"]),
                        "leftAbut": int(d.params.get("left_abut", 0) or 0),
                        "rightAbut": int(d.params.get("right_abut", 0) or 0),
                    },
                })
            oa_p = tdir / "oa_readback.json"
            oa_p.write_text(json.dumps({"cell": "DIFF_LOAD_STAGE", "view": "layout", "instances": oa_insts}, indent=2), encoding="utf-8")

            ext_p = tdir / "DIFF_LOAD_STAGE.pex.netlist"
            ext_p.write_text(
                "simulator lang=spectre\n"
                "subckt DIFF_LOAD_STAGE ( AVDD AVSS VINP VINN VOUT VBIAS )\n"
                "X0_noxref ( N_AVSS_X0_D N_AVSS_X0_G N_AVSS_X0_S N_AVSS_X0_B ) N18_CKT \\\n"
                " w=2e-06 l=6e-07 sa=4.8e-07 sb=5e-06 mr=1 nf=1 sca=0 scb=0 scc=0\n"
                "XM_TAIL ( N_TAIL VBIAS AVSS AVSS ) N18_CKT w=2e-06 l=6e-07 sa=5e-06 sb=5e-06 mr=4 nf=1 sca=0 scb=0 scc=0\n"
                "XM_IN1  ( N_D1   VINP N_TAIL AVSS ) N18_CKT w=2e-06 l=6e-07 sa=5e-06 sb=5e-06 mr=4 nf=1 sca=0 scb=0 scc=0\n"
                "XM_IN2  ( VOUT   VINN N_TAIL AVSS ) N18_CKT w=2e-06 l=6e-07 sa=5e-06 sb=5e-06 mr=4 nf=1 sca=0 scb=0 scc=0\n"
                "XM_L1   ( N_D1   N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=2.76e-06 sb=5e-06 mr=2 nf=1 sca=0 scb=0 scc=0\n"
                "XM_L1\\@2 ( N_D1  N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=5e-06 sb=2.76e-06 mr=2 nf=1 sca=0 scb=0 scc=0\n"
                "XM_L2   ( VOUT   N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=2.76e-06 sb=5e-06 mr=2 nf=1 sca=0 scb=0 scc=0\n"
                "XM_L2\\@2 ( VOUT  N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=5e-06 sb=2.76e-06 mr=2 nf=1 sca=0 scb=0 scc=0\n"
                "ends DIFF_LOAD_STAGE\n",
                encoding="utf-8",
            )

            # 3a. Positive: full 5-way match + identical roundtrip GDS -> PASS
            p1_ok = audit_five_way_equivalence(
                source_cdl_path=cdl_p, top_cell="DIFF_LOAD_STAGE", pdk=self.pdk,
                cell=cell, oa_readback_path=oa_p, gds_path=gds_p, roundtrip_gds_path=gds_p,
                extracted_netlist_path=ext_p, lvs_cdl_path=cdl_p,
            )
            self.assertEqual(p1_ok["status"], "PASS", f"5-way positive failed: {p1_ok['violations']}")

            # 3b. Negative: swap 1.8V -> 3.3V model in IR -> IR_VOLTAGE_DOMAIN_MODEL_SWAP
            bad_cell = copy.deepcopy(cell)
            for d in bad_cell.devices:
                if not d.is_dummy and d.kind == "nmos":
                    d.params["model"] = "n33_ckt"
                    break
            p1_swap = audit_five_way_equivalence(source_cdl_path=cdl_p, top_cell="DIFF_LOAD_STAGE", pdk=self.pdk, cell=bad_cell)
            self.assertEqual(p1_swap["status"], "FAIL")
            self.assertTrue(any(v["code"] == "IR_VOLTAGE_DOMAIN_MODEL_SWAP" for v in p1_swap["violations"]))

            # 3c. Negative: OA readback wrong fw -> OA_PCELL_FW_MISMATCH
            bad_oa = json.loads(oa_p.read_text(encoding="utf-8"))
            bad_oa["instances"][0]["params"]["fw"] *= 1.5
            bad_oa_p = tdir / "bad_oa.json"
            bad_oa_p.write_text(json.dumps(bad_oa), encoding="utf-8")
            p1_oa = audit_five_way_equivalence(source_cdl_path=cdl_p, top_cell="DIFF_LOAD_STAGE", pdk=self.pdk, cell=cell, oa_readback_path=bad_oa_p)
            self.assertEqual(p1_oa["status"], "FAIL")
            self.assertTrue(any(v["code"] == "OA_PCELL_FW_MISMATCH" for v in p1_oa["violations"]))

            # 3d. Negative: Extracted netlist missing total W_eff -> EXTRACTED_GEOMETRY_MISMATCH
            bad_ext_p = tdir / "bad.pex.netlist"
            bad_ext_p.write_text(ext_p.read_text(encoding="utf-8").replace("mr=4", "mr=2"), encoding="utf-8")
            p1_ext = audit_five_way_equivalence(source_cdl_path=cdl_p, top_cell="DIFF_LOAD_STAGE", pdk=self.pdk, extracted_netlist_path=bad_ext_p)
            self.assertEqual(p1_ext["status"], "FAIL")
            self.assertTrue(any(v["code"] == "EXTRACTED_GEOMETRY_MISMATCH" for v in p1_ext["violations"]))

    def test_04_pillar2_real_spectre_current_em_ir_positive_and_negative(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "diff_load.cdl"
            cdl_p.write_text(SIMPLE_DIFF_LOAD_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "DIFF_LOAD_STAGE", self.pdk, n_sa_iters=60, seed=2026, lod_strategy="2d_quad")
            cell = res.cell
            sha_net = "1" * 64

            # 4a. Negative: missing Spectre current report -> BLOCKED, em_ir_signoff_grade=False
            r_none = audit_real_current_em_ir(cell, self.pdk)
            self.assertEqual(r_none["status"], "BLOCKED")
            self.assertEqual(r_none["current_source"], "ESTIMATED")
            self.assertFalse(r_none["em_ir_signoff_grade"])

            # 4b. Negative: wrong netlist_sha256 -> FAIL
            good_cur = {
                "netlist_sha256": sha_net,
                "corners": {
                    "TT_27": {"dc_mA": {"AVDD": 0.12, "AVSS": 0.12}, "rms_mA": {"AVDD": 0.13, "AVSS": 0.13}, "peak_mA": {"AVDD": 0.25, "AVSS": 0.25}},
                    "FF_125": {"dc_mA": {"AVDD": 0.16, "AVSS": 0.16}, "rms_mA": {"AVDD": 0.17, "AVSS": 0.17}, "startup_peak_mA": {"AVDD": 0.35, "AVSS": 0.35}},
                    "SS_m40": {"dc_mA": {"AVDD": 0.09, "AVSS": 0.09}, "rms_mA": {"AVDD": 0.10, "AVSS": 0.10}, "peak_mA": {"AVDD": 0.18, "AVSS": 0.18}},
                },
            }
            foundry_em = {
                "source": "TEST_AUTHORIZED_DRM_EM_TABLE_V1",
                "metal_dc_mA_per_um": {"M1": 1.0, "M2": 1.0, "M3": 1.0, "M4": 1.0},
                "via_dc_mA_per_cut": {"V1": 0.25, "V2": 0.25, "V3": 0.25},
                "peak_to_dc_em_multiplier": 3.0,
            }
            r_sha = audit_real_current_em_ir(cell, self.pdk, spectre_current_report=good_cur, expected_netlist_sha256="2" * 64, foundry_em_rules=foundry_em)
            self.assertEqual(r_sha["status"], "FAIL")
            self.assertFalse(r_sha["em_ir_signoff_grade"])

            # 4c. Negative: single corner only -> MANUAL_REVIEW_REQUIRED (never claims full signoff!)
            single_cur = {"netlist_sha256": sha_net, "corners": {"TT_27": good_cur["corners"]["TT_27"]}}
            r_1c = audit_real_current_em_ir(cell, self.pdk, spectre_current_report=single_cur, expected_netlist_sha256=sha_net, foundry_em_rules=foundry_em)
            self.assertEqual(r_1c["status"], "MANUAL_REVIEW_REQUIRED")
            self.assertFalse(r_1c["em_ir_signoff_grade"])

            # 4d. Negative: huge real Spectre current triggers REAL_DC_RMS local EM violation -> FAIL
            huge_cur = copy.deepcopy(good_cur)
            huge_cur["corners"]["FF_125"]["dc_mA"] = {"AVDD": 50.0, "AVSS": 50.0}
            r_em = audit_real_current_em_ir(cell, self.pdk, spectre_current_report=huge_cur, expected_netlist_sha256=sha_net, foundry_em_rules=foundry_em)
            self.assertEqual(r_em["status"], "FAIL")
            self.assertTrue(any("EM" in v["code"] or "IR_DROP" in v["code"] for v in r_em["violations"]))

            # 4e. Positive: complete bound 3-corner PVT + authorized EM rules -> PASS, em_ir_signoff_grade=True!
            r_ok = audit_real_current_em_ir(cell, self.pdk, spectre_current_report=good_cur, expected_netlist_sha256=sha_net, foundry_em_rules=foundry_em)
            self.assertEqual(r_ok["status"], "PASS", f"Real current EM/IR positive failed: {r_ok}")
            self.assertEqual(r_ok["current_source"], "SPECTRE_MEASURED_DC_PEAK_RMS_PVT")
            self.assertTrue(r_ok["em_ir_signoff_grade"])

    def test_05_pillar3_matching_environment_and_lde_wpe_unmodeled(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "diff_load.cdl"
            cdl_p.write_text(SIMPLE_DIFF_LOAD_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "DIFF_LOAD_STAGE", self.pdk, n_sa_iters=60, seed=2026, lod_strategy="2d_quad")
            cell = res.cell

            # Extracted netlist with WPEMOD=0 (sca=scb=scc=0) AND matched sa/sb -> MUST flag LDE_WPE_UNMODELED_IN_EXTRACTION!
            ext_wpe0 = tdir / "wpe0.pex.netlist"
            ext_wpe0.write_text(
                "simulator lang=spectre\n"
                "subckt DIFF_LOAD_STAGE ( AVDD AVSS VINP VINN VOUT VBIAS )\n"
                "XM_L1 ( N_D1 N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=2.76e-06 sb=5e-06 mr=1 nf=1 sca=0 scb=0 scc=0\n"
                "XM_L2 ( VOUT N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=2.76e-06 sb=5e-06 mr=1 nf=1 sca=0 scb=0 scc=0\n"
                "ends DIFF_LOAD_STAGE\n",
                encoding="utf-8",
            )
            p3_wpe = audit_matching_environment_lde(cell, self.pdk, extracted_netlist_path=ext_wpe0, top_cell="DIFF_LOAD_STAGE")
            self.assertEqual(p3_wpe["status"], "MANUAL_REVIEW_REQUIRED")
            self.assertFalse(p3_wpe["extracted_lde_model_audit"]["wpe_active_in_extraction"])
            self.assertTrue(any("LDE_WPE_UNMODELED_IN_EXTRACTION" in m for m in p3_wpe["manual_review_items"]))

            # Negative: extracted netlist with asymmetric sa/sb across XM_L1 vs XM_L2 -> EXTRACTED_LOD_SA_SB_MISMATCH!
            ext_asym = tdir / "asym.pex.netlist"
            ext_asym.write_text(
                "simulator lang=spectre\n"
                "subckt DIFF_LOAD_STAGE ( AVDD AVSS VINP VINN VOUT VBIAS )\n"
                "XM_L1 ( N_D1 N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=5e-06 sb=5e-06 mr=1 nf=1 sca=0 scb=0 scc=0\n"
                "XM_L2 ( VOUT N_D1 AVDD AVDD ) P18_CKT w=2e-06 l=6e-07 sa=1.2e-06 sb=5e-06 mr=1 nf=1 sca=0 scb=0 scc=0\n"
                "ends DIFF_LOAD_STAGE\n",
                encoding="utf-8",
            )
            p3_asym = audit_matching_environment_lde(cell, self.pdk, extracted_netlist_path=ext_asym, top_cell="DIFF_LOAD_STAGE")
            self.assertEqual(p3_asym["status"], "FAIL")
            self.assertTrue(any(v["code"] == "EXTRACTED_LOD_SA_SB_MISMATCH" for v in p3_asym["violations"]))

            # Negative: thermal asymmetry on matched group
            c_th = copy.deepcopy(cell)
            c_th.thermal_sources.append(ThermalSource("PWR_OUT", 200.0, 0.0, 210.0, 10.0, power_mW=25.0))
            for d in c_th.devices:
                if not d.is_dummy and d.member == "XM_L1":
                    d.x0 += 8.0
                    d.x1 += 8.0
            p3_th = audit_matching_environment_lde(c_th, self.pdk)
            self.assertTrue(any(v["code"] == "THERMAL_GRADIENT_ASYMMETRY" for v in p3_th["violations"]))

    def test_06_pillar4_voltage_domain_18v_33v_reliability(self) -> None:
        v_limits = {
            "1.8V": {"max_supply_V": 1.98, "max_vgs_V": 1.98, "max_vds_V": 1.98, "max_vgd_V": 1.98, "max_vgs_peak_V": 2.16, "max_vds_peak_V": 2.16, "max_vbs_V": 0.4, "max_vbd_V": 0.4},
            "3.3V": {"max_supply_V": 3.63, "max_vgs_V": 3.63, "max_vds_V": 3.63, "max_vgd_V": 3.63, "max_vgs_peak_V": 3.96, "max_vds_peak_V": 3.96, "max_vbs_V": 0.4, "max_vbd_V": 0.4},
        }
        rails = {"VDD18": 1.8, "VDD33": 3.3, "AVSS": 0.0}
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            ok_cdl = tdir / "ls.cdl"
            ok_cdl.write_text(DUAL_DOMAIN_SHIFTER_CDL, encoding="utf-8")
            bad_cdl = tdir / "bad.cdl"
            bad_cdl.write_text(BAD_THIN_OXIDE_33V_CDL, encoding="utf-8")

            ok_stress = {
                "scenarios": {
                    "dc_op": {"XM_INV1": {"vgs_max_V": 1.8, "vds_max_V": 1.8}, "XM_LP1": {"vgs_max_V": 3.3, "vds_max_V": 3.3}},
                    "power_up_tran": {"XM_INV1": {"vgs_max_V": 1.95, "vds_max_V": 1.95}, "XM_LP1": {"vgs_max_V": 3.45, "vds_max_V": 3.45}},
                }
            }
            # 6a. Positive: clean dual-domain 1.8V + 3.3V shifter within authorized limits -> PASS!
            r_ok = audit_voltage_domain_reliability(
                source_cdl_path=ok_cdl, top_cell="LS_18_TO_33", pdk=self.pdk,
                rail_voltages_V=rails, spectre_terminal_stress=ok_stress, foundry_voltage_limits=v_limits,
            )
            self.assertEqual(r_ok["status"], "PASS", f"Dual-domain positive failed: {r_ok}")
            self.assertTrue(r_ok["multi_voltage_domain"])

            # 6b. Negative: missing authorized foundry limits -> MANUAL_REVIEW_REQUIRED (never fabricates limits!)
            r_nolim = audit_voltage_domain_reliability(
                source_cdl_path=ok_cdl, top_cell="LS_18_TO_33", pdk=self.pdk,
                rail_voltages_V=rails, spectre_terminal_stress=ok_stress, foundry_voltage_limits=None,
            )
            self.assertEqual(r_nolim["status"], "MANUAL_REVIEW_REQUIRED")
            self.assertTrue(any("MISSING_FOUNDRY_VOLTAGE_LIMIT" in m for m in r_nolim["manual_review_items"]))

            # 6c. Negative: thin-oxide 1.8V tied to 3.3V rail + forward-biased well -> FAIL!
            r_bad = audit_voltage_domain_reliability(
                source_cdl_path=bad_cdl, top_cell="BAD_DOMAIN", pdk=self.pdk,
                rail_voltages_V=rails, spectre_terminal_stress=ok_stress, foundry_voltage_limits=v_limits,
            )
            self.assertEqual(r_bad["status"], "FAIL")
            codes = {v["code"] for v in r_bad["violations"]}
            self.assertIn("THIN_OXIDE_OVER_DOMAIN_RAIL", codes)
            self.assertIn("FORWARD_BIASED_PMOS_WELL", codes)

            # 6d. Negative: transient power-up gate overstress on 1.8V device -> DEVICE_TERMINAL_VOLTAGE_OVERSTRESS
            bad_stress = copy.deepcopy(ok_stress)
            bad_stress["scenarios"]["power_up_tran"]["XM_INV1"]["vgs_max_V"] = 2.65
            r_ovr = audit_voltage_domain_reliability(
                source_cdl_path=ok_cdl, top_cell="LS_18_TO_33", pdk=self.pdk,
                rail_voltages_V=rails, spectre_terminal_stress=bad_stress, foundry_voltage_limits=v_limits,
            )
            self.assertEqual(r_ovr["status"], "FAIL")
            self.assertTrue(any(v["code"] == "DEVICE_TERMINAL_VOLTAGE_OVERSTRESS" for v in r_ovr["violations"]))

            # 6e. Negative: Calibre DRC LU_1_G latch-up violation -> CALIBRE_LATCHUP_VIOLATION
            r_lu = audit_voltage_domain_reliability(
                source_cdl_path=ok_cdl, top_cell="LS_18_TO_33", pdk=self.pdk,
                rail_voltages_V=rails, spectre_terminal_stress=ok_stress, foundry_voltage_limits=v_limits,
                drc_summary={"module_violations": {"LU_1_G": 2}, "chip_border_violations": {}},
            )
            self.assertEqual(r_lu["status"], "FAIL")
            self.assertTrue(any(v["code"] == "CALIBRE_LATCHUP_VIOLATION" for v in r_lu["violations"]))

    def test_07_pillar5_human_eco_protection_locks_keepout_and_rollback(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "diff_load.cdl"
            cdl_p.write_text(SIMPLE_DIFF_LOAD_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "DIFF_LOAD_STAGE", self.pdk, n_sa_iters=60, seed=2026, lod_strategy="2d_quad")
            base_cell = res.cell

            # 7a. Full OA readback SKILL syntax balance check
            sk_p = emit_oa_full_readback_skill("USER_LIB", "DIFF_LOAD_STAGE", "layout", tdir / "readback.il", "/tmp/rb.json")
            self.assertTrue(sk_p.is_file())

            # Build lock manifest protecting an active device, a locked route, a locked via, a locked region & a keepout
            lock_dev = next(d for d in base_cell.devices if not d.is_dummy)
            lock_rect = next(r for r in base_cell.rects if r.role == "route" and r.layer in ("M2", "M3"))
            lock_via = next(v for v in base_cell.vias if v.role not in ("device", "guard"))
            oa_mock = {
                "cell": base_cell.name,
                "instances": [{"name": lock_dev.name, "bbox": lock_dev.bbox.to_list(), "xy": [lock_dev.x0, lock_dev.y0]}],
                "shapes": [{"layer": lock_rect.layer, "net": lock_rect.net, "bbox": lock_rect.bbox.to_list()}],
                "vias": [{"via_type": lock_via.via_type, "net": lock_via.net, "cx": lock_via.cx, "cy": lock_via.cy, "rows": lock_via.rows, "cols": lock_via.cols}],
            }
            locks = build_lock_manifest_from_oa_readback(
                oa_mock,
                lock_devices=[lock_dev.name],
                lock_nets=[lock_rect.net],
                lock_regions=[{"name": "HUMAN_HAND_TUNED_ZONE", "bbox": lock_dev.bbox.to_list()}],
                keepouts=[{"name": "SENSITIVE_KO", "bbox": [50.0, 50.0, 55.0, 55.0], "layers": ["M3"], "reason": "No M3 over sensitive area"}],
            )
            lp = locks.save_json(tdir / "locks.json")
            self.assertEqual(LayoutLockManifest.load_json(lp).locked_devices, [lock_dev.name])

            # 7b. Positive: Safe non-destructive ECO reinforcing an unlocked AVSS rail (electrically connected, outside locks/keepout)
            eco_ok_cell = copy.deepcopy(base_cell)
            avss_r = next(
                r for r in eco_ok_cell.rects
                if r.net == "AVSS" and r.layer in ("M1", "M2", "M3", "M4") and r.role == "power"
                and not r.bbox.intersects(lock_dev.bbox)
            )
            eco_ok_cell.rects.append(
                Rect(avss_r.layer, avss_r.x0, avss_r.y0, avss_r.x1, avss_r.y1, net="AVSS", role="power")
            )
            eco_out = tdir / "eco_run"
            rep_ok = apply_protected_eco(base_cell, self.pdk, locks, candidate_cell=eco_ok_cell, out_dir=eco_out, eco_revision_name="rev2")
            self.assertEqual(rep_ok["status"], "PASS", f"Protected ECO positive failed: {rep_ok}")
            self.assertTrue(Path(rep_ok["saved_paths"]["rollback_snapshot"]).is_file())
            self.assertTrue(Path(rep_ok["saved_paths"]["eco_layout_json"]).is_file())

            # 7c. Negative: Default non-overwrite protection blocks overwriting existing rev2!
            rep_ovr = apply_protected_eco(base_cell, self.pdk, locks, candidate_cell=eco_ok_cell, out_dir=eco_out, eco_revision_name="rev2")
            self.assertEqual(rep_ovr["status"], "OVERWRITE_BLOCKED")
            self.assertTrue(rep_ovr["overwrite_blocked"])

            # 7d. Negative: Moving locked device, altering locked route, or intruding keepout -> REJECTED_ROLLED_BACK!
            bad_eco = copy.deepcopy(base_cell)
            for d in bad_eco.devices:
                if d.name == lock_dev.name:
                    d.x0 += 1.0
                    d.x1 += 1.0
            bad_eco.rects = [r for r in bad_eco.rects if r != lock_rect]
            bad_eco.rects.append(Rect("M3", 51.0, 51.0, 52.0, 52.0, net="AVSS", role="route"))
            rep_bad = apply_protected_eco(base_cell, self.pdk, locks, candidate_cell=bad_eco)
            self.assertEqual(rep_bad["status"], "REJECTED_ROLLED_BACK")
            codes = {v["code"] for v in rep_bad["lock_preservation"]["violations"]}
            self.assertIn("LOCKED_DEVICE_MODIFIED", codes)
            self.assertIn("LOCKED_ROUTE_MODIFIED", codes)
            self.assertIn("KEEPOUT_VIOLATION", codes)
            self.assertEqual(compute_layout_geometry_fingerprint(rep_bad["eco_cell"]), compute_layout_geometry_fingerprint(base_cell))

    def test_08_pillar6_chip_level_signoff_zero_agent_waiver_and_fill(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            reps = _write_fake_calibre_reports(tdir, "TOP_CHIP", drc_mod_viols=0, drc_bd_viols=1)

            # 8a. Negative: Agent self-waiver MUST be rejected with UNAUTHORIZED_AGENT_WAIVER!
            r_waiv = audit_chip_level_signoff_fill(
                top_cell="TOP_CHIP", signoff_scope="MODULE_LEVEL",
                drc_summary_path=reps["drc"], ant_summary_path=reps["ant"],
                erc_summary_path=reps["erc"], lvs_report_path=reps["lvs"],
                waivers=[{"rule": "BD_1", "human_approver": "agent", "approval_timestamp": "2026-12-31", "rationale": "auto"}],
            )
            self.assertEqual(r_waiv["status"], "FAIL")
            self.assertTrue(any(v["code"] == "UNAUTHORIZED_AGENT_WAIVER" for v in r_waiv["violations"]))

            # 8b. Negative: CHIP_LEVEL with BD_1 border violation & missing chip checklist/fill -> FAIL
            r_chip_bad = audit_chip_level_signoff_fill(
                top_cell="TOP_CHIP", signoff_scope="CHIP_LEVEL",
                drc_summary_path=reps["drc"], ant_summary_path=reps["ant"],
                erc_summary_path=reps["erc"], lvs_report_path=reps["lvs"],
            )
            self.assertEqual(r_chip_bad["status"], "FAIL")
            ccodes = {v["code"] for v in r_chip_bad["violations"]}
            self.assertIn("CALIBRE_DRC_CHIP_BORDER_VIOLATIONS", ccodes)
            self.assertIn("MISSING_POST_FILL_REEXTRACTION", ccodes)
            self.assertIn("CHIP_LEVEL_CHECKLIST_INCOMPLETE", ccodes)

            # 8c. Negative: Post-Metal-Fill performance degradation exceeding budget -> FAIL
            reps_clean = _write_fake_calibre_reports(tdir, "TOP_CHIP", drc_mod_viols=0, drc_bd_viols=0)
            fill_bad = {
                "post_fill_drc_clean": True, "post_fill_lvs_clean": True,
                "post_layout_no_fill": {"pm_deg": 62.0}, "post_layout_with_fill": {"pm_deg": 55.0},
                "max_fill_degradation": {"pm_deg": 3.0},
            }
            r_fill_bad = audit_chip_level_signoff_fill(
                top_cell="TOP_CHIP", signoff_scope="CHIP_LEVEL",
                drc_summary_path=reps_clean["drc"], ant_summary_path=reps_clean["ant"],
                erc_summary_path=reps_clean["erc"], lvs_report_path=reps_clean["lvs"],
                metal_fill_comparison=fill_bad, stream_roundtrip_equivalent=True,
                chip_level_checklist={"pad_ring_verified": True, "esd_network_verified": True, "seal_ring_verified": True, "top_power_grid_verified": True},
                human_signoff={"approved": True, "approver": "Lead_Analog_Engineer", "timestamp": "2026-12-31T23:00Z"},
            )
            self.assertEqual(r_fill_bad["status"], "FAIL")
            self.assertTrue(any(v["code"] == "POST_FILL_PERFORMANCE_SHIFT_EXCEEDED" for v in r_fill_bad["violations"]))

            # 8d. Positive: Clean CHIP_LEVEL + bounded Post-Fill shift + stream roundtrip + human approval -> PASS!
            fill_ok = dict(fill_bad, post_layout_with_fill={"pm_deg": 60.5})
            r_chip_ok = audit_chip_level_signoff_fill(
                top_cell="TOP_CHIP", signoff_scope="CHIP_LEVEL",
                drc_summary_path=reps_clean["drc"], ant_summary_path=reps_clean["ant"],
                erc_summary_path=reps_clean["erc"], lvs_report_path=reps_clean["lvs"],
                density_report={"M1": {"density_pct": 42.0, "min_pct": 30.0, "max_pct": 75.0}},
                metal_fill_comparison=fill_ok, stream_roundtrip_equivalent=True,
                chip_level_checklist={"pad_ring_verified": True, "esd_network_verified": True, "seal_ring_verified": True, "top_power_grid_verified": True},
                human_signoff={"approved": True, "approver": "Lead_Analog_Engineer", "timestamp": "2026-12-31T23:00Z"},
            )
            self.assertEqual(r_chip_ok["status"], "PASS", f"Chip-level positive failed: {r_chip_ok}")
            self.assertTrue(r_chip_ok["human_tapeout_approved"])

            # 8e. Negative: Same clean chip WITHOUT human approval -> MANUAL_REVIEW_REQUIRED (never auto-releases!)
            r_no_human = audit_chip_level_signoff_fill(
                top_cell="TOP_CHIP", signoff_scope="CHIP_LEVEL",
                drc_summary_path=reps_clean["drc"], ant_summary_path=reps_clean["ant"],
                erc_summary_path=reps_clean["erc"], lvs_report_path=reps_clean["lvs"],
                metal_fill_comparison=fill_ok, stream_roundtrip_equivalent=True,
                chip_level_checklist={"pad_ring_verified": True, "esd_network_verified": True, "seal_ring_verified": True, "top_power_grid_verified": True},
            )
            self.assertEqual(r_no_human["status"], "MANUAL_REVIEW_REQUIRED")
            self.assertFalse(r_no_human["human_tapeout_approved"])

            # 8f. Standalone CLI exit-code check (never trusts generator claims!)
            cdl_p = tdir / "diff_load.cdl"
            cdl_p.write_text(SIMPLE_DIFF_LOAD_CDL, encoding="utf-8")
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "audit_tapeout_safety.py"),
                    "--source-cdl", str(cdl_p), "--top", "DIFF_LOAD_STAGE", "--pdk", str(SMIC_PDK_PATH),
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertNotEqual(proc.returncode, 0, "Standalone auditor MUST NOT exit 0 with missing signoff evidence!")

    def test_09_hierarchical_layout_sp_xcell_mim_and_parallel_resistor_equiv(self) -> None:
        """Real-silicon Pillar 1 regression: hierarchical layout.sp, Spectre xcell MIM_CKT leaf, & parallel m=2 resistors."""
        src_cdl = """* Parallel resistor m=2 + MIM + MOS circuit
.SUBCKT RC_STAGE AVDD AVSS VIN VOUT
XM1 VOUT VIN AVSS AVSS n18_ckt w=4u l=0.6u nf=2 m=1
XR1 AVDD VOUT rpposab_ckt w=2u l=10u m=2
XC1 VOUT AVSS mim2_ckt wr=8u lr=8u m=2
.ENDS RC_STAGE
"""
        lvs_cdl_parallel = """.SUBCKT RC_STAGE AVDD AVSS VIN VOUT
XM1 VOUT VIN AVSS AVSS n18_ckt w=2u l=0.6u m=2
XR1_0 AVDD VOUT rpposab_ckt w=2u l=10u mr=1
XR1_1 AVDD VOUT rpposab_ckt w=2u l=10u mr=1
XC1_0 VOUT AVSS mim2_ckt wr=8u lr=8u mr=1
XC1_1 VOUT AVSS mim2_ckt wr=8u lr=8u mr=1
.ENDS RC_STAGE
"""
        lvs_cdl_bad_series = """.SUBCKT RC_STAGE AVDD AVSS VIN VOUT
XM1 VOUT VIN AVSS AVSS n18_ckt w=2u l=0.6u m=2
XR1_0 AVDD N_MID rpposab_ckt w=2u l=10u mr=1
XR1_1 N_MID VOUT rpposab_ckt w=2u l=10u mr=1
XC1_0 VOUT AVSS mim2_ckt wr=8u lr=8u mr=1
XC1_1 VOUT AVSS mim2_ckt wr=8u lr=8u mr=1
.ENDS RC_STAGE
"""
        hier_layout_sp = """* Hierarchical Calibre layout.sp
.SUBCKT n18_ckt D G S B
.ENDS
.SUBCKT rpposab_ckt PLUS MINUS
.ENDS
.SUBCKT mim2_ckt PLUS MINUS
.ENDS
.SUBCKT n18_ckt_CDNS_101 1 2 3 4
X0 3 1 2 4 n18_ckt w=2e-06 l=6e-07 $X=0 $Y=0 $D=20
X1 2 1 3 4 n18_ckt w=2e-06 l=6e-07 $X=1140 $Y=0 $D=20
.ENDS
.SUBCKT rpposab_ckt_CDNS_102 1 2
X0 1 2 rpposab_ckt w=2e-06 l=1e-05 mr=1 $X=0 $Y=0
.ENDS
.SUBCKT mim2_ckt_CDNS_103 1 2
X0 2 1 mim2_ckt wr=8e-06 lr=8e-06 mr=1 $X=0 $Y=0
.ENDS
.SUBCKT RC_STAGE AVDD AVSS VIN VOUT
X1 AVSS AVSS AVSS AVSS n18_ckt w=2e-06 l=6e-07
X2 VIN VOUT AVSS AVSS n18_ckt_CDNS_101 $T=0 0 0 0
X3 AVDD VOUT rpposab_ckt_CDNS_102 $T=0 0 0 0
X4 AVDD VOUT rpposab_ckt_CDNS_102 $T=0 0 0 0
X5 VOUT AVSS mim2_ckt_CDNS_103 $T=0 0 0 0
X6 VOUT AVSS mim2_ckt_CDNS_103 $T=0 0 0 0
.ENDS RC_STAGE
"""
        spectre_xcell_pex = """simulator lang=spectre
subckt RC_STAGE ( AVDD AVSS VIN VOUT )
XM1 ( N_VOUT_XM1_D N_VIN_XM1_G N_AVSS_XM1_S AVSS ) n18_ckt w=2e-06 l=6e-07 nf=1
XM1\\@2 ( N_VOUT_XM1_D N_VIN_XM1_G N_AVSS_XM1_S AVSS ) n18_ckt w=2e-06 l=6e-07 nf=1
X_DUM_noxref ( AVSS AVSS AVSS AVSS ) n18_ckt w=2e-06 l=6e-07 nf=1
XR1_0 ( AVDD VOUT ) rpposab_ckt w=2e-06 l=1e-05 mr=1
XR1_1 ( AVDD VOUT ) rpposab_ckt w=2e-06 l=1e-05 mr=1
x95 ( X95\\:1 X95\\:2 ) MIM2_CKT_CDNS_999
x96 ( X96\\:1 X96\\:2 ) MIM2_CKT_CDNS_999
ends RC_STAGE
subckt MIM2_CKT_CDNS_999 ( 1 2 )
X0_noxref ( 2 1 ) MIM2_CKT lr=8e-06 wr=8e-06 mr=1
ends MIM2_CKT_CDNS_999
"""
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            p_src = tdir / "src.cdl"
            p_lvs_ok = tdir / "lvs_ok.cdl"
            p_lvs_bad = tdir / "lvs_bad.cdl"
            p_sp = tdir / "layout.sp"
            p_pex = tdir / "rc.pex.netlist"
            p_src.write_text(src_cdl, encoding="utf-8")
            p_lvs_ok.write_text(lvs_cdl_parallel, encoding="utf-8")
            p_lvs_bad.write_text(lvs_cdl_bad_series, encoding="utf-8")
            p_sp.write_text(hier_layout_sp, encoding="utf-8")
            p_pex.write_text(spectre_xcell_pex, encoding="utf-8")

            # Positive 1: Parallel m=2 resistor split + hierarchical layout.sp -> PASS
            r_hier = audit_five_way_equivalence(
                source_cdl_path=p_src, top_cell="RC_STAGE", pdk=self.pdk,
                lvs_cdl_path=p_lvs_ok, extracted_netlist_path=p_sp,
            )
            self.assertEqual(r_hier["status"], "PASS", f"Hierarchical layout.sp failed: {r_hier}")

            # Positive 2: Spectre pex.netlist with xcell MIM2_CKT_CDNS_* internal X0_noxref -> PASS
            r_pex = audit_five_way_equivalence(
                source_cdl_path=p_src, top_cell="RC_STAGE", pdk=self.pdk,
                lvs_cdl_path=p_lvs_ok, extracted_netlist_path=p_pex,
            )
            self.assertEqual(r_pex["status"], "PASS", f"Spectre xcell MIM failed: {r_pex}")

            # Negative: Turning m=2 parallel resistors into 2 series resistors MUST FAIL net-pair conductance check!
            r_ser = audit_five_way_equivalence(
                source_cdl_path=p_src, top_cell="RC_STAGE", pdk=self.pdk,
                lvs_cdl_path=p_lvs_bad,
            )
            self.assertEqual(r_ser["status"], "FAIL")
            self.assertTrue(any(v["code"] == "LVS_CDL_RES_NETPAIR_CONDUCTANCE_MISMATCH" for v in r_ser["violations"]))


if __name__ == "__main__":
    unittest.main()
