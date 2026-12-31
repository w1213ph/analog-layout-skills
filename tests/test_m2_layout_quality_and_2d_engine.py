"""M2 Layout Quality, Inspection Views, Unified Metrics, 2D Constraint-Driven Array Engine & Calibration Tests."""

from __future__ import annotations

import copy
import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from als.engines.auto_synthesizer import (
    _compute_coupling_proximity_proxies,
    _evaluate_cleanup_degradation,
    cleanup_routing_geometry,
    extract_final_per_net_metrics,
    resolve_optimization_strategies,
    synthesize_from_cdl,
)
from als.pex_diff import audit_pex_capacitance, load_cap_matrix, parse_calibre_pxi_capacitance
from als.gds_writer import write_gds
from als.ir import LayoutCell, compute_layout_geometry_fingerprint
from als.pdk import load_pdk
from als.plan_checker import init_plan_draft, parse_cdl_subckt
from als.primitives import add_mos_unit, merge_contiguous_implants, mos_unit_footprint
from als.project_verifier import verify_project
from als.renderer import render_inspection_suite, render_svg
from als.verifier import sha256_file, verify_layout
from als.virtuoso_emitter import check_skill_paren_balance, compute_skill_hashes, emit_virtuoso_skill
from als.virtuoso_runner import build_external_signoff_ledger, emit_layered_capture_skill

ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK_PATH = ROOT / "profiles" / "smic18mmrf.json"

OTA5_CDL = """\
.subckt OTA5 VINP VINN VOUT VBIAS AVDD AVSS
XM1 ND VINP NT AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM2 VOUT VINN NT AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM3 ND ND AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM4 VOUT ND AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM5 NT VBIAS AVSS AVSS n18_ckt w=4u l=0.5u nf=2 m=2
.ends OTA5
"""

BETA_MULT_CDL = """\
.subckt BETA_MULT AVDD AVSS VBIAS_P VBIAS_N
XM1 N_L VBIAS_P AVDD AVDD p18_ckt w=6u l=1u nf=2 m=2
XM2 VBIAS_P VBIAS_P AVDD AVDD p18_ckt w=6u l=1u nf=2 m=2
XM3 N_L VBIAS_N AVSS AVSS n18_ckt w=4u l=1u nf=2 m=1
XM4 VBIAS_N VBIAS_N N_R AVSS n18_ckt w=4u l=1u nf=2 m=4
XR1 N_R AVSS rpposab_ckt w=2u l=10u m=4
.ends BETA_MULT
"""

# Brand-new unseen synthetic 2D-plan circuit (completely custom subckt/inst/net names!)
# Proves ZERO circuit-name hardcoding and ZERO Example 06 build.py coordinate reuse!
UNSEEN_2D_SYNTH_CDL = """\
.SUBCKT SYNTH_RATIO_AMP VDD VSS INP INN OUT IREF
XQ_REF IREF IREF VDD VDD p18_ckt w=4u l=1u nf=1 m=2
XQ_T1  TAIL IREF VDD VDD p18_ckt w=4u l=1u nf=1 m=4
XQ_T2  OUT  IREF VDD VDD p18_ckt w=4u l=1u nf=1 m=6
XQ_P1  N_L  INP  TAIL VDD p18_ckt w=6u l=0.6u nf=2 m=2
XQ_P2  OUT  INN  TAIL VDD p18_ckt w=6u l=0.6u nf=2 m=2
XQ_N1  N_L  N_L  VSS  VSS n18_ckt w=4u l=0.6u nf=2 m=2
XQ_N2  OUT  N_L  VSS  VSS n18_ckt w=4u l=0.6u nf=2 m=2
XQ_DM0 VDD VDD VDD VDD p18_ckt w=4u l=1u nf=1 m=1
XQ_DM1 VDD VDD VDD VDD p18_ckt w=4u l=1u nf=1 m=1
XQ_DM2 VDD VDD VDD VDD p18_ckt w=4u l=1u nf=1 m=1
XQ_DM3 VDD VDD VDD VDD p18_ckt w=4u l=1u nf=1 m=1
XQ_DP0 VDD VDD VDD VDD p18_ckt w=6u l=0.6u nf=2 m=1
XQ_DP1 VDD VDD VDD VDD p18_ckt w=6u l=0.6u nf=2 m=1
XQ_DP2 VDD VDD VDD VDD p18_ckt w=6u l=0.6u nf=2 m=1
XQ_DP3 VDD VDD VDD VDD p18_ckt w=6u l=0.6u nf=2 m=1
XQ_DN0 VSS VSS VSS VSS n18_ckt w=4u l=0.6u nf=2 m=1
XQ_DN1 VSS VSS VSS VSS n18_ckt w=4u l=0.6u nf=2 m=1
XQ_DN2 VSS VSS VSS VSS n18_ckt w=4u l=0.6u nf=2 m=1
XQ_DN3 VSS VSS VSS VSS n18_ckt w=4u l=0.6u nf=2 m=1
.ENDS SYNTH_RATIO_AMP
"""


def _load_ex06():
    spec = importlib.util.spec_from_file_location(
        "ex06_m2_mod", ROOT / "examples" / "06-smic18mmrf-two-stage-miller-ota" / "build.py"
    )
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestM2LayoutQualityAnd2DEngine(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk = load_pdk(SMIC_PDK_PATH)
        cls.ex06_mod = _load_ex06()

    # ------------------------------------------------------------------
    # 1. MC Stats Legality (reject unrelated keys, missing dispersion, std < 0)
    # ------------------------------------------------------------------
    def test_01_mc_stats_legality_negative_and_positive(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = self.ex06_mod.emit_ota_cdl(tdir / "ota.cdl")
            intent_p, plan_p = self.ex06_mod.emit_ota_intent_and_plan(cdl_p, tdir / "intent.json", tdir / "plan.json")
            cell = self.ex06_mod.build_two_stage_miller_ota(SMIC_PDK_PATH)
            ir_p = cell.save_json(tdir / "ota.layout.json")
            gds_p = tdir / "ota.gds"
            svg_p = tdir / "ota.svg"
            write_gds(cell, self.pdk, gds_p)
            render_svg(cell, self.pdk, svg_p)

            top = "smic18mmrf_miller_ota"
            drc_p = tdir / "drc.sum"
            drc_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK M1_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            lvs_p = tdir / "lvs.rep"
            lvs_p.write_text(f"  CORRECT        {top}    {top}\n", encoding="utf-8")
            ant_p = tdir / "ant.sum"
            ant_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK ANT_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            erc_p = tdir / "erc.sum"
            erc_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK ERC_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            dens_p = tdir / "dens.sum"
            dens_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK DENS_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            net_p = tdir / "synth.pex"
            net_p.write_text("* SYNTH PEX\nR1 VINP n1 1.0\nC1 VOUT AVSS 12f\n", encoding="utf-8")
            reqs = json.loads(intent_p.read_text(encoding="utf-8"))["postsim_requirements"]
            rev_p = tdir / "review.json"
            rev_p.write_text(json.dumps({
                k: {
                    "reviewer": "m2_qa",
                    "timestamp": "2026-12-31T00:00:00Z",
                    "bound_layout_sha256": cell.sha256(),
                    "preview_sha256": sha256_file(svg_p),
                    "status": "PASS",
                }
                for k in ("visual_review", "human_approval")
            }), encoding="utf-8")

            def _check_mc(tag: str, mc_stats_obj: dict) -> dict:
                pp = tdir / f"{tag}_post.json"
                pp.write_text(json.dumps({
                    "overall": "PASS",
                    "corners": list(reqs["required_corners"]),
                    "temperatures": list(reqs["required_temperatures"]),
                    "mc_samples": int(reqs["min_mc_samples"]),
                    "mc_failed_samples": 0,
                    "mc_non_converged": 0,
                    "mc_stats": mc_stats_obj,
                    "extracted_netlist_path": str(net_p.resolve()),
                    "extracted_netlist_sha256": sha256_file(net_p),
                    "corner_results": {c: {m: 1.0 for m in reqs["required_metrics"]} for c in reqs["required_corners"]},
                    "metrics": [{"metric": m, "post": 1.0, "status": "PASS"} for m in reqs["required_metrics"]],
                }, indent=2), encoding="utf-8")
                mf = tdir / f"{tag}_mf.json"
                mf.write_text(json.dumps({
                    "run_id": f"m2_mc_{tag}",
                    "input_gds_sha256": sha256_file(gds_p),
                    "outputs": {
                        "calibre_drc": sha256_file(drc_p),
                        "calibre_lvs": sha256_file(lvs_p),
                        "calibre_antenna": sha256_file(ant_p),
                        "calibre_erc": sha256_file(erc_p),
                        "calibre_density": sha256_file(dens_p),
                        "pex_postsim": sha256_file(pp),
                    },
                }), encoding="utf-8")
                lp = tdir / f"{tag}_ledger.json"
                build_external_signoff_ledger(
                    ir_p, top,
                    drc_summary_path=drc_p, lvs_report_path=lvs_p,
                    antenna_summary_path=ant_p, erc_summary_path=erc_p, density_summary_path=dens_p,
                    pex_postsim_report_path=pp, gds_path=gds_p, cdl_path=cdl_p, lvs_cdl_path=cdl_p,
                    run_manifest_path=mf, out_path=lp,
                )
                return verify_project(
                    cdl_p, top, plan_p, ir_p, SMIC_PDK_PATH,
                    intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                    external_signoff_path=lp, review_signoff_path=rev_p,
                    mode="engineering", require_level="tapeout",
                )

            ok = _check_mc("ok", {"samples": int(reqs["min_mc_samples"]), "mean": 0.05, "std": 1.4})
            self.assertEqual(ok["status"], "TAPEOUT_READY", ok["errors"])
            self.assertEqual(ok["exit_code"], 0)

            for bad_tag, bad_obj in (
                ("unrelated_only", {"unrelated": 1.0}),
                ("samples_plus_unrelated", {"samples": int(reqs["min_mc_samples"]), "unrelated": 1.0}),
                ("neg_std", {"samples": int(reqs["min_mc_samples"]), "mean": 0.05, "std": -1.0}),
                ("nested_neg_sigma", {"vos_mv": {"samples": int(reqs["min_mc_samples"]), "mean": 0.1, "sigma": -0.5}}),
            ):
                res_b = _check_mc(bad_tag, bad_obj)
                self.assertNotEqual(res_b["exit_code"], 0, f"{bad_tag} MUST NOT reach TAPEOUT_READY!")
                self.assertEqual(res_b["status"], "FAIL", f"{bad_tag}: {res_b}")

    # ------------------------------------------------------------------
    # 2. Four Professional Inspection Views + Critical-Net Highlight + Virtuoso Capture SKILL
    # ------------------------------------------------------------------
    def test_02_four_inspection_views_and_virtuoso_capture_skill(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "OTA5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "OTA5", self.pdk, n_sa_iters=80, seed=2026)

            suite = render_inspection_suite(
                res.cell, self.pdk, tdir / "views",
                highlight_nets=["VINP", "VINN", "VOUT"],
            )
            for k in ("full", "front_end", "routing", "power_iso", "highlight"):
                self.assertIn(k, suite)
                p = Path(suite[k])
                self.assertTrue(p.is_file() and p.stat().st_size > 5000, f"View {k} missing/empty: {p}")

            cap_il = emit_layered_capture_skill(
                "TEST_ANALOG_LIB", "OTA5", tdir / "capture.il",
                out_dir="/tmp/als_test",
                highlight_nets=["VINP", "VINN", "VOUT"],
            )
            code = cap_il.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            for expected_tok in ("virtuoso_01_full.png", "virtuoso_02_devices_only.png", "virtuoso_03_m1_m3.png", "virtuoso_04_m4_m6_mim.png", "virtuoso_05_highlight_critical.png", "geAddNetProbe"):
                self.assertIn(expected_tok, code)

    # ------------------------------------------------------------------
    # 3. Unified Final-Geometry Metrics + Physical Deduplication + Beta Multiplier Ranking
    # ------------------------------------------------------------------
    def test_03_unified_final_metrics_dedup_and_beta_multiplier_ranking(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            bm_cdl = tdir / "BETA_MULT.cdl"
            bm_cdl.write_text(BETA_MULT_CDL, encoding="utf-8")
            res = synthesize_from_cdl(bm_cdl, "BETA_MULT", self.pdk, n_sa_iters=100, seed=2026)
            self.assertTrue(res.summary["overall_feasible"])
            # Candidate A (lower wire C, shorter wire L, fewer vias, lower EM) must beat C!
            self.assertEqual(res.selected_candidate, "CAND_A_SYMMETRIC_SPINE_WING")
            self.assertGreater(res.summary["final_total_via_cuts"], 0)
            self.assertGreater(res.summary["final_total_wire_length_um"], 0.0)
            self.assertGreaterEqual(res.summary["unique_physical_candidates"], 1)
            self.assertEqual(res.summary["geometry_fingerprint"], compute_layout_geometry_fingerprint(res.cell))
            # Verify unified extractor agrees with summary metrics exactly
            fgm = extract_final_per_net_metrics(res.cell, self.pdk)
            self.assertAlmostEqual(fgm["total_c_fF"], res.summary["final_wire_c_fF"], places=3)
            self.assertEqual(fgm["total_via_cuts"], res.summary["final_total_via_cuts"])
            # Verify L0-L3 constraint tiers are recorded with distinct source/applicability/severity
            tiers = res.summary.get("constraint_tiers", [])
            self.assertTrue(any(t["tier"] == "L0_HARD" for t in tiers))
            self.assertTrue(any(t["tier"] == "L2_SOFT_TRADEOFF" for t in tiers))

    # ------------------------------------------------------------------
    # 4. General Constraint-Driven 2D Matched Array Engine on Unseen Synthetic Circuit (ZERO Hardcoding!)
    # ------------------------------------------------------------------
    def test_04_general_2d_matched_array_unseen_synthetic_circuit(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "SYNTH_RATIO_AMP.cdl"
            cdl_p.write_text(UNSEEN_2D_SYNTH_CDL, encoding="utf-8")
            plan_p = tdir / "plan.json"
            plan = init_plan_draft(cdl_p, "SYNTH_RATIO_AMP")
            for n_k, n_obj in plan.get("nets", {}).items():
                n_obj["allowed_layers"] = ["M1", "M2", "M3", "M4"]
                if n_k in ("VDD", "VSS"):
                    n_obj["class"] = "power" if n_k == "VDD" else "ground"
                    n_obj["width_um"] = 1.6
                    n_obj["max_r_ohm"] = 30.0
                    n_obj["max_c_total_fF"] = 250.0
                    n_obj["layer_exception"] = "M3 power rail"
                else:
                    n_obj["width_um"] = 0.34
                    n_obj["max_r_ohm"] = 80.0
                    n_obj["max_c_total_fF"] = 80.0
                    n_obj["layer_exception"] = "M3/M4 inter-block route"
            plan["floorplans"] = {
                "frame_um": [28.0, 38.0],
                "selected": {
                    "name": "spine_2d",
                    "blocks": {
                        "MIRROR_IREF": [0.0, 22.0, 24.0, 34.0],
                        "DIFF_TAIL": [2.0, 10.0, 22.0, 20.0],
                        "MIRROR_N_L": [4.0, 0.0, 20.0, 8.0],
                    },
                },
                "alternatives": [
                    {
                        "name": "wide_1d",
                        "rejected_reason": "Single-row 1D mirror increases aspect ratio and 2nd-order gradient.",
                        "blocks": {"CORE": [0.0, 0.0, 42.0, 18.0]},
                    }
                ],
            }
            plan["match_groups"] = [
                {
                    "name": "MIRROR_IREF",
                    "members": ["XQ_REF", "XQ_T1", "XQ_T2"],
                    "symbol_map": {"A": "XQ_REF", "B": "XQ_T1", "C": "XQ_T2"},
                    "split_factor": 1,
                    "unit_w_um": 4.0,
                    "rows": ["CABCCB", "BCCBAC"],
                    "pitch_um": [2.5, 5.5],
                    "exact_unit_grid": True,
                    "max_centroid_um": 0.15,
                    "max_rms_ratio": 1.35,
                    "require_same_orientation": True,
                },
                {
                    "name": "DIFF_TAIL",
                    "members": ["XQ_P1", "XQ_P2"],
                    "symbol_map": {"A": "XQ_P1", "B": "XQ_P2"},
                    "split_factor": 1,
                    "unit_w_um": 6.0,
                    "rows": ["AB", "BA"],
                    "pitch_um": [2.5, 5.5],
                    "exact_unit_grid": True,
                    "max_centroid_um": 0.15,
                    "max_rms_ratio": 1.25,
                    "require_same_orientation": True,
                },
                {
                    "name": "MIRROR_N_L",
                    "members": ["XQ_N1", "XQ_N2"],
                    "symbol_map": {"A": "XQ_N1", "B": "XQ_N2"},
                    "split_factor": 1,
                    "unit_w_um": 4.0,
                    "rows": ["AB", "BA"],
                    "pitch_um": [2.5, 5.5],
                    "exact_unit_grid": True,
                    "max_centroid_um": 0.15,
                    "max_rms_ratio": 1.25,
                    "require_same_orientation": True,
                },
            ]
            plan_p.write_text(json.dumps(plan, indent=2), encoding="utf-8")
            out_dir = tdir / "out"
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--top", "SYNTH_RATIO_AMP",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(out_dir),
                    "--plan", str(plan_p), "--mode", "engineering",
                    "--seed", "2026", "--sa-iters", "100", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            rep = json.loads((out_dir / "project_verify_report.json").read_text(encoding="utf-8"))
            self.assertEqual(proc.returncode, 0, f"Unseen 2D circuit MUST pass!\nERRORS={rep.get('errors')}\n{proc.stdout}\n{proc.stderr}")
            self.assertEqual(rep["status"], "INTERNAL_CHECK_PASS")
            ma = {a["name"]: a for a in rep["matching_audit"]}
            for gname, exp_rows in (("MIRROR_IREF", 2), ("DIFF_TAIL", 2), ("MIRROR_N_L", 2)):
                self.assertIn(gname, ma)
                self.assertEqual(ma[gname]["status"], "PASS", ma[gname])
                self.assertEqual(ma[gname]["phys_rows"], exp_rows)
                self.assertIsNotNone(ma[gname]["matched_grid_transform"])

    # ------------------------------------------------------------------
    # 5. Calibrated SMIC18 double_sided_gate Geometry + Virtuoso PCell Emitter
    # ------------------------------------------------------------------
    def test_05_calibrated_double_sided_gate_primitives_and_emitter(self) -> None:
        # Profile must document real SMIC18 calibration metadata
        self.assertTrue(self.pdk.devices["nmos"].get("double_sided_gate_supported"))
        self.assertTrue(self.pdk.devices["pmos"].get("double_sided_gate_supported"))

        # Test BOTH internal and external_both calibrated styles
        ext_data = copy.deepcopy(json.loads(SMIC_PDK_PATH.read_text(encoding="utf-8")))
        ext_data["devices"]["nmos"]["mos_sd_style"] = "external_both"
        ext_data["devices"]["nmos"]["sd_width_um"] = 0.54
        ext_data["devices"]["nmos"]["pcell_align_mode"] = "gate0_origin"
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            ext_p = tdir / "ext_pdk.json"
            ext_p.write_text(json.dumps(ext_data), encoding="utf-8")
            ext_pdk = load_pdk(ext_p)

            w1, h1 = mos_unit_footprint(ext_pdk, "nmos", 4.0, 0.5, 2, double_sided_gate=False)
            w2, h2 = mos_unit_footprint(ext_pdk, "nmos", 4.0, 0.5, 2, double_sided_gate=True)
            self.assertAlmostEqual(w1, w2, places=3)
            self.assertAlmostEqual(h2 - h1, 0.60, places=2)

            cell = LayoutCell("DSG_TEST", ext_pdk.name)
            inst_top = add_mos_unit(cell, ext_pdk, "M_TOP", "nmos", 0.0, 0.0, 4.0, 0.5, 2, {"S": "VSS", "D": "D1", "G": "G1", "B": "VSS"}, double_sided_gate=False)
            inst_both = add_mos_unit(cell, ext_pdk, "M_BOTH", "nmos", 10.0, 0.0, 4.0, 0.5, 2, {"S": "VSS", "D": "D2", "G": "G2", "B": "VSS"}, double_sided_gate=True)
            inst_top.params["model"] = "n18_ckt"
            inst_both.params["model"] = "n18_ckt"
            self.assertNotIn("G_BOT", inst_top.terminals)
            self.assertIn("G_BOT", inst_both.terminals)

            il_p = emit_virtuoso_skill(cell, ext_pdk, tdir / "dsg.il", mode="pcell")
            code = il_p.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            self.assertIn('list("connectGates" "string" "Top")', code)
            self.assertIn('list("connectGates" "string" "Both")', code)

    # ------------------------------------------------------------------
    # 6. SN/SP Implant Merge, Diff Common-Source Share & Routing Cleanup Rollback Guard
    # ------------------------------------------------------------------
    def test_06_implant_merge_common_source_share_and_cleanup_rollback(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "OTA5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")

            res_v1 = synthesize_from_cdl(cdl_p, "OTA5", self.pdk, n_sa_iters=80, seed=2026, merge_implants=True)
            self.assertTrue(res_v1.summary["overall_feasible"])
            im = res_v1.summary["implant_merge"]
            self.assertGreaterEqual(im.get("clusters_merged", 0), 2)
            # Merged SN rectangles must NEVER overlap any PSDM rectangle or N-Well!
            nsdm_m = [r.bbox for r in res_v1.cell.rects if r.layer == "NSDM" and r.role == "implant_merge"]
            psdm_all = [r.bbox for r in res_v1.cell.rects if r.layer == "PSDM"]
            nw_all = [r.bbox for r in res_v1.cell.rects if r.layer == "NW"]
            self.assertTrue(nsdm_m)
            for nb in nsdm_m:
                self.assertFalse(any(nb.intersects(pb, tol=0.01) for pb in psdm_all))
                self.assertFalse(any(nb.intersects(wb, tol=0.01) for wb in nw_all))

            res_v3 = synthesize_from_cdl(
                cdl_p, "OTA5", self.pdk, n_sa_iters=80, seed=2026,
                merge_implants=True, share_diff_common_source=True, cleanup_routing=True,
            )
            self.assertTrue(res_v3.summary["overall_feasible"])
            self.assertGreaterEqual(res_v3.summary["engine1_sd_shares"], res_v1.summary["engine1_sd_shares"] + 2)
            # Flanking AVSS dummies on DIFF_1 must remain STI-isolated (left_abut==0 / right_abut==0 toward active!)
            for d in res_v3.cell.devices:
                if d.group.startswith("DIFF_") and d.is_dummy:
                    self.assertEqual(int(d.params.get("left_abut", 0)), 0)
                    self.assertEqual(int(d.params.get("right_abut", 0)), 0)

            # Verify cleanup_routing_geometry handles already-clean cells cleanly without degradation
            circ = parse_cdl_subckt(cdl_p, "OTA5")
            cleaned, c_info = cleanup_routing_geometry(res_v3.cell, self.pdk, circ, res_v3.topology)
            self.assertFalse(c_info["rolled_back"])
            self.assertIn("tier_checks", c_info)
            self.assertTrue(c_info["tier_checks"]["L0_hard"]["passed"])
            self.assertTrue(c_info["tier_checks"]["L1_performance"]["passed"])
            self.assertIn("per_critical_net_dc_fF", c_info)
            self.assertIn("diff_rc_deltas", c_info)
            self.assertIn("coupling_proxy_deltas", c_info)
            self.assertIn("delta_via_cuts", c_info)
            self.assertEqual(verify_layout(cleaned, self.pdk).verification_level, "INTERNAL_CHECK_PASS")

    # ------------------------------------------------------------------
    # 7. Generic Calibre xRC `.pxi` x_PM Node-to-Net Parser (Positive & Negative Regressions)
    # ------------------------------------------------------------------
    def test_07_calibre_pxi_xpm_node_to_net_parser_positive_and_negative(self) -> None:
        pxi_base = """\
// Calibre xRC Spectre-syntax .pxi with line continuations, escapes, and direct device terminals
simulator lang=spectre
x_PM_OTA5\\%VOUT ( N_VOUT_c_1_p N_VOUT_XM2_S \\
 N_VOUT_XM2\\@3_S VOUT AVSS ) \\
 PM_OTA5\\%VOUT
x_PM_OTA5\\%VINN ( N_VINN_XM2_G N_VINN_XM2\\@4_G \\
 N_VINN_c_12_n VINN AVSS ) PM_OTA5\\%VINN
x_PM_OTA5\\%VINP ( N_VINP_XM1_G N_VINP_c_5_n \\
 VINP AVSS ) PM_OTA5\\%VINP
x_PM_OTA5\\%AVSS ( N_AVSS_c_1 AVSS ) PM_OTA5\\%AVSS
// Direct device-terminal coupling (missed by naive N_<NET>_C_ regex!) + mixed SI units
cc_1 ( N_VOUT_c_1_p N_VINN_c_12_n ) capacitor c=0.10f
cc_2 ( N_VOUT_XM2_S N_VINN_XM2_G ) capacitor c=250a
cc_3 ( N_VOUT_XM2\\@3_S N_VINN_XM2\\@4_G ) capacitor c=1.5e-16
cc_4 ( N_VOUT_c_1_p N_VINP_c_5_n ) capacitor c=0.0002p
cc_5 ( N_VOUT_c_1_p N_AVSS_c_1 ) capacitor c=0.50ff
cc_6 ( N_VINP_XM1_G N_VINN_XM2_G ) capacitor c=0.80f
// Intra-net self-cap (same logical net VOUT -> skipped from inter-net coupling)
cc_self ( N_VOUT_c_1_p N_VOUT_XM2_S ) capacitor c=0.99f
"""
        pxi_cand = pxi_base.replace("c=0.0002p", "c=0.03f")  # Suppresses only VOUT<->VINP -> widens |VOUT-VIN| diff!
        pex_self = """\
simulator lang=spectre
subckt PM_OTA5\\%VOUT ( a b )
c_s1 ( a AVSS ) capacitor c=1.00f
ends PM_OTA5\\%VOUT
subckt PM_OTA5\\%VINN ( a b )
c_s2 ( a AVSS ) capacitor c=1.10f
ends PM_OTA5\\%VINN
subckt PM_OTA5\\%VINP ( a b )
c_s3 ( a AVSS ) capacitor c=1.10f
ends PM_OTA5\\%VINP
"""
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            p_old = tdir / "old.pxi"
            p_new = tdir / "new.pxi"
            p_pex = tdir / "old.pex"
            p_old.write_text(pxi_base, encoding="utf-8")
            p_new.write_text(pxi_cand, encoding="utf-8")
            p_pex.write_text(pex_self, encoding="utf-8")

            parsed = parse_calibre_pxi_capacitance(p_old, pex_path=p_pex)
            caps = parsed["coupling_caps_fF"]
            # VOUT<->VINN = 0.10f + 0.25f (250a) + 0.15f (1.5e-16 F) = 0.50 fF (includes XM2 terminal nodes!)
            self.assertAlmostEqual(float(caps[("VINN", "VOUT")]), 0.50, places=6)
            # VOUT<->VINP = 0.0002p = 0.20 fF
            self.assertAlmostEqual(float(caps[("VINP", "VOUT")]), 0.20, places=6)
            # VINN<->VINP = 0.80 fF (both nodes are direct XM1/XM2 gate terminals!)
            self.assertAlmostEqual(float(caps[("VINN", "VINP")]), 0.80, places=6)
            # VOUT<->AVSS = 0.50 fF
            self.assertAlmostEqual(float(caps[("AVSS", "VOUT")]), 0.50, places=6)
            # Total net C includes .pex self-to-sub + all .pxi coupling edges
            self.assertAlmostEqual(float(parsed["total_net_c_fF"]["VOUT"]), 1.00 + 0.50 + 0.20 + 0.50, places=6)
            self.assertEqual(parsed["intra_net_skipped"], 1)

            # Native load_cap_matrix + audit_pex_capacitance works directly on Spectre Calibre .pxi!
            mat_old, _ = load_cap_matrix(p_old)
            self.assertAlmostEqual(float(mat_old[("VINN", "VOUT")]), 0.50, places=6)
            aud = audit_pex_capacitance(p_old, p_new, diff_pairs=[("VINP", "VINN")], max_diff_imbalance_delta_fF=0.10)
            self.assertEqual(aud["status"], "HOLD")
            self.assertTrue(any(b["kind"] == "DIFF_NEIGHBOR_IMBALANCE" and b["neighbor"] == "VOUT" for b in aud["budget_breaches"]))

            # Negative 1: Unmapped node with deceptive `N_VINN_XM2_G` prefix MUST fail closed (NO prefix guessing!)
            bad_unmapped = tdir / "bad_unmapped.pxi"
            bad_unmapped.write_text(
                pxi_base + "cc_rogue ( N_VOUT_c_1_p N_VINN_UNMAPPED_G ) capacitor c=0.1f\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx1:
                parse_calibre_pxi_capacitance(bad_unmapped)
            self.assertIn("unmapped capacitor node", str(ctx1.exception).lower())

            # Negative 2: Conflicting non-substrate node listed in two distinct x_PM_ nets MUST fail closed!
            bad_conflict = tdir / "bad_conflict.pxi"
            bad_conflict.write_text(
                pxi_base.replace("N_VINP_c_5_n", "N_VOUT_XM2_S"),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx2:
                parse_calibre_pxi_capacitance(bad_conflict)
            self.assertIn("conflicting", str(ctx2.exception).lower())

            # Negative 3: Negative capacitance value MUST fail closed!
            bad_neg = tdir / "bad_neg.pxi"
            bad_neg.write_text(pxi_base.replace("c=0.10f", "c=-0.10f"), encoding="utf-8")
            with self.assertRaises(ValueError):
                parse_calibre_pxi_capacitance(bad_neg)

    # ------------------------------------------------------------------
    # 8. Tiered L0/L1/L2 Routing Cleanup Degradation Guard (Positive & Negative Rollbacks)
    # ------------------------------------------------------------------
    def test_08_routing_cleanup_l0_l1_l2_degradation_guard(self) -> None:
        base_fgm = {
            "total_c_fF": 20.0,
            "total_length_um": 200.0,
            "total_via_cuts": 100,
            "per_net": {
                "VINP": {"c_total_fF": 2.00, "via_cuts": 8},
                "VINN": {"c_total_fF": 2.00, "via_cuts": 8},
                "VOUT": {"c_total_fF": 4.50, "via_cuts": 20},
            },
            "final_diff_pair_metrics": {
                "VINN/VINP": {"length_mismatch_pct": 0.0, "cap_mismatch_pct": 0.0, "res_mismatch_pct": 0.0, "via_mismatch": 0},
            },
        }
        base_coup = {
            "av_min_gap_um": 3.0,
            "av_close_pairs": 0,
            "av_pairs": {"VOUT<->VINP": {"min_gap_um": 3.0, "coupling_proxy": 0.20}},
            "diff_agg_asym": {"VOUT->VINN/VINP": 0.10},
        }
        crit = ["VINP", "VINN", "VOUT"]

        # Positive: L2 neutral/improving change (shorter wire, lower C, fewer vias) passes L0 & L1!
        good_fgm = copy.deepcopy(base_fgm)
        good_fgm["total_c_fF"] = 19.6
        good_fgm["total_length_um"] = 195.0
        good_fgm["total_via_cuts"] = 96
        good_fgm["per_net"]["VOUT"]["c_total_fF"] = 4.35
        ev_ok = _evaluate_cleanup_degradation(True, True, base_fgm, good_fgm, base_coup, base_coup, crit)
        self.assertEqual(ev_ok["rollback_reason"], "")
        self.assertTrue(ev_ok["tier_checks"]["L0_hard"]["passed"])
        self.assertTrue(ev_ok["tier_checks"]["L1_performance"]["passed"])
        self.assertEqual(ev_ok["delta_via_cuts"], -4)

        # Negative 1 (L0 Hard): physical/strict verification regression triggers L0_HARD rollback!
        ev_l0 = _evaluate_cleanup_degradation(True, False, base_fgm, good_fgm, base_coup, base_coup, crit, post_verify_level="FAIL")
        self.assertTrue(ev_l0["rollback_reason"].startswith("L0_HARD:"))
        self.assertFalse(ev_l0["tier_checks"]["L0_hard"]["passed"])

        # Negative 2 (L1 Per-Critical-Net C): global C drops (-0.3fF) yet VOUT regresses +0.15fF -> MUST rollback!
        bad_crit_c = copy.deepcopy(base_fgm)
        bad_crit_c["total_c_fF"] = 19.7
        bad_crit_c["per_net"]["VOUT"]["c_total_fF"] = 4.65
        ev_crit = _evaluate_cleanup_degradation(True, True, base_fgm, bad_crit_c, base_coup, base_coup, crit)
        self.assertIn("critical_net_c_regressed:VOUT", ev_crit["rollback_reason"])
        self.assertFalse(ev_crit["tier_checks"]["L1_performance"]["passed"])

        # Negative 3 (L1 Diff RC): equal length (0%), yet R mismatch regresses +0.8% -> MUST rollback!
        bad_rc = copy.deepcopy(base_fgm)
        bad_rc["final_diff_pair_metrics"]["VINN/VINP"]["res_mismatch_pct"] = 0.8
        ev_rc = _evaluate_cleanup_degradation(True, True, base_fgm, bad_rc, base_coup, base_coup, crit)
        self.assertIn("diff_rc_regressed:VINN/VINP:dR_mis", ev_rc["rollback_reason"])

        # Negative 4 (L1 Coupling asymmetry): aggressor-to-diff asymmetry jumps +0.40 -> MUST rollback!
        bad_coup = copy.deepcopy(base_coup)
        bad_coup["diff_agg_asym"]["VOUT->VINN/VINP"] = 0.50
        ev_cp = _evaluate_cleanup_degradation(True, True, base_fgm, base_fgm, base_coup, bad_coup, crit)
        self.assertIn("coupling_regressed:VOUT->VINN/VINP:asym", ev_cp["rollback_reason"])

        # Negative 5 (L1 Via inflation): cleanup adds +2 vias -> MUST rollback!
        bad_vias = copy.deepcopy(base_fgm)
        bad_vias["total_via_cuts"] = 102
        ev_v = _evaluate_cleanup_degradation(True, True, base_fgm, bad_vias, base_coup, base_coup, crit)
        self.assertIn("cleanup_via_cuts_inflated(+2)", ev_v["rollback_reason"])

    # ------------------------------------------------------------------
    # 9. M2.1: Decoupled cleanup_routing vs avoid_aggressor_overflight + Separate Guards
    # ------------------------------------------------------------------
    def test_09_decoupled_cleanup_vs_overflight_and_separate_guards(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "OTA5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")

            r00 = synthesize_from_cdl(cdl_p, "OTA5", self.pdk, n_sa_iters=60, seed=2026, cleanup_routing=False, avoid_aggressor_overflight=False)
            r10 = synthesize_from_cdl(cdl_p, "OTA5", self.pdk, n_sa_iters=60, seed=2026, cleanup_routing=True, avoid_aggressor_overflight=False)
            r01 = synthesize_from_cdl(cdl_p, "OTA5", self.pdk, n_sa_iters=60, seed=2026, cleanup_routing=False, avoid_aggressor_overflight=True)
            r11 = synthesize_from_cdl(cdl_p, "OTA5", self.pdk, n_sa_iters=60, seed=2026, cleanup_routing=True, avoid_aggressor_overflight=True)

            for r in (r00, r10, r01, r11):
                self.assertTrue(r.summary["overall_feasible"])
                self.assertIn("routing_strategy_guard", r.summary)
                self.assertIn("routing_cleanup", r.summary)
                self.assertIn("optimization_strategy", r.summary)

            # Verify switches are genuinely decoupled
            self.assertFalse(r10.summary["routing_strategy_guard"]["enabled"])
            self.assertTrue(r10.summary["routing_cleanup"]["enabled"])
            self.assertTrue(r01.summary["routing_strategy_guard"]["enabled"])
            self.assertFalse(r01.summary["routing_cleanup"]["enabled"])
            self.assertTrue(r11.summary["routing_strategy_guard"]["enabled"])
            self.assertTrue(r11.summary["routing_cleanup"]["enabled"])
            # Pure cleanup A10 must NEVER increase via count relative to A00
            self.assertLessEqual(r10.summary["final_total_via_cuts"], r00.summary["final_total_via_cuts"])

    # ------------------------------------------------------------------
    # 10. M2.1: CLI Optimization Strategy Precedence (CLI > plan > intent > preset:auto)
    # ------------------------------------------------------------------
    def test_10_cli_strategy_precedence_and_auto_decision(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = tdir / "OTA5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")
            circ = parse_cdl_subckt(cdl_p, "OTA5")
            from als.engines.topology_analyzer import analyze_circuit_topology
            topo = analyze_circuit_topology(circ)

            # 1. Auto preset on single-ended OTA5: merge=True, cleanup=True, share_diff=False, overflight=False
            rep_auto = resolve_optimization_strategies(topo, circ, strategy_preset="auto")
            self.assertTrue(rep_auto["effective"]["merge_implants"])
            self.assertTrue(rep_auto["effective"]["cleanup_routing"])
            self.assertFalse(rep_auto["effective"]["share_diff_common_source"])
            self.assertFalse(rep_auto["effective"]["avoid_aggressor_overflight"])

            # 2. Precedence: caller > plan > intent > preset
            intent_s = {"optimization_strategy": {"merge_implants": "off", "share_diff_common_source": "on", "cleanup_routing": "off"}}
            plan_s = {"optimization_strategy": {"merge_implants": "on", "cleanup_routing": "on"}}
            rep_prec = resolve_optimization_strategies(
                topo, circ, strategy_preset="auto",
                plan=plan_s, intent=intent_s,
                cleanup_routing="off",  # caller overrides plan=on!
            )
            self.assertTrue(rep_prec["effective"]["merge_implants"])
            self.assertEqual(rep_prec["decisions"]["merge_implants"]["source"], "plan_config")
            self.assertTrue(rep_prec["effective"]["share_diff_common_source"])
            self.assertEqual(rep_prec["decisions"]["share_diff_common_source"]["source"], "intent_config")
            self.assertFalse(rep_prec["effective"]["cleanup_routing"])
            self.assertEqual(rep_prec["decisions"]["cleanup_routing"]["source"], "caller_override")

            # 3. End-to-end general CLI with default --strategy-preset auto AND explicit CLI override
            out_auto = tdir / "cli_auto"
            p_auto = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--top", "OTA5", "--pdk", str(SMIC_PDK_PATH),
                    "--out", str(out_auto), "--mode", "engineering",
                    "--seed", "2026", "--sa-iters", "60", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_auto.returncode, 0, p_auto.stdout + p_auto.stderr)
            s_auto = json.loads((out_auto / "OTA5_synthesis_report.json").read_text(encoding="utf-8"))["summary"]
            self.assertTrue(s_auto["optimization_strategy"]["effective"]["merge_implants"])
            self.assertTrue(s_auto["optimization_strategy"]["effective"]["cleanup_routing"])
            self.assertFalse(s_auto["optimization_strategy"]["effective"]["share_diff_common_source"])
            self.assertFalse(s_auto["optimization_strategy"]["effective"]["avoid_aggressor_overflight"])
            self.assertGreaterEqual(s_auto["implant_merge"]["clusters_merged"], 2)

            out_ovr = tdir / "cli_ovr"
            p_ovr = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--top", "OTA5", "--pdk", str(SMIC_PDK_PATH),
                    "--out", str(out_ovr), "--mode", "engineering",
                    "--merge-implants", "off", "--cleanup-routing", "off",
                    "--seed", "2026", "--sa-iters", "60", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_ovr.returncode, 0, p_ovr.stdout + p_ovr.stderr)
            s_ovr = json.loads((out_ovr / "OTA5_synthesis_report.json").read_text(encoding="utf-8"))["summary"]
            self.assertFalse(s_ovr["optimization_strategy"]["effective"]["merge_implants"])
            self.assertEqual(s_ovr["optimization_strategy"]["decisions"]["merge_implants"]["source"], "caller_override")
            self.assertFalse(s_ovr["optimization_strategy"]["effective"]["cleanup_routing"])

    # ------------------------------------------------------------------
    # 11. M2.1: Honest Raw vs Normalized Effective-Instruction SKILL Hash Binding
    # ------------------------------------------------------------------
    def test_11_skill_effective_instruction_hash_normalization(self) -> None:
        sk_a = (
            ";; Cell: OTA5 | IR SHA-256: aaaa\n"
            'load("/tmp/run1/analog_lay_lib.il")\n\n'
            'als_rect(cv "M1" 0.0 0.0 1.0 1.0)\n'
            'dbSave(cv)\n'
        )
        sk_b = (
            ";; Cell: OTA5 | IR SHA-256: bbbb\n"
            'load("/tmp/run2/analog_lay_lib.il")\n'
            'als_rect(cv "M1" 0.0 0.0 1.0 1.0)\n'
            'dbSave(cv)\n'
        )
        sk_mut = sk_b.replace("1.0 1.0", "1.0 1.1")
        ha, hb, hm = compute_skill_hashes(sk_a), compute_skill_hashes(sk_b), compute_skill_hashes(sk_mut)
        self.assertNotEqual(ha["raw_lf_sha256"], hb["raw_lf_sha256"])
        self.assertEqual(ha["effective_instructions_sha256"], hb["effective_instructions_sha256"])
        self.assertNotEqual(hb["effective_instructions_sha256"], hm["effective_instructions_sha256"])


if __name__ == "__main__":
    unittest.main()
