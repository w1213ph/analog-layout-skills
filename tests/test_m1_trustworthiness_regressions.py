"""M1 Trustworthiness & Anti-False-Pass Positive/Negative Regression Suite.

Covers all 7 M1 P0 regressions + critical-net feedback coverage completeness + historical
Example 06 conflict (negative) vs physically consistent 2D Example 06 (positive):
  M1.1: Single-supply sub-blocks (CASCODE_4T) exact ports (zero fabricated AVDD),
        pure-gate bias pin direction ('input'), and CDL<->IR<->GDS engineering check without --plan.
  M1.2: Strict numeric device parameter validation (l=0, w=0, nf=0, m=0, m=1.5 rejected)
        and hierarchical subcircuit X m=2 propagation + invalid/unconsumed X-param rejection.
  M1.3: Per-net plan.json allowed_layers enforcement across actual metal rects, pins, and vias.
  M1.4: run_manifest per-stage manifest_verified enforcement, non-empty numeric corner_results,
        non-placeholder extracted_netlist_sha256 + on-disk netlist check, CLI --run-manifest /
        --lvs-cdl / --extracted-netlist, independent source CDL traceability, isolated run dirs.
  M1.5: FDIFF_2STAGE_CMFB pure-graph detection & unconditional registration of all 3 diff pairs
        (VINN/VINP, N_M1/N_M2, VOUTN/VOUTP) and honest M1 status (never silently dropped).
  M1.6: Matching constraint propagation (PMOS WPE + 2nd-order moments), plan-to-physical
        independent verification (NO name-only bypass), honest Gate 4 PASS/FAIL/NOT_APPLICABLE/
        NOT_CHECKED statuses, and historical Example 06 negative vs upgraded 2D Example 06 positive.
  M1.7: Critical-net routing feedback coverage completeness (locally routed VINP/VINN never
        silently scored as 0.0; missing critical nets explicitly flagged INCOMPLETE).
"""

from __future__ import annotations

import copy
import hashlib
import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from als.device_semantics import normalize_circuit
from als.engines.auto_synthesizer import _diagnose_routing_feedback, synthesize_from_cdl
from als.gds_diff import inspect_gds_integrity
from als.gds_writer import write_gds
from als.ir import DeviceInstance, LayoutCell, MatchingGroup
from als.pdk import load_pdk
from als.plan_checker import init_plan_draft, parse_cdl_subckt
from als.primitives import place_abutted_mos_strip
from als.project_verifier import verify_project
from als.renderer import render_svg
from als.verifier import sha256_file, verify_layout
from als.virtuoso_runner import (
    build_external_signoff_ledger,
    prepare_isolated_run_dir,
    verify_source_cdl_traceability,
)

ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK_PATH = ROOT / "profiles" / "smic18mmrf.json"

CASCODE_4T_CDL = """\
.SUBCKT CASCODE_4T IREF IOUT AVSS
XM1 VX VX AVSS AVSS n18_ckt w=4u l=0.8u nf=2 m=2
XM2 IREF IREF VX AVSS n18_ckt w=4u l=0.8u nf=2 m=2
XM3 VY VX AVSS AVSS n18_ckt w=4u l=0.8u nf=2 m=2
XM4 IOUT IREF VY AVSS n18_ckt w=4u l=0.8u nf=2 m=2
.ENDS CASCODE_4T
"""

PMOS_6T_CDL = """\
.SUBCKT PMOS_6T AVDD AVSS VIP VIM VO IREF
XM1 DL VIP T AVDD p18_ckt w=6u l=0.6u nf=2 m=2
XM2 VO VIM T AVDD p18_ckt w=6u l=0.6u nf=2 m=2
XM3 DL DL AVSS AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM4 VO DL AVSS AVSS n18_ckt w=4u l=0.6u nf=2 m=2
XM5 T IREF AVDD AVDD p18_ckt w=6u l=1u nf=2 m=2
XM6 IREF IREF AVDD AVDD p18_ckt w=6u l=1u nf=2 m=1
.ENDS PMOS_6T
"""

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

OTA5_CDL = """\
.subckt OTA5 VINP VINN VOUT VBIAS AVDD AVSS
XM1 ND VINP NT AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM2 VOUT VINN NT AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM3 ND ND AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM4 VOUT ND AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM5 NT VBIAS AVSS AVSS n18_ckt w=4u l=0.5u nf=2 m=2
.ends OTA5
"""


def _load_ex06():
    spec = importlib.util.spec_from_file_location(
        "ex06_m1_mod", ROOT / "examples" / "06-smic18mmrf-two-stage-miller-ota" / "build.py"
    )
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestM1TrustworthinessRegressions(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk = load_pdk(SMIC_PDK_PATH)
        cls.ex06_mod = _load_ex06()

    # ------------------------------------------------------------------
    # M1.1: Exact ports on single-supply CASCODE_4T & PMOS_6T (no fabricated AVDD)
    # ------------------------------------------------------------------
    def test_01_m1_1_single_supply_cascode_4t_and_pmos_6t_exact_ports(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            # 1a. Legal single-supply CASCODE_4T MUST pass engineering CLI with exact 3 ports & 0 AVDD shapes!
            cas_cdl = tdir / "CASCODE_4T.cdl"
            cas_cdl.write_text(CASCODE_4T_CDL, encoding="utf-8")
            cas_out = tdir / "cas_out"
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cas_cdl), "--top", "CASCODE_4T",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(cas_out),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "120", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 0, f"Legal CASCODE_4T MUST pass engineering mode!\n{proc.stdout}\n{proc.stderr}")
            ir = LayoutCell.load_json(cas_out / "CASCODE_4T.layout.json")
            self.assertEqual(sorted({p.name for p in ir.pins}), ["AVSS", "IOUT", "IREF"])
            self.assertEqual(sorted(ir.expected_ports), ["AVSS", "IOUT", "IREF"])
            self.assertFalse(any(r.net == "AVDD" for r in ir.rects), "CASCODE_4T MUST NOT fabricate AVDD rects!")
            gds_int = inspect_gds_integrity(cas_out / "CASCODE_4T.gds", top_cell="CASCODE_4T", mfg_grid_um=self.pdk.mfg_grid_um)
            self.assertEqual(gds_int["status"], "PASS")
            self.assertEqual(gds_int["texts"], ["AVSS", "IOUT", "IREF"])

            # 1b. Negative control: injecting an extra unrequested AVDD pin MUST fail Gate 2!
            bad_ir = copy.deepcopy(ir)
            bad_ir.add_pin("AVDD", "M3", -2.0, 10.0, 2.0, 11.0, direction="power")
            bad_rep = verify_layout(bad_ir, self.pdk, require_constraints=True)
            self.assertEqual(bad_rep.verification_level, "FAIL")
            g2_codes = {v.code for v in bad_rep.gates["gate2_lvs_lite"].violations}
            self.assertIn("EXTRA_PORT", g2_codes)

            # 1c. Legal PMOS_6T positive control -> passes engineering CLI with exact 6 ports!
            pm_cdl = tdir / "PMOS_6T.cdl"
            pm_cdl.write_text(PMOS_6T_CDL, encoding="utf-8")
            pm_out = tdir / "pm_out"
            proc_pm = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(pm_cdl), "--top", "PMOS_6T",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(pm_out),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "120", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc_pm.returncode, 0, f"Legal PMOS_6T MUST pass!\n{proc_pm.stdout}\n{proc_pm.stderr}")
            pm_ir = LayoutCell.load_json(pm_out / "PMOS_6T.layout.json")
            self.assertEqual(sorted({p.name for p in pm_ir.pins}), ["AVDD", "AVSS", "IREF", "VIM", "VIP", "VO"])

    # ------------------------------------------------------------------
    # M1.2: Strict numeric params (l=0, nf=0, m=0, m=1.5) & subcircuit m=2
    # ------------------------------------------------------------------
    def test_02_m1_2_strict_device_params_and_subckt_multiplier(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cases = [
                ("ok_base", "w=4u l=0.5u nf=2 m=1", "", True, 4.0, 1),
                ("bad_l0", "w=4u l=0 nf=2 m=1", "", False, 0.0, 0),
                ("bad_w0", "w=0 l=0.5u nf=2 m=1", "", False, 0.0, 0),
                ("bad_nf0", "w=4u l=0.5u nf=0 m=1", "", False, 0.0, 0),
                ("bad_m0", "w=4u l=0.5u nf=2 m=0", "", False, 0.0, 0),
                ("bad_m_frac", "w=4u l=0.5u nf=2 m=1.5", "", False, 0.0, 0),
                ("ok_m2_leaf", "w=4u l=0.5u nf=2 m=2", "", True, 8.0, 2),
                ("ok_m2_subckt", "w=4u l=0.5u nf=2 m=1", " m=2", True, 8.0, 2),
                ("bad_subckt_m_frac", "w=4u l=0.5u nf=2 m=1", " m=1.5", False, 0.0, 0),
                ("bad_subckt_unconsumed", "w=4u l=0.5u nf=2 m=1", " w=10u", False, 0.0, 0),
                ("bad_unresolved", "w={W} l=0.5u nf=2 m=1", "", False, 0.0, 0),
            ]
            for tag, kv, x_kv, expect_ok, exp_weff, exp_m in cases:
                p = tdir / f"{tag}.cdl"
                p.write_text(
                    f".SUBCKT MOS D G S B\nM1 D G S B n18_ckt {kv}\n.ENDS MOS\n"
                    f".SUBCKT TEST D G S B\nX1 D G S B MOS{x_kv}\n.ENDS TEST\n",
                    encoding="utf-8",
                )
                circ = parse_cdl_subckt(p, "TEST")
                devs, errs = normalize_circuit(circ, self.pdk)
                if expect_ok:
                    self.assertEqual(errs, [], f"{tag} unexpectedly failed: {errs}")
                    self.assertEqual(len(devs), 1)
                    self.assertAlmostEqual(devs[0].w_eff_um, exp_weff, places=3, msg=tag)
                    self.assertEqual(devs[0].m_parallel, exp_m, msg=tag)
                else:
                    self.assertTrue(errs, f"{tag} MUST be rejected with explicit error!")
                    self.assertEqual(devs, [], f"{tag} MUST NOT emit normalized devices!")

            # End-to-end CLI negative control: l=0 in PMOS_6T MUST fail non-zero and emit NO layout!
            bad_pm = tdir / "pmos_l0.cdl"
            bad_pm.write_text(PMOS_6T_CDL.replace("l=0.6u", "l=0"), encoding="utf-8")
            bad_out = tdir / "bad_l0_out"
            proc_bad = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(bad_pm), "--top", "PMOS_6T",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(bad_out),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "60", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertNotEqual(proc_bad.returncode, 0, "l=0 CDL MUST exit non-zero!")
            self.assertFalse((bad_out / "PMOS_6T.layout.json").exists(), "l=0 CDL MUST NOT emit a layout IR!")

    # ------------------------------------------------------------------
    # M1.3: Per-net plan.json allowed_layers checked on metal, pins, and vias
    # ------------------------------------------------------------------
    def test_03_m1_3_plan_allowed_layers_enforced_on_metal_and_vias(self) -> None:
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

            ok_res = verify_project(
                cdl_p, "smic18mmrf_miller_ota", plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(ok_res["exit_code"], 0, ok_res["errors"])

            # Restrict VINP to M1 only -> MUST FAIL naming offending metals & vias!
            lim_plan = json.loads(plan_p.read_text(encoding="utf-8"))
            lim_plan["nets"]["VINP"]["allowed_layers"] = ["M1"]
            lim_plan["nets"]["VINP"]["layer_exception"] = ""
            lim_p = tdir / "limited_plan.json"
            lim_p.write_text(json.dumps(lim_plan, indent=2), encoding="utf-8")

            bad_res = verify_project(
                cdl_p, "smic18mmrf_miller_ota", lim_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(bad_res["status"], "FAIL")
            self.assertNotEqual(bad_res["exit_code"], 0)
            layer_errs = [e for e in bad_res["errors"] if "PLAN_ALLOWED_LAYERS_VIOLATION(VINP)" in e]
            self.assertTrue(layer_errs, f"Expected PLAN_ALLOWED_LAYERS_VIOLATION(VINP), got: {bad_res['errors']}")
            self.assertIn("M4", layer_errs[0])
            self.assertIn("V3", layer_errs[0])

    # ------------------------------------------------------------------
    # M1.4: Manifest verification, corner_results, netlist hash, CLI flags & source CDL traceability
    # ------------------------------------------------------------------
    def test_04_m1_4_manifest_corners_netlist_cli_and_source_cdl_traceability(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            iso = prepare_isolated_run_dir(tdir / "iso_runs", "m1_signoff_test", "ALS_M1_ISO_LIB")
            self.assertTrue((Path(iso["run_dir"]) / "run_isolation.json").is_file())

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
            other_drc_p = tdir / "other_drc.sum"
            other_drc_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK BD_1 .... TOTAL Result Count = 1\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 1\n", encoding="utf-8")
            lvs_p = tdir / "lvs.rep"
            lvs_p.write_text(f"  CORRECT        {top}    {top}\n", encoding="utf-8")
            ant_p = tdir / "ant.sum"
            ant_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK ANT_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            erc_p = tdir / "erc.sum"
            erc_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK ERC_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            dens_p = tdir / "dens.sum"
            dens_p.write_text(f"Layout Primary Cell: {top}\nRULECHECK DENS_1 .... TOTAL Result Count = 0\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0\n", encoding="utf-8")
            netlist_p = tdir / f"{top}.pex.netlist"
            netlist_p.write_text("* Extracted RC netlist\nR1 VINP n1 1.8\nC1 VOUT AVSS 20.1f\n", encoding="utf-8")

            reqs = json.loads(intent_p.read_text(encoding="utf-8"))["postsim_requirements"]
            rev_p = tdir / "review.json"
            rev_p.write_text(
                json.dumps(
                    {
                        k: {
                            "reviewer": "m1_qa",
                            "timestamp": "2026-12-31T00:00:00Z",
                            "bound_layout_sha256": cell.sha256(),
                            "preview_sha256": sha256_file(svg_p),
                            "status": "PASS",
                        }
                        for k in ("visual_review", "human_approval")
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )

            # 4a. Positive control via real CLI build-ledger --run-manifest --lvs-cdl --extracted-netlist -> TAPEOUT_READY!
            good_post = tdir / "good_post.json"
            good_post.write_text(
                json.dumps(
                    {
                        "overall": "PASS",
                        "extracted_netlist_file": netlist_p.name,
                        "extracted_netlist_sha256": sha256_file(netlist_p),
                        "corners": reqs["required_corners"],
                        "temperatures": reqs["required_temperatures"],
                        "corner_results": {
                            c: {**{m: 1.0 for m in reqs["required_metrics"]}, "status": "PASS"}
                            for c in reqs["required_corners"]
                        },
                        "mc_samples": reqs["min_mc_samples"],
                        "mc_failed_samples": 0,
                        "mc_non_converged": 0,
                        "mc_stats": {"vos_mv": {"mean": 0.05, "std": 1.65}},
                        "metrics": [{"metric": m, "pre": 1.0, "post": 1.0, "status": "PASS"} for m in reqs["required_metrics"]],
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )
            good_manifest = tdir / "good_manifest.json"
            good_manifest.write_text(
                json.dumps(
                    {
                        "run_id": "m1_positive_run",
                        "input_gds_sha256": sha256_file(gds_p),
                        "outputs": {
                            "calibre_drc": sha256_file(drc_p),
                            "calibre_lvs": sha256_file(lvs_p),
                            "calibre_antenna": sha256_file(ant_p),
                            "calibre_erc": sha256_file(erc_p),
                            "calibre_density": sha256_file(dens_p),
                            "pex_postsim": sha256_file(good_post),
                        },
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )
            good_ledger = tdir / "good_ledger.json"
            proc_cli = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "run_virtuoso_signoff.py"),
                    "build-ledger",
                    "--layout", str(ir_p), "--top", top,
                    "--drc-sum", str(drc_p), "--lvs-rep", str(lvs_p),
                    "--ant-sum", str(ant_p), "--erc-sum", str(erc_p), "--density-sum", str(dens_p),
                    "--postsim-json", str(good_post), "--extracted-netlist", str(netlist_p),
                    "--gds", str(gds_p), "--cdl", str(cdl_p), "--lvs-cdl", str(cdl_p),
                    "--run-manifest", str(good_manifest), "--out", str(good_ledger),
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc_cli.returncode, 0, proc_cli.stderr)
            vp_good = verify_project(
                cdl_p, top, plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=good_ledger, review_signoff_path=rev_p,
                mode="engineering", require_level="tapeout",
            )
            self.assertEqual(vp_good["status"], "TAPEOUT_READY", vp_good["errors"])
            self.assertEqual(vp_good["exit_code"], 0)

            # 4b. Negative control: mismatched DRC report SHA in run_manifest (manifest_verified=False) -> MUST FAIL!
            bad_manifest = tdir / "bad_manifest.json"
            bad_m_obj = json.loads(good_manifest.read_text(encoding="utf-8"))
            bad_m_obj["outputs"]["calibre_drc"] = sha256_file(other_drc_p)
            bad_manifest.write_text(json.dumps(bad_m_obj, indent=2), encoding="utf-8")
            bad_m_ledger = tdir / "bad_m_ledger.json"
            led_bad_m = build_external_signoff_ledger(
                ir_p, top, drc_summary_path=drc_p, lvs_report_path=lvs_p,
                gds_path=gds_p, cdl_path=cdl_p, run_manifest_path=bad_manifest, out_path=bad_m_ledger,
            )
            self.assertFalse(led_bad_m["evidence"]["calibre_drc"]["manifest_verified"])
            vp_bad_m = verify_project(
                cdl_p, top, plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=bad_m_ledger, review_signoff_path=rev_p,
                mode="engineering", require_level="physical",
            )
            self.assertEqual(vp_bad_m["status"], "FAIL")
            self.assertNotEqual(vp_bad_m["exit_code"], 0)

            # 4c. Negative control: empty corner dicts + placeholder '0'*64 extracted_netlist_sha256 -> MUST FAIL!
            empty_post = tdir / "empty_post.json"
            ep_obj = json.loads(good_post.read_text(encoding="utf-8"))
            ep_obj.pop("extracted_netlist_file", None)
            ep_obj["corner_results"] = {c: {} for c in reqs["required_corners"]}
            ep_obj["extracted_netlist_sha256"] = "0" * 64
            empty_post.write_text(json.dumps(ep_obj, indent=2), encoding="utf-8")
            em_manifest = tdir / "em_manifest.json"
            em_obj = json.loads(good_manifest.read_text(encoding="utf-8"))
            em_obj["outputs"]["pex_postsim"] = sha256_file(empty_post)
            em_manifest.write_text(json.dumps(em_obj, indent=2), encoding="utf-8")
            em_ledger = tdir / "em_ledger.json"
            build_external_signoff_ledger(
                ir_p, top, drc_summary_path=drc_p, lvs_report_path=lvs_p,
                antenna_summary_path=ant_p, erc_summary_path=erc_p, density_summary_path=dens_p,
                pex_postsim_report_path=empty_post, gds_path=gds_p, cdl_path=cdl_p,
                run_manifest_path=em_manifest, out_path=em_ledger,
            )
            vp_empty = verify_project(
                cdl_p, top, plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=em_ledger, review_signoff_path=rev_p,
                mode="engineering", require_level="tapeout",
            )
            self.assertEqual(vp_empty["status"], "FAIL")
            self.assertNotEqual(vp_empty["exit_code"], 0)

            # 4d. Negative control: mismatched LVS CDL vs user source CDL -> independent traceability MUST fail LVS PASS!
            tampered_lvs_cdl = tdir / "tampered_lvs.cdl"
            tampered_lvs_cdl.write_text(
                cdl_p.read_text(encoding="utf-8").replace("XM6      VOUT", "* dropped XM6\n* XM6 VOUT"),
                encoding="utf-8",
            )
            tr_bad = verify_source_cdl_traceability(cdl_p, tampered_lvs_cdl, top)
            self.assertFalse(tr_bad["independent_source_cdl_verified"])
            bad_lvs_ledger = tdir / "bad_lvs_trace_ledger.json"
            build_external_signoff_ledger(
                ir_p, top, drc_summary_path=drc_p, lvs_report_path=lvs_p,
                gds_path=gds_p, cdl_path=cdl_p, lvs_cdl_path=tampered_lvs_cdl,
                run_manifest_path=good_manifest, out_path=bad_lvs_ledger,
            )
            vp_bad_lvs = verify_project(
                cdl_p, top, plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=bad_lvs_ledger, review_signoff_path=rev_p,
                mode="engineering", require_level="physical",
            )
            self.assertEqual(vp_bad_lvs["status"], "FAIL")
            self.assertNotEqual(vp_bad_lvs["exit_code"], 0)

    # ------------------------------------------------------------------
    # M1.5: FDIFF_2STAGE_CMFB registers ALL 3 electrical diff pairs + VBIAS direction='input'
    # ------------------------------------------------------------------
    def test_05_m1_5_fdiff_cmfb_registers_all_three_pairs_and_vbias_input(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "FDIFF_2STAGE_CMFB.cdl"
            cdl_p.write_text(FDIFF_2STAGE_CMFB_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "FDIFF_2STAGE_CMFB", self.pdk, n_sa_iters=80, seed=2026)

        topo_pairs = {tuple(sorted(p)) for p in res.topology.diff_net_pairs}
        reg_pairs = {tuple(sorted([dp.net_p, dp.net_n])) for dp in res.cell.diff_pairs}
        required_pairs = {("VINN", "VINP"), ("N_M1", "N_M2"), ("VOUTN", "VOUTP")}
        self.assertTrue(required_pairs.issubset(topo_pairs), f"Missing pairs in topology: {required_pairs - topo_pairs}")
        self.assertTrue(required_pairs.issubset(reg_pairs), f"Missing pairs in cell.diff_pairs: {required_pairs - reg_pairs}")

        pin_dirs = {p.name: p.direction for p in res.cell.pins}
        self.assertEqual(pin_dirs.get("VBIAS"), "input", f"Pure-gate VBIAS pin mislabeled: {pin_dirs}")
        self.assertEqual(pin_dirs.get("VCMREF"), "input", f"Pure-gate VCMREF pin mislabeled: {pin_dirs}")

    # ------------------------------------------------------------------
    # M1.6: Matching constraint propagation, honest statuses & Example 06 historical conflict vs upgraded positive
    # ------------------------------------------------------------------
    def test_06_m1_6_matching_propagation_honest_statuses_and_ex06_historical_negative(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            # 6a. Auto-synthesized OTA5 MUST enable WPE + valid well_bbox on PMOS group AND report honest statuses!
            ota_cdl = tdir / "OTA5.cdl"
            ota_cdl.write_text(OTA5_CDL, encoding="utf-8")
            res = synthesize_from_cdl(ota_cdl, "OTA5", self.pdk, n_sa_iters=100, seed=2026)
            dmap = {d.name: d for d in res.cell.devices}
            pmos_mgs = [
                mg for mg in res.cell.matching_groups
                if any(dmap[dn].kind in ("pmos", "rf_pmos") for dl in mg.members.values() for dn in dl if dn in dmap)
            ]
            self.assertTrue(pmos_mgs, "OTA5 must have PMOS matching group")
            for mg in pmos_mgs:
                self.assertTrue(mg.require_wpe_symmetry, f"PMOS group {mg.name} missing require_wpe_symmetry!")
                self.assertIsNotNone(mg.well_bbox, f"PMOS group {mg.name} missing well_bbox!")
            g4_subs = res.strict_report.gates["gate4_beyond_drc"].metrics["subchecks"]
            self.assertEqual(g4_subs["5_wpe_well_symmetry"]["status"], "PASS")
            audits = {a["name"]: a for a in res.strict_report.gates["gate4_beyond_drc"].metrics["matching_group_audits"]}
            # 2D quad diff pair has max_rms_ratio enabled & PASS; 1D 4-unit ABBA load is honestly NOT_CHECKED (not PASS!)
            self.assertTrue(any(a["second_order_rms_status"] == "PASS" for a in audits.values()))
            self.assertTrue(any(a["second_order_rms_status"] == "NOT_CHECKED" for a in audits.values()))

            # 6b. Disabling require_wpe_symmetry on a PMOS group MUST report NOT_CHECKED (NEVER PASS!)
            tampered_wpe = copy.deepcopy(res.cell)
            for mg in tampered_wpe.matching_groups:
                mg.require_wpe_symmetry = False
            rep_no_wpe = verify_layout(tampered_wpe, self.pdk)
            self.assertEqual(
                rep_no_wpe.gates["gate4_beyond_drc"].metrics["subchecks"]["5_wpe_well_symmetry"]["status"],
                "NOT_CHECKED",
            )

            # 6c. NMOS-only CASCODE_4T MUST report 5_wpe_well_symmetry == NOT_APPLICABLE (NEVER PASS!)
            cas_cdl = tdir / "CASCODE_4T.cdl"
            cas_cdl.write_text(CASCODE_4T_CDL, encoding="utf-8")
            cas_res = synthesize_from_cdl(cas_cdl, "CASCODE_4T", self.pdk, n_sa_iters=100, seed=2026)
            cas_subs = cas_res.strict_report.gates["gate4_beyond_drc"].metrics["subchecks"]
            self.assertEqual(cas_subs["5_wpe_well_symmetry"]["status"], "NOT_APPLICABLE")
            self.assertEqual(cas_subs["6_differential_route_symmetry"]["status"], "NOT_APPLICABLE")

            # 6d. Historical Example 06 NEGATIVE control:
            #     Construct a 1D ABBA MIRROR_VN_MIR (rmsR=3.00) + 1-unit MB0 MIRROR_IBIAS_IN (rmsR=inf)
            #     paired with plan.json requiring max_rms_ratio=1.25 -> verify_project MUST FAIL BOTH!
            cdl_p = self.ex06_mod.emit_ota_cdl(tdir / "ota.cdl")
            intent_p, plan_p = self.ex06_mod.emit_ota_intent_and_plan(cdl_p, tdir / "intent.json", tdir / "plan.json")
            cell_pos = self.ex06_mod.build_two_stage_miller_ota(SMIC_PDK_PATH)
            cell_hist_bad = copy.deepcopy(cell_pos)
            # Collapse MIRROR_VN_MIR units into a 1D ABBA row (rmsR = 3.00) and clear IR max_rms_ratio
            dmap_b = {d.name: d for d in cell_hist_bad.devices}
            abba_xs = [-6.0, -2.0, 2.0, 6.0]
            for nm_u, x_t in zip(("M3_u0", "M4_u0", "M4_u1", "M3_u1"), abba_xs):
                d_u = dmap_b[nm_u]
                w_u, h_u = d_u.x1 - d_u.x0, d_u.y1 - d_u.y0
                d_u.x0, d_u.x1 = round(x_t - 0.5 * w_u, 3), round(x_t + 0.5 * w_u, 3)
                d_u.y0, d_u.y1 = 11.40, round(11.40 + h_u, 3)
            # Collapse MIRROR_IBIAS_IN MB0_u0 & MB0_u1 to identical center X=0, Y=50 -> rms_x=0, rmsR=inf!
            for nm_u in ("MB0_u0", "MB0_u1"):
                d_u = dmap_b[nm_u]
                w_u, h_u = d_u.x1 - d_u.x0, d_u.y1 - d_u.y0
                d_u.x0, d_u.x1 = round(-0.5 * w_u, 3), round(0.5 * w_u, 3)
                d_u.y0, d_u.y1 = 50.0, round(50.0 + h_u, 3)
            for mg in cell_hist_bad.matching_groups:
                if mg.name in ("MIRROR_VN_MIR", "MIRROR_IBIAS_IN"):
                    mg.max_rms_ratio = None
            ir_bad_p = cell_hist_bad.save_json(tdir / "ota_hist_bad.layout.json")
            vp_hist_bad = verify_project(
                cdl_p, "smic18mmrf_miller_ota", plan_p, ir_bad_p, SMIC_PDK_PATH,
                intent_path=intent_p, mode="engineering",
            )
            self.assertEqual(vp_hist_bad["status"], "FAIL")
            self.assertTrue(
                any("PLAN_MATCH_SECOND_ORDER_MISMATCH(MIRROR_VN_MIR)" in e for e in vp_hist_bad["errors"]),
                f"Expected MIRROR_VN_MIR 2nd-order catch, got: {vp_hist_bad['errors']}",
            )
            self.assertTrue(
                any("PLAN_MATCH_SECOND_ORDER_MISMATCH(MIRROR_IBIAS_IN)" in e for e in vp_hist_bad["errors"]),
                f"Expected MIRROR_IBIAS_IN 2nd-order catch, got: {vp_hist_bad['errors']}",
            )

    # ------------------------------------------------------------------
    # M1.7: Critical-net routing feedback coverage completeness
    # ------------------------------------------------------------------
    def test_07_m1_7_critical_net_routing_coverage_completeness(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            ota_cdl = Path(td) / "OTA5.cdl"
            ota_cdl.write_text(OTA5_CDL, encoding="utf-8")
            res = synthesize_from_cdl(ota_cdl, "OTA5", self.pdk, n_sa_iters=100, seed=2026)

        # Positive control: locally routed VINP/VINN MUST be accounted for via final geometry (NEVER 0.0!)
        diag, _ = _diagnose_routing_feedback(res.cell, res.topology, res.routing, pdk=self.pdk)
        self.assertIn("VINP", diag["expected_critical_nets"])
        self.assertIn("VINN", diag["expected_critical_nets"])
        self.assertGreater(diag["crit_tot_length_um"], 10.0, f"Expected real VINP/VINN length, got: {diag}")
        self.assertGreater(diag["crit_wire_c_fF"], 1.0, f"Expected real VINP/VINN cap, got: {diag}")
        self.assertEqual(diag["missing_critical_nets"], [])
        self.assertIn(diag["critical_net_coverage_status"], ("COMPLETE", "COMPLETE_WITH_GEOM_FALLBACK"))

        # Negative control: stripping all VINP metal rects MUST explicitly mark missing_critical_nets & INCOMPLETE!
        stripped = copy.deepcopy(res.cell)
        stripped.rects = [r for r in stripped.rects if r.net != "VINP"]
        diag_bad, _ = _diagnose_routing_feedback(stripped, res.topology, res.routing, pdk=self.pdk)
        self.assertIn("VINP", diag_bad["missing_critical_nets"])
        self.assertEqual(diag_bad["critical_net_coverage_status"], "INCOMPLETE")

    # ------------------------------------------------------------------
    # M1 Patch Item 1: Strict Post-Sim Evidence (netlist file, MC stats, required per-corner metrics, unique corners)
    # ------------------------------------------------------------------
    def test_08_m1_patch_postsim_strict_netlist_mc_metrics_and_unique_corners(self) -> None:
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
            net_p = tdir / "synth_only.pex"
            net_p.write_text("* SYNTHETIC TEST NETLIST\nR1 VINP n1 1.0\nC1 VOUT AVSS 12f\n", encoding="utf-8")
            reqs = json.loads(intent_p.read_text(encoding="utf-8"))["postsim_requirements"]
            rev_p = tdir / "review.json"
            rev_p.write_text(
                json.dumps(
                    {
                        k: {
                            "reviewer": "m1_patch_qa",
                            "timestamp": "2026-12-31T00:00:00Z",
                            "bound_layout_sha256": cell.sha256(),
                            "preview_sha256": sha256_file(svg_p),
                            "status": "PASS",
                        }
                        for k in ("visual_review", "human_approval")
                    }
                ),
                encoding="utf-8",
            )

            full_corners = {c: {m: 1.0 for m in reqs["required_metrics"]} for c in reqs["required_corners"]}
            sparse_corners = {c: {"unrelated": 1.0} for c in reqs["required_corners"]}
            dup_corners = [{"corner": "TT_27", **full_corners["TT_27"]}] * len(reqs["required_corners"])

            def _run_case(tag: str, post_override: dict) -> dict:
                base_post = {
                    "overall": "PASS",
                    "corners": list(reqs["required_corners"]),
                    "temperatures": list(reqs["required_temperatures"]),
                    "mc_samples": int(reqs["min_mc_samples"]),
                    "mc_failed_samples": 0,
                    "mc_non_converged": 0,
                    "mc_stats": {"samples": int(reqs["min_mc_samples"]), "mean": 0.05, "std": 1.2},
                    "extracted_netlist_path": str(net_p.resolve()),
                    "extracted_netlist_sha256": sha256_file(net_p),
                    "corner_results": full_corners,
                    "metrics": [{"metric": m, "post": 1.0, "status": "PASS"} for m in reqs["required_metrics"]],
                }
                for k_ov, v_ov in post_override.items():
                    if v_ov is None:
                        base_post.pop(k_ov, None)
                    else:
                        base_post[k_ov] = v_ov
                pp = tdir / f"{tag}_post.json"
                pp.write_text(json.dumps(base_post, indent=2), encoding="utf-8")
                mf = tdir / f"{tag}_manifest.json"
                mf.write_text(
                    json.dumps(
                        {
                            "run_id": f"m1_patch_{tag}",
                            "input_gds_sha256": sha256_file(gds_p),
                            "outputs": {
                                "calibre_drc": sha256_file(drc_p),
                                "calibre_lvs": sha256_file(lvs_p),
                                "calibre_antenna": sha256_file(ant_p),
                                "calibre_erc": sha256_file(erc_p),
                                "calibre_density": sha256_file(dens_p),
                                "pex_postsim": sha256_file(pp),
                            },
                        }
                    ),
                    encoding="utf-8",
                )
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

            # Positive control MUST pass TAPEOUT_READY
            ok = _run_case("all_ok", {})
            self.assertEqual(ok["status"], "TAPEOUT_READY", ok["errors"])
            self.assertEqual(ok["exit_code"], 0)

            # 1. Missing extracted_netlist_path (even with valid non-placeholder hash + mc_stats) -> FAIL
            no_path = _run_case("no_path", {"extracted_netlist_path": None})
            self.assertNotEqual(no_path["exit_code"], 0)
            self.assertIn("extracted_netlist_path", " ".join(no_path["errors"]))

            # 2. Missing mc_stats (only declaring mc_samples=100) -> FAIL
            no_mc = _run_case("no_mc_stats", {"mc_stats": None})
            self.assertNotEqual(no_mc["exit_code"], 0)
            self.assertIn("mc_stats", " ".join(no_mc["errors"]))

            # 3. Unrelated numeric value per corner (missing required_metrics) -> FAIL
            unrel = _run_case("unrelated_metric", {"corner_results": sparse_corners})
            self.assertNotEqual(unrel["exit_code"], 0)
            self.assertIn("missing required per-corner metrics", " ".join(unrel["errors"]))

            # 4. Duplicate TT_27 repeated 5 times in corner_results list -> FAIL
            dups = _run_case("dup_corners", {"corner_results": dup_corners})
            self.assertNotEqual(dups["exit_code"], 0)
            self.assertIn("duplicate corner", " ".join(dups["errors"]))

            # 5. Contradictory mc_stats sample count (50 != mc_samples 100) -> FAIL
            bad_mc_n = _run_case("bad_mc_n", {"mc_stats": {"samples": 50, "mean": 0.05, "std": 1.2}})
            self.assertNotEqual(bad_mc_n["exit_code"], 0)
            self.assertIn("mc_stats samples", " ".join(bad_mc_n["errors"]))

    # ------------------------------------------------------------------
    # M1 Patch Item 2: Source-Backed Matching Member Identity & exact_unit_grid Slot Verification
    # ------------------------------------------------------------------
    def test_09_m1_patch_matching_merged_member_and_exact_unit_grid(self) -> None:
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

            # 2a. Positive baseline: exact_unit_grid mode recorded & matched with identity transform
            res_ok = verify_project(
                cdl_p, "smic18mmrf_miller_ota", plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(res_ok["exit_code"], 0, res_ok["errors"])
            ma_ok = {a["name"]: a for a in res_ok["matching_audit"]}
            self.assertEqual(ma_ok["MIRROR_IBIAS_IN"]["matching_mode"], "exact_unit_grid")
            self.assertEqual(ma_ok["MIRROR_IBIAS_IN"]["matched_grid_transform"], "identity")

            # 2b. Negative: merging MIRROR_VN_MIR members into 'single_merged_member' MUST FAIL BOTH verify_layout & verify_project!
            merged_cell = copy.deepcopy(cell)
            mg_vn = next(g for g in merged_cell.matching_groups if g.name == "MIRROR_VN_MIR")
            mg_vn.members = {"single_merged_member": sum(mg_vn.members.values(), [])}
            rep_merged = verify_layout(merged_cell, self.pdk, require_constraints=True)
            self.assertEqual(rep_merged.verification_level, "FAIL")
            g4_codes = {v.code for v in rep_merged.gates["gate4_beyond_drc"].violations}
            self.assertIn("INVALID_SINGLE_MEMBER_MATCH_GROUP", g4_codes)
            merged_ir_p = merged_cell.save_json(tdir / "merged.layout.json")
            res_merged = verify_project(
                cdl_p, "smic18mmrf_miller_ota", plan_p, merged_ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(res_merged["status"], "FAIL")
            self.assertNotEqual(res_merged["exit_code"], 0)
            self.assertTrue(
                any("PLAN_MATCH_MERGED_MEMBERS(MIRROR_VN_MIR" in e for e in res_merged["errors"]),
                res_merged["errors"],
            )

            # 2c. Negative: changing exact_unit_grid of MIRROR_IBIAS_IN to a different valid 2x9 matrix MUST FAIL!
            plan_diff_slots = json.loads(plan_p.read_text(encoding="utf-8"))
            mg_bi = next(g for g in plan_diff_slots["match_groups"] if g["name"] == "MIRROR_IBIAS_IN")
            mg_bi["rows"] = ["BACCBCCCC", "CCCCBCCAB"]
            diff_plan_p = tdir / "diff_slots_plan.json"
            diff_plan_p.write_text(json.dumps(plan_diff_slots, indent=2), encoding="utf-8")
            res_diff_slots = verify_project(
                cdl_p, "smic18mmrf_miller_ota", diff_plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(res_diff_slots["status"], "FAIL")
            self.assertNotEqual(res_diff_slots["exit_code"], 0)
            self.assertTrue(
                any("PLAN_EXACT_UNIT_GRID_MISMATCH(MIRROR_IBIAS_IN)" in e for e in res_diff_slots["errors"]),
                res_diff_slots["errors"],
            )

            # 2d. Positive symmetry transform: vertical mirror (flip_y) of exact_unit_grid MUST PASS!
            plan_flipy = json.loads(plan_p.read_text(encoding="utf-8"))
            mg_bi_fy = next(g for g in plan_flipy["match_groups"] if g["name"] == "MIRROR_IBIAS_IN")
            mg_bi_fy["rows"] = list(reversed(mg_bi_fy["rows"]))
            flipy_plan_p = tdir / "flipy_plan.json"
            flipy_plan_p.write_text(json.dumps(plan_flipy, indent=2), encoding="utf-8")
            res_flipy = verify_project(
                cdl_p, "smic18mmrf_miller_ota", flipy_plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(res_flipy["exit_code"], 0, res_flipy["errors"])
            ma_fy = {a["name"]: a for a in res_flipy["matching_audit"]}
            self.assertIn(ma_fy["MIRROR_IBIAS_IN"]["matched_grid_transform"], ("flip_x", "flip_y"))

            # 2e. Statistical-only semantics: setting exact_unit_grid=False explicitly reports statistical_moments_only
            plan_stat = json.loads(plan_p.read_text(encoding="utf-8"))
            mg_bi_st = next(g for g in plan_stat["match_groups"] if g["name"] == "MIRROR_IBIAS_IN")
            mg_bi_st["exact_unit_grid"] = False
            mg_bi_st["rows"] = ["BACCBCCCC", "CCCCBCCAB"]
            stat_plan_p = tdir / "stat_only_plan.json"
            stat_plan_p.write_text(json.dumps(plan_stat, indent=2), encoding="utf-8")
            res_stat = verify_project(
                cdl_p, "smic18mmrf_miller_ota", stat_plan_p, ir_p, SMIC_PDK_PATH,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(res_stat["exit_code"], 0, res_stat["errors"])
            ma_st = {a["name"]: a for a in res_stat["matching_audit"]}
            self.assertEqual(ma_st["MIRROR_IBIAS_IN"]["matching_mode"], "statistical_moments_only")

    # ------------------------------------------------------------------
    # M1->M2 Upgrade: Example 06 General CLI End-to-End 2D Array Pass + Negative Controls + No-Plan Scope Audit
    # ------------------------------------------------------------------
    def test_10_m1_patch_example06_general_cli_frozen_plan_and_noplan_audit(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            cdl_p = self.ex06_mod.emit_ota_cdl(tdir / "ota.cdl")
            intent_p, plan_p = self.ex06_mod.emit_ota_intent_and_plan(cdl_p, tdir / "intent.json", tdir / "plan.json")

            # 3a. M2 Core Acceptance: General CLI WITH untouched frozen plan + intent on untouched Example 06 CDL
            #     MUST now PASS (EXIT=0, INTERNAL_CHECK_PASS) with all 3 2D exact_unit_grid arrays & 14/14 explicit dummies!
            out_wp = tdir / "cli_withplan"
            proc_wp = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--top", "smic18mmrf_miller_ota",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(out_wp),
                    "--plan", str(plan_p), "--intent", str(intent_p),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "180", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            rep_wp = json.loads((out_wp / "project_verify_report.json").read_text(encoding="utf-8"))
            self.assertEqual(proc_wp.returncode, 0, f"M2 General CLI with frozen 2D plan MUST pass!\nERRORS={rep_wp.get('errors')}\n{proc_wp.stdout}\n{proc_wp.stderr}")
            self.assertEqual(rep_wp["status"], "INTERNAL_CHECK_PASS", rep_wp["errors"])
            ma_wp = {a["name"]: a for a in rep_wp["matching_audit"]}
            for gname, exp_rows in (("DIFF_VTAIL", 2), ("MIRROR_VN_MIR", 2), ("MIRROR_IBIAS_IN", 2)):
                self.assertIn(gname, ma_wp)
                self.assertEqual(ma_wp[gname]["status"], "PASS", ma_wp[gname])
                self.assertEqual(ma_wp[gname]["phys_rows"], exp_rows)
                self.assertIsNotNone(ma_wp[gname]["matched_grid_transform"])
            self.assertEqual(rep_wp["device_reconciliation"]["dummy_mode"], "explicit_cdl_dummies_reconciled")
            self.assertEqual(rep_wp["device_reconciliation"]["dummy_cdl_count"], 14)
            self.assertEqual(rep_wp["device_reconciliation"]["dummy_ir_count"], 14)

            # 3b. Negative control on the generated IR: tampering frozen plan exact_unit_grid MUST FAIL verify_project!
            tampered_plan = json.loads(plan_p.read_text(encoding="utf-8"))
            mg_bi = next(g for g in tampered_plan["match_groups"] if g["name"] == "MIRROR_IBIAS_IN")
            mg_bi["rows"] = ["BACCBCCCC", "CCCCBCCAB"]
            tp_path = tdir / "tampered_plan.json"
            tp_path.write_text(json.dumps(tampered_plan, indent=2), encoding="utf-8")
            vp_tamp = verify_project(
                cdl_p, "smic18mmrf_miller_ota", tp_path,
                out_wp / "smic18mmrf_miller_ota.layout.json", SMIC_PDK_PATH,
                intent_path=intent_p, mode="engineering",
            )
            self.assertEqual(vp_tamp["status"], "FAIL")
            self.assertTrue(any("PLAN_EXACT_UNIT_GRID_MISMATCH(MIRROR_IBIAS_IN)" in e for e in vp_tamp["errors"]), vp_tamp["errors"])

            # 3c. General CLI WITHOUT --plan on untouched Example 06 CDL:
            #     MUST emit structured refingering_audit & honest constraint_scope_audit (plan_supplied=False,
            #     unchecked_without_plan includes plan_exact_unit_grid) without silently claiming plan compliance!
            out_np = tdir / "cli_noplan"
            proc_np = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--top", "smic18mmrf_miller_ota",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(out_np),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "120", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            rep_np = json.loads((out_np / "project_verify_report.json").read_text(encoding="utf-8"))
            self.assertTrue(rep_np.get("refingering_audit"), "No-plan CLI must emit structured refingering_audit!")
            self.assertFalse(rep_np["constraint_scope_audit"]["plan_supplied"])
            self.assertIn("plan_exact_unit_grid", rep_np["constraint_scope_audit"]["unchecked_without_plan"])
            # Also verify with-plan IR differs cleanly from no-plan IR (frozen plan genuinely drives 2D topology!)
            self.assertNotEqual(
                LayoutCell.load_json(out_wp / "smic18mmrf_miller_ota.layout.json").sha256(),
                LayoutCell.load_json(out_np / "smic18mmrf_miller_ota.layout.json").sha256(),
            )

            # 3d. Positive control: clean CDL without explicit CDL dummy conflict (CASCODE_4T) MUST PASS no-plan CLI
            #     with full refingering_audit + honest constraint_scope_audit!
            cas_cdl = tdir / "CASCODE_4T.cdl"
            cas_cdl.write_text(CASCODE_4T_CDL, encoding="utf-8")
            out_cas = tdir / "cli_cascode"
            proc_cas = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cas_cdl), "--top", "CASCODE_4T",
                    "--pdk", str(SMIC_PDK_PATH), "--out", str(out_cas),
                    "--mode", "engineering", "--seed", "2026", "--sa-iters", "100", "--no-render",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc_cas.returncode, 0, proc_cas.stdout + proc_cas.stderr)
            rep_cas = json.loads((out_cas / "project_verify_report.json").read_text(encoding="utf-8"))
            self.assertEqual(rep_cas["status"], "INTERNAL_CHECK_PASS")
            self.assertEqual(rep_cas["device_reconciliation"]["dummy_mode"], "layout_only_dummies_lvs_filtered")
            self.assertTrue(all(r["weff_preserved"] for r in rep_cas["refingering_audit"]))
            self.assertIn("explicit_cdl_dummies", rep_cas["constraint_scope_audit"]["checked_scopes"])


if __name__ == "__main__":
    unittest.main()
