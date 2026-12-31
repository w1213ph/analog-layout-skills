"""Round-2 Adversarial Red-Team Regression Suite (10 targeted counterexamples).

Directly reproduces and proves closure of all 10 Round-2 red-team audit findings:
  R01: Non-existent external report files / missing GDS / missing approval 'status' field CANNOT unlock TAPEOUT_READY
  R02: CDL MOS width 10x scaling & Body net mutation caught by verify_project() topological+dimensional equivalence
  R03: Single-rect bogus GDS (off-grid OR on-grid) rejected by inspect_gds_integrity() & verify_project() GDS-IR XOR
  R04: External DRC/LVS FAIL downgrades status to FAIL and returns deterministic exit code 5 (NOT 0!)
  R05: ALL 12 combinations of binary cap arrays ([1,2]..[1,2,4,8,16] x ind-top/ind-bot/both) pass with 0 opens AND 0 shorts AND 0 DRC!
  R06: Deleting MIM w_um or MOS nf caught in BOTH Gate 2 AND PCell SKILL emitter
  R07: NaN / Inf post-sim values, empty metric list, and unconverged sims rejected by compare_pre_post_metrics()
  R08: Two 1 um stubs on ONE side of a 100 um wire rejected by opposite-side coverage bilateral shield check
  R09: Deep PCell OA bbox/terminal-shape readback + Stage-1->Stage-2 JSON calibration export verified in SKILL
  R10: Ultra-tight parasitic budget (0.006 fF) NEVER rounded up to 0.01 fF & emits BELOW_EXTRACTION_RESOLUTION warning
"""

from __future__ import annotations

import copy
import hashlib
import importlib.util
import json
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_diff import inspect_gds_integrity
from als.gds_writer import _float_to_gds_real8, _pack_boundary, _pack_record, _pack_string, write_gds
from als.ir import CriticalNetBudget, LayoutCell
from als.pdk import load_pdk
from als.plan_checker import init_plan_draft
from als.primitives import place_binary_cap_array
from als.project_verifier import (
    EXIT_EXTERNAL_TOOL_FAIL,
    EXIT_NOT_RUN,
    EXIT_OK,
    EXIT_VIOLATION,
    verify_project,
)
from als.renderer import render_svg
from als.sensitivity import MetricMarginSpec, NetSensitivityRow, compare_pre_post_metrics, derive_budgets_from_sensitivity
from als.verifier import verify_layout
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill


def _load_mod(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestRedTeamRound2(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.smic_pdk_path = ROOT / "profiles" / "smic18mmrf.json"
        cls.smic_pdk = load_pdk(cls.smic_pdk_path)
        cls.sky_pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.sky_pdk = load_pdk(cls.sky_pdk_path)
        cls.ex01 = _load_mod(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_r2").build_current_mirror(cls.sky_pdk_path)
        cls.ex05 = _load_mod(ROOT / "examples" / "05-smic18mmrf-design-lead-analog-macro" / "build.py", "ex05_r2").build_design_lead_macro(cls.smic_pdk_path)

    def _setup_ex01_project(self, td: Path, w_ref: str = "5.2u", body_ref: str = "VSS"):
        mg_name = self.ex01.matching_groups[0].name
        cdl = td / "cm.cdl"
        cdl.write_text(
            ".SUBCKT sky130_abba_current_mirror IREF IOUT VG VSS\n"
            f"M_REF IREF VG VSS {body_ref} nfet w={w_ref} l=0.5u m=4\n"
            "M_OUT IOUT VG VSS VSS nfet w=5.2u l=0.5u m=4\n"
            ".ENDS sky130_abba_current_mirror\n",
            encoding="utf-8",
        )
        intent_p = td / "intent.json"
        intent = {"budgets": {"VG": {"max_r_ohm": 60.0, "max_c_total_fF": 50.0}}, "match": {mg_name: ["M_REF", "M_OUT"]}}
        intent_p.write_text(json.dumps(intent), encoding="utf-8")
        draft = init_plan_draft(cdl, "sky130_abba_current_mirror", intent=intent)
        draft["match_groups"] = [
            {
                "name": mg_name,
                "members": ["M_REF", "M_OUT"],
                "symbol_map": {"A": "M_REF", "B": "M_OUT"},
                "split_factor": 1,
                "rows": ["ABAB", "BABA"],
                "pitch_um": [3.0, 4.0],
                "max_rms_ratio": 1.5,
            }
        ]
        for net, ninfo in draft["nets"].items():
            if ninfo["class"] in ("sensitive", "bias"):
                ninfo["max_r_ohm"] = ninfo.get("max_r_ohm") or 50.0
                ninfo["max_c_total_fF"] = ninfo.get("max_c_total_fF") or 40.0
            if net in ("IOUT", "IREF", "VG"):
                ninfo["allowed_layers"] = ["M1", "M2", "M3"]
                ninfo["layer_exception"] = "Top-level M3 port exit pad"
        draft["floorplans"]["alternatives"][0]["rejected_reason"] = "1D ABBA fails quadratic gradient"
        plan_p = td / "plan.json"
        plan_p.write_text(json.dumps(draft), encoding="utf-8")
        ir_p = self.ex01.save_json(td / "cm.layout.json")
        gds_p = td / "cm.gds"
        write_gds(self.ex01, self.sky_pdk, gds_p)
        svg_p = td / "cm.svg"
        render_svg(self.ex01, self.sky_pdk, svg_p)
        return cdl, intent_p, plan_p, ir_p, gds_p, svg_p

    def test_r01_nonexistent_reports_missing_gds_and_missing_review_status_cannot_unlock_tapeout(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl, intent_p, plan_p, ir_p, gds_p, svg_p = self._setup_ex01_project(td)
            prev_sha = hashlib.sha256(svg_p.read_bytes()).hexdigest()
            fake_h = "f" * 64

            # 1. Fabricated JSON with non-existent report files + NO GDS + approval missing 'status' field -> MUST FAIL!
            ext_fake = td / "ext_fake.json"
            ext_fake.write_text(
                json.dumps(
                    {
                        "bound_layout_sha256": self.ex01.sha256(),
                        "stages": {
                            "Foundry DRC (Magic / Calibre)": "PASS",
                            "Foundry LVS (Netgen / Calibre)": "PASS",
                            "Foundry ERC / Antenna / CMP Density": "PASS",
                            "Distributed PEX + Full-PVT/MC Post-Sim": "PASS",
                        },
                        "evidence": {
                            "calibre_drc": {"file": "ghost_drc.sum", "sha256": fake_h, "executed_rules": 100, "module_clean": True},
                            "calibre_lvs": {"file": "ghost_lvs.rep", "sha256": fake_h, "clean": True},
                            "calibre_antenna": {"file": "ghost_ant.sum", "sha256": fake_h, "full_chip_clean": True},
                            "pex_postsim": {"file": "ghost_sim.json", "sha256": fake_h, "status": "PASS"},
                        },
                    }
                ),
                encoding="utf-8",
            )
            rev_no_status = td / "rev_nostatus.json"
            rev_no_status.write_text(
                json.dumps(
                    {
                        "visual_review": {"reviewer": "eng", "timestamp": "2026-12-28T10:00Z", "bound_layout_sha256": self.ex01.sha256(), "preview_sha256": prev_sha},
                        "human_approval": {"reviewer": "pi", "timestamp": "2026-12-28T10:01Z", "bound_layout_sha256": self.ex01.sha256(), "preview_sha256": prev_sha},
                    }
                ),
                encoding="utf-8",
            )
            res = verify_project(
                cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path,
                intent_path=intent_p, gds_path=None, preview_path=svg_p,
                external_signoff_path=ext_fake, review_signoff_path=rev_no_status,
                require_level="tapeout",
            )
            self.assertEqual(res["status"], "FAIL")
            self.assertNotEqual(res["exit_code"], EXIT_OK)

            # 2. Even with REAL on-disk reports, mutating 1 byte of drc.sum after hashing MUST FAIL!
            drc_f = td / "real_drc.sum"
            drc_f.write_text(
                "Layout Primary Cell: sky130_abba_current_mirror\n"
                "RULECHECK M1_1 .......... TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed: 1\n"
                "TOTAL DRC Results Generated: 0 (0)\n",
                encoding="utf-8",
            )
            drc_h = hashlib.sha256(drc_f.read_bytes()).hexdigest()
            drc_f.write_text(drc_f.read_text(encoding="utf-8") + "\n", encoding="utf-8")  # 1-byte tamper!
            rep_tamper = verify_layout(
                self.ex01, self.sky_pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p),
                external_signoff_override={
                    "bound_layout_sha256": self.ex01.sha256(),
                    "stages": {"Foundry DRC (Magic / Calibre)": "PASS"},
                    "evidence": {"calibre_drc": {"file": drc_f.name, "path": str(drc_f), "sha256": drc_h, "executed_rules": 1, "module_clean": True}},
                },
            )
            self.assertEqual(rep_tamper.verification_level, "FAIL")

    def test_r02_cdl_width_10x_and_body_net_mutation_caught_by_verify_project(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            # 1. Scale CDL M_REF width 10x (5.2u -> 52u) while IR/GDS stays unchanged -> MUST FAIL!
            cdl_w, intent_w, plan_w, ir_w, gds_w, svg_w = self._setup_ex01_project(td / "w10x", w_ref="52u") if False else (None,)*6
            (td / "w10x").mkdir()
            cdl_w, intent_w, plan_w, ir_w, gds_w, svg_w = self._setup_ex01_project(td / "w10x", w_ref="52u")
            r_w = verify_project(cdl_w, "sky130_abba_current_mirror", plan_w, ir_w, self.sky_pdk_path, intent_path=intent_w, gds_path=gds_w, preview_path=svg_w)
            self.assertEqual(r_w["status"], "FAIL")
            self.assertTrue(any("SCHEMATIC_IR_DIM_MISMATCH" in e for e in r_w["errors"]), r_w["errors"])

            # 2. Mutate CDL M_REF Body net VSS -> IREF while IR/GDS stays unchanged -> MUST FAIL!
            (td / "body_bad").mkdir()
            cdl_b, intent_b, plan_b, ir_b, gds_b, svg_b = self._setup_ex01_project(td / "body_bad", body_ref="IREF")
            r_b = verify_project(cdl_b, "sky130_abba_current_mirror", plan_b, ir_b, self.sky_pdk_path, intent_path=intent_b, gds_path=gds_b, preview_path=svg_b)
            self.assertEqual(r_b["status"], "FAIL")
            self.assertTrue(any("TOPOLOGY_MISMATCH" in e for e in r_b["errors"]), r_b["errors"])

    def test_r03_bogus_single_rect_gds_offgrid_and_ongrid_both_rejected(self) -> None:
        def _write_single_rect_gds(out: Path, x0_dbu: int, x1_dbu: int) -> None:
            blob = (
                _pack_record(0x0002, struct.pack(">H", 600))
                + _pack_record(0x0102, struct.pack(">12H", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_string(0x0206, "BOGUS")
                + _pack_record(0x0305, _float_to_gds_real8(1e-3) + _float_to_gds_real8(1e-9))
                + _pack_record(0x0502, struct.pack(">12H", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_string(0x0606, "sky130_abba_current_mirror")
                + _pack_boundary(68, 20, x0_dbu, 0, x1_dbu, 1000)
                + _pack_record(0x0700)
                + _pack_record(0x0400)
            )
            out.write_bytes(blob)

        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl, intent_p, plan_p, ir_p, _good_gds, svg_p = self._setup_ex01_project(td)

            # 1. Single-rect GDS with OFF-GRID vertex (x0=3 DBU = 0.003 um not on 0.005 um grid) -> ABSOLUTE off-grid FAIL!
            g_off = td / "bogus_offgrid.gds"
            _write_single_rect_gds(g_off, 3, 1000)
            ig = inspect_gds_integrity(g_off, "sky130_abba_current_mirror", mfg_grid_um=0.005)
            self.assertEqual(ig["status"], "FAIL")
            self.assertGreater(ig["total_offgrid_vertices"], 0)
            r_off = verify_project(cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path, intent_path=intent_p, gds_path=g_off, preview_path=svg_p)
            self.assertEqual(r_off["status"], "FAIL")
            self.assertTrue(any("GDS_INTEGRITY_FAIL" in e for e in r_off["errors"]))

            # 2. Single-rect ON-GRID bogus GDS -> caught by GDS_IR_EQUIVALENCE_MISMATCH!
            g_on = td / "bogus_ongrid.gds"
            _write_single_rect_gds(g_on, 0, 1000)
            r_on = verify_project(cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path, intent_path=intent_p, gds_path=g_on, preview_path=svg_p)
            self.assertEqual(r_on["status"], "FAIL")
            self.assertTrue(any("GDS_IR_EQUIVALENCE_MISMATCH" in e for e in r_on["errors"]))

    def test_r04_external_drc_lvs_fail_returns_nonzero_exit_code_5_and_not_run_returns_3(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl, intent_p, plan_p, ir_p, gds_p, svg_p = self._setup_ex01_project(td)
            ext_fail = td / "ext_fail.json"
            ext_fail.write_text(
                json.dumps(
                    {
                        "bound_layout_sha256": self.ex01.sha256(),
                        "stages": {
                            "Foundry DRC (Magic / Calibre)": "FAIL",
                            "Foundry LVS (Netgen / Calibre)": "FAIL",
                            "Foundry ERC / Antenna / CMP Density": "FAIL",
                            "Distributed PEX + Full-PVT/MC Post-Sim": "FAIL",
                        },
                    }
                ),
                encoding="utf-8",
            )
            # Run actual CLI scripts/verify_project.py -> MUST exit 5 (EXIT_EXTERNAL_TOOL_FAIL), NOT 0!
            proc_fail = subprocess.run(
                [
                    sys.executable, str(ROOT / "scripts" / "verify_project.py"),
                    "--source", str(cdl), "--top", "sky130_abba_current_mirror",
                    "--intent", str(intent_p), "--plan", str(plan_p),
                    "--layout", str(ir_p), "--gds", str(gds_p), "--preview", str(svg_p),
                    "--pdk", str(self.sky_pdk_path), "--external-signoff", str(ext_fail),
                    "--mode", "engineering",
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(proc_fail.returncode, EXIT_EXTERNAL_TOOL_FAIL, proc_fail.stdout + proc_fail.stderr)
            self.assertIn('"status": "FAIL"', proc_fail.stdout)

            # Require --require-level physical when external signoff is NOT RUN -> MUST exit 3 (EXIT_NOT_RUN)!
            proc_nr = subprocess.run(
                [
                    sys.executable, str(ROOT / "scripts" / "verify_project.py"),
                    "--source", str(cdl), "--top", "sky130_abba_current_mirror",
                    "--intent", str(intent_p), "--plan", str(plan_p),
                    "--layout", str(ir_p), "--gds", str(gds_p), "--preview", str(svg_p),
                    "--pdk", str(self.sky_pdk_path), "--mode", "engineering", "--require-level", "physical",
                ],
                capture_output=True, text=True,
            )
            self.assertEqual(proc_nr.returncode, EXIT_NOT_RUN, proc_nr.stdout + proc_nr.stderr)

    def test_r05_all_12_binary_cap_array_per_bit_combinations_have_zero_opens_shorts_drc(self) -> None:
        # Test ALL 12 red-team combinations: [1,2], [1,2,4], [1,2,4,8], [1,2,4,8,16] x (top-ind, bot-ind, both-ind)!
        for weights in ([1, 2], [1, 2, 4], [1, 2, 4, 8], [1, 2, 4, 8, 16]):
            top_nets = [f"BT{i}" for i in range(len(weights))]
            bot_nets = [f"BB{i}" for i in range(len(weights))]
            for mode_name, bt, bb in (
                ("ind_top", top_nets, None),
                ("ind_bot", None, bot_nets),
                ("ind_both", top_nets, bot_nets),
            ):
                c = LayoutCell(name=f"cap_{sum(weights)}_{mode_name}", pdk_name=self.smic_pdk.name)
                place_binary_cap_array(
                    c, self.smic_pdk, "CB", 0.0, 0.0,
                    unit_w_um=5.2, unit_h_um=5.2,
                    bit_weights=weights, plus_net="VP", minus_net="VCM",
                    fixed_edge_units=0, add_outer_dummies=True,
                    bit_top_nets=bt, bit_bot_nets=bb,
                )
                rep = verify_layout(c, self.smic_pdk)
                g1 = rep.gates["gate1_drc"].metrics
                g2 = rep.gates["gate2_lvs_lite"].metrics
                self.assertEqual(g1["shorts"], 0, f"{weights}/{mode_name}: DRC shorts > 0\n{rep.to_markdown()}")
                self.assertEqual(g1["spacing_errs"], 0, f"{weights}/{mode_name}: spacing_errs > 0\n{rep.to_markdown()}")
                self.assertEqual(g2["physical_shorts"], 0, f"{weights}/{mode_name}: physical_shorts > 0\n{rep.to_markdown()}")
                self.assertEqual(g2["physical_opens"], 0, f"{weights}/{mode_name}: physical_opens > 0\n{rep.to_markdown()}")

    def test_r06_deleted_mim_w_or_mos_nf_caught_in_gate2_and_pcell_emitter(self) -> None:
        # 1. Delete w_um on active MIM -> Gate 2 FAIL + emitter ValueError!
        c_mim = copy.deepcopy(self.ex05)
        mim = next(d for d in c_mim.devices if d.kind == "mim_cap" and not d.is_dummy)
        del mim.params["w_um"]
        rep_m = verify_layout(c_mim, self.smic_pdk)
        self.assertEqual(rep_m.verification_level, "FAIL")
        self.assertIn("MISSING_REQUIRED_DEVICE_PARAM", {v.code for v in rep_m.gates["gate2_lvs_lite"].violations})
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError) as ctx1:
                emit_virtuoso_skill(c_mim, self.smic_pdk, Path(tmp) / "bad_mim.il", mode="pcell")
            self.assertIn("MISSING_REQUIRED_PCELL_PARAM", str(ctx1.exception))

        # 2. Delete nf on active MOS -> Gate 2 FAIL + emitter ValueError!
        c_mos = copy.deepcopy(self.ex05)
        mos = next(d for d in c_mos.devices if d.kind == "nmos" and not d.is_dummy)
        del mos.params["nf"]
        rep_n = verify_layout(c_mos, self.smic_pdk)
        self.assertEqual(rep_n.verification_level, "FAIL")
        self.assertIn("MISSING_REQUIRED_DEVICE_PARAM", {v.code for v in rep_n.gates["gate2_lvs_lite"].violations})
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError) as ctx2:
                emit_virtuoso_skill(c_mos, self.smic_pdk, Path(tmp) / "bad_mos.il", mode="pcell")
            self.assertIn("MISSING_REQUIRED_PCELL_PARAM", str(ctx2.exception))

    def test_r07_nan_inf_empty_and_unconverged_postsim_never_pass(self) -> None:
        m = [MetricMarginSpec(name="PM_deg", pre_value=65.0, max_degradation_abs=4.0)]
        r_nan = compare_pre_post_metrics(m, {"PM_deg": float("nan")})
        self.assertEqual(r_nan["overall"], "FAIL")
        self.assertEqual(r_nan["metrics"][0]["status"], "INVALID")

        r_inf = compare_pre_post_metrics(m, {"PM_deg": float("inf")})
        self.assertEqual(r_inf["overall"], "FAIL")
        self.assertEqual(r_inf["metrics"][0]["status"], "INVALID")

        r_empty = compare_pre_post_metrics([], {})
        self.assertEqual(r_empty["overall"], "INVALID")

        r_unconv = compare_pre_post_metrics(m, {"PM_deg": 64.5}, sim_metadata={"converged": False})
        self.assertEqual(r_unconv["overall"], "FAIL")

    def test_r08_one_sided_short_stubs_fail_bilateral_shield_coverage(self) -> None:
        c = LayoutCell(name="shield_test", pdk_name=self.sky_pdk.name)
        # 100 um vertical sensitive wire on M3
        c.add_rect("M3", 10.0, 0.0, 10.4, 100.0, net="V_SENS", role="route")
        # Two tiny 1 um shields BOTH on the LEFT side (x=9.0..9.4), ZERO shield on the RIGHT side!
        c.add_rect("M3", 9.0, 10.0, 9.4, 11.0, net="VSS", role="shield")
        c.add_rect("M3", 9.0, 50.0, 9.4, 51.0, net="VSS", role="shield")
        c.net_budgets.append(CriticalNetBudget(net="V_SENS", role="HIGH_Z", require_shielded=True))

        rep_bad = verify_layout(c, self.sky_pdk)
        self.assertIn("MISSING_DUAL_SHIELD", {v.code for v in rep_bad.gates["gate5_parasitics"].violations})

        # Add full-length continuous shields on BOTH left and right sides -> PASS!
        c.add_rect("M3", 9.0, 0.0, 9.4, 100.0, net="VSS", role="shield")
        c.add_rect("M3", 11.0, 0.0, 11.4, 100.0, net="VSS", role="shield")
        rep_ok = verify_layout(c, self.sky_pdk)
        self.assertNotIn("MISSING_DUAL_SHIELD", {v.code for v in rep_ok.gates["gate5_parasitics"].violations})

    def test_r09_deep_pcell_readback_and_stage2_json_export_in_skill(self) -> None:
        il_lib = (ROOT / "backends" / "virtuoso" / "analog_lay_lib.il").read_text(encoding="utf-8")
        check_skill_paren_balance(il_lib)
        self.assertIn("procedure(als_export_pcell_readback_json(", il_lib)
        self.assertIn("live width", il_lib)
        self.assertIn("emptyShapes", il_lib)
        with tempfile.TemporaryDirectory() as tmp:
            out_il = Path(tmp) / "ex05_deep.il"
            emit_virtuoso_skill(self.ex05, self.smic_pdk, out_il, mode="pcell")
            code = out_il.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            self.assertIn('list("S" "D" "G")', code)
            self.assertIn('list("TOP" "BOT")', code)

    def test_r10_ultra_tight_sensitivity_budget_never_rounds_up_and_warns(self) -> None:
        margins = [MetricMarginSpec(name="Spec_X", pre_value=10.0, max_degradation_abs=0.06)]
        sens = [NetSensitivityRow(net="ULTRA_SENS", role="HIGH_Z", d_metric_per_fF={"Spec_X": -10.0})]
        budgets = derive_budgets_from_sensitivity(margins, sens, safety_factor=1.0)
        b = budgets[0]
        # Exact theoretical limit = 0.06 / 10.0 = 0.006 fF -> MUST NOT round up to 0.01 fF!
        self.assertIsNotNone(b.max_c_total_fF)
        self.assertLessEqual(b.max_c_total_fF, 0.006 + 1e-12)
        self.assertTrue(any("BELOW_EXTRACTION_RESOLUTION" in w for w in b.budget_warnings))


if __name__ == "__main__":
    unittest.main()
