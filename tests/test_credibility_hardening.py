"""Adversarial & Red-Team Credibility Hardening Test Suite (11 targeted counterexample regressions).

Every test reproduces an actual red-team counterexample and proves it is deterministically caught:
  T01: Binary cap array NEVER silently inflates active capacitance for rectangular padding (weights 3, 7, 15, 31, 63 + per-bit nets)
  T02: Mutated IR PCell parameters (MIM w_um/l_um, MOS fw_um/l_um/nf) caught by PARAM_GEOMETRY_MISMATCH
  T03: Missing, unknown, unrouted active terminals AND corrupted TRUE_DUMMY tie-offs caught in Gate 2
  T04: Plan checker blocks BOTH net-class downgrade budget bypass AND bogus match-group symbol/count substitution
  T05: GDS diff catches PATH WIDTH mutation (0.2 um -> 0.8 um) on frozen layers & rejects non-unit MAG
  T06: PEX diff rejects merging same-named local nodes across distinct .SUBCKT definitions
  T07: Unified verify_project() + require_constraints blocks cleared constraints & CDL/IR device mismatch
  T08: Incomplete/truncated/wrong-cell Calibre DRC summary CANNOT pass signoff ledger builder
  T09: Manual bare PASS flags without SHA-256 evidence/approvals CANNOT unlock PHYSICAL_VERIFICATION_PASS or TAPEOUT_READY
  T10: Joint shared-pool sensitivity budget guarantees cumulative multi-net/multi-type degradation <= spec margin
  T11: Virtuoso backend enforces strict ViaDef abort, non-destructive candidate views, and multi-shape PCell readback
"""

from __future__ import annotations

import copy
import hashlib
import importlib.util
import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_diff import diff_gds_files
from als.gds_writer import _float_to_gds_real8, _pack_record, write_gds
from als.ir import LayoutCell
from als.pdk import load_pdk
from als.pex_diff import audit_pex_capacitance, load_cap_matrix
from als.plan_checker import init_plan_draft, verify_plan_against_cdl
from als.primitives import place_binary_cap_array
from als.project_verifier import verify_project
from als.renderer import render_svg
from als.sensitivity import MetricMarginSpec, NetSensitivityRow, derive_budgets_from_sensitivity
from als.verifier import verify_layout
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill
from als.virtuoso_runner import build_external_signoff_ledger, parse_calibre_drc_summary


def _load_mod(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestCredibilityHardening(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.smic_pdk_path = ROOT / "profiles" / "smic18mmrf.json"
        cls.smic_pdk = load_pdk(cls.smic_pdk_path)
        cls.sky_pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.sky_pdk = load_pdk(cls.sky_pdk_path)
        ex05_mod = _load_mod(ROOT / "examples" / "05-smic18mmrf-design-lead-analog-macro" / "build.py", "ex05_cred")
        cls.ex05 = ex05_mod.build_design_lead_macro(cls.smic_pdk_path)
        ex01_mod = _load_mod(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_cred")
        cls.ex01 = ex01_mod.build_current_mirror(cls.sky_pdk_path)

    def test_01_binary_cap_array_strict_active_conservation_and_per_bit_nets(self) -> None:
        # Test exact active unit conservation for weights summing to 3, 7, 15, 31, 63 with fixed_edge_units=0!
        for weights in ([1, 2], [1, 2, 4], [1, 2, 4, 8], [1, 2, 4, 8, 16], [1, 2, 4, 8, 16, 32]):
            c = LayoutCell(name=f"cap_test_{sum(weights)}", pdk_name=self.smic_pdk.name)
            res = place_binary_cap_array(
                c, self.smic_pdk, "CBANK", 0.0, 0.0,
                unit_w_um=5.2, unit_h_um=5.2,
                bit_weights=weights, plus_net="VP", minus_net="VM",
                fixed_edge_units=0, add_outer_dummies=True,
            )
            non_dummy = [d for d in c.devices if not d.is_dummy]
            self.assertEqual(len(non_dummy), sum(weights), f"Active cap inflation for weights={weights}!")
            self.assertEqual(len(res["active_units"]), sum(weights))
            self.assertEqual(len(res["fixed_edge_units"]), 0)
            # Every padding cell must be a shorted TRUE_DUMMY tied to (VM, VM)
            for du in res["dummy_units"]:
                self.assertTrue(du.is_dummy)
                self.assertEqual(du.nets["TOP"], "VM")
                self.assertEqual(du.nets["BOT"], "VM")

        # Verify independent per-bit top nets (bit0=B0_N, bit1=B1_N, bit2=B2_N) produce ZERO shorts!
        c_ind = LayoutCell(name="cap_per_bit", pdk_name=self.smic_pdk.name)
        res_ind = place_binary_cap_array(
            c_ind, self.smic_pdk, "CBIT", 0.0, 0.0,
            unit_w_um=5.2, unit_h_um=5.2,
            bit_weights=[1, 2, 4], plus_net="VP", minus_net="VCM",
            bit_top_nets=["BIT0", "BIT1", "BIT2"],
        )
        self.assertEqual(len(res_ind["units_by_bit"]["B0"]), 1)
        self.assertEqual(len(res_ind["units_by_bit"]["B1"]), 2)
        self.assertEqual(len(res_ind["units_by_bit"]["B2"]), 4)
        self.assertTrue(all(u.nets["TOP"] == "BIT2" for u in res_ind["units_by_bit"]["B2"]))
        rep = verify_layout(c_ind, self.smic_pdk)
        self.assertEqual(rep.gates["gate1_drc"].metrics["shorts"], 0, rep.to_markdown())
        self.assertEqual(rep.gates["gate2_lvs_lite"].metrics["physical_shorts"], 0, rep.to_markdown())

    def test_02_mutated_pcell_params_vs_ir_geometry_caught_in_gate2(self) -> None:
        # 1. Mutate MIM w_um from 4.0 -> 8.0 while leaving static IR rectangles unchanged!
        c_mim = copy.deepcopy(self.ex05)
        mim = next(d for d in c_mim.devices if d.kind == "mim_cap" and not d.is_dummy)
        mim.params["w_um"] = 8.0
        rep_mim = verify_layout(c_mim, self.smic_pdk)
        self.assertEqual(rep_mim.verification_level, "FAIL")
        self.assertIn("PARAM_GEOMETRY_MISMATCH", {v.code for v in rep_mim.gates["gate2_lvs_lite"].violations})

        # 2. Mutate MOS fw_um & nf while leaving DIFF/POLY rectangles unchanged!
        c_mos = copy.deepcopy(self.ex05)
        mos = next(d for d in c_mos.devices if d.kind == "nmos" and not d.is_dummy)
        mos.params["fw_um"] = 9.9
        mos.params["nf"] = 6
        rep_mos = verify_layout(c_mos, self.smic_pdk)
        self.assertEqual(rep_mos.verification_level, "FAIL")
        self.assertIn("PARAM_GEOMETRY_MISMATCH", {v.code for v in rep_mos.gates["gate2_lvs_lite"].violations})

    def test_03_unrouted_unknown_missing_and_dummy_terminal_nets_caught(self) -> None:
        # 1. Rewire active MIM TOP to a non-existent net -> MUST catch UNKNOWN_NET!
        c1 = copy.deepcopy(self.ex05)
        mim = next(d for d in c1.devices if d.kind == "mim_cap" and not d.is_dummy)
        mim.nets["TOP"] = "UNROUTED_TEST"
        rep1 = verify_layout(c1, self.smic_pdk)
        self.assertEqual(rep1.verification_level, "FAIL")
        self.assertIn("UNKNOWN_NET", {v.code for v in rep1.gates["gate2_lvs_lite"].violations})

        # 2. Clear active terminal net -> MUST catch MISSING_TERMINAL_NET!
        c2 = copy.deepcopy(self.ex05)
        mim2 = next(d for d in c2.devices if d.kind == "mim_cap" and not d.is_dummy)
        mim2.nets["TOP"] = ""
        rep2 = verify_layout(c2, self.smic_pdk)
        self.assertEqual(rep2.verification_level, "FAIL")
        self.assertIn("MISSING_TERMINAL_NET", {v.code for v in rep2.gates["gate2_lvs_lite"].violations})

        # 3. Corrupt TRUE_DUMMY MIM terminal tie-off -> MUST catch DUMMY_TERMINAL_MISMATCH!
        c3 = copy.deepcopy(self.ex05)
        dum = next(d for d in c3.devices if d.is_dummy and d.kind == "mim_cap" and d.device_role == "TRUE_DUMMY")
        dum.nets["TOP"] = "VOUTP"
        rep3 = verify_layout(c3, self.smic_pdk)
        self.assertEqual(rep3.verification_level, "FAIL")
        self.assertIn("DUMMY_TERMINAL_MISMATCH", {v.code for v in rep3.gates["gate2_lvs_lite"].violations})

        # 4. Corrupt flanking dummy MOS drain tie-off -> MUST also catch DUMMY_TERMINAL_MISMATCH!
        c4 = copy.deepcopy(self.ex05)
        dum_mos = next(d for d in c4.devices if d.is_dummy and "nmos" in d.kind)
        dum_mos.nets["D"] = "VOUTP"
        rep4 = verify_layout(c4, self.smic_pdk)
        self.assertEqual(rep4.verification_level, "FAIL")
        self.assertIn("DUMMY_TERMINAL_MISMATCH", {v.code for v in rep4.gates["gate2_lvs_lite"].violations})

    def test_04_plan_checker_blocks_class_downgrade_and_bogus_match_rows(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl = td / "ota5.cdl"
            cdl.write_text(
                ".SUBCKT OTA5 VIP VIN VOUT IBIAS VDD VSS\n"
                "M_TAIL TAIL IBIAS VSS VSS n18 w=4u l=1u m=2\n"
                "M_BREF IBIAS IBIAS VSS VSS n18 w=4u l=1u m=1\n"
                "M_INP  N1   VIP   TAIL VSS n18 w=6u l=0.5u m=2\n"
                "M_INN  VOUT VIN   TAIL VSS n18 w=6u l=0.5u m=2\n"
                "M_LP   N1   N1    VDD VDD p18 w=8u l=1u m=2\n"
                "M_LN   VOUT N1    VDD VDD p18 w=8u l=1u m=2\n"
                ".ENDS OTA5\n",
                encoding="utf-8",
            )
            intent_p = td / "intent.json"
            intent = {
                "budgets": {"VOUT": {"max_r_ohm": 25.0, "max_c_total_fF": 20.0}},
                "limits": {"signal_max_layer": 2, "max_rms_ratio": 1.5},
            }
            intent_p.write_text(json.dumps(intent), encoding="utf-8")

            draft = init_plan_draft(cdl, "OTA5", intent=intent)
            for net, ninfo in draft["nets"].items():
                if ninfo["class"] in ("sensitive", "bias"):
                    ninfo["max_r_ohm"] = ninfo.get("max_r_ohm") or 30.0
                    ninfo["max_c_total_fF"] = ninfo.get("max_c_total_fF") or 25.0
            draft["floorplans"]["alternatives"][0]["rejected_reason"] = "Excessive VIP/VIN crossover"

            # Bypass 1: Downgrade VOUT class to 'signal' and weaken external C budget to 999 -> MUST BLOCK!
            p_cls = copy.deepcopy(draft)
            p_cls["nets"]["VOUT"]["class"] = "signal"
            p_cls["nets"]["VOUT"]["max_c_total_fF"] = 999.0
            p1 = td / "p_cls.json"
            p1.write_text(json.dumps(p_cls), encoding="utf-8")
            r1 = verify_plan_against_cdl(p1, cdl, "OTA5", intent_path=intent_p)
            self.assertEqual(r1["status"], "BLOCKED", r1)
            self.assertTrue(any("weakened external intent max_c_total_fF" in m for m in r1["gates"]["P1_budgets_layers"]))

            # Bypass 2: Replace match rows with bogus ["XYXY", "YXYX"] * 4 -> MUST BLOCK!
            p_rows = copy.deepcopy(draft)
            p_rows["match_groups"][0]["rows"] = ["XYXY", "YXYX"] * 4
            p2 = td / "p_rows.json"
            p2.write_text(json.dumps(p_rows), encoding="utf-8")
            r2 = verify_plan_against_cdl(p2, cdl, "OTA5", intent_path=intent_p)
            self.assertEqual(r2["status"], "BLOCKED", r2)
            self.assertTrue(any("unmapped symbols" in m for m in r2["gates"]["P3_matching_collectors"]))

            # Bypass 3: Valid symbols A/B but inflated count ["ABAB", "BABA"] * 2 -> MUST BLOCK on unit count conservation!
            p_cnt = copy.deepcopy(draft)
            diff_mg = next(m for m in p_cnt["match_groups"] if m["name"].startswith("DIFF_"))
            diff_mg["rows"] = ["ABAB", "BABA", "ABAB", "BABA"]
            p3 = td / "p_cnt.json"
            p3.write_text(json.dumps(p_cnt), encoding="utf-8")
            r3 = verify_plan_against_cdl(p3, cdl, "OTA5", intent_path=intent_p)
            self.assertEqual(r3["status"], "BLOCKED", r3)
            self.assertTrue(any("unit count conservation" in m for m in r3["gates"]["P3_matching_collectors"]))

    def test_05_gds_diff_catches_path_width_mutation_on_frozen_layer(self) -> None:
        def _sstr(s: str) -> bytes:
            b = s.encode("ascii")
            return b + (b"\x00" if len(b) % 2 else b"")

        def _make_path_gds(path_w_dbu: int, mag: float = 1.0) -> bytes:
            hdr = (
                _pack_record(0x0002, struct.pack(">H", 600))
                + _pack_record(0x0102, struct.pack(">12h", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_record(0x0206, _sstr("PATH_LIB"))
                + _pack_record(0x0305, _float_to_gds_real8(1e-3) + _float_to_gds_real8(1e-9))
            )
            path_el = (
                _pack_record(0x0900)
                + _pack_record(0x0D02, struct.pack(">h", 61))
                + _pack_record(0x0E02, struct.pack(">h", 0))
                + _pack_record(0x2102, struct.pack(">h", 0))
                + _pack_record(0x0F03, struct.pack(">i", path_w_dbu))
                + _pack_record(0x1003, struct.pack(">4i", 0, 0, 10000, 0))
                + _pack_record(0x1100)
            )
            sref_el = b""
            if abs(mag - 1.0) > 1e-6:
                sref_el = (
                    _pack_record(0x0A00)
                    + _pack_record(0x1206, _sstr("SUB"))
                    + _pack_record(0x1A01, struct.pack(">H", 0))
                    + _pack_record(0x1B05, _float_to_gds_real8(mag))
                    + _pack_record(0x1003, struct.pack(">2i", 0, 0))
                    + _pack_record(0x1100)
                )
            top = (
                _pack_record(0x0502, struct.pack(">12h", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_record(0x0606, _sstr("TOP"))
                + path_el
                + sref_el
                + _pack_record(0x0700)
            )
            return hdr + top + _pack_record(0x0400)

        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            g_old = td / "w02.gds"
            g_new = td / "w08.gds"
            g_old.write_bytes(_make_path_gds(200))  # 0.2 um
            g_new.write_bytes(_make_path_gds(800))  # 0.8 um

            res = diff_gds_files(g_old, g_new, "TOP", freeze_layers=["61/0"])
            self.assertEqual(res["status"], "FAIL", res)
            self.assertIn("61/0", res["changed_layers"])
            self.assertIn("61/0", res["frozen_violations"])

            # Non-unit magnification MUST NOT silently pass in pure-Python mode!
            g_mag = td / "mag.gds"
            g_mag.write_bytes(_make_path_gds(200, mag=2.0))
            try:
                import klayout.db  # type: ignore  # noqa: F401
                has_kl = True
            except Exception:
                has_kl = False
            if not has_kl:
                with self.assertRaises(NotImplementedError):
                    diff_gds_files(g_old, g_mag, "TOP")

    def test_06_pex_diff_rejects_cross_subckt_local_net_merging(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            p_hier = td / "hier.pex"
            p_hier.write_text(
                ".subckt A out clk\n"
                "C1 out clk 1f\n"
                ".ends\n"
                ".subckt B out clk\n"
                "C2 out clk 8f\n"
                ".ends\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx:
                load_cap_matrix(p_hier)
            self.assertIn("HIERARCHICAL_PEX_UNFLATTENED", str(ctx.exception))

            # Explicit scope_subckts=True keeps A.out/A.clk (1 fF) and B.out/B.clk (8 fF) strictly separate!
            caps, _ = load_cap_matrix(p_hier, scope_subckts=True)
            self.assertEqual(float(caps[("A.clk", "A.out")]), 1.0)
            self.assertEqual(float(caps[("B.clk", "B.out")]), 8.0)
            self.assertNotIn(("clk", "out"), caps)

            # Selecting single flat top_subckt="B" reads ONLY B (8 fF, not 9 fF)!
            caps_b, _ = load_cap_matrix(p_hier, top_subckt="B")
            self.assertEqual(float(caps_b[("clk", "out")]), 8.0)

    def test_07_cleared_constraints_caught_by_require_constraints_and_verify_project(self) -> None:
        # 1. Clearing all constraints on Example 05 flags GEOMETRY_PRECHECK_ONLY and FAILS require_constraints=True!
        c_empty = copy.deepcopy(self.ex05)
        c_empty.matching_groups.clear()
        c_empty.diff_pairs.clear()
        c_empty.net_budgets.clear()
        rep_soft = verify_layout(c_empty, self.smic_pdk)
        self.assertEqual(rep_soft.gates["gate4_beyond_drc"].metrics["constraint_scope"], "GEOMETRY_PRECHECK_ONLY")
        rep_hard = verify_layout(c_empty, self.smic_pdk, require_constraints=True)
        self.assertEqual(rep_hard.verification_level, "FAIL")
        self.assertIn("MISSING_REQUIRED_CONSTRAINTS", {v.code for v in rep_hard.gates["gate4_beyond_drc"].violations})

        # 2. End-to-end verify_project() binding CDL <-> Intent <-> Plan <-> Layout IR <-> GDS on Example 01!
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            mg_name = self.ex01.matching_groups[0].name
            cdl = td / "cm.cdl"
            cdl.write_text(
                ".SUBCKT sky130_abba_current_mirror IREF IOUT VG VSS\n"
                "M_REF IREF VG VSS VSS nfet w=5.2u l=0.5u m=4\n"
                "M_OUT IOUT VG VSS VSS nfet w=5.2u l=0.5u m=4\n"
                ".ENDS sky130_abba_current_mirror\n",
                encoding="utf-8",
            )
            intent_p = td / "intent.json"
            intent = {
                "budgets": {"VG": {"max_r_ohm": 60.0, "max_c_total_fF": 50.0}},
                "match": {mg_name: ["M_REF", "M_OUT"]},
            }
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

            cm_good = copy.deepcopy(self.ex01)
            ir_good = cm_good.save_json(td / "cm_good.layout.json")
            gds_p = td / "cm.gds"
            write_gds(cm_good, self.sky_pdk, gds_p)
            svg_p = td / "cm.svg"
            render_svg(cm_good, self.sky_pdk, svg_p)

            res_ok = verify_project(cdl, "sky130_abba_current_mirror", plan_p, ir_good, self.sky_pdk_path, intent_path=intent_p, gds_path=gds_p, preview_path=svg_p)
            self.assertEqual(res_ok["status"], "INTERNAL_CHECK_PASS", res_ok)

            # Now clear matching_groups & net_budgets in IR -> verify_project MUST FAIL!
            cm_cheated = copy.deepcopy(self.ex01)
            cm_cheated.matching_groups.clear()
            cm_cheated.net_budgets.clear()
            ir_bad = cm_cheated.save_json(td / "cm_bad.layout.json")
            res_bad = verify_project(cdl, "sky130_abba_current_mirror", plan_p, ir_bad, self.sky_pdk_path, intent_path=intent_p, gds_path=gds_p, preview_path=svg_p)
            self.assertEqual(res_bad["status"], "FAIL")
            self.assertTrue(any("MISSING_IR_MATCHING_GROUPS" in e for e in res_bad["errors"]))
            self.assertTrue(any("MISSING_IR_NET_BUDGET" in e for e in res_bad["errors"]))

    def test_08_incomplete_truncated_or_wrong_cell_calibre_drc_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            # Case 1: Summary-only truncated report (executed=200, total=7, 0 RULECHECK lines) -> MUST RAISE!
            drc_trunc = td / "trunc.sum"
            drc_trunc.write_text(
                "TOTAL DRC RuleChecks Executed:   200\n"
                "TOTAL DRC Results Generated:     7 (7)\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx1:
                parse_calibre_drc_summary(drc_trunc)
            self.assertIn("INCOMPLETE_DRC_SUMMARY", str(ctx1.exception))

            # Case 2: Partial RULECHECK lines (1 parsed != 200 executed) -> MUST RAISE!
            drc_part = td / "part.sum"
            drc_part.write_text(
                "RULECHECK BD_1 .......... TOTAL Result Count = 7 (7)\n"
                "TOTAL DRC RuleChecks Executed:   200\n"
                "TOTAL DRC Results Generated:     7 (7)\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx2:
                parse_calibre_drc_summary(drc_part)
            self.assertIn("TRUNCATED_DRC_SUMMARY", str(ctx2.exception))

            # Case 3: Wrong Layout Primary Cell -> MUST RAISE!
            drc_wrong = td / "wrong_cell.sum"
            drc_wrong.write_text(
                "Layout Primary Cell:       OTHER_CELL\n"
                "RULECHECK M1_1 .......... TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed:   1\n"
                "TOTAL DRC Results Generated:     0 (0)\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx3:
                parse_calibre_drc_summary(drc_wrong, expected_top_cell="MY_TOP")
            self.assertIn("DRC_PRIMARY_CELL_MISMATCH", str(ctx3.exception))

    def test_09_forged_manual_pass_flags_cannot_unlock_tapeout_ready(self) -> None:
        cell = copy.deepcopy(self.ex05)
        with tempfile.TemporaryDirectory() as tmp:
            svg_p = Path(tmp) / "prev.svg"
            render_svg(cell, self.smic_pdk, svg_p)
            # 1. Missing bound_layout_sha256 + bare PASS stages -> MUST FAIL!
            rep1 = verify_layout(
                cell, self.smic_pdk, visual_preview_path=str(svg_p),
                external_signoff_override={
                    "Foundry DRC (Magic / Calibre)": "PASS",
                    "Foundry LVS (Netgen / Calibre)": "PASS",
                    "Foundry ERC / Antenna / CMP Density": "PASS",
                    "Distributed PEX + Full-PVT/MC Post-Sim": "PASS",
                },
                visual_review_status="PASS",
                human_approval_status="PASS",
            )
            self.assertEqual(rep1.verification_level, "FAIL")
            self.assertIn("MISSING_SIGNOFF_BINDING", {v.code for v in rep1.gates["gate6_artifacts"].violations})

            # 2. Valid REAL on-disk external tool evidence, yet bare visual_review/human_approval="PASS" WITHOUT bound approval records -> capped at PHYSICAL_VERIFICATION_PASS!
            td = Path(tmp)
            gds_p = td / "ex05.gds"
            write_gds(cell, self.smic_pdk, gds_p)
            drc_f = td / "drc.sum"
            drc_f.write_text(f"Layout Primary Cell: {cell.name}\nRULECHECK M1_1 .......... TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
            lvs_f = td / "lvs.rep"
            lvs_f.write_text(f"  CORRECT        {cell.name}    {cell.name}\n Ports: 8 8\n Nets: 8 8\n Total Inst: 23 23\n", encoding="utf-8")
            ant_f = td / "ant.sum"
            ant_f.write_text(f"Layout Primary Cell: {cell.name}\nRULECHECK ANT_1 ......... TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
            erc_f = td / "erc.sum"
            erc_f.write_text(f"Layout Primary Cell: {cell.name}\nRULECHECK ERC_1 ......... TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
            dens_f = td / "dens.sum"
            dens_f.write_text(f"Layout Primary Cell: {cell.name}\nRULECHECK DENS_1 ........ TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
            net_f = td / "sim.pex.netlist"
            net_f.write_text("R1 n1 n2 1.0\nC1 n1 0 0.5f\n", encoding="utf-8")
            sim_f = td / "sim.json"
            sim_f.write_text(
                json.dumps(
                    {
                        "overall": "PASS",
                        "extracted_netlist_file": net_f.name,
                        "extracted_netlist_sha256": hashlib.sha256(net_f.read_bytes()).hexdigest(),
                        "corners": ["TT", "FF", "SS"],
                        "temperatures": [-40, 27, 125],
                        "corner_results": {
                            "TT": {"PM": 64.5, "status": "PASS"},
                            "FF": {"PM": 64.1, "status": "PASS"},
                            "SS": {"PM": 64.8, "status": "PASS"},
                        },
                        "mc_samples": 100,
                        "mc_failed_samples": 0,
                        "mc_non_converged": 0,
                        "mc_stats": {"samples": 100, "mean": 64.5, "std": 0.4},
                        "metrics": [{"metric": "PM", "pre": 65.0, "post": 64.5, "status": "PASS"}],
                    }
                ),
                encoding="utf-8",
            )
            ext_only = {
                "bound_layout_sha256": cell.sha256(),
                "bound_gds_sha256": hashlib.sha256(gds_p.read_bytes()).hexdigest(),
                "stages": {
                    "Foundry DRC (Magic / Calibre)": "PASS",
                    "Foundry LVS (Netgen / Calibre)": "PASS",
                    "Foundry ERC": "PASS",
                    "Foundry Antenna": "PASS",
                    "Foundry CMP Density": "PASS",
                    "Distributed PEX + Full-PVT/MC Post-Sim": "PASS",
                },
                "evidence": {
                    "calibre_drc": {"file": drc_f.name, "path": str(drc_f), "sha256": hashlib.sha256(drc_f.read_bytes()).hexdigest(), "executed_rules": 1, "module_clean": True},
                    "calibre_lvs": {"file": lvs_f.name, "path": str(lvs_f), "sha256": hashlib.sha256(lvs_f.read_bytes()).hexdigest(), "top_cell": cell.name, "clean": True},
                    "calibre_erc": {"file": erc_f.name, "path": str(erc_f), "sha256": hashlib.sha256(erc_f.read_bytes()).hexdigest(), "full_chip_clean": True},
                    "calibre_antenna": {"file": ant_f.name, "path": str(ant_f), "sha256": hashlib.sha256(ant_f.read_bytes()).hexdigest(), "full_chip_clean": True},
                    "calibre_density": {"file": dens_f.name, "path": str(dens_f), "sha256": hashlib.sha256(dens_f.read_bytes()).hexdigest(), "full_chip_clean": True},
                    "pex_postsim": {"file": sim_f.name, "path": str(sim_f), "sha256": hashlib.sha256(sim_f.read_bytes()).hexdigest(), "status": "PASS"},
                },
            }
            rep2 = verify_layout(
                cell, self.smic_pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p),
                external_signoff_override=ext_only,
                visual_review_status="PASS",
                human_approval_status="PASS",
            )
            self.assertNotEqual(rep2.verification_level, "TAPEOUT_READY")
            self.assertEqual(rep2.verification_level, "PHYSICAL_VERIFICATION_PASS")

    def test_10_sensitivity_budget_prevents_cumulative_overallocation(self) -> None:
        # Exact red-team counterexample: PM_deg max drop = 4.0 deg, 5 nets each with -0.1 deg/fF coupling!
        margins = [MetricMarginSpec(name="PM_deg", pre_value=65.0, max_degradation_abs=4.0)]
        sens = [
            NetSensitivityRow(net=f"NET_{i}", role="HIGH_Z", d_metric_per_fF_coup={"PM_deg": -0.1})
            for i in range(5)
        ]
        budgets = derive_budgets_from_sensitivity(margins, sens, safety_factor=0.5)
        total_degr = sum(0.1 * (b.max_c_coup_fF or 0.0) for b in budgets)
        self.assertLessEqual(total_degr, 2.0 + 1e-6)  # 4.0 * 0.5 = 2.0 deg <= 4.0 deg!

        # Even at safety_factor=1.0 across mixed C_gnd + R_series + C_coup on multiple nets, cumulative <= 4.0 deg!
        sens_mix = [
            NetSensitivityRow(
                net=f"M_{i}", role="SIGNAL",
                d_metric_per_fF={"PM_deg": -0.1},
                d_metric_per_ohm={"PM_deg": -0.02},
                d_metric_per_fF_coup={"PM_deg": -0.1},
            )
            for i in range(3)
        ]
        bmix = derive_budgets_from_sensitivity(margins, sens_mix, safety_factor=1.0)
        tot_mix = sum(
            0.1 * (b.max_c_total_fF or 0.0) + 0.02 * (b.max_r_ohm or 0.0) + 0.1 * (b.max_c_coup_fF or 0.0)
            for b in bmix
        )
        self.assertLessEqual(tot_mix, 4.0 + 0.05)

    def test_11_virtuoso_backend_strict_viadef_baseline_guard_and_multishape_readback(self) -> None:
        il_lib = (ROOT / "backends" / "virtuoso" / "analog_lay_lib.il").read_text(encoding="utf-8")
        check_skill_paren_balance(il_lib)
        self.assertIn("als_open_candidate_cell(", il_lib)
        self.assertIn("Refusing to overwrite existing view", il_lib)
        self.assertIn("[ALS][FATAL] ViaDef", il_lib)
        self.assertIn("procedure(als_inst_term_shapes(", il_lib)
        self.assertIn("procedure(als_verify_pcell_readback(", il_lib)
        self.assertIn("procedure(als_verify_terminal_landing(", il_lib)

        with tempfile.TemporaryDirectory() as tmp:
            out_il = Path(tmp) / "ex05_pcell.il"
            emit_virtuoso_skill(self.ex05, self.smic_pdk, out_il, mode="pcell")
            code = out_il.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            self.assertIn("als_open_candidate_cell(", code)  # Non-destructive candidate view!
            self.assertIn("als_verify_pcell_readback(inst", code)
            self.assertIn("als_verify_terminal_landing(", code)
            self.assertIn('" t)', code)  # Strict ViaDef mode enabled!


if __name__ == "__main__":
    unittest.main()
