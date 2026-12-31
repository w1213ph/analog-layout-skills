"""End-to-end tests for all 3 SKY130 examples, GDSII binary writer, native PCell Virtuoso emitter, sensitivity budgets, and CLI."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_diff import inspect_gds_integrity
from als.gds_writer import inspect_gds, write_gds
from als.pdk import load_pdk
from als.project_verifier import verify_project
from als.renderer import render_svg
from als.sensitivity import (
    MetricMarginSpec,
    NetSensitivityRow,
    compare_pre_post_metrics,
    derive_budgets_from_sensitivity,
    pole_shift_percent,
)
from als.verifier import verify_layout
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill
from als.virtuoso_runner import parse_calibre_erc_summary


def _load_module(path: Path, mod_name: str):
    spec = importlib.util.spec_from_file_location(mod_name, path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestExamplesAndBackends(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.pdk = load_pdk(cls.pdk_path)

    def _assert_example_clean(self, cell) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            gds_p = td / f"{cell.name}.gds"
            il_flat_p = td / f"{cell.name}.il"
            il_pcell_p = td / f"{cell.name}_pcell.il"
            svg_p = td / f"{cell.name}.svg"

            stats = write_gds(cell, self.pdk, gds_p)
            self.assertGreater(stats["bytes"], 200)
            check = inspect_gds(gds_p)
            self.assertTrue(check["valid"])
            self.assertIn(cell.name, check["structures"])

            render_svg(cell, self.pdk, svg_p)
            rep = verify_layout(cell, self.pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p))
            self.assertEqual(rep.verification_level, "INTERNAL_CHECK_PASS", rep.to_markdown())
            self.assertEqual(rep.beyond_drc_score, 100.0, rep.to_markdown())
            for gk in ("gate1_drc", "gate2_lvs_lite", "gate3_density", "gate4_beyond_drc", "gate5_parasitics", "gate6_artifacts"):
                self.assertEqual(rep.gates[gk].status, "PASS", f"{gk} failed:\n{rep.to_markdown()}")

            emit_virtuoso_skill(cell, self.pdk, il_flat_p, mode="flat")
            emit_virtuoso_skill(cell, self.pdk, il_pcell_p, mode="pcell")
            flat_code = il_flat_p.read_text(encoding="utf-8")
            pcell_code = il_pcell_p.read_text(encoding="utf-8")
            check_skill_paren_balance(flat_code)
            check_skill_paren_balance(pcell_code)
            self.assertIn("als_pcell_inst(", pcell_code)
            self.assertNotIn('als_rect(cv "DIFF"', pcell_code)

    def test_example_01_current_mirror_passes_strict(self) -> None:
        mod = _load_module(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_mod")
        self._assert_example_clean(mod.build_current_mirror(self.pdk_path))

    def test_example_02_folded_ota_passes_strict(self) -> None:
        mod = _load_module(ROOT / "examples" / "02-sky130-folded-ota" / "build.py", "ex02_mod")
        self._assert_example_clean(mod.build_folded_ota(self.pdk_path))

    def test_example_03_dense_dac_arch_passes_strict(self) -> None:
        mod = _load_module(ROOT / "examples" / "03-dense-dac-architecture" / "build.py", "ex03_mod")
        self._assert_example_clean(mod.build_dense_dac_arch(self.pdk_path))

    def test_example_04_smic18mmrf_pcell_mirror_passes_strict(self) -> None:
        smic_pdk_path = ROOT / "profiles" / "smic18mmrf.json"
        smic_pdk = load_pdk(smic_pdk_path)
        mod = _load_module(ROOT / "examples" / "04-smic18mmrf-pcell-mirror" / "build.py", "ex04_mod")
        cell = mod.build_smic18mmrf_mirror(smic_pdk_path)
        self.assertAlmostEqual(cell.symmetry_axis_x or 0.0, 0.0, places=3)
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            gds_p = td / f"{cell.name}.gds"
            il_pcell_p = td / f"{cell.name}_pcell.il"
            svg_p = td / f"{cell.name}.svg"
            write_gds(cell, smic_pdk, gds_p)
            render_svg(cell, smic_pdk, svg_p)
            rep = verify_layout(cell, smic_pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p))
            self.assertEqual(rep.verification_level, "INTERNAL_CHECK_PASS", rep.to_markdown())
            self.assertEqual(rep.beyond_drc_score, 100.0, rep.to_markdown())
            emit_virtuoso_skill(cell, smic_pdk, il_pcell_p, lib_name="ALS_SMIC18MMRF_DEMO", mode="pcell")
            pcell_code = il_pcell_p.read_text(encoding="utf-8")
            check_skill_paren_balance(pcell_code)
            self.assertIn('"smic18mmrf" "n18_ckt"', pcell_code)
            self.assertTrue(
                "als_pcell_inst_aligned(" in pcell_code or "als_pcell_inst(" in pcell_code,
                "Expected native PCell instantiation call in emitted SKILL!",
            )

    def test_example_05_smic18mmrf_design_lead_macro_passes_strict(self) -> None:
        smic_pdk_path = ROOT / "profiles" / "smic18mmrf.json"
        smic_pdk = load_pdk(smic_pdk_path)
        mod = _load_module(ROOT / "examples" / "05-smic18mmrf-design-lead-analog-macro" / "build.py", "ex05_mod")
        cell = mod.build_design_lead_macro(smic_pdk_path)
        self.assertAlmostEqual(cell.symmetry_axis_x or 0.0, 0.0, places=3)
        self.assertGreaterEqual(len(cell.interface_contracts), 1)
        self.assertGreaterEqual(len(cell.chain_symmetries), 1)
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            gds_p = td / f"{cell.name}.gds"
            il_pcell_p = td / f"{cell.name}_pcell.il"
            svg_p = td / f"{cell.name}.svg"
            write_gds(cell, smic_pdk, gds_p)
            render_svg(cell, smic_pdk, svg_p)
            rep = verify_layout(cell, smic_pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p))
            self.assertEqual(rep.verification_level, "INTERNAL_CHECK_PASS", rep.to_markdown())
            self.assertEqual(rep.beyond_drc_score, 100.0, rep.to_markdown())
            emit_virtuoso_skill(cell, smic_pdk, il_pcell_p, lib_name="ALS_SMIC18MMRF_DEMO", mode="pcell")
            pcell_code = il_pcell_p.read_text(encoding="utf-8")
            check_skill_paren_balance(pcell_code)
            self.assertIn('"smic18mmrf" "n18_ckt"', pcell_code)
            self.assertIn('"smic18mmrf" "mim2_ckt"', pcell_code)

    def test_example_06_smic18mmrf_miller_ota_closed_loop(self) -> None:
        smic_pdk_path = ROOT / "profiles" / "smic18mmrf.json"
        smic_pdk = load_pdk(smic_pdk_path)
        self.assertAlmostEqual(smic_pdk.mfg_grid_um, 0.001, places=6)
        mod = _load_module(ROOT / "examples" / "06-smic18mmrf-two-stage-miller-ota" / "build.py", "ex06_mod")
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl_p = mod.emit_ota_cdl(td / "smic18mmrf_miller_ota.cdl")
            intent_p, plan_p = mod.emit_ota_intent_and_plan(cdl_p, td / "intent.json", td / "plan.json")
            cell = mod.build_two_stage_miller_ota(smic_pdk_path)
            self.assertAlmostEqual(cell.symmetry_axis_x or 0.0, 0.0, places=3)
            self.assertEqual(len(cell.devices), 55)
            self.assertEqual(len([d for d in cell.devices if not d.is_dummy]), 41)
            ir_p = cell.save_json(td / f"{cell.name}.layout.json")
            gds_p = td / f"{cell.name}.gds"
            il_pcell_p = td / f"{cell.name}_pcell.il"
            svg_p = td / f"{cell.name}.svg"
            write_gds(cell, smic_pdk, gds_p)
            render_svg(cell, smic_pdk, svg_p)
            rep = verify_layout(cell, smic_pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p))
            self.assertEqual(rep.verification_level, "INTERNAL_CHECK_PASS", rep.to_markdown())
            self.assertEqual(rep.beyond_drc_score, 100.0, rep.to_markdown())

            emit_virtuoso_skill(cell, smic_pdk, il_pcell_p, lib_name="ALS_OTA_DEMO", mode="pcell")
            pcell_code = il_pcell_p.read_text(encoding="utf-8")
            check_skill_paren_balance(pcell_code)
            for master in ('"n18_ckt"', '"p18_ckt"', '"mim2_ckt"', '"rpposab_ckt"'):
                self.assertIn(master, pcell_code)

            vp = verify_project(
                source_cdl=cdl_p,
                top_cell="smic18mmrf_miller_ota",
                plan_path=plan_p,
                layout_path=ir_p,
                pdk_path=smic_pdk_path,
                intent_path=intent_p,
                gds_path=gds_p,
                preview_path=svg_p,
                mode="engineering",
                require_level="internal",
                gds_mode="flat",
            )
            self.assertEqual(vp["exit_code"], 0, vp)
            self.assertEqual(vp["status"], "INTERNAL_CHECK_PASS", vp)
            self.assertEqual(vp["errors"], [], vp)

    def test_calibre_erc_summary_parser_clean_and_violation(self) -> None:
        clean_erc = (
            "=== CALIBRE::ERC-H SUMMARY REPORT\n"
            "Layout Primary Cell:          demo_ota\n"
            "RULECHECK ptd_to_power .................. TOTAL Result Count = 0  (0)\n"
            "RULECHECK nwell_floating ................ NOT EXECUTED\n"
            "RULECHECK nwell_not_to_power ............ TOTAL Result Count = 0  (0)\n"
            "TOTAL ERC RuleChecks Executed:               2\n"
            "TOTAL ERC RuleCheck Results Generated:       0 (0)\n"
            "TOTAL ERC PATHCHK Operations Executed:       3\n"
        )
        bad_erc = (
            "=== CALIBRE::ERC-H SUMMARY REPORT\n"
            "Layout Primary Cell:          demo_ota\n"
            "RULECHECK ptd_to_power .................. TOTAL Result Count = 0  (0)\n"
            "RULECHECK nwell_not_to_power ............ TOTAL Result Count = 1  (1)\n"
            "TOTAL ERC RuleChecks Executed:               2\n"
            "TOTAL ERC RuleCheck Results Generated:       1 (1)\n"
            "TOTAL ERC PATHCHK Operations Executed:       3\n"
        )
        trunc_erc = (
            "=== CALIBRE::ERC-H SUMMARY REPORT\n"
            "Layout Primary Cell:          demo_ota\n"
            "RULECHECK ptd_to_power .................. TOTAL Result Count = 0  (0)\n"
            "TOTAL ERC RuleChecks Executed:               2\n"
            "TOTAL ERC RuleCheck Results Generated:       0 (0)\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            p_ok = td / "erc_ok.rep"
            p_bad = td / "erc_bad.rep"
            p_tr = td / "erc_trunc.rep"
            p_ok.write_text(clean_erc, encoding="utf-8")
            p_bad.write_text(bad_erc, encoding="utf-8")
            p_tr.write_text(trunc_erc, encoding="utf-8")

            r_ok = parse_calibre_erc_summary(p_ok, expected_top_cell="demo_ota")
            self.assertTrue(r_ok["module_clean"])
            self.assertTrue(r_ok["full_chip_clean"])
            self.assertEqual(r_ok["executed_rules"], 2)
            self.assertEqual(r_ok["pathchk_executed"], 3)

            r_bad = parse_calibre_erc_summary(p_bad, expected_top_cell="demo_ota")
            self.assertFalse(r_bad["module_clean"])
            self.assertFalse(r_bad["full_chip_clean"])
            self.assertEqual(r_bad["module_violations"], {"nwell_not_to_power": 1})

            with self.assertRaises(ValueError):
                parse_calibre_erc_summary(p_tr, expected_top_cell="demo_ota")

    def test_gds_endlib_zero_padding_and_garbage_rejection(self) -> None:
        mod = _load_module(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_gds_pad")
        cell = mod.build_current_mirror(self.pdk_path)
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            base_gds = td / "base.gds"
            pad_gds = td / "padded_2048.gds"
            bad_gds = td / "trailing_garbage.gds"
            write_gds(cell, self.pdk, base_gds)
            raw = base_gds.read_bytes()
            rem = (2048 - (len(raw) % 2048)) % 2048
            pad_bytes = b"\x00" * (rem if rem > 0 else 2048)
            pad_gds.write_bytes(raw + pad_bytes)
            bad_gds.write_bytes(raw + b"\x00\x00\xDE\xAD")

            self.assertTrue(inspect_gds(pad_gds)["valid"])
            integ = inspect_gds_integrity(pad_gds, cell.name, self.pdk.mfg_grid_um)
            self.assertEqual(integ["status"], "PASS", integ)
            self.assertEqual(integ["total_offgrid_vertices"], 0)

            with self.assertRaises(ValueError):
                inspect_gds(bad_gds)
            with self.assertRaises(ValueError):
                inspect_gds_integrity(bad_gds, cell.name, self.pdk.mfg_grid_um)

    def test_skill_paren_balance_and_helper_lib(self) -> None:
        check_skill_paren_balance('(procedure foo() (let ((x 1)) x))')
        with self.assertRaises(ValueError):
            check_skill_paren_balance('(procedure foo() (let ((x 1)) x)')
        il_lib = (ROOT / "backends" / "virtuoso" / "analog_lay_lib.il").read_text(encoding="utf-8")
        check_skill_paren_balance(il_lib)
        self.assertIn("procedure(als_pcell_inst(", il_lib)

    def test_sensitivity_budget_and_pre_post_auditor(self) -> None:
        f_pre, f_post, dpct = pole_shift_percent(1e6, 100.0, 10.0)
        self.assertAlmostEqual(f_pre, 1.5915, places=3)
        self.assertAlmostEqual(dpct, -9.09, places=1)

        margins = [
            MetricMarginSpec(name="GBW_MHz", pre_value=50.0, max_degradation_pct=6.0, direction="higher_is_better"),
            MetricMarginSpec(name="PM_deg", pre_value=68.0, max_degradation_abs=4.0, direction="higher_is_better"),
        ]
        sens = [
            NetSensitivityRow(
                net="V_HIGHZ",
                role="HIGH_Z",
                d_metric_per_fF={"GBW_MHz": -0.15, "PM_deg": -0.20},
                d_metric_per_ohm={"PM_deg": -0.05},
                aggressor_nets=["CLK_DIG"],
            ),
            NetSensitivityRow(net="AVDD", role="POWER", i_rms_mA=2.0),
        ]
        budgets = derive_budgets_from_sensitivity(margins, sens, safety_factor=0.5)
        b_hz = [b for b in budgets if b.net == "V_HIGHZ"][0]
        self.assertIsNotNone(b_hz.max_c_total_fF)
        self.assertLessEqual(b_hz.max_c_total_fF, 15.0)
        self.assertTrue(b_hz.require_shielded)
        self.assertIn("CLK_DIG", b_hz.forbid_crossover_nets)

        cmp_ok = compare_pre_post_metrics(margins, {"GBW_MHz": 48.0, "PM_deg": 65.5})
        self.assertEqual(cmp_ok["overall"], "PASS")
        cmp_bad = compare_pre_post_metrics(margins, {"GBW_MHz": 42.0, "PM_deg": 65.5})
        self.assertEqual(cmp_bad["overall"], "FAIL")

    def test_cli_verify_layout_tier_enforcement(self) -> None:
        mod = _load_module(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_cli")
        cell = mod.build_current_mirror(self.pdk_path)
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            ir_p = cell.save_json(td / "cm.layout.json")
            svg_p = td / "preview.svg"
            render_svg(cell, self.pdk, svg_p)
            # --strict passes at INTERNAL_CHECK_PASS
            r1 = subprocess.run(
                [sys.executable, str(ROOT / "scripts" / "verify_layout.py"), "--layout", str(ir_p), "--pdk", str(self.pdk_path), "--preview", str(svg_p), "--strict"],
                capture_output=True,
                text=True,
            )
            self.assertEqual(r1.returncode, 0, r1.stdout + r1.stderr)
            self.assertIn("INTERNAL_CHECK_PASS", r1.stdout)
            # --require-tapeout-ready MUST fail when external signoff is NOT RUN!
            r2 = subprocess.run(
                [sys.executable, str(ROOT / "scripts" / "verify_layout.py"), "--layout", str(ir_p), "--pdk", str(self.pdk_path), "--preview", str(svg_p), "--require-tapeout-ready"],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(r2.returncode, 0)


if __name__ == "__main__":
    unittest.main()
