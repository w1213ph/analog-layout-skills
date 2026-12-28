"""End-to-end tests for all 3 progressive examples, GDSII binary writer, Virtuoso SKILL emitter, and CLI scripts."""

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

from als.gds_writer import inspect_gds, write_gds
from als.pdk import load_pdk
from als.renderer import render_svg
from als.verifier import verify_layout
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill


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
        rep = verify_layout(cell, self.pdk, visual_preview_path="preview.png")
        self.assertEqual(rep.overall_status, "PASS", rep.to_markdown())
        self.assertEqual(rep.beyond_drc_score, 100.0, rep.to_markdown())
        self.assertEqual(len(rep.gates["gate1_drc"].violations), 0)
        self.assertEqual(len(rep.gates["gate2_lvs_lite"].violations), 0)
        self.assertEqual(len(rep.gates["gate3_density"].violations), 0)
        self.assertEqual(len(rep.gates["gate4_beyond_drc"].violations), 0)
        self.assertEqual(len(rep.gates["gate5_parasitics"].violations), 0)

        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            gds_p = td / f"{cell.name}.gds"
            il_p = td / f"{cell.name}.il"
            svg_p = td / f"{cell.name}.svg"

            stats = write_gds(cell, self.pdk, gds_p)
            self.assertGreater(stats["bytes"], 200)
            self.assertGreater(stats["boundaries"], 20)
            check = inspect_gds(gds_p)
            self.assertTrue(check["valid"])
            self.assertIn(cell.name, check["structures"])

            emit_virtuoso_skill(cell, self.pdk, il_p)
            check_skill_paren_balance(il_p.read_text(encoding="utf-8"))

            render_svg(cell, self.pdk, svg_p, report=rep)
            svg_txt = svg_p.read_text(encoding="utf-8")
            self.assertIn("<svg", svg_txt)
            self.assertIn(cell.name, svg_txt)

    def test_example_01_current_mirror_passes_strict(self) -> None:
        mod = _load_module(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_mod")
        self._assert_example_clean(mod.build_current_mirror(self.pdk_path))

    def test_example_02_folded_ota_passes_strict(self) -> None:
        mod = _load_module(ROOT / "examples" / "02-sky130-folded-ota" / "build.py", "ex02_mod")
        self._assert_example_clean(mod.build_folded_ota(self.pdk_path))

    def test_example_03_dense_dac_arch_passes_strict(self) -> None:
        mod = _load_module(ROOT / "examples" / "03-dense-dac-architecture" / "build.py", "ex03_mod")
        self._assert_example_clean(mod.build_dense_dac_arch(self.pdk_path))

    def test_skill_paren_balance_catches_unbalanced_code(self) -> None:
        check_skill_paren_balance('(procedure foo() (let ((x 1)) x))')
        with self.assertRaises(ValueError):
            check_skill_paren_balance('(procedure foo() (let ((x 1)) x)')
        with self.assertRaises(ValueError):
            check_skill_paren_balance('(procedure foo()) )')

    def test_virtuoso_helper_library_has_balanced_parens(self) -> None:
        il_lib = (ROOT / "backends" / "virtuoso" / "analog_lay_lib.il").read_text(encoding="utf-8")
        check_skill_paren_balance(il_lib)

    def test_cli_new_layout_task_scaffolds_all_planning_docs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            res = subprocess.run(
                [sys.executable, str(ROOT / "scripts" / "new_layout_task.py"), "--cell", "demo_amp", "--dir", tmp],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertIn("Initialized tapeout planning workspace", res.stdout)
            plan_dir = Path(tmp) / "planning"
            for fname in (
                "01_layout_spec.md",
                "02_device_budget.md",
                "03_matching_and_isolation.md",
                "04_critical_nets.md",
                "05_floorplan_options.md",
                "06_independent_audit.md",
            ):
                self.assertTrue((plan_dir / fname).exists(), f"Missing {fname}")


if __name__ == "__main__":
    unittest.main()
