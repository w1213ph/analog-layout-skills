"""Fault-injection anti-bomb unit tests proving EVERY single tapeout trap is deterministically caught."""

from __future__ import annotations

import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.ir import CriticalNetBudget, DeviceInstance, ThermalSource, ViaArray
from als.pdk import load_pdk
from als.verifier import verify_layout

# Import clean baseline builders
sys.path.insert(0, str(ROOT / "examples" / "01-sky130-current-mirror"))
from build import build_current_mirror  # type: ignore  # noqa: E402


class TestAntiBombGates(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.pdk = load_pdk(cls.pdk_path)
        cls.clean_cm = build_current_mirror(cls.pdk_path)

    def _fresh_cm(self):
        return copy.deepcopy(self.clean_cm)

    def test_00_clean_baseline_passes_all_gates_100_score(self) -> None:
        rep = verify_layout(self._fresh_cm(), self.pdk, visual_preview_path="preview.png")
        self.assertEqual(rep.overall_status, "PASS", rep.to_markdown())
        self.assertEqual(rep.beyond_drc_score, 100.0)

    def test_01_gate1_catches_metal_short(self) -> None:
        cell = self._fresh_cm()
        cell.add_rect("M3", 8.0, 4.0, 14.0, 5.0, net="ROGUE_NET", role="route")
        rep = verify_layout(cell, self.pdk)
        self.assertEqual(rep.gates["gate1_drc"].status, "FAIL")
        codes = {v.code for v in rep.gates["gate1_drc"].violations}
        self.assertIn("SHORT", codes)

    def test_02_gate1_catches_wide_metal_spacing_and_min_width_and_offgrid(self) -> None:
        cell = self._fresh_cm()
        # Wide M3 (> 3.0um) requires 0.40um spacing (not 0.30um!)
        cell.add_rect("M3", 25.0, 1.0, 29.0, 5.0, net="WIDE_A", role="route")
        cell.add_rect("M3", 29.34, 1.0, 30.0, 5.0, net="WIDE_B", role="route")  # gap=0.34 < 0.40!
        # Min width violation on M2 (< 0.14um)
        cell.add_rect("M2", 25.0, 8.0, 28.0, 8.10, net="SKINNY", role="route")
        # Off-grid coordinate (mfg_grid = 0.005)
        cell.add_rect("M4", 25.002, 10.0, 27.0, 11.0, net="OFFGRID_N", role="route")
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate1_drc"].violations}
        self.assertIn("MIN_SPACING", codes)
        self.assertIn("MIN_WIDTH", codes)
        self.assertIn("OFF_GRID", codes)

    def test_03_gate1_catches_resistor_segl_pdk_trap(self) -> None:
        cell = self._fresh_cm()
        cell.devices.append(
            DeviceInstance(
                name="R_TRAP",
                kind="resistor",
                x0=0.0,
                y0=0.0,
                x1=1.0,
                y1=120.0,
                params={"w_um": 0.5, "seg_l_um": 115.0},  # > SKY130 max_seg_l=100um!
            )
        )
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate1_drc"].violations}
        self.assertIn("PDK_DEVICE_TRAP", codes)

    def test_04_gate2_catches_missing_extra_port_and_floating_metal(self) -> None:
        cell = self._fresh_cm()
        cell.pins = [p for p in cell.pins if p.name != "IOUT"]
        cell.add_pin("GHOST_PIN", "M3", 0.0, 0.0, 1.0, 1.0)
        cell.add_rect("M4", 1.0, 1.0, 2.0, 2.0, net="", role="route")
        rep = verify_layout(cell, self.pdk)
        self.assertEqual(rep.gates["gate2_lvs_lite"].status, "FAIL")
        codes = {v.code for v in rep.gates["gate2_lvs_lite"].violations}
        self.assertIn("MISSING_PORT", codes)
        self.assertIn("EXTRA_PORT", codes)
        self.assertIn("FLOATING_METAL", codes)

    def test_05_gate3_catches_loose_layout_giant_black_void(self) -> None:
        cell = self._fresh_cm()
        # Artificially blow up prBoundary to simulate a loose, empty-void layout!
        cell.pr_boundary = [0.0, 0.0, 50.0, 40.0]
        rep = verify_layout(cell, self.pdk)
        self.assertEqual(rep.gates["gate3_density"].status, "FAIL")
        codes = {v.code for v in rep.gates["gate3_density"].violations}
        self.assertIn("LOW_UTILIZATION", codes)
        self.assertIn("LARGE_EMPTY_VOID", codes)

    def test_06_gate4_catches_single_cut_via_and_em_violation(self) -> None:
        cell = self._fresh_cm()
        # Inject a single-cut power via and single-cut critical signal via
        cell.vias.append(ViaArray(via_type="V1", cx=10.0, cy=1.5, rows=1, cols=1, net="VSS", role="power"))
        cell.vias.append(ViaArray(via_type="V2", cx=10.0, cy=6.0, rows=1, cols=1, net="IREF", role="signal_critical"))
        # Inject an over-current power budget exceeding wire EM capacity
        cell.net_budgets.append(CriticalNetBudget(net="VSS", role="GROUND", i_rms_mA=50.0))
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("SINGLE_OR_LOW_POWER_VIA", codes)
        self.assertIn("SINGLE_CRITICAL_VIA", codes)
        self.assertIn("EM_WIDTH_VIOLATION", codes)

    def test_07_gate4_catches_missing_guard_ring_and_analog_digital_collision(self) -> None:
        cell = self._fresh_cm()
        cell.guard_rings.clear()
        cell.devices.append(
            DeviceInstance(
                name="NOISY_DIG_INV",
                kind="nmos",
                x0=5.0,
                y0=5.0,
                x1=6.0,
                y1=6.0,
                domain="digital",
                params={"fw_um": 1.0, "l_um": 0.15, "nf": 1},
            )
        )
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("MISSING_GUARD_RING", codes)
        self.assertIn("ANALOG_DIGITAL_TOO_CLOSE", codes)
        self.assertIn("MISSING_DIGITAL_MOAT", codes)

    def test_08_gate4_catches_broken_centroid_mixed_orientation_missing_dummy(self) -> None:
        cell = self._fresh_cm()
        # Shift one 'A' unit to break centroid, flip another's orientation, delete dummies
        for d in cell.devices:
            if d.name.startswith("NMOS_MIRROR_ABBA_A_r0"):
                d.x0 += 3.0
                d.x1 += 3.0
                d.orientation = "R90"
                break
        cell.matching_groups[0].dummies.clear()
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("CENTROID_MISMATCH", codes)
        self.assertIn("MIXED_ORIENTATION", codes)
        self.assertIn("MISSING_MATCH_DUMMIES", codes)

    def test_09_gate4_catches_differential_route_asymmetry_and_via_mismatch(self) -> None:
        cell = self._fresh_cm()
        # Add extra unbalanced M3 detour + extra via ONLY on IREF
        cell.add_rect("M3", 25.0, 2.0, 25.4, 22.0, net="IREF", role="route")
        cell.vias.append(ViaArray(via_type="V2", cx=25.2, cy=10.0, rows=2, cols=2, net="IREF", role="signal_critical"))
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("DIFF_LENGTH_MISMATCH", codes)
        self.assertIn("DIFF_VIA_MISMATCH", codes)

    def test_10_gate4_catches_asymmetric_thermal_hotspot_and_antenna_ratio(self) -> None:
        cell = self._fresh_cm()
        # Place hot power stage asymmetrically to the left of matching group
        cell.thermal_sources.append(ThermalSource(name="HOT_OUTPUT_STAGE", x0=1.0, y0=4.0, x1=3.0, y1=7.0, power_mW=15.0))
        # Huge M1 routing metal attached to VG gate triggers antenna ratio > 400
        cell.add_rect("M1", 30.0, 0.0, 150.0, 100.0, net="VG", role="route")
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("THERMAL_GRADIENT_ASYMMETRY", codes)
        self.assertIn("ANTENNA_RATIO_RISK", codes)

    def test_11_gate5_catches_forbidden_crossover_and_missing_shield_and_keepout(self) -> None:
        cell = self._fresh_cm()
        # Route an aggressor CLK_NOISE right across IREF on M4 (forbidden crossover!)
        cell.add_rect("M4", 5.0, 5.0, 16.0, 6.0, net="CLK_NOISE", role="route")
        cell.net_budgets.append(
            CriticalNetBudget(
                net="IREF",
                role="HIGH_Z",
                forbid_crossover_nets=["CLK_NOISE"],
                require_shielded=True,
            )
        )
        cell.metadata["require_fill_keepout"] = True
        cell.devices.append(DeviceInstance(name="C_PREC", kind="mim_cap", x0=0, y0=0, x1=5, y1=5))
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate5_parasitics"].violations}
        self.assertIn("FORBIDDEN_NOISE_CROSSOVER", codes)
        self.assertIn("MISSING_DUAL_SHIELD", codes)
        self.assertIn("MISSING_FILL_KEEPOUT", codes)

    def test_12_anti_fake_pass_external_foundry_signoff_is_never_faked(self) -> None:
        rep = verify_layout(self._fresh_cm(), self.pdk)
        for stage, state in rep.external_signoff.items():
            self.assertEqual(state, "NOT RUN", f"External stage '{stage}' must not be faked as PASS!")


if __name__ == "__main__":
    unittest.main()
