"""Regression & Fault-Injection Tests for Track B (Structural Layout Critic) and Track A (Pin-Aware Engine).

Verifies:
  1. `audit_layout_structure()` accurately catches injected WELL_INTERLEAVING, WELL_FRAGMENTATION,
     POWER_TRUNK_UNDER_PASSIVE (without false-triggering on a resistor's own M1 terminal bar),
     UPPER_METAL_OVER_SENSITIVE_MOS, and exhaustive 6-bucket space decomposition (~100% sum).
  2. `analyze_circuit_topology()` emits explicit `SymmetryConstraint` records and pin-role maps.
  3. `solve_floorplans()` populates pin-aware `SoftVariant.pin_offsets` and runs the multi-candidate
     pre-routing screening funnel before returning top-k family champions.
  4. End-to-end auto-synthesis on blind circuits (StrongARM, 5T-OTA, Two-Stage Miller OTA) achieves
     zero well interleaving, single merged N-Well, horizontal-only well taps, zero power-under-passive,
     and full PASS across Physical Audit + Engine 1 + Engine 2 + Strict Verifier.
"""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from als.engines import (
    analyze_circuit_topology,
    audit_layout_structure,
    solve_floorplans,
    synthesize_from_cdl,
)
from als.ir import DeviceInstance, LayoutCell, MatchingGroup
from als.pdk import load_pdk
from als.plan_checker import parse_cdl_subckt
from als.verifier import verify_layout


ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK = ROOT / "profiles" / "smic18mmrf.json"

OTA5_CDL = """\
* 5-Transistor Single-Ended OTA
.SUBCKT ota5_test VINP VINN VOUT VBIAS AVDD AVSS
XM1 ND   VINP  NT   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM2 VOUT VINN  NT   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM3 ND   ND    AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM4 VOUT ND    AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM5 NT   VBIAS AVSS AVSS n18_ckt w=4u l=0.5u nf=2 m=2
.ENDS ota5_test
"""

STRONGARM_CDL = """\
* StrongARM Dynamic Latch Comparator (11 devices)
.SUBCKT strongarm_test AVDD AVSS CLK VINP VINN VOUTP VOUTN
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
.ENDS strongarm_test
"""

MILLER_CDL = """\
* Two-Stage Miller OTA
.SUBCKT miller_test AVDD AVSS IBIAS VINP VINN VOUT
XM_P1 N_MID1 VINP N_TAIL AVDD p18_ckt w=4u l=0.6u nf=2 m=2
XM_P2 N_MID2 VINN N_TAIL AVDD p18_ckt w=4u l=0.6u nf=2 m=2
XM_L1 N_MID1 N_MID1 AVSS AVSS n18_ckt w=3u l=0.8u nf=2 m=2
XM_L2 N_MID2 N_MID1 AVSS AVSS n18_ckt w=3u l=0.8u nf=2 m=2
XM_BR IBIAS  IBIAS  AVDD AVDD p18_ckt w=4u l=0.8u nf=2 m=1
XM_TL N_TAIL IBIAS  AVDD AVDD p18_ckt w=4u l=0.8u nf=2 m=2
XM_G2 VOUT   N_MID2 AVSS AVSS n18_ckt w=6u l=0.5u nf=2 m=4
XM_L3 VOUT   IBIAS  AVDD AVDD p18_ckt w=4u l=0.8u nf=2 m=4
RC    N_MID2 N_COMP rpposab_ckt w=2u l=8u m=1
CC    N_COMP VOUT   mim2_ckt w=8u l=8u m=2
.ENDS miller_test
"""


def _make_clean_2zone_cell() -> LayoutCell:
    cell = LayoutCell(
        name="clean_2zone",
        pdk_name="smic18mmrf",
        symmetry_axis_x=0.0,
        power_nets=["AVDD", "AVSS"],
    )
    cell.pr_boundary = (-10.0, -2.0, 10.0, 22.0)
    # 2 PMOS rows in 1 contiguous N-Well at top (Y=12..19)
    cell.add_rect("NW", -7.0, 11.5, 7.0, 20.5, net="AVDD", role="well")
    cell.devices.append(
        DeviceInstance(
            name="MP1", kind="pmos", x0=-5.0, y0=12.0, x1=5.0, y1=15.0,
            group="DIFF_1", member="M1", nets={"D": "N1", "G": "VINP", "S": "NT", "B": "AVDD"},
        )
    )
    cell.devices.append(
        DeviceInstance(
            name="MP2", kind="pmos", x0=-5.0, y0=16.0, x1=5.0, y1=19.0,
            group="CMIR_2", member="M2", nets={"D": "NT", "G": "VB", "S": "AVDD", "B": "AVDD"},
        )
    )
    # 1 NMOS row at bottom (Y=2..6)
    cell.devices.append(
        DeviceInstance(
            name="MN1", kind="nmos", x0=-5.0, y0=2.0, x1=5.0, y1=6.0,
            group="LOAD_3", member="M3", nets={"D": "N1", "G": "N1", "S": "AVSS", "B": "AVSS"},
        )
    )
    # Horizontal N-Tap and P-Tap
    cell.add_rect("TAP", -6.0, 19.4, 6.0, 20.1, net="AVDD", role="guard")
    cell.add_rect("TAP", -6.0, 0.5, 6.0, 1.2, net="AVSS", role="guard")
    return cell


class TestLayoutCriticAndPinAwareEngine(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk = load_pdk(SMIC_PDK)

    def test_01_critic_catches_well_interleaving_and_fragmentation(self) -> None:
        clean = _make_clean_2zone_cell()
        rep_clean = audit_layout_structure(clean, self.pdk)
        self.assertEqual(rep_clean.well_interleaved_pairs, 0)
        self.assertEqual(rep_clean.nwell_island_count, 1)
        self.assertEqual(rep_clean.horizontal_tap_count, 2)
        self.assertEqual(rep_clean.vertical_tap_count, 0)
        codes_clean = {f.code for f in rep_clean.findings}
        self.assertNotIn("WELL_INTERLEAVING", codes_clean)
        self.assertNotIn("WELL_FRAGMENTATION", codes_clean)

        # Inject interleaved NMOS row ABOVE the PMOS rows AND split NW into 2 islands
        bad = _make_clean_2zone_cell()
        bad.rects = [r for r in bad.rects if r.layer != "NW"]
        bad.add_rect("NW", -7.0, 11.5, 7.0, 15.2, net="AVDD", role="well")
        bad.add_rect("NW", -7.0, 15.8, 7.0, 20.5, net="AVDD", role="well")
        bad.devices.append(
            DeviceInstance(
                name="MN_BAD_TOP", kind="nmos", x0=-4.0, y0=19.8, x1=4.0, y1=21.5,
                group="SWCH_9", member="M9", nets={"D": "N1", "G": "CLK", "S": "AVSS", "B": "AVSS"},
            )
        )
        rep_bad = audit_layout_structure(bad, self.pdk)
        codes_bad = {f.code for f in rep_bad.findings}
        self.assertIn("WELL_INTERLEAVING", codes_bad)
        self.assertIn("WELL_FRAGMENTATION", codes_bad)
        self.assertGreater(rep_bad.well_interleaved_pairs, 0)
        self.assertEqual(rep_bad.nwell_island_count, 2)

    def test_02_critic_catches_power_under_passive_without_false_m1_alarm(self) -> None:
        cell = _make_clean_2zone_cell()
        cell.pr_boundary = (-10.0, -2.0, 24.0, 22.0)
        cell.devices.append(
            DeviceInstance(
                name="RES_1", kind="resistor", x0=10.0, y0=2.0, x1=18.0, y1=6.0,
                group="RES_BANK", member="R_OUT", nets={"PLUS": "VBG", "MINUS": "AVSS"},
            )
        )
        cell.devices.append(
            DeviceInstance(
                name="CAP_1", kind="mim_cap", x0=10.0, y0=10.0, x1=20.0, y1=20.0,
                group="CAP_BANK", member="C_MIL", nets={"PLUS": "VCOMP", "MINUS": "VOUT"},
            )
        )
        # Resistor's OWN M1 AVSS terminal bar must NOT trigger POWER_TRUNK_UNDER_PASSIVE
        cell.add_rect("M1", 17.4, 2.0, 18.0, 6.0, net="AVSS", role="power")
        rep_ok = audit_layout_structure(cell, self.pdk)
        self.assertEqual(rep_ok.power_under_passive_count, 0)

        # Inject foreign M2 AVDD supply trunk flying straight underneath MIM capacitor
        cell.add_rect("M2", 14.0, 8.0, 15.6, 21.0, net="AVDD", role="power")
        rep_bad = audit_layout_structure(cell, self.pdk)
        self.assertGreaterEqual(rep_bad.power_under_passive_count, 1)
        self.assertGreater(rep_bad.power_under_passive_area_um2, 10.0)
        self.assertIn("POWER_TRUNK_UNDER_PASSIVE", {f.code for f in rep_bad.findings})

    def test_03_critic_catches_m4_over_sensitive_mos_and_exhaustive_space_budget(self) -> None:
        cell = _make_clean_2zone_cell()
        cell.matching_groups.append(
            MatchingGroup(
                name="MATCH_DIFF_1",
                pattern="2D_COMMON_CENTROID",
                members={"A": ["MP1"]},
                dummies=[],
            )
        )
        # Inject foreign M4 wire crossing directly over sensitive diff pair MP1 (>3.5um overflight)
        cell.add_rect("M4", -5.0, 13.0, 5.0, 14.0, net="CLK_AGG", role="route")
        rep = audit_layout_structure(cell, self.pdk)
        self.assertGreater(rep.sensitive_mos_m4_overflight_um, 2.0)
        self.assertIn("UPPER_METAL_OVER_SENSITIVE_MOS", {f.code for f in rep.findings})
        # Exhaustive 6-bucket area decomposition must sum to ~100%
        bucket_sum = (
            rep.active_device_body_pct
            + rep.intra_array_void_pct
            + rep.isolation_and_gr_pct
            + rep.routing_channel_pct
            + rep.inter_block_dead_void_pct
        )
        self.assertAlmostEqual(bucket_sum, 100.0, delta=0.5)

    def test_04_pin_aware_variants_symmetry_constraints_and_preroute_funnel(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "sa.cdl"
            cdl_p.write_text(STRONGARM_CDL, encoding="utf-8")
            circuit = parse_cdl_subckt(cdl_p, "strongarm_test")
            topo = analyze_circuit_topology(circuit)
            self.assertGreaterEqual(len(topo.symmetry_constraints), 2)
            # Every block must expose pin_nets for Pin-Aware placement
            for blk in topo.blocks:
                self.assertIn("pin_nets", blk.unit_params)

            cands = solve_floorplans(topo, self.pdk, n_sa_iters=60, top_k=3, seed=2026)
            self.assertEqual(len(cands), 3)
            self.assertGreaterEqual(cands[0].metrics.get("prescreened_candidates_total", 0), 3)
            # Every placed variant must carry pin_offsets
            for pb in cands[0].placed_blocks:
                self.assertIsInstance(pb.variant.pin_offsets, dict)
                self.assertGreater(len(pb.variant.pin_offsets), 0)

    def test_05_strongarm_zero_interleaving_horizontal_taps_and_full_pass(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cdl_p = Path(td) / "strongarm.cdl"
            cdl_p.write_text(STRONGARM_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl_p, "strongarm_test", self.pdk, n_sa_iters=80, seed=2026)
            self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            self.assertEqual(res.physical_audit.status, "PASS")
            self.assertEqual(res.geometry_audit.status, "PASS")
            self.assertEqual(res.resistive_audit.status, "PASS")

            cr = audit_layout_structure(res.cell, self.pdk)
            self.assertEqual(cr.well_interleaved_pairs, 0)
            self.assertEqual(cr.nwell_island_count, 1)
            self.assertEqual(cr.vertical_tap_count, 0)
            self.assertGreaterEqual(cr.horizontal_tap_count, 2)
            self.assertEqual(cr.sensitive_mos_m4_overflight_um, 0.0)
            # Verifier must expose structural_critic metrics in Gate 3
            vrep = verify_layout(res.cell, self.pdk)
            self.assertIn("structural_critic", vrep.gates["gate3_density"].metrics)

    def test_06_ota5_and_miller_ota_well_coherence_and_zero_power_under_passive(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            ota5_p = Path(td) / "ota5.cdl"
            ota5_p.write_text(OTA5_CDL, encoding="utf-8")
            r5 = synthesize_from_cdl(ota5_p, "ota5_test", self.pdk, n_sa_iters=80, seed=2026)
            self.assertEqual(r5.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            self.assertEqual(r5.physical_audit.status, "PASS")
            self.assertEqual(r5.geometry_audit.status, "PASS")
            self.assertEqual(r5.resistive_audit.status, "PASS")
            cr5 = audit_layout_structure(r5.cell, self.pdk)
            self.assertEqual(cr5.well_interleaved_pairs, 0)
            self.assertEqual(cr5.nwell_island_count, 1)
            self.assertEqual(cr5.vertical_tap_count, 0)
            bb5 = r5.cell.bbox(include_pr_boundary=True)
            self.assertLess(bb5.area, 720.0)

            mil_p = Path(td) / "miller.cdl"
            mil_p.write_text(MILLER_CDL, encoding="utf-8")
            rm = synthesize_from_cdl(mil_p, "miller_test", self.pdk, n_sa_iters=80, seed=2026)
            self.assertEqual(rm.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            self.assertEqual(rm.physical_audit.status, "PASS")
            self.assertEqual(rm.geometry_audit.status, "PASS")
            self.assertEqual(rm.resistive_audit.status, "PASS")
            crm = audit_layout_structure(rm.cell, self.pdk)
            self.assertEqual(crm.well_interleaved_pairs, 0)
            self.assertEqual(crm.nwell_island_count, 1)
            self.assertEqual(crm.power_under_passive_count, 0)


if __name__ == "__main__":
    unittest.main()
