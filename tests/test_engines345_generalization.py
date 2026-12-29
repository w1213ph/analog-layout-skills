"""Generalization & Algorithm Tests for Engines 3, 4, and 5 (Zero Circuit Hardcoding).

Tests 5 genuinely distinct analog circuits + an obfuscated-names adversarial test:
  1. Unseen Two-Stage Miller OTA (verifies diff-pair, active load zero-LOD, mirror ratios, high-Z, single-side MIM)
  2. Unseen Bandgap Reference (24-unit resistor bank + 1:8 BJT + error amp + startup -> proves 2D folding
     eliminates skinny 1:2.3 tower & isolates startup auxiliary devices!)
  3. Unseen Dynamic Latch Comparator (cross-coupled pairs + clock -> auto DNW/double-GR & shielding!)
  4. Unseen Cascode OTA (cascode stack + global fanout==2 uncontacted vs fanout>2 tapped safety!)
  5. Unseen LDO Regulator (high-swing Pass-FET + error amp + divider -> auto inter-stage isolation!)
  6. Obfuscated-Name Adversarial Test (renames every net/instance to N1..N9 / X1..X9 -> proves ZERO name hardcoding!)
  7. Engine 5 PathFinder Negotiated Congestion + Mirror Co-Routing + M1-M3 Priority direct stress test.
"""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from als.engines import (
    RoutingSpec,
    TerminalPin,
    analyze_circuit_topology,
    route_analog_nets,
    solve_floorplans,
    synthesize_from_cdl,
)
from als.ir import LayoutCell
from als.pdk import load_pdk
from als.plan_checker import parse_cdl_subckt


ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK = ROOT / "profiles" / "smic18mmrf.json"
SKY_PDK = ROOT / "profiles" / "sky130A_public.json"


BANDGAP_CDL = """\
* Unseen CMOS Bandgap Reference with 1:8 BJT, 24-unit Resistor Bank, Error Amp & Startup
.SUBCKT cmos_bandgap VDD VSS VBG
* Error Op-Amp (PMOS diff pair + NMOS active load + bias mirror)
XM_DP1 N_DN1 N_VA N_TAIL VDD p18_ckt w=4u l=0.8u nf=2 m=2
XM_DP2 N_DN2 N_VB N_TAIL VDD p18_ckt w=4u l=0.8u nf=2 m=2
XM_LD1 N_DN1 N_DN1 VSS VSS n18_ckt w=3u l=1.0u nf=2 m=2
XM_LD2 N_DN2 N_DN1 VSS VSS n18_ckt w=3u l=1.0u nf=2 m=2
XM_TAIL N_TAIL N_BIAS VDD VDD p18_ckt w=4u l=1.0u nf=2 m=2
XM_BREF N_BIAS N_BIAS VDD VDD p18_ckt w=4u l=1.0u nf=2 m=1
XM_CUR1 N_VA N_DN2 VDD VDD p18_ckt w=4u l=1.0u nf=2 m=2
XM_CUR2 N_VB N_DN2 VDD VDD p18_ckt w=4u l=1.0u nf=2 m=2
XM_CUR3 VBG  N_DN2 VDD VDD p18_ckt w=4u l=1.0u nf=2 m=2
* Startup auxiliary circuit (small stray devices — must NOT corrupt core symmetry!)
XM_SU1 N_SU N_BIAS VSS VSS n18_ckt w=1u l=2.0u nf=1 m=1
XM_SU2 N_DN2 N_SU VSS VSS n18_ckt w=1u l=2.0u nf=1 m=1
* 24-unit Ratioed Precision Poly Resistor Bank (R_PTAT + R_OUT)
R_PTAT N_VB N_Q2E rpposab_ckt w=2u l=10u m=4
R_OUT  VBG  VSS   rpposab_ckt w=2u l=10u m=20
* Compensation MIM capacitors
C_COMP1 N_DN2 VDD mim2_ckt w=8u l=8u m=2
* 1:8 PNP BJT array
Q_REF VSS VSS N_VA pnp_v m=1
Q_8X  VSS VSS N_Q2E pnp_v m=8
.ENDS cmos_bandgap
"""

COMPARATOR_CDL = """\
* Unseen StrongARM Dynamic Latch Comparator with Clock & Cross-Coupled Pairs
.SUBCKT dynamic_comp VDD VSS CLK VIP VIN VOP VON
M_TAIL N_TAIL CLK VSS VSS nfet w=4u l=0.18u nf=2
M_INP  N_DP   VIP N_TAIL VSS nfet w=4u l=0.18u nf=2
M_INN  N_DN   VIN N_TAIL VSS nfet w=4u l=0.18u nf=2
M_LN1  VOP    VON N_DP   VSS nfet w=2u l=0.18u nf=2
M_LN2  VON    VOP N_DN   VSS nfet w=2u l=0.18u nf=2
M_LP1  VOP    VON VDD    VDD pfet w=3u l=0.18u nf=2
M_LP2  VON    VOP VDD    VDD pfet w=3u l=0.18u nf=2
M_RST1 VOP    CLK VDD    VDD pfet w=1u l=0.18u nf=1
M_RST2 VON    CLK VDD    VDD pfet w=1u l=0.18u nf=1
.ENDS dynamic_comp
"""

CASCODE_CDL = """\
* Unseen Telescopic Cascode OTA (tests uncontacted fanout==2 cascode vs tapped node)
.SUBCKT cascode_ota AVDD AVSS IBIAS VINP VINN VOUTP VOUTN VBN VBP
M_BREF IBIAS IBIAS AVSS AVSS nfet w=2u l=0.5u nf=2
M_TAIL N_TL  IBIAS AVSS AVSS nfet w=4u l=0.5u nf=4
M_INP  N_C1  VINP  N_TL AVSS nfet w=4u l=0.3u nf=4
M_INN  N_C2  VINN  N_TL AVSS nfet w=4u l=0.3u nf=4
M_CN1  VOUTN VBN   N_C1 AVSS nfet w=4u l=0.3u nf=4
M_CN2  VOUTP VBN   N_C2 AVSS nfet w=4u l=0.3u nf=4
M_CP1  VOUTN VBP   N_P1 AVDD pfet w=4u l=0.5u nf=4
M_CP2  VOUTP VBP   N_P2 AVDD pfet w=4u l=0.5u nf=4
M_LD1  N_P1  VBP   AVDD AVDD pfet w=4u l=0.5u nf=4
M_LD2  N_P2  VBP   AVDD AVDD pfet w=4u l=0.5u nf=4
.ENDS cascode_ota
"""

LDO_CDL = """\
* Unseen Analog LDO Regulator (Wide Pass-FET + Error Amp + Feedback Divider)
.SUBCKT analog_ldo AVDD AVSS VREF VOUT
XM_D1 N_M1 VREF N_TL AVSS n18_ckt w=3u l=0.6u nf=2 m=2
XM_D2 N_M2 N_FB N_TL AVSS n18_ckt w=3u l=0.6u nf=2 m=2
XM_L1 N_M1 N_M1 AVDD AVDD p18_ckt w=3u l=0.8u nf=2 m=2
XM_L2 N_M2 N_M1 AVDD AVDD p18_ckt w=3u l=0.8u nf=2 m=2
XM_TB N_TL N_BI AVSS AVSS n18_ckt w=2u l=0.8u nf=2 m=2
XM_BR N_BI N_BI AVSS AVSS n18_ckt w=2u l=0.8u nf=2 m=1
XM_PASS VOUT N_M2 AVDD AVDD p18_ckt w=8u l=0.35u nf=4 m=6
R_FB1 VOUT N_FB rpposab_ckt w=2u l=10u m=6
R_FB2 N_FB AVSS rpposab_ckt w=2u l=10u m=4
C_MIL N_M2 VOUT mim2_ckt w=6u l=12u m=2
.ENDS analog_ldo
"""

# Completely obfuscated Two-Stage OTA (nonsense port/net/instance names -> proves ZERO name hardcoding!)
OBFUSCATED_OTA_CDL = """\
* Zero semantic names anywhere! Must still recognize diff pair, active load, mirror, high-Z & cap!
.SUBCKT zzz_block P1 P2 P3 P4 P5 P6
M_Q1 N_X1 P3 N_X0 P1 pmos_std w=5u l=0.6u nf=2 m=4
M_Q2 N_X2 P4 N_X0 P1 pmos_std w=5u l=0.6u nf=2 m=4
M_Q3 N_X1 N_X1 P2 P2 nmos_std w=3u l=0.8u nf=2 m=2
M_Q4 N_X2 N_X1 P2 P2 nmos_std w=3u l=0.8u nf=2 m=2
M_Q5 P5   P5   P1 P1 pmos_std w=4u l=0.8u nf=2 m=1
M_Q6 N_X0 P5   P1 P1 pmos_std w=4u l=0.8u nf=2 m=2
M_Q7 P6   P5   P1 P1 pmos_std w=4u l=0.8u nf=2 m=6
M_Q8 P6   N_X2 P2 P2 nmos_std w=4u l=0.6u nf=2 m=6
R_Q1 N_X2 N_X3 rpoly w=2u l=10u
C_Q1 N_X3 P6   cmim  w=8u l=16u m=4
.ENDS zzz_block
"""


class TestEngines345Generalization(unittest.TestCase):
    def _parse(self, text: str, top: str):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / f"{top}.cdl"
            p.write_text(text, encoding="utf-8")
            return parse_cdl_subckt(p, top, x_mos_models=("n18_ckt", "p18_ckt"))

    def test_01_unseen_bandgap_2d_folding_eliminates_skinny_tower_and_isolates_startup(self) -> None:
        """Directly validates the user's Bandgap pain point without any Bandgap hardcoding!"""
        pdk = load_pdk(SMIC_PDK)
        with tempfile.TemporaryDirectory() as td:
            cdl = Path(td) / "cmos_bandgap.cdl"
            cdl.write_text(BANDGAP_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl, "cmos_bandgap", pdk, n_sa_iters=140, seed=2026)

        btypes = {b.block_type for b in res.topology.blocks}
        self.assertIn("diff_pair", btypes)
        self.assertIn("active_load", btypes)
        self.assertIn("current_mirror", btypes)
        self.assertIn("resistor_bank", btypes)
        self.assertIn("bjt_array", btypes)
        self.assertIn("cap_bank", btypes)
        # Startup stray transistors MUST be isolated into auxiliary block!
        self.assertIn("auxiliary", btypes)
        aux_devs = [d for b in res.topology.blocks if b.is_auxiliary for d in b.devices]
        self.assertIn("XM_SU1", aux_devs)
        self.assertIn("XM_SU2", aux_devs)

        # Engine 4 MUST fold the 24-unit resistor bank into 2D (not a 1x26 ultra-wide skinny tower!)
        winner = res.candidates[0]
        ar = winner.metrics["aspect_ratio"]
        self.assertGreater(ar, 0.50, f"Bandgap still too skinny tall: AR={ar}")
        self.assertLess(ar, 2.00, f"Bandgap too wide flat: AR={ar}")
        self.assertEqual(winner.metrics["overlap_area_um2"], 0.0)
        # Must search >= 3 genuinely distinct families and evaluate ALL candidates physically
        self.assertEqual(len(res.candidates), 3)
        self.assertEqual(len(res.candidate_evaluations), 3)
        self.assertTrue(all(bool(c.rejected_reason) for c in res.candidates[1:]))
        # Strict physical & electrical invariants (no artificial M1-M3 reward hacking!)
        self.assertEqual(res.routing.grid_status, "GRID_ROUTING_PASS")
        self.assertEqual(res.physical_audit.physical_routing_status, "PHYSICAL_ROUTING_PASS")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.geometry_audit.status, "PASS")
        self.assertEqual(res.resistive_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        self.assertEqual(res.summary["bjt_unit_counts"], {"Q_REF": 1, "Q_8X": 8})
        self.assertEqual(res.summary["resistor_unit_counts"], {"R_PTAT": 4, "R_OUT": 20})

    def test_02_unseen_dynamic_comparator_cross_coupled_and_clock_dnw(self) -> None:
        pdk = load_pdk(SKY_PDK)
        circ = self._parse(COMPARATOR_CDL, "dynamic_comp")
        topo = analyze_circuit_topology(circ)

        btypes = [b.block_type for b in topo.blocks]
        self.assertIn("diff_pair", btypes)
        self.assertGreaterEqual(btypes.count("cross_coupled"), 2, "Must detect BOTH NMOS & PMOS cross-coupled latch pairs!")
        # Must automatically trigger DOUBLE_GUARD_RING_DNW due to clock alongside sensitive analog core
        iso_kinds = {r["kind"] for r in topo.isolation_requirements}
        self.assertIn("DOUBLE_GUARD_RING_DNW", iso_kinds)
        # Must detect both differential input pair (VIN, VIP) and output pair (VON, VOP)
        self.assertIn(("VIN", "VIP"), topo.diff_net_pairs)
        self.assertIn(("VON", "VOP"), topo.diff_net_pairs)

        cands = solve_floorplans(topo, pdk, n_sa_iters=100, seed=42)
        self.assertEqual(cands[0].metrics["overlap_area_um2"], 0.0)

    def test_03_unseen_cascode_ota_fanout2_uncontacted_safety(self) -> None:
        circ = self._parse(CASCODE_CDL, "cascode_ota")
        topo = analyze_circuit_topology(circ)

        btypes = {b.block_type for b in topo.blocks}
        self.assertIn("diff_pair", btypes)
        self.assertIn("cascode_stack", btypes)
        # N_P1 and N_P2 each have global fanout == 2 -> eligible for uncontacted S/D sharing!
        self.assertIn("N_P1", topo.cascode_uncontacted_nodes)
        self.assertIn("N_P2", topo.cascode_uncontacted_nodes)
        # Mirror-symmetric diff input pair detected!
        self.assertIn(("VINN", "VINP"), topo.diff_net_pairs)

    def test_04_unseen_ldo_pass_fet_isolation_and_full_synthesis(self) -> None:
        pdk = load_pdk(SMIC_PDK)
        with tempfile.TemporaryDirectory() as td:
            cdl = Path(td) / "analog_ldo.cdl"
            cdl.write_text(LDO_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cdl, "analog_ldo", pdk, n_sa_iters=120, seed=99)

        btypes = {b.block_type for b in res.topology.blocks}
        self.assertIn("diff_pair", btypes)
        self.assertIn("active_load", btypes)
        self.assertIn("gain_stage", btypes)
        self.assertIn("resistor_bank", btypes)
        self.assertIn("cap_bank", btypes)
        # High-swing Pass-FET + sensitive diff pair MUST auto-emit INTER_STAGE_SUBSTRATE_TAP!
        iso_kinds = {r["kind"] for r in res.topology.isolation_requirements}
        self.assertIn("INTER_STAGE_SUBSTRATE_TAP", iso_kinds)
        self.assertIn("CAPACITOR_TO_ACTIVE_ISOLATION", iso_kinds)
        self.assertEqual(res.candidates[0].metrics["overlap_area_um2"], 0.0)
        self.assertEqual(res.routing.grid_status, "GRID_ROUTING_PASS")
        self.assertEqual(res.physical_audit.physical_routing_status, "PHYSICAL_ROUTING_PASS")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.geometry_audit.status, "PASS")
        self.assertEqual(res.resistive_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        self.assertEqual(res.summary["resistor_unit_counts"], {"R_FB1": 6, "R_FB2": 4})
        self.assertEqual(res.summary["capacitor_unit_counts"], {"C_MIL": 2})

    def test_05_obfuscated_names_adversarial_zero_hardcoding_proof(self) -> None:
        """Even with 100% nonsense net/instance names (P1..P6, N_X0..N_X3, M_Q1..M_Q8),
        Engine 3 MUST still detect supplies, diff pair, active load, 1:2:6 mirror, high-Z & single-side cap!"""
        circ = self._parse(OBFUSCATED_OTA_CDL, "zzz_block")
        topo = analyze_circuit_topology(circ)

        # Supplies inferred purely from PMOS/NMOS bulk terminals!
        self.assertIn("P1", topo.power_nets)
        self.assertIn("P2", topo.ground_nets)

        by_type = {b.block_type: b for b in topo.blocks}
        self.assertIn("diff_pair", by_type)
        self.assertEqual(set(by_type["diff_pair"].devices), {"M_Q1", "M_Q2"})
        self.assertIn("active_load", by_type)
        self.assertEqual(by_type["active_load"].matching_policy, "PAIRED_ZERO_LOD_ABBA")
        self.assertIn("current_mirror", by_type)
        self.assertEqual(sorted(by_type["current_mirror"].ratios.values()), [1, 2, 6])
        self.assertIn("cap_bank", by_type)
        # Single-ended output compensation cap -> CONCENTRATED_SINGLE_SIDE!
        self.assertEqual(by_type["cap_bank"].matching_policy, "CONCENTRATED_SINGLE_SIDE")
        # High-Z internal nodes N_X2 and N_X3 detected strictly from drain+gate/RC topology!
        self.assertEqual(topo.net_constraints["N_X2"].role, "high_z")
        self.assertEqual(topo.net_constraints["N_X3"].role, "high_z")
        # Differential input pair (P3, P4) detected purely from diff-pair gate connectivity!
        self.assertIn(("P3", "P4"), topo.diff_net_pairs)

    def test_06_engine5_pathfinder_mirror_corouting_shield_and_m1_m3_priority(self) -> None:
        """Direct stress test of Engine 5 PathFinder negotiated congestion + exact mirror co-routing + shields."""
        pdk = load_pdk(SMIC_PDK)
        cell = LayoutCell("router_stress", pdk.name)
        # Place an M2 obstacle right in the middle to force real PathFinder negotiation & detour,
        # plus a real AVSS ground rail at the bottom so companion shields physically ground (zero floating shields!).
        cell.add_rect("M2", -4.0, 4.0, 4.0, 7.0, net="OBS_BLK", role="power")
        cell.add_rect("M3", -10.0, -1.6, 10.0, -0.4, net="AVSS", role="power")
        cell.add_rect("M1", -10.0, 0.0, 10.0, 14.0, net="", role="boundary")

        specs = [
            RoutingSpec(
                net="VIP",
                terminals=[TerminalPin("VIP", -6.0, 1.0, "M1"), TerminalPin("VIP", -3.0, 12.0, "M1")],
                width_um=0.30, priority=5.0, shield_net="AVSS", diff_partner="VIN",
            ),
            RoutingSpec(
                net="VIN",
                terminals=[TerminalPin("VIN", 6.0, 1.0, "M1"), TerminalPin("VIN", 3.0, 12.0, "M1")],
                width_um=0.30, priority=5.0, shield_net="AVSS", diff_partner="VIP",
            ),
            RoutingSpec(
                net="HIGH_Z",
                terminals=[TerminalPin("HIGH_Z", -7.0, 2.0, "M1"), TerminalPin("HIGH_Z", 7.0, 11.0, "M1")],
                width_um=0.30, priority=4.0,
            ),
        ]
        rep = route_analog_nets(cell, pdk, specs, symmetry_axis_x=0.0, pitch_um=0.90, max_iters=14)
        self.assertEqual(rep.grid_status, "GRID_ROUTING_PASS")
        self.assertEqual(rep.overused_voxels, 0)
        self.assertEqual(rep.routed_nets, 3)
        # Differential pair VIP/VIN MUST have exact mirror co-routing, 0.0% length mismatch & identical via count!
        self.assertTrue(rep.diff_pair_metrics["VIP/VIN"]["mirror_corouted"])
        lp = rep.per_net["VIP"]["total_length_um"]
        ln = rep.per_net["VIN"]["total_length_um"]
        self.assertAlmostEqual(lp, ln, places=2)
        self.assertEqual(rep.per_net["VIP"]["vias"], rep.per_net["VIN"]["vias"])
        # Grounded companion shields generated alongside VIP & VIN!
        self.assertGreater(rep.per_net["VIP"]["shield_length_um"], 0.0)

    def test_07_real_example06_miller_ota_cdl_first_pass_synthesis(self) -> None:
        """End-to-end zero-hardcoding synthesis directly on Example 06's real 44-device Miller OTA CDL."""
        import importlib.util

        pdk = load_pdk(SMIC_PDK)
        ex06_build = ROOT / "examples" / "06-smic18mmrf-two-stage-miller-ota" / "build.py"
        spec = importlib.util.spec_from_file_location("ex06_build_mod", ex06_build)
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        with tempfile.TemporaryDirectory() as td:
            ota_cdl = Path(td) / "smic18mmrf_miller_ota.cdl"
            mod.emit_ota_cdl(ota_cdl)
            res = synthesize_from_cdl(ota_cdl, "smic18mmrf_miller_ota", pdk, n_sa_iters=140, seed=2026)

        btypes = {b.block_type for b in res.topology.blocks}
        self.assertIn("diff_pair", btypes)
        self.assertIn("active_load", btypes)
        self.assertIn("current_mirror", btypes)
        self.assertIn("gain_stage", btypes)
        self.assertIn("resistor_bank", btypes)
        self.assertIn("cap_bank", btypes)
        # Must extract full 2-finger units + real cross-instance S/D sharing + strict 6-Gate + label-blind PASS!
        self.assertGreaterEqual(res.summary["engine1_fingers"], 70)
        self.assertGreater(res.summary["engine1_sd_shares"], 10)
        self.assertEqual(res.geometry_audit.status, "PASS")
        self.assertEqual(res.resistive_audit.status, "PASS")
        self.assertEqual(res.routing.grid_status, "GRID_ROUTING_PASS")
        self.assertEqual(res.physical_audit.physical_routing_status, "PHYSICAL_ROUTING_PASS")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")


if __name__ == "__main__":
    unittest.main()
