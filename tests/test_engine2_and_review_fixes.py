"""Unit & adversarial red-team tests for Engine 2 (G·V = I Resistive Network) & Round-4 Review Bugfixes."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.engines.geometry_extractor import extract_and_audit_geometry
from als.engines.resistive_network import (
    audit_resistive_networks,
    equivalent_resistance_ohm,
    extract_net_resistive_graph,
)
from als.gds_writer import write_gds
from als.ir import BBox, CriticalNetBudget, DifferentialPairSpec, LayoutCell, MatchingGroup
from als.pdk import load_pdk
from als.plan_checker import init_plan_draft
from als.primitives import (
    add_mos_unit,
    add_via_array,
    add_via_stack,
    add_well_tap_strip,
    place_abutted_mos_strip,
    place_guard_ring,
)
from als.project_verifier import verify_project
from als.router import add_wire_h, add_wire_v
from als.verifier import verify_layout


class TestEngine2AndReviewFixes(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.smic_pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        cls.sky_pdk = load_pdk(ROOT / "profiles" / "sky130A_public.json")

    # ------------------------------------------------------------------
    # Round-4 Code Review Bugfix Red-Team Tests (#1 - #5)
    # ------------------------------------------------------------------

    def test_r4_01_cdl_dummy_count_reconciliation_catches_missing_dummies(self) -> None:
        """CDL declares 2 shorted dummies; Layout IR only has 1 -> MUST FAIL SCHEMATIC_IR_DUMMY_COUNT_MISMATCH!"""
        pdk = self.smic_pdk
        pdk_p = ROOT / "profiles" / "smic18mmrf.json"
        cdl_txt = (
            ".SUBCKT mini_mir IREF IOUT VG AVSS\n"
            "XM0 IREF VG AVSS AVSS n18_ckt w=3u l=0.6u m=2\n"
            "XM1 IOUT VG AVSS AVSS n18_ckt w=3u l=0.6u m=2\n"
            "XD_L AVSS AVSS AVSS AVSS n18_ckt w=3u l=0.6u m=2\n"
            "XD_R AVSS AVSS AVSS AVSS n18_ckt w=3u l=0.6u m=2\n"
            ".ENDS mini_mir\n"
        )
        c = LayoutCell(name="mini_mir", pdk_name=pdk.name, expected_ports=["IREF", "IOUT", "VG", "AVSS"])
        place_abutted_mos_strip(
            c, pdk, "MIR", "nmos",
            specs=[
                {"name": "D_L", "is_dummy": True, "nets": {"S": "AVSS", "D": "AVSS", "G": "AVSS", "B": "AVSS"}},
                {"name": "M0", "member": "A", "nets": {"S": "AVSS", "D": "IREF", "G": "VG", "B": "AVSS"}},
                {"name": "M1", "member": "B", "nets": {"S": "AVSS", "D": "IOUT", "G": "VG", "B": "AVSS"}},
                # Deliberately OMIT D_R (1 dummy instead of 2!)
            ],
            center_x=0.0, y0=3.0, fw_um=3.0, l_um=0.6, nf_per_unit=2,
        )
        for p in ["IREF", "IOUT", "VG", "AVSS"]:
            c.add_pin(p, "M1", 0.0, 0.0, 0.5, 0.5)
        with tempfile.TemporaryDirectory() as tmp:
            tp = Path(tmp)
            cdl_p = tp / "mini_mir.cdl"
            cdl_p.write_text(cdl_txt, encoding="utf-8")
            plan_p = tp / "plan.json"
            plan_p.write_text(json.dumps(init_plan_draft(cdl_p, "mini_mir"), indent=2), encoding="utf-8")
            ir_p = c.save_json(tp / "mini_mir.layout.json")
            res = verify_project(cdl_p, "mini_mir", plan_p, ir_p, pdk_path=pdk_p, mode="precheck")
            self.assertEqual(res["device_reconciliation"]["dummy_cdl_count"], 2)
            self.assertEqual(res["device_reconciliation"]["dummy_ir_count"], 1)
            self.assertTrue(any("SCHEMATIC_IR_DUMMY_COUNT_MISMATCH" in e for e in res["errors"]), res["errors"])

    def test_r4_02_uncontacted_cascode_with_third_terminal_gate_fanout_blocked_and_caught(self) -> None:
        """If M1.D==VX, M2.S==VX, AND M3.G==VX (not a pin!), strip MUST NOT drop contacts & Engine 1 MUST catch forced open!"""
        pdk = self.smic_pdk
        # (a) Pre-gen protection: place_abutted_mos_strip sees M3.G==VX in specs -> forces CONTACTED (abut=3), NOT uncontacted (abut=2)!
        c1 = LayoutCell(name="cascode_fanout_safe", pdk_name=pdk.name, expected_ports=["VSS", "VOUT", "VG1", "VG2", "VOUT3"])
        res1 = place_abutted_mos_strip(
            c1, pdk, "CASC3", "nmos",
            specs=[
                {"name": "M1", "nets": {"S": "VSS", "D": "VX", "G": "VG1", "B": "VSS"}},
                {"name": "M2", "nets": {"S": "VX", "D": "VOUT", "G": "VG2", "B": "VSS"}},
                {"name": "M3", "nets": {"S": "VSS", "D": "VOUT3", "G": "VX", "B": "VSS"}},
            ],
            center_x=0.0, y0=3.0, fw_um=3.0, l_um=0.5, nf_per_unit=1,
            allow_uncontacted_cascode=True,
        )
        self.assertEqual(res1["shared_cascode_junctions"], 0)
        self.assertEqual(res1["shared_contacted_junctions"], 1)
        self.assertEqual(res1["instances"][0].params["right_abut"], 3)

        # (b) Engine 1 post-extraction catch: if someone places M1/M2 uncontacted first and LATER adds M3 with G=VX -> FAIL!
        c2 = LayoutCell(name="cascode_fanout_bad", pdk_name=pdk.name, expected_ports=["VSS", "VOUT", "VG1", "VG2", "VOUT3"])
        res2 = place_abutted_mos_strip(
            c2, pdk, "CASC2", "nmos",
            specs=[
                {"name": "M1", "nets": {"S": "VSS", "D": "VX", "G": "VG1", "B": "VSS"}},
                {"name": "M2", "nets": {"S": "VX", "D": "VOUT", "G": "VG2", "B": "VSS"}},
            ],
            center_x=0.0, y0=3.0, fw_um=3.0, l_um=0.5, nf_per_unit=1,
            allow_uncontacted_cascode=True,
        )
        self.assertEqual(res2["shared_cascode_junctions"], 1)
        # Later add M3 whose Gate needs VX!
        add_mos_unit(c2, pdk, "M3", "nmos", 12.0, 3.0, 3.0, 0.5, 1, {"S": "VSS", "D": "VOUT3", "G": "VX", "B": "VSS"})
        place_guard_ring(c2, pdk, "GR", BBox(-5.0, 1.0, 18.0, 9.0), net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        geom = extract_and_audit_geometry(c2, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("UNCONTACTED_NODE_HAS_EXTERNAL_FANOUT", {v.code for v in geom.violations})

    def test_r4_03_sd_sharing_compatibility_guard_blocks_bulk_flavor_hv_and_dummy_signal(self) -> None:
        """Refuse cross-instance S/D sharing across mismatched bulk, model flavor, HV asymmetric S/D, or dummy-on-signal!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="compat_guard", pdk_name=pdk.name)
        # (a) Different bulk nets (B=AVSS vs B=SUB_ISO) -> MUST insert STI break (2 islands)!
        r_bulk = place_abutted_mos_strip(
            c, pdk, "DIFF_BULK", "nmos",
            specs=[
                {"name": "N0", "nets": {"S": "S_COM", "D": "D0", "G": "VG", "B": "AVSS"}},
                {"name": "N1", "nets": {"S": "S_COM", "D": "D1", "G": "VG", "B": "SUB_ISO"}},
            ],
            center_x=0.0, y0=2.0, fw_um=2.0, l_um=0.5, nf_per_unit=2,
        )
        self.assertEqual(r_bulk["diff_islands"], 2)

        # (b) Different voltage_class (1p8v vs 3p3v) -> MUST insert STI break!
        r_vc = place_abutted_mos_strip(
            c, pdk, "DIFF_VCLASS", "nmos",
            specs=[
                {"name": "N2", "nets": {"S": "AVSS", "D": "D2", "G": "VG", "B": "AVSS"}, "params": {"voltage_class": "1p8v"}},
                {"name": "N3", "nets": {"S": "AVSS", "D": "D3", "G": "VG", "B": "AVSS"}, "params": {"voltage_class": "3p3v"}},
            ],
            center_x=0.0, y0=8.0, fw_um=2.0, l_um=0.5, nf_per_unit=2,
        )
        self.assertEqual(r_vc["diff_islands"], 2)

        # (c) Asymmetric HV LDMOS -> MUST insert STI break!
        r_hv = place_abutted_mos_strip(
            c, pdk, "HV_ASYM", "nmos",
            specs=[
                {"name": "HV0", "nets": {"S": "AVSS", "D": "D4", "G": "VG", "B": "AVSS"}, "params": {"model": "nldmos_20v"}},
                {"name": "HV1", "nets": {"S": "AVSS", "D": "D5", "G": "VG", "B": "AVSS"}, "params": {"model": "nldmos_20v"}},
            ],
            center_x=0.0, y0=14.0, fw_um=2.0, l_um=0.5, nf_per_unit=2,
        )
        self.assertEqual(r_hv["diff_islands"], 2)

        # (d) Dummy next to active on non-rail signal net VTAIL -> MUST NOT merge unless allow_dummy_signal_share=True!
        r_dum = place_abutted_mos_strip(
            c, pdk, "DUM_SIG", "pmos",
            specs=[
                {"name": "D0", "is_dummy": True, "nets": {"S": "VTAIL", "D": "VTAIL", "G": "AVDD", "B": "AVDD"}},
                {"name": "P0", "nets": {"S": "VTAIL", "D": "DN", "G": "VIN", "B": "AVDD"}},
            ],
            center_x=0.0, y0=20.0, fw_um=2.0, l_um=0.5, nf_per_unit=2,
        )
        self.assertEqual(r_dum["diff_islands"], 2)

    def test_r4_04_partial_nwell_overhang_caught_even_when_center_inside_nwell(self) -> None:
        """MOS center (cx, cy) is inside NW, but right edge of DIFF pokes outside NW -> MUST FAIL PMOS_DIFF_OUTSIDE_NWELL!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="partial_nw", pdk_name=pdk.name)
        m = add_mos_unit(c, pdk, "P0", "pmos", 2.0, 2.0, 4.0, 0.5, 4, {"S": "AVDD", "D": "OUT", "G": "VG", "B": "AVDD"}, add_nwell=False)
        diff_r = [r for r in c.rects if r.layer == "DIFF"][0]
        # NW covers center (cx, cy) and left 70%, but stops 0.5um short of diff_r.x1!
        c.add_rect("NW", diff_r.x0 - 0.80, diff_r.y0 - 0.80, diff_r.x1 - 0.50, diff_r.y1 + 0.80, net="AVDD", role="well")
        add_well_tap_strip(c, pdk, diff_r.x0 - 0.60, diff_r.y0, diff_r.x0 - 0.15, diff_r.y1, net="AVDD", kind="NW")
        self.assertTrue(diff_r.x0 - 0.80 <= diff_r.bbox.cx <= diff_r.x1 - 0.50)

        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("PMOS_DIFF_OUTSIDE_NWELL", {v.code for v in geom.violations})

    def test_r4_05_large_guard_ring_has_no_20_contact_cap(self) -> None:
        """A 100um-wide Guard Ring MUST generate pitch-driven >100 contacts, NEVER capped at 20!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="big_ring", pdk_name=pdk.name)
        place_guard_ring(c, pdk, "BIG_GR", BBox(0.0, 0.0, 100.0, 60.0), net="AVSS", kind="PSUB", ring_width_um=1.0, clearance_um=0.8)
        h_vias = [v for v in c.vias if v.via_type == "LICON" and v.cols > 1]
        v_vias = [v for v in c.vias if v.via_type == "LICON" and v.rows > 1]
        self.assertGreater(h_vias[0].cols, 100)
        self.assertGreater(v_vias[0].rows, 80)

    # ------------------------------------------------------------------
    # Engine 2 (G·V = I Resistive Network Solver) Physics & Red-Team Tests
    # ------------------------------------------------------------------

    def test_e2_01_analytic_mna_accuracy_and_local_narrow_neck_em_caught(self) -> None:
        """Wide 4.0um AVDD trunk feeds a 0.30um narrow neck carrying 1.5mA -> Engine 2 MUST catch LOCAL_SEGMENT_EM_VIOLATION!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="neck_em", pdk_name=pdk.name, expected_ports=["AVDD"])
        m = add_mos_unit(c, pdk, "P0", "pmos", 12.0, 2.0, 4.0, 0.6, 2, {"S": "AVDD", "D": "OUT", "G": "VG", "B": "AVDD"})
        sx, sy = 0.5 * (m.terminals["S"][0] + m.terminals["S"][2]), 0.5 * (m.terminals["S"][1] + m.terminals["S"][3])
        # Wide 3.0um trunk from x=0 to x=6, then a skinny 0.30um M1 neck from x=6 to sx!
        add_wire_h(c, pdk, "M1", 0.0, 6.0, sy, 3.0, net="AVDD", role="power")
        add_wire_h(c, pdk, "M1", 5.8, sx + 0.20, sy, 0.30, net="AVDD", role="route")
        c.add_pin("AVDD", "M1", 0.0, sy - 1.0, 1.0, sy + 1.0)
        c.net_budgets.append(CriticalNetBudget(net="AVDD", role="POWER", i_rms_mA=1.50))

        # Check analytic Thevenin R_eq (~ R_sq*(5.5/3.0 + (sx-6)/0.30))
        g = extract_net_resistive_graph(c, pdk, "AVDD")
        t_nid = g.terminal_node_ids.get(("P0", "S")) or next(
            nid for (dn, tn), nid in g.terminal_node_ids.items() if dn == "P0" and tn.startswith("S")
        )
        req = equivalent_resistance_ohm(g, g.pin_node_ids, t_nid)
        self.assertIsNotNone(req)
        r_sq = float(pdk.layer("M1")["r_sheet_ohm_sq"])
        expected_r = r_sq * (5.5 / 3.0 + max(0.5, sx - 6.0) / 0.30)
        self.assertAlmostEqual(req, expected_r, delta=0.45 * expected_r)

        rep = audit_resistive_networks(c, pdk)
        codes = {v.code for v in rep.violations}
        self.assertIn("LOCAL_SEGMENT_EM_VIOLATION", codes)
        self.assertIn("CURRENT_CROWDING_RISK", codes)

    def test_e2_02_local_single_via_bottleneck_caught_despite_many_other_vias(self) -> None:
        """Net has 32 parallel vias elsewhere, but 1 single V1 cut carries all 1.2mA to the load -> LOCAL_VIA_EM_BOTTLENECK!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="via_bottle", pdk_name=pdk.name, expected_ports=["AVDD"])
        m = add_mos_unit(c, pdk, "P0", "pmos", 10.0, 2.0, 4.0, 0.6, 2, {"S": "AVDD", "D": "OUT", "G": "VG", "B": "AVDD"})
        sx, sy = 0.5 * (m.terminals["S"][0] + m.terminals["S"][2]), 0.5 * (m.terminals["S"][1] + m.terminals["S"][3])
        # Wide M2 rail from pin (x=0) to x=14 with 32 decoy V1 cuts at x=2 (to floating stub) + ONE single V1 cut at (sx, sy)!
        add_wire_h(c, pdk, "M2", 0.0, sx + 1.0, sy, 2.0, net="AVDD", role="power")
        add_wire_h(c, pdk, "M1", 1.0, 4.0, sy, 2.0, net="AVDD", role="power")
        add_via_array(c, pdk, "V1", 2.5, sy, rows=4, cols=8, net="AVDD", role="power", add_metal_pads=False)
        # Single 1x1 V1 bottleneck feeding all 1.2mA into P0.S! (smic18mmrf V1 i_max_mA_per_cut = 0.45 mA < 1.2 mA!)
        add_via_array(c, pdk, "V1", sx, sy, rows=1, cols=1, net="AVDD", role="power", add_metal_pads=False)
        c.add_pin("AVDD", "M2", 0.0, sy - 0.8, 1.0, sy + 0.8)
        c.net_budgets.append(CriticalNetBudget(net="AVDD", role="POWER", i_rms_mA=1.20))

        rep = audit_resistive_networks(c, pdk)
        self.assertIn("LOCAL_VIA_EM_BOTTLENECK", {v.code for v in rep.violations})

    def test_e2_03_source_equipotential_ir_mismatch_caught_vs_star_feed_passes(self) -> None:
        """Asymmetric daisy-chain AVSS feed across matched mirror M_A / M_B causes dV_S > 1mV -> SOURCE_IR_MISMATCH!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="src_ir", pdk_name=pdk.name, expected_ports=["AVSS"])
        ma = add_mos_unit(c, pdk, "M_A", "nmos", 2.0, 2.0, 4.0, 0.6, 2, {"S": "AVSS", "D": "D_A", "G": "VG", "B": "AVSS"})
        mb = add_mos_unit(c, pdk, "M_B", "nmos", 42.0, 2.0, 4.0, 0.6, 2, {"S": "AVSS", "D": "D_B", "G": "VG", "B": "AVSS"})
        sa_x, sa_y = 0.5 * (ma.terminals["S"][0] + ma.terminals["S"][2]), 0.5 * (ma.terminals["S"][1] + ma.terminals["S"][3])
        sb_x, _ = 0.5 * (mb.terminals["S"][0] + mb.terminals["S"][2]), 0.5 * (mb.terminals["S"][1] + mb.terminals["S"][3])
        # Long thin 0.35um M1 daisy chain from left pin (next to M_A) 40um over to M_B carrying 0.40mA total (0.20mA each)!
        # R(M_A->M_B) = 0.08 * (40 / 0.35) = 9.14 Ohm -> dV_S = 0.20mA * 9.14 = 1.83 mV > 1.0 mV!
        add_wire_h(c, pdk, "M1", 0.5, sb_x + 0.5, sa_y, 0.35, net="AVSS", role="power")
        c.add_pin("AVSS", "M1", 0.5, sa_y - 0.17, 1.5, sa_y + 0.17)
        c.net_budgets.append(CriticalNetBudget(net="AVSS", role="GROUND", i_rms_mA=0.40))
        c.matching_groups.append(MatchingGroup(name="MIR_AB", pattern="AB", members={"A": ["M_A"], "B": ["M_B"]}))

        rep_bad = audit_resistive_networks(c, pdk, max_source_delta_mV=1.0)
        self.assertIn("SOURCE_IR_MISMATCH", {v.code for v in rep_bad.violations})
        self.assertGreater(rep_bad.source_equipotential_mV["MIR_AB"], 1.0)

        # Now move pin to symmetric center X = 0.5*(sa_x + sb_x) -> dV_S drops to ~0.00 mV!
        c.pins.clear()
        mid_x = 0.5 * (sa_x + sb_x)
        c.add_pin("AVSS", "M1", mid_x - 0.5, sa_y - 0.17, mid_x + 0.5, sa_y + 0.17)
        rep_ok = audit_resistive_networks(c, pdk, max_source_delta_mV=1.0)
        self.assertNotIn("SOURCE_IR_MISMATCH", {v.code for v in rep_ok.violations})
        self.assertLess(rep_ok.source_equipotential_mV["MIR_AB"], 0.15)

    def test_e2_04_equal_length_diff_pair_resistance_mismatch_and_high_z_shield_caught(self) -> None:
        """Equal-length P/N diff pair where N uses narrower metal -> DIFF_RESISTANCE_MISMATCH; skinny long shield -> SHIELD_HIGH_IMPEDANCE!"""
        pdk = self.smic_pdk
        c = LayoutCell(name="diff_r_and_shield", pdk_name=pdk.name, expected_ports=["VINP", "VINN", "AVSS"])
        mp = add_mos_unit(c, pdk, "MP", "nmos", 2.0, 2.0, 2.0, 0.5, 2, {"S": "AVSS", "D": "DP", "G": "VINP", "B": "AVSS"})
        mn = add_mos_unit(c, pdk, "MN", "nmos", 8.0, 2.0, 2.0, 0.5, 2, {"S": "AVSS", "D": "DN", "G": "VINN", "B": "AVSS"})
        gpx, gpy = 0.5 * (mp.terminals["G"][0] + mp.terminals["G"][2]), 0.5 * (mp.terminals["G"][1] + mp.terminals["G"][3])
        gnx, gny = 0.5 * (mn.terminals["G"][0] + mn.terminals["G"][2]), 0.5 * (mn.terminals["G"][1] + mn.terminals["G"][3])

        # EXACT SAME LENGTH (40um) on M1, but VINP is 0.80um wide (R=4 Ohm) and VINN is 0.24um wide (R=13.3 Ohm)!
        add_wire_v(c, pdk, "M1", gpx, gpy, gpy + 40.0, 0.80, net="VINP", role="diff")
        add_wire_v(c, pdk, "M1", gnx, gny, gny + 40.0, 0.24, net="VINN", role="diff")
        c.add_pin("VINP", "M1", gpx - 0.4, gpy + 39.2, gpx + 0.4, gpy + 40.0)
        c.add_pin("VINN", "M1", gnx - 0.12, gny + 39.2, gnx + 0.12, gny + 40.0)
        c.diff_pairs.append(DifferentialPairSpec(name="DP_R", net_p="VINP", net_n="VINN", max_length_mismatch_pct=5.0))

        # Ultra-long skinny single-end-tied M1 shield (150um / 0.23um * 0.08 = 52 Ohm > 40 Ohm limit!)
        add_wire_v(c, pdk, "M1", 5.5, 0.0, 150.0, 0.23, net="AVSS", role="shield")
        c.add_pin("AVSS", "M1", 5.3, 0.0, 5.7, 0.5)

        rep = audit_resistive_networks(c, pdk, max_shield_r_ohm=40.0)
        codes = {v.code for v in rep.violations}
        self.assertIn("DIFF_RESISTANCE_MISMATCH", codes)
        self.assertIn("SHIELD_HIGH_IMPEDANCE", codes)
        self.assertGreater(rep.diff_r_eq_ohm["DP_R"]["mismatch_pct"], 50.0)
        self.assertGreater(rep.net_results["AVSS"].shield_r_max_ohm, 40.0)


if __name__ == "__main__":
    unittest.main()
