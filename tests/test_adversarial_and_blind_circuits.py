"""Adversarial Fault-Injection, Rename/Shuffle Invariance & Unseen Blind Circuit Tests.

Independently stress-tests the verification and auto-synthesis engines against 14 real
failure modes and blind generalization cases (zero mocked-out validators):
  01. Swapping BJT 1:8 ratio or off-centering m=1 reference -> physical_audit FAIL
  02. Collapsing precision resistor units (20->10) or swapping nets -> physical_audit FAIL
  03. Deleting MIM capacitor via stack (preserving labels) -> LABEL_BLIND_PHYSICAL_OPEN
  04. Deleting required supply pin or breaking VSS connectivity -> physical_audit FAIL
  05. Floating shield rectangle labeled 'VSS' -> FLOATING_SHIELD_ISLAND
  06. Contradictory Magic DRC & Netgen LVS negative control reports -> verifier FAIL
  07. Post-route metal widening violating PDK min_spacing -> POST_ROUTE_DRC_SPACING
  08. Deleting Well/Substrate TAP shapes -> Engine 1 & physical_audit FAIL
  09. Candidate #1 fault injection via candidate_hooks -> automatic fallback to feasible #2/#3 PASS
  10. Unsupported X-subcircuit model -> fail-closed UNSUPPORTED (no silent drop!)
  11. Commercial X-subcircuit MOS W_eff unification & 2x W_eff tamper detection
  12. Random instance rename + CDL line shuffle invariance on Bandgap (exact 1:8 & 4:20 preserved!)
  13. Truly unseen blind circuit: StrongARM Dynamic Latch Comparator end-to-end synthesis PASS
  14. Matched-device upper-metal (M2-M6) asymmetric overflight coverage detection
"""

from __future__ import annotations

import copy
import json
import tempfile
import unittest
from pathlib import Path

from als.device_semantics import normalize_circuit
from als.engines import (
    audit_physical_equivalence,
    extract_and_audit_geometry,
    synthesize_from_cdl,
)
from als.pdk import load_pdk
from als.plan_checker import parse_cdl_subckt
from als.verifier import sha256_file, verify_layout
from als.virtuoso_runner import parse_magic_drc_report, parse_netgen_lvs_report
from tests.test_engines345_generalization import BANDGAP_CDL, LDO_CDL


ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK = ROOT / "profiles" / "smic18mmrf.json"


# Truly unseen StrongARM Dynamic Latch Comparator (never used in floorplan/router tuning!)
STRONGARM_BLIND_CDL = """\
* Truly Unseen StrongARM Dynamic Latch Comparator (SMIC18MMRF)
.SUBCKT strongarm_comp AVDD AVSS CLK VINP VINN VOUTP VOUTN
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
.ENDS strongarm_comp
"""

BANDGAP_RENAMED_SHUFFLED_CDL = """\
* Bandgap with adversarial alphabetical-inversion renames + shuffled CDL line order!
.SUBCKT cmos_bg_shuffled VDD VSS VBG
Q_AAA_8X   VSS   VSS    N_Q2E  pnp_v       m=8
R_AAA_OUT  VBG   VSS    rpposab_ckt w=2u l=10u m=20
XM_SU_Z2   N_DN2 N_SU   VSS    VSS n18_ckt w=1u l=2.0u nf=1 m=1
XM_Z_CUR3  VBG   N_DN2  VDD    VDD p18_ckt w=4u l=1.0u nf=2 m=2
XM_A_DP2   N_DN2 N_VB   N_TAIL VDD p18_ckt w=4u l=0.8u nf=2 m=2
C_ZZZ_C1   N_DN2 VDD    mim2_ckt w=8u l=8u m=2
XM_Z_LD1   N_DN1 N_DN1  VSS    VSS n18_ckt w=3u l=1.0u nf=2 m=2
XM_B_CUR1  N_VA  N_DN2  VDD    VDD p18_ckt w=4u l=1.0u nf=2 m=2
Q_ZZZ_REF  VSS   VSS    N_VA   pnp_v       m=1
XM_Z_DP1   N_DN1 N_VA   N_TAIL VDD p18_ckt w=4u l=0.8u nf=2 m=2
XM_A_TAIL  N_TAIL N_BIAS VDD   VDD p18_ckt w=4u l=1.0u nf=2 m=2
R_ZZZ_PTAT N_VB  N_Q2E  rpposab_ckt w=2u l=10u m=4
XM_A_LD2   N_DN2 N_DN1  VSS    VSS n18_ckt w=3u l=1.0u nf=2 m=2
XM_Z_BREF  N_BIAS N_BIAS VDD   VDD p18_ckt w=4u l=1.0u nf=2 m=1
XM_A_CUR2  N_VB  N_DN2  VDD    VDD p18_ckt w=4u l=1.0u nf=2 m=2
XM_SU_A1   N_SU  N_BIAS VSS    VSS n18_ckt w=1u l=2.0u nf=1 m=1
.ENDS cmos_bg_shuffled
"""

UNSUPPORTED_SUBCKT_CDL = """\
.SUBCKT bad_macro AVDD AVSS VIN VOUT
XM1 VOUT VIN AVSS AVSS n18_ckt w=2u l=0.5u nf=2 m=1
XU_MYSTERY VOUT VIN AVDD unknown_blackbox_ip param=42
.ENDS bad_macro
"""


class TestAdversarialAndBlindCircuits(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk = load_pdk(SMIC_PDK)
        cls._td = tempfile.TemporaryDirectory()
        td = Path(cls._td.name)
        cls.bg_cdl_path = td / "cmos_bandgap.cdl"
        cls.bg_cdl_path.write_text(BANDGAP_CDL, encoding="utf-8")
        cls.ldo_cdl_path = td / "analog_ldo.cdl"
        cls.ldo_cdl_path.write_text(LDO_CDL, encoding="utf-8")
        cls.bg_circuit = parse_cdl_subckt(cls.bg_cdl_path, "cmos_bandgap", x_mos_models=("n18_ckt", "p18_ckt"))
        cls.ldo_circuit = parse_cdl_subckt(cls.ldo_cdl_path, "analog_ldo", x_mos_models=("n18_ckt", "p18_ckt"))
        cls.bg_res = synthesize_from_cdl(cls.bg_cdl_path, "cmos_bandgap", cls.pdk, n_sa_iters=140, seed=2026)
        cls.ldo_res = synthesize_from_cdl(cls.ldo_cdl_path, "analog_ldo", cls.pdk, n_sa_iters=100, seed=99)

    @classmethod
    def tearDownClass(cls) -> None:
        cls._td.cleanup()

    def test_01_swap_bjt_ratio_and_offcenter_rejected(self) -> None:
        cell = copy.deepcopy(self.bg_res.cell)
        for d in cell.devices:
            if d.kind == "bjt":
                if d.member == "Q_REF":
                    d.member = "Q_8X"
                    d.nets["E"] = "N_Q2E"
                elif d.member == "Q_8X":
                    d.member = "Q_REF"
                    d.nets["E"] = "N_VA"
        paud = audit_physical_equivalence(cell, self.bg_circuit, self.pdk, power_nets=("VDD",), ground_nets=("VSS",))
        self.assertEqual(paud.status, "FAIL")
        codes = {v.code for v in paud.violations}
        self.assertIn("BJT_UNIT_COUNT_MISMATCH", codes)

        # Also verify off-centered m=1 reference is caught!
        cell2 = copy.deepcopy(self.bg_res.cell)
        q_ref = next(d for d in cell2.devices if d.kind == "bjt" and d.member == "Q_REF")
        q_corner = next(d for d in cell2.devices if d.kind == "bjt" and d.member == "Q_8X" and abs(d.x0 - q_ref.x0) > 2.0)
        q_ref.x0, q_corner.x0 = q_corner.x0, q_ref.x0
        q_ref.x1, q_corner.x1 = q_corner.x1, q_ref.x1
        q_ref.y0, q_corner.y0 = q_corner.y0, q_ref.y0
        q_ref.y1, q_corner.y1 = q_corner.y1, q_ref.y1
        paud2 = audit_physical_equivalence(cell2, self.bg_circuit, self.pdk, power_nets=("VDD",), ground_nets=("VSS",))
        self.assertIn("BJT_COMMON_CENTROID_OFF_CENTER", {v.code for v in paud2.violations})

    def test_02_resistor_collapse_or_net_swap_rejected(self) -> None:
        cell = copy.deepcopy(self.bg_res.cell)
        removed = 0
        new_devs = []
        for d in cell.devices:
            if d.kind == "resistor" and d.member == "R_OUT" and removed < 10:
                removed += 1
                continue
            new_devs.append(d)
        cell.devices = new_devs
        paud = audit_physical_equivalence(cell, self.bg_circuit, self.pdk, power_nets=("VDD",), ground_nets=("VSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("RESISTOR_UNIT_COUNT_MISMATCH", {v.code for v in paud.violations})

    def test_03_mim_missing_via_stack_label_blind_open_rejected(self) -> None:
        cell = copy.deepcopy(self.bg_res.cell)
        # Strip ALL V5/V4/V3 vias while preserving EVERY .net label on metal rectangles!
        cell.vias = [v for v in cell.vias if v.via_type not in ("V5", "V4", "V3")]
        paud = audit_physical_equivalence(cell, self.bg_circuit, self.pdk, power_nets=("VDD",), ground_nets=("VSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("LABEL_BLIND_PHYSICAL_OPEN", {v.code for v in paud.violations})

    def test_04_missing_supply_pin_rejected(self) -> None:
        cell = copy.deepcopy(self.bg_res.cell)
        cell.pins = [p for p in cell.pins if p.name != "VSS"]
        paud = audit_physical_equivalence(cell, self.bg_circuit, self.pdk, power_nets=("VDD",), ground_nets=("VSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("MISSING_SUPPLY_PIN", {v.code for v in paud.violations})

    def test_05_floating_shield_labeled_vss_rejected(self) -> None:
        cell = copy.deepcopy(self.ldo_res.cell)
        bb = cell.bbox()
        # Drop an isolated M2 shield strip far outside all AVSS shapes, labeled net="AVSS"!
        cell.add_rect("M2", bb.x1 + 5.0, bb.y0 + 5.0, bb.x1 + 5.4, bb.y0 + 15.0, net="AVSS", role="shield")
        paud = audit_physical_equivalence(cell, self.ldo_circuit, self.pdk, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("FLOATING_SHIELD_ISLAND", {v.code for v in paud.violations})

    def test_06_contradictory_magic_drc_and_netgen_lvs_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            drc_p = Path(td) / "bad_magic_drc.rpt"
            drc_p.write_text(
                "analog_ldo\n"
                "----------------------------------------\n"
                "Metal1 spacing < 0.14um (met1.2)\n"
                "----------------------------------------\n"
                " 10 20 30 40\n"
                "[INFO]: COUNT: 0\n",
                encoding="utf-8",
            )
            parsed_drc = parse_magic_drc_report(drc_p, expected_top_cell="analog_ldo")
            self.assertFalse(parsed_drc["module_clean"])

            lvs_p = Path(td) / "bad_netgen_lvs.rpt"
            lvs_p.write_text(
                "Circuit 1: analog_ldo | Circuit 2: analog_ldo\n"
                "Netlists do not match.\n"
                "Pin mismatches: 2\n"
                "Circuits match uniquely.\n",
                encoding="utf-8",
            )
            parsed_lvs = parse_netgen_lvs_report(lvs_p, top_cell="analog_ldo")
            self.assertFalse(parsed_lvs["clean"])

            # Verify verify_layout ALSO rejects external PASS claims backed by those contradictory files!
            cell = copy.deepcopy(self.ldo_res.cell)
            ledger = {
                "bound_layout_sha256": cell.sha256(),
                "stages": {
                    "Foundry DRC (Magic / Calibre)": "PASS",
                    "Foundry LVS (Netgen / Calibre)": "PASS",
                },
                "evidence": {
                    "magic_drc": {"file": drc_p.name, "path": str(drc_p), "sha256": sha256_file(drc_p)},
                    "netgen_lvs": {"file": lvs_p.name, "path": str(lvs_p), "sha256": sha256_file(lvs_p)},
                },
            }
            rep = verify_layout(cell, self.pdk, external_signoff_override=ledger, evidence_base_dir=td)
            self.assertEqual(rep.verification_level, "FAIL")

    def test_07_post_route_widening_drc_spacing_rejected(self) -> None:
        cell = copy.deepcopy(self.ldo_res.cell)
        # Find two different-net M2 route shapes and inject a near-touching spacing violation (0.05um < 0.28um)
        m2_routes = [r for r in cell.rects if r.layer == "M2" and r.role == "route" and r.net]
        self.assertTrue(m2_routes)
        r0 = m2_routes[0]
        other_net = "VREF" if r0.net != "VREF" else "VOUT"
        cell.add_rect("M2", r0.x1 + 0.05, r0.y0, r0.x1 + 0.45, r0.y1, net=other_net, role="route")
        paud = audit_physical_equivalence(cell, self.ldo_circuit, self.pdk, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("POST_ROUTE_DRC_SPACING", {v.code for v in paud.violations})

    def test_08_deleted_well_tap_rejected_by_engine1_and_paud(self) -> None:
        cell = copy.deepcopy(self.ldo_res.cell)
        cell.rects = [r for r in cell.rects if not (r.layer == "TAP" and r.net == "AVDD")]
        paud = audit_physical_equivalence(cell, self.ldo_circuit, self.pdk, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("MISSING_WELL_TAP", {v.code for v in paud.violations})
        geom = extract_and_audit_geometry(cell, self.pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")

    def test_09_candidate1_fault_triggers_auto_fallback_to_feasible_candidate(self) -> None:
        # Sabotage Candidate A (top-ranked OTA winner) with an intentional M3 short between VINP and VOUT;
        # synthesizer MUST reject CAND_A (feasible=False) and automatically promote feasible CAND_B!
        ota_cdl = ROOT / "examples" / "06-smic18mmrf-two-stage-miller-ota" / "out" / "smic18mmrf_miller_ota.cdl"
        if not ota_cdl.is_file():
            self.skipTest("Example 06 CDL not generated yet")

        def _sabotage(cell, _rspecs):
            bb = cell.bbox()
            cell.add_rect("M3", bb.x0 + 3.0, bb.cy - 0.5, bb.x1 - 3.0, bb.cy + 0.5, net="VINP", role="route")
            cell.add_rect("M3", bb.x0 + 3.0, bb.cy - 0.5, bb.x1 - 3.0, bb.cy + 0.5, net="VOUT", role="route")

        res = synthesize_from_cdl(
            ota_cdl, "smic18mmrf_miller_ota", self.pdk, n_sa_iters=140, seed=2026,
            candidate_hooks={"CAND_A_SYMMETRIC_SPINE_WING": _sabotage},
        )
        self.assertNotEqual(res.selected_candidate, "CAND_A_SYMMETRIC_SPINE_WING")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        cand_a_ev = next(ev for ev in res.candidate_evaluations if ev.name == "CAND_A_SYMMETRIC_SPINE_WING")
        self.assertFalse(cand_a_ev.feasible)

    def test_10_unsupported_x_subcircuit_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad_macro.cdl"
            p.write_text(UNSUPPORTED_SUBCKT_CDL, encoding="utf-8")
            res = synthesize_from_cdl(p, "bad_macro", self.pdk, n_sa_iters=40, seed=1)
        self.assertEqual(res.selected_candidate, "UNSUPPORTED")
        self.assertTrue(res.unsupported_devices)
        self.assertEqual(res.physical_audit.status, "FAIL")

    def test_11_mos_weff_unification_and_tamper_detection(self) -> None:
        # Verify commercial X-subckt XM_PASS (p18_ckt w=8u l=0.35u nf=4 m=6) normalizes to exact W_eff = 48.0um
        ndevs, errs = normalize_circuit(self.ldo_circuit, self.pdk)
        self.assertFalse(errs)
        xm_pass = next(d for d in ndevs if d.inst_path == "XM_PASS")
        self.assertAlmostEqual(xm_pass.w_eff_um, 48.0, places=3)

        # Tamper fw_um by 2x -> physical_audit MUST reject MOS_WEFF_MISMATCH!
        cell = copy.deepcopy(self.ldo_res.cell)
        for d in cell.devices:
            if d.member == "XM_PASS":
                d.params["fw_um"] = float(d.params["fw_um"]) * 2.0
        paud = audit_physical_equivalence(cell, self.ldo_circuit, self.pdk, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(paud.status, "FAIL")
        self.assertIn("MOS_WEFF_MISMATCH", {v.code for v in paud.violations})

    def test_12_random_rename_and_cdl_line_shuffle_invariance(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "cmos_bg_shuffled.cdl"
            p.write_text(BANDGAP_RENAMED_SHUFFLED_CDL, encoding="utf-8")
            res = synthesize_from_cdl(p, "cmos_bg_shuffled", self.pdk, n_sa_iters=140, seed=2026)

        self.assertEqual(res.routing.grid_status, "GRID_ROUTING_PASS")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.geometry_audit.status, "PASS")
        self.assertEqual(res.resistive_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        # Even with Q_AAA_8X alphabetically BEFORE Q_ZZZ_REF & R_AAA_OUT BEFORE R_ZZZ_PTAT, exact counts MUST hold!
        self.assertEqual(res.summary["bjt_unit_counts"], {"Q_ZZZ_REF": 1, "Q_AAA_8X": 8})
        self.assertEqual(res.summary["resistor_unit_counts"], {"R_ZZZ_PTAT": 4, "R_AAA_OUT": 20})

    def test_13_unseen_blind_strongarm_dynamic_latch_comparator(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "strongarm_comp.cdl"
            p.write_text(STRONGARM_BLIND_CDL, encoding="utf-8")
            res = synthesize_from_cdl(p, "strongarm_comp", self.pdk, n_sa_iters=120, seed=2026)

        btypes = [b.block_type for b in res.topology.blocks]
        self.assertIn("diff_pair", btypes)
        self.assertGreaterEqual(btypes.count("cross_coupled"), 2)
        iso_kinds = {r["kind"] for r in res.topology.isolation_requirements}
        self.assertIn("DOUBLE_GUARD_RING_DNW", iso_kinds)
        self.assertEqual(res.routing.grid_status, "GRID_ROUTING_PASS")
        self.assertEqual(res.physical_audit.physical_routing_status, "PHYSICAL_ROUTING_PASS")
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.geometry_audit.status, "PASS")
        self.assertEqual(res.resistive_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")

    def test_14_matched_upper_metal_coverage_asymmetry_detected(self) -> None:
        cell = copy.deepcopy(self.ldo_res.cell)
        mg = next(m for m in cell.matching_groups if len(m.members) >= 2)
        first_member = next(iter(mg.members.keys()))
        dev_map = {d.name: d for d in cell.devices}
        # Blanket ONLY the first member with wide M4 metal -> coverage spread jumps > 30%!
        for dn in mg.members[first_member]:
            d = dev_map.get(dn)
            if d and not d.is_dummy:
                cell.add_rect("M4", d.x0, d.y0, d.x1, d.y1, net="AVDD", role="route")
        paud = audit_physical_equivalence(cell, self.ldo_circuit, self.pdk, power_nets=("AVDD",), ground_nets=("AVSS",), check_drc_spacing=False)
        self.assertIn("MATCHED_UPPER_METAL_ASYMMETRY", {v.code for v in paud.violations})
        self.assertIn(mg.name, paud.metrics["matched_metal_coverage"])


if __name__ == "__main__":
    unittest.main()
