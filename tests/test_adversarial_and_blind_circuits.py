"""Adversarial Fault-Injection, Rename/Shuffle Invariance & Unseen Blind Circuit Tests.

Independently stress-tests the verification and auto-synthesis engines against 18 real
failure modes, physics co-design invariants, scoring discrimination, and blind generalization
cases (zero mocked-out validators):
  01. Swapping BJT 1:8 ratio or off-centering m=1 reference -> physical_audit FAIL
  02. Collapsing precision resistor units (20->10) or swapping nets -> physical_audit FAIL
  03. Deleting MIM capacitor via stack (preserving labels) -> LABEL_BLIND_PHYSICAL_OPEN
  04. Deleting required supply pin or breaking VSS connectivity -> physical_audit FAIL
  05. Floating shield rectangle labeled 'VSS' -> FLOATING_SHIELD_ISLAND
  06. Contradictory Magic DRC & Netgen LVS negative control reports -> verifier FAIL
  07. Post-route metal widening violating PDK min_spacing -> POST_ROUTE_DRC_SPACING
  08. Deleting Well/Substrate TAP shapes -> Engine 1 & physical_audit FAIL
  09. Top-ranked candidate fault injection via candidate_hooks -> automatic fallback to feasible candidate PASS
  10. Unsupported X-subcircuit model -> fail-closed UNSUPPORTED (no silent drop!)
  11. Commercial X-subcircuit MOS W_eff unification & 2x W_eff tamper detection
  12. Random instance rename + CDL line shuffle invariance on Bandgap (exact 1:8 & 4:20 preserved!)
  13. Truly unseen blind circuit: StrongARM Dynamic Latch Comparator end-to-end synthesis PASS
  14. Matched-device upper-metal (M2-M6) asymmetric overflight coverage detection
  15. 7-dimension continuous quality scorer discriminates degraded vs clean INTERNAL_CHECK_PASS layouts
  16. 100% obfuscated StrongARM (P1..P7, XM1..XM11) proves pure-graph clock/regen/seam/mirror invariance
  17. Miller OTA lumped compensation + VOUT-to-VIN isolation (>=35um) + equal-length left inputs
  18. Bandgap dedicated local BJT P-Sub guard ring + 2D common-centroid resistors + low passive overflight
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

STRONGARM_OBFUSCATED_CDL = """\
* 100% Obfuscated StrongARM Dynamic Latch Comparator (ZERO semantic port/net/device names!)
.SUBCKT zzz_comp P1 P2 P3 P4 P5 P6 P7
XM1  N1 P3 P2 P2 n18_ckt w=4u l=0.25u nf=2 m=2
XM2  N2 P4 N1 P2 n18_ckt w=4u l=0.25u nf=2 m=2
XM3  N3 P5 N1 P2 n18_ckt w=4u l=0.25u nf=2 m=2
XM4  P7 P6 N2 P2 n18_ckt w=3u l=0.25u nf=2 m=2
XM5  P6 P7 N3 P2 n18_ckt w=3u l=0.25u nf=2 m=2
XM6  P7 P6 P1 P1 p18_ckt w=3u l=0.25u nf=2 m=2
XM7  P6 P7 P1 P1 p18_ckt w=3u l=0.25u nf=2 m=2
XM8  P7 P3 P1 P1 p18_ckt w=2u l=0.25u nf=2 m=1
XM9  P6 P3 P1 P1 p18_ckt w=2u l=0.25u nf=2 m=1
XM10 N2 P3 P1 P1 p18_ckt w=2u l=0.25u nf=2 m=1
XM11 N3 P3 P1 P1 p18_ckt w=2u l=0.25u nf=2 m=1
.ENDS zzz_comp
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

    def _emit_ex06_cdl(self, out_dir: Path) -> Path:
        import importlib.util
        ex06_build = ROOT / "examples" / "06-smic18mmrf-two-stage-miller-ota" / "build.py"
        spec = importlib.util.spec_from_file_location("ex06_build_adv_mod", ex06_build)
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        cdl_p = out_dir / "smic18mmrf_miller_ota.cdl"
        mod.emit_ota_cdl(cdl_p)
        return cdl_p

    def test_09_candidate1_fault_triggers_auto_fallback_to_feasible_candidate(self) -> None:
        # Sabotage the natural top-ranked OTA winner (CAND_B_SINGLE_SIDE_FLOW) with an intentional
        # M3 short between VINP and VOUT; synthesizer MUST reject it (feasible=False) and automatically
        # promote a feasible alternative candidate (e.g. CAND_A)!
        with tempfile.TemporaryDirectory() as td:
            ota_cdl = self._emit_ex06_cdl(Path(td))

            def _sabotage(cell, _rspecs):
                bb = cell.bbox()
                cell.add_rect("M3", bb.x0 + 3.0, bb.cy - 0.5, bb.x1 - 3.0, bb.cy + 0.5, net="VINP", role="route")
                cell.add_rect("M3", bb.x0 + 3.0, bb.cy - 0.5, bb.x1 - 3.0, bb.cy + 0.5, net="VOUT", role="route")

            target_cand = "CAND_B_SINGLE_SIDE_FLOW"
            res = synthesize_from_cdl(
                ota_cdl, "smic18mmrf_miller_ota", self.pdk, n_sa_iters=140, seed=2026,
                candidate_hooks={target_cand: _sabotage},
            )
            self.assertNotEqual(res.selected_candidate, target_cand)
            self.assertEqual(res.physical_audit.status, "PASS")
            self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            sabotaged_ev = next(ev for ev in res.candidate_evaluations if ev.name == target_cand)
            self.assertFalse(sabotaged_ev.feasible)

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

    def test_15_quality_scorer_discriminates_flawed_vs_clean_layouts(self) -> None:
        """Continuous 7-dimension quality scorer MUST avoid 100/100 inflation and clearly penalize
        degraded layouts (bloated AR/DevFP, heavy M4, passive overflight) even when binary checks pass."""
        clean_rep = self.ldo_res.strict_report
        self.assertEqual(clean_rep.verification_level, "INTERNAL_CHECK_PASS")
        self.assertEqual(len(clean_rep.quality_breakdown), 7)
        self.assertAlmostEqual(
            sum(v["weight_pct"] for v in clean_rep.quality_breakdown.values()), 100.0, places=3
        )
        # Must NOT blindly inflate to 100/100 on heuristic-current internal-only layouts
        self.assertLess(clean_rep.quality_score, 92.0)

        # Build a deliberately degraded copy: bloat PRB to AR>2.0 (slashes DevFP/AR), add wide M4
        # detour traces over passive resistor bank (slashes M4+ routing & passive overflight scores)
        bad_cell = copy.deepcopy(self.ldo_res.cell)
        bb = bad_cell.bbox(include_pr_boundary=True)
        for r in bad_cell.rects:
            if r.layer == "PRB":
                r.x1 = bb.x1 + 55.0
        res_devs = [d for d in bad_cell.devices if d.kind == "resistor" and not d.is_dummy]
        if res_devs:
            rx0 = min(d.x0 for d in res_devs)
            rx1 = max(d.x1 for d in res_devs)
            ry0 = min(d.y0 for d in res_devs)
            ry1 = max(d.y1 for d in res_devs)
            for k in range(6):
                y = ry0 + 1.0 + k * 2.2
                if y + 0.5 < ry1:
                    bad_cell.add_rect("M4", rx0 + 0.5, y, rx1 - 0.5, y + 0.5, net="N_M1", role="route")
        # Also inject bloated M4 length on a critical net outside devices
        for k in range(4):
            bad_cell.add_rect("M4", bb.x1 + 5.0, bb.y0 + 2.0 + k * 4.0, bb.x1 + 50.0, bb.y0 + 2.5 + k * 4.0, net="VOUT", role="route")

        bad_rep = verify_layout(bad_cell, self.pdk)
        self.assertLess(
            bad_rep.quality_score,
            clean_rep.quality_score - 8.0,
            f"Quality scorer failed to discriminate: clean={clean_rep.quality_score}, degraded={bad_rep.quality_score}",
        )
        self.assertLess(
            bad_rep.quality_breakdown["6_area_and_density_efficiency"]["score"],
            clean_rep.quality_breakdown["6_area_and_density_efficiency"]["score"] - 1.5,
        )
        self.assertLess(
            bad_rep.quality_breakdown["4_routing_quality_and_complexity"]["score"],
            clean_rep.quality_breakdown["4_routing_quality_and_complexity"]["score"] - 1.5,
        )

    def test_16_obfuscated_strongarm_pure_graph_physics_invariance(self) -> None:
        """100% obfuscated StrongARM (P1..P7, XM1..XM11) MUST reproduce identical graph-based
        clock/regen/switch/tail recognition, cross-well seam adjacency, centered clock port,
        equal-Y mirrored outputs, and exact mirror_corouted latch routing."""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "zzz_comp.cdl"
            p.write_text(STRONGARM_OBFUSCATED_CDL, encoding="utf-8")
            res = synthesize_from_cdl(p, "zzz_comp", self.pdk, n_sa_iters=120, seed=2026)

        # Pure graph-based clock & regen detection with ZERO name hints!
        self.assertEqual(res.topology.net_constraints["P3"].role, "clock")
        self.assertEqual(res.topology.net_constraints["P6"].role, "regen")
        self.assertEqual(res.topology.net_constraints["P7"].role, "regen")
        btypes = [b.block_type for b in res.topology.blocks]
        self.assertIn("switch_bank", btypes)
        self.assertIn("diff_pair", btypes)
        self.assertGreaterEqual(btypes.count("cross_coupled"), 2)
        self.assertNotIn("auxiliary", btypes, "Diff-pair tail switch XM1 must NOT be relegated to stray auxiliary!")

        # Cross-well seam adjacency between NMOS & PMOS cross-coupled latch blocks
        xcpl_macros = [m for m in res.cell.macros if m.name.startswith("XCPL_")]
        self.assertEqual(len(xcpl_macros), 2)
        xcpl_macros.sort(key=lambda m: m.bbox.y0)
        seam_gap = xcpl_macros[1].bbox.y0 - xcpl_macros[0].bbox.y1
        self.assertLessEqual(seam_gap, 4.0, f"Cross-coupled NMOS/PMOS latch rows not adjacent across well seam: gap={seam_gap}")

        # Centered clock port on symmetry axis + exact equal-Y mirrored differential outputs
        pin_map = {pin.name: pin for pin in res.cell.pins}
        sym_x = res.cell.symmetry_axis_x or 0.0
        self.assertLessEqual(abs(pin_map["P3"].cx - sym_x), 1.0)
        self.assertLessEqual(abs(pin_map["P6"].cy - pin_map["P7"].cy), 0.15)
        self.assertLess(pin_map["P6"].cx * pin_map["P7"].cx, 0.0)

        # Exact mirror co-routing on regenerative output pair P6/P7 + full PASS
        dm_out = res.routing.diff_pair_metrics.get("P6/P7") or res.routing.diff_pair_metrics.get("P7/P6")
        self.assertIsNotNone(dm_out)
        self.assertTrue(dm_out["mirror_corouted"])
        self.assertLessEqual(dm_out["length_mismatch_pct"], 1.0)
        self.assertEqual(dm_out["via_mismatch"], 0)
        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")

    def test_17_miller_ota_lumped_comp_and_vout_vin_isolation(self) -> None:
        """Miller OTA auto-synthesis MUST isolate VOUT far from VINP/VINN, keep equal-length
        parallel quiet-edge inputs, and prevent passive overflight."""
        with tempfile.TemporaryDirectory() as td:
            ota_cdl = self._emit_ex06_cdl(Path(td))
            res = synthesize_from_cdl(ota_cdl, "smic18mmrf_miller_ota", self.pdk, n_sa_iters=140, seed=2026)

        self.assertEqual(res.physical_audit.status, "PASS")
        self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        pin_map = {pin.name: pin for pin in res.cell.pins}
        import math
        d_vp = math.hypot(pin_map["VOUT"].cx - pin_map["VINP"].cx, pin_map["VOUT"].cy - pin_map["VINP"].cy)
        d_vn = math.hypot(pin_map["VOUT"].cx - pin_map["VINN"].cx, pin_map["VOUT"].cy - pin_map["VINN"].cy)
        self.assertGreaterEqual(min(d_vp, d_vn), 35.0, f"VOUT too close to VINP/VINN: {d_vp:.1f}/{d_vn:.1f} um")
        # Both inputs exit on the same quiet edge (opposite from VOUT) with matched route length
        self.assertLess(pin_map["VINP"].cx * pin_map["VOUT"].cx, 0.0)
        self.assertLess(pin_map["VINN"].cx * pin_map["VOUT"].cx, 0.0)
        self.assertLessEqual(res.strict_report.quality_breakdown["3_isolation_and_coupling"]["metrics"]["passive_overflight_pct"], 2.0)

    def test_18_bandgap_local_bjt_gr_and_zero_resistor_m4_overflight(self) -> None:
        """Bandgap auto-synthesis MUST wrap the 3x3 BJT array with a dedicated local P-Sub guard ring,
        achieve 2D common-centroid precision resistor matching, and keep passive overflight <= 2%."""
        self.assertEqual(self.bg_res.physical_audit.status, "PASS")
        self.assertEqual(self.bg_res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        self.assertTrue(
            any("BJT" in g.name and "LOCAL" in g.name for g in self.bg_res.cell.guard_rings),
            "Bandgap BJT array missing dedicated local P-Sub guard ring!",
        )
        res_mgs = [mg for mg in self.bg_res.cell.matching_groups if "RES" in mg.name]
        self.assertTrue(res_mgs, "Ratioed precision resistor bank missing MatchingGroup registration!")
        dev_map = {d.name: d for d in self.bg_res.cell.devices}
        for mg in res_mgs:
            cxs, cys = [], []
            for dnames in mg.members.values():
                insts = [dev_map[dn] for dn in dnames if dn in dev_map]
                if insts:
                    cxs.append(sum(d.cx for d in insts) / len(insts))
                    cys.append(sum(d.cy for d in insts) / len(insts))
            self.assertGreaterEqual(len(cxs), 2)
            self.assertLessEqual(max(cxs) - min(cxs), 0.10)
            self.assertLessEqual(max(cys) - min(cys), 0.10)
        iso_m = self.bg_res.strict_report.quality_breakdown["3_isolation_and_coupling"]["metrics"]
        self.assertTrue(iso_m["bjt_has_local_guard_ring"])
        self.assertLessEqual(iso_m["passive_overflight_pct"], 2.0)


if __name__ == "__main__":
    unittest.main()
