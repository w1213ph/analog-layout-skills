"""Unit & adversarial red-team tests for Engine 1 (geometry_extractor) and Cross-Instance S/D Sharing."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.engines.geometry_extractor import extract_and_audit_geometry
from als.ir import BBox, LayoutCell, MatchingGroup
from als.pdk import load_pdk
from als.primitives import (
    add_mos_unit,
    add_via_stack,
    add_well_tap_strip,
    place_abutted_mos_strip,
    place_guard_ring,
)
from als.router import add_wire_h
from als.verifier import verify_layout
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill


class TestEngine1GeometryAndAbutment(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.smic_pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        cls.sky_pdk = load_pdk(ROOT / "profiles" / "sky130A_public.json")

    def test_e1_01_abutted_mos_strip_shared_sd_mirror_and_skill_emission(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(
            name="abut_abba_mirror",
            pdk_name=pdk.name,
            expected_ports=["IREF", "IOUT", "VG", "AVSS"],
        )
        dum = {"S": "AVSS", "D": "AVSS", "G": "AVSS", "B": "AVSS"}
        ma = {"S": "AVSS", "D": "IREF", "G": "VG", "B": "AVSS"}
        mb = {"S": "AVSS", "D": "IOUT", "G": "VG", "B": "AVSS"}
        res = place_abutted_mos_strip(
            c, pdk, "MIR_ABBA", "nmos",
            specs=[
                {"name": "D_L", "is_dummy": True, "nets": dum},
                {"name": "A0", "member": "A", "nets": ma},
                {"name": "B0", "member": "B", "nets": mb},
                {"name": "B1", "member": "B", "nets": mb},
                {"name": "A1", "member": "A", "nets": ma},
                {"name": "D_R", "is_dummy": True, "nets": dum},
            ],
            center_x=0.0, y0=3.0, fw_um=3.0, l_um=0.6, nf_per_unit=2,
        )
        self.assertEqual(res["diff_islands"], 1)
        self.assertEqual(res["shared_contacted_junctions"], 5)
        self.assertEqual(res["instances"][0].params["left_abut"], 0)
        self.assertEqual(res["instances"][0].params["right_abut"], 3)
        self.assertEqual(res["instances"][1].params["left_abut"], 3)
        self.assertEqual(res["instances"][1].params["right_abut"], 3)
        self.assertEqual(res["instances"][-1].params["right_abut"], 0)

        # Tie substrate guard ring + verify Engine 1 & native PCell SKILL abutment parameters
        place_guard_ring(c, pdk, "PSUB_GR", res["bbox"], net="AVSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        c.matching_groups.append(
            MatchingGroup(name="MIR_ABBA", pattern="ABBA_ABUTTED", members={"A": ["A0", "A1"], "B": ["B0", "B1"]}, dummies=["D_L", "D_R"])
        )
        # Note: A0/A1 are outer, B0/B1 are inner, all inside 1 continuous island with flanking dummies -> 0 STI break on BOTH A and B!
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "PASS", geom.violations)
        self.assertEqual(geom.metrics["diff_islands"], 1)
        self.assertEqual(geom.metrics["extracted_fingers"], 12)
        self.assertEqual(geom.metrics["shared_sd_junctions"], 5)
        self.assertEqual(geom.metrics["bulk_tap_errs"], 0)
        self.assertEqual(geom.metrics["diff_break_errs"], 0)

        with tempfile.TemporaryDirectory() as tmp:
            il_p = emit_virtuoso_skill(c, pdk, Path(tmp) / "abut.il", mode="pcell")
            txt = il_p.read_text(encoding="utf-8")
            check_skill_paren_balance(txt)
            self.assertIn('list("leftAbut" "int" 3)', txt)
            self.assertIn('list("rightAbut" "int" 3)', txt)

    def test_e1_02_common_source_diff_pair_symmetric_sti_break_and_lod(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="cc_dp_abut", pdk_name=pdk.name)
        dum = {"S": "AVDD", "D": "AVDD", "G": "AVDD", "B": "AVDD"}
        m1 = {"S": "VTAIL", "D": "DN", "G": "VINN", "B": "AVDD"}
        m2 = {"S": "VTAIL", "D": "DP", "G": "VINP", "B": "AVDD"}
        r0 = place_abutted_mos_strip(
            c, pdk, "DP_R0", "pmos",
            specs=[
                {"name": "D0L", "is_dummy": True, "nets": dum},
                {"name": "M1_0", "member": "M1", "nets": m1},
                {"name": "M2_0", "member": "M2", "nets": m2},
                {"name": "M2_1", "member": "M2", "nets": m2},
                {"name": "M1_1", "member": "M1", "nets": m1},
                {"name": "D0R", "is_dummy": True, "nets": dum},
            ],
            center_x=0.0, y0=2.0, fw_um=4.0, l_um=0.6, nf_per_unit=2,
        )
        r1 = place_abutted_mos_strip(
            c, pdk, "DP_R1", "pmos",
            specs=[
                {"name": "D1L", "is_dummy": True, "nets": dum},
                {"name": "M2_2", "member": "M2", "nets": m2},
                {"name": "M1_2", "member": "M1", "nets": m1},
                {"name": "M1_3", "member": "M1", "nets": m1},
                {"name": "M2_3", "member": "M2", "nets": m2},
                {"name": "D1R", "is_dummy": True, "nets": dum},
            ],
            center_x=0.0, y0=10.0, fw_um=4.0, l_um=0.6, nf_per_unit=2,
        )
        # Active 4 units abut on VTAIL (3 junctions/row), symmetric STI break to AVDD dummies (3 islands/row!)
        self.assertEqual(r0["diff_islands"], 3)
        self.assertEqual(r0["shared_contacted_junctions"], 3)
        self.assertEqual(r1["diff_islands"], 3)

        nw_x0 = pdk.snap(min(r0["bbox"].x0, r1["bbox"].x0) - 0.80)
        nw_x1 = pdk.snap(max(r0["bbox"].x1, r1["bbox"].x1) + 0.80)
        nw_y0 = pdk.snap(r0["bbox"].y0 - 0.60)
        nw_y1 = pdk.snap(r1["bbox"].y1 + 1.80)
        c.add_rect("NW", nw_x0, nw_y0, nw_x1, nw_y1, net="AVDD", role="well")
        add_well_tap_strip(c, pdk, nw_x0 + 0.40, r1["bbox"].y1 + 0.60, nw_x1 - 0.40, r1["bbox"].y1 + 1.30, net="AVDD", kind="NW")
        c.matching_groups.append(
            MatchingGroup(
                name="M1_M2_QUAD",
                pattern="2D_COMMON_CENTROID_ABUTTED",
                members={"M1": ["M1_0", "M1_1", "M1_2", "M1_3"], "M2": ["M2_0", "M2_1", "M2_2", "M2_3"]},
                dummies=["D0L", "D0R", "D1L", "D1R"],
            )
        )
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "PASS", geom.violations)
        self.assertEqual(geom.metrics["shared_sd_junctions"], 6)
        self.assertEqual(geom.metrics["diff_break_errs"], 0)
        self.assertEqual(geom.metrics["bulk_tap_errs"], 0)

    def test_e1_03_uncontacted_cascode_internal_node_sharing(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="cascode_shared", pdk_name=pdk.name, expected_ports=["VSS", "VOUT", "VG1", "VG2"])
        # M_BOT (nf=1): S=VSS (left), D=V_CAS (right)  |  M_TOP (nf=1): S=V_CAS (left), D=VOUT (right)
        res = place_abutted_mos_strip(
            c, pdk, "CASC_PAIR", "nmos",
            specs=[
                {"name": "M_BOT", "nets": {"S": "VSS", "D": "V_CAS", "G": "VG1", "B": "VSS"}},
                {"name": "M_TOP", "nets": {"S": "V_CAS", "D": "VOUT", "G": "VG2", "B": "VSS"}},
            ],
            center_x=0.0, y0=3.0, fw_um=4.0, l_um=0.5, nf_per_unit=1,
            allow_uncontacted_cascode=True,
        )
        self.assertEqual(res["diff_islands"], 1)
        self.assertEqual(res["shared_cascode_junctions"], 1)
        self.assertEqual(res["instances"][0].params["right_abut"], 2)
        self.assertEqual(res["instances"][1].params["left_abut"], 2)
        place_guard_ring(c, pdk, "PSUB_GR", res["bbox"], net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)

        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "PASS", geom.violations)
        self.assertEqual(geom.metrics["uncontacted_cascode_junctions"], 1)
        self.assertEqual(geom.metrics["unconnected_sd_fingers"], 0)

    def test_e1_04_catches_unconnected_mos_gate_finger(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="bad_finger", pdk_name=pdk.name)
        m = add_mos_unit(c, pdk, "M0", "nmos", 2.0, 2.0, 3.0, 0.5, 4, {"S": "VSS", "D": "OUT", "G": "VG", "B": "VSS"})
        place_guard_ring(c, pdk, "GR", m.bbox, net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        # Disconnect the rightmost gate finger stem from the top POLY gate strap (true open gate finger!)
        diff_r = [r for r in c.rects if r.layer == "DIFF"][0]
        finger_rects = sorted(
            [r for r in c.rects if r.layer == "POLY" and r.height > 2.0],
            key=lambda r: r.x0,
        )
        self.assertEqual(len(finger_rects), 4)
        finger_rects[-1].y1 = pdk.snap(diff_r.y1 + 0.15)  # stops short of gate strap!
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("UNCONNECTED_MOS_FINGER", {v.code for v in geom.violations})

    def test_e1_05_catches_unintended_parasitic_fet(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="parasitic_fet", pdk_name=pdk.name)
        m = add_mos_unit(c, pdk, "M0", "nmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "VSS", "D": "OUT", "G": "VG", "B": "VSS"})
        place_guard_ring(c, pdk, "GR", m.bbox, net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        # Draw an extra stray POLY strip crossing the right DIFF edge -> unintended 3rd transistor channel!
        diff_r = [r for r in c.rects if r.layer == "DIFF"][0]
        c.add_rect("POLY", diff_r.x1 - 0.30, diff_r.y0 - 0.30, diff_r.x1 - 0.12, diff_r.y1 + 0.30, net="STRAY", role="route")
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("UNINTENDED_PARASITIC_FET", {v.code for v in geom.violations})

    def test_e1_06_catches_illegal_cross_instance_sd_sharing_net_conflict(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="illegal_sd", pdk_name=pdk.name)
        m0 = add_mos_unit(c, pdk, "M0", "nmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "NET_A", "D": "D0", "G": "VG", "B": "VSS"})
        m1 = add_mos_unit(c, pdk, "M1", "nmos", m0.x1 + 0.50, 2.0, 3.0, 0.5, 2, {"S": "NET_B", "D": "D1", "G": "VG", "B": "VSS"})
        # Illegally bridge the two separate DIFF rects together across NET_A and NET_B!
        d_rects = [r for r in c.rects if r.layer == "DIFF"]
        c.add_rect("DIFF", d_rects[0].x1 - 0.05, d_rects[0].y0, d_rects[1].x0 + 0.05, d_rects[0].y1, net="NET_A", role="device")
        place_guard_ring(c, pdk, "GR", BBox(m0.x0, m0.y0, m1.x1, m1.y1), net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("ILLEGAL_SD_SHARING_NET_CONFLICT", {v.code for v in geom.violations})

    def test_e1_07_catches_unconnected_sd_diffusion_finger(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="missing_sd_ct", pdk_name=pdk.name)
        m = add_mos_unit(c, pdk, "M0", "nmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "VSS", "D": "OUT", "G": "VG", "B": "VSS"})
        place_guard_ring(c, pdk, "GR", m.bbox, net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        # Delete the LICON contacts on the Drain ('OUT') finger!
        c.vias = [v for v in c.vias if not (v.via_type == "LICON" and v.net == "OUT")]
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("UNCONNECTED_SD_DIFFUSION_FINGER", {v.code for v in geom.violations})

    def test_e1_08_catches_diffusion_break_asymmetry(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="bad_diff_break", pdk_name=pdk.name)
        # A0 & A1 are outer STI-break edges; B0 & B1 are inner shared edges with NO dummies -> asymmetric STI exposure!
        res = place_abutted_mos_strip(
            c, pdk, "NO_DUM_ABBA", "nmos",
            specs=[
                {"name": "A0", "member": "A", "nets": {"S": "VSS", "D": "DA", "G": "VG", "B": "VSS"}},
                {"name": "B0", "member": "B", "nets": {"S": "VSS", "D": "DB", "G": "VG", "B": "VSS"}},
                {"name": "B1", "member": "B", "nets": {"S": "VSS", "D": "DB", "G": "VG", "B": "VSS"}},
                {"name": "A1", "member": "A", "nets": {"S": "VSS", "D": "DA", "G": "VG", "B": "VSS"}},
            ],
            center_x=0.0, y0=3.0, fw_um=3.0, l_um=0.6, nf_per_unit=2,
        )
        place_guard_ring(c, pdk, "GR", res["bbox"], net="VSS", kind="PSUB", ring_width_um=0.84, clearance_um=0.80)
        c.matching_groups.append(
            MatchingGroup(name="NO_DUM_ABBA", pattern="ABBA", members={"A": ["A0", "A1"], "B": ["B0", "B1"]})
        )
        geom = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        self.assertEqual(geom.status, "FAIL")
        self.assertIn("DIFFUSION_BREAK_MISMATCH", {v.code for v in geom.violations})

    def test_e1_09_catches_floating_nwell_wrong_bulk_tie_and_nmos_in_nwell(self) -> None:
        pdk = self.smic_pdk
        # (a) PMOS in N-well with NO N+ well tap -> FLOATING_NWELL_OR_WRONG_BULK_TIE
        c1 = LayoutCell(name="float_nw", pdk_name=pdk.name)
        m1 = add_mos_unit(c1, pdk, "P0", "pmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "AVDD", "D": "OUT", "G": "VG", "B": "AVDD"}, add_nwell=True)
        g1 = extract_and_audit_geometry(c1, pdk, strict_bulk_tap=True)
        self.assertIn("FLOATING_NWELL_OR_WRONG_BULK_TIE", {v.code for v in g1.violations})

        # (b) PMOS in N-well with N+ tap mistakenly tied to AVSS instead of AVDD -> FLOATING_NWELL_OR_WRONG_BULK_TIE
        c2 = LayoutCell(name="wrong_nw_net", pdk_name=pdk.name)
        m2 = add_mos_unit(c2, pdk, "P0", "pmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "AVDD", "D": "OUT", "G": "VG", "B": "AVDD"}, add_nwell=False)
        c2.add_rect("NW", m2.x0 - 0.8, m2.y0 - 0.8, m2.x1 + 2.5, m2.y1 + 0.8, net="AVDD", role="well")
        add_well_tap_strip(c2, pdk, m2.x1 + 0.8, m2.y0, m2.x1 + 1.6, m2.y1, net="AVSS", kind="NW")
        g2 = extract_and_audit_geometry(c2, pdk, strict_bulk_tap=True)
        self.assertIn("FLOATING_NWELL_OR_WRONG_BULK_TIE", {v.code for v in g2.violations})

        # (c) NMOS accidentally placed inside NW -> NMOS_INSIDE_NWELL
        c3 = LayoutCell(name="nmos_in_nw", pdk_name=pdk.name)
        m3 = add_mos_unit(c3, pdk, "N0", "nmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "AVSS", "D": "OUT", "G": "VG", "B": "AVSS"})
        c3.add_rect("NW", m3.x0 - 0.5, m3.y0 - 0.5, m3.x1 + 0.5, m3.y1 + 0.5, net="AVDD", role="well")
        g3 = extract_and_audit_geometry(c3, pdk, strict_bulk_tap=True)
        self.assertIn("NMOS_INSIDE_NWELL", {v.code for v in g3.violations})

    def test_e1_10_catches_well_and_substrate_tap_distance_exceeded(self) -> None:
        pdk = self.smic_pdk
        c = LayoutCell(name="far_tap", pdk_name=pdk.name)
        m_p = add_mos_unit(c, pdk, "P0", "pmos", 2.0, 2.0, 3.0, 0.5, 2, {"S": "AVDD", "D": "OUTP", "G": "VG", "B": "AVDD"}, add_nwell=False)
        c.add_rect("NW", 1.0, 1.0, 52.0, 10.0, net="AVDD", role="well")
        add_well_tap_strip(c, pdk, 48.0, 2.0, 50.0, 8.0, net="AVDD", kind="NW")
        m_n = add_mos_unit(c, pdk, "N0", "nmos", 2.0, 20.0, 3.0, 0.5, 2, {"S": "AVSS", "D": "OUTN", "G": "VG", "B": "AVSS"})
        add_well_tap_strip(c, pdk, 48.0, 20.0, 50.0, 26.0, net="AVSS", kind="PSUB")

        g = extract_and_audit_geometry(c, pdk, strict_bulk_tap=True)
        codes = {v.code for v in g.violations}
        self.assertIn("WELL_TAP_DISTANCE_EXCEEDED", codes)
        self.assertIn("SUBSTRATE_TAP_DISTANCE_EXCEEDED", codes)
        self.assertGreater(g.metrics["worst_tap_dist_um"], 35.0)

        # Verify verify_layout() integrates Engine 1 violations into Gate 2/Gate 4
        rep = verify_layout(c, pdk)
        self.assertEqual(rep.gates["gate4_beyond_drc"].status, "FAIL")

    def test_e1_11_versioned_layout_vs_golden_source_lvs_strict_matching(self) -> None:
        from als.virtuoso_runner import parse_calibre_lvs_report

        lvs_txt = (
            "OVERALL COMPARISON RESULTS\n"
            "  #   #   CORRECT\n"
            "CELL  SUMMARY\n"
            "  CORRECT        my_ota_rev4    my_ota\n"
            "  Ports:         6              6\n"
            "  Nets:          10             10\n"
            "  Total Inst:    84             83\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            rp = Path(tmp) / "lvs.rep"
            rp.write_text(lvs_txt, encoding="utf-8")
            ok = parse_calibre_lvs_report(rp, top_cell="my_ota_rev4", source_top_cell="my_ota")
            self.assertTrue(ok["clean"])
            self.assertEqual(ok["status"], "PASS")
            self.assertEqual(ok["source_top_cell"], "my_ota")

            # Must REJECT if caller expects a different source schematic top cell!
            bad_src = parse_calibre_lvs_report(rp, top_cell="my_ota_rev4", source_top_cell="wrong_ota")
            self.assertFalse(bad_src["clean"])
            self.assertEqual(bad_src["status"], "FAIL")

            # Must REJECT if layout cell name itself does not match!
            bad_lay = parse_calibre_lvs_report(rp, top_cell="my_ota_rev3", source_top_cell="my_ota")
            self.assertFalse(bad_lay["clean"])
            self.assertEqual(bad_lay["status"], "FAIL")


if __name__ == "__main__":
    unittest.main()
