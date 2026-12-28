"""Unit & fault-injection tests for 2nd-order matching, tap-span, overflight, PEX cap diff, CDL plan gate, GDS diff/array, and Virtuoso/Calibre runner."""

from __future__ import annotations

import copy
import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_diff import audit_gds_hierarchy, diff_gds_files
from als.gds_writer import _float_to_gds_real8, _pack_record, write_gds
from als.ir import CriticalNetBudget, DeviceInstance, LayoutCell, MatchingGroup, ViaArray
from als.pdk import load_pdk
from als.pex_diff import audit_pex_capacitance
from als.plan_checker import init_plan_draft, parse_cdl_subckt, verify_plan_against_cdl
from als.verifier import verify_layout
from als.virtuoso_runner import (
    build_external_signoff_ledger,
    emit_layered_capture_skill,
    emit_pdk_probe_skill,
    parse_calibre_drc_summary,
    parse_calibre_lvs_report,
    parse_calibre_xrc_logs,
)

sys.path.insert(0, str(ROOT / "examples" / "01-sky130-current-mirror"))
from build import build_current_mirror  # type: ignore  # noqa: E402


class TestAdvancedAudits(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.pdk = load_pdk(cls.pdk_path)
        cls.clean_cm = build_current_mirror(cls.pdk_path)

    def _fresh_cm(self) -> LayoutCell:
        return copy.deepcopy(self.clean_cm)

    def test_01_gate4_second_order_moments_catch_1d_abba_and_pass_2d_abba(self) -> None:
        # 2D ABBA baseline has identical 1st-order centroid AND identical 2nd-order RMS spread (ratio=1.00)!
        cell_ok = self._fresh_cm()
        cell_ok.matching_groups[0].max_rms_ratio = 1.05
        rep_ok = verify_layout(cell_ok, self.pdk)
        self.assertNotIn("SECOND_ORDER_MOMENT_MISMATCH", {v.code for v in rep_ok.gates["gate4_beyond_drc"].violations})

        # Construct a 1D ABBA array where centroids match (cx_A == cx_B == 4.5) yet A is at outer ends (0, 9) and B inside (3, 6)!
        c1d = LayoutCell(name="abba_1d_quad_fail", pdk_name=self.pdk.name)
        for name, x0, mem in (("A1", 0.0, "A"), ("B1", 3.0, "B"), ("B2", 6.0, "B"), ("A2", 9.0, "A")):
            c1d.devices.append(DeviceInstance(name=name, kind="nmos", x0=x0, y0=0.0, x1=x0 + 1.0, y1=2.0, member=mem, params={"fw_um": 1.0, "l_um": 0.5, "nf": 1}))
        c1d.devices.append(DeviceInstance(name="D_L", kind="nmos", x0=-3.0, y0=0.0, x1=-2.0, y1=2.0, is_dummy=True))
        c1d.devices.append(DeviceInstance(name="D_R", kind="nmos", x0=12.0, y0=0.0, x1=13.0, y1=2.0, is_dummy=True))
        c1d.matching_groups.append(
            MatchingGroup(name="G1D", pattern="1D_ABBA", members={"A": ["A1", "A2"], "B": ["B1", "B2"]}, dummies=["D_L", "D_R"], max_rms_ratio=1.5)
        )
        rep_fail = verify_layout(c1d, self.pdk)
        g4_codes = {v.code for v in rep_fail.gates["gate4_beyond_drc"].violations}
        self.assertNotIn("CENTROID_MISMATCH", g4_codes)  # 1st-order centroid is 0.000!
        self.assertIn("SECOND_ORDER_MOMENT_MISMATCH", g4_codes)  # 2nd-order RMS ratio=3.0 > 1.5 MUST FAIL!

    def test_02_gate4_collector_via_tap_span_catches_bunched_vias(self) -> None:
        cell = self._fresh_cm()
        # Add a 20 um M3 power stripe with vias bunched ONLY at the left end (x=1.0 -> worst span = 19 um > 4 um!)
        cell.add_rect("M3", 0.0, 20.0, 20.0, 22.0, net="VPWR_COL", role="power")
        cell.vias.append(ViaArray(via_type="V2", cx=1.0, cy=21.0, rows=2, cols=2, net="VPWR_COL", role="power"))
        cell.net_budgets.append(CriticalNetBudget(net="VPWR_COL", role="POWER", i_rms_mA=1.0, max_via_tap_span_um=4.0))
        rep1 = verify_layout(cell, self.pdk)
        self.assertIn("VIA_TAP_SPAN_EXCESS", {v.code for v in rep1.gates["gate4_beyond_drc"].violations})

        # Distribute via clusters evenly along stripe (x=3, 10, 17 -> worst span = 3.5 um <= 4.0 um -> PASS!)
        cell.vias = [v for v in cell.vias if v.net != "VPWR_COL"]
        for vx in (3.0, 10.0, 17.0):
            cell.vias.append(ViaArray(via_type="V2", cx=vx, cy=21.0, rows=2, cols=2, net="VPWR_COL", role="power"))
        rep2 = verify_layout(cell, self.pdk)
        self.assertNotIn("VIA_TAP_SPAN_EXCESS", {v.code for v in rep2.gates["gate4_beyond_drc"].violations})

    def test_03_gate5_catches_unauthorized_upper_layer_and_device_overflight(self) -> None:
        cell = self._fresh_cm()
        # Inject an unauthorized M4 wire on VG (allowed_layers=['M1', 'M2']) AND an unrelated wire flying over active device!
        cell.add_rect("M4", 5.0, 5.0, 12.0, 5.5, net="VG", role="route")
        target_dev = next(d for d in cell.devices if not d.is_dummy)
        cell.add_rect("M2", target_dev.x0 - 0.5, target_dev.cy - 0.2, target_dev.x1 + 0.5, target_dev.cy + 0.2, net="UNRELATED_SIG", role="route")
        cell.net_budgets.append(CriticalNetBudget(net="VG", role="BIAS", allowed_layers=["M1", "M2"]))
        cell.net_budgets.append(CriticalNetBudget(net="UNRELATED_SIG", role="SIGNAL", forbid_device_overflight=True))

        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate5_parasitics"].violations}
        self.assertIn("UNAUTHORIZED_UPPER_LAYER", codes)
        self.assertIn("DEVICE_OVERFLIGHT", codes)

    def test_04_pex_diff_differential_neighbors_cross_pairs_and_sparse_honesty(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            old_csv = td / "base.csv"
            new_csv = td / "cand.csv"
            old_csv.write_text(
                "a,b,C_fF\n"
                "IP,CLK,0.12\n"
                "IN,CLK,0.10\n"
                "IP,OP,0.20\n"
                "IN,ON,0.20\n"
                "IP,ON,0.05\n"
                "IN,OP,0.05\n"
                "IP,IN,1.00\n"
                "OP,ON,1.20\n",
                encoding="utf-8",
            )
            # Candidate shifts CLK imbalance from +0.02 to -0.04 (dD = -0.06 fF), increases IP-OP direct coupling by +0.07,
            # and OMITS IN-OP cross term (must remain incomplete/blank, NOT fabricated as 0!)
            new_csv.write_text(
                "a,b,C_fF\n"
                "IP,CLK,0.08\n"
                "IN,CLK,0.12\n"
                "IP,OP,0.27\n"
                "IN,ON,0.20\n"
                "IP,ON,0.05\n"
                "IP,IN,1.05\n"
                "OP,ON,1.20\n",
                encoding="utf-8",
            )
            out_dir = td / "audit"
            res = audit_pex_capacitance(
                old_csv, new_csv, diff_pairs=[("IP", "IN"), ("OP", "ON")], out_dir=out_dir, max_diff_imbalance_delta_fF=0.05
            )
            self.assertEqual(res["status"], "HOLD")  # |dD(CLK)|=0.06 > 0.05!
            self.assertEqual(res["incomplete_cross_pairs"], 1)  # missing IN-OP edge honestly flagged!
            self.assertTrue((out_dir / "diff_neighbors.csv").is_file())
            self.assertTrue((out_dir / "cross_pairs.csv").is_file())
            dn_txt = (out_dir / "diff_neighbors.csv").read_text(encoding="utf-8")
            self.assertIn("IP,IN,CLK,0.12,0.1,0.08,0.12,0.02,-0.04,-0.06", dn_txt)

            # Also verify SPICE .pex capacitor netlist parsing works seamlessly!
            p1 = td / "old.pex"
            p2 = td / "new.pex"
            p1.write_text("* old\nC1 IP VSS 10f\nC2 IN VSS 10f\n", encoding="utf-8")
            p2.write_text("* new\nC1 IP VSS 10.5f\nC2 IN VSS 10.0f\n", encoding="utf-8")
            res_sp = audit_pex_capacitance(p1, p2, diff_pairs=[("IP", "IN")])
            self.assertEqual(res_sp["status"], "SCREENED")
            self.assertEqual(res_sp["edge_count"], 2)

    def test_05_cdl_plan_gate_catches_cheating_and_passes_valid_plan(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl = td / "ota.cdl"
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
            intent_data = {
                "budgets": {"VOUT": {"max_r_ohm": 25.0, "max_c_total_fF": 20.0}},
                "limits": {"signal_max_layer": 2, "max_rms_ratio": 1.5},
            }
            intent_p.write_text(json.dumps(intent_data), encoding="utf-8")

            draft = init_plan_draft(cdl, "OTA5", intent=intent_data)
            # Fill in finite budgets & concrete rejected_reason -> MUST PASS all P0-P3 gates!
            for net, ninfo in draft["nets"].items():
                if ninfo["class"] in ("sensitive", "bias"):
                    ninfo["max_r_ohm"] = ninfo.get("max_r_ohm") or 30.0
                    ninfo["max_c_total_fF"] = ninfo.get("max_c_total_fF") or 25.0
            draft["floorplans"]["alternatives"][0]["rejected_reason"] = "Higher VIP/VIN routing crossover capacitance (+4.2 fF)"
            plan_p = td / "plan.json"
            plan_p.write_text(json.dumps(draft, indent=2), encoding="utf-8")

            res_ok = verify_plan_against_cdl(plan_p, cdl, "OTA5", intent_path=intent_p)
            self.assertEqual(res_ok["status"], "PASS", res_ok)

            # Now inject cheating: weaken external VOUT C budget + promote signal to M4 without exception + 1D ABBA on diff pair!
            bad = copy.deepcopy(draft)
            bad["nets"]["VOUT"]["max_c_total_fF"] = 999.0
            bad["nets"]["N1"]["allowed_layers"] = ["M1", "M4"]
            diff_mg = next(m for m in bad["match_groups"] if m["name"].startswith("DIFF_"))
            diff_mg["rows"] = ["ABBA"]  # 1D ABBA (2 A, 2 B -> count matches, centroid 0, yet 2nd-order RMS ratio=3.0 > 1.5!)
            bad_p = td / "bad_plan.json"
            bad_p.write_text(json.dumps(bad, indent=2), encoding="utf-8")
            res_bad = verify_plan_against_cdl(bad_p, cdl, "OTA5", intent_path=intent_p)
            self.assertEqual(res_bad["status"], "BLOCKED")
            self.assertTrue(any("weakened external intent" in m for m in res_bad["gates"]["P1_budgets_layers"]))
            self.assertTrue(any("without documented layer_exception" in m for m in res_bad["gates"]["P1_budgets_layers"]))
            self.assertTrue(any("2nd-order RMS ratio" in m for m in res_bad["gates"]["P3_matching_collectors"]))

    def test_06_gds_diff_frozen_layers_windows_and_hierarchical_array_bus_leak(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            c_old = self._fresh_cm()
            c_new = self._fresh_cm()
            # Add a new M3 rect inside [2.0, 2.0, 4.0, 3.0]
            c_new.add_rect("M3", 2.0, 2.0, 4.0, 3.0, net="NEW_PATCH", role="route")
            g_old, g_new = td / "old.gds", td / "new.gds"
            write_gds(c_old, self.pdk, g_old)
            write_gds(c_new, self.pdk, g_new)

            m3_spec = self.pdk.layer("M3")
            m3_key = f"{m3_spec['gds_layer']}/{m3_spec['gds_datatype']}"

            # 1. Freezing M3 MUST FAIL!
            r_freeze = diff_gds_files(g_old, g_new, c_old.name, freeze_layers=[m3_key])
            self.assertEqual(r_freeze["status"], "FAIL")
            self.assertIn(m3_key, r_freeze["frozen_violations"])

            # 2. Allowing exact edit window around [1.5, 1.5, 4.5, 3.5] MUST PASS; narrow window outside MUST FAIL!
            r_win_ok = diff_gds_files(g_old, g_new, c_old.name, allow_windows=[f"{m3_key}@1.5,1.5,4.5,3.5"])
            self.assertEqual(r_win_ok["status"], "PASS", r_win_ok)
            r_win_bad = diff_gds_files(g_old, g_new, c_old.name, allow_windows=[f"{m3_key}@10.0,10.0,15.0,15.0"])
            self.assertEqual(r_win_bad["status"], "FAIL")
            self.assertIn(m3_key, r_win_bad["window_violations"])

            # 3. Synthesize minimal hierarchical GDS (PARENT instantiating 2x2 UNIT + child leaking onto parent M5 bus layer 72/20!)
            def _sstr(s: str) -> bytes:
                b = s.encode("ascii")
                return b + (b"\x00" if len(b) % 2 else b"")

            def _xy_rec(pts: list[tuple[int, int]]) -> bytes:
                flat: list[int] = []
                for x, y in pts:
                    flat.extend([x, y])
                return _pack_record(0x1003, struct.pack(f">{len(flat)}i", *flat))

            def _box_rec(layer: int, dtype: int, x0: int, y0: int, x1: int, y1: int) -> bytes:
                return (
                    _pack_record(0x0800)
                    + _pack_record(0x0D02, struct.pack(">h", layer))
                    + _pack_record(0x0E02, struct.pack(">h", dtype))
                    + _xy_rec([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)])
                    + _pack_record(0x1100)
                )

            def _sref_rec(sname: str, x: int, y: int, mirror_x: bool = False) -> bytes:
                parts = [_pack_record(0x0A00), _pack_record(0x1206, _sstr(sname))]
                if mirror_x:
                    parts.append(_pack_record(0x1A01, struct.pack(">H", 0x8000)))
                parts.extend([_xy_rec([(x, y)]), _pack_record(0x1100)])
                return b"".join(parts)

            hdr = (
                _pack_record(0x0002, struct.pack(">H", 600))
                + _pack_record(0x0102, struct.pack(">12h", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_record(0x0206, _sstr("ARR_TEST"))
                + _pack_record(0x0305, _float_to_gds_real8(1e-3) + _float_to_gds_real8(1e-9))
            )
            unit_str = (
                _pack_record(0x0502, struct.pack(">12h", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_record(0x0606, _sstr("UNIT"))
                + _box_rec(61, 0, 0, 0, 1000, 1000)
                + _box_rec(65, 0, 0, 0, 500, 500)  # LEAKS onto parent-reserved M5 bus layer 65/0!
                + _pack_record(0x0700)
            )
            parent_str = (
                _pack_record(0x0502, struct.pack(">12h", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_record(0x0606, _sstr("TOP_ARR"))
                + _sref_rec("UNIT", 0, 0)
                + _sref_rec("UNIT", 2000, 0)
                + _sref_rec("UNIT", 0, 2000, mirror_x=True)  # Wrong orientation + missing (2000, 2000)!
                + _pack_record(0x0700)
            )
            arr_gds = td / "arr.gds"
            arr_gds.write_bytes(hdr + unit_str + parent_str + _pack_record(0x0400))

            ares = audit_gds_hierarchy(
                arr_gds, "TOP_ARR", "UNIT", expected_shape=(2, 2), origin_um=(0.0, 0.0), pitch_um=(2.0, 2.0), expected_orient="R0", parent_reserved_bus_layers=["65/0"]
            )
            self.assertEqual(ares["status"], "FAIL")
            self.assertEqual(ares["grid_errors"].get("MISSING_SITE"), 1)
            self.assertEqual(ares["grid_errors"].get("ORIENT_MISMATCH"), 1)
            self.assertEqual(ares["child_bus_layer_leaks"].get("65/0"), 1)

    def test_07_virtuoso_runner_skill_emitters_and_calibre_signoff_ledger(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            p_il = emit_pdk_probe_skill("smic18mmrf", ["n18_ckt", "mim2_ckt"], td / "probe.il")
            c_il = emit_layered_capture_skill("MY_LIB", "MY_CELL", td / "cap.il", "/tmp/out")
            self.assertIn("techGetMfgGridResolution", p_il.read_text(encoding="utf-8"))
            self.assertIn("hiExportImage", c_il.read_text(encoding="utf-8"))

            drc_s = td / "drc.sum"
            drc_s.write_text(
                "RULECHECK M1_1 .......... TOTAL Result Count = 0 (0)\n"
                "RULECHECK BD_1 .......... TOTAL Result Count = 1 (1)\n"
                "TOTAL DRC RuleChecks Executed:   2\n"
                "TOTAL DRC Results Generated:     1 (1)\n",
                encoding="utf-8",
            )
            ant_s = td / "ant.sum"
            ant_s.write_text(
                "RULECHECK ANT_1 ......... TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed:   1\n"
                "TOTAL DRC Results Generated:     0 (0)\n",
                encoding="utf-8",
            )
            lvs_r = td / "lvs.rep"
            lvs_r.write_text(
                "  Result         Layout                        Source\n"
                "  CORRECT        sky130_abba_current_mirror    sky130_abba_current_mirror\n"
                " Ports:              4         4\n"
                " Nets:               4         4\n"
                " Total Inst:         8         8\n",
                encoding="utf-8",
            )
            pdb_l, fmt_l, pex_n = td / "pdb.log", td / "fmt.log", td / "top.pex.netlist"
            pdb_l.write_text("Done. xRC Errors = 0\n", encoding="utf-8")
            fmt_l.write_text("Done. xRC Errors = 0\n", encoding="utf-8")
            pex_n.write_text("R1 n1 n2 1.2\nC1 n1 0 0.4f\n", encoding="utf-8")

            d_res = parse_calibre_drc_summary(drc_s)
            self.assertTrue(d_res["module_clean"])
            self.assertFalse(d_res["full_chip_clean"])
            l_res = parse_calibre_lvs_report(lvs_r, "sky130_abba_current_mirror")
            self.assertEqual(l_res["status"], "PASS")
            x_res = parse_calibre_xrc_logs(pdb_l, fmt_l, pex_n)
            self.assertEqual(x_res["status"], "PASS")

            # Build SHA-256-bound external_signoff.json and verify promotion to PHYSICAL_VERIFICATION_PASS!
            ir_p = self.clean_cm.save_json(td / "cm.layout.json")
            ledger = build_external_signoff_ledger(
                ir_p,
                top_cell=self.clean_cm.name,
                drc_summary_path=drc_s,
                lvs_report_path=lvs_r,
                antenna_summary_path=ant_s,
                out_path=td / "ext.json",
            )
            rep = verify_layout(self.clean_cm, self.pdk, external_signoff_override=ledger)
            self.assertEqual(rep.verification_level, "PHYSICAL_VERIFICATION_PASS")

            # Tamper with cell after signoff ledger generation -> MUST reject STALE_EXTERNAL_SIGNOFF!
            tampered = self._fresh_cm()
            tampered.add_rect("M3", 0.0, 0.0, 1.0, 1.0, net="TAMPER")
            rep_stale = verify_layout(tampered, self.pdk, external_signoff_override=ledger)
            self.assertEqual(rep_stale.verification_level, "FAIL")
            self.assertIn("STALE_EXTERNAL_SIGNOFF", {v.code for v in rep_stale.gates["gate6_artifacts"].violations})


if __name__ == "__main__":
    unittest.main()
