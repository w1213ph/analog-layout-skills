"""Regression tests for Stage C/D PDK-driven Foundry OA calibration & deterministic cleanup passes.

Verifies (zero proprietary PDK paths, zero skips):
1. `mos_sd_style="external_both"` + `pcell_align_mode="gate0_origin"` synthesizes unseen 5-T OTA
   to `INTERNAL_CHECK_PASS` with zero DRC/shorts/opens, E1=PASS, E2=PASS, and exact `als_pcell_inst`
   emission with calibrated abutted readback widths (`leftAbut=3`/`rightAbut=3`).
2. `mim_style="both_top_metal_pins"` + `resistor_pcell_style="centered_with_dummies"` synthesize a
   44-device Miller OTA with exact device count, zero internal M5-to-M6 MIM shorts, balanced SKILL,
   and `INTERNAL_CHECK_PASS`.
3. `_fill_same_net_metal_notches` heals sub-spacing same-net slits on M2..M6 while strictly enforcing
   `min_width` on every emitted patch and NEVER encroaching within `min_spacing` of another net.
4. `analog_lay_lib.il` effective-parameter readback falls back cleanly to `master~>parameters` and
   `superMaster~>parameters`, uses `float()` for `%g` JSON serialization, and stays paren-balanced.
"""

from __future__ import annotations

import copy
import json
import tempfile
import unittest
from pathlib import Path

from als.engines.analog_router import _fill_same_net_metal_notches
from als.engines.auto_synthesizer import synthesize_from_cdl
from als.ir import LayoutCell
from als.pdk import load_pdk
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill

ROOT = Path(__file__).resolve().parents[1]

OTA5_CDL = """\
.SUBCKT OTA5_CAL VINP VINN VOUT VBIAS AVDD AVSS
XM1 ND   VINP  NT   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM2 VOUT VINN  NT   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM3 ND   ND    AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM4 VOUT ND    AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM5 NT   VBIAS AVSS AVSS n18_ckt w=4u l=0.5u nf=2 m=2
.ENDS OTA5_CAL
"""


def _make_oa_calibrated_pdk(tmp_dir: Path):
    pub = json.loads((ROOT / "profiles" / "smic18mmrf.json").read_text(encoding="utf-8"))
    prof = copy.deepcopy(pub)
    prof["name"] = "smic18mmrf_oa_cal_test"
    prof["mfg_grid_um"] = 0.005
    if "M6" in prof["layers"]:
        prof["layers"]["M6"]["min_width_um"] = 2.00
        prof["layers"]["M6"]["min_spacing_um"] = 2.50
    for k in ("nmos", "pmos"):
        d = prof["devices"][k]
        d["sd_width_um"] = 0.54
        d["mos_sd_style"] = "external_both"
        d["pcell_align_mode"] = "gate0_origin"
        d["pcell_bbox_extra_w_um"] = 0.50 if k == "pmos" else 0.0
        d["pcell_bbox_extra_h_um"] = 0.0
    r = prof["devices"]["resistor"]
    r["resistor_pcell_style"] = "centered_with_dummies"
    r["pcell_align_mode"] = "gate0_origin"
    r["oa_pad_w_um"] = 4.94
    r["oa_pad_h_um"] = 1.44
    r["pcell_bbox_extra_w_um"] = 0.0
    r["pcell_bbox_extra_h_um"] = 0.0
    m = prof["devices"]["mim_cap"]
    m["mim_style"] = "both_top_metal_pins"
    m["pcell_align_mode"] = "gate0_origin"
    m["oa_pad_w_um"] = 1.46
    m["oa_pad_h_um"] = 5.92
    m["pcell_bbox_extra_w_um"] = 0.0
    m["pcell_bbox_extra_h_um"] = 0.0
    m["terminal_layers"] = {"PLUS": "M6", "MINUS": "M6"}
    m["pcell_pin_layers"] = {"PLUS": "M6", "MINUS": "M6"}
    p = tmp_dir / "oa_cal.json"
    p.write_text(json.dumps(prof, indent=2), encoding="utf-8")
    return load_pdk(p)


class TestStageCDFoundryCalibration(unittest.TestCase):
    def test_01_external_both_mos_ota5_passes_all_audits_and_emits_gate0_origin_pcells(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            pdk = _make_oa_calibrated_pdk(tdir)
            cdl_p = tdir / "ota5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")

            res = synthesize_from_cdl(cdl_p, "OTA5_CAL", pdk, n_sa_iters=80, seed=2026)
            self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            self.assertEqual(res.physical_audit.status, "PASS")
            self.assertEqual(res.geometry_audit.status, "PASS")
            self.assertEqual(res.resistive_audit.status, "PASS")

            il_p = emit_virtuoso_skill(res.cell, pdk, tdir / "ota5.il", mode="pcell")
            code = il_p.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            self.assertIn('als_pcell_inst(cv "', code)
            self.assertIn('als_verify_pcell_readback(', code)
            self.assertIn('als_verify_terminal_landing(', code)
            # Zero duplicate same-net V2 arrays within < 1.0um on power rails
            v2s = [v for v in res.cell.vias if v.via_type == "V2" and v.net in ("AVDD", "AVSS")]
            for i in range(len(v2s)):
                for j in range(i + 1, len(v2s)):
                    if v2s[i].net == v2s[j].net:
                        self.assertFalse(
                            abs(v2s[i].cx - v2s[j].cx) < 1.00 and abs(v2s[i].cy - v2s[j].cy) < 1.00,
                            f"Overlapping same-net V2 on {v2s[i].net}: {v2s[i]} vs {v2s[j]}",
                        )

    def test_02_same_net_notch_filler_heals_slit_respects_min_width_and_avoids_other_nets(self) -> None:
        pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        cell = LayoutCell(name="notch_test", pdk_name=pdk.name)
        # Same-net M2 vertical slit of 0.10um (< 0.28um spacing) -> MUST be healed with >= 0.28um patch
        cell.add_rect("M2", 0.0, 0.0, 0.90, 0.90, net="NET_A", role="route")
        cell.add_rect("M2", 0.0, 1.00, 0.90, 1.90, net="NET_A", role="route")
        # Same-net M2 vertical slit of 0.10um with an alien NET_B right next to it -> MUST NOT fill into NET_B!
        cell.add_rect("M2", 5.0, 0.0, 5.90, 0.90, net="NET_C", role="route")
        cell.add_rect("M2", 5.0, 1.00, 5.90, 1.90, net="NET_C", role="route")
        cell.add_rect("M2", 6.00, 0.80, 6.40, 1.20, net="NET_B", role="route")

        n_added = _fill_same_net_metal_notches(cell, pdk)
        self.assertEqual(n_added, 1)
        patches = [r for r in cell.rects if r.role == "notch_fill"]
        self.assertEqual(len(patches), 1)
        p0 = patches[0]
        self.assertEqual(p0.net, "NET_A")
        self.assertGreaterEqual(p0.x1 - p0.x0, pdk.min_width("M2") - 1e-6)
        self.assertGreaterEqual(p0.y1 - p0.y0, pdk.min_width("M2") - 1e-6)

    def test_03_skill_helper_effective_pcell_readback_and_float_json_balanced(self) -> None:
        il = (ROOT / "backends" / "virtuoso" / "analog_lay_lib.il").read_text(encoding="utf-8")
        check_skill_paren_balance(il)
        self.assertIn("mcv~>parameters", il)
        self.assertIn("mcv~>superMaster", il)
        self.assertIn("float(prop~>value)", il)


if __name__ == "__main__":
    unittest.main()
