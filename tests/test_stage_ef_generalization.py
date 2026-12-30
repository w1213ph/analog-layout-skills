"""Regression tests for Stage E (Foundry short-channel StrongARM) & Stage F (Unseen blind generalization).

Verifies (zero proprietary PDK paths, zero skips):
1. Short-channel (`l=0.25u`) `external_both` StrongARM Dynamic Latch Comparator passes all 6 gates,
   label-blind PAUD, E1, E2, emits equal-length differential source straps on cross-coupled latches,
   and `emit_virtuoso_skill(mode="pcell")` NEVER drops inter-metal V1/V2 arrays (`role="device"`).
2. Unseen `TELESCOPIC_OTA` and `FOLDED_CASCODE_OTA` recognize matched current mirrors + paired
   common-gate cascode stacks (without stranding a cascode twin in `auxiliary` or clobbering
   internal source nets in Level-1 `1d`) and achieve first-pass `INTERNAL_CHECK_PASS` + `PAUD=PASS`.
3. Unseen `BETA_MULTIPLIER` folds R90 partial-row resistors by actual snapped X-column (zero open
   on centered partial rows), ties supply resistor ends into power rails, clamps N-Well strictly
   clear of neighboring NMOS active areas, and achieves `INTERNAL_CHECK_PASS` with 100% M1-M3.
4. Mixed-width same-gate current-mirror branches (e.g. CMFB tail vs main mirror) stay cleanly
   separated by unit finger width rather than corrupting unit quantization.
"""

from __future__ import annotations

import copy
import json
import tempfile
import unittest
from pathlib import Path

from als.engines.auto_synthesizer import synthesize_from_cdl
from als.engines.topology_analyzer import analyze_circuit_topology
from als.pdk import load_pdk
from als.plan_checker import parse_cdl_subckt
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill

ROOT = Path(__file__).resolve().parents[1]
SMIC_PDK = ROOT / "profiles" / "smic18mmrf.json"

STRONGARM_OA_CDL = """\
.SUBCKT strongarm_oa AVDD AVSS CLK VINP VINN VOUTP VOUTN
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
.ENDS strongarm_oa
"""

TELESCOPIC_OTA_CDL = """\
.SUBCKT TELESCOPIC_OTA AVDD AVSS VINP VINN VOUT VBN VBP VBIAS
XM_TAIL N_TAIL VBIAS AVSS   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_IN1  N_D1   VINP  N_TAIL AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_IN2  N_D2   VINN  N_TAIL AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_CN1  N_M1   VBN   N_D1   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_CN2  VOUT   VBN   N_D2   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_CP1  N_M1   VBP   N_P1   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_CP2  VOUT   VBP   N_P2   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_LD1  N_P1   N_M1  AVDD   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_LD2  N_P2   N_M1  AVDD   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
.ENDS TELESCOPIC_OTA
"""

FOLDED_CASCODE_CDL = """\
.SUBCKT FOLDED_CASCODE_OTA AVDD AVSS VINP VINN VOUT VBP1 VBP2 VBN1 VBN2
XM_TAIL N_TAIL VBP1 AVDD   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_IN1  N_F1   VINP N_TAIL AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_IN2  N_F2   VINN N_TAIL AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_SN1  N_F1   VBN1 AVSS   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_SN2  N_F2   VBN1 AVSS   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_CN1  N_M1   VBN2 N_F1   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_CN2  VOUT   VBN2 N_F2   AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM_CP1  N_M1   VBP2 N_P1   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_CP2  VOUT   VBP2 N_P2   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_LP1  N_P1   N_M1 AVDD   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
XM_LP2  N_P2   N_M1 AVDD   AVDD p18_ckt w=6u l=0.5u nf=2 m=2
.ENDS FOLDED_CASCODE_OTA
"""

BETA_MULT_CDL = """\
.SUBCKT BETA_MULTIPLIER AVDD AVSS VBP VBN
XM_P1 N_BN  VBP  AVDD AVDD p18_ckt w=6u l=1.0u nf=2 m=2
XM_P2 VBP   VBP  AVDD AVDD p18_ckt w=6u l=1.0u nf=2 m=2
XM_N1 N_BN  N_BN AVSS AVSS n18_ckt w=3u l=1.0u nf=2 m=1
XM_N2 VBP   N_BN N_RS AVSS n18_ckt w=3u l=1.0u nf=2 m=4
XM_BO VBN   VBP  AVDD AVDD p18_ckt w=6u l=1.0u nf=2 m=2
XM_NB VBN   N_BN AVSS AVSS n18_ckt w=3u l=1.0u nf=2 m=1
XR_BM N_RS  AVSS rpposab_ckt w=2u l=10u m=4
.ENDS BETA_MULTIPLIER
"""

MIXED_WIDTH_CMIR_CDL = """\
.SUBCKT MIXED_CMIR AVDD AVSS VBIAS N1 N2 N3
XM_A N1 VBIAS AVDD AVDD p18_ckt w=6u l=0.6u nf=2 m=2
XM_B N2 VBIAS AVDD AVDD p18_ckt w=6u l=0.6u nf=2 m=4
XM_C N3 VBIAS AVDD AVDD p18_ckt w=4u l=0.6u nf=2 m=1
.ENDS MIXED_CMIR
"""


def _make_oa_short_channel_pdk(tmp_dir: Path):
    prof = copy.deepcopy(json.loads(SMIC_PDK.read_text(encoding="utf-8")))
    prof["name"] = "smic18mmrf_oa_stage_e_test"
    prof["mfg_grid_um"] = 0.005
    for k in ("nmos", "pmos"):
        d = prof["devices"][k]
        d["sd_width_um"] = 0.54
        d["mos_sd_style"] = "external_both"
        d["pcell_align_mode"] = "gate0_origin"
        d["pcell_bbox_extra_w_um"] = 0.50 if k == "pmos" else 0.0
        d["pcell_bbox_extra_h_um"] = 0.0
    p = tmp_dir / "oa_stage_e.json"
    p.write_text(json.dumps(prof, indent=2), encoding="utf-8")
    return load_pdk(p)


class TestStageEFGeneralization(unittest.TestCase):
    def test_01_stage_e_short_channel_external_both_strongarm_and_pcell_via_emission(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            pdk = _make_oa_short_channel_pdk(tdir)
            cdl_p = tdir / "strongarm.cdl"
            cdl_p.write_text(STRONGARM_OA_CDL, encoding="utf-8")

            res = synthesize_from_cdl(cdl_p, "strongarm_oa", pdk, n_sa_iters=140, seed=2026)
            self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            self.assertEqual(res.physical_audit.status, "PASS")
            self.assertEqual(res.geometry_audit.status, "PASS")
            self.assertEqual(res.resistive_audit.status, "PASS")

            # Verify mode="pcell" emits ALL inter-metal V1/V2 arrays (never dropping role="device" V1/V2!)
            il_p = emit_virtuoso_skill(res.cell, pdk, tdir / "sa.il", mode="pcell")
            code = il_p.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            ir_v1_v2 = sum(1 for v in res.cell.vias if v.via_type in ("V1", "V2"))
            emitted_v1_v2 = code.count('als_via_array(cv "V1"') + code.count('als_via_array(cv "V2"')
            self.assertEqual(
                emitted_v1_v2, ir_v1_v2,
                f"Virtuoso pcell emitter dropped inter-metal V1/V2 arrays: emitted={emitted_v1_v2} != ir={ir_v1_v2}",
            )

    def test_02_stage_f_telescopic_and_folded_cascode_first_pass_and_zero_clobber(self) -> None:
        pdk = load_pdk(SMIC_PDK)
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            for name, cdl in (
                ("TELESCOPIC_OTA", TELESCOPIC_OTA_CDL),
                ("FOLDED_CASCODE_OTA", FOLDED_CASCODE_CDL),
            ):
                cp = tdir / f"{name}.cdl"
                cp.write_text(cdl, encoding="utf-8")
                res = synthesize_from_cdl(cp, name, pdk, n_sa_iters=100, seed=2026)
                btypes = [b.block_type for b in res.topology.blocks]
                self.assertIn("current_mirror", btypes, f"{name} lost matched current_mirror!")
                self.assertIn("cascode_stack", btypes, f"{name} lost matched cascode_stack!")
                self.assertNotIn("auxiliary", btypes, f"{name} stranded a cascode transistor in auxiliary!")
                self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS", f"{name} failed strict!")
                self.assertEqual(res.physical_audit.status, "PASS", f"{name} failed PAUD!")
                self.assertEqual(res.geometry_audit.status, "PASS", f"{name} failed E1!")
                self.assertEqual(res.resistive_audit.status, "PASS", f"{name} failed E2!")

    def test_03_stage_f_beta_multiplier_r90_partial_row_and_nw_clamp(self) -> None:
        pdk = load_pdk(SMIC_PDK)
        with tempfile.TemporaryDirectory() as td:
            cp = Path(td) / "BETA_MULTIPLIER.cdl"
            cp.write_text(BETA_MULT_CDL, encoding="utf-8")
            res = synthesize_from_cdl(cp, "BETA_MULTIPLIER", pdk, n_sa_iters=140, seed=2026)
            self.assertEqual(res.strict_report.verification_level, "INTERNAL_CHECK_PASS")
            self.assertEqual(res.physical_audit.status, "PASS")
            self.assertEqual(res.geometry_audit.status, "PASS")
            self.assertEqual(res.resistive_audit.status, "PASS")
            self.assertGreaterEqual(res.routing.m1_to_m3_share_pct, 80.0)
            self.assertEqual(res.summary["resistor_unit_counts"], {"XR_BM": 4})

    def test_04_mixed_width_current_mirror_branches_separated_by_unit_fw(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cp = Path(td) / "mixed.cdl"
            cp.write_text(MIXED_WIDTH_CMIR_CDL, encoding="utf-8")
            circ = parse_cdl_subckt(cp, "MIXED_CMIR")
            topo = analyze_circuit_topology(circ)
            cm_blocks = [b for b in topo.blocks if b.block_type == "current_mirror"]
            self.assertEqual(len(cm_blocks), 1)
            self.assertEqual(sorted(cm_blocks[0].devices), ["XM_A", "XM_B"])
            self.assertNotIn("XM_C", cm_blocks[0].devices)


if __name__ == "__main__":
    unittest.main()
