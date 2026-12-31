"""Independent Stage-A Trustworthiness, Verification Honesty & Layout-Generation Regressions.

Every test includes explicit positive controls (clean layouts MUST PASS), negative controls
(known-bad layouts / geometry-only tampers / unverified evidence MUST FAIL), and BLOCKED
checks (missing required external signoff evidence MUST NOT silently downgrade or promote).
Zero dependency on external review workspaces or commercial lab paths.
"""

from __future__ import annotations

import copy
import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from als.device_semantics import normalize_circuit
from als.engines.auto_synthesizer import synthesize_from_cdl
from als.engines.physical_audit import audit_physical_equivalence
from als.engines.resistive_network import audit_resistive_networks
from als.gds_diff import diff_gds_files
from als.gds_writer import write_gds
from als.ir import DeviceInstance, LayoutCell, Pin, Rect, ViaArray
from als.pdk import load_pdk
from als.plan_checker import ParsedCircuit, init_plan_draft, parse_cdl_subckt
from als.primitives import add_mos_unit
from als.project_verifier import verify_project
from als.renderer import render_svg
from als.verifier import sha256_file, verify_layout, verify_report_freshness
from als.virtuoso_emitter import check_skill_paren_balance, emit_virtuoso_skill
from als.virtuoso_runner import build_external_signoff_ledger

ROOT = Path(__file__).resolve().parents[1]

OTA5_CDL = """\
* 5-transistor single-ended OTA (unseen blind topology with NMOS diff-pair + PMOS active load)
.subckt OTA5 VINP VINN VOUT VBIAS AVDD AVSS
XM1 ND VINP NT AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM2 VOUT VINN NT AVSS n18_ckt w=4u l=0.5u nf=2 m=2
XM3 ND ND AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM4 VOUT ND AVDD AVDD p18_ckt w=8u l=0.5u nf=2 m=2
XM5 NT VBIAS AVSS AVSS n18_ckt w=4u l=0.5u nf=2 m=2
.ends OTA5
"""

MINI_BANDGAP_CDL = """\
* Minimal 1:8 Bandgap core for BJT semantics + negative-control verification
.subckt MINI_BG VBG AVDD AVSS
XM_P1 V1 VBIAS AVDD AVDD p18_ckt w=4u l=1u nf=2 m=2
XM_P2 V2 VBIAS AVDD AVDD p18_ckt w=4u l=1u nf=2 m=2
XM_P3 VBG VBIAS AVDD AVDD p18_ckt w=4u l=1u nf=2 m=2
XM_B1 VBIAS VBIAS AVDD AVDD p18_ckt w=4u l=1u nf=2 m=2
XM_N1 V1 V1 AVSS AVSS n18_ckt w=2u l=1u nf=2 m=2
XM_N2 V2 V1 AVSS AVSS n18_ckt w=2u l=1u nf=2 m=2
XQ_REF AVSS AVSS V1  pnp18a25 m=1
XQ_8X  AVSS AVSS VE2 pnp18a25 m=8
XR_PTAT V2 VE2 rpposab w=1u l=6u m=2
XR_OUT  VBG AVSS rpposab w=1u l=6u m=4
.ends MINI_BG
"""


SMIC_PDK_PATH = ROOT / "profiles" / "smic18mmrf.json"


def _make_valid_plan(cdl_p: Path, top_cell: str, td: Path, cell: LayoutCell | None = None) -> Path:
    draft = init_plan_draft(cdl_p, top_cell)
    cell_b_map = {b.net: b for b in cell.net_budgets} if cell is not None else {}
    used_layers_by_net: dict[str, set[str]] = {}
    if cell is not None:
        for r in cell.rects:
            if r.net and r.layer.startswith("M") and r.layer[1:].isdigit():
                used_layers_by_net.setdefault(r.net, set()).add(r.layer)
        for p_pin in cell.pins:
            if p_pin.layer.startswith("M") and p_pin.layer[1:].isdigit():
                used_layers_by_net.setdefault(p_pin.name, set()).add(p_pin.layer)
    for net, ninfo in draft.get("nets", {}).items():
        if ninfo.get("class") in ("sensitive", "bias"):
            cb = cell_b_map.get(net)
            ninfo["max_r_ohm"] = float(cb.max_r_ohm if (cb and cb.max_r_ohm is not None) else 120.0)
            ninfo["max_c_total_fF"] = float(cb.max_c_total_fF if (cb and cb.max_c_total_fF is not None) else 120.0)
        lyrs_u = used_layers_by_net.get(net, set())
        if lyrs_u:
            merged_l = sorted(set(ninfo.get("allowed_layers", ["M1", "M2"])) | lyrs_u)
            ninfo["allowed_layers"] = merged_l
            if any(int(l[1:]) > 2 for l in merged_l if l.startswith("M") and l[1:].isdigit()):
                ninfo["layer_exception"] = "Top-level M3 port exit / vertical M4 routing lane"
    ir_mg_rows: dict[str, int] = {}
    if cell is not None:
        dmap_l = {d.name: d for d in cell.devices}
        for ir_mg in cell.matching_groups:
            ys = sorted({round(dmap_l[dn].cy, 0) for dl in ir_mg.members.values() for dn in dl if dn in dmap_l})
            ir_mg_rows[ir_mg.name] = len(ys)
    for mg in draft.get("match_groups", []):
        mems = mg.get("members", [])
        if len(mems) == 2:
            mg["symbol_map"] = {"A": mems[0], "B": mems[1]}
            mg["split_factor"] = 1
            if ir_mg_rows.get(mg["name"], 2) == 1:
                mg["rows"] = ["AABBBBAA"]
                mg["pitch_um"] = [3.0, 4.0]
                mg["max_rms_ratio"] = None
                mg["second_order_applicability"] = "NOT_CHECKED"
                mg["second_order_waiver_reason"] = "1D single-row 4-unit ABBA load cancels 1st-order centroid; 2nd-order enforced on 2D diff quad"
            else:
                mg["rows"] = ["ABBA", "BAAB"]
                mg["pitch_um"] = [3.0, 4.0]
                mg["max_rms_ratio"] = 1.5
    draft["floorplans"] = {
        "frame_um": [40.0, 50.0],
        "selected": {
            "name": "compact_symmetric",
            "blocks": {"CORE": [2.0, 2.0, 38.0, 48.0]},
            "summary": "Compact common-centroid symmetric layout with isolated output",
            "reason": "Minimizes critical-net parasitics and diff-pair mismatch",
        },
        "alternatives": [
            {
                "name": "alt_wide",
                "blocks": {"CORE": [2.0, 2.0, 38.0, 24.0]},
                "rejected_reason": "Higher wirelength and aspect ratio",
            }
        ],
    }
    p = td / f"{top_cell}_plan.json"
    p.write_text(json.dumps(draft, indent=2) + "\n", encoding="utf-8")
    return p


def _write_clean_calibre_reports(
    td: Path,
    top_cell: str,
    gds_path: Path,
    *,
    border_only_drc: bool = False,
    with_manifest: bool = True,
    summary_only_postsim: bool = False,
    mc_failed_samples: int = 0,
) -> dict:
    """Create realistic synthetic Calibre DRC/LVS/ERC/Antenna/Density + Postsim + Run Manifest."""
    td.mkdir(parents=True, exist_ok=True)
    drc_p = td / "drc.sum"
    if border_only_drc:
        drc_p.write_text(
            f"Layout Primary Cell: {top_cell}\n"
            "RULECHECK M1.W.1 ........................... TOTAL Result Count = 0\n"
            "RULECHECK M1.S.1 ........................... TOTAL Result Count = 0\n"
            "RULECHECK BD_1 ............................. TOTAL Result Count = 1\n"
            "TOTAL DRC RuleChecks Executed: 3\n"
            "TOTAL DRC Results Generated: 1\n",
            encoding="utf-8",
        )
    else:
        drc_p.write_text(
            f"Layout Primary Cell: {top_cell}\n"
            "RULECHECK M1.W.1 ........................... TOTAL Result Count = 0\n"
            "RULECHECK M1.S.1 ........................... TOTAL Result Count = 0\n"
            "TOTAL DRC RuleChecks Executed: 2\n"
            "TOTAL DRC Results Generated: 0\n",
            encoding="utf-8",
        )
    lvs_p = td / "lvs.rep"
    lvs_p.write_text(
        f"  CORRECT        {top_cell}    {top_cell}\n"
        " Ports: 6 6\n"
        " Nets: 8 8\n"
        " Total Inst: 10 10\n",
        encoding="utf-8",
    )
    ant_p = td / "ant.sum"
    ant_p.write_text(
        f"Layout Primary Cell: {top_cell}\n"
        "RULECHECK ANT_M1 ........................... TOTAL Result Count = 0\n"
        "TOTAL DRC RuleChecks Executed: 1\n"
        "TOTAL DRC Results Generated: 0\n",
        encoding="utf-8",
    )
    erc_p = td / "erc.sum"
    erc_p.write_text(
        f"Layout Primary Cell: {top_cell}\n"
        "RULECHECK ERC_FLOAT_WELL ................... TOTAL Result Count = 0\n"
        "TOTAL DRC RuleChecks Executed: 1\n"
        "TOTAL DRC Results Generated: 0\n",
        encoding="utf-8",
    )
    dens_p = td / "dens.sum"
    dens_p.write_text(
        f"Layout Primary Cell: {top_cell}\n"
        "RULECHECK DENS_M1 .......................... TOTAL Result Count = 0\n"
        "TOTAL DRC RuleChecks Executed: 1\n"
        "TOTAL DRC Results Generated: 0\n",
        encoding="utf-8",
    )
    pex_p = td / "postsim.json"
    if summary_only_postsim:
        pex_obj = {
            "overall": "PASS",
            "metrics": [{"metric": "dc_gain_db", "pre": 40.0, "post": 39.8, "status": "PASS"}],
        }
    else:
        netlist_p = td / f"{top_cell}.pex.netlist"
        netlist_p.write_text(f"* Synthetic extracted netlist for {top_cell}\nR1 VINP n1 2.4\nC1 VOUT AVSS 12.5f\n", encoding="utf-8")
        pex_obj = {
            "overall": "PASS",
            "extracted_netlist_file": netlist_p.name,
            "extracted_netlist_sha256": sha256_file(netlist_p),
            "corners": ["TT", "FF", "SS", "SF", "FS"],
            "temperatures": [-40, 27, 125],
            "corner_results": {
                c: {"dc_gain_db": 39.5, "phase_margin_deg": 64.0, "status": "PASS"}
                for c in ("TT", "FF", "SS", "SF", "FS")
            },
            "mc_samples": 100,
            "mc_failed_samples": mc_failed_samples,
            "mc_non_converged": 0,
            "mc_stats": {"vos_mv": {"mean": 0.08, "std": 1.42}},
            "metrics": [{"metric": "dc_gain_db", "pre": 40.0, "post": 39.8, "status": "PASS"}],
        }
    pex_p.write_text(json.dumps(pex_obj, indent=2), encoding="utf-8")

    manifest_p = None
    if with_manifest:
        manifest_p = td / "run_manifest.json"
        manifest_p.write_text(
            json.dumps(
                {
                    "run_id": "run_2026_stage_a_test",
                    "input_gds_sha256": sha256_file(gds_path),
                    "outputs": {
                        "calibre_drc": sha256_file(drc_p),
                        "calibre_lvs": sha256_file(lvs_p),
                        "calibre_antenna": sha256_file(ant_p),
                        "calibre_erc": sha256_file(erc_p),
                        "calibre_density": sha256_file(dens_p),
                        "pex_postsim": sha256_file(pex_p),
                    },
                },
                indent=2,
            ),
            encoding="utf-8",
        )
    return {
        "drc": drc_p,
        "lvs": lvs_p,
        "ant": ant_p,
        "erc": erc_p,
        "dens": dens_p,
        "pex": pex_p,
        "manifest": manifest_p,
    }


class TestStageATrustworthiness(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.smic = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        cls.sky = load_pdk(ROOT / "profiles" / "sky130A_public.json")
        # Synthesize OTA5 once for fast reuse across positive/negative assertions
        with tempfile.TemporaryDirectory() as td:
            p_ota = Path(td) / "ota5.cdl"
            p_ota.write_text(OTA5_CDL, encoding="utf-8")
            cls.ota5_res = synthesize_from_cdl(p_ota, "OTA5", cls.smic, n_sa_iters=100, seed=2026)

            p_bg = Path(td) / "mini_bg.cdl"
            p_bg.write_text(MINI_BANDGAP_CDL, encoding="utf-8")
            cls.bg_res = synthesize_from_cdl(p_bg, "MINI_BG", cls.smic, n_sa_iters=100, seed=2026)

    # ------------------------------------------------------------------
    # 1. Physical conductor aliasing (LI1 vs M1 on SMIC vs SKY130)
    # ------------------------------------------------------------------
    def test_01_smic_li1_m1_short_caught_while_sky130_stays_distinct(self) -> None:
        # SMIC18MMRF: LI1 and M1 share GDS 61/0 -> overlapping different nets MUST trigger short!
        c_smic_bad = LayoutCell("smic_li1_m1_short", "smic18mmrf")
        c_smic_bad.add_rect("M1", 0.0, 0.0, 2.0, 0.4, net="NET_A", role="route")
        c_smic_bad.add_rect("LI1", 0.5, -0.5, 1.0, 1.0, net="NET_B", role="route")
        c_smic_bad.pins.append(Pin("NET_A", "M1", 0.0, 0.0, 0.4, 0.4))
        c_smic_bad.pins.append(Pin("NET_B", "LI1", 0.5, 0.6, 1.0, 1.0))

        rep_smic = verify_layout(c_smic_bad, self.smic)
        g1_smic = rep_smic.gates["gate1_drc"].violations
        self.assertTrue(
            any("SHORT" in v.code for v in g1_smic),
            f"SMIC LI1/M1 overlap (both GDS 61/0) MUST be caught as SHORT! Got: {g1_smic}",
        )
        pa_smic = audit_physical_equivalence(c_smic_bad, ParsedCircuit("smic_li1_m1_short", "0" * 64, [], [], {}), self.smic)
        self.assertEqual(pa_smic.status, "FAIL")
        self.assertTrue(
            any("SHORT" in f.code or "CROSS_NET" in f.code for f in pa_smic.violations),
            f"physical_audit MUST catch SMIC LI1/M1 physical short! Got: {pa_smic.violations}",
        )

        # Positive control: SKY130A has distinct GDS LI1 (67/20) vs M1 (68/20) -> crossing MUST PASS!
        c_sky_ok = LayoutCell("sky_li1_m1_ok", "sky130A")
        c_sky_ok.add_rect("M1", 0.0, 0.0, 2.0, 0.4, net="NET_A", role="route")
        c_sky_ok.add_rect("LI1", 0.5, -0.5, 1.0, 1.0, net="NET_B", role="route")
        c_sky_ok.pins.append(Pin("NET_A", "M1", 0.0, 0.0, 0.4, 0.4))
        c_sky_ok.pins.append(Pin("NET_B", "LI1", 0.5, 0.6, 1.0, 1.0))
        rep_sky = verify_layout(c_sky_ok, self.sky)
        g1_sky = rep_sky.gates["gate1_drc"].violations
        self.assertFalse(
            any("SHORT" in v.code for v in g1_sky),
            f"SKY130 LI1 vs M1 are physically distinct layers and must NOT false-short: {g1_sky}",
        )

        # Never merge DIFF and TAP (device-semantic layers!)
        self.assertEqual(self.smic.canonical_conductor_layer("LI1"), "M1")
        self.assertEqual(self.smic.canonical_conductor_layer("DIFF"), "DIFF")
        self.assertEqual(self.smic.canonical_conductor_layer("TAP"), "TAP")

    # ------------------------------------------------------------------
    # 2. Strict CDL parsing & device semantics (fail-closed)
    # ------------------------------------------------------------------
    def test_02_strict_cdl_rejects_inductors_unresolved_params_and_value_only_passives(self) -> None:
        bad_cases = [
            (
                "inductor_drop",
                ".subckt BAD_L VIN VOUT AVSS\nXM1 VOUT VIN AVSS AVSS n18_ckt w=2u l=0.5u nf=2\nLout VOUT AVSS 3n\n.ends BAD_L\n",
                "BAD_L",
                "UNSUPPORTED_DEVICE_MODEL",
            ),
            (
                "unresolved_param_expr",
                ".subckt BAD_P VIN VOUT AVSS\nXM1 VOUT VIN AVSS AVSS n18_ckt w={W_IN} l=0.5u nf=2\n.ends BAD_P\n",
                "BAD_P",
                "UNRESOLVED_DEVICE_PARAM",
            ),
            (
                "value_only_resistor",
                ".subckt BAD_R VIN VOUT AVSS\nR1 VIN VOUT 100k\n.ends BAD_R\n",
                "BAD_R",
                "UNSUPPORTED_VALUE_ONLY_RESISTOR",
            ),
            (
                "value_only_capacitor",
                ".subckt BAD_C VIN VOUT AVSS\nC1 VIN VOUT 10p\n.ends BAD_C\n",
                "BAD_C",
                "UNSUPPORTED_VALUE_ONLY_CAPACITOR",
            ),
        ]
        with tempfile.TemporaryDirectory() as td:
            for tag, cdl_txt, cell_name, expected_token in bad_cases:
                p = Path(td) / f"{tag}.cdl"
                p.write_text(cdl_txt, encoding="utf-8")
                circ = parse_cdl_subckt(p, cell_name)
                _, errs = normalize_circuit(circ, self.smic)
                self.assertTrue(
                    any(expected_token in e for e in errs),
                    f"Case {tag} MUST fail closed with {expected_token}! Got: {errs}",
                )

    # ------------------------------------------------------------------
    # 3. Exact PCell model lookup + shared NW + upgraded OA readback/landing
    # ------------------------------------------------------------------
    def test_03_pcell_exact_model_lookup_and_deep_oa_readback_emission(self) -> None:
        # Negative control 1: unmapped HV active device n33_ckt MUST fail closed (never downgrade to n18_ckt!)
        c_bad = LayoutCell("hv_bad", "smic18mmrf")
        du = add_mos_unit(c_bad, self.smic, "XM_HV", "nmos", 0.0, 0.0, 2.0, 0.5, 2, nets={"G": "VG", "D": "VD", "S": "VS", "B": "AVSS"})
        du.params["model"] = "n33_ckt"
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(ValueError) as ctx:
                emit_virtuoso_skill(c_bad, self.smic, Path(td) / "hv_bad.il", mode="pcell")
            self.assertIn("UNMAPPED_PCELL_MODEL", str(ctx.exception))

        # Negative control 2: unmapped HV dummy device MUST ALSO fail closed!
        c_bad_dum = LayoutCell("hv_dum_bad", "smic18mmrf")
        du2 = add_mos_unit(c_bad_dum, self.smic, "XM_HV_D", "nmos", 0.0, 0.0, 2.0, 0.5, 2, nets={"G": "AVSS", "D": "AVSS", "S": "AVSS", "B": "AVSS"}, is_dummy=True)
        du2.params["model"] = "n33_ckt"
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(ValueError) as ctx:
                emit_virtuoso_skill(c_bad_dum, self.smic, Path(td) / "hv_dum.il", mode="pcell")
            self.assertIn("UNMAPPED_PCELL_MODEL", str(ctx.exception))

        # Positive control: OTA5 PCell SKILL emission -> candidate view, shared NW, deep readback, terminal landing, balanced parens
        with tempfile.TemporaryDirectory() as td:
            il_path = emit_virtuoso_skill(self.ota5_res.cell, self.smic, Path(td) / "ota5_pcell.il", mode="pcell")
            code = il_path.read_text(encoding="utf-8")
            check_skill_paren_balance(code)
            self.assertIn("als_open_candidate_cell(", code)
            self.assertIn('als_rect(cv "NW"', code, "Shared N-Well must be emitted in PCell mode!")
            self.assertIn('als_verify_pcell_readback(inst', code)
            self.assertIn('"smic18mmrf" "p18_ckt"', code)
            self.assertIn('"smic18mmrf" "n18_ckt"', code)
            self.assertIn("als_verify_terminal_landing(cv instTbl[", code)

        # Verify analog_lay_lib.il itself has strictly balanced parens and non-destructive als_open_cell
        helper_src = (ROOT / "backends" / "virtuoso" / "analog_lay_lib.il").read_text(encoding="utf-8")
        check_skill_paren_balance(helper_src)
        self.assertIn("als_verify_terminal_landing(", helper_src)
        self.assertIn("Refusing to overwrite existing view", helper_src)

    # ------------------------------------------------------------------
    # 4. Full EM/IR propagation & hard fail on 5 mA stress (SPEC_BOUNDED)
    # ------------------------------------------------------------------
    def test_04_em_5ma_stress_propagates_and_blocks_engineering_pass(self) -> None:
        # Stress OTA5 with 5.0 mA on AVDD/AVSS/NT/VOUT/ND: single narrow signal wires cannot carry 5 mA safely
        high_i = {"AVDD": 5.0, "AVSS": 5.0, "NT": 5.0, "VOUT": 5.0, "ND": 5.0}
        e2_stress = audit_resistive_networks(
            self.ota5_res.cell, self.smic, branch_currents_mA=high_i, current_source="SPEC_BOUNDED"
        )
        self.assertEqual(e2_stress.status, "FAIL", "5 mA stress on narrow OTA5 nets MUST fail Engine 2 EM!")
        self.assertTrue(all(bool(v.net) for v in e2_stress.violations), "Every Engine2Violation MUST carry non-empty net!")

        # verify_layout MUST propagate branch_currents_mA and downgrade verification_level!
        rep_stress = verify_layout(
            self.ota5_res.cell, self.smic, branch_currents_mA=high_i, current_source="SPEC_BOUNDED"
        )
        self.assertNotEqual(rep_stress.verification_level, "INTERNAL_CHECK_PASS")

        # verify_project MUST propagate branch_currents_mA and return overall_ok=False!
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            cdl_p = tdp / "ota5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")
            plan_p = _make_valid_plan(cdl_p, "OTA5", tdp, cell=self.ota5_res.cell)
            lj_p = tdp / "ota5.layout.json"
            self.ota5_res.cell.save_json(lj_p)
            gds_p = tdp / "ota5.gds"
            write_gds(self.ota5_res.cell, self.smic, gds_p)
            svg_p = tdp / "ota5.svg"
            render_svg(self.ota5_res.cell, self.smic, svg_p)

            # Positive baseline (normal currents): engineering mode MUST PASS
            pv_ok = verify_project(
                cdl_p, "OTA5", plan_p, lj_p, SMIC_PDK_PATH,
                gds_path=gds_p, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(pv_ok["status"], "INTERNAL_CHECK_PASS", f"Clean OTA5 baseline MUST pass verify_project! {pv_ok.get('errors')}")

            # Negative control (5 mA SPEC_BOUNDED stress): MUST FAIL
            pv_bad = verify_project(
                cdl_p, "OTA5", plan_p, lj_p, SMIC_PDK_PATH,
                gds_path=gds_p, preview_path=svg_p, mode="engineering",
                branch_currents_mA=high_i, current_source="SPEC_BOUNDED",
            )
            self.assertEqual(pv_bad["status"], "FAIL", "5 mA EM stress MUST fail engineering verify_project!")

    # ------------------------------------------------------------------
    # 5. BJT semantics: distinct B!=C, ordered (E,B,C), Base audited, non-sub C rejected
    # ------------------------------------------------------------------
    def test_05_bjt_distinct_b_c_base_audited_and_nonsub_collector_rejected(self) -> None:
        bjts = [d for d in self.bg_res.cell.devices if d.kind == "bjt" and not d.is_dummy]
        self.assertEqual(len(bjts), 9, "1:8 Bandgap must instantiate 9 BJT units")
        for b in bjts:
            self.assertNotEqual(b.terminals["B"], b.terminals["C"], f"BJT {b.name} Base and Collector MUST have distinct boxes!")
            self.assertNotEqual(b.terminals["E"], b.terminals["B"], f"BJT {b.name} Emitter and Base MUST have distinct boxes!")

        # Positive control: intact Bandgap passes physical audit
        self.assertEqual(self.bg_res.physical_audit.status, "PASS")

        # Negative control 1 (geometry-only tamper with intact IR): remove Base-connecting M1/M2 over one BJT Base strip
        tampered = copy.deepcopy(self.bg_res.cell)
        b0 = next(d for d in tampered.devices if d.kind == "bjt" and not d.is_dummy)
        bx0, by0, bx1, by1 = b0.terminals["B"]
        tampered.rects = [
            r for r in tampered.rects
            if not (
                r.layer in ("M1", "LI1", "M2")
                and r.role != "device"
                and r.x0 < bx1 + 0.05 and r.x1 > bx0 - 0.05
                and r.y0 < by1 + 0.05 and r.y1 > by0 - 0.05
            )
        ]
        with tempfile.TemporaryDirectory() as td:
            p_bg = Path(td) / "mini_bg.cdl"
            p_bg.write_text(MINI_BANDGAP_CDL, encoding="utf-8")
            bg_circ = parse_cdl_subckt(p_bg, "MINI_BG")
        pa_bad_b = audit_physical_equivalence(tampered, bg_circ, self.smic, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(pa_bad_b.status, "FAIL", "Deleting geometry landing on BJT Base MUST fail physical_audit!")
        self.assertTrue(
            any(
                f.code in ("PHYSICAL_TERMINAL_UNCONNECTED", "LABEL_BLIND_PHYSICAL_OPEN") and ".B" in f.message
                for f in pa_bad_b.violations
            ),
            f"Expected BJT .B open violation, got: {pa_bad_b.violations}",
        )

        # Negative control 2: vertical PNP collector wired to non-substrate net MUST fail closed
        bad_c_cdl = MINI_BANDGAP_CDL.replace("XQ_REF AVSS AVSS V1  pnp18a25 m=1", "XQ_REF VBG AVSS V1 pnp18a25 m=1")
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad_col.cdl"
            p.write_text(bad_c_cdl, encoding="utf-8")
            res_bad_c = synthesize_from_cdl(p, "MINI_BG", self.smic, n_sa_iters=40, seed=2026)
            self.assertEqual(res_bad_c.selected_candidate, "UNSUPPORTED", "Non-substrate PNP collector MUST fail closed!")
            self.assertTrue(
                any("BJT_UNSUPPORTED_COLLECTOR_CONNECTION" in e for e in res_bad_c.unsupported_devices),
                f"Expected BJT_UNSUPPORTED_COLLECTOR_CONNECTION, got: {res_bad_c.unsupported_devices}",
            )

        # Negative control 3: swapped (E, B, C) in CDL MUST fail project_verifier topology match!
        swapped_cdl = MINI_BANDGAP_CDL.replace("XQ_REF AVSS AVSS V1  pnp18a25 m=1", "XQ_REF AVSS V1 AVSS pnp18a25 m=1")
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            cdl_p = tdp / "swapped_bg.cdl"
            cdl_p.write_text(swapped_cdl, encoding="utf-8")
            plan_p = _make_valid_plan(cdl_p, "MINI_BG", tdp)
            lj_p = tdp / "bg.layout.json"
            self.bg_res.cell.save_json(lj_p)
            pv = verify_project(cdl_p, "MINI_BG", plan_p, lj_p, SMIC_PDK_PATH, mode="engineering")
            self.assertEqual(pv["status"], "FAIL", "Swapping BJT E and B in CDL MUST fail verify_project!")

    # ------------------------------------------------------------------
    # 6. Geometry-only tamper tests with intact IR records + direct CDL terminal check
    # ------------------------------------------------------------------
    def test_06_geometry_only_tampers_and_cdl_mos_terminal_edit_caught(self) -> None:
        # Tamper A: short two MOS gates with an M2 bridge (keeping IR device nets intact)
        c_bridge = copy.deepcopy(self.ota5_res.cell)
        g_vinp = next(d.terminals["G"] for d in c_bridge.devices if not d.is_dummy and d.nets.get("G") == "VINP")
        g_vinn = next(d.terminals["G"] for d in c_bridge.devices if not d.is_dummy and d.nets.get("G") == "VINN")
        c_bridge.add_rect(
            "M1",
            min(g_vinp[0], g_vinn[0]),
            min(g_vinp[1], g_vinn[1]),
            max(g_vinp[2], g_vinn[2]),
            max(g_vinp[3], g_vinn[3]),
            net="VINP",
            role="route",
        )
        with tempfile.TemporaryDirectory() as td:
            p_o = Path(td) / "ota5.cdl"
            p_o.write_text(OTA5_CDL, encoding="utf-8")
            ota_circ = parse_cdl_subckt(p_o, "OTA5")
        pa_bridge = audit_physical_equivalence(c_bridge, ota_circ, self.smic, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(pa_bridge.status, "FAIL", "Geometry-only MOS gate bridge MUST fail physical_audit!")

        # Tamper B: CDL-only MOS terminal net edit caught directly by audit_physical_equivalence
        edited_cdl = OTA5_CDL.replace("XM2 VOUT VINN NT AVSS", "XM2 VOUT VINP NT AVSS")
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "ota5_edited.cdl"
            p.write_text(edited_cdl, encoding="utf-8")
            circ_bad = parse_cdl_subckt(p, "OTA5")
        pa_cdl = audit_physical_equivalence(self.ota5_res.cell, circ_bad, self.smic, power_nets=("AVDD",), ground_nets=("AVSS",))
        self.assertEqual(pa_cdl.status, "FAIL", "CDL MOS terminal edit MUST fail physical_audit!")
        self.assertTrue(
            any(f.code == "MOS_TERMINAL_NET_MISMATCH" for f in pa_cdl.violations),
            f"Expected MOS_TERMINAL_NET_MISMATCH, got: {pa_cdl.violations}",
        )

    # ------------------------------------------------------------------
    # 7. GDS TEXT swap + Signoff provenance + BD_1 border DRC + MC/Corner + Freshness
    # ------------------------------------------------------------------
    def test_07_gds_text_swap_rebound_ledger_border_drc_mc_and_freshness(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            lj_p = tdp / "ota5.layout.json"
            self.ota5_res.cell.save_json(lj_p)
            gds_ref = tdp / "ota5_ref.gds"
            write_gds(self.ota5_res.cell, self.smic, gds_ref)

            svg_p = tdp / "ota5.svg"
            render_svg(self.ota5_res.cell, self.smic, svg_p)
            prev_sha = sha256_file(svg_p)
            rev_ev = {
                "visual_review": {"reviewer": "lead", "timestamp": "2026-12-30T10:00Z", "bound_layout_sha256": self.ota5_res.cell.sha256(), "preview_sha256": prev_sha, "status": "PASS"},
                "human_approval": {"reviewer": "pi", "timestamp": "2026-12-30T10:05Z", "bound_layout_sha256": self.ota5_res.cell.sha256(), "preview_sha256": prev_sha, "status": "PASS"},
            }

            # 7a: Swap GDS TEXT labels VINP <-> VINN (raw bytes, identical polygons!)
            raw = gds_ref.read_bytes()
            self.assertIn(b"VINP", raw)
            self.assertIn(b"VINN", raw)
            swapped = raw.replace(b"VINP", b"__TX__").replace(b"VINN", b"VINP").replace(b"__TX__", b"VINN")
            gds_swap = tdp / "ota5_swap.gds"
            gds_swap.write_bytes(swapped)

            gd = diff_gds_files(gds_ref, gds_swap, top_cell="OTA5", allow_windows=["none"])
            self.assertEqual(gd["status"], "FAIL", "Swapped GDS TEXT labels VINP/VINN MUST fail diff_gds_files!")
            self.assertTrue(gd["text_violations"], "text_violations MUST report swapped labels!")
            self.assertTrue(gd["added_texts"] and gd["removed_texts"])

            cdl_p = tdp / "ota5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")
            plan_p = _make_valid_plan(cdl_p, "OTA5", tdp, cell=self.ota5_res.cell)
            pv_swap = verify_project(
                cdl_p, "OTA5", plan_p, lj_p, SMIC_PDK_PATH,
                gds_path=gds_swap, preview_path=svg_p, mode="engineering",
            )
            self.assertEqual(pv_swap["status"], "FAIL")
            self.assertTrue(any("GDS_TEXT_LABEL_MISMATCH" in i for i in pv_swap["errors"]))

            # 7b: Signoff ledger WITHOUT run_manifest -> UNPROVEN_GDS_REBIND -> CANNOT reach PHYSICAL_VERIFICATION_PASS or TAPEOUT_READY
            reps_no_m = _write_clean_calibre_reports(tdp / "no_m", "OTA5", gds_ref, with_manifest=False)
            ledger_no_m = build_external_signoff_ledger(
                lj_p, "OTA5",
                drc_summary_path=reps_no_m["drc"], lvs_report_path=reps_no_m["lvs"],
                erc_summary_path=reps_no_m["erc"], antenna_summary_path=reps_no_m["ant"],
                density_summary_path=reps_no_m["dens"], pex_postsim_report_path=reps_no_m["pex"],
                gds_path=gds_ref, run_manifest_path=None,
            )
            self.assertEqual(ledger_no_m["gds_binding_source"], "caller_rebound_unverified")
            ver_no_m = verify_layout(
                self.ota5_res.cell, self.smic, visual_preview_path=str(svg_p), gds_path=str(gds_ref),
                external_signoff_override=ledger_no_m, visual_review_status="PASS", human_approval_status="PASS",
                review_signoff_evidence=rev_ev,
            )
            self.assertEqual(ver_no_m.verification_level, "FAIL", "Unproven GDS rebind MUST fail Gate 6 and block physical signoff!")
            self.assertTrue(
                any(v.code == "UNPROVEN_GDS_REBIND" for v in ver_no_m.gates["gate6_artifacts"].violations),
                f"Expected UNPROVEN_GDS_REBIND in gate6_artifacts, got: {ver_no_m.gates['gate6_artifacts'].violations}",
            )

            # 7c: Border-only BD_1 DRC (full_chip_clean=False) -> BLOCKED from TAPEOUT_READY without waiver
            reps_bd = _write_clean_calibre_reports(tdp / "bd", "OTA5", gds_ref, border_only_drc=True, with_manifest=True)
            ledger_bd = build_external_signoff_ledger(
                lj_p, "OTA5",
                drc_summary_path=reps_bd["drc"], lvs_report_path=reps_bd["lvs"],
                erc_summary_path=reps_bd["erc"], antenna_summary_path=reps_bd["ant"],
                density_summary_path=reps_bd["dens"], pex_postsim_report_path=reps_bd["pex"],
                gds_path=gds_ref, run_manifest_path=reps_bd["manifest"],
            )
            self.assertFalse(ledger_bd["drc_full_chip_clean"])
            ver_bd = verify_layout(
                self.ota5_res.cell, self.smic, visual_preview_path=str(svg_p), gds_path=str(gds_ref),
                external_signoff_override=ledger_bd, visual_review_status="PASS", human_approval_status="PASS",
                review_signoff_evidence=rev_ev,
            )
            self.assertEqual(ver_bd.verification_level, "PHYSICAL_VERIFICATION_PASS", "Block-border BD_1 without waiver MUST NOT reach TAPEOUT_READY!")

            # 7d: Summary-only postsim (missing corner_results/netlist_sha) -> BLOCKED from TAPEOUT_READY
            reps_sum = _write_clean_calibre_reports(tdp / "sum", "OTA5", gds_ref, summary_only_postsim=True, with_manifest=True)
            ledger_sum = build_external_signoff_ledger(
                lj_p, "OTA5",
                drc_summary_path=reps_sum["drc"], lvs_report_path=reps_sum["lvs"],
                erc_summary_path=reps_sum["erc"], antenna_summary_path=reps_sum["ant"],
                density_summary_path=reps_sum["dens"], pex_postsim_report_path=reps_sum["pex"],
                gds_path=gds_ref, run_manifest_path=reps_sum["manifest"],
            )
            ver_sum = verify_layout(
                self.ota5_res.cell, self.smic, visual_preview_path=str(svg_p), gds_path=str(gds_ref),
                external_signoff_override=ledger_sum, visual_review_status="PASS", human_approval_status="PASS",
                review_signoff_evidence=rev_ev,
            )
            self.assertNotEqual(ver_sum.verification_level, "TAPEOUT_READY")
            self.assertEqual(ver_sum.verification_level, "FAIL")
            self.assertTrue(
                any(v.code == "UNSUPPORTED_SIGNOFF_CLAIM" for v in ver_sum.gates["gate6_artifacts"].violations),
                f"Expected UNSUPPORTED_SIGNOFF_CLAIM on summary-only postsim, got: {ver_sum.gates['gate6_artifacts'].violations}",
            )

            # 7e: Positive control — full manifest + full-chip clean DRC + multi-corner/MC 0-fail postsim -> TAPEOUT_READY!
            reps_ok = _write_clean_calibre_reports(tdp / "ok", "OTA5", gds_ref, with_manifest=True)
            ledger_ok = build_external_signoff_ledger(
                lj_p, "OTA5",
                drc_summary_path=reps_ok["drc"], lvs_report_path=reps_ok["lvs"],
                erc_summary_path=reps_ok["erc"], antenna_summary_path=reps_ok["ant"],
                density_summary_path=reps_ok["dens"], pex_postsim_report_path=reps_ok["pex"],
                gds_path=gds_ref, run_manifest_path=reps_ok["manifest"],
            )
            ver_ok = verify_layout(
                self.ota5_res.cell, self.smic, visual_preview_path=str(svg_p), gds_path=str(gds_ref),
                external_signoff_override=ledger_ok, visual_review_status="PASS", human_approval_status="PASS",
                review_signoff_evidence=rev_ev,
            )
            self.assertEqual(ver_ok.verification_level, "TAPEOUT_READY")

            # 7f: verify_report_freshness MUST reject unbound GDS!
            rep_json = tdp / "report.json"
            rep_no_gds = verify_layout(self.ota5_res.cell, self.smic)
            rep_json.write_text(json.dumps(rep_no_gds.to_dict(), indent=2), encoding="utf-8")
            fresh_ok, fresh_reasons = verify_report_freshness(rep_json, lj_p, gds_path=gds_ref)
            self.assertFalse(fresh_ok)
            self.assertTrue(any("UNBOUND_GDS" in r for r in fresh_reasons))

    # ------------------------------------------------------------------
    # 8. 5-T OTA autonomous diff symmetry + output isolation + --intent enforcement
    # ------------------------------------------------------------------
    def test_08_ota5_autonomous_symmetry_vout_isolation_and_cli_intent_enforcement(self) -> None:
        r = self.ota5_res
        # Pure-graph output detection + AV pairs + unconditional diff_pair registration
        self.assertEqual(r.topology.net_constraints["VOUT"].role, "output")
        self.assertGreaterEqual(len(r.topology.aggressor_victim_pairs), 2)
        self.assertTrue(
            any({dp.net_p, dp.net_n} == {"VINP", "VINN"} for dp in r.cell.diff_pairs),
            f"VINP/VINN MUST be unconditionally registered in cell.diff_pairs! Got: {r.cell.diff_pairs}",
        )
        # Autonomous 2D quad diff pair solves 8.3% mismatch -> <= 5% (0.0%) under original strict rule!
        self.assertEqual(r.strict_report.verification_level, "INTERNAL_CHECK_PASS")
        self.assertEqual(r.physical_audit.status, "PASS")
        self.assertEqual(r.geometry_audit.status, "PASS")
        self.assertEqual(r.resistive_audit.status, "PASS")
        d2_txt = r.strict_report.quality_breakdown["2_matching_and_diff_symmetry"]["detail"]
        self.assertIn("diff_dL=0.0%", d2_txt, f"Expected exact 0.0% diff mismatch on OTA5, got: {d2_txt}")

        # VOUT isolated on opposite side from VINP/VINN (>=70% of cell width even after 32% area compaction!)
        pm = {p.name: p for p in r.cell.pins}
        cell_w = r.cell.bbox(include_pr_boundary=True).width
        d_vp = math.hypot(pm["VOUT"].cx - pm["VINP"].cx, pm["VOUT"].cy - pm["VINP"].cy)
        d_vn = math.hypot(pm["VOUT"].cx - pm["VINN"].cx, pm["VOUT"].cy - pm["VINN"].cy)
        self.assertLess(pm["VINP"].cx, 0.0)
        self.assertGreater(pm["VOUT"].cx, 0.0)
        self.assertGreaterEqual(min(d_vp, d_vn), max(13.5, 0.70 * cell_w))

        # CLI --intent enforcement WITHOUT --plan: impossible 0.001 fF budget MUST fail with non-zero exit!
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            cdl_p = tdp / "ota5.cdl"
            cdl_p.write_text(OTA5_CDL, encoding="utf-8")
            intent_p = tdp / "impossible_intent.json"
            intent_p.write_text(
                json.dumps({"budgets": [{"net": "VOUT", "max_total_c_ff": 0.001, "max_r_ohm": 0.001}]}),
                encoding="utf-8",
            )
            proc = subprocess.run(
                [
                    sys.executable, str(ROOT / "scripts" / "auto_synthesize.py"),
                    "--cdl", str(cdl_p), "--cell", "OTA5", "--pdk", "smic18mmrf",
                    "--mode", "engineering", "--intent", str(intent_p),
                    "--sa-iters", "40", "--out-dir", str(tdp / "out"),
                ],
                capture_output=True, text=True, cwd=str(ROOT), timeout=120,
            )
            self.assertNotEqual(
                proc.returncode, 0,
                f"Impossible --intent budget without --plan MUST exit non-zero! stdout={proc.stdout}\nstderr={proc.stderr}",
            )

    # ------------------------------------------------------------------
    # 9. SKILL.md imports valid + scripts/render_layout.py deterministic 1st & 2nd run
    # ------------------------------------------------------------------
    def test_09_skill_imports_valid_and_render_layout_deterministic(self) -> None:
        # Check every `from als... import ...` snippet in builder SKILL.md actually imports cleanly!
        skill_txt = (ROOT / "skills" / "analog-layout-builder" / "SKILL.md").read_text(encoding="utf-8")
        self.assertNotIn("add_mos_array", skill_txt)
        self.assertNotIn("place_mim_cap_array", skill_txt)
        import re as _re
        blocks = _re.findall(r"```python\n(.*?)```", skill_txt, flags=_re.S)
        self.assertTrue(blocks, "SKILL.md must include a python import block")
        ns: dict = {}
        exec(blocks[0], ns)
        self.assertIn("place_binary_cap_array", ns)
        self.assertIn("place_abba_pair", ns)

        # scripts/render_layout.py MUST produce identical PASS banner on run 1 (file absent) and run 2 (file exists)
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            lj_p = tdp / "ota5.layout.json"
            self.ota5_res.cell.save_json(lj_p)
            png_p = tdp / "preview.png"
            cmd = [
                sys.executable, str(ROOT / "scripts" / "render_layout.py"),
                "--layout", str(lj_p), "--pdk", str(SMIC_PDK_PATH), "--out", str(png_p),
                "--overlay-diagnostics",
            ]
            r1 = subprocess.run(cmd, capture_output=True, text=True, cwd=str(ROOT), timeout=60)
            self.assertEqual(r1.returncode, 0, f"Run 1 failed: {r1.stderr}")
            self.assertIn("verification=INTERNAL_CHECK_PASS", r1.stdout, f"Run 1 must NOT fail when png absent! stdout={r1.stdout}")
            b1 = png_p.read_bytes()
            r2 = subprocess.run(cmd, capture_output=True, text=True, cwd=str(ROOT), timeout=60)
            self.assertEqual(r2.returncode, 0, f"Run 2 failed: {r2.stderr}")
            self.assertIn("verification=INTERNAL_CHECK_PASS", r2.stdout)
            b2 = png_p.read_bytes()
            self.assertEqual(b1, b2, "Run 1 (file absent) and Run 2 (file exists) rendered PNGs must be byte-identical!")


if __name__ == "__main__":
    unittest.main()
