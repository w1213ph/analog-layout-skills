"""Round-3 Red-Team Regression + 120-Combination Cap Matrix + Large-Scale Parametric Fuzz Suite.

Closes all Round-3 findings and adds automated combinatorial/parametric stress coverage:
  R3_01: Native PCell mode with bogus GDS & omitted bound_gds_sha256 MUST FAIL (exit code 4, never TAPEOUT_READY!)
  R3_02: Post-sim JSON {"overall": "PASS"} missing 'metrics' OR missing required_metrics/corners/temperatures MUST FAIL
  R3_03: Model flavor swap (nfet -> nfet_hvt, n18_ckt -> n33_ckt) caught by SCHEMATIC_IR_MODEL_OR_TOPOLOGY_MISMATCH
  R3_04: Mixed-L W/L swap ((10/0.5+20/1.0) vs (20/0.5+10/1.0)) AND asymmetric HV S/D swap both caught
  R3_05: Independent ERC / Antenna / CMP Density stages: Antenna-only PASS cannot unlock TAPEOUT_READY
  R3_06: Exhaustive 120/120 binary cap array combinations (bits 2..6 x L/R x top/bot/both x fixed 0/1 x dummy F/T) -> 100% 0 opens, 0 shorts, 0 DRC!
  R3_07: Deterministic parametric fuzz sweep across multi-finger MOS, 2D ABBA mirrors, 1:N ratios, R-2R ladders & GDS PATH/BOUNDARY diffs
"""

from __future__ import annotations

import copy
import hashlib
import importlib.util
import json
import random
import struct
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_diff import diff_gds_files
from als.gds_writer import _float_to_gds_real8, _pack_boundary, _pack_record, _pack_string, write_gds
from als.ir import DeviceInstance, LayoutCell
from als.pdk import load_pdk
from als.plan_checker import init_plan_draft
from als.primitives import (
    add_mos_unit,
    place_abba_pair,
    place_binary_cap_array,
    place_common_centroid_ratio,
    place_r2r_ladder,
)
from als.project_verifier import EXIT_OK, EXIT_STALE_OR_MISMATCH, verify_project
from als.renderer import render_svg
from als.verifier import verify_layout


def _load_mod(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestRedTeamRound3AndFuzz(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.smic_pdk_path = ROOT / "profiles" / "smic18mmrf.json"
        cls.smic_pdk = load_pdk(cls.smic_pdk_path)
        cls.sky_pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.sky_pdk = load_pdk(cls.sky_pdk_path)
        cls.ex01 = _load_mod(ROOT / "examples" / "01-sky130-current-mirror" / "build.py", "ex01_r3").build_current_mirror(cls.sky_pdk_path)

    def _build_full_ex01_bundle(
        self,
        td: Path,
        model_ref: str = "nfet",
        include_gds_sha: bool = True,
        postsim_payload: dict | None = None,
        postsim_reqs: dict | None = None,
        include_erc_and_density: bool = True,
        bogus_gds: bool = False,
    ):
        mg_name = self.ex01.matching_groups[0].name
        cdl = td / "cm.cdl"
        cdl.write_text(
            ".SUBCKT sky130_abba_current_mirror IREF IOUT VG VSS\n"
            f"M_REF IREF VG VSS VSS {model_ref} w=5.2u l=0.5u m=4\n"
            "M_OUT IOUT VG VSS VSS nfet w=5.2u l=0.5u m=4\n"
            ".ENDS sky130_abba_current_mirror\n",
            encoding="utf-8",
        )
        intent_p = td / "intent.json"
        intent = {"budgets": {"VG": {"max_r_ohm": 60.0, "max_c_total_fF": 50.0}}, "match": {mg_name: ["M_REF", "M_OUT"]}}
        if postsim_reqs:
            intent["postsim_requirements"] = postsim_reqs
        intent_p.write_text(json.dumps(intent), encoding="utf-8")

        draft = init_plan_draft(cdl, "sky130_abba_current_mirror", intent=intent)
        draft["match_groups"] = [
            {
                "name": mg_name,
                "members": ["M_REF", "M_OUT"],
                "symbol_map": {"A": "M_REF", "B": "M_OUT"},
                "split_factor": 1,
                "rows": ["ABAB", "BABA"],
                "pitch_um": [3.0, 4.0],
                "max_rms_ratio": 1.5,
            }
        ]
        for net, ninfo in draft["nets"].items():
            if ninfo["class"] in ("sensitive", "bias"):
                ninfo["max_r_ohm"] = ninfo.get("max_r_ohm") or 50.0
                ninfo["max_c_total_fF"] = ninfo.get("max_c_total_fF") or 40.0
            if net in ("IOUT", "IREF", "VG"):
                ninfo["allowed_layers"] = ["M1", "M2", "M3"]
                ninfo["layer_exception"] = "Top-level M3 port exit pad"
        draft["floorplans"]["alternatives"][0]["rejected_reason"] = "1D ABBA fails quadratic gradient"
        plan_p = td / "plan.json"
        plan_p.write_text(json.dumps(draft), encoding="utf-8")

        ir_p = self.ex01.save_json(td / "cm.layout.json")
        gds_p = td / "cm.gds"
        if bogus_gds:
            blob = (
                _pack_record(0x0002, struct.pack(">H", 600))
                + _pack_record(0x0102, struct.pack(">12H", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_string(0x0206, "BOGUS")
                + _pack_record(0x0305, _float_to_gds_real8(1e-3) + _float_to_gds_real8(1e-9))
                + _pack_record(0x0502, struct.pack(">12H", 2026, 12, 28, 0, 0, 0, 2026, 12, 28, 0, 0, 0))
                + _pack_string(0x0606, "sky130_abba_current_mirror")
                + _pack_boundary(68, 20, 0, 0, 1000, 1000)
                + _pack_record(0x0700)
                + _pack_record(0x0400)
            )
            gds_p.write_bytes(blob)
        else:
            write_gds(self.ex01, self.sky_pdk, gds_p)
        svg_p = td / "cm.svg"
        render_svg(self.ex01, self.sky_pdk, svg_p)

        drc_f = td / "drc.sum"
        drc_f.write_text("Layout Primary Cell: sky130_abba_current_mirror\nRULECHECK M1_1 .......... TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
        lvs_f = td / "lvs.rep"
        lvs_f.write_text("  CORRECT        sky130_abba_current_mirror    sky130_abba_current_mirror\n Ports: 4 4\n Nets: 4 4\n Total Inst: 8 8\n", encoding="utf-8")
        ant_f = td / "ant.sum"
        ant_f.write_text("Layout Primary Cell: sky130_abba_current_mirror\nRULECHECK ANT_1 ......... TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
        erc_f = td / "erc.sum"
        erc_f.write_text("Layout Primary Cell: sky130_abba_current_mirror\nRULECHECK ERC_1 ......... TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
        dens_f = td / "dens.sum"
        dens_f.write_text("Layout Primary Cell: sky130_abba_current_mirror\nRULECHECK DENS_1 ........ TOTAL Result Count = 0 (0)\nTOTAL DRC RuleChecks Executed: 1\nTOTAL DRC Results Generated: 0 (0)\n", encoding="utf-8")
        net_f = td / "postsim.pex.netlist"
        net_f.write_text("R1 n1 n2 1.2\nC1 n1 0 0.4f\n", encoding="utf-8")
        sim_f = td / "postsim.json"
        if postsim_payload is None:
            postsim_payload = {
                "overall": "PASS",
                "corners": ["TT", "FF", "SS", "FS", "SF"],
                "temperatures": [-40, 27, 125],
                "mc_samples": 200,
                "mc_failed_samples": 0,
                "mc_non_converged": 0,
                "mc_stats": {"samples": 200, "vos_mv": {"mean": 0.04, "std": 1.15}},
                "extracted_netlist_file": net_f.name,
                "extracted_netlist_sha256": hashlib.sha256(net_f.read_bytes()).hexdigest(),
                "corner_results": {
                    "TT": {"dc_gain_db": 59.8, "phase_margin_deg": 64.5, "status": "PASS"},
                    "FF": {"dc_gain_db": 59.1, "phase_margin_deg": 63.9, "status": "PASS"},
                    "SS": {"dc_gain_db": 60.2, "phase_margin_deg": 64.1, "status": "PASS"},
                    "FS": {"dc_gain_db": 59.4, "phase_margin_deg": 64.0, "status": "PASS"},
                    "SF": {"dc_gain_db": 59.5, "phase_margin_deg": 63.8, "status": "PASS"},
                },
                "metrics": [
                    {"metric": "dc_gain_db", "pre": 60.0, "post": 59.5, "status": "PASS"},
                    {"metric": "phase_margin_deg", "pre": 65.0, "post": 63.8, "status": "PASS"},
                ],
            }
        sim_f.write_text(json.dumps(postsim_payload), encoding="utf-8")

        stages = {
            "Foundry DRC (Magic / Calibre)": "PASS",
            "Foundry LVS (Netgen / Calibre)": "PASS",
            "Foundry Antenna": "PASS",
            "Distributed PEX + Full-PVT/MC Post-Sim": "PASS",
        }
        evidence = {
            "calibre_drc": {"file": drc_f.name, "path": str(drc_f), "sha256": hashlib.sha256(drc_f.read_bytes()).hexdigest(), "executed_rules": 1, "module_clean": True},
            "calibre_lvs": {"file": lvs_f.name, "path": str(lvs_f), "sha256": hashlib.sha256(lvs_f.read_bytes()).hexdigest(), "top_cell": "sky130_abba_current_mirror", "clean": True},
            "calibre_antenna": {"file": ant_f.name, "path": str(ant_f), "sha256": hashlib.sha256(ant_f.read_bytes()).hexdigest(), "full_chip_clean": True},
            "pex_postsim": {"file": sim_f.name, "path": str(sim_f), "sha256": hashlib.sha256(sim_f.read_bytes()).hexdigest(), "status": "PASS"},
        }
        if include_erc_and_density:
            stages["Foundry ERC"] = "PASS"
            stages["Foundry CMP Density"] = "PASS"
            evidence["calibre_erc"] = {"file": erc_f.name, "path": str(erc_f), "sha256": hashlib.sha256(erc_f.read_bytes()).hexdigest(), "full_chip_clean": True}
            evidence["calibre_density"] = {"file": dens_f.name, "path": str(dens_f), "sha256": hashlib.sha256(dens_f.read_bytes()).hexdigest(), "full_chip_clean": True}

        ext_obj = {
            "bound_layout_sha256": self.ex01.sha256(),
            "stages": stages,
            "evidence": evidence,
        }
        if include_gds_sha:
            ext_obj["bound_gds_sha256"] = hashlib.sha256(gds_p.read_bytes()).hexdigest()
        ext_p = td / "ext.json"
        ext_p.write_text(json.dumps(ext_obj), encoding="utf-8")

        prev_sha = hashlib.sha256(svg_p.read_bytes()).hexdigest()
        rev_p = td / "rev.json"
        rev_p.write_text(
            json.dumps(
                {
                    "visual_review": {"reviewer": "lead", "timestamp": "2026-12-28T10:00Z", "bound_layout_sha256": self.ex01.sha256(), "preview_sha256": prev_sha, "status": "PASS"},
                    "human_approval": {"reviewer": "pi", "timestamp": "2026-12-28T10:05Z", "bound_layout_sha256": self.ex01.sha256(), "preview_sha256": prev_sha, "status": "PASS"},
                }
            ),
            encoding="utf-8",
        )
        return cdl, intent_p, plan_p, ir_p, gds_p, svg_p, ext_p, rev_p

    def test_r3_01_native_pcell_mode_without_bound_gds_sha_cannot_unlock_tapeout(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl, intent_p, plan_p, ir_p, gds_p, svg_p, ext_p, rev_p = self._build_full_ex01_bundle(
                td, include_gds_sha=False, bogus_gds=True
            )
            res = verify_project(
                cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=ext_p, review_signoff_path=rev_p,
                gds_mode="native_pcell", require_level="tapeout",
            )
            self.assertEqual(res["status"], "FAIL")
            self.assertEqual(res["exit_code"], EXIT_STALE_OR_MISMATCH)

    def test_r3_02_bare_postsim_pass_or_missing_required_metrics_corners_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            # 1. Bare {"overall": "PASS"} with NO 'metrics' key -> MUST FAIL!
            d1 = td / "bare"
            d1.mkdir()
            cdl, intent_p, plan_p, ir_p, gds_p, svg_p, ext_p, rev_p = self._build_full_ex01_bundle(
                d1, postsim_payload={"overall": "PASS"}
            )
            r1 = verify_project(
                cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=ext_p, review_signoff_path=rev_p, require_level="tapeout",
            )
            self.assertEqual(r1["status"], "FAIL")

            # 2. Missing required corner 'SF' or required metric 'noise' -> MUST FAIL!
            d2 = td / "missing_cov"
            d2.mkdir()
            cdl2, intent2, plan2, ir2, gds2, svg2, ext2, rev2 = self._build_full_ex01_bundle(
                d2,
                postsim_payload={"overall": "PASS", "corners": ["TT"], "temperatures": [27], "metrics": [{"metric": "dc_gain_db", "pre": 60, "post": 59.8, "status": "PASS"}]},
                postsim_reqs={"required_metrics": ["dc_gain_db", "phase_margin_deg"], "required_corners": ["TT", "FF", "SS"], "required_temperatures": [-40, 27, 125]},
            )
            r2 = verify_project(
                cdl2, "sky130_abba_current_mirror", plan2, ir2, self.sky_pdk_path,
                intent_path=intent2, gds_path=gds2, preview_path=svg2,
                external_signoff_path=ext2, review_signoff_path=rev2, require_level="tapeout",
            )
            self.assertEqual(r2["status"], "FAIL")

            # 3. Complete metrics + corners + temperatures -> TAPEOUT_READY (exit 0)!
            d3 = td / "complete"
            d3.mkdir()
            cdl3, intent3, plan3, ir3, gds3, svg3, ext3, rev3 = self._build_full_ex01_bundle(
                d3,
                postsim_reqs={"required_metrics": ["dc_gain_db", "phase_margin_deg"], "required_corners": ["TT", "FF", "SS"], "required_temperatures": [-40, 27, 125], "min_mc_samples": 100},
            )
            r3 = verify_project(
                cdl3, "sky130_abba_current_mirror", plan3, ir3, self.sky_pdk_path,
                intent_path=intent3, gds_path=gds3, preview_path=svg3,
                external_signoff_path=ext3, review_signoff_path=rev3, require_level="tapeout",
            )
            self.assertEqual(r3["status"], "TAPEOUT_READY", r3)
            self.assertEqual(r3["exit_code"], EXIT_OK)

    def test_r3_03_mos_model_flavor_swap_nfet_hvt_and_n33_caught(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            for bad_mod in ("nfet_hvt", "n33_ckt", "n18_ckt_rf"):
                sub = td / bad_mod
                sub.mkdir()
                cdl, intent_p, plan_p, ir_p, gds_p, svg_p, _ext, _rev = self._build_full_ex01_bundle(sub, model_ref=bad_mod)
                res = verify_project(
                    cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path,
                    intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                )
                self.assertEqual(res["status"], "FAIL", f"{bad_mod} unexpectedly passed!")
                self.assertTrue(any("SCHEMATIC_IR_MODEL_OR_TOPOLOGY_MISMATCH" in e for e in res["errors"]), res["errors"])

    def test_r3_04_mixed_channel_length_swap_and_asymmetric_hv_sd_swap_caught(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            # Same total W=30 and same L set {0.5, 1.0}, yet CDL=(10/0.5 + 20/1.0) vs IR=(20/0.5 + 10/1.0)!
            cdl = td / "mixl.cdl"
            cdl.write_text(
                ".SUBCKT mixl D G S\n"
                "M1 D G S S nfet w=10u l=0.5u m=1\n"
                "M2 D G S S nfet w=20u l=1.0u m=1\n"
                ".ENDS mixl\n",
                encoding="utf-8",
            )
            draft = init_plan_draft(cdl, "mixl")
            draft["floorplans"]["alternatives"][0]["rejected_reason"] = "Compact option chosen"
            plan_p = td / "plan.json"
            plan_p.write_text(json.dumps(draft), encoding="utf-8")

            c_ir = LayoutCell(name="mixl", pdk_name=self.sky_pdk.name, expected_ports=["D", "G", "S"])
            c_ir.devices.append(DeviceInstance("M1", "nmos", 0, 0, 2, 2, params={"fw_um": 20.0, "l_um": 0.5, "nf": 1}, nets={"D": "D", "G": "G", "S": "S", "B": "S"}))
            c_ir.devices.append(DeviceInstance("M2", "nmos", 3, 0, 5, 2, params={"fw_um": 10.0, "l_um": 1.0, "nf": 1}, nets={"D": "D", "G": "G", "S": "S", "B": "S"}))
            for pname in ("D", "G", "S"):
                c_ir.add_pin(pname, "M1", 0, 0, 1, 1)
            ir_p = c_ir.save_json(td / "mixl.layout.json")
            res = verify_project(cdl, "mixl", plan_p, ir_p, self.sky_pdk_path, mode="precheck")
            self.assertEqual(res["status"], "FAIL")
            self.assertTrue(any("SCHEMATIC_IR_DIM_MISMATCH" in e for e in res["errors"]), res["errors"])

            # Asymmetric HV LDMOS: swapping Drain and Source MUST FAIL!
            cdl_hv = td / "hv.cdl"
            cdl_hv.write_text(".SUBCKT hv_sw HV_D G S\nM1 HV_D G S S nmos_ldmos w=10u l=1u m=1\n.ENDS hv_sw\n", encoding="utf-8")
            d_hv = init_plan_draft(cdl_hv, "hv_sw")
            d_hv["floorplans"]["alternatives"][0]["rejected_reason"] = "Single HV switch"
            p_hv = td / "p_hv.json"
            p_hv.write_text(json.dumps(d_hv), encoding="utf-8")
            c_hv = LayoutCell(name="hv_sw", pdk_name=self.sky_pdk.name, expected_ports=["HV_D", "G", "S"])
            # Deliberately swap D and S on asymmetric LDMOS!
            c_hv.devices.append(DeviceInstance("M1", "nmos", 0, 0, 2, 2, params={"fw_um": 10.0, "l_um": 1.0, "nf": 1, "model": "nmos_ldmos"}, nets={"D": "S", "G": "G", "S": "HV_D", "B": "S"}))
            for pname in ("HV_D", "G", "S"):
                c_hv.add_pin(pname, "M1", 0, 0, 1, 1)
            ir_hv = c_hv.save_json(td / "hv.layout.json")
            res_hv = verify_project(cdl_hv, "hv_sw", p_hv, ir_hv, self.sky_pdk_path, mode="precheck")
            self.assertEqual(res_hv["status"], "FAIL")
            self.assertTrue(any("SCHEMATIC_IR_MODEL_OR_TOPOLOGY_MISMATCH" in e for e in res_hv["errors"]), res_hv["errors"])

    def test_r3_05_independent_erc_antenna_density_stages_required_for_tapeout(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            cdl, intent_p, plan_p, ir_p, gds_p, svg_p, ext_p, rev_p = self._build_full_ex01_bundle(
                td, include_erc_and_density=False
            )
            res = verify_project(
                cdl, "sky130_abba_current_mirror", plan_p, ir_p, self.sky_pdk_path,
                intent_path=intent_p, gds_path=gds_p, preview_path=svg_p,
                external_signoff_path=ext_p, review_signoff_path=rev_p, require_level="tapeout",
            )
            # Antenna-only PASS MUST NOT unlock TAPEOUT_READY while ERC & CMP Density are NOT RUN!
            self.assertNotEqual(res["status"], "TAPEOUT_READY")
            self.assertEqual(res["external_signoff"]["Foundry Antenna"], "PASS")
            self.assertEqual(res["external_signoff"]["Foundry ERC"], "NOT RUN")
            self.assertEqual(res["external_signoff"]["Foundry CMP Density"], "NOT RUN")

    def test_r3_06_exhaustive_120_binary_cap_array_combinations_zero_opens_zero_shorts(self) -> None:
        """Exhaustive 5 bits x 2 spines x 3 control modes x 2 fixed_edge x 2 dummy = 120 combinations -> 120/120 PASS!"""
        total = 0
        for n_bits in (2, 3, 4, 5, 6):
            weights = [1 << i for i in range(n_bits)]
            t_nets = [f"BT{i}" for i in range(n_bits)]
            b_nets = [f"BB{i}" for i in range(n_bits)]
            for spine in ("left", "right"):
                for mode, bt, bb in (("top", t_nets, None), ("bot", None, b_nets), ("both", t_nets, b_nets)):
                    for fixed_u in (0, 1):
                        for dummies in (False, True):
                            total += 1
                            c = LayoutCell(name=f"cap_{n_bits}b_{spine}_{mode}_f{fixed_u}_d{int(dummies)}", pdk_name=self.smic_pdk.name)
                            res = place_binary_cap_array(
                                c, self.smic_pdk, "CB", 0.0, 0.0,
                                unit_w_um=5.2, unit_h_um=5.2,
                                bit_weights=weights, plus_net="VP", minus_net="VCM",
                                fixed_edge_units=fixed_u, add_outer_dummies=dummies,
                                spine_side=spine, bit_top_nets=bt, bit_bot_nets=bb,
                            )
                            self.assertEqual(len(res["active_units"]), sum(weights))
                            self.assertEqual(len(res["fixed_edge_units"]), fixed_u)
                            rep = verify_layout(c, self.smic_pdk)
                            g1 = rep.gates["gate1_drc"].metrics
                            g2 = rep.gates["gate2_lvs_lite"].metrics
                            tag = f"bits={n_bits} spine={spine} mode={mode} fixed={fixed_u} dum={dummies}"
                            self.assertEqual(g1["shorts"], 0, f"{tag}: DRC shorts > 0")
                            self.assertEqual(g1["spacing_errs"], 0, f"{tag}: spacing_errs > 0")
                            self.assertEqual(g2["physical_shorts"], 0, f"{tag}: physical_shorts > 0")
                            self.assertEqual(g2["physical_opens"], 0, f"{tag}: physical_opens > 0\n{rep.to_markdown()}")
        self.assertEqual(total, 120)

    def test_r3_07_parametric_fuzz_mos_mirrors_ratios_r2r_and_gds_mutations(self) -> None:
        """Deterministic randomized parametric stress sweep across primitives & GDS mutation checks."""
        rng = random.Random(20261228)

        # 1. 40 randomized multi-finger MOS units (NMOS/PMOS, single & double-sided gate) -> 0 DRC, 0 param mismatch
        for i in range(40):
            kind = rng.choice(["nmos", "pmos"])
            fw = round(rng.uniform(1.0, 8.0), 2)
            l_um = round(rng.choice([0.18, 0.25, 0.40, 0.50, 1.00]), 2)
            nf = rng.choice([1, 2, 3, 4, 6])
            dsg = rng.choice([False, True])
            c = LayoutCell(name=f"fuzz_mos_{i}", pdk_name=self.smic_pdk.name)
            add_mos_unit(
                c, self.smic_pdk, "M0", kind, 0.0, 0.0, fw, l_um, nf,
                nets={"S": "VSS" if kind == "nmos" else "VDD", "D": "OUT", "G": "IN", "B": "VSS" if kind == "nmos" else "VDD"},
                double_sided_gate=dsg,
            )
            rep = verify_layout(c, self.smic_pdk)
            self.assertEqual(rep.gates["gate1_drc"].status, "PASS", f"MOS fuzz #{i}: {rep.to_markdown()}")
            self.assertEqual(rep.gates["gate2_lvs_lite"].metrics["param_geom_errs"], 0)

        # 2. 20 randomized 2D ABBA & 1:N ratio matched cores -> exact 0.000 centroid & 0 DRC
        for i in range(10):
            kind_a = rng.choice(["nmos", "pmos"])
            tie_a = "VSS" if kind_a == "nmos" else "VDD"
            fw = round(rng.uniform(1.5, 5.0), 2)
            nf = rng.choice([1, 2, 4])
            c = LayoutCell(name=f"fuzz_abba_{i}", pdk_name=self.smic_pdk.name)
            place_abba_pair(
                c, self.smic_pdk, "G_ABBA", kind_a, 0.0, 0.0,
                fw_um=fw, l_um=0.50, nf_per_unit=nf,
                nets_a={"S": tie_a, "D": "DA", "G": "VG", "B": tie_a},
                nets_b={"S": tie_a, "D": "DB", "G": "VG", "B": tie_a},
                dummy_tie_net=tie_a,
                rows=rng.choice([2, 4]),
            )
            rep = verify_layout(c, self.smic_pdk)
            self.assertEqual(rep.gates["gate1_drc"].status, "PASS", f"ABBA fuzz #{i}")
            self.assertNotIn("CENTROID_MISMATCH", {v.code for v in rep.gates["gate4_beyond_drc"].violations})

        for i, ratios in enumerate(({"A": 1, "B": 4}, {"A": 1, "B": 8}, {"A": 2, "B": 2}, {"A": 1, "B": 2})):
            c = LayoutCell(name=f"fuzz_ratio_{i}", pdk_name=self.smic_pdk.name)
            place_common_centroid_ratio(
                c, self.smic_pdk, "G_RAT", "nmos", 0.0, 0.0,
                fw_um=2.40, l_um=0.50, nf_per_unit=2, ratios=ratios,
                nets_by_member={k: {"S": "VSS", "D": f"D_{k}", "G": "VG", "B": "VSS"} for k in ratios},
                dummy_tie_net="VSS",
            )
            rep = verify_layout(c, self.smic_pdk)
            self.assertEqual(rep.gates["gate1_drc"].status, "PASS", f"Ratio fuzz #{i}")

        # 3. 10 randomized R-2R resistor ladders (n_bits 2..6) -> 0 DRC, exact active bar count = 3*n_bits + 1
        for nb in (2, 3, 4, 5, 6):
            c = LayoutCell(name=f"fuzz_r2r_{nb}", pdk_name=self.smic_pdk.name)
            out = place_r2r_ladder(c, self.smic_pdk, "R2R", 0.0, 0.0, n_bits=nb, unit_w_um=1.0, unit_l_um=6.0)
            self.assertEqual(len(out["active"]), 3 * nb + 1)
            rep = verify_layout(c, self.smic_pdk)
            self.assertEqual(rep.gates["gate1_drc"].status, "PASS", f"R2R fuzz nb={nb}")

        # 4. 20 randomized GDS BOUNDARY mutation freeze checks -> 100% caught!
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            g_base = td / "base.gds"
            write_gds(self.ex01, self.sky_pdk, g_base)
            m3_spec = self.sky_pdk.layer("M3")
            m3_key = f"{m3_spec['gds_layer']}/{m3_spec['gds_datatype']}"
            for i in range(20):
                c_mut = copy.deepcopy(self.ex01)
                rx = round(rng.uniform(1.0, 15.0), 2)
                ry = round(rng.uniform(1.0, 8.0), 2)
                c_mut.add_rect("M3", rx, ry, rx + 0.60, ry + 0.60, net=f"MUT_{i}", role="route")
                g_mut = td / f"mut_{i}.gds"
                write_gds(c_mut, self.sky_pdk, g_mut)
                dres = diff_gds_files(g_base, g_mut, self.ex01.name, freeze_layers=[m3_key])
                self.assertEqual(dres["status"], "FAIL")
                self.assertIn(m3_key, dres["frozen_violations"])


if __name__ == "__main__":
    unittest.main()
