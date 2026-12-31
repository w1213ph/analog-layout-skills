"""Fault-injection verification tests proving every geometric, connectivity, physical-risk, and staleness failure is caught."""

from __future__ import annotations

import copy
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from als.gds_writer import write_gds
from als.virtuoso_emitter import emit_virtuoso_skill
from als.ir import (
    ChainSymmetrySpec,
    CriticalNetBudget,
    DeviceInstance,
    InterfaceContract,
    ThermalSource,
    ViaArray,
)
from als.pdk import load_pdk
from als.primitives import (
    place_binary_cap_array,
    place_common_centroid_ratio,
    place_double_guard_ring,
    place_ldo_power_fet,
    place_r2r_ladder,
)
from als.renderer import render_layout, render_svg
from als.verifier import verify_layout, verify_report_freshness

sys.path.insert(0, str(ROOT / "examples" / "01-sky130-current-mirror"))
from build import build_current_mirror  # type: ignore  # noqa: E402


class TestAntiBombGates(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.pdk_path = ROOT / "profiles" / "sky130A_public.json"
        cls.pdk = load_pdk(cls.pdk_path)
        cls.clean_cm = build_current_mirror(cls.pdk_path)

    def _fresh_cm(self):
        return copy.deepcopy(self.clean_cm)

    def test_00_clean_baseline_reaches_internal_check_pass_not_tapeout_ready(self) -> None:
        cell = self._fresh_cm()
        with tempfile.TemporaryDirectory() as tmp:
            svg_p = Path(tmp) / "preview.svg"
            gds_p = Path(tmp) / "cell.gds"
            write_gds(cell, self.pdk, gds_p)
            render_svg(cell, self.pdk, svg_p)
            rep = verify_layout(cell, self.pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p))
            # Crucial P0 test: without external Foundry DRC/LVS/PEX, status MUST be INTERNAL_CHECK_PASS (never TAPEOUT_READY!)
            self.assertEqual(rep.verification_level, "INTERNAL_CHECK_PASS", rep.to_markdown())
            self.assertEqual(rep.beyond_drc_score, 100.0)
            self.assertEqual(rep.gates["gate6_artifacts"].status, "PASS")
            self.assertIn("gds_sha256", rep.artifact_hashes)
            self.assertIn("preview_sha256", rep.artifact_hashes)

    def test_01_three_tier_state_machine_progression(self) -> None:
        cell = self._fresh_cm()
        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            svg_p = td / "preview.svg"
            gds_p = td / "cell.gds"
            render_svg(cell, self.pdk, svg_p)
            write_gds(cell, self.pdk, gds_p)
            import hashlib, json
            prev_sha = hashlib.sha256(svg_p.read_bytes()).hexdigest()
            gds_sha = hashlib.sha256(gds_p.read_bytes()).hexdigest()

            # Write genuine on-disk Calibre DRC/LVS/Antenna + Post-Sim JSON evidence files!
            drc_f = td / "drc.sum"
            drc_f.write_text(
                f"Layout Primary Cell: {cell.name}\n"
                "RULECHECK M1_1 .......... TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed:   1\n"
                "TOTAL DRC Results Generated:     0 (0)\n",
                encoding="utf-8",
            )
            lvs_f = td / "lvs.rep"
            lvs_f.write_text(
                f"  CORRECT        {cell.name}    {cell.name}\n"
                " Ports: 4 4\n Nets: 4 4\n Total Inst: 8 8\n",
                encoding="utf-8",
            )
            ant_f = td / "ant.sum"
            ant_f.write_text(
                f"Layout Primary Cell: {cell.name}\n"
                "RULECHECK ANT_1 ......... TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed:   1\n"
                "TOTAL DRC Results Generated:     0 (0)\n",
                encoding="utf-8",
            )
            erc_f = td / "erc.sum"
            erc_f.write_text(
                f"Layout Primary Cell: {cell.name}\n"
                "RULECHECK ERC_1 ......... TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed:   1\n"
                "TOTAL DRC Results Generated:     0 (0)\n",
                encoding="utf-8",
            )
            dens_f = td / "density.sum"
            dens_f.write_text(
                f"Layout Primary Cell: {cell.name}\n"
                "RULECHECK DENS_1 ........ TOTAL Result Count = 0 (0)\n"
                "TOTAL DRC RuleChecks Executed:   1\n"
                "TOTAL DRC Results Generated:     0 (0)\n",
                encoding="utf-8",
            )
            net_f = td / "postsim.pex.netlist"
            net_f.write_text("R1 n1 n2 1.0\nC1 n1 0 0.5f\n", encoding="utf-8")
            sim_f = td / "postsim.json"
            sim_f.write_text(
                json.dumps(
                    {
                        "overall": "PASS",
                        "extracted_netlist_file": net_f.name,
                        "extracted_netlist_sha256": hashlib.sha256(net_f.read_bytes()).hexdigest(),
                        "corners": ["TT", "FF", "SS"],
                        "temperatures": [-40, 27, 125],
                        "corner_results": {
                            "TT": {"Gain": 19.8, "status": "PASS"},
                            "FF": {"Gain": 19.5, "status": "PASS"},
                            "SS": {"Gain": 20.1, "status": "PASS"},
                        },
                        "mc_samples": 100,
                        "mc_failed_samples": 0,
                        "mc_non_converged": 0,
                        "mc_stats": {"samples": 100, "mean": 19.8, "std": 0.25},
                        "metrics": [{"metric": "Gain", "pre": 20.0, "post": 19.8, "status": "PASS"}],
                    }
                ),
                encoding="utf-8",
            )

            drc_sha = hashlib.sha256(drc_f.read_bytes()).hexdigest()
            lvs_sha = hashlib.sha256(lvs_f.read_bytes()).hexdigest()
            ant_sha = hashlib.sha256(ant_f.read_bytes()).hexdigest()
            erc_sha = hashlib.sha256(erc_f.read_bytes()).hexdigest()
            dens_sha = hashlib.sha256(dens_f.read_bytes()).hexdigest()
            sim_sha = hashlib.sha256(sim_f.read_bytes()).hexdigest()

            # Bare manual PASS without cryptographic on-disk evidence MUST BE REJECTED!
            forged = {
                "bound_layout_sha256": cell.sha256(),
                "stages": {
                    "Foundry DRC (Magic / Calibre)": "PASS",
                    "Foundry LVS (Netgen / Calibre)": "PASS",
                },
            }
            rep_forged = verify_layout(cell, self.pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p), external_signoff_override=forged)
            self.assertEqual(rep_forged.verification_level, "FAIL")

            # Tier 2: Real on-disk SHA-256-verified Foundry DRC + LVS PASS -> PHYSICAL_VERIFICATION_PASS
            ext_drc_lvs = {
                "bound_layout_sha256": cell.sha256(),
                "bound_gds_sha256": gds_sha,
                "stages": {
                    "Foundry DRC (Magic / Calibre)": "PASS",
                    "Foundry LVS (Netgen / Calibre)": "PASS",
                },
                "evidence": {
                    "calibre_drc": {"file": drc_f.name, "path": str(drc_f), "sha256": drc_sha, "executed_rules": 1, "module_clean": True},
                    "calibre_lvs": {"file": lvs_f.name, "path": str(lvs_f), "sha256": lvs_sha, "top_cell": cell.name, "clean": True},
                },
            }
            rep2 = verify_layout(cell, self.pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p), external_signoff_override=ext_drc_lvs)
            self.assertEqual(rep2.verification_level, "PHYSICAL_VERIFICATION_PASS")

            # Tier 3: All 6 independent on-disk external reports + bound GDS + explicit status=="PASS" reviewer records -> TAPEOUT_READY
            ext_all = {
                "bound_layout_sha256": cell.sha256(),
                "bound_gds_sha256": gds_sha,
                "stages": {
                    "Foundry DRC (Magic / Calibre)": "PASS",
                    "Foundry LVS (Netgen / Calibre)": "PASS",
                    "Foundry ERC": "PASS",
                    "Foundry Antenna": "PASS",
                    "Foundry CMP Density": "PASS",
                    "Distributed PEX + Full-PVT/MC Post-Sim": "PASS",
                },
                "evidence": {
                    "calibre_drc": {"file": drc_f.name, "path": str(drc_f), "sha256": drc_sha, "executed_rules": 1, "module_clean": True},
                    "calibre_lvs": {"file": lvs_f.name, "path": str(lvs_f), "sha256": lvs_sha, "top_cell": cell.name, "clean": True},
                    "calibre_erc": {"file": erc_f.name, "path": str(erc_f), "sha256": erc_sha, "full_chip_clean": True},
                    "calibre_antenna": {"file": ant_f.name, "path": str(ant_f), "sha256": ant_sha, "full_chip_clean": True},
                    "calibre_density": {"file": dens_f.name, "path": str(dens_f), "sha256": dens_sha, "full_chip_clean": True},
                    "pex_postsim": {"file": sim_f.name, "path": str(sim_f), "sha256": sim_sha, "status": "PASS"},
                },
                "signoff_approvals": {
                    "visual_review": {"reviewer": "lead_eng", "timestamp": "2026-12-28T10:00Z", "bound_layout_sha256": cell.sha256(), "preview_sha256": prev_sha, "status": "PASS"},
                    "human_approval": {"reviewer": "pi_signoff", "timestamp": "2026-12-28T10:05Z", "bound_layout_sha256": cell.sha256(), "preview_sha256": prev_sha, "status": "PASS"},
                },
            }
            rep3 = verify_layout(
                cell,
                self.pdk,
                visual_preview_path=str(svg_p),
                gds_path=str(gds_p),
                external_signoff_override=ext_all,
                visual_review_status="PASS",
                human_approval_status="PASS",
            )
            self.assertEqual(rep3.verification_level, "TAPEOUT_READY")

            # Stale external signoff bound to wrong SHA must FAIL!
            ext_stale = {"bound_layout_sha256": "deadbeef" * 8, "stages": ext_all["stages"], "evidence": ext_all["evidence"]}
            rep_stale = verify_layout(cell, self.pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p), external_signoff_override=ext_stale)
            self.assertEqual(rep_stale.verification_level, "FAIL")
            codes = {v.code for v in rep_stale.gates["gate6_artifacts"].violations}
            self.assertIn("STALE_EXTERNAL_SIGNOFF", codes)

    def test_02_gate1_catches_metal_short_spacing_width_offgrid(self) -> None:
        cell = self._fresh_cm()
        cell.add_rect("M3", 8.0, 4.0, 14.0, 5.0, net="ROGUE_NET", role="route")
        cell.add_rect("M3", 25.0, 1.0, 29.0, 5.0, net="WIDE_A", role="route")
        cell.add_rect("M3", 29.34, 1.0, 30.0, 5.0, net="WIDE_B", role="route")  # gap=0.34 < wide 0.40
        cell.add_rect("M2", 25.0, 8.0, 28.0, 8.10, net="SKINNY", role="route")
        cell.add_rect("M4", 25.002, 10.0, 27.0, 11.0, net="OFFGRID_N", role="route")
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate1_drc"].violations}
        self.assertIn("SHORT", codes)
        self.assertIn("MIN_SPACING", codes)
        self.assertIn("MIN_WIDTH", codes)
        self.assertIn("OFF_GRID", codes)

    def test_03_gate1_catches_resistor_segl_pdk_trap(self) -> None:
        cell = self._fresh_cm()
        cell.devices.append(
            DeviceInstance(name="R_TRAP", kind="resistor", x0=0.0, y0=0.0, x1=1.0, y1=120.0, params={"w_um": 0.5, "seg_l_um": 115.0})
        )
        rep = verify_layout(cell, self.pdk)
        self.assertIn("PDK_DEVICE_TRAP", {v.code for v in rep.gates["gate1_drc"].violations})

    def test_04_gate2_geometric_lvs_catches_physical_open_broken_trace(self) -> None:
        """Delete the horizontal VG M2 bridge while keeping net='VG' labels -> MUST catch PHYSICAL_OPEN!"""
        cell = self._fresh_cm()
        cell.rects = [r for r in cell.rects if not (r.net == "VG" and r.layer == "M2" and r.max_dim > 2.0)]
        rep = verify_layout(cell, self.pdk)
        self.assertEqual(rep.gates["gate2_lvs_lite"].status, "FAIL")
        codes = {v.code for v in rep.gates["gate2_lvs_lite"].violations}
        self.assertIn("PHYSICAL_OPEN", codes)

    def test_05_gate2_geometric_lvs_catches_missing_via_and_physical_short(self) -> None:
        """Delete V2 via tying VG M2 trunk to VG M3 pin -> MUST catch PHYSICAL_OPEN; overlap IREF & IOUT -> PHYSICAL_SHORT."""
        cell_open = self._fresh_cm()
        cell_open.vias = [v for v in cell_open.vias if not (v.net == "VG" and v.via_type == "V2")]
        rep_open = verify_layout(cell_open, self.pdk)
        self.assertIn("PHYSICAL_OPEN", {v.code for v in rep_open.gates["gate2_lvs_lite"].violations})

        cell_short = self._fresh_cm()
        cell_short.add_rect("M3", 8.0, 9.5, 13.5, 10.0, net="IREF", role="route")  # bridges IREF, VG, IOUT on M3!
        rep_short = verify_layout(cell_short, self.pdk)
        self.assertIn("PHYSICAL_SHORT", {v.code for v in rep_short.gates["gate2_lvs_lite"].violations})

    def test_06_gate2_geometric_lvs_catches_disconnected_or_swapped_terminal(self) -> None:
        """Swap declared net on one active device gate terminal from VG to IOUT -> MUST catch TERMINAL_DISCONNECTED_OR_SWAPPED."""
        cell = self._fresh_cm()
        for d in cell.devices:
            if not d.is_dummy and d.nets.get("G") == "VG":
                d.nets["G"] = "IOUT"
                break
        rep = verify_layout(cell, self.pdk)
        self.assertIn("TERMINAL_DISCONNECTED_OR_SWAPPED", {v.code for v in rep.gates["gate2_lvs_lite"].violations})

    def test_07_gate2_catches_missing_extra_port_and_floating_metal(self) -> None:
        cell = self._fresh_cm()
        cell.pins = [p for p in cell.pins if p.name != "IOUT"]
        cell.add_pin("GHOST_PIN", "M3", 0.0, 0.0, 1.0, 1.0)
        cell.add_rect("M4", 1.0, 1.0, 2.0, 2.0, net="", role="route")
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate2_lvs_lite"].violations}
        self.assertIn("MISSING_PORT", codes)
        self.assertIn("EXTRA_PORT", codes)
        self.assertIn("FLOATING_METAL", codes)

    def test_08_gate3_distinguishes_five_density_metrics_and_catches_void(self) -> None:
        clean_rep = verify_layout(self._fresh_cm(), self.pdk)
        gm = clean_rep.gates["gate3_density"].metrics
        self.assertIn("active_area_ratio_pct", gm)
        self.assertIn("device_footprint_ratio_pct", gm)
        self.assertIn("effective_occupancy_pct", gm)
        self.assertIn("per_layer_density_pct", gm)
        self.assertLess(gm["active_area_ratio_pct"], 95.0)
        self.assertLess(gm["device_footprint_ratio_pct"], gm["effective_occupancy_pct"])

        loose = self._fresh_cm()
        loose.pr_boundary = [0.0, 0.0, 50.0, 40.0]
        rep = verify_layout(loose, self.pdk)
        codes = {v.code for v in rep.gates["gate3_density"].violations}
        self.assertIn("LOW_EFFECTIVE_OCCUPANCY", codes)
        self.assertIn("LARGE_EMPTY_VOID", codes)
        self.assertIn("LARGE_DEVICE_ONLY_VOID", codes)

    def test_08b_device_only_void_not_fooled_by_skinny_routing_wires(self) -> None:
        """Skinny routing wires slicing an empty corner MUST NOT hide a LARGE_DEVICE_ONLY_VOID!"""
        cell = self._fresh_cm()
        bb = cell.bbox(include_pr_boundary=True)
        # Expand top boundary significantly to create a huge empty upper region, then slice it with skinny M4 wires
        cell.pr_boundary = [bb.x0, bb.y0, bb.x1, bb.y1 + 14.0]
        for wx in (bb.x0 + 4.0, bb.x0 + 8.0, bb.x0 + 12.0, bb.x0 + 16.0):
            cell.add_rect("M4", wx, bb.y1, wx + 0.40, bb.y1 + 13.5, net="DUMMY_SLICE", role="route")
        rep = verify_layout(cell, self.pdk)
        g3m = rep.gates["gate3_density"].metrics
        codes = {v.code for v in rep.gates["gate3_density"].violations}
        self.assertGreater(g3m["device_only_void_ratio"], 0.30)
        self.assertIn("LARGE_DEVICE_ONLY_VOID", codes)

    def test_09_gate4_catches_single_via_em_guard_ring_matching_diff_thermal_antenna(self) -> None:
        cell = self._fresh_cm()
        cell.vias.append(ViaArray(via_type="V1", cx=10.0, cy=1.5, rows=1, cols=1, net="VSS", role="power"))
        cell.vias.append(ViaArray(via_type="V2", cx=10.0, cy=6.0, rows=1, cols=1, net="IREF", role="signal_critical"))
        cell.net_budgets.append(CriticalNetBudget(net="VSS", role="GROUND", i_rms_mA=50.0))
        cell.guard_rings.clear()
        cell.devices.append(DeviceInstance(name="DIG_INV", kind="nmos", x0=5.0, y0=5.0, x1=6.0, y1=6.0, domain="digital", params={"fw_um": 1.0, "l_um": 0.15, "nf": 1}))
        for d in cell.devices:
            if d.name.startswith("NMOS_MIRROR_ABBA_A_r0"):
                d.x0 += 3.0
                d.x1 += 3.0
                d.orientation = "MY"
                break
        cell.matching_groups[0].dummies.clear()
        cell.add_rect("M3", 25.0, 2.0, 25.4, 22.0, net="IREF", role="route")
        cell.thermal_sources.append(ThermalSource(name="HOT_STAGE", x0=1.0, y0=4.0, x1=3.0, y1=7.0, power_mW=15.0))
        cell.add_rect("M1", 30.0, 0.0, 150.0, 100.0, net="VG", role="route")

        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        for expected in (
            "SINGLE_OR_LOW_POWER_VIA",
            "SINGLE_CRITICAL_VIA",
            "EM_WIDTH_VIOLATION",
            "MISSING_GUARD_RING",
            "ANALOG_DIGITAL_TOO_CLOSE",
            "CENTROID_MISMATCH",
            "MIXED_ORIENTATION",
            "MISSING_MATCH_DUMMIES",
            "DIFF_LENGTH_MISMATCH",
            "THERMAL_GRADIENT_ASYMMETRY",
            "ANTENNA_RATIO_RISK",
        ):
            self.assertIn(expected, codes)

    def test_09b_gate4_catches_orientation_axis_and_inconsistent_unit_size(self) -> None:
        cell = self._fresh_cm()
        # Even if mirrored R0/MY were allowed (require_same_orientation=False), mixing 0-deg & 90-deg MUST FAIL!
        cell.matching_groups[0].require_same_orientation = False
        for d in cell.devices:
            if d.name.startswith("NMOS_MIRROR_ABBA_A_r0"):
                d.orientation = "R90"
                d.params["fw_um"] = 1.80  # breaks uniform unit quantization!
                break
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("ORIENTATION_AXIS_MISMATCH", codes)
        self.assertIn("INCONSISTENT_UNIT_SIZE", codes)

    def test_09c_interface_contract_chain_symmetry_vertex_diff_and_dummy_sd(self) -> None:
        cell = self._fresh_cm()
        # 1. Misaligned parent-child InterfaceContract -> Gate 2 MUST catch!
        cell.interface_contracts.append(
            InterfaceContract(
                name="BAD_ABUT",
                source_block="BLK_A",
                target_block="BLK_B",
                axis="V",
                edge_coord_um=10.0,
                layer="M3",
                pin_width_um=0.50,
                pin_pitch_um=2.00,
                ordered_signals=["IP", "IN"],
                source_pins={"IP": [9.4, 2.0, 10.0, 2.5], "IN": [9.4, 4.0, 10.0, 4.5]},
                target_pins={"IP": [10.0, 2.25, 10.6, 2.75], "IN": [10.0, 4.0, 10.6, 4.90]},  # IP shifted 0.25um, IN wrong width!
                max_misalign_um=0.02,
            )
        )
        # 2. Multi-stage ChainSymmetrySpec drift -> Gate 4 MUST catch!
        cell.chain_symmetries.append(
            ChainSymmetrySpec(
                name="RX_CHAIN",
                axis="X",
                axis_coord_um=0.0,
                stage_centers={"MIXER": 0.0, "PGA": 0.45},
                max_axis_drift_um=0.10,
            )
        )
        # 3. Vertex/segment-level diff mismatch (extra M4 stub on IREF only -> layer & segment mismatch!)
        cell.add_rect("M4", 20.0, 1.0, 20.5, 4.0, net="IREF", role="route")
        # 4. Schematic TRUE_DUMMY with open S != D -> Gate 4 MUST catch!
        for d in cell.devices:
            if d.is_dummy:
                d.nets["D"] = "IREF"
                break

        rep = verify_layout(cell, self.pdk)
        g2_codes = {v.code for v in rep.gates["gate2_lvs_lite"].violations}
        g4_codes = {v.code for v in rep.gates["gate4_beyond_drc"].violations}
        self.assertIn("INTERFACE_PIN_MISALIGNED", g2_codes)
        self.assertIn("INTERFACE_PIN_WIDTH_MISMATCH", g2_codes)
        self.assertIn("CHAIN_SYMMETRY_AXIS_DRIFT", g4_codes)
        self.assertIn("DIFF_LAYER_MISMATCH", g4_codes)
        self.assertIn("SCHEMATIC_DUMMY_OPEN_SD", g4_codes)

    def test_09d_ratio_1to8_common_centroid_double_sided_gate_and_binary_cap_primitives(self) -> None:
        from als.ir import LayoutCell
        smic_pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        c = LayoutCell(name="prim_check", pdk_name=smic_pdk.name)
        r18 = place_common_centroid_ratio(
            c, smic_pdk, "BG_1TO8", "nmos", center_x=0.0, origin_y=2.0,
            fw_um=2.0, l_um=0.5, nf_per_unit=2,
            ratios={"Q1": 1, "Q8": 8},
            nets_by_member={"Q1": {"S": "VSS", "D": "N1", "G": "VG", "B": "VSS"}, "Q8": {"S": "VSS", "D": "N8", "G": "VG", "B": "VSS"}},
            dummy_tie_net="VSS", double_sided_gate=True,
        )
        # Verify exact 0.000 um 2D common centroid between Q1 (1 unit) and Q8 (8 units) AND double-sided G_BOT!
        q1 = r18["units_by_member"]["Q1"][0]
        q8s = r18["units_by_member"]["Q8"]
        self.assertEqual(len(q8s), 8)
        self.assertIn("G_BOT", q1.terminals)
        self.assertAlmostEqual(q1.cx, sum(u.cx for u in q8s) / 8.0, places=3)
        self.assertAlmostEqual(q1.cy, sum(u.cy for u in q8s) / 8.0, places=3)

        cb = place_binary_cap_array(
            c, smic_pdk, "CPROG", x0=20.0, y0=2.0, unit_w_um=5.4, unit_h_um=5.4,
            bit_weights=[1, 2, 4], plus_net="VP", minus_net="VN", fixed_edge_units=2, add_outer_dummies=True,
        )
        self.assertEqual(len(cb["active_units"]), 7)
        self.assertEqual(len(cb["fixed_edge_units"]), 2)
        self.assertGreaterEqual(len(cb["dummy_units"]), 6)
        self.assertTrue(any(fk.name == "CPROG_FILL_KEEPOUT" for fk in c.fill_keepouts))

        dgr = place_double_guard_ring(c, smic_pdk, "DGR", r18["bbox"], inner_net="VSS", outer_net="VDD", use_dnw=True)
        self.assertIsNotNone(dgr["dnw_bbox"])

    def test_09e_ldo_power_fet_and_r2r_ladder_primitives(self) -> None:
        from als.ir import LayoutCell
        smic_pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        c = LayoutCell(name="pmic_r2r_check", pdk_name=smic_pdk.name)
        ldo = place_ldo_power_fet(
            c, smic_pdk, "LDO_PASS", x0=0.0, y0=0.0,
            fw_um=4.0, l_um=0.35, nf_per_tile=4, rows=2, cols=2,
            power_mW=25.0, i_load_mA=30.0,
        )
        self.assertEqual(len(ldo["tiles"]), 4)
        self.assertEqual(len(c.thermal_sources), 1)
        self.assertEqual(c.thermal_sources[0].name, "LDO_PASS")
        self.assertIsNotNone(ldo["kelvin_tap"])

        r2r = place_r2r_ladder(
            c, smic_pdk, "R2R_6B", x0=40.0, y0=0.0,
            n_bits=6, unit_w_um=1.0, unit_l_um=8.0, dummies_per_side=2,
        )
        # 6 bits -> 3*6 + 1 = 19 uniform active unit bars + 4 flanking dummies = 23 total, 100% single orientation R0!
        self.assertEqual(len(r2r["active"]), 19)
        self.assertEqual(len(r2r["dummies"]), 4)
        self.assertGreaterEqual(r2r["dummy_ratio_pct"], 12.5)
        self.assertEqual({d.orientation for d in r2r["active"]}, {"R0"})
        self.assertEqual({(d.params["w_um"], d.params["seg_l_um"]) for d in r2r["active"]}, {(1.0, 8.0)})
        self.assertTrue(any(fk.name == "R2R_6B_FILL_KEEPOUT" for fk in c.fill_keepouts))

    def test_12_renderer_three_views_and_no_li1_leak_on_smic18mmrf(self) -> None:
        smic_pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        sys.path.insert(0, str(ROOT / "examples" / "05-smic18mmrf-design-lead-analog-macro"))
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "ex05_build", ROOT / "examples" / "05-smic18mmrf-design-lead-analog-macro" / "build.py"
        )
        mod = importlib.util.module_from_spec(spec)
        assert spec and spec.loader
        spec.loader.exec_module(mod)
        cell = mod.build_design_lead_macro(ROOT / "profiles" / "smic18mmrf.json")
        # Confirm ZERO fake SKY130 LI1 rects are emitted on smic18mmrf!
        self.assertEqual([r for r in cell.rects if r.layer == "LI1"], [])
        self.assertTrue(any(r.layer == "M6" for r in cell.rects))
        rep = verify_layout(cell, smic_pdk)
        with tempfile.TemporaryDirectory() as tmp:
            for mode in ("clean", "engineering", "diagnostic"):
                out_p = Path(tmp) / f"view_{mode}.png"
                res_p = render_layout(cell, smic_pdk, out_p, report=rep, view_mode=mode)
                self.assertTrue(res_p.exists() and res_p.stat().st_size > 1000)

    def test_07b_gate2_catches_device_count_mismatch(self) -> None:
        """Agent MUST NOT silently alter active device count (e.g. 15->16 caps) for visual symmetry!"""
        cell = self._fresh_cm()
        cell.expected_devices = {"nmos": 99}  # intentionally mismatches actual active count!
        rep = verify_layout(cell, self.pdk)
        self.assertIn("DEVICE_COUNT_MISMATCH", {v.code for v in rep.gates["gate2_lvs_lite"].violations})

    def test_13_pcell_emitter_preserves_interconnect_and_mim_params(self) -> None:
        smic_pdk = load_pdk(ROOT / "profiles" / "smic18mmrf.json")
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "ex05_build_pcell", ROOT / "examples" / "05-smic18mmrf-design-lead-analog-macro" / "build.py"
        )
        mod = importlib.util.module_from_spec(spec)
        assert spec and spec.loader
        spec.loader.exec_module(mod)
        cell = mod.build_design_lead_macro(ROOT / "profiles" / "smic18mmrf.json")
        with tempfile.TemporaryDirectory() as tmp:
            il_p = Path(tmp) / "macro_pcell.il"
            emit_virtuoso_skill(cell, smic_pdk, il_p, lib_name="TEST_LIB", mode="pcell")
            txt = il_p.read_text(encoding="utf-8")
            # Native PCell parameters passed cleanly (smic18mmrf superMaster requires float in meters!)
            self.assertIn('"smic18mmrf" "n18_ckt"', txt)
            self.assertIn('"smic18mmrf" "mim2_ckt"', txt)
            self.assertIn('list("w" "float" 4.000000000e-06)', txt)
            self.assertIn('list("fw" "float" 2.600000000e-06)', txt)
            self.assertIn('list("fingers" "float" 2)', txt)
            # Inter-unit MIM bridges and core-confined AVSS M1 straps MUST NOT be stripped in mode="pcell"!
            self.assertIn('als_rect(cv "M5"', txt)
            self.assertIn('als_rect(cv "M6"', txt)
            self.assertIn('als_rect(cv "M1"', txt)
            self.assertIn('"VCM"', txt)

    def test_10_gate5_catches_crossover_missing_shield_and_fill_keepout(self) -> None:
        cell = self._fresh_cm()
        cell.add_rect("M4", 5.0, 5.0, 16.0, 6.0, net="CLK_NOISE", role="route")
        cell.net_budgets.append(CriticalNetBudget(net="IREF", role="HIGH_Z", forbid_crossover_nets=["CLK_NOISE"], require_shielded=True))
        cell.metadata["require_fill_keepout"] = True
        cell.devices.append(DeviceInstance(name="C_PREC", kind="mim_cap", x0=0, y0=0, x1=5, y1=5))
        rep = verify_layout(cell, self.pdk)
        codes = {v.code for v in rep.gates["gate5_parasitics"].violations}
        self.assertIn("FORBIDDEN_NOISE_CROSSOVER", codes)
        self.assertIn("MISSING_DUAL_SHIELD", codes)
        self.assertIn("MISSING_FILL_KEEPOUT", codes)

    def test_11_gate6_rejects_missing_preview_and_detects_tampered_gds(self) -> None:
        cell = self._fresh_cm()
        rep_missing = verify_layout(cell, self.pdk, visual_preview_path="nonexistent_file_12345.png")
        self.assertEqual(rep_missing.verification_level, "FAIL")
        self.assertIn("PREVIEW_FILE_MISSING", {v.code for v in rep_missing.gates["gate6_artifacts"].violations})

        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            ir_p = cell.save_json(td / "cell.layout.json")
            gds_p = td / "cell.gds"
            svg_p = td / "preview.svg"
            rep_p = td / "signoff_report.json"
            write_gds(cell, self.pdk, gds_p)
            render_svg(cell, self.pdk, svg_p)
            rep = verify_layout(cell, self.pdk, visual_preview_path=str(svg_p), gds_path=str(gds_p))
            rep.save_json(rep_p)

            ok, errs = verify_report_freshness(rep_p, ir_p, gds_path=gds_p, preview_path=svg_p)
            self.assertTrue(ok, errs)

            # Mutate GDS without re-running verification -> staleness detector MUST fail!
            gds_p.write_bytes(gds_p.read_bytes() + b"\x00\x00")
            ok2, errs2 = verify_report_freshness(rep_p, ir_p, gds_path=gds_p, preview_path=svg_p)
            self.assertFalse(ok2)
            self.assertTrue(any("STALE_GDS" in e for e in errs2))


if __name__ == "__main__":
    unittest.main()
