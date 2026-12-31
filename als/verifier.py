"""Six-Gate Analog Layout Pre-Signoff Verifier.

Key engineering guarantees:
- Strict 3-tier verification state machine:
    FAIL -> INTERNAL_CHECK_PASS -> PHYSICAL_VERIFICATION_PASS -> TAPEOUT_READY
  Built-in checks NEVER claim TAPEOUT_READY or hide NOT RUN external signoff stages.
- True geometric Union-Find connectivity extraction (detects physical opens,
  missing vias, physical shorts, and disconnected/swapped device terminals).
- Unambiguous physical density metrics (Active Area Ratio, Device Footprint Ratio,
  Effective Occupancy, Largest Void Ratio, and Per-Layer Density).
- Cryptographic artifact hash binding (layout_sha256, gds_sha256, preview_sha256)
  and report staleness detection.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

from .engines.geometry_extractor import extract_and_audit_geometry
from .engines.layout_critic import StructuralCriticReport, audit_layout_structure
from .engines.resistive_network import audit_resistive_networks
from .ir import BBox, DeviceInstance, LayoutCell, Rect
from .pdk import PDKProfile


CONDUCTIVE_LAYERS = ("POLY", "LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")
ROUTING_METAL_LAYERS = ("LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")
EXTRACTION_LAYERS = ("TAP", "POLY", "LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")

VALID_EXTERNAL_STATES = ("PASS", "FAIL", "NOT RUN", "BLOCKED", "N/A")


def sha256_file(path: str | Path) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


@dataclass
class Violation:
    gate: str
    code: str
    severity: str  # CRITICAL | HIGH | MEDIUM | INFO
    message: str
    bbox: Optional[List[float]] = None


@dataclass
class GateResult:
    name: str
    status: str  # PASS | FAIL | NOT RUN | BLOCKED | N/A
    metrics: Dict[str, Any] = field(default_factory=dict)
    violations: List[Violation] = field(default_factory=list)


@dataclass
class SignoffReport:
    cell_name: str
    pdk_name: str
    layout_sha256: str
    verification_level: str  # FAIL | INTERNAL_CHECK_PASS | PHYSICAL_VERIFICATION_PASS | TAPEOUT_READY
    overall_status: str      # Mirrors verification_level (never a misleading bare "PASS")
    beyond_drc_score: float
    gates: Dict[str, GateResult]
    external_signoff: Dict[str, str]
    artifact_hashes: Dict[str, str] = field(default_factory=dict)
    visual_artifacts: Dict[str, str] = field(default_factory=dict)
    review_signoff: Dict[str, Any] = field(default_factory=dict)
    quality_score: float = 0.0
    quality_breakdown: Dict[str, Dict[str, Any]] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "cell_name": self.cell_name,
            "pdk_name": self.pdk_name,
            "layout_sha256": self.layout_sha256,
            "verification_level": self.verification_level,
            "overall_status": self.overall_status,
            "beyond_drc_score": self.beyond_drc_score,
            "quality_score": self.quality_score,
            "quality_breakdown": self.quality_breakdown,
            "gates": {k: asdict(v) for k, v in self.gates.items()},
            "external_signoff": self.external_signoff,
            "artifact_hashes": self.artifact_hashes,
            "visual_artifacts": self.visual_artifacts,
            "review_signoff": self.review_signoff,
        }

    def save_json(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), indent=2), encoding="utf-8")
        return p

    def to_markdown(self) -> str:
        lines: List[str] = []
        lines.append(f"# Analog Layout Verification Report — `{self.cell_name}`")
        lines.append("")
        lines.append(f"- **PDK Profile**: `{self.pdk_name}`")
        lines.append(f"- **Layout IR SHA-256**: `{self.layout_sha256}`")
        if self.artifact_hashes.get("gds_sha256"):
            lines.append(f"- **GDSII SHA-256**: `{self.artifact_hashes['gds_sha256']}`")
        if self.artifact_hashes.get("preview_sha256"):
            lines.append(f"- **Preview SHA-256**: `{self.artifact_hashes['preview_sha256']}`")
        lines.append(f"- **Verification Level**: **`{self.verification_level}`**")
        lines.append(f"- **Internal Engineering Quality Score (7-Dim Continuous)**: **{self.quality_score:.1f} / 100** *(Internal Risk Pre-Screen binary pass: {self.beyond_drc_score:.1f}/100)*")
        lines.append("")
        lines.append("> **Verification Level Legend**: `FAIL` < `INTERNAL_CHECK_PASS` (internal geometry/connectivity/risk screening only) < `PHYSICAL_VERIFICATION_PASS` (external Foundry DRC + LVS verified) < `TAPEOUT_READY` (all foundry signoff, PEX post-sim, and human review closed). Hard pass/fail verification gates are strictly separated from the continuous 7-dimension engineering quality score.")
        if self.quality_breakdown:
            lines.append("")
            lines.append("## 0. Continuous 7-Dimension Analog Quality Breakdown")
            lines.append("")
            lines.append("| Dimension | Score / Max | Weight | Diagnostic Summary |")
            lines.append("|---|---:|---:|---|")
            for dim_k, dim_v in self.quality_breakdown.items():
                lines.append(
                    f"| `{dim_k}` | **{dim_v['score']:.1f} / {dim_v['max_score']:.0f}** | {dim_v['weight_pct']:.0f}% | {dim_v['detail']} |"
                )
        lines.append("")
        lines.append("## 1. Internal 6-Gate Pre-Signoff Summary")
        lines.append("")
        lines.append("| Gate | Status | Key Metrics | Violations |")
        lines.append("|---|---|---|---|")
        for gkey, gr in self.gates.items():
            m_items = []
            for mk, mv in gr.metrics.items():
                if isinstance(mv, (int, float, str, bool)):
                    m_items.append(f"`{mk}={mv}`")
            summary = ", ".join(m_items[:6])
            lines.append(f"| **{gr.name}** | **{gr.status}** | {summary} | {len(gr.violations)} |")

        # Density metrics breakdown
        g3 = self.gates.get("gate3_density")
        if g3:
            gm = g3.metrics
            lines.append("")
            lines.append("## 2. Area & Physical Density Metrics")
            lines.append("")
            lines.append("| Metric | Value | Definition |")
            lines.append("|---|---:|---|")
            lines.append(f"| Bounding Box | `{gm.get('width_um')} × {gm.get('height_um')} µm` (`{gm.get('area_um2')} µm²`) | Total `prBoundary` footprint (aspect `{gm.get('aspect_ratio')}:1`) |")
            lines.append(f"| Active Area Ratio | `{gm.get('active_area_ratio_pct')}%` | Unexpanded union of `DIFF + TAP + POLY + MIM` / total area |")
            lines.append(f"| Device Footprint Ratio | `{gm.get('device_footprint_ratio_pct')}%` | Unexpanded union of raw device & guard-ring bboxes / total area |")
            lines.append(f"| Effective Occupancy | `{gm.get('effective_occupancy_pct')}%` | Halo-expanded occupancy (used for unexplained void detection) |")
            lines.append(f"| Largest Unexplained Void | `{round(gm.get('largest_void_ratio', 0.0)*100, 2)}%` | Largest continuous empty rectangle outside declared keepouts |")
            lines.append(f"| Device-Only Empty Void | `{round(gm.get('device_only_void_ratio', 0.0)*100, 2)}%` | Largest continuous device-only empty rectangle (ignoring routing wires!) |")
            pld = gm.get("per_layer_density_pct", {})
            if pld:
                layer_str = ", ".join(f"`{k}: {v}%`" for k, v in pld.items())
                lines.append(f"| Per-Layer Fill Density | {layer_str} | Raw geometric polygon coverage per layer |")

        # Detailed 7-item physical risk breakdown
        bd = self.gates.get("gate4_beyond_drc")
        if bd and "subchecks" in bd.metrics:
            lines.append("")
            lines.append("## 3. Internal Physical & Reliability Risk Pre-Screen (7 Items)")
            lines.append("")
            lines.append("> Note: These are deterministic geometric/rule pre-screening checks inspired by *BeyondDRC* (`arXiv:2612.35410`), not a substitute for electrical stress simulation.")
            lines.append("")
            lines.append("| # | Check | Status | Details |")
            lines.append("|---|---|---|---|")
            for idx, (sk, sinfo) in enumerate(bd.metrics["subchecks"].items(), start=1):
                lines.append(f"| {idx} | `{sk}` | **{sinfo['status']}** | {sinfo['detail']} |")

        # Parasitics & performance table
        gp = self.gates.get("gate5_parasitics")
        if gp and gp.metrics.get("net_estimates"):
            lines.append("")
            lines.append("## 4. Critical Net Parasitic & Coupling Estimates")
            lines.append("")
            lines.append("| Net | Length (µm) | R (Ω) | C_total (fF) | IR Drop (mV) | C_coup (fF) | Crossover (fF) | Status |")
            lines.append("|---|---:|---:|---:|---:|---:|---:|---|")
            for ne in gp.metrics["net_estimates"]:
                lines.append(
                    f"| `{ne['net']}` | {ne['length_um']:.2f} | {ne['r_ohm']:.2f} | "
                    f"{ne['c_total_fF']:.2f} | {ne['ir_drop_mV']:.3f} | {ne['c_coup_fF']:.2f} | "
                    f"{ne['c_crossover_fF']:.2f} | **{ne['status']}** |"
                )

        # Violations list
        all_v: List[Violation] = []
        for gr in self.gates.values():
            all_v.extend(gr.violations)
        lines.append("")
        lines.append("## 5. Violations & Diagnostic Findings")
        if not all_v:
            lines.append("")
            lines.append("- None (0 violations across internal pre-signoff gates).")
        else:
            lines.append("")
            for v in all_v[:60]:
                loc = f" @ `{v.bbox}`" if v.bbox else ""
                lines.append(f"- **[{v.severity}]** `{v.gate}/{v.code}`: {v.message}{loc}")
            if len(all_v) > 60:
                lines.append(f"- ... ({len(all_v) - 60} more violations truncated)")

        lines.append("")
        lines.append("## 6. External Foundry Signoff & Review Ledger")
        lines.append("")
        lines.append("| Stage | Status |")
        lines.append("|---|---|")
        for ek, ev in self.external_signoff.items():
            lines.append(f"| {ek} | **{ev}** |")
        lines.append(f"| Independent Visual Review | **{self.review_signoff.get('visual_review', 'NOT RUN')}** |")
        lines.append(f"| Human Tapeout Approval | **{self.review_signoff.get('human_approval', 'NOT RUN')}** |")
        lines.append("")
        return "\n".join(lines)

    def save_markdown(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(self.to_markdown(), encoding="utf-8")
        return p


# ---------------------------------------------------------------------------
# Gate 1: Geometric DRC + PDK Device Bounds Check
# ---------------------------------------------------------------------------

def check_drc(cell: LayoutCell, pdk: PDKProfile) -> GateResult:
    viols: List[Violation] = []
    offgrid = 0
    width_errs = 0
    shorts = 0
    spacing_errs = 0
    via_enc_errs = 0
    pdk_trap_errs = 0

    by_layer: Dict[str, List[Rect]] = {}
    for r in cell.rects:
        if r.layer not in pdk.layers:
            viols.append(Violation("gate1_drc", "UNKNOWN_LAYER", "CRITICAL", f"Unknown layer '{r.layer}'", r.bbox.to_list()))
            continue
        for coord in (r.x0, r.y0, r.x1, r.y1):
            if not pdk.is_on_grid(coord):
                offgrid += 1
                viols.append(Violation("gate1_drc", "OFF_GRID", "HIGH", f"{r.layer} rect off mfg_grid ({pdk.mfg_grid_um}um)", r.bbox.to_list()))
                break
        if r.layer == "PRB":
            continue
        mw = pdk.min_width(r.layer)
        if r.min_dim < mw - 1e-6:
            width_errs += 1
            viols.append(
                Violation(
                    "gate1_drc",
                    "MIN_WIDTH",
                    "CRITICAL",
                    f"{r.layer} ({r.net}) min_dim={r.min_dim:.4f}um < min_width={mw:.4f}um",
                    r.bbox.to_list(),
                )
            )
        by_layer.setdefault(pdk.canonical_conductor_layer(r.layer), []).append(r)

    for va in cell.vias:
        if not (pdk.is_on_grid(va.cx) and pdk.is_on_grid(va.cy)):
            offgrid += 1
            viols.append(Violation("gate1_drc", "VIA_OFF_GRID", "HIGH", f"Via {va.via_type} ({va.net}) off grid at ({va.cx},{va.cy})"))

    check_spacing_layers = set(CONDUCTIVE_LAYERS) | {"MIM", "RESID"}
    for lyr, rects in by_layer.items():
        if lyr not in check_spacing_layers:
            continue
        lspec = pdk.layer(lyr)
        max_possible_s = max(float(lspec.get("min_spacing_um", 0.0)), float(lspec.get("wide_spacing_um", 0.0)))
        rects_sorted = sorted(rects, key=lambda rr: rr.x0)
        n = len(rects_sorted)
        for i in range(n):
            a = rects_sorted[i]
            for j in range(i + 1, n):
                b = rects_sorted[j]
                if b.x0 > a.x1 + max_possible_s + 1e-6:
                    break
                if a.net and b.net and a.net == b.net:
                    continue
                if not a.net and not b.net:
                    continue
                if a.bbox.intersects(b.bbox, tol=1e-6):
                    shorts += 1
                    viols.append(
                        Violation(
                            "gate1_drc",
                            "SHORT",
                            "CRITICAL",
                            f"SHORT on {lyr} between '{a.net}' and '{b.net}'",
                            [min(a.x0, b.x0), min(a.y0, b.y0), max(a.x1, b.x1), max(a.y1, b.y1)],
                        )
                    )
                else:
                    gap = a.bbox.gap_to(b.bbox)
                    req_s = pdk.layer_spacing(lyr, a.min_dim, b.min_dim)
                    if gap < req_s - 1e-6:
                        spacing_errs += 1
                        viols.append(
                            Violation(
                                "gate1_drc",
                                "MIN_SPACING",
                                "CRITICAL",
                                f"Spacing on {lyr} between '{a.net}' and '{b.net}': gap={gap:.4f}um < req={req_s:.4f}um",
                                [min(a.x0, b.x0), min(a.y0, b.y0), max(a.x1, b.x1), max(a.y1, b.y1)],
                            )
                        )

    # Via bottom/top metal enclosure check
    for va in cell.vias:
        vspec = pdk.via(va.via_type)
        cs = float(vspec["cut_size_um"])
        sp = float(vspec["cut_spacing_um"])
        eb = float(vspec["enc_bottom_um"])
        et = float(vspec["enc_top_um"])
        arr_w = va.cols * cs + max(0, va.cols - 1) * sp
        arr_h = va.rows * cs + max(0, va.rows - 1) * sp
        need_bot = BBox(va.cx - 0.5 * arr_w - eb, va.cy - 0.5 * arr_h - eb, va.cx + 0.5 * arr_w + eb, va.cy + 0.5 * arr_h + eb)
        need_top = BBox(va.cx - 0.5 * arr_w - et, va.cy - 0.5 * arr_h - et, va.cx + 0.5 * arr_w + et, va.cy + 0.5 * arr_h + et)

        bot_candidates = ["DIFF", "TAP", "POLY"] if va.via_type == "LICON" else [pdk.canonical_conductor_layer(vspec["bottom_layer"])]
        bot_ok = False
        for blyr in bot_candidates:
            for r in by_layer.get(blyr, []):
                if (not va.net or not r.net or r.net == va.net or blyr in ("DIFF", "TAP")) and (
                    r.x0 <= need_bot.x0 + 0.02 and r.y0 <= need_bot.y0 + 0.02 and r.x1 >= need_bot.x1 - 0.02 and r.y1 >= need_bot.y1 - 0.02
                ):
                    bot_ok = True
                    break
            if bot_ok:
                break
        top_ok = False
        for r in by_layer.get(pdk.canonical_conductor_layer(vspec["top_layer"]), []):
            if (not va.net or not r.net or r.net == va.net) and (
                r.x0 <= need_top.x0 + 0.02 and r.y0 <= need_top.y0 + 0.02 and r.x1 >= need_top.x1 - 0.02 and r.y1 >= need_top.y1 - 0.02
            ):
                top_ok = True
                break
        if not (bot_ok and top_ok):
            via_enc_errs += 1
            viols.append(
                Violation(
                    "gate1_drc",
                    "VIA_ENCLOSURE",
                    "HIGH",
                    f"Via {va.via_type} ({va.net}) at ({va.cx:.2f},{va.cy:.2f}) lacks full metal enclosure (bot_ok={bot_ok}, top_ok={top_ok})",
                    need_top.to_list(),
                )
            )

    dev_dicts = [{"name": d.name, "kind": d.kind.replace("dummy_", ""), "params": d.params} for d in cell.devices]
    for tm in pdk.check_device_preflight(dev_dicts):
        pdk_trap_errs += 1
        viols.append(Violation("gate1_drc", "PDK_DEVICE_TRAP", "CRITICAL", tm))

    status = "PASS" if len(viols) == 0 else "FAIL"
    return GateResult(
        name="Gate 1 · Geometric DRC",
        status=status,
        metrics={
            "shorts": shorts,
            "spacing_errs": spacing_errs,
            "width_errs": width_errs,
            "offgrid": offgrid,
            "via_enc_errs": via_enc_errs,
            "pdk_trap_errs": pdk_trap_errs,
        },
        violations=viols,
    )


# ---------------------------------------------------------------------------
# Gate 2: True Geometric Connectivity Extraction (Union-Find Physical LVS-Lite)
# ---------------------------------------------------------------------------

class _UnionFind:
    def __init__(self, n: int) -> None:
        self.parent = list(range(n))

    def find(self, x: int) -> int:
        while self.parent[x] != x:
            self.parent[x] = self.parent[self.parent[x]]
            x = self.parent[x]
        return x

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[rb] = ra


def check_lvs_lite(cell: LayoutCell, pdk: PDKProfile) -> GateResult:
    """Perform physical Union-Find connectivity extraction ignoring rect.net labels during geometry merging.

    Catches:
    - Missing / extra top-level ports
    - Un-netted floating routing metal
    - Unattached pins
    - PHYSICAL_SHORT: distinct declared nets touching on same layer or via bridge
    - PHYSICAL_OPEN: same declared net split into physically disconnected conductor islands
    - UNCONNECTED_TERMINAL / TERMINAL_NET_MISMATCH: active device terminals not physically connected to their declared net
    """
    viols: List[Violation] = []
    drawn_ports = {p.name for p in cell.pins}
    expected_ports = set(cell.expected_ports)

    missing_ports = sorted(expected_ports - drawn_ports)
    extra_ports = sorted(drawn_ports - expected_ports) if expected_ports else []
    for mp in missing_ports:
        viols.append(Violation("gate2_lvs_lite", "MISSING_PORT", "CRITICAL", f"Expected port '{mp}' missing from layout pins"))
    for ep in extra_ports:
        viols.append(Violation("gate2_lvs_lite", "EXTRA_PORT", "HIGH", f"Unexpected extra layout pin '{ep}' not in schematic port list"))

    floating_shapes = 0
    for r in cell.rects:
        if r.layer in ROUTING_METAL_LAYERS and r.role in ("route", "power", "shield", "pin") and not r.net:
            floating_shapes += 1
            viols.append(Violation("gate2_lvs_lite", "FLOATING_METAL", "HIGH", f"Un-netted floating {r.layer} shape", r.bbox.to_list()))

    # Build physical geometry nodes: all conductive extraction rects (excluding DIFF so MOS S/D don't short through channel,
    # and excluding POLY body of resistors so resistor PLUS/MINUS don't short through resistive body!)
    res_poly_boxes = [d.bbox for d in cell.devices if d.kind in ("resistor", "dummy_res")]

    def _is_resistor_body_poly(r: Rect) -> bool:
        if r.layer != "POLY":
            return False
        for rb in res_poly_boxes:
            if abs(r.x0 - rb.x0) < 1e-4 and abs(r.y0 - rb.y0) < 1e-4 and abs(r.x1 - rb.x1) < 1e-4 and abs(r.y1 - rb.y1) < 1e-4:
                return True
        return False

    cond_rects: List[Tuple[int, Rect]] = []
    by_layer: Dict[str, List[int]] = {}
    for r in cell.rects:
        if r.layer not in EXTRACTION_LAYERS:
            continue
        if _is_resistor_body_poly(r):
            continue
        nid = len(cond_rects)
        cond_rects.append((nid, r))
        by_layer.setdefault(pdk.canonical_conductor_layer(r.layer), []).append(nid)

    n_rects = len(cond_rects)
    pin_offset = n_rects
    n_total = n_rects + len(cell.pins)
    uf = _UnionFind(n_total)

    # 1. Same-layer physical overlap/touching merges (STRICTLY GEOMETRIC, ignores r.net!)
    for lyr, nids in by_layer.items():
        sorted_ids = sorted(nids, key=lambda idx: cond_rects[idx][1].x0)
        m = len(sorted_ids)
        for i in range(m):
            id_a = sorted_ids[i]
            ra = cond_rects[id_a][1]
            for j in range(i + 1, m):
                id_b = sorted_ids[j]
                rb = cond_rects[id_b][1]
                if rb.x0 > ra.x1 + 1e-4:
                    break
                if ra.bbox.touches_or_intersects(rb.bbox, tol=1e-4):
                    uf.union(id_a, id_b)

    # 2. Cross-layer physical via merges (STRICTLY GEOMETRIC through cut array footprint!)
    for va in cell.vias:
        vspec = pdk.via(va.via_type)
        cs = float(vspec["cut_size_um"])
        sp = float(vspec["cut_spacing_um"])
        arr_w = va.cols * cs + max(0, va.cols - 1) * sp
        arr_h = va.rows * cs + max(0, va.rows - 1) * sp
        cut_bb = BBox(va.cx - 0.5 * arr_w, va.cy - 0.5 * arr_h, va.cx + 0.5 * arr_w, va.cy + 0.5 * arr_h)

        bot_layers = ["TAP", "POLY"] if va.via_type == "LICON" else [pdk.canonical_conductor_layer(vspec["bottom_layer"])]
        top_layer = pdk.canonical_conductor_layer(vspec["top_layer"])
        bot_hits = [
            nid
            for blyr in bot_layers
            for nid in by_layer.get(blyr, [])
            if cond_rects[nid][1].bbox.touches_or_intersects(cut_bb, tol=0.02)
        ]
        top_hits = [
            nid
            for nid in by_layer.get(top_layer, [])
            if cond_rects[nid][1].bbox.touches_or_intersects(cut_bb, tol=0.02)
        ]
        if bot_hits and top_hits:
            anchor = bot_hits[0]
            for nid in bot_hits[1:] + top_hits:
                uf.union(anchor, nid)

    # 3. Attach top-level pins physically to overlapping shapes on pin.layer
    unattached_pins = 0
    pin_roots: Dict[str, Set[int]] = {}
    for p_idx, pin in enumerate(cell.pins):
        pid = pin_offset + p_idx
        hits = [
            nid
            for nid in by_layer.get(pdk.canonical_conductor_layer(pin.layer), [])
            if cond_rects[nid][1].bbox.touches_or_intersects(pin.bbox, tol=0.05)
        ]
        if not hits:
            unattached_pins += 1
            viols.append(
                Violation(
                    "gate2_lvs_lite",
                    "UNATTACHED_PIN",
                    "CRITICAL",
                    f"Pin '{pin.name}' on {pin.layer} does not physically touch any {pin.layer} conductor",
                    pin.bbox.to_list(),
                )
            )
        else:
            for nid in hits:
                uf.union(pid, nid)
            pin_roots.setdefault(pin.name, set()).add(uf.find(pid))

    # Refresh pin roots after all unions
    pin_root_map: Dict[str, Set[int]] = {}
    for p_idx, pin in enumerate(cell.pins):
        pin_root_map.setdefault(pin.name, set()).add(uf.find(pin_offset + p_idx))

    # 4. Detect PHYSICAL_SHORT (one physical conductor island carrying >= 2 distinct declared nets)
    comp_nets: Dict[int, Set[str]] = {}
    comp_boxes: Dict[int, List[BBox]] = {}
    for nid, r in cond_rects:
        root = uf.find(nid)
        if r.net:
            comp_nets.setdefault(root, set()).add(r.net)
            comp_boxes.setdefault(root, []).append(r.bbox)
    for p_idx, pin in enumerate(cell.pins):
        root = uf.find(pin_offset + p_idx)
        comp_nets.setdefault(root, set()).add(pin.name)
        comp_boxes.setdefault(root, []).append(pin.bbox)

    physical_shorts = 0
    for root, nset in comp_nets.items():
        if len(nset) > 1:
            physical_shorts += 1
            bxs = comp_boxes[root]
            ub = [min(b.x0 for b in bxs), min(b.y0 for b in bxs), max(b.x1 for b in bxs), max(b.y1 for b in bxs)]
            viols.append(
                Violation(
                    "gate2_lvs_lite",
                    "PHYSICAL_SHORT",
                    "CRITICAL",
                    f"Physical conductor island merges distinct nets {sorted(nset)} into one electrical node",
                    ub,
                )
            )

    # 5. Detect PHYSICAL_OPEN on routed/pinned nets (same declared net split across > 1 disconnected physical islands!)
    # Check all nets appearing on routing/power/pin shapes (explicitly excluding unrouted dummy/device-only internal stubs if they have no route & no pin)
    routed_net_roots: Dict[str, Set[int]] = {}
    routed_net_boxes: Dict[str, List[BBox]] = {}
    for nid, r in cond_rects:
        if not r.net:
            continue
        if r.role in ("route", "power", "shield", "pin", "mim", "mim_route") or r.role.endswith("_pad"):
            root = uf.find(nid)
            routed_net_roots.setdefault(r.net, set()).add(root)
            routed_net_boxes.setdefault(r.net, []).append(r.bbox)
    for p_idx, pin in enumerate(cell.pins):
        root = uf.find(pin_offset + p_idx)
        routed_net_roots.setdefault(pin.name, set()).add(root)
        routed_net_boxes.setdefault(pin.name, []).append(pin.bbox)

    physical_opens = 0
    for net_name, roots in sorted(routed_net_roots.items()):
        if len(roots) > 1:
            physical_opens += 1
            bxs = routed_net_boxes[net_name]
            ub = [min(b.x0 for b in bxs), min(b.y0 for b in bxs), max(b.x1 for b in bxs), max(b.y1 for b in bxs)]
            viols.append(
                Violation(
                    "gate2_lvs_lite",
                    "PHYSICAL_OPEN",
                    "CRITICAL",
                    f"Net '{net_name}' is physically OPEN: split into {len(roots)} disconnected conductor islands (broken metal or missing via!)",
                    ub,
                )
            )

    # 6. Check active AND dummy device terminals against physical conductors (NEVER silently skip unrouted/unknown nets!)
    terminal_errs = 0
    dummy_errs = 0
    pinned_or_routed = set(routed_net_roots.keys())
    all_known_nets = {r.net for r in cell.rects if r.net} | {p.name for p in cell.pins if p.name}

    def _terminal_check_layers(dev: DeviceInstance, tname: str) -> List[str]:
        tmap = dev.params.get("terminal_layers")
        if isinstance(tmap, dict) and tmap.get(tname):
            return [str(tmap[tname])]
        if dev.kind == "mim_cap":
            mspec = pdk.devices["mim_cap"]
            return [mspec["top_metal"]] if tname in ("TOP", "PLUS") else [mspec["bottom_metal"]]
        if tname in ("S", "D"):
            return ["M1", "LI1"]
        return ["M1", "LI1", "POLY"]

    for dev in cell.devices:
        allowed_float = set(dev.params.get("allowed_floating_terminals", []))
        if dev.is_dummy:
            # Verify dummy electrical tie-off: every declared terminal must carry a known net & touch matching metal
            dum_nets: Set[str] = set()
            for tname, tbox_list in dev.terminals.items():
                if tname in allowed_float:
                    continue
                decl_net = dev.nets.get(tname, "")
                if not decl_net:
                    dummy_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "MISSING_TERMINAL_NET",
                            "HIGH",
                            f"Dummy device '{dev.name}' terminal '{tname}' has empty net declaration",
                            tbox_list,
                        )
                    )
                    continue
                if decl_net not in all_known_nets:
                    dummy_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "DUMMY_TERMINAL_MISMATCH",
                            "HIGH",
                            f"Dummy device '{dev.name}' terminal '{tname}' references unknown net '{decl_net}'",
                            tbox_list,
                        )
                    )
                    continue
                dum_nets.add(decl_net)
                tbb = BBox(*tbox_list)
                hit_roots: Set[int] = set()
                for lyr in _terminal_check_layers(dev, tname):
                    for nid in by_layer.get(lyr, []):
                        if cond_rects[nid][1].bbox.touches_or_intersects(tbb, tol=0.05):
                            hit_roots.add(uf.find(nid))
                if not hit_roots:
                    dummy_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "DUMMY_TERMINAL_MISMATCH",
                            "HIGH",
                            f"Dummy device '{dev.name}' terminal '{tname}' ('{decl_net}') touches no physical conductor",
                            tbox_list,
                        )
                    )
                else:
                    actual_nets = {n for rt in hit_roots for n in comp_nets.get(rt, set())}
                    if decl_net not in actual_nets:
                        dummy_errs += 1
                        viols.append(
                            Violation(
                                "gate2_lvs_lite",
                                "DUMMY_TERMINAL_MISMATCH",
                                "HIGH",
                                f"Dummy device '{dev.name}' terminal '{tname}' declared as '{decl_net}' physically touches {sorted(actual_nets)}",
                                tbox_list,
                            )
                        )
            if dev.device_role == "TRUE_DUMMY":
                all_dum_decl = {v for v in dev.nets.values() if v} | dum_nets
                if len(all_dum_decl) > 1:
                    dummy_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "DUMMY_TERMINAL_MISMATCH",
                            "HIGH",
                            f"TRUE_DUMMY '{dev.name}' terminals must be shorted to one tie net, found {sorted(all_dum_decl)}",
                            dev.bbox.to_list(),
                        )
                    )
            continue

        for tname, tbox_list in dev.terminals.items():
            if tname in allowed_float:
                continue
            decl_net = dev.nets.get(tname, "")
            if not decl_net:
                terminal_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "MISSING_TERMINAL_NET",
                        "CRITICAL",
                        f"Active device '{dev.name}' terminal '{tname}' has empty/missing net declaration",
                        tbox_list,
                    )
                )
                continue
            if decl_net not in all_known_nets:
                terminal_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "UNKNOWN_NET",
                        "CRITICAL",
                        f"Active device '{dev.name}' terminal '{tname}' declared on non-existent/unrouted net '{decl_net}'",
                        tbox_list,
                    )
                )
                continue
            tbb = BBox(*tbox_list)
            check_lyrs = _terminal_check_layers(dev, tname)
            hit_roots = set()
            for lyr in check_lyrs:
                for nid in by_layer.get(lyr, []):
                    if cond_rects[nid][1].bbox.touches_or_intersects(tbb, tol=0.05):
                        hit_roots.add(uf.find(nid))
            if not hit_roots:
                terminal_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "UNCONNECTED_TERMINAL",
                        "CRITICAL",
                        f"Device '{dev.name}' terminal '{tname}' (expected net '{decl_net}') touches no physical conductor",
                        tbox_list,
                    )
                )
                continue
            if decl_net not in pinned_or_routed:
                # Allow shared-diffusion internal node ONLY if another device also shares the exact same connected conductor island!
                peer_count = sum(
                    1
                    for other in cell.devices
                    if other.name != dev.name and decl_net in other.nets.values()
                )
                if peer_count == 0:
                    terminal_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "UNROUTED_DEVICE_TERMINAL",
                            "CRITICAL",
                            f"Active device '{dev.name}' terminal '{tname}' net '{decl_net}' has no route, pin, or peer connection",
                            tbox_list,
                        )
                    )
                    continue
            # Check that terminal's physical conductor connects to the declared net's pin/routed conductor!
            expected_roots = pin_root_map.get(decl_net) or routed_net_roots.get(decl_net, set())
            if expected_roots and not (hit_roots & expected_roots):
                actual_nets = sorted({n for rt in hit_roots for n in comp_nets.get(rt, set())})
                terminal_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "TERMINAL_DISCONNECTED_OR_SWAPPED",
                        "CRITICAL",
                        f"Device '{dev.name}' terminal '{tname}' declared as '{decl_net}' is physically disconnected from '{decl_net}' (touches {actual_nets})",
                        tbox_list,
                    )
                )

    # 6b. Required Device Parameter Contract + IR Parameter <-> Physical IR Geometry Consistency Check
    param_geom_errs = 0
    geom_tol = max(2.0 * pdk.mfg_grid_um, 0.02)
    rects_by_layer_all: Dict[str, List[Rect]] = {}
    for r in cell.rects:
        rects_by_layer_all.setdefault(r.layer, []).append(r)

    def _valid_pos_num(v: Any) -> bool:
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)) and float(v) > 0.0

    for dev in cell.devices:
        dbb = dev.bbox
        base_kind = dev.kind.replace("dummy_", "")
        if base_kind == "res":
            base_kind = "resistor"

        # Strict Required Parameter Contract (prevents deleting w_um / l_um / nf to bypass verification or emit implicit PCell defaults!)
        if base_kind in ("nmos", "pmos"):
            for req_k in ("fw_um", "l_um", "nf"):
                if dev.terminals and (req_k not in dev.params or not _valid_pos_num(dev.params.get(req_k))):
                    param_geom_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "MISSING_REQUIRED_DEVICE_PARAM",
                            "CRITICAL",
                            f"MOS '{dev.name}' missing or invalid required parameter '{req_k}' (got {dev.params.get(req_k)!r}; implicit defaults forbidden!)",
                            dbb.to_list(),
                        )
                    )
        elif base_kind == "mim_cap":
            for req_k in ("w_um", "l_um"):
                if dev.terminals and (req_k not in dev.params or not _valid_pos_num(dev.params.get(req_k))):
                    param_geom_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "MISSING_REQUIRED_DEVICE_PARAM",
                            "CRITICAL",
                            f"MIM '{dev.name}' missing or invalid required parameter '{req_k}' (got {dev.params.get(req_k)!r}; implicit defaults forbidden!)",
                            dbb.to_list(),
                        )
                    )
        elif base_kind == "resistor":
            has_len = _valid_pos_num(dev.params.get("seg_l_um")) or _valid_pos_num(dev.params.get("l_um"))
            if dev.terminals and (not _valid_pos_num(dev.params.get("w_um")) or not has_len):
                param_geom_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "MISSING_REQUIRED_DEVICE_PARAM",
                        "CRITICAL",
                        f"Resistor '{dev.name}' missing or invalid required parameters ('w_um' and 'seg_l_um'/'l_um')",
                        dbb.to_list(),
                    )
                )

        if base_kind == "mim_cap":
            pw = dev.params.get("w_um")
            pl = dev.params.get("l_um")
            if _valid_pos_num(pw) and _valid_pos_num(pl):
                pw_f, pl_f = float(pw), float(pl)
                if "TOP" in dev.terminals:
                    tbb = BBox(*dev.terminals["TOP"])
                    if abs(tbb.width - pw_f) > geom_tol or abs(tbb.height - pl_f) > geom_tol:
                        param_geom_errs += 1
                        viols.append(
                            Violation(
                                "gate2_lvs_lite",
                                "PARAM_GEOMETRY_MISMATCH",
                                "CRITICAL",
                                f"MIM '{dev.name}' params ({pw_f:.3f}x{pl_f:.3f}um) disagree with TOP terminal geometry ({tbb.width:.3f}x{tbb.height:.3f}um)",
                                dbb.to_list(),
                            )
                        )
                mim_rects = [
                    r
                    for r in rects_by_layer_all.get("MIM", [])
                    if r.x0 >= dbb.x0 - 0.05 and r.y0 >= dbb.y0 - 0.05 and r.x1 <= dbb.x1 + 0.05 and r.y1 <= dbb.y1 + 0.05
                ]
                if mim_rects:
                    mr = max(mim_rects, key=lambda r: r.area)
                    if abs(mr.width - pw_f) > geom_tol or abs(mr.height - pl_f) > geom_tol:
                        param_geom_errs += 1
                        viols.append(
                            Violation(
                                "gate2_lvs_lite",
                                "PARAM_GEOMETRY_MISMATCH",
                                "CRITICAL",
                                f"MIM '{dev.name}' params ({pw_f:.3f}x{pl_f:.3f}um) disagree with drawn MIM dielectric ({mr.width:.3f}x{mr.height:.3f}um)",
                                dbb.to_list(),
                            )
                        )
                if "cap_fF" in dev.params and "mim_cap" in pdk.devices:
                    cdens = float(pdk.devices["mim_cap"].get("cap_density_fF_um2", 0.0))
                    if cdens > 0:
                        exp_c = pw_f * pl_f * cdens
                        act_c = float(dev.params["cap_fF"])
                        if exp_c > 0 and abs(act_c - exp_c) / exp_c > 0.05:
                            param_geom_errs += 1
                            viols.append(
                                Violation(
                                    "gate2_lvs_lite",
                                    "PARAM_GEOMETRY_MISMATCH",
                                    "CRITICAL",
                                    f"MIM '{dev.name}' cap_fF={act_c:.2f} disagrees with w*l*density={exp_c:.2f} fF",
                                    dbb.to_list(),
                                )
                            )
        elif base_kind in ("nmos", "pmos"):
            fw_p = dev.params.get("fw_um")
            l_p = dev.params.get("l_um")
            nf_p = dev.params.get("nf")
            diffs = [
                r
                for r in rects_by_layer_all.get("DIFF", [])
                if r.bbox.intersects(dbb, tol=0.01)
            ]
            if diffs and _valid_pos_num(fw_p):
                dr = max(diffs, key=lambda r: r.bbox.overlap_area(dbb))
                if abs(dr.height - float(fw_p)) > geom_tol:
                    param_geom_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "PARAM_GEOMETRY_MISMATCH",
                            "CRITICAL",
                            f"MOS '{dev.name}' param fw_um={float(fw_p):.3f} != drawn DIFF height {dr.height:.3f}um",
                            dbb.to_list(),
                        )
                    )
                if _valid_pos_num(nf_p) and _valid_pos_num(l_p):
                    fingers = [
                        r
                        for r in rects_by_layer_all.get("POLY", [])
                        if dbb.x0 - 0.01 <= r.bbox.cx <= dbb.x1 + 0.01
                        and r.x0 >= dr.x0 - 0.01
                        and r.x1 <= dr.x1 + 0.01
                        and r.y0 < dr.y0 + 0.01
                        and r.y1 > dr.y1 - 0.01
                    ]
                    if fingers:
                        if len(fingers) != int(round(float(nf_p))):
                            param_geom_errs += 1
                            viols.append(
                                Violation(
                                    "gate2_lvs_lite",
                                    "PARAM_GEOMETRY_MISMATCH",
                                    "CRITICAL",
                                    f"MOS '{dev.name}' param nf={int(round(float(nf_p)))} != drawn POLY finger count {len(fingers)}",
                                    dbb.to_list(),
                                )
                            )
                        elif any(abs(fg.width - float(l_p)) > geom_tol for fg in fingers):
                            param_geom_errs += 1
                            viols.append(
                                Violation(
                                    "gate2_lvs_lite",
                                    "PARAM_GEOMETRY_MISMATCH",
                                    "CRITICAL",
                                    f"MOS '{dev.name}' param l_um={float(l_p):.3f} != drawn POLY finger widths {[round(f.width, 3) for f in fingers]}",
                                    dbb.to_list(),
                                )
                            )
        elif base_kind == "resistor":
            rw_p = dev.params.get("w_um")
            sl_p = dev.params.get("seg_l_um")
            res_rects = [
                r
                for r in rects_by_layer_all.get("RES", [])
                if r.x0 >= dbb.x0 - 0.05 and r.y0 >= dbb.y0 - 0.05 and r.x1 <= dbb.x1 + 0.05 and r.y1 <= dbb.y1 + 0.05
            ]
            if res_rects and _valid_pos_num(rw_p):
                if any(abs(min(r.width, r.height) - float(rw_p)) > geom_tol for r in res_rects):
                    param_geom_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "PARAM_GEOMETRY_MISMATCH",
                            "CRITICAL",
                            f"Resistor '{dev.name}' param w_um={float(rw_p):.3f} disagrees with drawn RES strips",
                            dbb.to_list(),
                        )
                    )
            if res_rects and _valid_pos_num(sl_p):
                if any(abs(max(r.width, r.height) - float(sl_p)) > geom_tol for r in res_rects):
                    param_geom_errs += 1
                    viols.append(
                        Violation(
                            "gate2_lvs_lite",
                            "PARAM_GEOMETRY_MISMATCH",
                            "CRITICAL",
                            f"Resistor '{dev.name}' param seg_l_um={float(sl_p):.3f} disagrees with drawn RES strip lengths",
                            dbb.to_list(),
                        )
                    )

    # 7. Verify Top-Down Parent-Child Interface Pin-Abutment Contracts (zero-crossover inter-block alignment!)
    iface_errs = 0
    for ic in cell.interface_contracts:
        prev_coord: Optional[float] = None
        for sig in ic.ordered_signals:
            sp = ic.source_pins.get(sig)
            tp = ic.target_pins.get(sig)
            if not sp or not tp:
                iface_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "INTERFACE_PIN_MISSING",
                        "CRITICAL",
                        f"Interface contract '{ic.name}' ({ic.source_block}->{ic.target_block}) missing pin '{sig}'",
                    )
                )
                continue
            sb, tb = BBox(*sp), BBox(*tp)
            if ic.axis.upper() == "V":
                # Shared vertical edge x=edge_coord_um; pins align along Y!
                align_err = abs(sb.cy - tb.cy)
                edge_err = max(abs(sb.x1 - ic.edge_coord_um), abs(tb.x0 - ic.edge_coord_um))
                w_src, w_tgt = sb.height, tb.height
                order_coord = sb.cy
            else:
                # Shared horizontal edge y=edge_coord_um; pins align along X!
                align_err = abs(sb.cx - tb.cx)
                edge_err = max(abs(sb.y1 - ic.edge_coord_um), abs(tb.y0 - ic.edge_coord_um))
                w_src, w_tgt = sb.width, tb.width
                order_coord = sb.cx
            if align_err > ic.max_misalign_um + 1e-6 or edge_err > ic.max_misalign_um + 1e-6:
                iface_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "INTERFACE_PIN_MISALIGNED",
                        "CRITICAL",
                        f"Interface '{ic.name}' signal '{sig}' misaligned (center_err={align_err:.4f}um, edge_err={edge_err:.4f}um > {ic.max_misalign_um:.3f}um)",
                        sp,
                    )
                )
            if abs(w_src - ic.pin_width_um) > 0.05 or abs(w_tgt - ic.pin_width_um) > 0.05:
                iface_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "INTERFACE_PIN_WIDTH_MISMATCH",
                        "HIGH",
                        f"Interface '{ic.name}' signal '{sig}' pin widths ({w_src:.3f}/{w_tgt:.3f}um) != contract {ic.pin_width_um:.3f}um",
                        sp,
                    )
                )
            if prev_coord is not None and abs(abs(order_coord - prev_coord) - ic.pin_pitch_um) > 0.15:
                iface_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "INTERFACE_PIN_ORDER_OR_PITCH_MISMATCH",
                        "HIGH",
                        f"Interface '{ic.name}' signal '{sig}' pitch {abs(order_coord - prev_coord):.3f}um != contract {ic.pin_pitch_um:.3f}um",
                        sp,
                    )
                )
            prev_coord = order_coord

    # 8. Circuit-Equivalence Active Device-Count Lock (prevents silently adding/removing active devices for symmetry!)
    device_count_errs = 0
    if cell.expected_devices:
        actual_active: Dict[str, int] = {}
        for dev in cell.devices:
            if dev.is_dummy:
                continue
            k = dev.kind.replace("dummy_", "")
            actual_active[k] = actual_active.get(k, 0) + 1
        all_kinds = sorted(set(cell.expected_devices.keys()) | set(actual_active.keys()))
        for k in all_kinds:
            exp_n = int(cell.expected_devices.get(k, 0))
            act_n = int(actual_active.get(k, 0))
            if act_n != exp_n:
                device_count_errs += 1
                viols.append(
                    Violation(
                        "gate2_lvs_lite",
                        "DEVICE_COUNT_MISMATCH",
                        "CRITICAL",
                        f"Active '{k}' count mismatch: layout has {act_n}, schematic contract expects {exp_n} (never alter circuit devices for visual symmetry!)",
                    )
                )

    status = "PASS" if len(viols) == 0 else "FAIL"
    return GateResult(
        name="Gate 2 · Geometric LVS-Lite",
        status=status,
        metrics={
            "expected_ports": len(expected_ports),
            "drawn_ports": len(drawn_ports),
            "missing_ports": len(missing_ports),
            "extra_ports": len(extra_ports),
            "floating_shapes": floating_shapes,
            "unattached_pins": unattached_pins,
            "physical_shorts": physical_shorts,
            "physical_opens": physical_opens,
            "terminal_errs": terminal_errs,
            "dummy_errs": dummy_errs,
            "param_geom_errs": param_geom_errs,
            "interface_errs": iface_errs,
            "device_count_errs": device_count_errs,
            "extracted_conductors": len(comp_nets),
        },
        violations=viols,
    )


# ---------------------------------------------------------------------------
# Gate 3: 5 Clear Area/Density Metrics & Unexplained Void Radar
# ---------------------------------------------------------------------------

def _largest_empty_rect_on_grid(occ: List[List[bool]], x0: float, y0: float, dx: float, dy: float) -> Tuple[float, BBox]:
    nrows = len(occ)
    ncols = len(occ[0]) if nrows else 0
    heights = [0] * ncols
    best_area = 0.0
    best_box = BBox(x0, y0, x0, y0)

    for r in range(nrows):
        for c in range(ncols):
            heights[c] = 0 if occ[r][c] else heights[c] + 1
        stack: List[int] = []
        for c in range(ncols + 1):
            cur_h = heights[c] if c < ncols else 0
            while stack and heights[stack[-1]] > cur_h:
                h = heights[stack.pop()]
                left = (stack[-1] + 1) if stack else 0
                w = c - left
                area_um2 = (w * dx) * (h * dy)
                if area_um2 > best_area:
                    best_area = area_um2
                    best_box = BBox(
                        round(x0 + left * dx, 3),
                        round(y0 + (r - h + 1) * dy, 3),
                        round(x0 + c * dx, 3),
                        round(y0 + (r + 1) * dy, 3),
                    )
            stack.append(c)
    return best_area, best_box


def _raster_fill_pct(boxes: List[BBox], bb: BBox, nx: int = 120, ny: int = 120) -> Tuple[float, List[List[bool]]]:
    dx = bb.width / nx if bb.width > 0 else 1.0
    dy = bb.height / ny if bb.height > 0 else 1.0
    occ = [[False] * nx for _ in range(ny)]
    for bx in boxes:
        if bx.width <= 0 or bx.height <= 0:
            continue
        c0 = max(0, int((bx.x0 - bb.x0) / dx))
        c1 = min(nx - 1, int((bx.x1 - bb.x0) / dx))
        r0 = max(0, int((bx.y0 - bb.y0) / dy))
        r1 = min(ny - 1, int((bx.y1 - bb.y0) / dy))
        for rr in range(r0, r1 + 1):
            row = occ[rr]
            for cc in range(c0, c1 + 1):
                row[cc] = True
    filled = sum(sum(1 for x in row if x) for row in occ)
    return round(100.0 * filled / (nx * ny), 2), occ


def check_density(cell: LayoutCell, pdk: PDKProfile) -> GateResult:
    viols: List[Violation] = []
    bb = cell.bbox(include_pr_boundary=True)
    total_area = max(bb.area, 1e-6)
    aspect = round(max(bb.width / max(bb.height, 1e-6), bb.height / max(bb.width, 1e-6)), 2)

    nx, ny = 120, 120
    dx = bb.width / nx if bb.width > 0 else 1.0
    dy = bb.height / ny if bb.height > 0 else 1.0

    # 1. Active Area Ratio (unexpanded union of DIFF + TAP + POLY + MIM)
    active_boxes = [r.bbox for r in cell.rects if r.layer in ("DIFF", "TAP", "POLY", "MIM")]
    active_area_ratio_pct, _ = _raster_fill_pct(active_boxes, bb, nx=nx, ny=ny)

    # 2. Device Footprint Ratio (unexpanded raw devices + guard ring bars)
    raw_dev_boxes: List[BBox] = [d.bbox for d in cell.devices]
    for g in cell.guard_rings:
        ob, ib = BBox(*g.outer_bbox), BBox(*g.inner_bbox)
        raw_dev_boxes.extend([
            BBox(ob.x0, ob.y0, ob.x1, ib.y0),
            BBox(ob.x0, ib.y1, ob.x1, ob.y1),
            BBox(ob.x0, ib.y0, ib.x0, ib.y1),
            BBox(ib.x1, ib.y0, ob.x1, ib.y1),
        ])
    device_footprint_ratio_pct, raw_occ = _raster_fill_pct(raw_dev_boxes, bb, nx=nx, ny=ny)
    dev_void_area, dev_void_box = _largest_empty_rect_on_grid(raw_occ, bb.x0, bb.y0, dx, dy)
    device_only_void_ratio = round(dev_void_area / total_area, 4)

    # 3. Effective Occupancy (halo-expanded for unexplained void detection; honors intentional keepouts!)
    halo = max(0.45, pdk.layer_spacing("M1") * 2.5)
    eff_boxes: List[BBox] = []
    for m in cell.macros:
        eff_boxes.append(m.bbox.expand(halo))
    for d in cell.devices:
        eff_boxes.append(d.bbox.expand(halo))
    for g in cell.guard_rings:
        ob, ib = BBox(*g.outer_bbox), BBox(*g.inner_bbox)
        eff_boxes.extend([
            BBox(ob.x0, ob.y0, ob.x1, ib.y0).expand(halo),
            BBox(ob.x0, ib.y1, ob.x1, ob.y1).expand(halo),
            BBox(ob.x0, ib.y0, ib.x0, ib.y1).expand(halo),
            BBox(ib.x1, ib.y0, ob.x1, ib.y1).expand(halo),
        ])
    for r in cell.rects:
        if r.layer in ("M2", "M3", "M4", "M5", "MIM", "NW"):
            eff_boxes.append(r.bbox.expand(halo * 0.6))

    effective_occupancy_pct, occ = _raster_fill_pct(eff_boxes, bb, nx=nx, ny=ny)
    void_area, void_box = _largest_empty_rect_on_grid(occ, bb.x0, bb.y0, dx, dy)
    void_ratio = round(void_area / total_area, 4)

    # 4. Per-layer raw geometric fill density (%)
    per_layer_density: Dict[str, float] = {}
    for lyr in ("POLY", "M1", "M2", "M3", "M4", "M5", "M6"):
        lboxes = [r.bbox for r in cell.rects if r.layer == lyr]
        if lboxes:
            pct, _ = _raster_fill_pct(lboxes, bb, nx=80, ny=80)
            per_layer_density[lyr] = pct

    target_occ = float(cell.metadata.get("target_occupancy_pct", cell.metadata.get("target_utilization_pct", pdk.reliability["target_macro_utilization_pct"])))
    max_void = float(cell.metadata.get("max_unexplained_void_ratio", pdk.reliability["max_unexplained_void_ratio"]))
    max_dev_void = float(cell.metadata.get("max_device_only_void_ratio", 0.22))
    max_aspect = float(cell.metadata.get("max_aspect_ratio", 4.0))

    if effective_occupancy_pct < target_occ:
        viols.append(
            Violation(
                "gate3_density",
                "LOW_EFFECTIVE_OCCUPANCY",
                "HIGH",
                f"Effective occupancy {effective_occupancy_pct:.1f}% < target {target_occ:.1f}% (compress unexplained dead space!)",
                void_box.to_list(),
            )
        )
    if void_ratio > max_void:
        viols.append(
            Violation(
                "gate3_density",
                "LARGE_EMPTY_VOID",
                "HIGH",
                f"Largest unexplained empty void covers {void_ratio*100:.1f}% of cell area (> max {max_void*100:.1f}%) at {void_box.to_list()}",
                void_box.to_list(),
            )
        )
    if device_only_void_ratio > max_dev_void:
        viols.append(
            Violation(
                "gate3_density",
                "LARGE_DEVICE_ONLY_VOID",
                "HIGH",
                f"Device-only empty void (ignoring routing wires!) covers {device_only_void_ratio*100:.1f}% of cell area (> max {max_dev_void*100:.1f}%) at {dev_void_box.to_list()}",
                dev_void_box.to_list(),
            )
        )
    if aspect > max_aspect:
        viols.append(
            Violation(
                "gate3_density",
                "EXTREME_ASPECT_RATIO",
                "MEDIUM",
                f"Aspect ratio {aspect:.2f}:1 exceeds {max_aspect:.1f}:1 (increases gradient mismatch and wire R)",
                bb.to_list(),
            )
        )

    status = "PASS" if len(viols) == 0 else "FAIL"
    return GateResult(
        name="Gate 3 · Density & Void Radar",
        status=status,
        metrics={
            "width_um": round(bb.width, 2),
            "height_um": round(bb.height, 2),
            "area_um2": round(total_area, 2),
            "aspect_ratio": aspect,
            "active_area_ratio_pct": active_area_ratio_pct,
            "device_footprint_ratio_pct": device_footprint_ratio_pct,
            "effective_occupancy_pct": effective_occupancy_pct,
            "target_occupancy_pct": target_occ,
            "largest_void_ratio": void_ratio,
            "largest_void_bbox": void_box.to_list(),
            "device_only_void_ratio": device_only_void_ratio,
            "device_only_void_bbox": dev_void_box.to_list(),
            "per_layer_density_pct": per_layer_density,
        },
        violations=viols,
    )


# ---------------------------------------------------------------------------
# Net Parasitic Helper
# ---------------------------------------------------------------------------

def _estimate_net_rc(cell: LayoutCell, pdk: PDKProfile, net_name: str, is_power: bool = False) -> Dict[str, Any]:
    total_len = 0.0
    total_r = 0.0
    total_c = 0.0
    total_via_cuts = 0
    layers_used: Set[str] = set()
    wire_rects: List[Rect] = []
    power_trunk_rs: List[float] = []

    for r in cell.rects:
        if r.net != net_name or r.layer not in ROUTING_METAL_LAYERS:
            continue
        if r.role in ("device", "guard", "mim", "mim_route", "shield", "notch_fill") or r.role.endswith("_pad"):
            continue
        wire_rects.append(r)
        layers_used.add(r.layer)
        lspec = pdk.layer(r.layer)
        length = r.max_dim
        width = max(r.min_dim, 1e-4)
        total_len += length
        r_sq = float(lspec.get("r_sheet_ohm_sq", 0.1))
        c_area = float(lspec.get("c_area_fF_um2", 0.02))
        c_fringe = float(lspec.get("c_fringe_fF_um", 0.04))
        seg_r = r_sq * (length / width)
        total_r += seg_r
        if r.role == "power":
            power_trunk_rs.append(seg_r)
        total_c += c_area * (length * width) + 2.0 * c_fringe * (length + width)

    via_r_by_type: Dict[str, Tuple[int, float]] = {}
    for va in cell.vias:
        if va.net != net_name or va.role in ("device", "guard", "shield"):
            continue
        vspec = pdk.via(va.via_type)
        cuts = max(1, va.total_cuts)
        total_via_cuts += cuts
        rv = float(vspec.get("r_via_ohm", 3.5))
        prev_c, _ = via_r_by_type.get(va.via_type, (0, rv))
        via_r_by_type[va.via_type] = (prev_c + cuts, rv)
        if not is_power:
            total_r += rv / cuts

    if is_power:
        trunk_r = max(power_trunk_rs) if power_trunk_rs else total_r
        via_r = sum(rv / max(1, tc) for tc, rv in via_r_by_type.values())
        eff_r = trunk_r + via_r
    else:
        eff_r = total_r

    return {
        "length_um": round(total_len, 3),
        "r_ohm": round(eff_r, 3),
        "c_total_fF": round(total_c, 3),
        "via_cuts": total_via_cuts,
        "layers": sorted(layers_used),
        "rects": wire_rects,
    }


# ---------------------------------------------------------------------------
# Gate 4: 7-Item Physical & Reliability Risk Pre-Screen (BeyondDRC-Inspired)
# ---------------------------------------------------------------------------

def compute_matching_group_lod_audit(
    cell: LayoutCell,
    pdk: PDKProfile,
    mg: MatchingGroup,
) -> Dict[str, Any]:
    """Compute geometric BSIM4 LOD (SA/SB) diffusion-edge stress symmetry for a MOS MatchingGroup.

    Groups all active & dummy MOS instances on the same row and continuous abutted active strip
    (touching x-boundaries within 0.05 um or sharing `left_abut`/`right_abut`), evaluates every
    active finger's exact distance (`sa`, `sb`) to the outer diffusion edges clamped at
    `lod_saturation_um` (default 5.0 um), and compares per-member BSIM4 inverse-distance stress
    `mean(0.5 * (1/sa + 1/sb))`.
    """
    dev_map: Dict[str, DeviceInstance] = {d.name: d for d in cell.devices}
    mos_kinds = {"nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos", "dummy_nmos", "dummy_pmos"}
    lod_sat_um = float(pdk.reliability.get("lod_saturation_um", 5.0))

    # Collect active MOS devices by matching-group member
    member_mos: Dict[str, List[DeviceInstance]] = {}
    for mname, dnames in mg.members.items():
        devs = [
            dev_map[dn] for dn in dnames
            if dn in dev_map and not dev_map[dn].is_dummy and dev_map[dn].kind in mos_kinds
        ]
        if devs:
            member_mos[mname] = devs
    if len(member_mos) < 2:
        return {
            "applicable": False,
            "lod_status": "NOT_APPLICABLE",
            "lod_stress_delta_pct": 0.0,
            "lod_saturation_um": lod_sat_um,
            "member_profiles": {},
        }

    # Build continuous shared-OD strips across ALL MOS devices (active + dummy) of same base flavor & y-row
    def _base_flavor(k: str) -> str:
        return "pmos" if "pmos" in k else "nmos"

    all_mos = [d for d in cell.devices if d.kind in mos_kinds]
    row_buckets: Dict[Tuple[str, int], List[DeviceInstance]] = {}
    for d in all_mos:
        rk = (_base_flavor(d.kind), int(round(d.cy * 5.0)))  # 0.2 um y-row tolerance
        row_buckets.setdefault(rk, []).append(d)

    # Map device name -> continuous OD strip (strip_x0, strip_x1, strip_size)
    dev_strip: Dict[str, Tuple[float, float, int]] = {}
    for _rk, rdevs in row_buckets.items():
        rdevs.sort(key=lambda d: (d.x0, d.x1))
        cur_strip: List[DeviceInstance] = []
        for d in rdevs:
            if not cur_strip:
                cur_strip = [d]
                continue
            prev = cur_strip[-1]
            # Contiguous shared OD strip iff x-intervals abut/touch within 0.05 um AND same row heights
            if d.x0 <= prev.x1 + 0.05 and abs(d.y0 - prev.y0) <= 0.25 and abs(d.y1 - prev.y1) <= 0.25:
                cur_strip.append(d)
            else:
                sx0 = min(u.x0 for u in cur_strip)
                sx1 = max(u.x1 for u in cur_strip)
                for u in cur_strip:
                    dev_strip[u.name] = (sx0, sx1, len(cur_strip))
                cur_strip = [d]
        if cur_strip:
            sx0 = min(u.x0 for u in cur_strip)
            sx1 = max(u.x1 for u in cur_strip)
            for u in cur_strip:
                dev_strip[u.name] = (sx0, sx1, len(cur_strip))

    member_profiles: Dict[str, Dict[str, Any]] = {}
    for mname, devs in member_mos.items():
        inv_s_vals: List[float] = []
        sa_all: List[float] = []
        sb_all: List[float] = []
        outer_active_units = 0
        shared_strip_units = 0
        for d in devs:
            bf = _base_flavor(d.kind)
            dspec = pdk.devices.get(bf, {})
            sd_w = float(dspec.get("sd_width_um", 0.54))
            od_edge = float(dspec.get("lod_outer_sd_um", 0.48))
            nf = max(1, int(round(float(d.params.get("nf", 1)))))
            l_um = max(0.05, float(d.params.get("l_um", 0.5)))
            pitch = l_um + sd_w

            sx0, sx1, scnt = dev_strip.get(d.name, (d.x0, d.x1, 1))
            if scnt > 1:
                shared_strip_units += 1
            left_dist = max(0.0, d.x0 - sx0)
            right_dist = max(0.0, sx1 - d.x1)
            unit_min_s = float("inf")
            for k in range(nf):
                sa_k = min(lod_sat_um, left_dist + od_edge + k * pitch)
                sb_k = min(lod_sat_um, right_dist + od_edge + (nf - 1 - k) * pitch)
                sa_k = max(sa_k, 0.05)
                sb_k = max(sb_k, 0.05)
                sa_all.append(round(sa_k, 4))
                sb_all.append(round(sb_k, 4))
                inv_s_vals.append(0.5 * (1.0 / sa_k + 1.0 / sb_k))
                unit_min_s = min(unit_min_s, sa_k, sb_k)
            if scnt > 1 and unit_min_s < lod_sat_um - 1e-4:
                outer_active_units += 1

        mean_inv_s = sum(inv_s_vals) / max(len(inv_s_vals), 1)
        member_profiles[mname] = {
            "units": len(devs),
            "shared_strip_units": shared_strip_units,
            "unsaturated_edge_units": outer_active_units,
            "min_sa_um": round(min(sa_all), 4) if sa_all else None,
            "min_sb_um": round(min(sb_all), 4) if sb_all else None,
            "mean_inv_s_um_inv": round(mean_inv_s, 6),
        }

    stresses = [p["mean_inv_s_um_inv"] for p in member_profiles.values()]
    s_max = max(stresses) if stresses else 0.0
    s_min = min(stresses) if stresses else 0.0
    delta_pct = round(100.0 * (s_max - s_min) / max(s_max, 1e-9), 2) if s_max > 1e-9 else 0.0
    limit_pct = float(mg.max_lod_stress_delta_pct) if mg.max_lod_stress_delta_pct is not None else 5.0
    if delta_pct <= limit_pct + 1e-6:
        lod_st = "PASS"
    elif mg.require_lod_symmetry:
        lod_st = "FAIL"
    else:
        lod_st = "WARNING_UNBALANCED"

    return {
        "applicable": True,
        "lod_status": lod_st,
        "lod_enforced": bool(mg.require_lod_symmetry),
        "lod_limit_pct": round(limit_pct, 2),
        "lod_stress_delta_pct": delta_pct,
        "lod_saturation_um": lod_sat_um,
        "member_profiles": member_profiles,
    }


def check_beyond_drc(cell: LayoutCell, pdk: PDKProfile) -> Tuple[GateResult, float]:
    viols: List[Violation] = []
    subchecks: Dict[str, Dict[str, Any]] = {}
    rel = pdk.reliability
    min_vias_pwr = int(rel["min_vias_power"])
    min_vias_sig = int(rel["min_vias_signal_critical"])
    pwr_set = set(cell.power_nets)
    crit_set = set(cell.critical_signal_nets) | {nb.net for nb in cell.net_budgets}

    # 1. Via Redundancy
    v_fail = 0
    for va in cell.vias:
        if va.role in ("device", "guard"):
            continue
        is_pwr = va.role == "power" or va.net in pwr_set
        is_crit = va.role == "signal_critical" or va.net in crit_set
        if is_pwr and va.total_cuts < min_vias_pwr:
            v_fail += 1
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "SINGLE_OR_LOW_POWER_VIA",
                    "CRITICAL",
                    f"Power via {va.via_type} on '{va.net}' has {va.total_cuts} cuts < required {min_vias_pwr}",
                    [va.cx - 0.3, va.cy - 0.3, va.cx + 0.3, va.cy + 0.3],
                )
            )
        elif (not is_pwr) and is_crit and va.total_cuts < min_vias_sig:
            v_fail += 1
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "SINGLE_CRITICAL_VIA",
                    "HIGH",
                    f"Critical signal via {va.via_type} on '{va.net}' has {va.total_cuts} cut(s) < required {min_vias_sig}",
                    [va.cx - 0.3, va.cy - 0.3, va.cx + 0.3, va.cy + 0.3],
                )
            )
    subchecks["1_via_redundancy"] = {
        "status": "PASS" if v_fail == 0 else "FAIL",
        "detail": f"power>={min_vias_pwr}, critical>={min_vias_sig}; failures={v_fail}",
    }

    # 2. EM Current Density & Collector Tap-Span Distribution
    em_fail = 0
    for nb in cell.net_budgets:
        if nb.i_rms_mA <= 0 and nb.max_via_tap_span_um is None:
            continue
        net_wires = [r for r in cell.rects if r.net == nb.net and r.layer in ROUTING_METAL_LAYERS and r.role in ("power", "route")]
        if nb.i_rms_mA > 0 and net_wires:
            long_wires = [r for r in net_wires if r.max_dim >= 1.5] or net_wires
            max_cap_mA = max(r.min_dim * float(pdk.layer(r.layer).get("j_max_mA_um", 1.0)) for r in long_wires)
            min_cap_mA = min(r.min_dim * float(pdk.layer(r.layer).get("j_max_mA_um", 1.0)) for r in long_wires)
            check_cap = min_cap_mA if nb.role in ("POWER", "GROUND") else max_cap_mA
            if check_cap + 1e-6 < nb.i_rms_mA:
                em_fail += 1
                worst = min(long_wires, key=lambda rr: rr.min_dim * float(pdk.layer(rr.layer).get("j_max_mA_um", 1.0)))
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "EM_WIDTH_VIOLATION",
                        "CRITICAL",
                        f"Net '{nb.net}' I_rms={nb.i_rms_mA:.2f}mA exceeds EM capacity {check_cap:.2f}mA on {worst.layer} (w={worst.min_dim:.2f}um)",
                        worst.bbox.to_list(),
                    )
                )
        if nb.i_rms_mA > 0:
            vias_by_type: Dict[str, int] = {}
            for va in cell.vias:
                if va.net == nb.net and va.role not in ("device", "guard"):
                    vias_by_type[va.via_type] = vias_by_type.get(va.via_type, 0) + va.total_cuts
            for vt, total_c in vias_by_type.items():
                cap_v = total_c * float(pdk.via(vt).get("i_max_mA_per_cut", 0.25))
                if cap_v + 1e-6 < nb.i_rms_mA:
                    em_fail += 1
                    viols.append(
                        Violation(
                            "gate4_beyond_drc",
                            "EM_VIA_VIOLATION",
                            "CRITICAL",
                            f"Net '{nb.net}' via {vt} total cuts={total_c} capacity={cap_v:.2f}mA < I_rms={nb.i_rms_mA:.2f}mA",
                        )
                    )
        # Collector / power-stripe tap distribution check (catches vias bunched on one end of a long stripe!)
        if nb.max_via_tap_span_um is not None and net_wires:
            net_vias = [va for va in cell.vias if va.net == nb.net]
            for bar in net_wires:
                if bar.max_dim <= nb.max_via_tap_span_um:
                    continue
                is_horiz = bar.width >= bar.height
                lo, hi = (bar.x0, bar.x1) if is_horiz else (bar.y0, bar.y1)
                taps: List[float] = []
                for va in net_vias:
                    vspec = pdk.via(va.via_type)
                    if bar.layer not in (vspec["bottom_layer"], vspec["top_layer"]):
                        continue
                    if bar.x0 - 0.15 <= va.cx <= bar.x1 + 0.15 and bar.y0 - 0.15 <= va.cy <= bar.y1 + 0.15:
                        taps.append(va.cx if is_horiz else va.cy)
                taps = sorted(set(round(t, 4) for t in taps))
                if not taps:
                    worst_d = bar.max_dim
                else:
                    internal_half = [0.5 * (b - a) for a, b in zip(taps, taps[1:])]
                    worst_d = max([taps[0] - lo, hi - taps[-1]] + internal_half)
                if worst_d > nb.max_via_tap_span_um + 1e-6:
                    em_fail += 1
                    viols.append(
                        Violation(
                            "gate4_beyond_drc",
                            "VIA_TAP_SPAN_EXCESS",
                            "HIGH",
                            f"Net '{nb.net}' {bar.layer} stripe (len={bar.max_dim:.2f}um) has worst tap distance {worst_d:.2f}um > limit {nb.max_via_tap_span_um:.2f}um (distribute via clusters along stripe!)",
                            bar.bbox.to_list(),
                        )
                    )
    subchecks["2_em_current_density"] = {
        "status": "PASS" if em_fail == 0 else "FAIL",
        "detail": f"checked {sum(1 for nb in cell.net_budgets if nb.i_rms_mA > 0 or nb.max_via_tap_span_um is not None)} current/collector nets; failures={em_fail}",
    }

    # 3. Guard Ring & Mixed-Signal Isolation
    iso_fail = 0
    min_gr_w = float(rel["min_guard_ring_width_um"])
    min_ad_sep = float(rel["min_analog_digital_sep_um"])
    if not cell.guard_rings:
        iso_fail += 1
        viols.append(Violation("gate4_beyond_drc", "MISSING_GUARD_RING", "HIGH", "No closed guard ring found in analog cell"))
    else:
        for gr in cell.guard_rings:
            if gr.ring_width_um < min_gr_w - 1e-6:
                iso_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "NARROW_GUARD_RING",
                        "HIGH",
                        f"Guard ring '{gr.name}' width {gr.ring_width_um:.2f}um < min {min_gr_w:.2f}um",
                        gr.outer_bbox,
                    )
                )
    analog_devs = [d for d in cell.devices if d.domain == "analog"]
    digital_devs = [d for d in cell.devices if d.domain == "digital"]
    if analog_devs and digital_devs:
        min_gap = min(a.bbox.gap_to(dg.bbox) for a in analog_devs for dg in digital_devs)
        if min_gap < min_ad_sep - 1e-6:
            iso_fail += 1
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "ANALOG_DIGITAL_TOO_CLOSE",
                    "CRITICAL",
                    f"Analog-to-Digital spacing {min_gap:.2f}um < required {min_ad_sep:.2f}um",
                )
            )
        has_dig_moat = any(gr.domain == "digital" and gr.kind in ("TRIPLE_MOAT", "PSUB", "NW") for gr in cell.guard_rings)
        if not has_dig_moat:
            iso_fail += 1
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "MISSING_DIGITAL_MOAT",
                    "CRITICAL",
                    "Digital devices present without dedicated digital isolation moat/guard ring",
                )
            )
    subchecks["3_isolation_guard_rings"] = {
        "status": "PASS" if iso_fail == 0 else "FAIL",
        "detail": f"guard_rings={len(cell.guard_rings)}, mixed_signal={bool(analog_devs and digital_devs)}; failures={iso_fail}",
    }

    # 4. Matching 1st & 2nd-Order Spatial Moments, Orientation & Flanking Dummy (LOD/OSE)
    dev_map: Dict[str, DeviceInstance] = {d.name: d for d in cell.devices}
    match_fail = 0
    max_cerr_default = float(rel["max_centroid_err_um"])
    centroid_summaries: List[str] = []
    matching_group_audits: List[Dict[str, Any]] = []
    for mg in cell.matching_groups:
        max_cerr = min(max_cerr_default, float(mg.max_centroid_err_um)) if mg.max_centroid_err_um is not None else max_cerr_default
        member_centroids: Dict[str, Tuple[float, float]] = {}
        member_moments: Dict[str, Tuple[float, float, float]] = {}  # (rms_x, rms_y, cov_xy)
        active_devs_mg: List[DeviceInstance] = []
        member_counts: Dict[str, int] = {}
        mg_v_start = len(viols)
        for mname, dnames in mg.members.items():
            insts = [dev_map[dn] for dn in dnames if dn in dev_map]
            member_counts[mname] = len(insts)
            if not insts:
                match_fail += 1
                viols.append(Violation("gate4_beyond_drc", "EMPTY_MATCH_MEMBER", "HIGH", f"Matching group '{mg.name}' member '{mname}' has 0 devices"))
                continue
            active_devs_mg.extend(insts)
            cx = sum(i.cx for i in insts) / len(insts)
            cy = sum(i.cy for i in insts) / len(insts)
            rms_x = math.sqrt(sum((i.cx - cx) ** 2 for i in insts) / len(insts))
            rms_y = math.sqrt(sum((i.cy - cy) ** 2 for i in insts) / len(insts))
            cov_xy = sum((i.cx - cx) * (i.cy - cy) for i in insts) / len(insts)
            member_centroids[mname] = (cx, cy)
            member_moments[mname] = (rms_x, rms_y, cov_xy)

        keys = list(member_centroids.keys())
        worst_dx, worst_dy = 0.0, 0.0
        worst_rms_ratio = 1.0
        worst_cov_diff = 0.0
        if len(keys) < 2:
            match_fail += 1
            centroid_st = "FAIL"
            rms_st = "FAIL"
            cov_st = "FAIL"
            rms_txt = "N/A(<2_members)"
            centroid_summaries.append(f"{mg.name}(INVALID_MEMBERS={len(keys)})")
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "INVALID_SINGLE_MEMBER_MATCH_GROUP",
                    "CRITICAL",
                    f"Matching group '{mg.name}' has only {len(keys)} active member(s) (< 2 required for matching; single-member groups cannot pass RMS=1.0!)",
                )
            )
            has_pmos_mg = any(d.kind in ("pmos", "rf_pmos") for d in active_devs_mg)
            matching_group_audits.append(
                {
                    "name": mg.name,
                    "pattern": mg.pattern,
                    "active_unit_counts": member_counts,
                    "centroid_dx_um": None,
                    "centroid_dy_um": None,
                    "rms_ratio": None,
                    "rms_ratio_text": rms_txt,
                    "cov_xy_delta_um2": None,
                    "centroid_status": centroid_st,
                    "second_order_rms_status": rms_st,
                    "second_order_limit": mg.max_rms_ratio,
                    "second_order_reason": mg.second_order_reason,
                    "cov_xy_status": cov_st,
                    "cov_xy_limit": mg.max_cov_xy_delta_um2,
                    "has_pmos": has_pmos_mg,
                    "wpe_enabled": bool(mg.require_wpe_symmetry),
                    "wpe_status": "FAIL" if has_pmos_mg else "NOT_APPLICABLE",
                }
            )
            continue
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                ki, kj = keys[i], keys[j]
                worst_dx = max(worst_dx, abs(member_centroids[ki][0] - member_centroids[kj][0]))
                worst_dy = max(worst_dy, abs(member_centroids[ki][1] - member_centroids[kj][1]))
                rxi, ryi, cxyi = member_moments[ki]
                rxj, ryj, cxyj = member_moments[kj]
                for ra, rb in ((rxi, rxj), (ryi, ryj)):
                    if ra <= 1e-6 and rb <= 1e-6:
                        ratio = 1.0
                    elif min(ra, rb) <= 1e-6:
                        ratio = float("inf")
                    else:
                        ratio = max(ra, rb) / min(ra, rb)
                    worst_rms_ratio = max(worst_rms_ratio, ratio)
                worst_cov_diff = max(worst_cov_diff, abs(cxyi - cxyj))
        rms_txt = "inf" if math.isinf(worst_rms_ratio) else f"{worst_rms_ratio:.2f}"
        centroid_summaries.append(f"{mg.name}(dX={worst_dx:.3f},dY={worst_dy:.3f},rmsR={rms_txt})")

        centroid_st = "PASS"
        if worst_dx > max_cerr + 1e-6 or worst_dy > max_cerr + 1e-6:
            match_fail += 1
            centroid_st = "FAIL"
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "CENTROID_MISMATCH",
                    "CRITICAL",
                    f"Matching group '{mg.name}' centroid error dX={worst_dx:.3f}um, dY={worst_dy:.3f}um > max {max_cerr:.3f}um",
                )
            )
        min_cnt = min(member_counts.values()) if member_counts else 0
        if mg.max_rms_ratio is not None:
            if worst_rms_ratio > mg.max_rms_ratio + 1e-6:
                match_fail += 1
                rms_st = "FAIL"
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "SECOND_ORDER_MOMENT_MISMATCH",
                        "HIGH",
                        f"Matching group '{mg.name}' 2nd-order spatial spread ratio={rms_txt} > limit {mg.max_rms_ratio:.2f} (1st-order centroid alone does not cancel quadratic gradients!)",
                    )
                )
            else:
                rms_st = "PASS"
        elif min_cnt < 2 or mg.second_order_applicability == "NOT_APPLICABLE":
            rms_st = "NOT_APPLICABLE"
        else:
            rms_st = "NOT_CHECKED"

        if mg.max_cov_xy_delta_um2 is not None:
            if worst_cov_diff > mg.max_cov_xy_delta_um2 + 1e-6:
                match_fail += 1
                cov_st = "FAIL"
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "COV_XY_GRADIENT_ASYMMETRY",
                        "MEDIUM",
                        f"Matching group '{mg.name}' xy-covariance delta={worst_cov_diff:.3f}um^2 > limit {mg.max_cov_xy_delta_um2:.3f}um^2",
                    )
                )
            else:
                cov_st = "PASS"
        else:
            n_rows_mg = len({round(d.cy, 1) for d in active_devs_mg}) if active_devs_mg else 0
            cov_st = "NOT_APPLICABLE" if (min_cnt < 4 or n_rows_mg < 2) else "NOT_CHECKED"

        has_pmos_mg = any(d.kind in ("pmos", "rf_pmos") for d in active_devs_mg)
        lod_info = compute_matching_group_lod_audit(cell, pdk, mg)
        if lod_info["lod_status"] == "FAIL":
            match_fail += 1
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "LOD_EDGE_ENVIRONMENT_ASYMMETRY",
                    "HIGH",
                    (
                        f"Matching group '{mg.name}' BSIM4 LOD (SA/SB) stress mismatch="
                        f"{lod_info['lod_stress_delta_pct']:.2f}% > limit {lod_info['lod_limit_pct']:.2f}% "
                        f"(outer vs inner shared-OD slots unbalanced; use 2D common-centroid, "
                        f"extended end dummies >= {lod_info['lod_saturation_um']:.1f}um, or isolated OD)"
                    ),
                )
            )
        matching_group_audits.append(
            {
                "name": mg.name,
                "pattern": mg.pattern,
                "active_unit_counts": member_counts,
                "centroid_dx_um": round(worst_dx, 4),
                "centroid_dy_um": round(worst_dy, 4),
                "rms_ratio": None if math.isinf(worst_rms_ratio) else round(worst_rms_ratio, 4),
                "rms_ratio_text": rms_txt,
                "cov_xy_delta_um2": round(worst_cov_diff, 4),
                "centroid_status": centroid_st,
                "second_order_rms_status": rms_st,
                "second_order_limit": mg.max_rms_ratio,
                "second_order_reason": mg.second_order_reason,
                "cov_xy_status": cov_st,
                "cov_xy_limit": mg.max_cov_xy_delta_um2,
                "has_pmos": has_pmos_mg,
                "wpe_enabled": bool(mg.require_wpe_symmetry),
                "wpe_status": "PENDING" if mg.require_wpe_symmetry else ("NOT_CHECKED" if has_pmos_mg else "NOT_APPLICABLE"),
                "lod_status": lod_info["lod_status"],
                "lod_stress_delta_pct": lod_info["lod_stress_delta_pct"],
                "lod_audit": lod_info,
            }
        )
        if active_devs_mg:
            orients = {d.orientation for d in active_devs_mg}
            # Single-axis gate orientation discipline (never mix 0/180-deg and 90/270-deg poly axes in matched banks!)
            axes = {"90_DEG" if ("90" in o or "270" in o) else "0_DEG" for o in orients}
            if len(axes) > 1:
                match_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "ORIENTATION_AXIS_MISMATCH",
                        "CRITICAL",
                        f"Matching group '{mg.name}' mixes 0-deg and 90-deg poly orientation axes ({sorted(orients)})",
                    )
                )
            elif mg.require_same_orientation and len(orients) > 1:
                match_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "MIXED_ORIENTATION",
                        "CRITICAL",
                        f"Matching group '{mg.name}' mixes orientations {sorted(orients)}",
                    )
                )
            # Uniform unit-transistor quantization check (same unit finger width fw_um and channel length l_um)
            mos_active = [d for d in active_devs_mg if d.kind in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos")]
            if len(mos_active) >= 2:
                unit_sigs = {
                    (round(float(d.params["fw_um"]), 4), round(float(d.params["l_um"]), 4))
                    for d in mos_active
                    if "fw_um" in d.params and "l_um" in d.params
                }
                if len(unit_sigs) > 1:
                    match_fail += 1
                    viols.append(
                        Violation(
                            "gate4_beyond_drc",
                            "INCONSISTENT_UNIT_SIZE",
                            "HIGH",
                            f"Matching group '{mg.name}' uses inconsistent MOS unit (fw_um, l_um) sizes {sorted(unit_sigs)}",
                        )
                    )
        dum_insts = [dev_map[dn] for dn in mg.dummies if dn in dev_map]
        if len(dum_insts) < 2:
            match_fail += 1
            viols.append(
                Violation(
                    "gate4_beyond_drc",
                    "MISSING_MATCH_DUMMIES",
                    "HIGH",
                    f"Matching group '{mg.name}' has {len(dum_insts)} dummies (< 2 flanking dummies required)",
                )
            )
        elif active_devs_mg:
            # Horizontal resistor strips (R90/R270) share long-edge etching neighbors along Y (bottom/top dummies);
            # vertical MOS fingers and R0 resistors share long-edge etching neighbors along X (left/right dummies).
            is_horiz_strips = all(
                d.kind in ("resistor", "dummy_resistor") and d.orientation in ("R90", "R270")
                for d in active_devs_mg
            )
            if is_horiz_strips:
                act_lo = min(d.y0 for d in active_devs_mg)
                act_hi = max(d.y1 for d in active_devs_mg)
                dum_lo = min(d.y0 for d in dum_insts)
                dum_hi = max(d.y1 for d in dum_insts)
                axis_lbl = "bottom and top"
            else:
                act_lo = min(d.x0 for d in active_devs_mg)
                act_hi = max(d.x1 for d in active_devs_mg)
                dum_lo = min(d.x0 for d in dum_insts)
                dum_hi = max(d.x1 for d in dum_insts)
                axis_lbl = "left and right"
            if not (dum_lo < act_lo - 1e-4 and dum_hi > act_hi + 1e-4):
                match_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "DUMMIES_NOT_FLANKING",
                        "HIGH",
                        f"Matching group '{mg.name}' dummies do not flank both {axis_lbl} active boundaries",
                    )
                )
            for dm in dum_insts:
                if not any(v for v in dm.nets.values()):
                    match_fail += 1
                    viols.append(Violation("gate4_beyond_drc", "FLOATING_DUMMY", "HIGH", f"Dummy '{dm.name}' is floating"))
                # Schematic-aware TRUE_DUMMY check: a pure dummy MOS must short S == D (prevents parasitic DC current!)
                if dm.device_role == "TRUE_DUMMY" and "S" in dm.nets and "D" in dm.nets and dm.nets["S"] != dm.nets["D"]:
                    match_fail += 1
                    viols.append(
                        Violation(
                            "gate4_beyond_drc",
                            "SCHEMATIC_DUMMY_OPEN_SD",
                            "HIGH",
                            f"TRUE_DUMMY MOS '{dm.name}' has S='{dm.nets['S']}' != D='{dm.nets['D']}' (tie S=D cleanly or reclassify role)",
                            dm.bbox.to_list(),
                        )
                    )
    active_non_dum_cnt = sum(1 for d in cell.devices if not d.is_dummy)
    if not cell.matching_groups:
        match_sub_status = "NOT_CHECKED" if active_non_dum_cnt >= 2 else "NOT_APPLICABLE"
    else:
        match_sub_status = "PASS" if match_fail == 0 else "FAIL"
    subchecks["4_matching_centroid_dummy_lod"] = {
        "status": match_sub_status,
        "detail": (", ".join(centroid_summaries) if centroid_summaries else "no matching groups") + f"; failures={match_fail}",
    }

    # 5. WPE Well-Edge Symmetry (honest status: FAIL / NOT_CHECKED / NOT_APPLICABLE / PASS — NEVER PASS on 0 checked PMOS groups!)
    wpe_fail = 0
    max_wpe = float(rel["max_wpe_delta_um"])
    audit_by_mg = {a["name"]: a for a in matching_group_audits}
    unchecked_pmos_groups: List[str] = []
    checked_wpe_groups = 0
    for mg in cell.matching_groups:
        mg_audit = audit_by_mg.get(mg.name)
        has_pmos_here = bool(mg_audit and mg_audit.get("has_pmos"))
        if not mg.require_wpe_symmetry:
            if has_pmos_here:
                unchecked_pmos_groups.append(mg.name)
            continue
        checked_wpe_groups += 1
        mg_wpe_fail_before = wpe_fail
        if not mg.well_bbox:
            wpe_fail += 1
            viols.append(Violation("gate4_beyond_drc", "MISSING_WPE_WELL", "HIGH", f"PMOS matching group '{mg.name}' missing shared enclosing N-Well"))
            if mg_audit is not None:
                mg_audit["wpe_status"] = "FAIL"
            continue
        wb = BBox(*mg.well_bbox)
        member_avg_dist: Dict[str, float] = {}
        for mname, dnames in mg.members.items():
            dists = []
            for dn in dnames:
                d = dev_map.get(dn)
                if not d:
                    continue
                edge_d = min(d.x0 - wb.x0, wb.x1 - d.x1, d.y0 - wb.y0, wb.y1 - d.y1)
                if edge_d < 0.25:
                    wpe_fail += 1
                    viols.append(Violation("gate4_beyond_drc", "WPE_TOO_CLOSE_TO_WELL_EDGE", "HIGH", f"Device '{dn}' only {edge_d:.3f}um from N-Well edge", d.bbox.to_list()))
                dists.append(edge_d)
            if dists:
                member_avg_dist[mname] = sum(dists) / len(dists)
        wpe_delta_val = 0.0
        if len(member_avg_dist) >= 2:
            wpe_delta_val = max(member_avg_dist.values()) - min(member_avg_dist.values())
            if wpe_delta_val > max_wpe + 1e-6:
                wpe_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "WPE_ASYMMETRY",
                        "HIGH",
                        f"Matching group '{mg.name}' well-edge WPE delta={wpe_delta_val:.3f}um > max {max_wpe:.3f}um",
                        mg.well_bbox,
                    )
                )
        if mg_audit is not None:
            mg_audit["wpe_delta_um"] = round(wpe_delta_val, 4)
            mg_audit["wpe_status"] = "FAIL" if wpe_fail > mg_wpe_fail_before else "PASS"

    if wpe_fail > 0:
        wpe_sub_status = "FAIL"
    elif unchecked_pmos_groups:
        wpe_sub_status = "NOT_CHECKED"
    elif checked_wpe_groups == 0:
        wpe_sub_status = "NOT_APPLICABLE"
    else:
        wpe_sub_status = "PASS"
    subchecks["5_wpe_well_symmetry"] = {
        "status": wpe_sub_status,
        "detail": (
            f"checked {checked_wpe_groups} well-sensitive groups"
            + (f", unchecked_pmos_groups={unchecked_pmos_groups}" if unchecked_pmos_groups else "")
            + f"; failures={wpe_fail}"
        ),
    }

    # 6. Differential Route Symmetry
    sym_fail = 0
    sym_notes: List[str] = []
    for dp in cell.diff_pairs:
        ep = _estimate_net_rc(cell, pdk, dp.net_p)
        en = _estimate_net_rc(cell, pdk, dp.net_n)
        max_l = max(ep["length_um"], en["length_um"], 1e-6)
        max_c = max(ep["c_total_fF"], en["c_total_fF"], 1e-6)
        max_r = max(ep["r_ohm"], en["r_ohm"], 1e-6)
        dl_pct = 100.0 * abs(ep["length_um"] - en["length_um"]) / max_l
        dc_pct = 100.0 * abs(ep["c_total_fF"] - en["c_total_fF"]) / max_c
        dr_pct = 100.0 * abs(ep["r_ohm"] - en["r_ohm"]) / max_r
        dvias = abs(ep["via_cuts"] - en["via_cuts"])
        sym_notes.append(f"{dp.name}(dL={dl_pct:.1f}%,dC={dc_pct:.1f}%,dVia={dvias})")

        if dl_pct > dp.max_length_mismatch_pct + 1e-6:
            sym_fail += 1
            viols.append(Violation("gate4_beyond_drc", "DIFF_LENGTH_MISMATCH", "HIGH", f"Diff pair '{dp.name}' length mismatch {dl_pct:.1f}% > {dp.max_length_mismatch_pct:.1f}%"))
        if dc_pct > dp.max_cap_mismatch_pct + 1e-6:
            sym_fail += 1
            viols.append(Violation("gate4_beyond_drc", "DIFF_CAP_MISMATCH", "HIGH", f"Diff pair '{dp.name}' C mismatch {dc_pct:.1f}% > {dp.max_cap_mismatch_pct:.1f}%"))
        if dr_pct > dp.max_res_mismatch_pct + 1e-6:
            sym_fail += 1
            viols.append(Violation("gate4_beyond_drc", "DIFF_RES_MISMATCH", "HIGH", f"Diff pair '{dp.name}' R mismatch {dr_pct:.1f}% > {dp.max_res_mismatch_pct:.1f}%"))
        if dp.require_equal_vias and dvias > 0:
            sym_fail += 1
            viols.append(Violation("gate4_beyond_drc", "DIFF_VIA_MISMATCH", "HIGH", f"Diff pair '{dp.name}' unequal via cuts ({ep['via_cuts']} vs {en['via_cuts']})"))
        axis = dp.symmetry_axis_x if dp.symmetry_axis_x is not None else cell.symmetry_axis_x
        if dp.require_mirror_symmetry and axis is not None and ep["rects"] and en["rects"]:
            cx_p = sum(r.bbox.cx * r.area for r in ep["rects"]) / max(sum(r.area for r in ep["rects"]), 1e-6)
            cx_n = sum(r.bbox.cx * r.area for r in en["rects"]) / max(sum(r.area for r in en["rects"]), 1e-6)
            mid_err = abs(0.5 * (cx_p + cx_n) - axis)
            if mid_err > 0.35:
                sym_fail += 1
                viols.append(Violation("gate4_beyond_drc", "DIFF_AXIS_ASYMMETRY", "HIGH", f"Diff pair '{dp.name}' midpoint error {mid_err:.2f}um from axis {axis:.2f}um"))
            # Segment/vertex-level mirror symmetry: metal layers, segment/bend counts, and width profile must match!
            if ep["layers"] != en["layers"]:
                sym_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "DIFF_LAYER_MISMATCH",
                        "HIGH",
                        f"Diff pair '{dp.name}' uses asymmetric metal stacks ({ep['layers']} vs {en['layers']})",
                    )
                )
            p_segs = [r for r in ep["rects"] if r.max_dim >= 0.40]
            n_segs = [r for r in en["rects"] if r.max_dim >= 0.40]
            if abs(len(p_segs) - len(n_segs)) > 1:
                sym_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "DIFF_SEGMENT_COUNT_MISMATCH",
                        "HIGH",
                        f"Diff pair '{dp.name}' routing segment/bend count differs ({len(p_segs)} vs {len(n_segs)})",
                    )
                )
            elif len(p_segs) == len(n_segs) and p_segs:
                wp_prof = sorted(round(r.min_dim, 3) for r in p_segs)
                wn_prof = sorted(round(r.min_dim, 3) for r in n_segs)
                if any(abs(a - b) > 0.05 for a, b in zip(wp_prof, wn_prof)):
                    sym_fail += 1
                    viols.append(
                        Violation(
                            "gate4_beyond_drc",
                            "DIFF_WIDTH_PROFILE_MISMATCH",
                            "HIGH",
                            f"Diff pair '{dp.name}' wire width profile differs ({wp_prof} vs {wn_prof})",
                        )
                    )

    # Multi-stage / cross-hierarchy shared symmetry chain check (e.g. Inductor->Load->Core or Mixer->Res->PGA!)
    for cs in cell.chain_symmetries:
        for stg, sc in cs.stage_centers.items():
            drift = abs(float(sc) - float(cs.axis_coord_um))
            if drift > cs.max_axis_drift_um + 1e-6:
                sym_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "CHAIN_SYMMETRY_AXIS_DRIFT",
                        "HIGH",
                        f"Chain symmetry '{cs.name}' ({cs.axis}={cs.axis_coord_um:.3f}um): stage '{stg}' center {sc:.3f}um drifts {drift:.3f}um > {cs.max_axis_drift_um:.3f}um",
                    )
                )
    if sym_fail > 0:
        sym_sub_status = "FAIL"
    elif not cell.diff_pairs and not cell.chain_symmetries:
        sym_sub_status = "NOT_APPLICABLE"
    else:
        sym_sub_status = "PASS"
    subchecks["6_differential_route_symmetry"] = {
        "status": sym_sub_status,
        "detail": (", ".join(sym_notes) if sym_notes else "no diff pairs declared") + f", chains={len(cell.chain_symmetries)}; failures={sym_fail}",
    }

    # 7. Thermal Axis Symmetry & Antenna DFM
    th_fail = 0
    for ts in cell.thermal_sources:
        for mg in cell.matching_groups:
            act_insts = [dev_map[dn] for dlist in mg.members.values() for dn in dlist if dn in dev_map]
            if not act_insts:
                continue
            mg_cx = sum(i.cx for i in act_insts) / len(act_insts)
            mg_cy = sum(i.cy for i in act_insts) / len(act_insts)
            dist = math.hypot(ts.cx - mg_cx, ts.cy - mg_cy)
            if dist < 25.0 and abs(ts.cx - mg_cx) > 1.0:
                th_fail += 1
                viols.append(
                    Violation(
                        "gate4_beyond_drc",
                        "THERMAL_GRADIENT_ASYMMETRY",
                        "HIGH",
                        f"Thermal source '{ts.name}' at X={ts.cx:.2f}um is asymmetric to matching group '{mg.name}' (X={mg_cx:.2f}um)",
                        ts.bbox.to_list(),
                    )
                )
    gate_area_by_net: Dict[str, float] = {}
    for d in cell.devices:
        if d.kind in ("nmos", "pmos") and "G" in d.nets:
            gnet = d.nets["G"]
            g_area = float(d.params.get("fw_um", 1.0)) * float(d.params.get("l_um", 0.15)) * int(d.params.get("nf", 1))
            gate_area_by_net[gnet] = gate_area_by_net.get(gnet, 0.0) + g_area
    for gnet, g_area in gate_area_by_net.items():
        if gnet in pwr_set or g_area <= 0:
            continue
        m1_area = sum(r.area for r in cell.rects if r.net == gnet and r.layer == "M1" and r.role == "route")
        ratio = m1_area / g_area
        if ratio > 400.0:
            th_fail += 1
            viols.append(Violation("gate4_beyond_drc", "ANTENNA_RATIO_RISK", "HIGH", f"Gate net '{gnet}' M1-to-gate ratio={ratio:.0f} > 400"))
    subchecks["7_thermal_and_antenna_dfm"] = {
        "status": "PASS" if th_fail == 0 else "FAIL",
        "detail": f"thermal_sources={len(cell.thermal_sources)}, gate_nets_checked={len(gate_area_by_net)}; failures={th_fail}",
    }

    applicable_subs = [s for s in subchecks.values() if s["status"] != "NOT_APPLICABLE"]
    passed_count = sum(1 for s in applicable_subs if s["status"] == "PASS")
    eval_total = len(applicable_subs)
    score = round(100.0 * passed_count / max(eval_total, 1), 1)
    status = "PASS" if len(viols) == 0 else "FAIL"
    return (
        GateResult(
            name="Gate 4 · Physical Risk Pre-Screen",
            status=status,
            metrics={
                "score": score,
                "passed_items": f"{passed_count}/{eval_total}",
                "applicable_items": eval_total,
                "not_applicable_items": len(subchecks) - eval_total,
                "not_checked_items": sum(1 for s in subchecks.values() if s["status"] == "NOT_CHECKED"),
                "subchecks": subchecks,
                "matching_group_audits": matching_group_audits,
            },
            violations=viols,
        ),
        score,
    )


# ---------------------------------------------------------------------------
# Gate 5: Parasitic RC, Coupling C_cc, Zero-Crossover, IR Drop & Fill Keepout
# ---------------------------------------------------------------------------

def check_parasitics_and_performance(cell: LayoutCell, pdk: PDKProfile) -> GateResult:
    viols: List[Violation] = []
    estimates: List[Dict[str, Any]] = []

    by_net_rects: Dict[str, List[Rect]] = {}
    shield_rects_by_layer: Dict[str, List[Rect]] = {}
    for r in cell.rects:
        if r.layer in ROUTING_METAL_LAYERS:
            if r.net:
                by_net_rects.setdefault(r.net, []).append(r)
            if r.role == "shield":
                shield_rects_by_layer.setdefault(r.layer, []).append(r)

    for nb in cell.net_budgets:
        est = _estimate_net_rc(cell, pdk, nb.net, is_power=(nb.role in ("POWER", "GROUND")))
        net_wires = est["rects"]
        ir_drop_mV = round(nb.i_rms_mA * est["r_ohm"], 4)

        c_coup = 0.0
        for agg in nb.aggressor_nets:
            agg_wires = [r for r in by_net_rects.get(agg, []) if r.role not in ("device", "guard")]
            for w1 in net_wires:
                lspec = pdk.layer(w1.layer)
                c0 = float(lspec.get("c_coup_fF_um_at_min_s", 0.08))
                s0 = float(lspec.get("min_spacing_um", 0.15))
                for w2 in agg_wires:
                    if w2.layer != w1.layer:
                        continue
                    gap = w1.bbox.gap_to(w2.bbox)
                    if gap <= 0 or gap > 10.0 * s0:
                        continue
                    ov_x = max(0.0, min(w1.x1, w2.x1) - max(w1.x0, w2.x0))
                    ov_y = max(0.0, min(w1.y1, w2.y1) - max(w1.y0, w2.y0))
                    run_len = max(ov_x, ov_y)
                    if run_len > 0.05:
                        c_coup += run_len * c0 * (s0 / max(gap, s0))

        c_cross = 0.0
        cross_aggressors = set(nb.forbid_crossover_nets) | set(nb.aggressor_nets)
        for agg in cross_aggressors:
            agg_wires = [r for r in by_net_rects.get(agg, []) if r.role not in ("device", "guard")]
            for w1 in net_wires:
                for w2 in agg_wires:
                    if w1.layer == w2.layer:
                        continue
                    ov_area = w1.bbox.overlap_area(w2.bbox)
                    if ov_area > 1e-4:
                        c_ov = ov_area * pdk.interlayer_overlap_cap_fF_um2(w1.layer, w2.layer)
                        c_cross += c_ov
                        if agg in nb.forbid_crossover_nets:
                            viols.append(
                                Violation(
                                    "gate5_parasitics",
                                    "FORBIDDEN_NOISE_CROSSOVER",
                                    "CRITICAL",
                                    f"Aggressor '{agg}' ({w2.layer}) crosses over sensitive net '{nb.net}' ({w1.layer}), overlap={ov_area:.2f}um^2",
                                    [max(w1.x0, w2.x0), max(w1.y0, w2.y0), min(w1.x1, w2.x1), min(w1.y1, w2.y1)],
                                )
                            )

        c_total_with_coup = round(est["c_total_fF"] + c_coup + c_cross, 3)
        net_ok = True
        if nb.max_c_total_fF is not None and c_total_with_coup > nb.max_c_total_fF + 1e-6:
            net_ok = False
            viols.append(Violation("gate5_parasitics", "CAP_BUDGET_EXCEEDED", "HIGH", f"Net '{nb.net}' total C={c_total_with_coup:.2f}fF > budget {nb.max_c_total_fF:.2f}fF"))
        if nb.max_r_ohm is not None and est["r_ohm"] > nb.max_r_ohm + 1e-6:
            net_ok = False
            viols.append(Violation("gate5_parasitics", "RES_BUDGET_EXCEEDED", "HIGH", f"Net '{nb.net}' series R={est['r_ohm']:.2f}ohm > budget {nb.max_r_ohm:.2f}ohm"))
        if nb.max_ir_drop_mV is not None and ir_drop_mV > nb.max_ir_drop_mV + 1e-6:
            net_ok = False
            viols.append(Violation("gate5_parasitics", "IR_DROP_EXCEEDED", "CRITICAL", f"Net '{nb.net}' IR drop={ir_drop_mV:.2f}mV > budget {nb.max_ir_drop_mV:.2f}mV"))
        if nb.max_c_coup_fF is not None and (c_coup + c_cross) > nb.max_c_coup_fF + 1e-6:
            net_ok = False
            viols.append(Violation("gate5_parasitics", "COUPLING_BUDGET_EXCEEDED", "CRITICAL", f"Net '{nb.net}' coupling={c_coup + c_cross:.3f}fF > budget {nb.max_c_coup_fF:.3f}fF"))
        if nb.require_shielded and net_wires:
            longest = max(net_wires, key=lambda rr: rr.max_dim)
            is_horiz = longest.width >= longest.height
            wire_lo, wire_hi = (longest.x0, longest.x1) if is_horiz else (longest.y0, longest.y1)
            wire_len = max(wire_hi - wire_lo, 1e-6)
            max_gap = max(2.5, pdk.layer_spacing(longest.layer) * 6.0)
            neg_ivals: List[Tuple[float, float]] = []
            pos_ivals: List[Tuple[float, float]] = []
            for sr in shield_rects_by_layer.get(longest.layer, []):
                if sr.net == nb.net:
                    continue
                if is_horiz:
                    ov_lo, ov_hi = max(wire_lo, sr.x0), min(wire_hi, sr.x1)
                    if ov_hi <= ov_lo + 1e-6:
                        continue
                    if sr.y1 <= longest.y0 + 1e-6 and (longest.y0 - sr.y1) <= max_gap:
                        neg_ivals.append((ov_lo, ov_hi))
                    elif sr.y0 >= longest.y1 - 1e-6 and (sr.y0 - longest.y1) <= max_gap:
                        pos_ivals.append((ov_lo, ov_hi))
                else:
                    ov_lo, ov_hi = max(wire_lo, sr.y0), min(wire_hi, sr.y1)
                    if ov_hi <= ov_lo + 1e-6:
                        continue
                    if sr.x1 <= longest.x0 + 1e-6 and (longest.x0 - sr.x1) <= max_gap:
                        neg_ivals.append((ov_lo, ov_hi))
                    elif sr.x0 >= longest.x1 - 1e-6 and (sr.x0 - longest.x1) <= max_gap:
                        pos_ivals.append((ov_lo, ov_hi))

            def _merged_len(ivals: List[Tuple[float, float]]) -> float:
                if not ivals:
                    return 0.0
                s_iv = sorted(ivals)
                cur_a, cur_b = s_iv[0]
                tot = 0.0
                for a, b in s_iv[1:]:
                    if a <= cur_b + 1e-6:
                        cur_b = max(cur_b, b)
                    else:
                        tot += cur_b - cur_a
                        cur_a, cur_b = a, b
                return tot + (cur_b - cur_a)

            eta_neg = _merged_len(neg_ivals) / wire_len
            eta_pos = _merged_len(pos_ivals) / wire_len
            eta_min = min(eta_neg, eta_pos)
            req_cov = float(getattr(nb, "min_shield_coverage", 0.75))
            if eta_min < req_cov - 1e-6:
                net_ok = False
                viols.append(
                    Violation(
                        "gate5_parasitics",
                        "MISSING_DUAL_SHIELD",
                        "HIGH",
                        f"Sensitive net '{nb.net}' on {longest.layer} (len={wire_len:.2f}um) insufficient bilateral shield coverage: side_neg={eta_neg*100:.1f}%, side_pos={eta_pos*100:.1f}% < required {req_cov*100:.1f}% on EACH side",
                        longest.bbox.to_list(),
                    )
                )

        # Strict per-net metal layer allocation guard (M1/M2-first discipline; forbids unauthorized upper-metal detours!)
        if nb.allowed_layers:
            allowed_set = set(nb.allowed_layers)
            for wr in net_wires:
                if wr.layer not in allowed_set:
                    net_ok = False
                    viols.append(
                        Violation(
                            "gate5_parasitics",
                            "UNAUTHORIZED_UPPER_LAYER",
                            "HIGH",
                            f"Net '{nb.net}' routes on {wr.layer}, outside authorized layer list {sorted(allowed_set)} (fix floorplan/channel before promoting metal layer!)",
                            wr.bbox.to_list(),
                        )
                    )

        # Active-device overflight prohibition (forbids routing across unrelated active device bodies!)
        if nb.forbid_device_overflight or cell.metadata.get("forbid_device_overflight", False):
            for wr in net_wires:
                if wr.role != "route":
                    continue
                for dev in cell.devices:
                    if dev.is_dummy or dev.kind not in ("nmos", "pmos", "rf_nmos", "rf_pmos", "dnw_nmos", "resistor", "mim_cap"):
                        continue
                    # Unrelated device = none of its declared terminals carry nb.net
                    if nb.net in dev.nets.values():
                        continue
                    if wr.bbox.overlap_area(dev.bbox) > 1e-4:
                        net_ok = False
                        viols.append(
                            Violation(
                                "gate5_parasitics",
                                "DEVICE_OVERFLIGHT",
                                "HIGH",
                                f"Net '{nb.net}' ({wr.layer}) flies directly over unrelated active device '{dev.name}' ({dev.kind})",
                                [max(wr.x0, dev.x0), max(wr.y0, dev.y0), min(wr.x1, dev.x1), min(wr.y1, dev.y1)],
                            )
                        )

        estimates.append(
            {
                "net": nb.net,
                "role": nb.role,
                "length_um": est["length_um"],
                "r_ohm": est["r_ohm"],
                "c_total_fF": c_total_with_coup,
                "ir_drop_mV": ir_drop_mV,
                "c_coup_fF": round(c_coup, 3),
                "c_crossover_fF": round(c_cross, 3),
                "status": "PASS" if net_ok else "FAIL",
            }
        )

    if cell.metadata.get("require_fill_keepout", False):
        precision_devs = [d for d in cell.devices if d.kind in ("mim_cap", "resistor")]
        if precision_devs and not cell.fill_keepouts:
            viols.append(
                Violation(
                    "gate5_parasitics",
                    "MISSING_FILL_KEEPOUT",
                    "HIGH",
                    "Precision MIM/resistor devices present without CMP dummy-fill keepout zone!",
                )
            )

    status = "PASS" if len(viols) == 0 else "FAIL"
    return GateResult(
        name="Gate 5 · Parasitic & Coupling Budget",
        status=status,
        metrics={"nets_audited": len(estimates), "net_estimates": estimates},
        violations=viols,
    )


# ---------------------------------------------------------------------------
# Gate 6: Strict Artifact Existence, Hash Binding & Review Separation
# ---------------------------------------------------------------------------

def check_artifacts_and_visual_gate(
    cell: LayoutCell,
    visual_preview_path: str = "",
    gds_path: str = "",
    visual_review_status: str = "NOT RUN",
    human_approval_status: str = "NOT RUN",
) -> Tuple[GateResult, Dict[str, str], Dict[str, str]]:
    viols: List[Violation] = []
    hashes: Dict[str, str] = {"layout_sha256": cell.sha256()}
    review: Dict[str, str] = {
        "visual_review": visual_review_status,
        "human_approval": human_approval_status,
    }

    preview_valid = False
    if visual_preview_path:
        pp = Path(visual_preview_path)
        if not pp.is_file():
            viols.append(
                Violation(
                    "gate6_artifacts",
                    "PREVIEW_FILE_MISSING",
                    "HIGH",
                    f"Declared preview file does not exist on disk: {pp}",
                )
            )
        elif pp.stat().st_size < 128:
            viols.append(
                Violation(
                    "gate6_artifacts",
                    "PREVIEW_FILE_EMPTY",
                    "HIGH",
                    f"Preview file is unexpectedly tiny/empty ({pp.stat().st_size} bytes): {pp}",
                )
            )
        else:
            preview_valid = True
            hashes["preview_sha256"] = sha256_file(pp)

    gds_valid = False
    if gds_path:
        gp = Path(gds_path)
        if not gp.is_file() or gp.stat().st_size < 64:
            viols.append(
                Violation(
                    "gate6_artifacts",
                    "GDS_FILE_MISSING_OR_EMPTY",
                    "CRITICAL",
                    f"Declared GDSII file missing or empty: {gp}",
                )
            )
        else:
            gds_valid = True
            hashes["gds_sha256"] = sha256_file(gp)

    if viols:
        g6_status = "FAIL"
    elif preview_valid:
        # Artifact generation + cryptographic binding succeeded; independent visual review stays explicitly tracked!
        g6_status = "PASS"
    else:
        g6_status = "NOT RUN"

    return (
        GateResult(
            name="Gate 6 · Artifact Binding & Preview",
            status=g6_status,
            metrics={
                "preview_generated": preview_valid,
                "gds_bound": gds_valid,
                "visual_review": visual_review_status,
                "human_approval": human_approval_status,
                "symmetry_axis_x": cell.symmetry_axis_x,
            },
            violations=viols,
        ),
        hashes,
        review,
    )


# ---------------------------------------------------------------------------
# Full 6-Gate + 3-Tier Verification Orchestrator & Staleness Checker
# ---------------------------------------------------------------------------

def _is_sha256_hex(val: Any) -> bool:
    return isinstance(val, str) and len(val) == 64 and all(c in "0123456789abcdefABCDEF" for c in val)


def _resolve_evidence_file(rec: Dict[str, Any], base_dir: Optional[Path]) -> Optional[Path]:
    raw_p = rec.get("path") or rec.get("file")
    if not raw_p or not isinstance(raw_p, str):
        return None
    p = Path(raw_p)
    if p.is_file():
        return p
    if base_dir is not None:
        cand = base_dir / raw_p
        if cand.is_file():
            return cand
        if rec.get("file"):
            cand2 = base_dir / str(rec["file"])
            if cand2.is_file():
                return cand2
    return None


def _validate_stage_evidence(
    stage_key: str,
    evidence: Dict[str, Any],
    base_dir: Optional[Path] = None,
    expected_top_cell: Optional[str] = None,
    expected_source_top_cell: Optional[str] = None,
    expected_gds_sha256: Optional[str] = None,
    postsim_requirements: Optional[Dict[str, Any]] = None,
    require_manifest_verified: bool = False,
) -> Tuple[bool, str]:
    """Require REAL on-disk report file + live SHA-256 verification + manifest provenance + independent re-parsing before accepting any external PASS!"""
    if not isinstance(evidence, dict) or not evidence:
        return False, f"Stage '{stage_key}' marked PASS without cryptographic tool evidence"
    from .virtuoso_runner import (
        parse_calibre_drc_summary,
        parse_calibre_erc_summary,
        parse_calibre_lvs_report,
        parse_magic_drc_report,
        parse_netgen_lvs_report,
    )

    def _check_stage_gds_sha(rec: Dict[str, Any], label: str) -> Optional[str]:
        s_gds = rec.get("gds_sha256")
        if expected_gds_sha256 and s_gds and s_gds != expected_gds_sha256:
            return f"{label} evidence gds_sha256 {str(s_gds)[:12]} != current GDS SHA {expected_gds_sha256[:12]}"
        # M1.4: NEVER accept a stage whose report SHA failed run_manifest verification!
        mv = rec.get("manifest_verified")
        if mv is False:
            return f"{label} evidence report SHA-256 does NOT match run_manifest (manifest_verified=False)"
        if require_manifest_verified and mv is not True:
            return f"{label} evidence missing manifest_verified=True under runner_manifest provenance"
        return None

    if stage_key == "Foundry DRC (Magic / Calibre)":
        rec = evidence.get("calibre_drc") or evidence.get("magic_drc") or evidence.get("drc")
        if not isinstance(rec, dict):
            return False, "Missing calibre_drc / magic_drc evidence record"
        if not rec.get("file") or not _is_sha256_hex(rec.get("sha256")):
            return False, "DRC evidence missing file name or 64-hex sha256"
        g_err = _check_stage_gds_sha(rec, "DRC")
        if g_err:
            return False, g_err
        fp = _resolve_evidence_file(rec, base_dir)
        if fp is None:
            return False, f"DRC report file does not exist on disk: {rec.get('path') or rec.get('file')}"
        if sha256_file(fp) != rec["sha256"]:
            return False, f"DRC report live SHA-256 != ledger sha256 for {fp.name}"
        if "calibre_drc" in evidence:
            try:
                parsed = parse_calibre_drc_summary(fp, expected_top_cell=expected_top_cell)
            except Exception as exc:
                return False, f"DRC report independent re-parse failed: {exc}"
            if not (parsed["module_clean"] or parsed["full_chip_clean"]):
                return False, f"Re-parsed DRC report is NOT clean: {parsed['module_violations']}"
            if not parsed["full_chip_clean"]:
                return True, "ok_block_border_only"
        elif "magic_drc" in evidence:
            try:
                parsed_m = parse_magic_drc_report(fp, expected_top_cell=expected_top_cell)
            except Exception as exc:
                return False, f"Magic DRC report independent re-parse failed: {exc}"
            if not (parsed_m["module_clean"] or parsed_m["full_chip_clean"]):
                return False, f"Re-parsed Magic DRC report is NOT clean (violations={parsed_m['total_violations']})"
            if not parsed_m["full_chip_clean"]:
                return True, "ok_block_border_only"
        else:
            return False, "UNVERIFIED: DRC tool has no independent report-body parser (cannot trust ledger summary booleans)"
        return True, "ok"

    if stage_key == "Foundry LVS (Netgen / Calibre)":
        rec = evidence.get("calibre_lvs") or evidence.get("netgen_lvs") or evidence.get("lvs")
        if not isinstance(rec, dict):
            return False, "Missing calibre_lvs / netgen_lvs evidence record"
        if not rec.get("file") or not _is_sha256_hex(rec.get("sha256")):
            return False, "LVS evidence missing file name or 64-hex sha256"
        g_err = _check_stage_gds_sha(rec, "LVS")
        if g_err:
            return False, g_err
        fp = _resolve_evidence_file(rec, base_dir)
        if fp is None:
            return False, f"LVS report file does not exist on disk: {rec.get('path') or rec.get('file')}"
        if sha256_file(fp) != rec["sha256"]:
            return False, f"LVS report live SHA-256 != ledger sha256 for {fp.name}"
        if "calibre_lvs" in evidence:
            top_check = str(expected_top_cell or rec.get("top_cell") or "")
            src_check = str(expected_source_top_cell or top_check)
            if not top_check:
                return False, "LVS evidence missing top_cell name"
            if rec.get("top_cell") and str(rec["top_cell"]) != top_check:
                return False, f"LVS evidence top_cell '{rec['top_cell']}' != expected '{top_check}'"
            if expected_source_top_cell and rec.get("source_top_cell") and str(rec["source_top_cell"]) != expected_source_top_cell:
                return False, f"LVS evidence source_top_cell '{rec['source_top_cell']}' != expected '{expected_source_top_cell}'"
            parsed_lvs = parse_calibre_lvs_report(fp, top_cell=top_check, source_top_cell=src_check)
            if not parsed_lvs["clean"]:
                return False, f"Re-parsed LVS report for layout='{top_check}' vs source='{src_check}' is NOT clean"
        elif "netgen_lvs" in evidence:
            try:
                parsed_ng = parse_netgen_lvs_report(fp, top_cell=expected_top_cell)
            except Exception as exc:
                return False, f"Netgen LVS report independent re-parse failed: {exc}"
            if not parsed_ng["clean"]:
                return False, f"Re-parsed Netgen LVS report is NOT clean for {fp.name}"
        else:
            return False, "UNVERIFIED: LVS tool has no independent report-body parser (cannot trust ledger summary booleans)"
        return True, "ok"

    if stage_key == "Foundry Antenna":
        rec = evidence.get("calibre_antenna") or evidence.get("antenna")
        if not isinstance(rec, dict):
            return False, "Missing calibre_antenna / antenna evidence record"
        if not rec.get("file") or not _is_sha256_hex(rec.get("sha256")):
            return False, "Antenna evidence missing file name or 64-hex sha256"
        g_err = _check_stage_gds_sha(rec, "Antenna")
        if g_err:
            return False, g_err
        fp = _resolve_evidence_file(rec, base_dir)
        if fp is None:
            return False, f"Antenna report file does not exist on disk: {rec.get('path') or rec.get('file')}"
        if sha256_file(fp) != rec["sha256"]:
            return False, f"Antenna report live SHA-256 != ledger sha256 for {fp.name}"
        if "calibre_antenna" in evidence:
            try:
                parsed_a = parse_calibre_drc_summary(fp, chip_border_rules=(), expected_top_cell=expected_top_cell)
            except Exception as exc:
                return False, f"Antenna report independent re-parse failed: {exc}"
            if not parsed_a["full_chip_clean"]:
                return False, f"Re-parsed Antenna report has violations: {parsed_a['module_violations']}"
        else:
            return False, "UNVERIFIED: Antenna tool has no independent report-body parser"
        return True, "ok"

    if stage_key == "Foundry ERC":
        rec = evidence.get("calibre_erc") or evidence.get("erc")
        if not isinstance(rec, dict):
            return False, "Missing calibre_erc / erc evidence record (Antenna PASS does NOT substitute for ERC!)"
        if not rec.get("file") or not _is_sha256_hex(rec.get("sha256")):
            return False, "ERC evidence missing file name or 64-hex sha256"
        g_err = _check_stage_gds_sha(rec, "ERC")
        if g_err:
            return False, g_err
        fp = _resolve_evidence_file(rec, base_dir)
        if fp is None:
            return False, f"ERC report file does not exist on disk: {rec.get('path') or rec.get('file')}"
        if sha256_file(fp) != rec["sha256"]:
            return False, f"ERC report live SHA-256 != ledger sha256 for {fp.name}"
        if "calibre_erc" in evidence:
            try:
                parsed_e = parse_calibre_erc_summary(fp, expected_top_cell=expected_top_cell)
            except Exception as exc:
                return False, f"ERC report independent re-parse failed: {exc}"
            if not parsed_e["full_chip_clean"]:
                return False, f"Re-parsed ERC report has violations: {parsed_e['module_violations']}"
        else:
            return False, "UNVERIFIED: ERC tool has no independent report-body parser"
        return True, "ok"

    if stage_key == "Foundry CMP Density":
        rec = evidence.get("calibre_density") or evidence.get("cmp_density") or evidence.get("density")
        if not isinstance(rec, dict):
            return False, "Missing calibre_density / density evidence record (Antenna PASS does NOT substitute for CMP Density!)"
        if not rec.get("file") or not _is_sha256_hex(rec.get("sha256")):
            return False, "CMP Density evidence missing file name or 64-hex sha256"
        g_err = _check_stage_gds_sha(rec, "CMP Density")
        if g_err:
            return False, g_err
        fp = _resolve_evidence_file(rec, base_dir)
        if fp is None:
            return False, f"CMP Density report file does not exist on disk: {rec.get('path') or rec.get('file')}"
        if sha256_file(fp) != rec["sha256"]:
            return False, f"CMP Density report live SHA-256 != ledger sha256 for {fp.name}"
        if "calibre_density" in evidence:
            try:
                parsed_d = parse_calibre_drc_summary(fp, chip_border_rules=(), expected_top_cell=expected_top_cell)
            except Exception as exc:
                return False, f"CMP Density report independent re-parse failed: {exc}"
            if not parsed_d["full_chip_clean"]:
                return False, f"Re-parsed CMP Density report has violations: {parsed_d['module_violations']}"
        else:
            return False, "UNVERIFIED: CMP Density tool has no independent report-body parser"
        return True, "ok"

    if stage_key == "Distributed PEX + Full-PVT/MC Post-Sim":
        rec = evidence.get("pex_postsim") or evidence.get("calibre_xrc")
        if not isinstance(rec, dict):
            return False, "Missing pex_postsim / calibre_xrc evidence record"
        claim_sha = rec.get("sha256") or rec.get("report_sha256") or rec.get("netlist_sha256")
        if not _is_sha256_hex(claim_sha) or rec.get("status") != "PASS":
            return False, "PEX/Post-Sim evidence missing valid 64-hex sha256 or status=='PASS'"
        g_err = _check_stage_gds_sha(rec, "PEX/Post-Sim")
        if g_err:
            return False, g_err
        fp = _resolve_evidence_file(rec, base_dir)
        if fp is None:
            return False, f"PEX/Post-Sim report file does not exist on disk: {rec.get('path') or rec.get('file')}"
        if sha256_file(fp) != claim_sha:
            return False, f"PEX/Post-Sim report live SHA-256 != ledger sha256 for {fp.name}"
        if fp.suffix.lower() != ".json":
            return False, f"PEX/Post-Sim evidence must be a structured JSON report with measured metrics (got {fp.name})"
        try:
            pdata = json.loads(fp.read_text(encoding="utf-8"))
        except Exception as exc:
            return False, f"PEX/Post-Sim JSON unreadable: {exc}"
        if pdata.get("overall") != "PASS" and pdata.get("status") != "PASS":
            return False, f"Re-parsed PEX/Post-Sim JSON status is not PASS (got {pdata.get('overall') or pdata.get('status')!r})"
        metrics = pdata.get("metrics")
        # STRICT: 'metrics' field MUST exist and be a non-empty list (reject bare {"overall": "PASS"}!)
        if not isinstance(metrics, list) or len(metrics) == 0:
            return False, "PEX/Post-Sim JSON missing required non-empty 'metrics' measurements list"
        measured_names: Set[str] = set()
        for mr in metrics:
            if not isinstance(mr, dict) or not str(mr.get("metric", "")).strip():
                return False, "PEX/Post-Sim JSON contains malformed metric entry"
            if mr.get("status") != "PASS":
                return False, f"PEX/Post-Sim metric '{mr.get('metric')}' status={mr.get('status')!r} != PASS"
            pv = mr.get("post")
            if pv is None or isinstance(pv, bool) or not isinstance(pv, (int, float)) or not math.isfinite(float(pv)):
                return False, f"PEX/Post-Sim metric '{mr.get('metric')}' has non-finite post value {pv!r}"
            measured_names.add(str(mr["metric"]))
        # Enforce frozen required metrics / corners / temperatures / MC sample count when declared!
        reqs = postsim_requirements or {}
        req_m = set(reqs.get("required_metrics", []))
        if req_m and not req_m.issubset(measured_names):
            return False, f"PEX/Post-Sim missing required metrics {sorted(req_m - measured_names)}"
        req_c = set(reqs.get("required_corners", []))
        raw_top_corners = pdata.get("corners")
        top_corners_set: Set[str] = set()
        if isinstance(raw_top_corners, list):
            if len(raw_top_corners) != len(set(str(x) for x in raw_top_corners)):
                return False, f"PEX/Post-Sim 'corners' list contains duplicate corner entries: {raw_top_corners}"
            top_corners_set = {str(x) for x in raw_top_corners}
        if req_c:
            if not req_c.issubset(top_corners_set):
                return False, f"PEX/Post-Sim missing required PVT corners {sorted(req_c - top_corners_set)}"
        req_t = set(reqs.get("required_temperatures", []))
        if req_t:
            meas_t = set(pdata.get("temperatures", []))
            if not req_t.issubset(meas_t):
                return False, f"PEX/Post-Sim missing required temperatures {sorted(req_t - meas_t)}"
        min_mc = reqs.get("min_mc_samples")
        declared_mc = int(pdata.get("mc_samples", 0) or 0)
        if min_mc is not None and declared_mc < int(min_mc):
            return False, f"PEX/Post-Sim mc_samples={declared_mc} < required {min_mc}"
        # Reject any failed or non-converged Monte Carlo samples
        if int(pdata.get("mc_failed_samples", 0)) > 0 or int(pdata.get("mc_non_converged", 0)) > 0:
            return False, (
                f"PEX/Post-Sim MC has failed/non-converged samples "
                f"(failed={pdata.get('mc_failed_samples', 0)}, non_converged={pdata.get('mc_non_converged', 0)})"
            )
        # ALWAYS require explicit non-empty per-corner numeric measurements covering required metrics,
        # unique required corners, mandatory MC statistical details, AND traceable on-disk extracted netlist!
        c_res = pdata.get("corner_results")
        min_corners = max(2, len(req_c), len(top_corners_set))
        if not isinstance(c_res, (dict, list)) or len(c_res) < min_corners:
            return False, (
                f"PEX/Post-Sim summary-only JSON lacks multi-corner 'corner_results' measurements "
                f"(need >= {min_corners} unique corners for Full-PVT signoff)"
            )
        _META_CORNER_KEYS = {"status", "corner", "name", "temp", "temperature", "vdd", "notes", "comment"}
        expected_corner_metrics = set(req_m) if req_m else set(measured_names)

        def _validate_corner_payload(label_c: str, cv_obj: Any) -> Optional[str]:
            if not isinstance(cv_obj, dict) or not cv_obj:
                return f"PEX/Post-Sim corner '{label_c}' is empty (no measured data)"
            if cv_obj.get("status") == "FAIL":
                return f"PEX/Post-Sim corner '{label_c}' reported status=FAIL"
            corner_metric_keys: Set[str] = set()
            for mk, mv_c in cv_obj.items():
                if mk in _META_CORNER_KEYS:
                    continue
                if isinstance(mv_c, bool):
                    continue
                if isinstance(mv_c, (int, float)):
                    if not math.isfinite(float(mv_c)):
                        return f"PEX/Post-Sim corner '{label_c}' metric '{mk}' is non-finite ({mv_c!r})"
                    corner_metric_keys.add(str(mk))
                elif isinstance(mv_c, dict):
                    if mv_c.get("status") == "FAIL":
                        return f"PEX/Post-Sim corner '{label_c}' metric '{mk}' reported status=FAIL"
                    val_in = mv_c.get("post", mv_c.get("value"))
                    if val_in is not None and not isinstance(val_in, bool) and isinstance(val_in, (int, float)):
                        if not math.isfinite(float(val_in)):
                            return f"PEX/Post-Sim corner '{label_c}' metric '{mk}' is non-finite ({val_in!r})"
                        corner_metric_keys.add(str(mk))
            if not corner_metric_keys:
                return f"PEX/Post-Sim corner '{label_c}' contains 0 finite numeric measurements (empty/status-only dict rejected!)"
            if expected_corner_metrics:
                missing_cm = expected_corner_metrics - corner_metric_keys
                if missing_cm:
                    return (
                        f"PEX/Post-Sim corner '{label_c}' missing required per-corner metrics {sorted(missing_cm)} "
                        f"(got {sorted(corner_metric_keys)})"
                    )
            return None

        seen_corners: Set[str] = set()
        if isinstance(c_res, dict):
            for ck, cv in c_res.items():
                cname = str(ck).strip()
                if not cname:
                    return False, "PEX/Post-Sim 'corner_results' contains empty corner key"
                seen_corners.add(cname)
                c_err = _validate_corner_payload(cname, cv)
                if c_err:
                    return False, c_err
        elif isinstance(c_res, list):
            for idx_c, entry in enumerate(c_res):
                if not isinstance(entry, dict):
                    return False, f"PEX/Post-Sim 'corner_results' entry #{idx_c} must be a dict"
                cname = str(entry.get("corner") or entry.get("name") or "").strip()
                if not cname:
                    return False, f"PEX/Post-Sim 'corner_results' entry #{idx_c} missing unique 'corner' name"
                if cname in seen_corners:
                    return False, f"PEX/Post-Sim 'corner_results' contains duplicate corner '{cname}'"
                seen_corners.add(cname)
                c_err = _validate_corner_payload(cname, entry)
                if c_err:
                    return False, c_err
        if len(seen_corners) < min_corners:
            return False, f"PEX/Post-Sim 'corner_results' has only {len(seen_corners)} unique corners (need >= {min_corners})"
        if req_c and not req_c.issubset(seen_corners):
            return False, f"PEX/Post-Sim 'corner_results' missing required corners {sorted(req_c - seen_corners)}"
        if top_corners_set and not top_corners_set.issubset(seen_corners):
            return False, f"PEX/Post-Sim top-level 'corners' claims {sorted(top_corners_set - seen_corners)} unsupported by 'corner_results'"

        # Mandatory MC statistical evidence whenever MC is required or claimed (omitting mc_stats CANNOT bypass!)
        # Collect ALL post-sim defects across MC stats, extracted netlist, and sim logs so multi-fault cases report cleanly!
        postsim_errs: List[str] = []
        mc_stats = pdata.get("mc_stats", pdata.get("mc_results"))
        mc_required = (min_mc is not None and int(min_mc) > 0) or (declared_mc > 0)
        if mc_required or mc_stats is not None:
            _SAMPLE_CNT_KEYS = {"samples", "n_samples", "mc_samples", "count"}
            _MC_STAT_KEYS = {
                "mean", "avg", "average", "median",
                "std", "sigma", "stdev", "stddev", "sigma3", "3sigma", "three_sigma",
                "var", "variance", "rms", "min", "max",
                "p01", "p05", "p10", "p50", "p90", "p95", "p99",
                "yield", "yield_pct", "pass_rate", "cpk", "worst", "best",
            }
            _MC_NONNEG_KEYS = {
                "std", "sigma", "stdev", "stddev", "sigma3", "3sigma", "three_sigma",
                "var", "variance", "rms", "yield", "yield_pct", "pass_rate",
            }
            _MC_SPREAD_KEYS = {
                "std", "sigma", "stdev", "stddev", "sigma3", "3sigma", "three_sigma",
                "var", "variance", "rms", "min", "max", "yield", "yield_pct", "pass_rate", "cpk",
            }
            _MC_META_STR_KEYS = {"unit", "units", "source", "log", "notes", "comment", "status"}
            if not isinstance(mc_stats, dict) or not mc_stats:
                postsim_errs.append("PEX/Post-Sim missing or empty 'mc_stats' (requires finite numeric MC statistical details)")
            else:
                stat_metric_cnt = 0
                spread_cnt = 0
                stats_samples_val: Optional[int] = None
                mc_local_err = False
                for sk, sv in mc_stats.items():
                    sk_low = str(sk).strip().lower()
                    if isinstance(sv, bool):
                        postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}' has boolean value {sv!r}")
                        mc_local_err = True
                        continue
                    if isinstance(sv, str) and sk_low in _MC_META_STR_KEYS:
                        continue
                    if isinstance(sv, (int, float)):
                        fv = float(sv)
                        if not math.isfinite(fv):
                            postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}' is non-finite ({sv!r})")
                            mc_local_err = True
                        elif sk_low in _SAMPLE_CNT_KEYS:
                            if fv <= 0 or abs(fv - round(fv)) > 1e-6:
                                postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}'={sv!r} must be a positive integer")
                                mc_local_err = True
                            else:
                                stats_samples_val = int(round(fv))
                        elif sk_low in _MC_STAT_KEYS:
                            if sk_low in _MC_NONNEG_KEYS and fv < 0.0:
                                postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}'={fv} must be >= 0 (negative dispersion invalid!)")
                                mc_local_err = True
                            else:
                                stat_metric_cnt += 1
                                if sk_low in _MC_SPREAD_KEYS:
                                    spread_cnt += 1
                        else:
                            postsim_errs.append(
                                f"PEX/Post-Sim mc_stats key '{sk}' is not a recognized statistical measure "
                                f"(expected mean/std/sigma/min/max/p99/yield or per-metric dict)"
                            )
                            mc_local_err = True
                    elif isinstance(sv, dict):
                        if not sv:
                            postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}' is empty")
                            mc_local_err = True
                            continue
                        sub_stat_cnt = 0
                        for k2, v2 in sv.items():
                            k2_low = str(k2).strip().lower()
                            if isinstance(v2, bool):
                                postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}.{k2}' has boolean value {v2!r}")
                                mc_local_err = True
                                continue
                            if isinstance(v2, str) and k2_low in _MC_META_STR_KEYS:
                                continue
                            if isinstance(v2, (int, float)):
                                fv2 = float(v2)
                                if not math.isfinite(fv2):
                                    postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}.{k2}' is non-finite ({v2!r})")
                                    mc_local_err = True
                                elif k2_low in _SAMPLE_CNT_KEYS:
                                    if fv2 <= 0 or abs(fv2 - round(fv2)) > 1e-6:
                                        postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}.{k2}'={v2!r} must be a positive integer")
                                        mc_local_err = True
                                    elif stats_samples_val is None:
                                        stats_samples_val = int(round(fv2))
                                elif k2_low in _MC_STAT_KEYS:
                                    if k2_low in _MC_NONNEG_KEYS and fv2 < 0.0:
                                        postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}.{k2}'={fv2} must be >= 0 (negative dispersion invalid!)")
                                        mc_local_err = True
                                    else:
                                        sub_stat_cnt += 1
                                        if k2_low in _MC_SPREAD_KEYS:
                                            spread_cnt += 1
                                else:
                                    postsim_errs.append(
                                        f"PEX/Post-Sim mc_stats '{sk}.{k2}' is not a recognized statistical measure"
                                    )
                                    mc_local_err = True
                            else:
                                postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}.{k2}' has non-numeric value {v2!r}")
                                mc_local_err = True
                        if sub_stat_cnt > 0:
                            stat_metric_cnt += 1
                    else:
                        postsim_errs.append(f"PEX/Post-Sim mc_stats '{sk}' has unsupported value {sv!r}")
                        mc_local_err = True
                if not mc_local_err and (stat_metric_cnt == 0 or spread_cnt == 0):
                    postsim_errs.append(
                        "PEX/Post-Sim 'mc_stats' lacks valid dispersion statistics (requires recognized mean/std/sigma/min/max/yield with std >= 0)"
                    )
                if stats_samples_val is not None:
                    if min_mc is not None and stats_samples_val < int(min_mc):
                        postsim_errs.append(f"PEX/Post-Sim mc_stats samples={stats_samples_val} < required {min_mc}")
                    if declared_mc > 0 and stats_samples_val != declared_mc:
                        postsim_errs.append(f"PEX/Post-Sim mc_stats samples={stats_samples_val} contradicts top-level mc_samples={declared_mc}")

        net_sha = pdata.get("extracted_netlist_sha256")
        if not _is_sha256_hex(net_sha):
            postsim_errs.append("PEX/Post-Sim missing 64-hex 'extracted_netlist_sha256' binding to actual PEX netlist")
        elif len(set(str(net_sha).lower())) <= 2:
            postsim_errs.append(f"PEX/Post-Sim 'extracted_netlist_sha256' is a synthetic/placeholder hash ({str(net_sha)[:12]}...)")
        # MANDATORY traceable on-disk extracted netlist file (omitting path CANNOT bypass verification!)
        net_raw_path = (
            pdata.get("extracted_netlist_path")
            or pdata.get("extracted_netlist_file")
            or rec.get("extracted_netlist_path")
            or rec.get("extracted_netlist_file")
        )
        if not net_raw_path or not str(net_raw_path).strip():
            postsim_errs.append("PEX/Post-Sim missing mandatory 'extracted_netlist_path'/'extracted_netlist_file' for traceable on-disk PEX netlist verification")
        else:
            nfp = _resolve_evidence_file({"path": str(net_raw_path), "file": Path(str(net_raw_path)).name}, fp.parent)
            if nfp is None and base_dir is not None:
                nfp = _resolve_evidence_file({"path": str(net_raw_path), "file": Path(str(net_raw_path)).name}, base_dir)
            if nfp is None:
                postsim_errs.append(f"PEX/Post-Sim extracted netlist file does not exist on disk: {net_raw_path}")
            elif nfp.stat().st_size == 0:
                postsim_errs.append(f"PEX/Post-Sim extracted netlist file is empty: {net_raw_path}")
            elif _is_sha256_hex(net_sha):
                live_nsha = sha256_file(nfp)
                if live_nsha != str(net_sha):
                    postsim_errs.append(f"PEX/Post-Sim extracted netlist live SHA-256 ({live_nsha[:12]}) != declared ({str(net_sha)[:12]})")
        # Optional simulation log traceability check when declared
        sim_log_raw = pdata.get("sim_log_path") or pdata.get("sim_log_file") or rec.get("sim_log_path") or rec.get("sim_log_file")
        if sim_log_raw:
            lfp = _resolve_evidence_file({"path": str(sim_log_raw), "file": Path(str(sim_log_raw)).name}, fp.parent)
            if lfp is None and base_dir is not None:
                lfp = _resolve_evidence_file({"path": str(sim_log_raw), "file": Path(str(sim_log_raw)).name}, base_dir)
            if lfp is None:
                postsim_errs.append(f"PEX/Post-Sim simulation log file does not exist on disk: {sim_log_raw}")
            else:
                log_sha = pdata.get("sim_log_sha256")
                if log_sha and sha256_file(lfp) != str(log_sha):
                    postsim_errs.append(f"PEX/Post-Sim simulation log SHA-256 mismatch for {sim_log_raw}")
        if postsim_errs:
            return False, "; ".join(postsim_errs)
        return True, "ok"
    return False, f"Unknown stage '{stage_key}'"


def _validate_review_evidence(
    rec: Any,
    layout_sha: str,
    preview_sha: Optional[str],
    label: str,
) -> Tuple[bool, str]:
    if not isinstance(rec, dict):
        return False, f"{label} marked PASS without bound reviewer approval record"
    if not str(rec.get("reviewer", "")).strip() or not str(rec.get("timestamp", "")).strip():
        return False, f"{label} record missing reviewer or timestamp"
    if rec.get("bound_layout_sha256") != layout_sha:
        return False, f"{label} record bound_layout_sha256 mismatch or missing"
    if not preview_sha or rec.get("preview_sha256") != preview_sha:
        return False, f"{label} record preview_sha256 mismatch or missing"
    # Strict: NEVER default missing 'status' to 'PASS'!
    if rec.get("status") != "PASS":
        return False, f"{label} record missing explicit status=='PASS' (got {rec.get('status')!r})"
    return True, "ok"


def _compute_engineering_quality_score(
    cell: LayoutCell,
    pdk: PDKProfile,
    gates: Dict[str, GateResult],
    external_signoff: Dict[str, str],
    critic: Optional[StructuralCriticReport] = None,
) -> Tuple[float, Dict[str, Dict[str, Any]]]:
    """Compute a continuous, discriminative 7-dimension analog layout engineering quality score (0-100).

    Hard verification gates (DRC/LVS/CDL equivalence/Foundry signoff) remain strict binary pass/fail
    gates; this score differentiates engineering quality even among INTERNAL_CHECK_PASS layouts so
    suboptimal routing, skinny aspect ratios, asymmetric coupling, or excessive M4 climbs NEVER get 100/100!

    Weights:
      1. Critical Net Parasitic Control        : 25%
      2. Matching & Diff Parasitic Consistency : 20%
      3. Sensitive Net Isolation & Coupling    : 15%
      4. Routing Quality & Complexity          : 15%
      5. Power & Substrate Integrity           : 10%
      6. Area & Density Efficiency             : 10%
      7. Engineering Polish & Port Ergonomics  :  5%
    """
    import re
    g1 = gates["gate1_drc"]
    g2 = gates["gate2_lvs_lite"]
    g3 = gates["gate3_density"]
    g4 = gates["gate4_beyond_drc"]
    g5 = gates["gate5_parasitics"]
    supply_set = set(cell.power_nets)
    dev_map = {d.name: d for d in cell.devices}
    active_devs = [d for d in cell.devices if not d.is_dummy]

    # ------------------------------------------------------------------
    # 1. Critical Net Parasitic Control (25 pts)
    # ------------------------------------------------------------------
    max_p1 = 25.0
    p1 = max_p1
    net_ests = [ne for ne in g5.metrics.get("net_estimates", []) if ne["net"] not in supply_set]
    bmap = {nb.net: nb for nb in cell.net_budgets}
    crit_m4_fracs: List[float] = []
    if net_ests:
        util_vals: List[float] = []
        len_vals: List[float] = []
        for ne in net_ests:
            nb = bmap.get(ne["net"])
            if nb:
                u_c = (float(ne["c_total_fF"]) / max(float(nb.max_c_total_fF), 1e-6)) if nb.max_c_total_fF is not None else 0.0
                u_r = (float(ne["r_ohm"]) / max(float(nb.max_r_ohm), 1e-6)) if nb.max_r_ohm is not None else 0.0
                if nb.max_c_total_fF is not None or nb.max_r_ohm is not None:
                    util_vals.append(max(u_c, u_r))
            len_vals.append(float(ne["length_um"]))
            # Inspect actual M4+ share on this critical net
            n_rects = [r for r in cell.rects if r.net == ne["net"] and r.layer in ROUTING_METAL_LAYERS and r.role == "route"]
            if n_rects:
                tot_l = sum(r.max_dim for r in n_rects)
                hi_l = sum(r.max_dim for r in n_rects if r.layer in ("M4", "M5", "M6"))
                if tot_l > 2.0:
                    crit_m4_fracs.append(hi_l / tot_l)
        worst_u = max(util_vals) if util_vals else 0.0
        avg_u = (sum(util_vals) / len(util_vals)) if util_vals else 0.0
        avg_len = (sum(len_vals) / len(len_vals)) if len_vals else 0.0
        max_len = max(len_vals) if len_vals else 0.0
        # Smooth deduction for budget utilization above 30% headroom
        p1 -= min(10.0, max(0.0, worst_u - 0.30) * 14.0)
        p1 -= min(4.0, max(0.0, avg_u - 0.25) * 8.0)
        # Smooth deduction for long critical wires
        p1 -= min(5.0, max(0.0, avg_len - 22.0) * 0.12 + max(0.0, max_len - 50.0) * 0.06)
        # Smooth deduction for M4+ climbs on critical nets
        avg_cm4 = (sum(crit_m4_fracs) / len(crit_m4_fracs)) if crit_m4_fracs else 0.0
        p1 -= min(5.0, max(0.0, avg_cm4 - 0.15) * 12.0)
        p1 -= min(8.0, 4.0 * len(g5.violations))
        d1 = f"nets={len(net_ests)}, worst_util={worst_u*100:.0f}%, avg_L={avg_len:.1f}um, crit_M4={avg_cm4*100:.0f}%"
    else:
        if len(active_devs) >= 4:
            p1 = 17.5
            d1 = "no explicit critical net budgets declared (capped at 17.5/25)"
        else:
            p1 = 22.5
            d1 = "small cell without explicit net budgets"
    p1 = round(max(0.0, min(max_p1, p1)), 2)

    # ------------------------------------------------------------------
    # 2. Matching & Differential Parasitic Consistency (20 pts)
    # ------------------------------------------------------------------
    max_p2 = 20.0
    p2 = max_p2
    max_cent_err = 0.0
    for mg in cell.matching_groups:
        cxs, cys = [], []
        for mname, dnames in mg.members.items():
            insts = [dev_map[dn] for dn in dnames if dn in dev_map]
            if insts:
                cxs.append(sum(d.cx for d in insts) / len(insts))
                cys.append(sum(d.cy for d in insts) / len(insts))
        if len(cxs) >= 2:
            max_cent_err = max(max_cent_err, max(cxs) - min(cxs), max(cys) - min(cys))
    p2 -= min(6.0, max(0.0, max_cent_err - 0.05) * 10.0)

    worst_dl, worst_dc, worst_dvia = 0.0, 0.0, 0
    for dp in cell.diff_pairs:
        ep = _estimate_net_rc(cell, pdk, dp.net_p)
        en = _estimate_net_rc(cell, pdk, dp.net_n)
        dl = 100.0 * abs(ep["length_um"] - en["length_um"]) / max(ep["length_um"], en["length_um"], 1e-6)
        dc = 100.0 * abs(ep["c_total_fF"] - en["c_total_fF"]) / max(ep["c_total_fF"], en["c_total_fF"], 1e-6)
        dv = abs(ep["via_cuts"] - en["via_cuts"])
        worst_dl = max(worst_dl, dl)
        worst_dc = max(worst_dc, dc)
        worst_dvia = max(worst_dvia, dv)
    p2 -= min(6.0, max(0.0, worst_dl - 1.0) * 0.45 + max(0.0, worst_dc - 1.5) * 0.45 + 1.5 * worst_dvia)

    # Upper-metal (M2-M6) coverage symmetry over matched members
    up_rects = [r for r in cell.rects if r.layer in ("M2", "M3", "M4", "M5", "M6")]
    worst_cov_spread = 0.0
    for mg in cell.matching_groups:
        if len(mg.members) < 2:
            continue
        covs = []
        for mname, dnames in mg.members.items():
            insts = [dev_map[dn] for dn in dnames if dn in dev_map and not dev_map[dn].is_dummy]
            tot_a = sum(d.bbox.area for d in insts)
            if tot_a <= 1e-6:
                continue
            ov_a = sum(d.bbox.overlap_area(r.bbox) for d in insts for r in up_rects)
            covs.append(min(100.0, 100.0 * ov_a / tot_a))
        if len(covs) >= 2:
            worst_cov_spread = max(worst_cov_spread, max(covs) - min(covs))
    p2 -= min(5.0, max(0.0, worst_cov_spread - 5.0) * 0.25)

    match_viols = [
        v for v in g4.violations
        if any(k in v.code for k in ("MATCH", "CENTROID", "DUMMY", "WPE", "DIFF_", "LOD", "DIFFUSION_BREAK"))
    ]
    p2 -= min(10.0, 4.0 * len(match_viols))
    if len(active_devs) >= 4 and not cell.matching_groups and not cell.diff_pairs:
        p2 = min(p2, 13.0)
    p2 = round(max(0.0, min(max_p2, p2)), 2)
    d2 = f"cent_err={max_cent_err:.2f}um, diff_dL={worst_dl:.1f}%, diff_dC={worst_dc:.1f}%, up_cov_spread={worst_cov_spread:.1f}%"

    # ------------------------------------------------------------------
    # 3. Sensitive Net Isolation & Coupling (15 pts)
    # ------------------------------------------------------------------
    max_p3 = 15.0
    p3 = max_p3
    clk_pat = re.compile(r"(?:^|_)(?:CLK|PHI\d*|RST|CK|LO[IQPN]?)(?:$|_)", re.I)
    pin_by_name = {pn.name: pn for pn in cell.pins}
    clk_agg_nets = set()
    out_agg_nets = set()
    diff_in_victims = set()
    all_victims = set()
    for pn in cell.pins:
        if clk_pat.search(pn.name):
            clk_agg_nets.add(pn.name)
        elif pn.direction == "output":
            if not any(pn.name in (dp.net_p, dp.net_n) for dp in cell.diff_pairs):
                out_agg_nets.add(pn.name)
    for nb in cell.net_budgets:
        if nb.role == "DIFF":
            diff_in_victims.add(nb.net)
            all_victims.add(nb.net)
        elif nb.role in ("HIGH_Z", "REGEN"):
            all_victims.add(nb.net)
        elif nb.role == "OUTPUT":
            if not any(nb.net in (dp.net_p, dp.net_n) for dp in cell.diff_pairs):
                out_agg_nets.add(nb.net)
    for dp in cell.diff_pairs:
        all_victims.add(dp.net_p)
        all_victims.add(dp.net_n)
        if not any(pin_by_name.get(n) and pin_by_name[n].direction == "output" for n in (dp.net_p, dp.net_n)):
            diff_in_victims.add(dp.net_p)
            diff_in_victims.add(dp.net_n)

    net_metal_bbs: Dict[str, List[BBox]] = {}
    for r in cell.rects:
        if r.net and r.layer in ("M1", "M2", "M3", "M4", "M5"):
            net_metal_bbs.setdefault(r.net, []).append(r.bbox)

    min_av_gap = 99.0
    max_av_asym = 0.0
    av_pairs_checked = 0
    for an, vic_pool in [(n, all_victims) for n in clk_agg_nets] + [(n, diff_in_victims) for n in out_agg_nets]:
        ra = net_metal_bbs.get(an, [])
        if not ra:
            continue
        for vn in vic_pool:
            if vn == an:
                continue
            rv = net_metal_bbs.get(vn, [])
            if rv:
                av_pairs_checked += 1
                min_av_gap = min(min_av_gap, min(a.gap_to(b) for a in ra for b in rv))
        # Check differential coupling asymmetry: |gap(agg, P) - gap(agg, N)| on pin AND metal!
        for dp in cell.diff_pairs:
            if an in (dp.net_p, dp.net_n):
                continue
            rp = net_metal_bbs.get(dp.net_p, [])
            rn = net_metal_bbs.get(dp.net_n, [])
            if rp and rn:
                gp = min(a.gap_to(b) for a in ra for b in rp)
                gn = min(a.gap_to(b) for a in ra for b in rn)
                if min(gp, gn) < 12.0:
                    max_av_asym = max(max_av_asym, abs(gp - gn))
            if an in pin_by_name and dp.net_p in pin_by_name and dp.net_n in pin_by_name:
                pa, pp, pn_o = pin_by_name[an], pin_by_name[dp.net_p], pin_by_name[dp.net_n]
                dp_dist = math.hypot(pa.cx - pp.cx, pa.cy - pp.cy)
                dn_dist = math.hypot(pa.cx - pn_o.cx, pa.cy - pn_o.cy)
                if min(dp_dist, dn_dist) < 18.0:
                    max_av_asym = max(max_av_asym, abs(dp_dist - dn_dist))

    if min_av_gap < 3.5:
        p3 -= min(5.0, (3.5 - min_av_gap) * 1.8)
    if max_av_asym > 1.5:
        p3 -= min(5.0, (max_av_asym - 1.5) * 0.65)

    # Non-owned M3/M4 overflight over matched passive arrays (resistor / BJT / MIM)
    passive_devs = [d for d in active_devs if d.kind in ("resistor", "bjt", "mim_cap")]
    overflight_ratio = 0.0
    if passive_devs:
        p_area = sum(d.bbox.area for d in passive_devs)
        ov_area = 0.0
        hi_route = [r for r in cell.rects if r.layer in ("M3", "M4") and r.role == "route" and r.net not in supply_set]
        for d in passive_devs:
            d_nets = set(d.nets.values())
            for r in hi_route:
                if r.net not in d_nets:
                    ov_area += d.bbox.overlap_area(r.bbox)
        overflight_ratio = 100.0 * ov_area / max(p_area, 1e-6)
        p3 -= min(4.0, max(0.0, overflight_ratio - 3.0) * 0.35)

    # Local BJT guard-ring check
    bjt_devs = [d for d in active_devs if d.kind == "bjt"]
    has_local_bjt_gr = True
    if bjt_devs:
        bjt_bb = BBox(min(d.x0 for d in bjt_devs), min(d.y0 for d in bjt_devs), max(d.x1 for d in bjt_devs), max(d.y1 for d in bjt_devs))
        cell_bb_full = cell.bbox()
        has_local_bjt_gr = any(
            (gr.outer_bbox[2] - gr.outer_bbox[0]) < 0.85 * cell_bb_full.width
            and gr.outer_bbox[0] <= bjt_bb.x0 + 0.5 and gr.outer_bbox[2] >= bjt_bb.x1 - 0.5
            and gr.outer_bbox[1] <= bjt_bb.y0 + 0.5 and gr.outer_bbox[3] >= bjt_bb.y1 - 0.5
            for gr in cell.guard_rings
        )
        if not has_local_bjt_gr:
            p3 -= 3.5

    # Silicon-IP structural isolation penalties (power-under-passive & M4 over sensitive diff/latch MOS)
    pwr_under_cnt = critic.power_under_passive_count if critic else 0
    sens_m4_um = critic.sensitive_mos_m4_overflight_um if critic else 0.0
    if pwr_under_cnt > 0:
        p3 -= min(4.5, 1.5 * pwr_under_cnt)
    if sens_m4_um > 2.0:
        p3 -= min(3.5, (sens_m4_um - 2.0) * 0.25)

    # Cap isolation score when a multi-port/multi-device circuit has ZERO aggressor-victim pairs audited!
    if len(active_devs) >= 4 and len(cell.pins) >= 5 and av_pairs_checked == 0:
        p3 = min(p3, 11.0)
    p3 = round(max(0.0, min(max_p3, p3)), 2)
    d3 = f"av_pairs={av_pairs_checked}, av_gap={min_av_gap if min_av_gap < 90 else -1:.1f}um, av_asym={max_av_asym:.1f}um, passive_ov={overflight_ratio:.1f}%, pwr_under_pas={pwr_under_cnt}, sens_M4={sens_m4_um:.1f}um, bjt_lgr={has_local_bjt_gr}"

    # ------------------------------------------------------------------
    # 4. Routing Quality & Complexity (15 pts)
    # ------------------------------------------------------------------
    max_p4 = 15.0
    p4 = max_p4
    sig_routes = [r for r in cell.rects if r.role in ("route", "diff") and r.layer in ROUTING_METAL_LAYERS and r.net not in supply_set]
    sig_tot_len = sum(r.max_dim for r in sig_routes)
    sig_m4p_len = sum(r.max_dim for r in sig_routes if r.layer in ("M4", "M5", "M6"))
    m4p_pct = (100.0 * sig_m4p_len / sig_tot_len) if sig_tot_len > 1e-6 else 0.0
    p4 -= min(6.5, max(0.0, m4p_pct - 12.0) * 0.22)

    sig_vias = [v for v in cell.vias if v.net and v.net not in supply_set and v.via_type not in ("LICON", "MCON")]
    n_sig_nets = max(1, len({r.net for r in sig_routes if r.net}))
    vias_per_net = len(sig_vias) / float(n_sig_nets)
    p4 -= min(4.0, max(0.0, vias_per_net - 4.5) * 0.70)

    # Check if any signal route escapes outside the outermost guard ring
    escaped_routes = 0
    if cell.guard_rings:
        gr_x0 = min(g.outer_bbox[0] for g in cell.guard_rings)
        gr_y0 = min(g.outer_bbox[1] for g in cell.guard_rings)
        gr_x1 = max(g.outer_bbox[2] for g in cell.guard_rings)
        gr_y1 = max(g.outer_bbox[3] for g in cell.guard_rings)
        for r in sig_routes:
            if r.x0 < gr_x0 - 0.05 or r.x1 > gr_x1 + 0.05 or r.y0 < gr_y0 - 0.05 or r.y1 > gr_y1 + 0.05:
                escaped_routes += 1
        p4 -= min(5.0, 2.5 * escaped_routes)

    avg_detour = critic.avg_critical_detour_ratio if critic else 1.0
    if avg_detour > 1.85:
        p4 -= min(2.5, (avg_detour - 1.85) * 1.6)

    p4 = round(max(0.0, min(max_p4, p4)), 2)
    d4 = f"sig_M4+={m4p_pct:.1f}%, vias/net={vias_per_net:.1f}, detour={avg_detour:.2f}x, escaped={escaped_routes}"

    # ------------------------------------------------------------------
    # 5. Power & Substrate Integrity (10 pts)
    # ------------------------------------------------------------------
    max_p5 = 10.0
    p5 = max_p5
    e2m = g4.metrics.get("engine2_resistive", {})
    worst_ir = float(e2m.get("worst_ir_drop_mV", 0.0))
    worst_em = float(e2m.get("worst_seg_em_ratio", 0.0))
    cur_src = str(e2m.get("current_source", "ESTIMATED"))
    worst_tap = float(g2.metrics.get("worst_tap_dist_um", 0.0))
    p5 -= min(4.0, max(0.0, worst_ir - 1.0) * 0.80)
    p5 -= min(3.0, max(0.0, worst_em - 0.40) * 5.0)
    p5 -= min(3.0, max(0.0, worst_tap - 10.0) * 0.30)
    well_interl = critic.well_interleaving_um if critic else 0.0
    nw_isl = critic.nwell_island_count if critic else 0
    if well_interl > 0.5:
        p5 -= min(4.0, 2.0 + 0.25 * well_interl)
    if critic and critic.pmos_row_count >= 2 and nw_isl > 2:
        p5 -= min(1.5, 0.5 * (nw_isl - 1))
    # Unverified estimated currents cap power confidence at 8.5/10 so estimated runs never claim 10/10!
    if cur_src not in ("DC_OP_VERIFIED", "TRANSIENT_VERIFIED"):
        p5 = min(p5, 8.5)
    p5 = round(max(0.0, min(max_p5, p5)), 2)
    d5 = f"IR={worst_ir:.2f}mV, EM={worst_em*100:.0f}%, tap={worst_tap:.1f}um, well_intlv={well_interl:.1f}um, NW_isl={nw_isl}, cur={cur_src}"

    # ------------------------------------------------------------------
    # 6. Area & Density Efficiency (10 pts — uses TRUE Device Footprint, NOT halo EffOcc!)
    # ------------------------------------------------------------------
    max_p6 = 10.0
    g3m = g3.metrics
    dev_fp = float(g3m.get("device_footprint_ratio_pct", 0.0))
    dev_void = float(g3m.get("device_only_void_ratio", g3m.get("largest_void_ratio", 0.0))) * 100.0
    ar_val = float(g3m.get("aspect_ratio", 1.0))
    # True Device Footprint (4.5 pts): 62%+ -> 4.5, 39% -> 1.3
    fp_pts = max(0.0, min(4.5, 4.5 * (dev_fp - 28.0) / 34.0))
    # Device-Only Void (3.0 pts): <=5% -> 3.0, 20%+ -> 0.0
    void_pts = max(0.0, min(3.0, 3.0 * (20.0 - dev_void) / 15.0))
    # Aspect Ratio (2.5 pts): <=1.35 -> 2.5, 1.80 -> 0.9, >=2.2 -> 0.0
    ar_eff = max(ar_val, 1.0 / max(ar_val, 1e-6))
    ar_pts = max(0.0, min(2.5, 2.5 * (2.20 - ar_eff) / 0.85))
    p6_raw = fp_pts + void_pts + ar_pts
    quad_sp = critic.quadrant_density_spread_pct if critic else 0.0
    inter_dead = critic.inter_block_dead_void_pct if critic else 0.0
    row_cv = critic.row_width_cv if critic else 0.0
    if quad_sp > 28.0:
        p6_raw -= min(1.5, (quad_sp - 28.0) * 0.06)
    if inter_dead > 22.0:
        p6_raw -= min(1.5, (inter_dead - 22.0) * 0.12)
    if row_cv > 0.35:
        p6_raw -= min(1.0, (row_cv - 0.35) * 2.5)
    p6 = round(max(0.0, min(max_p6, p6_raw)), 2)
    d6 = f"DevFP={dev_fp:.1f}%, DevVoid={dev_void:.1f}%, Dead={inter_dead:.1f}%, QSpread={quad_sp:.1f}pp, RowCV={row_cv:.2f}, AR={ar_eff:.2f}:1"

    # ------------------------------------------------------------------
    # 7. Engineering Polish & Port Ergonomics (5 pts)
    # ------------------------------------------------------------------
    max_p7 = 5.0
    p7 = max_p7
    # Check differential port Y/X mirror symmetry
    max_port_y_skew = 0.0
    for dp in cell.diff_pairs:
        if dp.net_p in pin_by_name and dp.net_n in pin_by_name:
            pp, pn_o = pin_by_name[dp.net_p], pin_by_name[dp.net_n]
            if abs(pp.cx - pn_o.cx) > 3.0:
                # L/R mirrored ports MUST share identical Y!
                max_port_y_skew = max(max_port_y_skew, abs(pp.cy - pn_o.cy))
    p7 -= min(2.5, max(0.0, max_port_y_skew - 0.25) * 0.80)

    # Check clock port centerline alignment when symmetry axis exists
    clk_off_axis = 0.0
    if cell.symmetry_axis_x is not None:
        for pn in cell.pins:
            if clk_pat.search(pn.name):
                clk_off_axis = max(clk_off_axis, abs(pn.cx - cell.symmetry_axis_x))
    p7 -= min(2.0, max(0.0, clk_off_axis - 2.0) * 0.25)

    p7 = round(max(0.0, min(max_p7, p7)), 2)
    d7 = f"diff_pin_dY={max_port_y_skew:.2f}um, clk_axis_err={clk_off_axis:.1f}um"

    breakdown = {
        "1_critical_net_parasitics": {"score": p1, "max_score": max_p1, "weight_pct": 25.0, "detail": d1},
        "2_matching_and_diff_symmetry": {"score": p2, "max_score": max_p2, "weight_pct": 20.0, "detail": d2},
        "3_isolation_and_coupling": {
            "score": p3,
            "max_score": max_p3,
            "weight_pct": 15.0,
            "detail": d3,
            "metrics": {
                "av_min_gap_um": round(min_av_gap, 2) if min_av_gap < 90 else -1.0,
                "av_asym_um": round(max_av_asym, 2),
                "passive_overflight_pct": round(overflight_ratio, 2),
                "bjt_has_local_guard_ring": bool(has_local_bjt_gr),
            },
        },
        "4_routing_quality_and_complexity": {"score": p4, "max_score": max_p4, "weight_pct": 15.0, "detail": d4},
        "5_power_and_substrate_integrity": {"score": p5, "max_score": max_p5, "weight_pct": 10.0, "detail": d5},
        "6_area_and_density_efficiency": {"score": p6, "max_score": max_p6, "weight_pct": 10.0, "detail": d6},
        "7_engineering_polish_and_ports": {"score": p7, "max_score": max_p7, "weight_pct": 5.0, "detail": d7},
    }
    total_q = round(sum(v["score"] for v in breakdown.values()), 1)
    # Any hard DRC or LVS-Lite failure caps total quality score below 50
    if g1.status == "FAIL" or g2.status == "FAIL":
        total_q = min(total_q, 49.0)
    return total_q, breakdown


def verify_layout(
    cell: LayoutCell,
    pdk: PDKProfile,
    visual_preview_path: str = "",
    gds_path: str = "",
    external_signoff_override: Optional[Dict[str, Any]] = None,
    visual_review_status: str = "NOT RUN",
    human_approval_status: str = "NOT RUN",
    review_signoff_evidence: Optional[Dict[str, Any]] = None,
    require_constraints: bool = False,
    evidence_base_dir: Optional[str | Path] = None,
    postsim_requirements: Optional[Dict[str, Any]] = None,
    expected_source_top_cell: Optional[str] = None,
    branch_currents_mA: Optional[Dict[str, float]] = None,
    current_source: str = "ESTIMATED",
) -> SignoffReport:
    layout_sha = cell.sha256()
    g1 = check_drc(cell, pdk)
    g2 = check_lvs_lite(cell, pdk)
    g3 = check_density(cell, pdk)
    g4, bd_score = check_beyond_drc(cell, pdk)
    g5 = check_parasitics_and_performance(cell, pdk)

    # Engine 1 (Device & Physical Geometry Extractor): per-finger connectivity, S/D sharing, Diffusion Break, Bulk/Well/Tap
    has_macro_bulk_ctx = bool(cell.pins or cell.guard_rings or any(r.layer == "TAP" for r in cell.rects))
    geom_rep = extract_and_audit_geometry(cell, pdk, strict_bulk_tap=has_macro_bulk_ctx)
    g2.metrics["extracted_fingers"] = geom_rep.metrics["extracted_fingers"]
    g2.metrics["shared_sd_junctions"] = geom_rep.metrics["shared_sd_junctions"]
    g2.metrics["uncontacted_cascode_junctions"] = geom_rep.metrics["uncontacted_cascode_junctions"]
    g2.metrics["bulk_tap_errs"] = geom_rep.metrics["bulk_tap_errs"]
    g2.metrics["worst_tap_dist_um"] = geom_rep.metrics["worst_tap_dist_um"]
    for gv in geom_rep.violations:
        vv = Violation(gv.gate, gv.code, gv.severity, gv.message, gv.bbox)
        if gv.gate == "gate2_lvs_lite":
            g2.violations.append(vv)
            g2.status = "FAIL"
        elif gv.gate == "gate4_beyond_drc":
            g4.violations.append(vv)
            g4.status = "FAIL"
            sub = g4.metrics.get("subchecks")
            if isinstance(sub, dict):
                if gv.code == "DIFFUSION_BREAK_MISMATCH" and "4_matching_centroid_dummy_lod" in sub:
                    sub["4_matching_centroid_dummy_lod"]["status"] = "FAIL"
                elif gv.code in ("WELL_TAP_DISTANCE_EXCEEDED", "SUBSTRATE_TAP_DISTANCE_EXCEEDED") and "3_isolation_guard_rings" in sub:
                    sub["3_isolation_guard_rings"]["status"] = "FAIL"
                app_subs = [s for s in sub.values() if s["status"] != "NOT_APPLICABLE"]
                passed_c = sum(1 for s in app_subs if s["status"] == "PASS")
                bd_score = round(100.0 * passed_c / max(len(app_subs), 1), 1)
                g4.metrics["score"] = bd_score
                g4.metrics["passed_items"] = f"{passed_c}/{len(app_subs)}"

    # Engine 2 (Resistive Network MNA Solver: G·V = I): propagate caller's branch_currents_mA & current_source!
    res_rep = audit_resistive_networks(
        cell,
        pdk,
        branch_currents_mA=branch_currents_mA,
        current_source=current_source,
    )
    g4.metrics["engine2_resistive"] = res_rep.metrics
    g5.metrics["mna_r_eq_ohm"] = {
        net: nr.r_eq_worst_ohm for net, nr in res_rep.net_results.items() if nr.r_eq_worst_ohm > 0
    }
    if res_rep.source_equipotential_mV:
        g4.metrics["source_equipotential_mV"] = res_rep.source_equipotential_mV
    if res_rep.diff_r_eq_ohm:
        g4.metrics["diff_mna_r_eq_ohm"] = res_rep.diff_r_eq_ohm
    for rv in res_rep.violations:
        vv = Violation(rv.gate, rv.code, rv.severity, rv.message, rv.bbox)
        g4.violations.append(vv)
        g4.status = "FAIL"
        sub = g4.metrics.get("subchecks")
        if isinstance(sub, dict):
            if rv.code in ("LOCAL_SEGMENT_EM_VIOLATION", "LOCAL_VIA_EM_BOTTLENECK", "CURRENT_CROWDING_RISK", "STATIC_IR_DROP_EXCEEDED"):
                if "2_em_current_density" in sub:
                    sub["2_em_current_density"]["status"] = "FAIL"
            elif rv.code in ("GUARD_RING_HIGH_IMPEDANCE", "SHIELD_HIGH_IMPEDANCE"):
                if "3_isolation_guard_rings" in sub:
                    sub["3_isolation_guard_rings"]["status"] = "FAIL"
            elif rv.code == "SOURCE_IR_MISMATCH":
                if "4_matching_centroid_dummy_lod" in sub:
                    sub["4_matching_centroid_dummy_lod"]["status"] = "FAIL"
            elif rv.code == "DIFF_RESISTANCE_MISMATCH":
                if "6_differential_route_symmetry" in sub:
                    sub["6_differential_route_symmetry"]["status"] = "FAIL"
            app_subs = [s for s in sub.values() if s["status"] != "NOT_APPLICABLE"]
            passed_c = sum(1 for s in app_subs if s["status"] == "PASS")
            bd_score = round(100.0 * passed_c / max(len(app_subs), 1), 1)
            g4.metrics["score"] = bd_score
            g4.metrics["passed_items"] = f"{passed_c}/{len(app_subs)}"
    g6, hashes, review = check_artifacts_and_visual_gate(
        cell,
        visual_preview_path=visual_preview_path,
        gds_path=gds_path,
        visual_review_status=visual_review_status,
        human_approval_status=human_approval_status,
    )

    # Honest constraint coverage reporting (never mistake an empty-constraint precheck for full electrical coverage!)
    active_devs_cnt = sum(1 for d in cell.devices if not d.is_dummy)
    has_constraints = bool(cell.matching_groups or cell.diff_pairs or cell.net_budgets)
    constraint_scope = "CONSTRAINED_CHECK" if (has_constraints or active_devs_cnt < 2) else "GEOMETRY_PRECHECK_ONLY"
    g4.metrics["constraint_scope"] = constraint_scope
    g4.metrics["matching_groups_count"] = len(cell.matching_groups)
    g4.metrics["diff_pairs_count"] = len(cell.diff_pairs)
    g5.metrics["net_budgets_count"] = len(cell.net_budgets)
    if require_constraints and active_devs_cnt >= 2 and not has_constraints:
        g4.status = "FAIL"
        g4.violations.append(
            Violation(
                "gate4_beyond_drc",
                "MISSING_REQUIRED_CONSTRAINTS",
                "CRITICAL",
                f"Multi-device cell ({active_devs_cnt} active devices) has 0 matching_groups, 0 diff_pairs, and 0 net_budgets under require_constraints=True!",
            )
        )

    ext: Dict[str, str] = {
        "Foundry DRC (Magic / Calibre)": "NOT RUN",
        "Foundry LVS (Netgen / Calibre)": "NOT RUN",
        "Foundry ERC": "NOT RUN",
        "Foundry Antenna": "NOT RUN",
        "Foundry CMP Density": "NOT RUN",
        "Distributed PEX + Full-PVT/MC Post-Sim": "NOT RUN",
    }
    ext_invalid = False
    ext_failed = False
    drc_border_only = False
    ev_base = Path(evidence_base_dir) if evidence_base_dir else None
    if external_signoff_override:
        stages = dict(external_signoff_override.get("stages", external_signoff_override))
        # Backward-compat notice: legacy combined key only maps Antenna if antenna evidence is present, NEVER fakes ERC/Density!
        if "Foundry ERC / Antenna / CMP Density" in stages:
            legacy_val = stages["Foundry ERC / Antenna / CMP Density"]
            if legacy_val == "FAIL":
                for gk in ("Foundry ERC", "Foundry Antenna", "Foundry CMP Density"):
                    stages.setdefault(gk, "FAIL")
            elif legacy_val == "PASS" and "Foundry Antenna" not in stages:
                stages["Foundry Antenna"] = "PASS"
        evidence = external_signoff_override.get("evidence", {})
        claims_pass = any(stages.get(k) == "PASS" for k in ext)
        bound_sha = external_signoff_override.get("bound_layout_sha256")
        bound_gds_sha = external_signoff_override.get("bound_gds_sha256")
        gds_bind_src = external_signoff_override.get("gds_binding_source")
        if claims_pass and gds_bind_src == "caller_rebound_unverified":
            ext_invalid = True
            g6.status = "FAIL"
            g6.violations.append(
                Violation(
                    "gate6_artifacts",
                    "UNPROVEN_GDS_REBIND",
                    "CRITICAL",
                    "External signoff ledger bound a caller-supplied GDS without runner manifest provenance (cannot prove reports ran on this GDS)!",
                )
            )
        elif claims_pass and not bound_sha:
            ext_invalid = True
            g6.status = "FAIL"
            g6.violations.append(
                Violation(
                    "gate6_artifacts",
                    "MISSING_SIGNOFF_BINDING",
                    "CRITICAL",
                    "External signoff claims PASS without bound_layout_sha256 binding to current layout IR!",
                )
            )
        elif bound_sha and bound_sha != layout_sha:
            ext_invalid = True
            g6.status = "FAIL"
            g6.violations.append(
                Violation(
                    "gate6_artifacts",
                    "STALE_EXTERNAL_SIGNOFF",
                    "CRITICAL",
                    f"External signoff ledger bound to SHA {bound_sha[:12]} != current layout SHA {layout_sha[:12]}",
                )
            )
        elif claims_pass and hashes.get("gds_sha256") and not bound_gds_sha:
            # Strict GDS cryptographic binding: when a GDS is presented alongside external PASS claims, bound_gds_sha256 is MANDATORY!
            ext_invalid = True
            g6.status = "FAIL"
            g6.violations.append(
                Violation(
                    "gate6_artifacts",
                    "MISSING_GDS_SIGNOFF_BINDING",
                    "CRITICAL",
                    "External signoff claims PASS for a delivered GDS without mandatory bound_gds_sha256 binding!",
                )
            )
        elif bound_gds_sha and hashes.get("gds_sha256") and bound_gds_sha != hashes["gds_sha256"]:
            ext_invalid = True
            g6.status = "FAIL"
            g6.violations.append(
                Violation(
                    "gate6_artifacts",
                    "STALE_EXTERNAL_SIGNOFF",
                    "CRITICAL",
                    f"External signoff ledger bound_gds_sha256 {bound_gds_sha[:12]} != current GDS SHA {hashes['gds_sha256'][:12]}",
                )
            )
        else:
            exp_top = external_signoff_override.get("top_cell") or cell.name
            exp_src_top = expected_source_top_cell or external_signoff_override.get("source_top_cell") or cell.name
            ps_reqs = postsim_requirements or external_signoff_override.get("postsim_requirements")
            req_manifest_ok = (gds_bind_src == "runner_manifest") or bool(bound_gds_sha and external_signoff_override.get("run_id"))
            src_trace = external_signoff_override.get("source_cdl_traceability")
            sk_prov = external_signoff_override.get("skill_provenance")
            if isinstance(sk_prov, dict):
                # Verify loaded helper SKILL content hashes & combined bundle hash (prevents blind load-stripping bypass!)
                loaded_refs = sk_prov.get("loaded_helper_refs") or []
                helper_list = sk_prov.get("helper_skills") or []
                if loaded_refs and (not helper_list or sk_prov.get("all_loaded_helpers_hashed") is False):
                    ext_invalid = True
                    g6.status = "FAIL"
                    g6.violations.append(
                        Violation(
                            "gate6_artifacts",
                            "MISSING_HELPER_SKILL_HASH",
                            "CRITICAL",
                            f"SKILL provenance declares loaded helper(s) {loaded_refs} without complete content SHA-256 bindings!",
                        )
                    )
                if sk_prov.get("effective_instructions_match") is False:
                    ext_invalid = True
                    g6.status = "FAIL"
                    g6.violations.append(
                        Violation(
                            "gate6_artifacts",
                            "SKILL_EFFECTIVE_INSTRUCTIONS_MISMATCH",
                            "CRITICAL",
                            "Executed SKILL effective instructions differ from uploaded SKILL effective instructions!",
                        )
                    )
                for h_rec in helper_list:
                    if not isinstance(h_rec, dict) or not _is_sha256_hex(h_rec.get("sha256")):
                        ext_invalid = True
                        g6.status = "FAIL"
                        g6.violations.append(
                            Violation(
                                "gate6_artifacts",
                                "INVALID_HELPER_SKILL_HASH",
                                "CRITICAL",
                                f"Helper SKILL record missing valid SHA-256: {h_rec}",
                            )
                        )
                        continue
                    hp_disk = _resolve_evidence_file(h_rec, ev_base)
                    if hp_disk is not None:
                        actual_h = sha256_file(hp_disk)
                        if actual_h != h_rec["sha256"]:
                            ext_invalid = True
                            g6.status = "FAIL"
                            g6.violations.append(
                                Violation(
                                    "gate6_artifacts",
                                    "SKILL_HELPER_HASH_MISMATCH",
                                    "CRITICAL",
                                    f"Helper SKILL '{hp_disk.name}' SHA {actual_h[:12]} != ledger bound {h_rec['sha256'][:12]}",
                                )
                            )
            for k in ext:
                v = stages.get(k)
                if v in VALID_EXTERNAL_STATES:
                    if v == "PASS":
                        if k == "Foundry LVS (Netgen / Calibre)" and isinstance(src_trace, dict) and src_trace.get("independent_source_cdl_verified") is False:
                            ext_invalid = True
                            g6.status = "FAIL"
                            g6.violations.append(
                                Violation(
                                    "gate6_artifacts",
                                    "UNVERIFIED_LVS_SOURCE_CDL",
                                    "CRITICAL",
                                    f"Rejected LVS PASS: LVS source CDL failed independent traceability check against user source CDL ({src_trace.get('errors')})",
                                )
                            )
                            continue
                        ok_ev, reason_ev = _validate_stage_evidence(
                            k,
                            evidence,
                            base_dir=ev_base,
                            expected_top_cell=exp_top,
                            expected_source_top_cell=exp_src_top,
                            expected_gds_sha256=hashes.get("gds_sha256"),
                            postsim_requirements=ps_reqs,
                            require_manifest_verified=req_manifest_ok,
                        )
                        if not ok_ev:
                            ext_invalid = True
                            g6.status = "FAIL"
                            g6.violations.append(
                                Violation(
                                    "gate6_artifacts",
                                    "UNSUPPORTED_SIGNOFF_CLAIM",
                                    "CRITICAL",
                                    f"Rejected unverified PASS for '{k}': {reason_ev}",
                                )
                            )
                            continue
                        if k == "Foundry DRC (Magic / Calibre)" and reason_ev == "ok_block_border_only":
                            drc_border_only = True
                    elif v == "FAIL":
                        ext_failed = True
                        g6.status = "FAIL"
                        g6.violations.append(
                            Violation(
                                "gate6_artifacts",
                                "EXTERNAL_SIGNOFF_FAILED",
                                "CRITICAL",
                                f"External Foundry verification stage '{k}' reported FAIL!",
                            )
                        )
                    ext[k] = v

    # Validate human & visual review signoff records (bare manual "PASS" strings cannot unlock TAPEOUT_READY!)
    approvals = review_signoff_evidence or (external_signoff_override or {}).get("signoff_approvals") or {}
    vis_verified = False
    hum_verified = False
    if review["visual_review"] == "PASS":
        vis_ok, vis_msg = _validate_review_evidence(
            approvals.get("visual_review"), layout_sha, hashes.get("preview_sha256"), "visual_review"
        )
        if vis_ok:
            vis_verified = True
        else:
            g6.violations.append(
                Violation("gate6_artifacts", "UNSUPPORTED_SIGNOFF_CLAIM", "HIGH", f"visual_review PASS not backed by bound approval record: {vis_msg}")
            )
    if review["human_approval"] == "PASS":
        hum_ok, hum_msg = _validate_review_evidence(
            approvals.get("human_approval"), layout_sha, hashes.get("preview_sha256"), "human_approval"
        )
        if hum_ok:
            hum_verified = True
        else:
            g6.violations.append(
                Violation("gate6_artifacts", "UNSUPPORTED_SIGNOFF_CLAIM", "HIGH", f"human_approval PASS not backed by bound approval record: {hum_msg}")
            )
    g6.metrics["visual_review_verified"] = vis_verified
    g6.metrics["human_approval_verified"] = hum_verified
    g6.metrics["constraint_scope"] = constraint_scope

    gates = {
        "gate1_drc": g1,
        "gate2_lvs_lite": g2,
        "gate3_density": g3,
        "gate4_beyond_drc": g4,
        "gate5_parasitics": g5,
        "gate6_artifacts": g6,
    }

    internal_core_ok = (
        all(gates[k].status == "PASS" for k in ("gate1_drc", "gate2_lvs_lite", "gate3_density", "gate4_beyond_drc", "gate5_parasitics"))
        and g6.status != "FAIL"
        and not ext_invalid
        and not ext_failed
    )

    foundry_drc_lvs_ok = (
        ext["Foundry DRC (Magic / Calibre)"] == "PASS"
        and ext["Foundry LVS (Netgen / Calibre)"] == "PASS"
    )
    all_ext_ok = all(v == "PASS" for v in ext.values())
    gds_bound_for_tapeout = bool(hashes.get("gds_sha256")) and bool(
        external_signoff_override
        and external_signoff_override.get("bound_gds_sha256") == hashes.get("gds_sha256")
    )
    # Chip-border DRC violations (full_chip_clean=False) may pass block-level PHYSICAL_VERIFICATION_PASS,
    # but MUST NEVER unlock full-chip TAPEOUT_READY without an explicit signed border_waiver record!
    border_waived = False
    if drc_border_only:
        waiver_rec = (
            (review_signoff_evidence or {}).get("border_waiver")
            or (external_signoff_override or {}).get("border_waiver")
            or ((external_signoff_override or {}).get("signoff_approvals") or {}).get("border_waiver")
        )
        if isinstance(waiver_rec, dict) and waiver_rec.get("status") == "PASS" and waiver_rec.get("bound_layout_sha256") == layout_sha and str(waiver_rec.get("reviewer", "")).strip():
            border_waived = True
        g6.metrics["drc_scope"] = "BLOCK_LEVEL_BORDER_WAIVED" if border_waived else "BLOCK_LEVEL_BORDER_UNWAIVED"
    else:
        g6.metrics["drc_scope"] = "FULL_CHIP"

    all_reviews_ok = (
        g6.status == "PASS"
        and gds_bound_for_tapeout
        and vis_verified
        and hum_verified
        and (not drc_border_only or border_waived)
    )

    if not internal_core_ok:
        level = "FAIL"
    elif foundry_drc_lvs_ok and all_ext_ok and all_reviews_ok:
        level = "TAPEOUT_READY"
    elif foundry_drc_lvs_ok:
        level = "PHYSICAL_VERIFICATION_PASS"
    else:
        level = "INTERNAL_CHECK_PASS"

    # Silicon-IP Structural Critic (well coherence, power-under-passive, 6-bucket space, M4 over diff, detour)
    critic_rep = audit_layout_structure(cell, pdk)
    g3.metrics["structural_critic"] = critic_rep.to_dict()
    g4.metrics["structural_critic_findings"] = [asdict(f) for f in critic_rep.findings]

    q_score, q_breakdown = _compute_engineering_quality_score(cell, pdk, gates, ext, critic=critic_rep)

    return SignoffReport(
        cell_name=cell.name,
        pdk_name=pdk.name,
        layout_sha256=layout_sha,
        verification_level=level,
        overall_status=level,
        beyond_drc_score=bd_score,
        gates=gates,
        external_signoff=ext,
        artifact_hashes=hashes,
        visual_artifacts={"preview": visual_preview_path} if visual_preview_path else {},
        review_signoff=review,
        quality_score=q_score,
        quality_breakdown=q_breakdown,
    )


def verify_report_freshness(
    report_json_path: str | Path,
    layout_json_path: str | Path,
    gds_path: Optional[str | Path] = None,
    preview_path: Optional[str | Path] = None,
) -> Tuple[bool, List[str]]:
    """Detect stale or tampered reports when layout IR, GDSII, or preview files changed after verification."""
    errors: List[str] = []
    rep = json.loads(Path(report_json_path).read_text(encoding="utf-8"))
    cell = LayoutCell.load_json(layout_json_path)
    cur_layout_sha = cell.sha256()
    if rep.get("layout_sha256") != cur_layout_sha:
        errors.append(
            f"STALE_LAYOUT_IR: report bound to {rep.get('layout_sha256', '')[:12]}, current IR is {cur_layout_sha[:12]}"
        )
    hashes = rep.get("artifact_hashes", {})
    if gds_path is not None:
        gp = Path(gds_path)
        if not gp.is_file():
            errors.append(f"MISSING_GDS: {gp}")
        elif not hashes.get("gds_sha256"):
            errors.append(f"UNBOUND_GDS: report has no bound gds_sha256 to verify against {gp.name}")
        elif sha256_file(gp) != hashes["gds_sha256"]:
            errors.append(
                f"STALE_GDS: report bound to {hashes['gds_sha256'][:12]}, current GDS is {sha256_file(gp)[:12]}"
            )
    if preview_path is not None:
        pp = Path(preview_path)
        if not pp.is_file():
            errors.append(f"MISSING_PREVIEW: {pp}")
        elif not hashes.get("preview_sha256"):
            errors.append(f"UNBOUND_PREVIEW: report has no bound preview_sha256 to verify against {pp.name}")
        elif sha256_file(pp) != hashes["preview_sha256"]:
            errors.append(
                f"STALE_PREVIEW: report bound to {hashes['preview_sha256'][:12]}, current preview is {sha256_file(pp)[:12]}"
            )
    return (len(errors) == 0), errors
