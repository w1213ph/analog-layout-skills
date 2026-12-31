"""M3.5 Pillar 5 — Human + Agent Collaborative OA Layout Protection & Incremental ECO.

Protects manual layout edits made in native Cadence Virtuoso OA or IR from accidental
overwriting or silent modification by the automated Agent:
  - Lock primitives: `locked_devices`, `locked_coordinates`, `locked_routes`,
    `locked_vias`, `locked_regions`, and layer-scoped `keepouts`.
  - Full OA readback SKILL emitter (`emit_oa_full_readback_skill`) capturing BOTH PCell
    instances AND custom human-drawn metal shapes, vias, and pins directly from Virtuoso OA.
  - Safe non-destructive ECO workflow (`apply_protected_eco`):
      1. Refuses by default to overwrite existing cells/paths (requires new revision path +
         writes immutable rollback snapshot before applying any change!).
      2. Preserves ALL locked devices, coordinates, routes, vias, and locked regions bit-exact.
      3. Detects & blocks unauthorized edits (`LOCKED_DEVICE_MODIFIED`,
         `LOCKED_COORDINATE_DRIFT`, `LOCKED_ROUTE_MODIFIED`, `LOCKED_VIA_MODIFIED`,
         `LOCKED_REGION_INTRUSION`, `KEEPOUT_VIOLATION`).
      4. Supports targeted local ECO (replacing/re-routing ONLY unlocked nets or regions)
         followed by physical connectivity/DRC-proxy audit (`audit_physical_layout`) and
         structured pre/post geometric + electrical diff!
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Set, Tuple

from .ir import BBox, DeviceInstance, LayoutCell, Pin, Rect, ViaArray, compute_layout_geometry_fingerprint
from .pdk import PDKProfile
from .verifier import verify_layout
from .virtuoso_emitter import check_skill_paren_balance


@dataclass
class KeepoutZone:
    name: str
    bbox: List[float]  # [x0, y0, x1, y1]
    layers: List[str] = field(default_factory=lambda: ["ALL"])  # ["ALL"] or specific e.g. ["M2", "M3", "DEVICE"]
    reason: str = ""

    @property
    def box(self) -> BBox:
        return BBox(*self.bbox)


@dataclass
class LayoutLockManifest:
    """Explicit protection contract preserving manual engineer edits during Agent ECO runs."""

    cell_name: str
    base_ir_sha256: str = ""
    base_geometry_fingerprint: str = ""
    locked_devices: List[str] = field(default_factory=list)
    locked_coordinates: Dict[str, List[float]] = field(default_factory=dict)  # dev_name -> [x0, y0] (or [cx, cy])
    locked_routes: List[Dict[str, Any]] = field(default_factory=list)  # [{layer, x0, y0, x1, y1, net}]
    locked_vias: List[Dict[str, Any]] = field(default_factory=list)    # [{via_type, cx, cy, rows, cols, net}]
    locked_regions: List[Dict[str, Any]] = field(default_factory=list) # [{name, bbox: [x0,y0,x1,y1]}]
    keepouts: List[KeepoutZone] = field(default_factory=list)
    coord_tol_um: float = 0.005

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def save_json(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), indent=2) + "\n", encoding="utf-8")
        return p

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "LayoutLockManifest":
        return cls(
            cell_name=str(data["cell_name"]),
            base_ir_sha256=str(data.get("base_ir_sha256", "")),
            base_geometry_fingerprint=str(data.get("base_geometry_fingerprint", "")),
            locked_devices=list(data.get("locked_devices", [])),
            locked_coordinates={str(k): list(v) for k, v in (data.get("locked_coordinates") or {}).items()},
            locked_routes=[dict(r) for r in (data.get("locked_routes") or [])],
            locked_vias=[dict(v) for v in (data.get("locked_vias") or [])],
            locked_regions=[dict(rg) for rg in (data.get("locked_regions") or [])],
            keepouts=[KeepoutZone(**k) if isinstance(k, Mapping) else k for k in (data.get("keepouts") or [])],
            coord_tol_um=float(data.get("coord_tol_um", 0.005)),
        )

    @classmethod
    def load_json(cls, path: str | Path) -> "LayoutLockManifest":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def emit_oa_full_readback_skill(
    lib_name: str,
    cell_name: str,
    view_name: str,
    out_skill_path: str | Path,
    out_json_path: str,
) -> Path:
    """Emit a read-only Virtuoso SKILL script that exports instances, custom shapes, vias, and labels to JSON."""
    code = f''';; Read-Only Full OA Layout Readback (PCells + Human Metal Shapes + Vias + Pins)
let((cv fp firstI firstS firstV firstP)
  cv = dbOpenCellViewByType("{lib_name}" "{cell_name}" "{view_name}" "maskLayout" "r")
  unless(cv error("[ALS] Cannot open {lib_name}/{cell_name}/{view_name} for readback"))
  fp = outfile("{out_json_path}")
  fprintf(fp "{{\\n  \\"lib\\": \\"%s\\", \\"cell\\": \\"%s\\", \\"view\\": \\"%s\\",\\n" "{lib_name}" "{cell_name}" "{view_name}")

  ;; 1. Instances (PCells & subcells)
  fprintf(fp "  \\"instances\\": [\\n")
  firstI = t
  foreach(inst cv~>instances
    unless(firstI fprintf(fp ",\\n"))
    firstI = nil
    let((bb xy)
      bb = inst~>bBox
      xy = inst~>xy
      fprintf(fp "    {{\\"name\\": \\"%s\\", \\"lib\\": \\"%s\\", \\"cell\\": \\"%s\\", \\"orient\\": \\"%s\\", \\"xy\\": [%.4f, %.4f], \\"bbox\\": [%.4f, %.4f, %.4f, %.4f]}}"
        inst~>name inst~>libName inst~>cellName inst~>orient
        float(car(xy)) float(cadr(xy))
        float(caar(bb)) float(cadar(bb)) float(caadr(bb)) float(cadadr(bb)))
    )
  )
  fprintf(fp "\\n  ],\\n")

  ;; 2. Top-level Shapes (Rectangles / Paths -> bounding boxes with layer/purpose/net)
  fprintf(fp "  \\"shapes\\": [\\n")
  firstS = t
  foreach(sh cv~>shapes
    when(member(sh~>objType list("rect" "path" "pathSeg" "polygon"))
      let((bb nname)
        bb = sh~>bBox
        nname = if(sh~>net sh~>net~>name "")
        unless(firstS fprintf(fp ",\\n"))
        firstS = nil
        fprintf(fp "    {{\\"layer\\": \\"%s\\", \\"purpose\\": \\"%s\\", \\"objType\\": \\"%s\\", \\"net\\": \\"%s\\", \\"bbox\\": [%.4f, %.4f, %.4f, %.4f]}}"
          sh~>layerName sh~>purpose sh~>objType nname
          float(caar(bb)) float(cadar(bb)) float(caadr(bb)) float(cadadr(bb)))
      )
    )
  )
  fprintf(fp "\\n  ],\\n")

  ;; 3. Top-level Vias
  fprintf(fp "  \\"vias\\": [\\n")
  firstV = t
  foreach(v cv~>vias
    let((xy nname vname rws cls)
      xy = v~>origin
      nname = if(v~>net v~>net~>name "")
      vname = if(v~>viaHeader v~>viaHeader~>viaDefName "")
      rws = if(v~>viaHeader && v~>viaHeader~>overrideParams cadr(assoc("cutRows" v~>viaHeader~>overrideParams)) 1)
      cls = if(v~>viaHeader && v~>viaHeader~>overrideParams cadr(assoc("cutColumns" v~>viaHeader~>overrideParams)) 1)
      unless(rws rws = 1)
      unless(cls cls = 1)
      unless(firstV fprintf(fp ",\\n"))
      firstV = nil
      fprintf(fp "    {{\\"via_type\\": \\"%s\\", \\"net\\": \\"%s\\", \\"cx\\": %.4f, \\"cy\\": %.4f, \\"rows\\": %d, \\"cols\\": %d}}"
        vname nname float(car(xy)) float(cadr(xy)) rws cls)
    )
  )
  fprintf(fp "\\n  ],\\n")

  ;; 4. Top-level Labels / Pins
  fprintf(fp "  \\"labels\\": [\\n")
  firstP = t
  foreach(sh cv~>shapes
    when(sh~>objType == "label"
      let((xy)
        xy = sh~>xy
        unless(firstP fprintf(fp ",\\n"))
        firstP = nil
        fprintf(fp "    {{\\"text\\": \\"%s\\", \\"layer\\": \\"%s\\", \\"x\\": %.4f, \\"y\\": %.4f}}"
          sh~>theLabel sh~>layerName float(car(xy)) float(cadr(xy)))
      )
    )
  )
  fprintf(fp "\\n  ]\\n}}\\n")
  close(fp)
  dbClose(cv)
  printf("[ALS] Full OA readback written to %s\\n" "{out_json_path}")
  exit()
)
'''
    check_skill_paren_balance(code)
    p = Path(out_skill_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(code, encoding="utf-8")
    return p


def build_lock_manifest_from_oa_readback(
    oa_readback: Mapping[str, Any],
    *,
    lock_devices: Optional[Sequence[str]] = None,
    lock_nets: Optional[Sequence[str]] = None,
    lock_regions: Optional[Sequence[Mapping[str, Any]]] = None,
    keepouts: Optional[Sequence[Mapping[str, Any]]] = None,
) -> LayoutLockManifest:
    """Create a `LayoutLockManifest` directly from an existing native Virtuoso OA readback snapshot."""
    cell_name = str(oa_readback.get("cell") or "UNKNOWN")
    lock_dev_set = set(lock_devices or [])
    lock_net_set = set(lock_nets or [])
    reg_list = [dict(r) for r in (lock_regions or [])]
    reg_boxes = [BBox(*r["bbox"]) for r in reg_list if isinstance(r.get("bbox"), Sequence) and len(r["bbox"]) == 4]

    locked_devs: List[str] = []
    locked_coords: Dict[str, List[float]] = {}
    for inst in oa_readback.get("instances") or []:
        if not isinstance(inst, Mapping):
            continue
        nm = str(inst.get("name") or "")
        bb = inst.get("bbox")
        if not nm or not isinstance(bb, Sequence) or len(bb) != 4:
            continue
        ibb = BBox(*[float(v) for v in bb])
        in_reg = any(ibb.intersects(rb) for rb in reg_boxes)
        if nm in lock_dev_set or in_reg:
            locked_devs.append(nm)
            xy = inst.get("xy")
            if isinstance(xy, Sequence) and len(xy) == 2:
                locked_coords[nm] = [round(float(xy[0]), 4), round(float(xy[1]), 4)]
            else:
                locked_coords[nm] = [round(ibb.x0, 4), round(ibb.y0, 4)]

    locked_routes: List[Dict[str, Any]] = []
    for sh in oa_readback.get("shapes") or []:
        if not isinstance(sh, Mapping):
            continue
        bb = sh.get("bbox")
        if not isinstance(bb, Sequence) or len(bb) != 4:
            continue
        sbb = BBox(*[float(v) for v in bb])
        net = str(sh.get("net") or "")
        lyr = str(sh.get("layer") or "")
        if (net and net in lock_net_set) or any(sbb.intersects(rb) for rb in reg_boxes):
            locked_routes.append({
                "layer": lyr, "x0": round(sbb.x0, 4), "y0": round(sbb.y0, 4),
                "x1": round(sbb.x1, 4), "y1": round(sbb.y1, 4), "net": net,
            })

    locked_vias: List[Dict[str, Any]] = []
    for v in oa_readback.get("vias") or []:
        if not isinstance(v, Mapping):
            continue
        cx, cy = float(v.get("cx", 0.0)), float(v.get("cy", 0.0))
        net = str(v.get("net") or "")
        in_reg = any(rb.x0 <= cx <= rb.x1 and rb.y0 <= cy <= rb.y1 for rb in reg_boxes)
        if (net and net in lock_net_set) or in_reg:
            locked_vias.append({
                "via_type": str(v.get("via_type") or ""),
                "cx": round(cx, 4), "cy": round(cy, 4),
                "rows": int(v.get("rows", 1)), "cols": int(v.get("cols", 1)),
                "net": net,
            })

    ko_list = [KeepoutZone(**k) if isinstance(k, Mapping) else k for k in (keepouts or [])]
    return LayoutLockManifest(
        cell_name=cell_name,
        locked_devices=sorted(set(locked_devs)),
        locked_coordinates=locked_coords,
        locked_routes=locked_routes,
        locked_vias=locked_vias,
        locked_regions=reg_list,
        keepouts=ko_list,
    )


def _rect_matches(r: Rect, spec: Mapping[str, Any], tol: float) -> bool:
    if r.layer != str(spec.get("layer", "")):
        return False
    if spec.get("net") and r.net != str(spec["net"]):
        return False
    return (
        abs(r.x0 - float(spec["x0"])) <= tol
        and abs(r.y0 - float(spec["y0"])) <= tol
        and abs(r.x1 - float(spec["x1"])) <= tol
        and abs(r.y1 - float(spec["y1"])) <= tol
    )


def _via_matches(v: ViaArray, spec: Mapping[str, Any], tol: float) -> bool:
    if v.via_type != str(spec.get("via_type", "")):
        return False
    if spec.get("net") and v.net != str(spec["net"]):
        return False
    return (
        abs(v.cx - float(spec["cx"])) <= tol
        and abs(v.cy - float(spec["cy"])) <= tol
        and v.rows == int(spec.get("rows", v.rows))
        and v.cols == int(spec.get("cols", v.cols))
    )


def verify_lock_preservation(
    base_cell: LayoutCell,
    eco_cell: LayoutCell,
    locks: LayoutLockManifest,
) -> Dict[str, Any]:
    """Independently verify that EVERY human lock & keepout in `locks` was preserved in `eco_cell`."""
    tol = float(locks.coord_tol_um)
    viols: List[Dict[str, Any]] = []
    base_devs = {d.name: d for d in base_cell.devices}
    eco_devs = {d.name: d for d in eco_cell.devices}

    # 1. Locked devices (exact bbox, orientation, kind, params, nets)
    for dname in locks.locked_devices:
        bd = base_devs.get(dname)
        ed = eco_devs.get(dname)
        if ed is None:
            viols.append({"code": "LOCKED_DEVICE_DELETED", "severity": "CRITICAL", "message": f"Locked device '{dname}' was deleted!"})
            continue
        if bd is not None:
            if (
                abs(ed.x0 - bd.x0) > tol or abs(ed.y0 - bd.y0) > tol
                or abs(ed.x1 - bd.x1) > tol or abs(ed.y1 - bd.y1) > tol
                or ed.orientation != bd.orientation or ed.kind != bd.kind
            ):
                viols.append({
                    "code": "LOCKED_DEVICE_MODIFIED",
                    "severity": "CRITICAL",
                    "message": f"Locked device '{dname}' moved/altered: base={bd.bbox.to_list()}({bd.orientation}) -> eco={ed.bbox.to_list()}({ed.orientation})",
                })

    # 2. Locked exact anchor coordinates
    for dname, xy in locks.locked_coordinates.items():
        ed = eco_devs.get(dname)
        if ed is None:
            viols.append({"code": "LOCKED_COORDINATE_DEVICE_MISSING", "severity": "CRITICAL", "message": f"Locked-coordinate device '{dname}' missing!"})
            continue
        orig = ed.params.get("pcell_origin_xy")
        ex, ey = (float(orig[0]), float(orig[1])) if (isinstance(orig, Sequence) and len(orig) == 2) else (ed.x0, ed.y0)
        if abs(ex - float(xy[0])) > tol or abs(ey - float(xy[1])) > tol:
            # Also check bbox origin (x0, y0)
            if abs(ed.x0 - float(xy[0])) > tol or abs(ed.y0 - float(xy[1])) > tol:
                viols.append({
                    "code": "LOCKED_COORDINATE_DRIFT",
                    "severity": "CRITICAL",
                    "message": f"Device '{dname}' drifted from locked coordinate {xy} to ({ex:.4f}, {ey:.4f}) / ({ed.x0:.4f}, {ed.y0:.4f})",
                })

    # 3. Locked routes
    for lr in locks.locked_routes:
        if not any(_rect_matches(r, lr, tol) for r in eco_cell.rects):
            viols.append({
                "code": "LOCKED_ROUTE_MODIFIED",
                "severity": "CRITICAL",
                "message": f"Locked route {lr} missing or altered in ECO layout!",
            })

    # 4. Locked vias
    for lv in locks.locked_vias:
        if not any(_via_matches(v, lv, tol) for v in eco_cell.vias):
            viols.append({
                "code": "LOCKED_VIA_MODIFIED",
                "severity": "CRITICAL",
                "message": f"Locked via {lv} missing or altered in ECO layout!",
            })

    # 5. Locked regions (no deletions, modifications, OR unauthorized new intrusions inside locked bboxes!)
    for rg in locks.locked_regions:
        rname = str(rg.get("name") or "locked_region")
        rbb = BBox(*[float(v) for v in rg["bbox"]])
        base_r = sorted(
            (r.layer, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4), r.net)
            for r in base_cell.rects if r.bbox.intersects(rbb)
        )
        eco_r = sorted(
            (r.layer, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4), r.net)
            for r in eco_cell.rects if r.bbox.intersects(rbb)
        )
        if base_r != eco_r:
            viols.append({
                "code": "LOCKED_REGION_INTRUSION",
                "severity": "CRITICAL",
                "message": f"Locked region '{rname}' ({rbb.to_list()}) shapes changed: base_count={len(base_r)} vs eco_count={len(eco_r)}",
            })
        base_d_reg = sorted(
            (d.name, round(d.x0, 4), round(d.y0, 4), round(d.x1, 4), round(d.y1, 4), d.orientation)
            for d in base_cell.devices if d.bbox.intersects(rbb)
        )
        eco_d_reg = sorted(
            (d.name, round(d.x0, 4), round(d.y0, 4), round(d.x1, 4), round(d.y1, 4), d.orientation)
            for d in eco_cell.devices if d.bbox.intersects(rbb)
        )
        if base_d_reg != eco_d_reg:
            viols.append({
                "code": "LOCKED_REGION_DEVICE_CHANGED",
                "severity": "CRITICAL",
                "message": f"Locked region '{rname}' devices altered!",
            })

    # 6. Keepout zones (no NEW shapes/devices/vias intruding into keepout on restricted layers!)
    base_rect_sigs = {(r.layer, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4), r.net) for r in base_cell.rects}
    base_dev_sigs = {(d.name, round(d.x0, 4), round(d.y0, 4), round(d.x1, 4), round(d.y1, 4)) for d in base_cell.devices}
    for ko in locks.keepouts:
        kbb = ko.box
        klyrs = {l.upper() for l in ko.layers}
        all_l = ("ALL" in klyrs)
        for r in eco_cell.rects:
            sig = (r.layer, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4), r.net)
            if sig in base_rect_sigs:
                continue
            if (all_l or r.layer.upper() in klyrs) and r.bbox.intersects(kbb):
                viols.append({
                    "code": "KEEPOUT_VIOLATION",
                    "severity": "CRITICAL",
                    "message": f"New ECO rect ({r.layer}, net='{r.net}', {r.bbox.to_list()}) intrudes keepout '{ko.name}' ({ko.bbox})",
                })
        if all_l or "DEVICE" in klyrs:
            for d in eco_cell.devices:
                dsig = (d.name, round(d.x0, 4), round(d.y0, 4), round(d.x1, 4), round(d.y1, 4))
                if dsig in base_dev_sigs:
                    continue
                if d.bbox.intersects(kbb):
                    viols.append({
                        "code": "KEEPOUT_DEVICE_VIOLATION",
                        "severity": "CRITICAL",
                        "message": f"New/moved ECO device '{d.name}' ({d.bbox.to_list()}) intrudes keepout '{ko.name}' ({ko.bbox})",
                    })

    return {
        "status": "PASS" if not viols else "FAIL",
        "violation_count": len(viols),
        "violations": viols,
    }


def apply_protected_eco(
    base_cell: LayoutCell,
    pdk: PDKProfile,
    locks: LayoutLockManifest,
    *,
    unlocked_net_replacements: Optional[Mapping[str, Mapping[str, Any]]] = None,
    candidate_cell: Optional[LayoutCell] = None,
    out_dir: Optional[str | Path] = None,
    eco_revision_name: Optional[str] = None,
    allow_overwrite_existing: bool = False,
) -> Dict[str, Any]:
    """Execute a non-destructive incremental ECO preserving all locked human edits, with rollback & diff.

    Refuses by default to overwrite existing target files (`allow_overwrite_existing=False`)!
    Writes:
      - `rollback_snapshot/<base_cell>.layout.json` (immutable pre-ECO backup)
      - `<eco_revision_name>.layout.json` (only if lock preservation AND physical audit PASS!)
      - `eco_change_report.json` (pre/post geometric, fingerprint, and physical-audit diff)
    """
    base_fp = compute_layout_geometry_fingerprint(base_cell)
    base_sha = base_cell.sha256()
    eco_cell = copy.deepcopy(base_cell)

    if candidate_cell is not None:
        eco_cell = copy.deepcopy(candidate_cell)
    elif unlocked_net_replacements:
        # Local incremental re-route of explicitly unlocked nets ONLY (refuses to touch locked routes/vias!)
        locked_route_nets = {str(lr.get("net") or "") for lr in locks.locked_routes if lr.get("net")}
        for net, repl in unlocked_net_replacements.items():
            if net in locked_route_nets:
                # Only remove unlocked route rects on this net; locked rects are preserved!
                pass
            keep_rects: List[Rect] = []
            for r in eco_cell.rects:
                if r.net == net and r.role == "route":
                    if any(_rect_matches(r, lr, locks.coord_tol_um) for lr in locks.locked_routes):
                        keep_rects.append(r)
                    continue
                keep_rects.append(r)
            eco_cell.rects = keep_rects
            keep_vias: List[ViaArray] = []
            for v in eco_cell.vias:
                if v.net == net and v.role not in ("device", "guard"):
                    if any(_via_matches(v, lv, locks.coord_tol_um) for lv in locks.locked_vias):
                        keep_vias.append(v)
                    continue
                keep_vias.append(v)
            eco_cell.vias = keep_vias

            for nr in repl.get("rects") or []:
                eco_cell.rects.append(nr if isinstance(nr, Rect) else Rect(**nr))
            for nv in repl.get("vias") or []:
                eco_cell.vias.append(nv if isinstance(nv, ViaArray) else ViaArray(**nv))

    # 1. Verify ALL locks & keepouts
    lock_check = verify_lock_preservation(base_cell, eco_cell, locks)
    # 2. Independent label-blind physical DRC + electrical connectivity audit pre vs post ECO
    rep_base = verify_layout(base_cell, pdk)
    rep_eco = verify_layout(eco_cell, pdk)
    g1_base, g2_base = rep_base.gates["gate1_drc"], rep_base.gates["gate2_lvs_lite"]
    g1_eco, g2_eco = rep_eco.gates["gate1_drc"], rep_eco.gates["gate2_lvs_lite"]
    eco_phys_viols = list(g1_eco.violations) + list(g2_eco.violations)
    base_phys_ok = (g1_base.status == "PASS" and g2_base.status == "PASS")
    eco_phys_ok = (g1_eco.status == "PASS" and g2_eco.status == "PASS")
    eco_fp = compute_layout_geometry_fingerprint(eco_cell)
    eco_sha = eco_cell.sha256()

    # Compute structured geometric diff
    base_rs = {(r.layer, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4), r.net, r.role) for r in base_cell.rects}
    eco_rs = {(r.layer, round(r.x0, 4), round(r.y0, 4), round(r.x1, 4), round(r.y1, 4), r.net, r.role) for r in eco_cell.rects}
    base_vs = {(v.via_type, round(v.cx, 4), round(v.cy, 4), v.rows, v.cols, v.net) for v in base_cell.vias}
    eco_vs = {(v.via_type, round(v.cx, 4), round(v.cy, 4), v.rows, v.cols, v.net) for v in eco_cell.vias}

    eco_ok = (lock_check["status"] == "PASS") and eco_phys_ok
    saved_paths: Dict[str, str] = {}
    overwrite_blocked = False

    if out_dir is not None:
        od = Path(out_dir)
        od.mkdir(parents=True, exist_ok=True)
        rev_name = eco_revision_name or f"{base_cell.name}_eco"
        target_p = od / f"{rev_name}.layout.json"
        if target_p.exists() and not allow_overwrite_existing:
            overwrite_blocked = True
            eco_ok = False
        else:
            snap_dir = od / "rollback_snapshot"
            snap_dir.mkdir(parents=True, exist_ok=True)
            snap_p = base_cell.save_json(snap_dir / f"{base_cell.name}_pre_eco.layout.json")
            saved_paths["rollback_snapshot"] = str(snap_p.resolve())
            if eco_ok:
                eco_p = eco_cell.save_json(target_p)
                saved_paths["eco_layout_json"] = str(eco_p.resolve())

    report = {
        "status": "OVERWRITE_BLOCKED" if overwrite_blocked else ("PASS" if eco_ok else "REJECTED_ROLLED_BACK"),
        "applied": eco_ok and not overwrite_blocked,
        "overwrite_blocked": overwrite_blocked,
        "base_ir_sha256": base_sha,
        "base_geometry_fingerprint": base_fp,
        "eco_ir_sha256": eco_sha,
        "eco_geometry_fingerprint": eco_fp,
        "lock_preservation": lock_check,
        "physical_audit_before": "PASS" if base_phys_ok else "FAIL",
        "physical_audit_after": "PASS" if eco_phys_ok else "FAIL",
        "physical_audit_after_violations": [
            {"code": v.code, "severity": v.severity, "message": v.message}
            for v in eco_phys_viols
        ],
        "geometry_diff": {
            "rects_removed": len(base_rs - eco_rs),
            "rects_added": len(eco_rs - base_rs),
            "vias_removed": len(base_vs - eco_vs),
            "vias_added": len(eco_vs - base_vs),
            "device_count_before": len(base_cell.devices),
            "device_count_after": len(eco_cell.devices),
        },
        "saved_paths": saved_paths,
        "eco_cell": eco_cell if eco_ok else base_cell,
    }
    if out_dir is not None and not overwrite_blocked:
        rep_out = {k: v for k, v in report.items() if k != "eco_cell"}
        rp = Path(out_dir) / "eco_change_report.json"
        rp.write_text(json.dumps(rep_out, indent=2) + "\n", encoding="utf-8")
        report["saved_paths"]["eco_change_report"] = str(rp.resolve())
    return report
