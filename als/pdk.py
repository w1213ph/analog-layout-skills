"""PDK profile abstraction, validation, grid snapping, and PDK-trap preflight checks."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


ROUTING_LAYERS_ORDER = ("POLY", "LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")
_INTERCONNECT_METAL_LAYERS = ("LI1", "M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2")


@dataclass
class PDKProfile:
    name: str
    node_nm: float
    mfg_grid_um: float
    gds_unit_m: float
    gds_dbu_m: float
    layers: Dict[str, Dict[str, Any]]
    vias: Dict[str, Dict[str, Any]]
    devices: Dict[str, Dict[str, Any]]
    reliability: Dict[str, Any]
    license_notice: str = ""
    source_path: str = ""
    conductor_aliases: Dict[str, str] = field(default_factory=dict)

    def canonical_conductor_layer(self, layer_name: str) -> str:
        """Resolve interconnect conductor aliases (e.g. LI1 -> M1 when mapped to identical GDS metal layer).

        STRICTLY preserves distinct device-semantic layers (DIFF vs TAP vs POLY) and distinct
        SKY130 LI1 (67/20) vs M1 (68/20), while unifying shared physical metal conductors like
        SMIC18 LI1/M1 (both 61/0) across DRC, connectivity, geometry extraction, and RC estimation!
        """
        if layer_name in self.conductor_aliases:
            return self.conductor_aliases[layer_name]
        if layer_name not in _INTERCONNECT_METAL_LAYERS or layer_name not in self.layers:
            return layer_name
        spec = self.layers[layer_name]
        key = (spec.get("gds_layer"), spec.get("gds_datatype"))
        # Prefer standard M1..M6 canonical name over LI1 when both share the same physical GDS layer/datatype
        for pref in ("M1", "M2", "M3", "M4", "M5", "M6", "TM1", "TM2", "LI1"):
            if pref in self.layers:
                ps = self.layers[pref]
                if (ps.get("gds_layer"), ps.get("gds_datatype")) == key:
                    return pref
        return layer_name

    def resolve_device_pcell_spec(self, base_kind: str, model: str = "") -> Tuple[str, Dict[str, Any]]:
        """Resolve exact PDK device spec & key for `(base_kind, model)`.

        When an explicit `model` (e.g. `n33_ckt`, `n18_ckt_rf`, `p18_ckt`) is provided,
        it MUST match either `virtuoso_cell` or an explicit `model_aliases` entry in `self.devices`;
        NEVER silently downgrades an unmapped model (like 3.3V n33_ckt) to a 1.8V default PCell!
        """
        req_m = (model or "").strip().lower()
        if req_m:
            # 1. Exact virtuoso_cell or model_aliases match across ALL PDK device definitions
            for dk, dspec in self.devices.items():
                vcell = str(dspec.get("virtuoso_cell", "")).strip().lower()
                aliases = {str(a).strip().lower() for a in dspec.get("model_aliases", [])}
                if req_m == vcell or req_m in aliases:
                    return dk, dspec
            # 2. If PDK defines generic open-source/template cells without model_aliases, allow exact base_kind name match only
            if req_m == base_kind.lower() and base_kind in self.devices:
                return base_kind, self.devices[base_kind]
            # 3. Allow generic spice aliases (nfet/pfet/nmos/pmos/rpoly/cmim) ONLY if the PDK entry didn't restrict aliases
            generic_kind_aliases = {
                "nmos": {"nmos", "nfet", "nmos_std", "sky130_fd_pr__nfet_01v8"},
                "pmos": {"pmos", "pfet", "pmos_std", "sky130_fd_pr__pfet_01v8"},
                "resistor": {"res", "resistor", "rpoly", "sky130_fd_pr__res_high_po_0p35"},
                "mim_cap": {"mim", "cmim", "mim_cap", "sky130_fd_pr__cap_mim_m3_1"},
                "bjt": {"bjt", "pnp", "npn", "pnp_v", "vpnp"},
            }
            if base_kind in self.devices and not self.devices[base_kind].get("model_aliases"):
                if req_m in generic_kind_aliases.get(base_kind, set()):
                    return base_kind, self.devices[base_kind]
            raise ValueError(
                f"UNMAPPED_PCELL_MODEL: requested model '{model}' (kind='{base_kind}') has no exact PCell mapping "
                f"in PDK '{self.name}' (available cells: {sorted(str(s.get('virtuoso_cell', k)) for k, s in self.devices.items())}). "
                "Refusing silent model substitution!"
            )
        if base_kind not in self.devices:
            raise ValueError(f"UNKNOWN_DEVICE_KIND: kind '{base_kind}' not defined in PDK '{self.name}'")
        return base_kind, self.devices[base_kind]

    def snap(self, val: float) -> float:
        """Snap a coordinate in um to the manufacturing grid."""
        g = self.mfg_grid_um
        return round(round(val / g) * g, 6)

    def snap_up(self, val: float) -> float:
        """Snap up to the next manufacturing grid multiple."""
        g = self.mfg_grid_um
        return round(math.ceil((val - 1e-12) / g) * g, 6)

    def snap_down(self, val: float) -> float:
        """Snap down to the previous manufacturing grid multiple."""
        g = self.mfg_grid_um
        return round(math.floor((val + 1e-12) / g) * g, 6)

    def is_on_grid(self, val: float, tol: float = 1e-6) -> bool:
        g = self.mfg_grid_um
        rem = abs(val / g - round(val / g)) * g
        return rem <= tol

    def layer(self, name: str) -> Dict[str, Any]:
        if name not in self.layers:
            raise KeyError(f"Unknown PDK layer '{name}' in profile '{self.name}'")
        return self.layers[name]

    def via(self, name: str) -> Dict[str, Any]:
        if name not in self.vias:
            raise KeyError(f"Unknown PDK via '{name}' in profile '{self.name}'")
        return self.vias[name]

    def min_width(self, layer_name: str) -> float:
        return float(self.layer(layer_name).get("min_width_um", 0.15))

    def layer_spacing(self, layer_name: str, w1: float = 0.0, w2: float = 0.0) -> float:
        """Return required spacing, honoring wide-metal spacing rules when present."""
        spec = self.layer(layer_name)
        base_s = float(spec.get("min_spacing_um", 0.15))
        wide_th = spec.get("wide_threshold_um")
        wide_s = spec.get("wide_spacing_um")
        if wide_th is not None and wide_s is not None:
            if max(w1, w2) >= float(wide_th) - 1e-9:
                return max(base_s, float(wide_s))
        return base_s

    def via_between(self, lower: str, upper: str) -> Optional[str]:
        """Find the via name connecting two adjacent layers."""
        for vname, vspec in self.vias.items():
            if (vspec["bottom_layer"] == lower and vspec["top_layer"] == upper) or (
                vspec["bottom_layer"] == upper and vspec["top_layer"] == lower
            ):
                return vname
        return None

    def via_chain(self, src_layer: str, dst_layer: str) -> List[str]:
        """Find shortest sequence of vias from src_layer to dst_layer."""
        if src_layer == dst_layer:
            return []
        adj: Dict[str, List[Tuple[str, str]]] = {}
        for vname, vspec in self.vias.items():
            b, t = vspec["bottom_layer"], vspec["top_layer"]
            adj.setdefault(b, []).append((t, vname))
            adj.setdefault(t, []).append((b, vname))
        queue: List[Tuple[str, List[str]]] = [(src_layer, [])]
        visited = {src_layer}
        while queue:
            cur, path = queue.pop(0)
            for nxt, vname in adj.get(cur, []):
                if nxt == dst_layer:
                    return path + [vname]
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append((nxt, path + [vname]))
        raise ValueError(f"No via stack connects {src_layer} -> {dst_layer} in PDK '{self.name}'")

    def via_footprint(self, via_name: str, rows: int, cols: int) -> Tuple[float, float, float, float]:
        """Return (bot_w, bot_h, top_w, top_h) required for a rows x cols via array."""
        v = self.via(via_name)
        cs = float(v["cut_size_um"])
        sp = float(v["cut_spacing_um"])
        eb = float(v["enc_bottom_um"])
        et = float(v["enc_top_um"])
        arr_w = cols * cs + max(0, cols - 1) * sp
        arr_h = rows * cs + max(0, rows - 1) * sp
        bot_min = self.min_width(v["bottom_layer"])
        top_min = self.min_width(v["top_layer"])
        bw = self.snap_up(max(arr_w + 2.0 * eb, bot_min))
        bh = self.snap_up(max(arr_h + 2.0 * eb, bot_min))
        tw = self.snap_up(max(arr_w + 2.0 * et, top_min))
        th = self.snap_up(max(arr_h + 2.0 * et, top_min))
        return bw, bh, tw, th

    def via_pitch(self, via_name: str, rows: int = 1, cols: int = 1) -> float:
        """Safe center-to-center pitch between adjacent via stacks on the same track."""
        v = self.via(via_name)
        bw, bh, tw, th = self.via_footprint(via_name, rows, cols)
        sb = self.layer_spacing(v["bottom_layer"], bw, bw)
        st = self.layer_spacing(v["top_layer"], tw, tw)
        return self.snap_up(max(bw + sb, bh + sb, tw + st, th + st))

    def em_min_width(self, layer_name: str, i_rms_mA: float, margin: float = 1.25) -> float:
        """Minimum wire width satisfying both DRC min_width and electromigration (with safety margin)."""
        spec = self.layer(layer_name)
        j_max = float(spec.get("j_max_mA_um", 1.0))
        w_min = self.min_width(layer_name)
        if i_rms_mA <= 0.0:
            return w_min
        w_em = (i_rms_mA * margin) / max(j_max, 1e-6)
        return self.snap_up(max(w_min, w_em))

    def via_cuts_for_current(self, via_name: str, i_rms_mA: float, min_cuts: int = 2, margin: float = 1.25) -> int:
        v = self.via(via_name)
        i_cut = float(v.get("i_max_mA_per_cut", 0.25))
        need = int(math.ceil((i_rms_mA * margin) / max(i_cut, 1e-6))) if i_rms_mA > 0 else 0
        return max(min_cuts, need)

    def interlayer_overlap_cap_fF_um2(self, lyr_a: str, lyr_b: str) -> float:
        """Conservative parallel-plate overlap capacitance estimate between two distinct metal layers."""
        if lyr_a == lyr_b:
            return 0.0
        order = [l for l in ROUTING_LAYERS_ORDER if l in self.layers]
        if lyr_a not in order or lyr_b not in order:
            return 0.015
        dist = abs(order.index(lyr_a) - order.index(lyr_b))
        # Adjacent routing layers have strongest parallel-plate overlap (~0.036 fF/um^2 in 130/180nm); decays with 1/dist.
        return round(0.036 / max(dist, 1), 5)

    def check_device_preflight(self, devices: List[Dict[str, Any]]) -> List[str]:
        """Catch PDK Pcell traps (like resistor segL > max_seg_l or MOS fw < min_fw) BEFORE drawing."""
        errors: List[str] = []
        for d in devices:
            kind = d.get("kind", "")
            name = d.get("name", "unnamed")
            params = d.get("params", {})
            if kind in ("nmos", "pmos"):
                spec = self.devices[kind]
                fw = float(params.get("fw_um", 0.0))
                l_um = float(params.get("l_um", 0.0))
                if fw < float(spec["min_fw_um"]) - 1e-9:
                    errors.append(f"{name}: {kind} fw={fw}um < min_fw={spec['min_fw_um']}um")
                if l_um < float(spec["min_l_um"]) - 1e-9:
                    errors.append(f"{name}: {kind} L={l_um}um < min_l={spec['min_l_um']}um")
            elif kind == "resistor":
                spec = self.devices["resistor"]
                w = float(params.get("w_um", 0.0))
                seg_l = float(params.get("seg_l_um", 0.0))
                if w < float(spec["min_w_um"]) - 1e-9:
                    errors.append(f"{name}: resistor w={w}um < min_w={spec['min_w_um']}um")
                if seg_l > float(spec["max_seg_l_um"]) + 1e-9:
                    errors.append(
                        f"{name}: PDK TRAP resistor seg_l={seg_l}um > max_seg_l={spec['max_seg_l_um']}um "
                        "(split into multiple series segments!)"
                    )
        return errors


def load_pdk(path: str | Path) -> PDKProfile:
    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"PDK profile not found: {p}")
    data = json.loads(p.read_text(encoding="utf-8"))
    required = ("name", "node_nm", "mfg_grid_um", "layers", "vias", "devices", "reliability")
    missing = [k for k in required if k not in data]
    if missing:
        raise ValueError(f"PDK profile '{p}' missing required keys: {missing}")
    if float(data["mfg_grid_um"]) <= 0:
        raise ValueError("mfg_grid_um must be > 0")
    for req_dev in ("nmos", "pmos", "resistor", "mim_cap"):
        if req_dev not in data["devices"]:
            raise ValueError(f"PDK profile '{p}' missing devices.{req_dev}")
    for vname, vspec in data["vias"].items():
        if vspec["bottom_layer"] not in data["layers"] or vspec["top_layer"] not in data["layers"]:
            raise ValueError(f"Via '{vname}' references undefined layer in '{p}'")
    return PDKProfile(
        name=str(data["name"]),
        node_nm=float(data["node_nm"]),
        mfg_grid_um=float(data["mfg_grid_um"]),
        gds_unit_m=float(data.get("gds_unit_m", 1e-6)),
        gds_dbu_m=float(data.get("gds_dbu_m", 1e-9)),
        layers=data["layers"],
        vias=data["vias"],
        devices=data["devices"],
        reliability=data["reliability"],
        license_notice=str(data.get("license_notice", "")),
        source_path=str(p),
        conductor_aliases={str(k): str(v) for k, v in data.get("conductor_aliases", {}).items()},
    )
