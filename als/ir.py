"""Unified, JSON-serializable analog layout Intermediate Representation (IR)."""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


@dataclass
class ConstraintTierRecord:
    """Structured L0-L3 constraint classification separating source, applicability, and severity.

    Tiers:
      - L0_HARD          : Foundry DRC, LVS, ports/devices/dummies, voltage domain, EM/IR, frozen user plan/intent
      - L1_PERFORMANCE   : Circuit-specific parasitic budgets, differential matching, noise/isolation
      - L2_SOFT_TRADEOFF : Tunable layout tradeoffs (2D vs 1D without frozen plan, S/D sharing, AR, SN/SP merge, void)
      - L3_HEURISTIC     : Candidate-generation hints (never auto-promoted into immutable hard locks)
    Sources:
      - pdk_rule | electrical_equivalence | user_frozen_spec | user_intent | circuit_analysis | design_strategy | agent_heuristic
    """

    name: str
    tier: str
    source: str
    applicability: str = "APPLICABLE"  # APPLICABLE | NOT_APPLICABLE | CONDITIONAL
    severity: str = "REQUIRED"         # HARD | REQUIRED | SOFT | ADVISORY
    detail: str = ""


def compute_layout_geometry_fingerprint(cell: "LayoutCell") -> str:
    """Compute a canonical SHA-256 physical geometry fingerprint independent of candidate/cell name."""
    devs = sorted(
        (
            d.kind,
            d.member,
            bool(d.is_dummy),
            d.orientation,
            round(d.x0, 3),
            round(d.y0, 3),
            round(d.x1, 3),
            round(d.y1, 3),
            tuple(sorted((k, str(v)) for k, v in d.nets.items())),
        )
        for d in cell.devices
    )
    rects = sorted(
        (
            r.layer,
            r.net,
            round(r.x0, 3),
            round(r.y0, 3),
            round(r.x1, 3),
            round(r.y1, 3),
        )
        for r in cell.rects
    )
    vias = sorted(
        (
            v.via_type,
            v.net,
            int(v.rows),
            int(v.cols),
            round(v.cx, 3),
            round(v.cy, 3),
        )
        for v in cell.vias
    )
    pins = sorted(
        (
            p.name,
            p.layer,
            p.direction,
            round(p.x0, 3),
            round(p.y0, 3),
            round(p.x1, 3),
            round(p.y1, 3),
        )
        for p in cell.pins
    )
    payload = json.dumps({"d": devs, "r": rects, "v": vias, "p": pins}, separators=(",", ":"))
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


@dataclass
class BBox:
    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def width(self) -> float:
        return max(0.0, self.x1 - self.x0)

    @property
    def height(self) -> float:
        return max(0.0, self.y1 - self.y0)

    @property
    def area(self) -> float:
        return self.width * self.height

    @property
    def cx(self) -> float:
        return 0.5 * (self.x0 + self.x1)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y0 + self.y1)

    def expand(self, margin: float) -> "BBox":
        return BBox(self.x0 - margin, self.y0 - margin, self.x1 + margin, self.y1 + margin)

    def intersects(self, other: "BBox", tol: float = 1e-9) -> bool:
        return not (
            self.x1 <= other.x0 + tol
            or other.x1 <= self.x0 + tol
            or self.y1 <= other.y0 + tol
            or other.y1 <= self.y0 + tol
        )

    def touches_or_intersects(self, other: "BBox", tol: float = 1e-6) -> bool:
        return not (
            self.x1 < other.x0 - tol
            or other.x1 < self.x0 - tol
            or self.y1 < other.y0 - tol
            or other.y1 < self.y0 - tol
        )

    def gap_to(self, other: "BBox") -> float:
        dx = max(0.0, other.x0 - self.x1, self.x0 - other.x1)
        dy = max(0.0, other.y0 - self.y1, self.y0 - other.y1)
        if dx > 0.0 and dy > 0.0:
            return (dx * dx + dy * dy) ** 0.5
        return max(dx, dy)

    def overlap_area(self, other: "BBox") -> float:
        ox = max(0.0, min(self.x1, other.x1) - max(self.x0, other.x0))
        oy = max(0.0, min(self.y1, other.y1) - max(self.y0, other.y0))
        return ox * oy

    def to_list(self) -> List[float]:
        return [round(self.x0, 6), round(self.y0, 6), round(self.x1, 6), round(self.y1, 6)]


@dataclass
class Rect:
    layer: str
    x0: float
    y0: float
    x1: float
    y1: float
    net: str = ""
    role: str = "route"  # route | device | shield | power | guard | mim | pin | boundary | macro

    def __post_init__(self) -> None:
        if self.x0 > self.x1:
            self.x0, self.x1 = self.x1, self.x0
        if self.y0 > self.y1:
            self.y0, self.y1 = self.y1, self.y0

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)

    @property
    def width(self) -> float:
        return self.x1 - self.x0

    @property
    def height(self) -> float:
        return self.y1 - self.y0

    @property
    def min_dim(self) -> float:
        return min(self.width, self.height)

    @property
    def max_dim(self) -> float:
        return max(self.width, self.height)

    @property
    def area(self) -> float:
        return self.width * self.height


@dataclass
class ViaArray:
    via_type: str
    cx: float
    cy: float
    rows: int
    cols: int
    net: str = ""
    role: str = "signal"  # power | signal_critical | signal | guard | device | shield

    @property
    def total_cuts(self) -> int:
        return max(0, int(self.rows) * int(self.cols))


@dataclass
class Pin:
    name: str
    layer: str
    x0: float
    y0: float
    x1: float
    y1: float
    direction: str = "inout"  # input | output | inout | power | ground

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x0 + self.x1)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y0 + self.y1)


@dataclass
class DeviceInstance:
    name: str
    kind: str  # nmos | pmos | resistor | mim_cap | dummy_nmos | dummy_pmos | dummy_res
    x0: float
    y0: float
    x1: float
    y1: float
    orientation: str = "R0"
    is_dummy: bool = False
    domain: str = "analog"  # analog | digital | bias | io
    group: str = ""
    member: str = ""  # e.g. "A" or "B" inside a matching group
    device_role: str = ""  # ACTIVE | TRUE_DUMMY | BIAS_LOAD_DUMMY | FIXED_UNIT_EDGE | DECAP | ANTENNA_DIODE
    params: Dict[str, Any] = field(default_factory=dict)
    terminals: Dict[str, List[float]] = field(default_factory=dict)  # term -> [x0, y0, x1, y1]
    nets: Dict[str, str] = field(default_factory=dict)  # term -> net name

    def __post_init__(self) -> None:
        if not self.device_role:
            self.device_role = "TRUE_DUMMY" if self.is_dummy else "ACTIVE"

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x0 + self.x1)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y0 + self.y1)


@dataclass
class GuardRing:
    name: str
    kind: str  # PSUB | NW | TRIPLE_MOAT
    net: str
    outer_bbox: List[float]  # [x0, y0, x1, y1]
    inner_bbox: List[float]  # [x0, y0, x1, y1]
    ring_width_um: float
    domain: str = "analog"


@dataclass
class MatchingGroup:
    name: str
    pattern: str  # e.g. "2D_ABBA", "1D_ABBA", "INTERDIGITATED", "RES_ARRAY_DUMMY_FILL"
    members: Dict[str, List[str]]  # e.g. {"M_REF": [...], "M_OUT": [...]}
    dummies: List[str] = field(default_factory=list)
    require_same_orientation: bool = True
    require_wpe_symmetry: bool = False
    well_bbox: Optional[List[float]] = None  # enclosing N-Well bbox for WPE check
    max_rms_ratio: Optional[float] = None  # 2nd-order spatial spread ratio limit (e.g. 1.25; catches 1D ABBA quadratic imbalance!)
    max_cov_xy_delta_um2: Optional[float] = None  # optional diagonal gradient covariance difference limit
    max_centroid_err_um: Optional[float] = None  # optional explicit centroid limit propagated from plan/intent
    second_order_applicability: str = ""  # APPLICABLE | NOT_APPLICABLE | NOT_CHECKED
    second_order_reason: str = ""
    plan_matrix_rows: List[str] = field(default_factory=list)
    plan_symbol_map: Dict[str, str] = field(default_factory=dict)
    require_lod_symmetry: bool = False  # BSIM4 LOD (SA/SB) diffusion edge-environment parity check
    max_lod_stress_delta_pct: Optional[float] = None  # relative delta on mean(0.5*(1/sa+1/sb)); default 5.0% when enabled


@dataclass
class DifferentialPairSpec:
    """Declares two matched/differential nets that must be routed symmetrically."""
    name: str
    net_p: str
    net_n: str
    max_length_mismatch_pct: float = 5.0
    max_cap_mismatch_pct: float = 6.0
    max_res_mismatch_pct: float = 6.0
    max_mna_res_mismatch_pct: float = 10.0
    require_equal_vias: bool = True
    require_mirror_symmetry: bool = True
    symmetry_axis_x: Optional[float] = None


@dataclass
class CriticalNetBudget:
    """Performance-preservation budget for pre-vs-post parity."""
    net: str
    role: str = "SIGNAL"  # HIGH_Z | DIFF | POWER | GROUND | BIAS | CLOCK | SIGNAL
    max_c_total_fF: Optional[float] = None
    max_r_ohm: Optional[float] = None
    max_ir_drop_mV: Optional[float] = None
    i_rms_mA: float = 0.0
    i_peak_mA: float = 0.0
    aggressor_nets: List[str] = field(default_factory=list)
    max_c_coup_fF: Optional[float] = None
    forbid_crossover_nets: List[str] = field(default_factory=list)
    require_shielded: bool = False
    min_shield_coverage: float = 0.75  # minimum merged coverage ratio on EACH opposite side of a shielded wire
    allowed_layers: List[str] = field(default_factory=list)  # e.g. ["M1", "M2"] to forbid unauthorized upper-metal detours
    layer_exception_reason: str = ""  # required rationale when upper metal is intentionally granted
    forbid_device_overflight: bool = False  # forbids flying over unrelated active device bodies outside terminal windows
    max_via_tap_span_um: Optional[float] = None  # max distance along a long collector/power bar to nearest via cluster
    budget_warnings: List[str] = field(default_factory=list)  # e.g. below-extraction-resolution warnings


@dataclass
class MacroBox:
    """Optional named functional block footprint for utilization & void auditing."""
    name: str
    x0: float
    y0: float
    x1: float
    y1: float
    domain: str = "analog"  # analog | digital | bias | mim | spine
    is_intentional_keepout: bool = False

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)


@dataclass
class ThermalSource:
    """Declares a significant on-chip power dissipator for thermal-axis symmetry checks."""
    name: str
    x0: float
    y0: float
    x1: float
    y1: float
    power_mW: float = 1.0

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x0 + self.x1)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y0 + self.y1)


@dataclass
class FillKeepout:
    """CMP dummy-fill exclusion zone over sensitive passives, inductors, or matched cores."""
    name: str
    x0: float
    y0: float
    x1: float
    y1: float
    layers: List[str] = field(default_factory=lambda: ["M1", "M2", "M3", "M4", "M5"])

    @property
    def bbox(self) -> BBox:
        return BBox(self.x0, self.y0, self.x1, self.y1)


@dataclass
class InterfaceContract:
    """Top-down parent-child pin abutment contract eliminating inter-block crossover routing."""
    name: str
    source_block: str
    target_block: str
    axis: str  # "V" (vertical shared boundary at x=edge_coord_um, pins align along Y) or "H" (y=edge_coord_um, pins align along X)
    edge_coord_um: float
    layer: str
    pin_width_um: float
    pin_pitch_um: float
    ordered_signals: List[str]  # e.g. ["IP", "IN", "QN", "QP"]
    source_pins: Dict[str, List[float]] = field(default_factory=dict)  # sig -> [x0, y0, x1, y1]
    target_pins: Dict[str, List[float]] = field(default_factory=dict)  # sig -> [x0, y0, x1, y1]
    max_misalign_um: float = 0.02


@dataclass
class ChainSymmetrySpec:
    """Declares a shared symmetry axis spanning multiple stages/hierarchy levels (e.g. Inductor->Load->Core or Mixer->Res->PGA)."""
    name: str
    axis: str  # "X" or "Y"
    axis_coord_um: float
    stage_centers: Dict[str, float] = field(default_factory=dict)  # stage_name -> center coordinate along axis
    max_axis_drift_um: float = 0.10


@dataclass
class LayoutCell:
    name: str
    pdk_name: str
    description: str = ""
    expected_ports: List[str] = field(default_factory=list)
    expected_devices: Dict[str, int] = field(default_factory=dict)  # active (non-dummy) device count lock by kind, e.g. {"nmos": 15, "mim_cap": 8}
    power_nets: List[str] = field(default_factory=lambda: ["VDD", "VSS", "AVDD", "AVSS", "AGND", "DVDD", "DVSS"])
    critical_signal_nets: List[str] = field(default_factory=list)
    symmetry_axis_x: Optional[float] = None
    pr_boundary: Optional[List[float]] = None
    rects: List[Rect] = field(default_factory=list)
    vias: List[ViaArray] = field(default_factory=list)
    pins: List[Pin] = field(default_factory=list)
    devices: List[DeviceInstance] = field(default_factory=list)
    guard_rings: List[GuardRing] = field(default_factory=list)
    matching_groups: List[MatchingGroup] = field(default_factory=list)
    diff_pairs: List[DifferentialPairSpec] = field(default_factory=list)
    net_budgets: List[CriticalNetBudget] = field(default_factory=list)
    macros: List[MacroBox] = field(default_factory=list)
    thermal_sources: List[ThermalSource] = field(default_factory=list)
    fill_keepouts: List[FillKeepout] = field(default_factory=list)
    interface_contracts: List[InterfaceContract] = field(default_factory=list)
    chain_symmetries: List[ChainSymmetrySpec] = field(default_factory=list)
    metadata: Dict[str, Any] = field(default_factory=dict)

    def add_rect(
        self,
        layer: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        net: str = "",
        role: str = "route",
    ) -> Rect:
        r = Rect(layer=layer, x0=x0, y0=y0, x1=x1, y1=y1, net=net, role=role)
        self.rects.append(r)
        return r

    def add_pin(
        self,
        name: str,
        layer: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        direction: str = "inout",
    ) -> Pin:
        p = Pin(name=name, layer=layer, x0=x0, y0=y0, x1=x1, y1=y1, direction=direction)
        self.pins.append(p)
        return p

    def bbox(self, include_pr_boundary: bool = True) -> BBox:
        if include_pr_boundary and self.pr_boundary is not None:
            return BBox(*self.pr_boundary)
        xs: List[float] = []
        ys: List[float] = []
        for r in self.rects:
            if r.layer == "PRB" and not include_pr_boundary:
                continue
            xs.extend([r.x0, r.x1])
            ys.extend([r.y0, r.y1])
        for p in self.pins:
            xs.extend([p.x0, p.x1])
            ys.extend([p.y0, p.y1])
        for m in self.macros:
            xs.extend([m.x0, m.x1])
            ys.extend([m.y0, m.y1])
        if not xs:
            return BBox(0.0, 0.0, 0.0, 0.0)
        return BBox(min(xs), min(ys), max(xs), max(ys))

    def set_pr_boundary_from_content(self, pad_um: float = 0.0) -> BBox:
        bb = self.bbox(include_pr_boundary=False).expand(pad_um)
        self.pr_boundary = bb.to_list()
        # Keep PRB layer rect synced
        self.rects = [r for r in self.rects if r.layer != "PRB"]
        self.add_rect("PRB", bb.x0, bb.y0, bb.x1, bb.y1, net="", role="boundary")
        return bb

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def canonical_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))

    def sha256(self) -> str:
        return hashlib.sha256(self.canonical_json().encode("utf-8")).hexdigest()

    def save_json(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), indent=2), encoding="utf-8")
        return p

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "LayoutCell":
        return cls(
            name=data["name"],
            pdk_name=data["pdk_name"],
            description=data.get("description", ""),
            expected_ports=list(data.get("expected_ports", [])),
            expected_devices={str(k): int(v) for k, v in data.get("expected_devices", {}).items()},
            power_nets=list(data.get("power_nets", [])),
            critical_signal_nets=list(data.get("critical_signal_nets", [])),
            symmetry_axis_x=data.get("symmetry_axis_x"),
            pr_boundary=data.get("pr_boundary"),
            rects=[Rect(**r) for r in data.get("rects", [])],
            vias=[ViaArray(**v) for v in data.get("vias", [])],
            pins=[Pin(**p) for p in data.get("pins", [])],
            devices=[DeviceInstance(**d) for d in data.get("devices", [])],
            guard_rings=[GuardRing(**g) for g in data.get("guard_rings", [])],
            matching_groups=[MatchingGroup(**m) for m in data.get("matching_groups", [])],
            diff_pairs=[DifferentialPairSpec(**dp) for dp in data.get("diff_pairs", [])],
            net_budgets=[CriticalNetBudget(**nb) for nb in data.get("net_budgets", [])],
            macros=[MacroBox(**mb) for mb in data.get("macros", [])],
            thermal_sources=[ThermalSource(**ts) for ts in data.get("thermal_sources", [])],
            fill_keepouts=[FillKeepout(**fk) for fk in data.get("fill_keepouts", [])],
            interface_contracts=[InterfaceContract(**ic) for ic in data.get("interface_contracts", [])],
            chain_symmetries=[ChainSymmetrySpec(**cs) for cs in data.get("chain_symmetries", [])],
            metadata=dict(data.get("metadata", {})),
        )

    @classmethod
    def load_json(cls, path: str | Path) -> "LayoutCell":
        p = Path(path)
        return cls.from_dict(json.loads(p.read_text(encoding="utf-8")))
