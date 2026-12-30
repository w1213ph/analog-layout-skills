"""Decoupled physical analysis engines for analog-layout-skills.

Engine 1 (`geometry_extractor`):
  True AA+POLY+CONT+M1+NW+TAP physical geometry extraction — per-finger gate & S/D
  connectivity, cross-instance S/D sharing & global-fanout cascode safety, unintended
  parasitic FET checks, Diffusion Break Matching & LOD (sa/sb), and exact polygon-union
  Bulk/Well/Tap physical connectivity + dense-grid max tap distance enforcement.

Engine 2 (`resistive_network`):
  Multi-layer orthogonal resistive mesh extraction & Modified Nodal Analysis (G·V = I)
  solver for exact local segment EM, per-via-cluster EM bottlenecks, current crowding,
  static IR drop, matched-device Source equipotential delta, guard-ring/shield grounding
  impedance, and true Thevenin point-to-point equivalent resistance matching.

Engine 3 (`topology_analyzer`):
  General graph-based analog topology & constraint extractor (ALIGN + S3DET inspired,
  zero hardcoding): differential pairs, active loads, cross-coupled pairs, multi-branch
  current mirrors + ratios, cascode stacks + fanout safety, folded resistor/cap/BJT banks,
  WL structural symmetry & isomorphic tiles, high-Z nets, isolation & power policy.

Engine 4 (`floorplan_solver`):
  General 2D soft-module shape-curve & symmetry-constrained floorplanner across 3
  topological families (Symmetric Spine+Wings, Single-Side Passive Flow, 2D Slicing
  Interlock SA) jointly optimizing area, device-only void, AR, weighted HPWL & isolation.

Engine 5 (`analog_router`):
  PathFinder negotiated-congestion 3D A* detailed analog router with strong M1-M3
  priority ladder, mirror-symmetric differential co-routing & coaxial companion shielding.
"""

from .analog_router import (
    RoutingReport,
    RoutingSpec,
    TerminalPin,
    route_analog_nets,
)
from .auto_synthesizer import CandidateEvaluation, SynthesisResult, synthesize_from_cdl
from .physical_audit import (
    PhysicalAuditReport,
    PhysicalAuditViolation,
    audit_physical_equivalence,
)
from .floorplan_solver import (
    FloorplanCandidate,
    PlacedBlock,
    SoftVariant,
    build_shape_curve,
    solve_floorplans,
)
from .geometry_extractor import (
    ExtractedFinger,
    ExtractedSDRegion,
    GeometryExtractionReport,
    extract_and_audit_geometry,
)
from .layout_critic import (
    CriticFinding,
    StructuralCriticReport,
    audit_layout_structure,
)
from .resistive_network import (
    NetElectricalResult,
    ResistiveAuditReport,
    ResistiveNetGraph,
    audit_resistive_networks,
    equivalent_resistance_ohm,
    extract_net_resistive_graph,
    solve_mna_voltages,
)
from .topology_analyzer import (
    FunctionalBlock,
    NetConstraint,
    TopologyAnalysis,
    analyze_circuit_topology,
)

__all__ = [
    "ExtractedFinger",
    "ExtractedSDRegion",
    "GeometryExtractionReport",
    "extract_and_audit_geometry",
    "CriticFinding",
    "StructuralCriticReport",
    "audit_layout_structure",
    "NetElectricalResult",
    "ResistiveAuditReport",
    "ResistiveNetGraph",
    "audit_resistive_networks",
    "equivalent_resistance_ohm",
    "extract_net_resistive_graph",
    "solve_mna_voltages",
    "FunctionalBlock",
    "NetConstraint",
    "TopologyAnalysis",
    "analyze_circuit_topology",
    "SoftVariant",
    "PlacedBlock",
    "FloorplanCandidate",
    "build_shape_curve",
    "solve_floorplans",
    "TerminalPin",
    "RoutingSpec",
    "RoutingReport",
    "route_analog_nets",
    "PhysicalAuditReport",
    "PhysicalAuditViolation",
    "audit_physical_equivalence",
    "CandidateEvaluation",
    "SynthesisResult",
    "synthesize_from_cdl",
]
