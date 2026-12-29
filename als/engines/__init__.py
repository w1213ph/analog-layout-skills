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
"""

from .geometry_extractor import (
    ExtractedFinger,
    ExtractedSDRegion,
    GeometryExtractionReport,
    extract_and_audit_geometry,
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

__all__ = [
    "ExtractedFinger",
    "ExtractedSDRegion",
    "GeometryExtractionReport",
    "extract_and_audit_geometry",
    "NetElectricalResult",
    "ResistiveAuditReport",
    "ResistiveNetGraph",
    "audit_resistive_networks",
    "equivalent_resistance_ohm",
    "extract_net_resistive_graph",
    "solve_mna_voltages",
]
