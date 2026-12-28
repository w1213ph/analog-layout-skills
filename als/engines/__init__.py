"""Decoupled physical analysis engines for analog-layout-skills.

Engine 1 (`geometry_extractor`):
  True AA+POLY+CONT+M1+NW+TAP physical geometry extraction — per-finger gate & S/D
  connectivity, cross-instance S/D sharing & unintended parasitic FET checks,
  Diffusion Break Matching & LOD (sa/sb) extraction, and Bulk/Well/Tap physical
  connectivity + max tap distance enforcement.
"""

from .geometry_extractor import (
    ExtractedFinger,
    ExtractedSDRegion,
    GeometryExtractionReport,
    extract_and_audit_geometry,
)

__all__ = [
    "ExtractedFinger",
    "ExtractedSDRegion",
    "GeometryExtractionReport",
    "extract_and_audit_geometry",
]
