"""Scaffold generators for the 5 mandatory pre-layout planning documents and audit sheets."""

from __future__ import annotations

from pathlib import Path
from typing import Dict


PLANNING_TEMPLATES: Dict[str, str] = {
    "01_layout_spec.md": """# 01. Layout Specification & Tapeout Targets — `{cell}`

- **Target Cell**: `{cell}`
- **PDK Profile**: `{pdk}`
- **Supply / Domains**: AVDD / AVSS (analog), DVDD / DVSS (if mixed-signal)
- **Target Area / Aspect Ratio**: `<= W x H um` (`aspect ratio <= 2.5:1`), macro utilization `>= 85%`
- **Pre-vs-Post Performance Budget**:
  - Gain / Offset / INL: `< ___` degradation vs pre-sim
  - Bandwidth / Phase Margin: GBW drop `< 8%`, PM drop `< 4 deg` across all PVT + MC corners
  - Noise / SFDR / CMRR: no digital coupling spur above floor
""",
    "02_device_budget.md": """# 02. Device Area, Folding & PDK Preflight Budget — `{cell}`

| Device | Type | W / L / nf / M | Unit Footprint (µm) | Matching Group | Dummy Requirement | PDK Trap Check (`segL`, `min_fw`) |
|---|---|---|---|---|---|---|
| `M1/M2` | PMOS/NMOS | | | 2D ABBA | Left & Right tied | PASS |
| `R_arr` | Poly Res | | | Seamless Array | Side + Hole-Fill | `segL <= max_seg_l` |
| `C_mim` | 3D MIM | | | Over Active | Fill Keepout | `legal_over_active=true` |
""",
    "03_matching_and_isolation.md": """# 03. Matching, LDE (LOD/WPE/OSE), Thermal Symmetry & Isolation — `{cell}`

- **Symmetry Axis**: `X = ___ um` (all differential pairs & hot spots symmetric around this axis)
- **Common-Centroid Groups**: list each group (`2D_ABBA` / `1D_ABBA`), target `|ΔX|, |ΔY| <= 0.15 um`
- **LDE Defense**:
  - LOD: full flanking dummies tied to quiet supply/ground (zero floating dummies)
  - WPE: shared N-Well with equal well-edge clearance (`ΔWPE <= 0.20 um`)
  - Orientation: strictly single orientation (`R0`) across all matched members
- **Thermal Symmetry**: high-power stages placed symmetrically on the symmetry axis or >= 25 um away
- **Guard Rings & Mixed-Signal Isolation**: closed `PSUB`/`NW` guard rings; digital moat isolated from clean `AGND`
""",
    "04_critical_nets.md": """# 04. Critical Nets, Shielding, Star/Kelvin & Post-Layout Parity Budget — `{cell}`

| Net | Role | I_rms (mA) | Max R (Ω) | Max C (fF) | Max IR (mV) | Aggressors / 0-Crossover | Routing Strategy |
|---|---|---|---|---|---|---|---|
| `INP / INN` | DIFF | 0.01 | 15 | 25 | - | `CLK` (0 crossover) | Mirror-symmetric M2/M3, `Δvias=0` |
| `V_HIGHZ` | HIGH_Z | 0.05 | 10 | 20 | - | `CLK, DIG_*` | Short M3/M4 + bilateral `AGND` shield |
| `AVDD / AVSS` | POWER | 5.0 | 0.8 | - | 4.0 | - | Wide M4/M5 Star + Kelvin + >= 2x2 vias |
""",
    "05_floorplan_options.md": """# 05. Floorplan Comparison (Minimum 2 Options — Approval Gate) — `{cell}`

> **STOP GATE**: Do NOT write layout geometry until the user approves Option A or Option B!

## Option A — Compact Bilateral Symmetry + 3D MIM-over-Active (Recommended)
- **Dimensions**: `W x H um`, Utilization `~90%`
- **Signal Flow**: Bottom-to-top clean unidirectional flow around central axis `X = X_sym`
- **Pros**: Minimum area, shortest high-Z routing, exact bilateral symmetry
- **Cons / Tradeoffs**: Requires careful M3/M4 clearance under MIM

## Option B — Wide Planar Layout (Side-by-Side MIM)
- **Dimensions**: `W x H um`, Utilization `~78%`
- **Pros**: Simpler upper metal routing
- **Cons / Tradeoffs**: Larger area (+35%), longer interconnect R/C

### User Approval Signoff
- [ ] Approved Option: `___`
""",
    "06_independent_audit.md": """# 06. Independent Red-Team Tapeout Audit — `{cell}`

> Filled ONLY by the independent `tapeout-auditor` skill after all 6 automated gates run!

- **Layout SHA-256**: `___`
- **Critical / High Findings**: `0` required for GO
- **5-State Signoff Honesty Check**: Confirmed external Foundry DRC/LVS/PEX not mislabeled as PASS
- **Verdict**: `PENDING` (`GO` / `NO-GO`)
""",
}


def scaffold_layout_task(work_dir: str | Path, cell_name: str, pdk_name: str = "sky130A_public") -> Path:
    root = Path(work_dir)
    docs_dir = root / "planning"
    docs_dir.mkdir(parents=True, exist_ok=True)
    (root / "out").mkdir(parents=True, exist_ok=True)
    for fname, tmpl in PLANNING_TEMPLATES.items():
        fpath = docs_dir / fname
        if not fpath.exists():
            fpath.write_text(tmpl.format(cell=cell_name, pdk=pdk_name), encoding="utf-8")
    return root
