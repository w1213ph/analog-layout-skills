# Example 06 — SMIC18MMRF Two-Stage Miller OTA (Foundry-Verified and Post-Layout Simulated Benchmark)

This example demonstrates a complete **180 nm 1P6M + MIM20 PMOS-input Two-Stage Miller-Compensated OTA** (`smic18mmrf_miller_ota`) engineered for tapeout-grade matching, low parasitics, and minimal pre-sim vs. post-sim drift.

> **Verification Scope Note**: Throughout this repository we strictly distinguish four separate validation stages: (1) **Native PCell geometry calibration** on OA, (2) **Foundry physical verification** (DRC / LVS / Antenna / ERC), (3) **Distributed PEX + full-PVT/MC post-layout simulation**, and (4) **Post-silicon lab measurement**. The benchmark metrics below cover Stages (1)–(3) on a licensed commercial 180 nm PDK; this test macro has **not** yet been taped out for Stage (4) silicon measurement.

## Circuit & Floorplan Architecture (`44` Unit-Matched Devices = `32` Active + `12` Dummy, `X = 0.00 µm` Axis)

| Stage | Devices (`smic18mmrf`) | Sizing (Unit × Count) | Matching & Isolation Topology |
|---|---|---|---|
| **Bias & 2nd-Stage Load (`MB0:M5:M7`)** | `p18_ckt` (9 active + 4 dummies) | `fw=4.5 µm, l=0.8 µm, nf=2` (`1:2:6`) | Unified symmetric `M5_dL-M7_dL-M7×2-M5-M7-MB0-M7-M5-M7×2-M7_dR-M5_dR` (1:1 CDL reconciliation) |
| **1st-Stage Diff Pair (`M1/M2`)** | `p18_ckt` (8 active + 4 dummies) | `fw=5.5 µm, l=0.6 µm, nf=2` (`4+4`) | `2×4` **2D Common-Centroid Quad** (`A B B A` / `B A A B`), identical `"R0"` orientation, bilateral + center `AVSS` `M4` coaxial input shields |
| **1st-Stage Active Load (`M3/M4`)** | `n18_ckt` (4 active + 2 dummies) | `fw=3.0 µm, l=0.8 µm, nf=2` (`2+2`) | Paired-abutted zero-LOD `(dL) \|STI\| (M3==M4) \|STI\| (M4==M3) \|STI\| (dR)` (`X_centroid = 0`, identical `SA/SB`) |
| **2nd-Stage CS Gain (`M6`)** | `n18_ckt` (6 active + 2 dummies) | `fw=4.5 µm, l=0.6 µm, nf=2` (`6×`) | Symmetric `D-M6×6-D` aligned to `X = 0` |
| **Nulling Resistor (`RZ_0`)** | `rpposab_ckt` (`1×`, `~1.6 kΩ`) | `w=2.0 µm, l=10.0 µm` (`R90`) | Centered in PMOS–NMOS isolation corridor with flanking poly dummies |
| **Miller Cap (`CC_0..CC_3`)** | `mim2_ckt` (`4×`, `~1.15 pF`) | `w=8.0 µm, l=18.0 µm` | Flipped twin symmetric left/right wings (`MX` top + `R0` bottom); `PLUS` (`VCOMP`, low `Csub`) meets at chip center; `MINUS` (`VOUT`) runs on `M5` with zero extra `M6` routing; `M1B..M6B` fill keepouts |

## Reference Native Foundry Verification & Post-Sim Benchmark (1.8 V, `Ibias = 20 µA`, `C_L = 2 pF`)

Instantiated with native Virtuoso IC618 PCells + live Stage-2 OA pin readback (`als_verify_pcell_readback` & `als_export_pcell_readback_json`) and verified across three physical iterations while locking the **exact same 44-device golden schematic**:

| Metric | Rev 3 (Non-Abutted) | Rev 4 (1D-ABBA S/D Shared) | **Rev 5 (Zero-LOD + Flipped MIM)** | Rev 5 vs. Rev 3 |
|---|---:|---:|---:|---:|
| **Native Footprint (`W × H`, Area)** | `66.36 × 75.50 µm` (`5,010.2 µm²`) | `51.62 × 63.52 µm` (`3,278.9 µm²`) | **`47.66 × 62.62 µm` (`2,984.5 µm²`)** | **`-40.4%` area** |
| **Foundry DRC / Antenna / ERC / LVS** | `407/407`, `15/15`, `8/8`, `CORRECT` | `407/407`, `15/15`, `8/8`, `CORRECT` | **`407/407`, `15/15`, `8/8`, `CORRECT`** | `0` module violations |
| **Critical xRC Caps (`VCOMP / VMID / VOUT`)** | `14.63 / 26.35 / 27.13 fF` | `14.51 / 24.81 / 26.12 fF` | **`8.13 / 24.74 / 25.97 fF`** | **`-44.4%` `VCOMP`** |
| **Key xRC Coupling (`VINP↔VINN` / `VOUT↔IN`)** | — | — | **`0.000 fF` / `0.117 & 0.096 fF`** | Coaxial `AVSS` shielded |
| **`TT_27` Pre→Post `ΔAv0 / ΔUGB / ΔPM`** | `-0.14 dB` / `+1.60%` / `-1.23°` | `-0.01 dB` / `+0.62%` / `-0.91°` | **`-0.01 dB` / `+0.53%` / `-0.95°`** | `0.01 dB` gain drift |
| **Worst 5-Corner `\|ΔAv0\|` / `Vos_sys`** | `0.23 dB` / `+0.088 mV` (`TT`) | `0.02 dB` / `+0.343 mV` (`TT`, LOD) | **`0.02 dB` / `0.043–0.081 mV` (all 5)** | **7× lower `Vos_sys`** |
| **Paired `N=1000` MC `Vos` (`seed=2026`, Mean ± σ)** | `+0.170 ± 1.800 mV` (`5.569 mV`) | `+0.235 ± 1.745 mV` (`5.470 mV`) | **`+0.012 ± 1.827 mV` (`5.493 mV`)** | Matches pre-sim `+0.005 ± 1.818 mV` |

### Root-Cause Proof of Rev 4 → Rev 5 Offset Elimination (Real Calibre xRC `SA/SB` + Paired `N=1000` MC)
- **Diff Pair (`M1` vs `M2`)**: Both Rev 4 and Rev 5 achieve mathematically identical `SA/SB` sets (`mean 1/LOD = 0.5149 µm⁻¹`, `WPE sca = 0.0000`).
- **Active Load (`M3` vs `M4`)**:
  - Rev 4's continuous 1D `D-M3-M4-M4-M3-D` strip created a **17.4% LOD asymmetry** (`M3 mean 1/LOD = 0.2347 µm⁻¹` vs `M4 = 0.2000 µm⁻¹`), producing a statistically significant `+0.235 ± 0.055 mV` mean offset (`4.25 SE`) in 1,000-run MC.
  - Rev 5's paired-abutted `(dL) |STI| (M3==M4) |STI| (M4==M3) |STI| (dR)` makes `M3` and `M4` `SA/SB` **100% identical** (`0.7929 vs 0.7929 µm⁻¹`), shifting paired `Rev 5 − Rev 4` mean by **`-0.223 ± 0.082 mV`** and matching the ideal schematic baseline (`+0.007 ± 0.082 mV` difference, `t = 0.08`).
- **Engine 2 (`G·V = I`) vs. Calibre xRC Resistance Calibration**:
  - Public Example 06 Engine 2 predicts `VOUT R_eq = 11.72 Ω` vs. Calibre xRC `11.60 Ω` (`1.0%` delta), `VTAIL = 11.65 Ω` vs. `9.72 Ω`, differential input `VINP/VINN` resistance mismatch `6.46%` vs. Calibre xRC `5.74%`, and matched mirror source equipotential delta `0.011–0.057 mV`.
- **Public Python Reference (`build.py`)**: Exact `32 active + 12 dummy = 44/44` physical device reconciliation against CDL (`78` extracted gate fingers, **30 shared S/D junctions**, Engine 2 `0` EM/IR/crowding violations, `INTERNAL_CHECK_PASS`, Risk `100/100`). Note that the standalone Python flat reference (`INTERNAL_CHECK_PASS`) and the native commercial PCell engineering run (`PHYSICAL_VERIFICATION_PASS`, CMP Density `NOT RUN`, Human Review pending before `TAPEOUT_READY`) are explicitly tracked at separate verification levels.

## Run Locally (Self-Contained Verification + `verify_project.py`)

```bash
python examples/06-smic18mmrf-two-stage-miller-ota/build.py
python scripts/verify_project.py \
  --source examples/06-smic18mmrf-two-stage-miller-ota/out/smic18mmrf_miller_ota.cdl \
  --top smic18mmrf_miller_ota \
  --plan examples/06-smic18mmrf-two-stage-miller-ota/out/plan.json \
  --layout examples/06-smic18mmrf-two-stage-miller-ota/out/smic18mmrf_miller_ota.layout.json \
  --pdk profiles/smic18mmrf.json \
  --gds examples/06-smic18mmrf-two-stage-miller-ota/out/smic18mmrf_miller_ota.gds \
  --gds-mode flat \
  --preview examples/06-smic18mmrf-two-stage-miller-ota/out/layout_preview.png \
  --mode engineering
```
