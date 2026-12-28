# Example 06 — SMIC18MMRF Two-Stage Miller OTA (Closed-Loop Silicon-Verified Architecture)

This example demonstrates a complete **180 nm 1P6M + MIM20 PMOS-input Two-Stage Miller-Compensated OTA** (`smic18mmrf_miller_ota`) engineered for tapeout-grade matching, low parasitics, and minimal pre-sim vs. post-sim drift.

## Circuit & Floorplan Architecture (`44` Unit-Matched Devices, `X = 0.00 µm` Axis)

| Stage | Devices (`smic18mmrf`) | Sizing (Unit × Count) | Matching & Isolation Topology |
|---|---|---|---|
| **Bias & 2nd-Stage Load (`MB0:M5:M7`)** | `p18_ckt` (9 active + 4 dummies) | `fw=4.5 µm, l=0.8 µm, nf=2` (`1:2:6`) | Symmetric `D-M5-MB0-M5-D` + `D-M7×6-D` in shared `AVDD` N-well |
| **1st-Stage Diff Pair (`M1/M2`)** | `p18_ckt` (8 active + 4 dummies) | `fw=5.5 µm, l=0.6 µm, nf=2` (`4+4`) | `2×4` **2D Common-Centroid Quad** (`A B B A` / `B A A B`), identical `"R0"` orientation, bilateral `AVSS` `M4` input shields |
| **1st-Stage Active Load (`M3/M4`)** | `n18_ckt` (4 active + 2 dummies) | `fw=3.0 µm, l=0.8 µm, nf=2` (`2+2`) | Symmetric `D-M3-M4-M4-M3-D` (`ABBA`) |
| **2nd-Stage CS Gain (`M6`)** | `n18_ckt` (6 active + 2 dummies) | `fw=4.5 µm, l=0.6 µm, nf=2` (`6×`) | Symmetric `D-M6×6-D` aligned to `X = 0` |
| **Nulling Resistor (`RZ_0`)** | `rpposab_ckt` (`1×`, `~1.6 kΩ`) | `w=2.0 µm, l=10.0 µm` (`R90`) | Centered in PMOS–NMOS isolation corridor with flanking poly dummies |
| **Miller Cap (`CC_0..CC_3`)** | `mim2_ckt` (`4×`, `~1.15 pF`) | `w=8.0 µm, l=18.0 µm` | Twin symmetric left/right wings; `PLUS` (top plate, low `Csub`) on `VCOMP`, `MINUS` (bottom plate) on `VOUT`; `M1B..M6B` fill keepouts |

## Reference Native Foundry Signoff Benchmark (1.8 V, `Ibias = 20 µA`, `C_L = 2 pF`)

When instantiated with native Virtuoso IC618 PCells + live Stage-2 OA pin readback (`als_verify_pcell_readback` & `als_export_pcell_readback_json`) and verified through licensed foundry signoff tools across two physical iterations (keeping the **exact same 44-device schematic**):

| Metric | Non-Abutted Baseline (Rev 3) | **S/D-Shared Compact (Rev 4)** | Delta |
|---|---:|---:|---:|
| **Native Footprint (`W × H`, Area)** | `66.36 × 75.50 µm` (`5,010.2 µm²`) | **`51.62 × 63.52 µm` (`3,278.9 µm²`)** | **`-34.6%` area** |
| **Foundry DRC / Antenna / ERC / LVS** | `407/407`, `15/15`, `8/8`, `CORRECT` | **`407/407`, `15/15`, `8/8`, `CORRECT`** | `0` module violations |
| **Critical xRC Caps (`VMID / VCOMP / VOUT`)** | `26.35 / 14.63 / 27.13 fF` | **`24.81 / 14.51 / 26.12 fF`** | `-5.8% / -0.8% / -3.7%` |
| **`TT_27` Pre→Post `ΔAv0 / ΔUGB / ΔPM`** | `-0.14 dB` / `+1.60%` / `-1.23°` | **`-0.01 dB` / `+0.62%` / `-0.91°`** | **10× tighter gain drift** |
| **Worst 5-Corner `|ΔAv0| / |ΔPM|`** | `<= 0.23 dB` / `<= 1.30°` | **`<= 0.02 dB` / `<= 1.02°`** | Tighter across all 5 PVT corners |
| **100-Run MC `Vos` (`Mean ± σ`)** | `+0.080 ± 2.122 mV` | **`+0.486 ± 1.991 mV`** | Lower `σ(Vos)` (schematic `1.907 mV`); `±0.25 mV` 1D-ABBA LOD shift |
| **100-Run MC `Av0 / UGB / PM`** | `81.73 dB / 42.40 MHz / 80.69°` | **`81.86 dB / 41.95 MHz / 81.00°`** | Matches schematic `81.86 dB / 41.84 MHz` |

- **Public Python Reference (`build.py`)**: Uses `place_abutted_mos_strip()` across all 5 MOS rows (**28 shared S/D junctions**, `74` extracted gate fingers, worst well/sub tap distance `14.2 µm`, `68.20 × 61.07 µm = 4,165.0 µm²`, Active Area `48.7%`, Device Footprint `54.8%`, Effective Occupancy `87.6%`, `INTERNAL_CHECK_PASS`, Risk `100/100`).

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
