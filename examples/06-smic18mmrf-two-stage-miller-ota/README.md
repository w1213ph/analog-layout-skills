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

When instantiated with native Virtuoso IC618 PCells + live Stage-2 OA pin readback (`als_verify_pcell_readback` & `als_export_pcell_readback_json`) and verified through licensed foundry signoff tools:

- **Physical Signoff**: Foundry DRC `407/407` module rules `0` violations, Antenna `15/15` `0` violations, ERC `8/8` (`3` `PATHCHK`) `0` violations, LVS `CORRECT` (`6/6` ports, `10/10` nets, `44/44` PCells).
- **Distributed `R+C+CC` PEX Parasitics**: `VINP = 15.28 fF` vs. `VINN = 14.38 fF` (`ΔC = 0.90 fF`), `VMID = 26.35 fF`, `VCOMP = 14.63 fF`, `VOUT = 27.13 fF`.
- **5-Corner PVT Pre-Sim vs. `R+C+CC` Post-Sim** (`TT/27°C`, `FF/-40°C/1.98V`, `SS/125°C/1.62V`, `FNSP/27°C`, `SNFP/27°C`):
  - `TT_27`: `Av0 = 81.86 -> 81.72 dB` (`-0.14 dB`), `UGB = 41.88 -> 42.55 MHz` (`+1.60%`), `PM = 82.04° -> 80.81°` (`-1.23°`), `Vos_sys = +0.092 -> +0.088 mV`.
  - Worst-case shift across all 5 PVT corners: `|ΔAv0| <= 0.23 dB`, `|ΔPM| <= 1.30°`, `|ΔVos_sys| <= 0.011 mV`.
- **100-Run Monte Carlo (`R+C+CC` Post-Sim)**: `Vos = +0.080 ± 2.122 mV`, `Av0 = 81.73 ± 0.19 dB`, `UGB = 42.40 ± 1.33 MHz`, `PM = 80.69 ± 1.47°`.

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
