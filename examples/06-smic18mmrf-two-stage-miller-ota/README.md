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

| Metric | Rev 3 (Non-Abutted) | Rev 4 (1D-ABBA S/D Shared) | Rev 5 (Zero-LOD + Flipped MIM) | Rev 6A (Twin-Wing Hardened) | **Rev 6B (Single-Side MIM + Pure M1–M3 Core)** |
|---|---:|---:|---:|---:|---:|
| **Native Footprint (`W × H`, Area)** | `66.36 × 75.50 µm` (`5,010.2 µm²`) | `51.62 × 63.52 µm` (`3,278.9 µm²`) | `47.66 × 62.62 µm` (`2,984.5 µm²`) | `53.96 × 68.72 µm` (`3,708.1 µm²`) | **`59.13 × 69.12 µm` (`4,086.9 µm²`)** |
| **Foundry DRC / ANT / ERC / LVS** | `407/407`, `15/15`, `8/8`, `CORRECT` | `407/407`, `15/15`, `8/8`, `CORRECT` | `407/407`, `15/15`, `8/8`, `CORRECT` | `407/407`, `15/15`, `8/8`, `CORRECT` | **`407/407`, `15/15`, `8/8`, `CORRECT`** |
| **Active-Core `M4` Length (OA)** | — | — | `334.53 µm` (6 nets) | `345.40 µm` (5 nets) | **`6.00 µm` (`-98.2%`, 0 µm core routing!)** |
| **Well/Sub Tap Cuts (`M1_NW+M1_SUB`)** | — | — | `464` cuts | `1,244` cuts | **`1,496` cuts (`3.22×` denser)** |
| **DC-OP `AVDD` Drop / `AVSS` Bounce** | — | — | `384.6 / 366.7 µV` | `176.6 / 160.6 µV` | **`176.6 / 160.6 µV` (`-54% / -56%`)** |
| **Mirror `MB0/M5/M7` Source Spread** | — | — | `126.1 µV` | `75.4 µV` | **`75.4 µV` (`-40.2%`)** |
| **xRC Caps (`VCOMP / VMID / VOUT`)** | `14.63 / 26.35 / 27.13 fF` | `14.51 / 24.81 / 26.12 fF` | `8.13 / 24.74 / 25.97 fF` | `7.58 / 25.68 / 28.52 fF` | **`4.97 / 23.87 / 20.22 fF` (`-39%` `VCOMP`, `-22%` `VOUT`)** |
| **xRC `VINP / VINN` Cap & Mismatch** | — | — | `16.30 / 14.41 fF` (`12.3%`) | `13.27 / 13.54 fF` (`2.0%`) | **`10.84 / 10.65 fF` (`1.7%`, `-33.5%` lower)** |
| **xRC `VOUT↔IN` / `VCOMP↔IN` Coupling** | — | — | `0.117 / 0.064 fF` | `0.091 / 0.064 fF` | **`0.0000 / 0.0000 fF` (below xRC extraction threshold)** |
| **`TT_27` `Av0 / UGB / PM / GM`** | `81.72 dB / 42.51 MHz / 80.78°` | `81.85 dB / 42.10 MHz / 81.10°` | `81.85 dB / 42.10 MHz / 81.08° / 22.31 dB` | `81.86 dB / 42.14 MHz / 81.15° / 22.47 dB` | **`81.86 dB / 42.20 MHz / 81.35° / 22.47 dB`** |
| **`TT_27` `PSRR+ / PSRR- / CMRR`** | — | — | `88.65 / 86.07 / 83.35 dB` | `88.98 / 86.09 / 83.52 dB` | **`88.98 / 86.09 / 83.52 dB`** |
| **Paired `N=1000` MC `Vos` (`seed=2026`, `\|μ\|+3σ`)** | `+0.170 ± 1.800 mV` (`5.569 mV`) | `+0.235 ± 1.745 mV` (`5.470 mV`) | `+0.060 ± 1.768 mV` (`5.363 mV`) | `+0.060 ± 1.723 mV` (`5.228 mV`) | **`+0.060 ± 1.723 mV` (`5.228 mV`, beats schematic `5.460 mV`)** |

### Same-Condition Benchmark: Dedicated Rev 6B vs. Unmodified Generic Auto-Synthesizer

Using the **exact same frozen 44-device CDL**, commercial 180 nm PDK models, `V_DD = 1.8 V`, `I_bias = 20 µA`, `C_L = 2 pF`, and paired `seed=2026` 1,000-run Monte Carlo testbench, the unmodified generic `synthesize_from_cdl` + `emit_virtuoso_skill(mode="pcell")` pipeline (zero circuit-specific hardcoding) was run end-to-end through live Virtuoso OA, Calibre DRC/ANT/ERC/LVS/xRC, and Spectre:

| Metric (`smic18mmrf_miller_ota`, Same Frozen 44-Device CDL) | Schematic Pre-Sim | Dedicated Hand-Crafted **Rev 6B** | Generic **Auto-Synthesizer** |
|---|---:|---:|---:|
| **Native OA Footprint (`W × H`, Area)** | — | `59.13 × 69.12 µm` (`4,086.9 µm²`) | `54.78 × 79.89 µm` (`4,376.4 µm²`, `+7.1%`) |
| **Foundry DRC / ANT / ERC / LVS** | — | `407/407`, `15/15`, `8/8`, `CORRECT` | **`407/407`, `15/15`, `8/8`, `CORRECT`** |
| **Routing `M1–M3` Share (IR / OA)** | — | `~99%` (`6 µm` M4 via pads) | `88.9%` |
| **xRC `VINP / VINN` Cap** | — | `10.84 / 10.65 fF` | **`9.56 / 9.93 fF`** |
| **xRC `VCOMP / VMID / VOUT` Cap** | — | `4.97 / 23.87 / 20.22 fF` | `8.48 / 26.86 / 22.91 fF` |
| **xRC `VINP↔VOUT` / `VINN↔VOUT` Coupling** | — | `0.0000 / 0.0000 fF` | `0.0791 / 0.0701 fF` (`< 0.004%` of `C_L`) |
| **DC-OP `AVDD` Drop / `AVSS` Bounce** | — | `176.6 / 160.6 µV` | `297.2 / 706.8 µV` |
| **Mirror `MB0/M5/M7` Source Spread / `VTAIL` Spread** | — | `75.4 / 204.9 µV` | **`53.5 / 152.3 µV`** |
| **`TT_27` `Av0 / UGB / PM / GM`** | `81.86 dB / 42.1 MHz / 81.4°` | `81.86 dB / 42.20 MHz / 81.35° / 22.47 dB` | **`81.84 dB / 42.51 MHz / 80.57° / 22.90 dB`** |
| **`TT_27` `PSRR+ / PSRR-` & `CMRR (1 kHz / 1 MHz)`** | — | `88.98 / 86.09 dB`, `83.59 / 81.43 dB`\* | **`89.65 / 85.92 dB`, `84.05 / 83.26 dB`**\* |
| **`TT_27` `t_settle (0.1%, +/-)` & Noise `@ 1 MHz`** | — | `55.52 / 34.92 ns`, `13.00 nV/√Hz` | **`54.52 / 34.14 ns`, `12.86 nV/√Hz`** |
| **5-Corner PVT (`FF_-40`, `SS_125`, `FNSP`, `SNFP`)** | — | All 5 corners PASS (`Av0 ≥ 80.95 dB`, `PM ≥ 79.97°`) | **All 5 corners PASS (`Av0 ≥ 80.91 dB`, `PM ≥ 79.10°`)** |
| **Paired `N=1000` MC `Vos` (`seed=2026`, `\|μ\|+3σ`)** | `+0.005 ± 1.818 mV` (`5.460 mV`) | `+0.060 ± 1.723 mV` (`5.228 mV`) | **`+0.111 ± 1.742 mV` (`5.335 mV`)** |

\* *Testbench honesty note*: The legacy `L=1e9 / C=1e9` CM AC feedback loop triggered a 1 Hz sparse-matrix pivot artifact on the generic netlist in `TT_27` (`FF/SS/FNSP/SNFP` converged cleanly at `78.8–88.2 dB`); re-running BOTH Rev 6B and Generic Auto-Synthesizer in the well-conditioned `100 GΩ / 1 F` feedback testbench yields `83.59 / 81.43 dB` (Rev 6B) vs. `84.05 / 83.26 dB` (Auto-Synthesizer) at `1 kHz / 1 MHz`.

### Single-Ended MIM Ablation Takeaway (Rev 6A vs. Rev 6B)
- **Rev 6A** kept twin-wing left/right MIM symmetry for visual aesthetics, which forced `345.4 µm` of `M4` buses over the active core and inflated `VOUT` (`28.52 fF`) and `VCOMP` (`7.58 fF`) parasitics.
- **Rev 6B** concentrated the single-ended parallel Miller bank on the right behind a full-height `AVSS` P+ substrate isolation wall, rotated `RZ_0` to `R270`, and routed coaxial-shielded `VINP/VINN` out the left strictly on `M3`. Every signal net dropped in capacitance (`VCOMP -38.9%`, `VOUT -22.1%`, `VINP/N -33.5%`), `VOUT↔IN` & `VCOMP↔IN` coupling dropped to **`0.0000 fF`**, `M4` over the active core dropped to **`0.00 µm`** (only `6.00 µm` of vertical via landing pads into the MIM bank), and `PM` increased to **`81.35°`**.
- **Honest Verification Scope**: Foundry CMP Density remains `NOT RUN` (no standalone module-level density deck in the target PDK directory; to be run at full-chip integration), and the macro has not yet been silicon-measured.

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
