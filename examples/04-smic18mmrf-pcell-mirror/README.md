# Example 04 · SMIC 0.18 µm RF/Analog (`smic18mmrf`) 原生 PCell 共质心电流镜

本示例演示如何基于 [profiles/smic18mmrf.json](../../profiles/smic18mmrf.json) 生成面向 **Cadence Virtuoso IC618 原生 PCell** 的 2D ABBA 共质心电流镜，完整落实流片级 0.18 µm 模拟版图规范：

- **精确 `X = 0.00 µm` 绝对对称轴**：整个匹配阵列关于 `X = 0` 精确镜像，`IREF` 与 `IOUT` 沿 `X = ±1.60 µm` 严格对称引出，`VG` 居中走中轴脊柱；
- **统一原子单元管 + 单轴栅极朝向**：8 个有源单元与 4 个两端绑地 Dummy 全部采用相同的 `smic18mmrf / n18_ckt`（`fw = 4.00 µm, l = 0.50 µm, fingers = 2`），统一 `R0` 朝向；
- **1P6M 正交分层 + 100% 多孔冗余**：`M3` 走水平阵列总线，`M4` 走竖直端口引出，信号换层全部 `>= 2` 孔、电源轨换层全部 `>= 4` 孔（原生 `M2_M1`/`M3_M2`/`M4_M3` ViaDef）；
- **全周 `PSUB` 保护环 + `M1B..M6B` CMP 填充阻挡**：显式声明覆盖匹配核心的 `FillKeepout`，避免自动金属填充引入失配寄生电容。

## 一键生成与本地六门禁验证

```bash
python examples/04-smic18mmrf-pcell-mirror/build.py
python scripts/verify_layout.py \
  --layout examples/04-smic18mmrf-pcell-mirror/out/smic18mmrf_abba_current_mirror.layout.json \
  --pdk profiles/smic18mmrf.json \
  --gds examples/04-smic18mmrf-pcell-mirror/out/smic18mmrf_abba_current_mirror.gds \
  --preview examples/04-smic18mmrf-pcell-mirror/out/layout_preview.png \
  --strict
```

## 在 Virtuoso 中实例化原生 PCell 并完成流片签核

1. 将 `backends/virtuoso/analog_lay_lib.il` 与生成的 `out/smic18mmrf_abba_current_mirror_pcell.il` 拷贝至你的 Virtuoso 工作目录（需在 `cds.lib` 中已挂载本地已授权的 `smic18mmrf` 工艺库）；
2. 运行：
   ```bash
   virtuoso -nograph -replay smic18mmrf_abba_current_mirror_pcell.il
   ```
3. 依次运行你本地授权的官方 Calibre DRC / Antenna / LVS 与 QRC PEX 后仿，将签核结果写入绑定 `layout_sha256` 的 `external_signoff.json`，即可通过 `--require-physical-signoff` 与 `--require-tapeout-ready` 校验。
