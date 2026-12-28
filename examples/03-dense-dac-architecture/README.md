# Example 03 — 高密度数模混合分段 DAC 架构范式（脱敏开源 SKY130 实现）

本案例完整复现了真实竞赛/流片级高密度分段 DAC 从“松散黑洞版图”进化到 **>90% 紧实利用率、零数模串扰** 的 4 大通用架构铁律（完全脱敏，基于开源 `sky130A_public.json` 运行）：

1. **左翼 · 无缝 Dummy 填孔精密电阻阵**：将非整除数量的匹配电阻自动排成无缝矩形阵（空缺槽位用接地 Dummy 电阻填平，彻底消除视觉黑洞，同时严守 `segL <= max_seg_l` 与 CMP Fill Keepout）；
2. **中轴 · 黄金双屏蔽模拟脊柱**：差分输出 `VOUT_P / VOUT_N` 沿对称中轴完全镜像并行（`ΔL = 0.0%, ΔC = 0.0%, Δvias = 0`），两侧及正中全被 `AGND` 静默屏蔽线包夹，且与数字时钟 `CLK_DIG` 保持 **0 Crossover**；
3. **右下 · 紧凑模拟核心 + 3D MIM 基准去耦**：2D ABBA 匹配 PMOS 缓冲级（共享对称 N-Well，`ΔWPE = 0`），上方合法叠加 3D MIM 去耦电容阵；
4. **右上 · 三重护城河隔离数字区**：数字开关译码区与所有模拟有源区严格隔离 `≥ 4.5 µm`，并由专属 **PSUB + NW 三重护城河** 包死，其电源地 `DVDD/DVSS` 与模拟 `AVDD/AGND` 物理完全分离。

```bash
python examples/03-dense-dac-architecture/build.py
```
