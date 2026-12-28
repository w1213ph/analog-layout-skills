---
name: analog-layout-builder
description: 网格化参数原语与无冲突层次布线 Skill。在 Floorplan 获批后，通过 Python IR 引擎生成双后端版图（开源二进制 GDSII + Cadence Virtuoso SKILL），确保零短路、零间距违例、自动多孔冗余与高面积利用率。
---

# 模拟版图构建师（参数化生成与层次布线）

## 核心原则：写生成器，不手写散乱坐标

吸收 *The Code Behind the Layout* (`arXiv:2610.38426`) 与 `LAYGO2` 的结论：LLM 直接输出大量裸矩形坐标极易出错且难以迭代；必须始终通过 `als/` 的**网格化原语与结构化 IR** 构建版图：

```python
from als.pdk import load_pdk
from als.ir import LayoutCell, NetSpec, MatchingGroupSpec
from als.primitives import place_abba_pair, place_guard_ring, place_mim_array, place_resistor_array
from als.router import route_leaf_m2_m3, route_macro_m4_m5
```

## 必须遵守的构建纪律

1. **统一制造网格对齐**：所有坐标必须经 `pdk.snap(val)` 对齐至 `mfg_grid_um`（如 `0.005 µm`），杜绝 off-grid DRC 报错。
2. **明确层次金属分工**（绝不跨层打架）：
   - 叶单元内部：`M1`（器件源漏/保护环）+ `M2`（水平主线）+ `M3`（垂直连接）；
   - 宏模块总装：`M4`（水平跨单元总线，自动避让子模块端口 `Y` 坐标）+ `M5`（垂直总线或极窄边栏）；
   - 顶层芯片：`TM1` / 顶层厚金属用于大电流 `VDD/GND` 环与受屏蔽的模拟黄金脊柱。
3. **强制多孔冗余**：
   - 电源/地与大电流支路必须使用 `add_via_array(..., min_cuts=pdk.reliability["min_vias_power"])`（默认 ≥ 2×2）；
   - 关键模拟信号转层默认至少 2 孔冗余（`min_vias_signal_critical`），彻底杜绝 BeyondDRC 93.8% 的单孔失效问题。
4. **双后端同步输出（一套代码，两套交付）**：
   - **开源轨**：`write_gds(cell, pdk, "out/cell.gds")` 生成标准二进制 GDSII（支持 KLayout 查看与 Magic DRC / Netgen LVS）；
   - **Virtuoso 轨**：`emit_virtuoso_skill(cell, pdk, "out/cell.il")` 生成依赖通用 `backends/virtuoso/analog_lay_lib.il` 的原生 SKILL 脚本（自动校验括号平衡，防止 Virtuoso 挂起！）。
5. **增量验收**：每画完一个叶单元立即运行 `verify_layout.py`，全部 `0` 违例后再向上总装。

## 必读避坑手册
- [无冲突自动布线与 Virtuoso/SKILL 避坑指南](references/routing-and-pdk-traps.md)
