---
name: analog-layout-builder
description: 网格化参数原语与无冲突层次布线 Skill。在 Floorplan 获批后，通过 Python IR 引擎生成双后端版图（开源二进制 GDSII + Cadence Virtuoso SKILL），确保零短路、零间距违例、自动多孔冗余与高面积利用率。
---

# 模拟版图构建师（参数化生成与层次布线）

## 核心原则：写生成器，不手写散乱坐标

吸收 *The Code Behind the Layout* (`arXiv:2610.38426`) 与 `LAYGO2` 的结论：LLM 直接输出大量裸矩形坐标极易出错且难以迭代；必须始终通过 `als/` 的**网格化原语与结构化 IR** 构建版图：

```python
from als.pdk import load_pdk
from als.ir import LayoutCell, InterfaceContract, ChainSymmetrySpec, DifferentialPairSpec, CriticalNetBudget
from als.primitives import (
    add_mos_unit,                  # 支持 double_sided_gate=True（4x 降栅阻 Rg）与 device_role 标注
    place_abba_pair,               # 1:1 2D ABBA 共质心
    place_common_centroid_ratio,   # 任意比例 1:N 共质心（1:8 九宫格 / 1:4 / 1:2:4）
    place_binary_cap_array,        # 二进制可编程 MIM 阵 + 固定工作边单元 + 外围短接 Dummy + FillKeepout
    place_double_guard_ring,       # 可复用双保护环 + 可选 DNW 隔离
    place_guard_ring,
    place_mim_array,               # 支持 over_active=True（取决于目标工艺是否允许叠层）
    place_resistor_array,          # 支持 add_side_dummies=True
)
from als.router import add_wire_h, add_wire_v, add_power_rail, add_shielded_trunk_h, add_shielded_trunk_v, connect_taps_to_h_trunk
```

## 必须遵守的构建纪律

1. **统一制造网格对齐与原子单元量化**：所有坐标经 `pdk.snap(val)` 对齐至 `mfg_grid_um`；同一匹配组内统一原子单元指宽 `fw` 与沟道长 `l`，严禁混用 0°/180° 与 90°/270° 栅极朝向。
2. **先签 `InterfaceContract` 与 `ChainSymmetrySpec`**：父子模块相邻边先声明引脚坐标/层/宽/节距与排列顺序（支持刻意反相排布消灭交叉线）；跨级通道共享统一对称轴（`X=0` 或 `Y=0`）。
3. **严格奇偶正交分层 + 逐段镜像差分**：
   - 叶单元内部：`M1`（器件源漏/保护环）+ `M2`/`M3` 正交互联；
   - 宏模块总装：`M3`/`M4` 正交跨单元总线，差分对必须保证层序列、段数/转角与线宽轮廓完全镜像；
   - 顶层厚金属（如 `M6`）：专留给 RF 主路、电感与宽电源干线；MIM 上极板必须伸出下极板边界后再降层换孔。
4. **近乎 100% 多孔冗余（零单孔）**：
   - 电源/地与大电流支路使用 `add_via_stack(..., role="power", min_cuts=4)` 及以上（大总线 `2×3`/`4×4`+）；
   - 信号与关键偏置默认 `>= 2` 孔（`1×2` 或 `2×2`），消灭孤立单孔；
   - 敏感 RF/高阻/匹配阵显式添加 `FillKeepout`（如 `M1B..M6B`），并保留本地 Decap 填缝与天线二极管位置。
5. **双后端同步输出（一套代码，两套交付）**：
   - **开源轨**：`write_gds(cell, pdk, "out/cell.gds")` 生成标准二进制 GDSII；
   - **商业 Virtuoso 轨**：`emit_virtuoso_skill(cell, pdk, "out/cell_pcell.il", mode="pcell")` 生成调用原生 PDK PCell（如 `smic18mmrf/n18_ckt`, `mim2_ckt`）与原生 ViaDef 的 SKILL 脚本（自动校验括号平衡）。
6. **增量验收**：每完成一个叶单元或子模块立即运行 `verify_layout.py --strict` 并目视查看渲染图，全部 0 违例后再向上总装。

## 必读避坑手册
- [无冲突自动布线与 Virtuoso/SKILL 避坑指南](references/routing-and-pdk-traps.md)
