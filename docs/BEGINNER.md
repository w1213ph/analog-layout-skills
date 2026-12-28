# 零基础小白 30 分钟看懂：不爆雷的模拟版图长什么样？

你刚画完原理图、跑完前仿（SPICE / Spectre），准备把电路变成真正的芯片版图（GDSII）。
很多新手第一次用 AI 画版图，看到 **DRC = 0、LVS = Clean** 就欢呼交稿——结果一进后仿（PEX）或者真的去流片，直接翻车：**失调飙高、运放振荡、DAC 线性度崩掉、甚至通电直接开路**。

这篇文章用大白话带你 30 分钟建立正确的「流片直觉」，看懂本仓库的 **六重防爆雷门禁** 到底在保护你什么。

---

## 1. 为什么「DRC = 0 且 LVS = Clean」还远远不够流片？

想象你在造一栋精密实验室大楼：
- **DRC（设计规则检查）** 只相当于检查“砖头有没有贴太近、墙有没有太薄（建筑队能不能盖出来）”；
- **LVS（版图与原理图一致性）** 只相当于检查“房间门牌号和水电管线有没有接错房间”；
- 但是，**DRC 和 LVS 完全不管**：
  1. 你把精密天平室紧贴着电梯井和震动机房盖（**数模串扰与衬底噪声**）；
  2. 你把本该称量同一份样品的两台天平，一台放冷气口、一台放暖气片旁边（**工艺梯度与热梯度失配**）；
  3. 整栋楼的主供电线只用一根细电线 + 一颗螺丝拧着（**电迁移 EM 烧断 & 单通孔开路**）；
  4. 大楼中间空出 60% 没用的荒地，电线绕了三圈才接到设备（**面积虚胖 & 寄生电容毁掉带宽**）。

这就是为什么学术界 *BeyondDRC* 论文发现：**94.5% 过了基本 DRC/LVS 的 AI 版图，实际流片依然存在严重物理隐患**。

---

## 2. 新手必懂的 6 个核心版图概念（图解直觉）

### ① 2D ABBA 共质心（Common-Centroid）
把一对要精确匹配的管子 `A` 和 `B` 切成小块，交叉排成两行：
```text
Row 1:  [D]  [B]  [A]  [A]  [B]  [D]
Row 0:  [D]  [A]  [B]  [B]  [A]  [D]
```
- **好处**：不管晶圆从左到右变厚，还是从下到上变热，`A` 的几何中心和 `B` 的几何中心完全重合（`ΔX = 0, ΔY = 0`），一阶线性误差直接相互抵消！
- **两侧的 `[D]` 是 Dummy 虚拟管**：芯片刻蚀时，最外侧的管子受力和腐蚀速度和中间不一样（LOD / 刻蚀效应）。给左右包上接地的“替身”管子，有效管 `A/B` 看到的邻居就一模一样了。

### ② 阱边效应（WPE）与同朝向铁律
- 所有配对管必须**朝向完全一致**（不要一个正放、一个旋转 90° 或镜像翻转）；
- 所有配对 PMOS 放在同一个大 N-Well 内部，且 `A` 和 `B` 距离阱边缘的距离严格相等，避免阈值电压 $V_{th}$ 漂移。

### ③ 差分走线全镜像对称
配对管画得再好，如果 `INP` 走了 50 µm、打了 6 个孔，`INN` 走了 20 µm、打了 2 个孔，寄生差会直接毁掉共模抑制比（CMRR）和失调。本仓库的 Gate 4 会自动核算差分对的 `|ΔL|`、`ΔC`、`ΔR`、`Δvias` 和中轴对称误差！

### ④ 多孔冗余（Via Redundancy）与电迁移（EM）
- 制造中单个通孔（Via）可能因为微颗粒出现开路。**规则**：电源/地必须打阵列孔（≥ 2×2），关键模拟信号转层至少打 2 颗孔；
- 流大电流的线要按 `线宽 ≥ I_rms / J_max` 加宽，否则通电时间一长金属原子被电子吹跑（电迁移），线会直接断掉！

### ⑤ 保护环（Guard Ring）与数模硬隔离
- 模拟核心外圈包一圈闭环 `PSUB` 衬底接触环吸收杂散电流；
- 数字时钟/开关区要远离模拟区（≥ 4 µm 以上），并用 **双环/三环护城河（PSUB + NW）** 包死，且**数字护城河的电源地绝不直接并到模拟干净地**！

### ⑥ 3D 合法叠层与紧实排版（拒绝大黑洞）
- 工艺允许时（如 SKY130 的 M3/M4 MIM 电容），把 MIM 电容直接叠在安静的底层 MOS 有源区上方，能直接省下 **30%–50%** 的面积！
- 绝不能画完后留一片莫名其妙的黑色空白——我们的 Gate 3 空白黑洞雷达会自动扫描最大空白矩形并标红提醒你压缩。

---

## 3. 新手使用本仓库的标准 5 步流片流程

1. **初始化规划目录**：
   ```bash
   python scripts/new_layout_task.py --cell my_ota --pdk sky130A_public --dir work/my_ota
   ```
2. **让 AI 先规划，不准上来就盲画**：把你的网表/器件尺寸交给 AI Agent，要求它先按 `AGENTS.md` 填好 `planning/01..05_*.md` 并给出 **2 套 Floorplan 方案** 让你拍板。
3. **参数化生成双后端版图**：使用 `als/primitives.py` 和 `als/router.py` 生成网格化对齐版图，一键输出开源 `.gds` 与 Cadence `.il`。
4. **一键跑六重防爆雷门禁 + 高清审图**：
   ```bash
   python scripts/verify_layout.py --layout out/my_ota.layout.json --pdk profiles/sky130A_public.json --strict
   python scripts/render_layout.py --layout out/my_ota.layout.json --pdk profiles/sky130A_public.json --out out/layout_preview.png --overlay-diagnostics
   ```
5. **独立审计与 Foundry 最终签核**：调用 `skills/tapeout-auditor/SKILL.md` 做红队复核；开源流片接入 SKY130 Magic DRC / Netgen LVS，商业流片接入实验室 Cadence Virtuoso + Calibre / StarRC 全角后仿（详见 [VIRTUOSO_BRIDGE.md](VIRTUOSO_BRIDGE.md) 与 [TAPEOUT_QUALITY_STANDARD.md](TAPEOUT_QUALITY_STANDARD.md)）。
