---
name: analog-layout-architect
description: 模拟与混合信号版图前置规划 Skill。在动笔画任何矩形之前，完成工艺核对、PDK 陷阱排雷、器件真实面积核算、关键网络寄生预算、匹配分组与双方案定量 Floorplan 评审。
---

# 模拟版图架构师（前置防爆雷规划）

**严禁跳过本阶段直接画版图。** 超过 80% 的流片爆雷（面积虚胖 5 倍、阻值被 Pcell 静默截断、数模串扰失灵、大电流地弹、匹配梯度超标）都在动笔前就已经注定。

## 强制执行步骤

### Step 1：初始化独立任务目录与冻结基线
运行脚手架建立受控工作区：
```bash
python scripts/new_layout_task.py --cell <cell_name> --pdk sky130A_public --dir work/<project_name>
```
核对并冻结：
- 原理图/网表版本（记录文件哈希或版本标识）
- 目标 `pdk_profile.json`（禁止凭经验手猜线宽/间距/方块电阻）
- 器件参数与前仿性能基准（写入 `prelayout_baseline.md`）

### Step 2：PDK 器件合规性排雷（动笔前必查！）
逐颗扫描网表中的 MOS / Resistor / MIM Cap，拦截常见流片炸弹：
1. **单段电阻超长炸弹**：检查所有电阻 `L <= pdk.devices.resistor.max_seg_l_um`（常见工艺上限为 `100 µm`）。超长电阻必须拆为偶数段蛇形电阻，否则 Layout XL 回调会直接截断或产生毫米级细针！
2. **指宽与长宽比失衡**：大宽长比功率管/开关管必须提前规划 `fingers`（如限制单指 `fw <= 10–25 µm`），避免单颗管子撑爆行高导致整片空白。
3. **体端/独立阱隔离需求**：识别所有 `Bulk != AVDD` 的 PMOS（如折叠共源共栅输入对 `stail` 或悬浮阱管），提前预留独立 N-Well 及其最小阱间距。

### Step 3：填写 5 份受控规划文档
必须完整填写任务目录下的 5 份文件（缺一不可）：
1. `layout_constraints.md`：电源域、耐压应力、电流密度、金属层分配、PAD/封装约束。
2. `critical_nets.md`：高阻点、求和点、反馈/Kelvin 采样点、大电流轨、时钟线的定量寄生预算（最大允许 `C_gnd`、`R_series`、`C_cc`）。
3. `matching_groups.md`：每组差分对/电流镜/电阻阵/电容阵的匹配模式（`2D ABBA` / `ABBA` / 统一朝向）、Dummy 连接节点、中心矩容差。
4. `prelayout_baseline.md`：冻结的前仿关键指标、工况与剩余裕量。
5. `risk_register.md`：潜在流片风险（按 `Critical / High / Medium / Low` 预判及缓解措施）。

### Step 4：真实器件面积核算、独立 CDL 规划门禁与双方案 Floorplan 评审
1. 先按真实 PCell 尺寸（而非纯 `W × L` 估算！）统计各模块**纯器件硅面积**，并通过**独立 CDL 规划门禁**固化防篡改预算：
   ```bash
   # 从权威 CDL 网表生成受控规划草稿，并绑定只读项目意图 intent.json（防止 Agent 在 plan 内私自放宽预算）
   python scripts/check_plan.py --cdl <circuit.cdl> --top <TOP_CELL> --intent <intent.json> --init --out layout_plan.json
   # 进入 Builder 前必须通过 P0–P3 全部机审门禁（器件一致性、M1/M2 优先层纪律、>=2 备选方案、二阶匹配矩与集电母线打孔分布）
   python scripts/check_plan.py --cdl <circuit.cdl> --top <TOP_CELL> --intent <intent.json> --plan layout_plan.json
   ```
   - 真实流片模拟模块的裸器件包围盒占比（`Device Footprint Ratio`）一般位于 **55%–85%**，剩余空间必须有意识地留给保护环、中心差分走线脊柱（`2–4 µm`）、数模隔离墙与宽电源轨；
   - 压缩面积的正确手段是 **3D MIM-over-Active 合法叠层** + **在空隙/隔离通道中置入本地 MOSCAP/Decap（兼做供电去耦与噪声隔离墙）**，而不是挤掉保护环硬刷 100%。
2. 强约束匹配与流片工艺基线：
   - 同一匹配阵列内的核心 MOS 统一为**相同原子单元指宽 `fw` 与沟道长 `l`**，严禁混用 0°/180° 与 90°/270° 栅极朝向；
   - 精密匹配不仅满足一阶质心对齐，还需核查**二阶空间矩（`rms_x/rms_y` 离散比与 `cov_xy` 交叉梯度的二次对称性）**，避免 1D `ABBA` 的二次梯度残差；
   - 走线默认**严格 `M1/M2` 优先**，越级上高层金属必须写明书面 `layer_exception_reason`，禁止无关信号线飞越有源匹配器件上方；
   - 垂直流向的差分核心以 **`X = 0`** 为绝对镜像轴（水平流向以 `Y = 0` 为镜像轴）；
   - 高精度电流舵阵列的全部单元与 **25%–60% 外围 Dummy** 统一采用 `R0` 零旋转朝向；
   - 长金属栅极、大电容阵列与射频核心提前规划**天线二极管（Antenna Diode）**与 **`M1B..M6B` CMP 填充阻挡层**，保持核心功能版图干净并将最终平坦化填充外挂至顶层独立 `*_DM` / `*_DODPO` 封装层。
3. 提出 **至少 2 套具有实质结构差异** 的 Floorplan（例如：紧凑中央脊柱方案 vs 线性信号流方案），定量对比：
   - 总宽、总高、总面积、Device Footprint 与 Effective Occupancy；
   - 关键敏感线长度与屏蔽方案；
   - 发热功率级与高灵敏度输入对的热隔离距离；
   - 数字区与模拟区的双腔保护环/去耦隔离墙方案；
   - 3D MIM-over-Active 叠层与本地 Decap 填缝位置。
4. 输出带实际尺寸标注的 `floorplan_review.md` 与布局草图，**等待用户明确拍板后再进入 `analog-layout-builder`**。

## 必读工程参考
- [真实流片优先级与可靠性准则](references/tapeout-rules.md)
- [共质心匹配、3D 叠层与 >90% 紧凑装箱法则](references/matching-and-density.md)
