# Analog Layout Skills

**AI-assisted analog and mixed-signal IC layout generation, verification, and design review.**

面向模拟与混合信号集成电路的 AI 辅助版图设计框架，专为**懂模拟电路、画过基础版图的研究生**打造：让你像一名**电路设计负责人（Circuit Design Lead）**一样拍板性能预算、层次接口与物理隔离，将参数化版图生成、原生 Virtuoso PCell 实例化与六重确定性体检交给 Agent 执行。

项目提供开源 **SKY130A** 示例与 **SMIC 0.18 µm RF/Analog (`smic18mmrf`)** 脱敏工程框架（含原生 PCell 映射、1P6M 正交分层规范、父子接口引脚契约与本地签核接入模板）。**内置检查用于版图设计阶段的快速风险筛查（`INTERNAL_CHECK_PASS`），不能替代目标工艺的独立 Foundry 物理验证（DRC / LVS / ERC / Antenna / Density）与分布式 PEX 全角后仿真。**

> 首次上手推荐先读 **[电路设计负责人实战手册（docs/DESIGN_LEAD_PLAYBOOK.md）](docs/DESIGN_LEAD_PLAYBOOK.md)**：凝练自工程实践的 27 条黄金工程律（含紧实度 U 型甜点区与顶层金属使用纪律）、负责人 5 项决策清单与按电路类型（OTA / Bandgap / LDO / SAR & Flash ADC / R-2R & PGA / DAC / RF / SoC）的保性能闭环指南。

---

## 核心架构

本仓库通过**统一版图中间表示（Layout IR）**将 AI Agent 的工程决策（匹配拓扑、器件折叠、隔离分区、敏感度预算与 Floorplan 取舍）与底层确定性几何计算解耦：

```text
原理图 / 网表 / 前仿敏感度
   └─▶ analog-layout-architect   约束提取、器件面积核算、双方案 Floorplan 评审
         └─▶ analog-layout-builder   网格化参数原语 + 层次化正交/对称/屏蔽布线 ──▶ 统一版图 IR (JSON)
               ├─▶ Python GDSII 导出器（零外部重型依赖，支持 KLayout / Magic / Netgen）
               ├─▶ Cadence Virtuoso SKILL 后端（支持 flat 几何与商业 PDK 原生 PCell 实例化）
               └─▶ analog-layout-verifier    6 项内部门禁 + 3 层签核状态机 + 哈希绑定
                     └─▶ tapeout-auditor     独立红队审查 + 外部 Foundry DRC/LVS/PEX 闭环
```

---

## 三层工程成熟度边界与四档签核状态机

为避免将“纯软件内部预检通过”与“真实工艺物理签核/后仿达标”混为一谈，本仓库严格区分以下三层工程成熟度：

| 成熟度层级 | 覆盖范围 | 当前最高验证级别 | 明确声明的局限性 |
|---|---|---|---|
| **Tier 1 · 专用与通用引擎商业工艺闭环** | ① Example 06 专用 Rev 6B 与**通用自动综合引擎**同条件 44 器件两级 Miller OTA 对比；② 盲测 5-T OTA (`OTA5`)；③ 盲测 0.25 µm StrongARM 动态锁存比较器；④ 原生 `smic18mmrf` 7 类基础原语标定 | `PHYSICAL_VERIFICATION_PASS` + Spectre xRC PVT / 1000 次配对 MC / 瞬态后仿对比（OTA5 & Miller OTA：Calibre 模块 DRC `407/407 = 0`、ANT `15/15 = 0`、ERC `8/8 = 0`、LVS `CORRECT`；StrongARM：`406/407`、ANT `15/15 = 0`、ERC `8/8 = 0`、LVS `CORRECT`） | Foundry 整芯片级 CMP Density (`BD_1`/`BD_2a`) 为 `NOT RUN`；StrongARM 仍余 1 条 `V2_2` 间距与 `-3.18 mV` 动态失调；尚未投片进行硅后实测 |
| **Tier 2 · 零硬编码首版自动综合与盲测泛化** | `Engine 3 → 4 → 5 → Physical Audit → Engine 1/2`（含 4 组常规基准 + 5 拓扑全新陌生盲测套件：`Telescopic OTA` / `Folded-Cascode OTA` / `Fully-Diff 2-Stage CMFB OTA` / `Beta Multiplier` / `Double-Tail Comparator`） | `INTERNAL_CHECK_PASS` + `PHYSICAL_ROUTING_PASS`（5 拓扑全新盲测：冻结基线 `0/5` → 通用修复后 **`4/5 (80%)`** 全通过、`5/5` 零 DRC/短开路） | 离线预检阶段 EM/IR 使用估算电流（`current_source="ESTIMATED"`）；`Double-Tail Comparator` 内部级间差分 `N_FN/N_FP` 仍余 `9.4%` 线长失配待继续优化 |
| **Tier 3 · 开源与工程模板** | Examples 01–05（SKY130A 与 SMIC18MMRF 参数化示范） | `INTERNAL_CHECK_PASS` | 面向教学与架构示范，未接入完整商业流片签核 |

所有验证报告（`signoff_report.json` / `signoff_report.md`）绑定 `layout_sha256`、`gds_sha256` 与 `preview_sha256` 指纹，并将结果明确分为四档：

| 状态级别 | 含义 | 命令行门禁标志 |
|---|---|---|
| `FAIL` | 任意内部门禁失败，或存在过期/被篡改的产物与外部签核记录 | — |
| `INTERNAL_CHECK_PASS` | 内置几何 DRC、Union-Find 几何连通提取、密度/空洞分析、7 项物理风险预筛、寄生/耦合估算及产物绑定全部通过；外部 Foundry 签核尚未完成 | `--strict` |
| `PHYSICAL_VERIFICATION_PASS` | `INTERNAL_CHECK_PASS` + 已导入与当前 SHA-256 一致的外部 Foundry DRC & LVS `PASS` 记录 | `--require-physical-signoff` |
| `TAPEOUT_READY` | `PHYSICAL_VERIFICATION_PASS` + 外部 ERC/Antenna/Density、分布式 PEX 全角后仿、独立视觉审查与人工签字全部关闭 | `--require-tapeout-ready` |

> **学术背景说明**：*BeyondDRC*（`arXiv:2612.35410`，清华/ETH）对 30 个 SKY130A 模拟电路的 270 次 Agent 实验表明，尽管前沿模型的基础验证通过率达 86.7%–100%，在通过基础验证的 Agent 版图中仍有 **94.5%** 在至少一项物理压力测试（通孔冗余、电迁移、衬底耦合、工艺梯度、阱边效应）上落后于人工专家（即使排除通孔冗余，仍有 45.9% 在其余四项中至少一项落后）。本仓库的 Gate 4 将上述物理特征与差分走线对称、热源对称、天线长线风险转化为版图构建期的确定性规则预筛，用于在进入耗时 PEX / 电气压力仿真前尽早暴露问题。

---

## 快速开始（Python 3.9+，无需 Cadence 即可运行开源示例）

```bash
git clone https://github.com/w1213ph/analog-layout-skills.git
cd analog-layout-skills

# 1. 入门示例：SKY130 2D ABBA 共质心电流镜（输出 GDS + Flat/PCell SKILL + 诊断图 + 验证报告）
python examples/01-sky130-current-mirror/build.py

# 2. 进阶示例：SKY130 全对称 Folded-Cascode OTA（共享 N-Well + 3D MIM-over-Active + 屏蔽高阻节点）
python examples/02-sky130-folded-ota/build.py

# 3. 混合信号示例：高密度分段 DAC 架构（Dummy 填孔电阻阵 + 屏蔽差分通道 + 隔离数字区）
python examples/03-dense-dac-architecture/build.py

# 4. SMIC 0.18 µm RF/Analog 示例：原生 PCell 2D ABBA 电流镜（精确 X=0 对称轴 + 2×2 多孔 + M1B..M6B 阻挡）
python examples/04-smic18mmrf-pcell-mirror/build.py

# 5. SMIC 0.18 µm 负责人全对称翼式示范宏：中央 1:8 共质心 + 双端栅差分 + 齐平 Decap，左右镜像 MIM 翼 + 双 InterfaceContract + 双保护环/DNW + 3 视图渲染
python examples/05-smic18mmrf-design-lead-analog-macro/build.py

# 6. SMIC 0.18 µm 紧实跨实例源漏共享两级 Miller OTA 端到端闭环基准（44/44 精确对账 / 跨实例 S/D 共享 + 2×4 共质心差分 + ABBA 有源负载 + rpposab + 双翼 4×MIM）
python examples/06-smic18mmrf-two-stage-miller-ota/build.py

# 7. 零硬编码首版自动综合（Engine 3 拓扑识别 → Engine 4 Top-K 软模块搜索 → Engine 5 双阶段 PathFinder 详布 → 无标签物理审计与闭环 Engine 1/2）
python scripts/auto_synthesize.py --cdl examples/06-smic18mmrf-two-stage-miller-ota/out/smic18mmrf_miller_ota.cdl --top smic18mmrf_miller_ota --pdk profiles/smic18mmrf.json --out out/auto_synth_ota

# 8. 运行 127 项全量回归测试（含 Engine 1/2/3/4/5、Stage A 可信度加固、Stage C/D Foundry OA 标定、Stage E/F 陌生电路泛化、无标签物理连通审计与 7 维评分区分度回归）
python -m unittest discover -s tests -v

# 9. 工程模式端到端联合验收（强制绑定 CDL <-> intent.json <-> plan.json <-> Layout IR <-> GDS）
python scripts/verify_project.py --source <source.cdl> --top <TOP> --intent <intent.json> --plan layout_plan.json --layout <cell>.layout.json --gds <cell>.gds --pdk profiles/smic18mmrf.json --mode engineering

# 10. 独立专项审计命令行（零 Cadence 依赖即可运行）
python scripts/check_plan.py --init --cdl <source.cdl> --top <TOP> --out layout_plan.json
python scripts/diff_gds.py --old <base.gds> --new <cand.gds> --top <TOP> --freeze 61/0 --allow-window 63/0@0,0,20,20
python scripts/audit_pex_caps.py --old <base.csv> --new <cand.csv> --pair VIP VIN --out out/pex_audit
python scripts/run_virtuoso_signoff.py build-ledger --layout <cell>.layout.json --top <TOP> --drc-sum drc.sum --lvs-rep lvs.rep --ant-sum ant.sum --erc-sum erc.rep --out external_signoff.json
```

### 端到端示例渲染与内置几何检查指标（SKY130A + SMIC18MMRF）

> 说明：面积指标明确区分 **Active Area Ratio**（原始 `DIFF+TAP+POLY+MIM` 面积比）、**Device Footprint Ratio**（原始器件与保护环包围盒占比）、**Effective Occupancy**（考虑合理布线预留后的有效占用率）以及 **Device-Only Void**（完全忽略金属走线、防止细长走线切分并掩盖真实器件大空洞的裸器件空洞率；自动综合报告同时按用途拆分为器件区/电源隔离通道/布线通道/真实未利用空洞）。渲染器支持 `clean`（纯几何无遮挡）、`engineering`（引脚与模块名）与 `diagnostic`（对称轴/空洞/违规叠加）三视图，并按目标 PDK 真实层名（如 `smic18mmrf` 的 `DNW / NW / AA / GT / M1..M6 / MIM`，不泄露 `LI1`）生成图例。

| 示例 | 工艺 | 尺寸 (µm) | Active Area | Device Footprint | Effective Occupancy | Largest Void | 验证级别（内部预检） |
|---|---|---|---:|---:|---:|---:|---|
| 01 · 2D ABBA 电流镜 | `sky130A` | `20.63 × 10.67` | 66.0% | 76.8% | 100.0% | 0.0% | `INTERNAL_CHECK_PASS` |
| 02 · Folded-Cascode OTA | `sky130A` | `22.03 × 32.95` | 61.8% | 67.7% | 98.6% | 0.4% (`DevVoid 5.4%`) | `INTERNAL_CHECK_PASS` |
| 03 · 混合信号分段 DAC 架构 | `sky130A` | `46.46 × 23.56` | 55.0% | 57.7% | 88.3% | 6.0% (`DevVoid 14.2%`) | `INTERNAL_CHECK_PASS` |
| 04 · 原生 PCell 2D ABBA 电流镜 | `smic18mmrf` | `22.99 × 14.45` | 65.9% | 76.6% | 100.0% | 0.0% | `INTERNAL_CHECK_PASS` |
| 05 · 全对称翼式示范宏（1:8 + DSG + 镜像 MIM 翼 + DNW） | `smic18mmrf` | `62.91 × 40.96` | 44.8% | 64.0% | 97.9% | 0.4% (`DevVoid 4.2%`) | `INTERNAL_CHECK_PASS` |
| 06 · 紧实源漏共享两级 Miller OTA 端到端基准（44/44 对账 / 30 处 S/D 共享 + 2×4 Quad + Rz + 4×MIM） | `smic18mmrf` | `73.40 × 61.07` | 47.1% | 52.3% | 86.6% | 2.4% (`DevVoid 12.3%`) | `INTERNAL_CHECK_PASS`（原生 PCell Rev 5 尺寸 `47.66 × 62.62 µm` `-40.4%`，推荐主版 Rev 6B Calibre 验证尺寸 `59.13 × 69.12 µm` 达 `PHYSICAL_VERIFICATION_PASS` + xRC 后仿对比） |

| 01 · SKY130 2D ABBA 电流镜 | 02 · SKY130 Folded-Cascode OTA |
|---|---|
| ![SKY130 2D ABBA Current Mirror](docs/images/01_current_mirror.png) | ![SKY130 Folded-Cascode OTA](docs/images/02_folded_ota.png) |

| 03 · SKY130 混合信号分段 DAC 架构 | 04 · SMIC18MMRF 原生 PCell 电流镜 (`X=0` + `M1B..M6B`) |
|---|---|
| ![SKY130 Dense Mixed-Signal DAC Architecture](docs/images/03_dense_dac_arch.png) | ![SMIC18MMRF Native PCell Mirror](docs/images/04_smic18mmrf_mirror.png) |

**05 · SMIC18MMRF 全对称翼式示范宏（左翼 `PROG_MIM_P` ↔ 中央 `X=0` 核：1:8 共质心 + 双端栅差分 + 齐平本地 Decap ↔ 右翼镜像 `PROG_MIM_N` / 双 `InterfaceContract` / MIM 下方零 `M1` 穿越 / `X=0` 中心对称 `VCM` T 型馈入 / 11.3 µm 偏置-输出隔离 / 外周双保护环 + DNW）**

| 诊断工程视图（Diagnostic View） | 纯净无遮挡视图（Clean View） |
|---|---|
| ![SMIC18MMRF Design-Lead Hierarchical Macro](docs/images/05_smic18mmrf_design_lead_macro.png) | ![SMIC18MMRF Design-Lead Clean View](docs/images/05_smic18mmrf_design_lead_clean.png) |

**06 · SMIC18MMRF 紧实源漏共享两级 Miller OTA（Foundry-Verified and Post-Layout Simulated 基准：1.8 V / 20 µA / 2 pF，全 5 行跨实例 S/D 共享 + 2×4 共质心输入对 + 1:2:6 偏置 + 零 LOD 成对共享负载 + `rpposab_ckt` + 4×`mim2_ckt`；经 Rev 3 → Rev 5 → Rev 6A → Rev 6B 四轮真机闭环迭代，推荐主版 Rev 6B 采用单侧集中 `2×2` MIM + 核/电容垂直衬底隔离墙 + 左侧同轴 `M3` 输入，实现有源核上方 `0 µm` `M4` 走线（`-98.2%`）、`AVDD/AVSS` 压降直降 `-54%/-56%`、高阻 `VCOMP` 寄生再降 `-38.9%` 至 `4.97 fF`、`VOUT` `-22.1%` 至 `20.22 fF`、`VOUT↔VINP/N` 寄生耦合降至 xRC 提取阈值以下（报告 `0.0000 fF`），Foundry DRC `407/407` / ANT `15/15` / ERC `8/8` / LVS `CORRECT`，`TT_27` `Av0 = 81.86 dB` / `PM = 81.35°`，同种子 `1000` 次配对 MC `Vos = +0.060 ± 1.723 mV`；注：Foundry CMP Density 为 `NOT RUN`，尚未投片进行硅后实测）**

![SMIC18MMRF Two-Stage Miller OTA Closed-Loop Benchmark](docs/images/06_smic18mmrf_miller_ota.png)

---

## 零硬编码正向综合引擎（Engines 3 → 4 → 5 + 无标签物理审计 + 闭环 Engines 1 & 2）

针对“面对陌生模拟电路（如 Bandgap、LDO、StrongARM 动态锁存比较器、Cascode OTA）时首版版图容易出现细高塔状长宽比、局部大黑区、缺乏匹配/隔离或假布通”的核心痛点，仓库内置了**完全不依赖电路名或器件名硬编码**的通用正向综合流水线（已通过 100% 混淆网名/器件名/网表行序洗牌对抗测试与未见过的 StrongARM 盲测）：

- **统一器件语义层（`als/device_semantics.py`）**：作为 CDL 网表、Engine 3、自动综合器与验证器的唯一参数真值源，统一解析 MOS（`w/l/nf/m`）、BJT（`m/area`，支持任意非对称比例而不硬编码 3×3）、电阻（`w/l/segments/m` 显式单位拆分，禁止错把并联合并为串联）与 MIM 电容（按 `smic18mmrf` 真实标定规范将 `M6` 离极板引出后再逐层降至 `M3`）；
- **Engine 3（`als/engines/topology_analyzer.py`）**：纯图论 SPICE/CDL 拓扑与电路物理机理识别（参考 ALIGN 图提取与 MAGICAL S3DET 2-hop WL 同构着色），在 100% 混淆网名/器件名下仍能自动识别差分对、交叉耦合正反馈锁存（`regen`）、时钟/复位开关组（`switch_bank` 与纯图论 `clock` 检出）、尾开关（`TAIL`）、零 LOD 有源负载、任意比例电流镜、全局 `fanout==2` 无触孔安全 Cascode、折叠电阻/BJT 阵、区分单端集中 vs 差分双翼电容、剥离启动/辅助支路（禁止辅助块反向施加高阻引力），并自动生成模块级物理亲和边（`REGEN_FEEDBACK_LOOP` / `COMPENSATION_LOOP` / `PRECISION_SENSE_LOOP` / `HIGH_Z_CASCADE`）与噪声施扰-受害对（`AggressorVictimPair`）；
- **Engine 4（`als/engines/floorplan_solver.py`）**：物理协同 2D 软模块 Shape Curve 搜索 + 跨阱亲和缝引力（使强耦合 NMOS/PMOS 锁存对面对面贴合阱缝、单端 Miller 补偿与双翼公平竞争、PTAT 精密电阻直面 BJT 阵）+ L 型角落辅助嵌入，并行生成 3 个结构化家族，**全量执行布线与无标签物理审计，并支持“布线寄生/耦合瓶颈 → 重构 Floorplan”闭环迭代（`routing_feedback_loop`）**；
- **Engine 5（`als/engines/analog_router.py`）**：带保护环内缩约束与 2-Pass 发射机制（Pass 1 主干网格 → Pass 2 底层优先冲突感知端子抬升与 Chebyshev $L_\infty$ 方垫隔离 → Pass 3 逐连通分量核验的真实接地伴随屏蔽）的 3D 正交 PathFinder A\* 详布器，支持**净网感知无源阵上空禁飞区（消除精密电阻/BJT/MIM 上空无关 `M2–M4` 飞越）**、同层并行强排斥 vs 跨层正交轻排斥的施扰-受害隔离、单端时钟沿对称中轴布线（等共模馈通）以及 `ABBA` 锁存 Level-1 精确镜像交联带；
- **独立无标签物理审计与 7 维连续工程质量评分（`als/engines/physical_audit.py` & `als/verifier.py`）**：将**二值硬门禁（`FAIL / INTERNAL_CHECK_PASS / PHYSICAL_VERIFICATION_PASS / TAPEOUT_READY`）**与**7 维连续加权工程质量评分（`0–100`，拒绝 `100/100` 虚高）**严格解耦——7 维权重为：关键网寄生与预算裕量 `25%`、匹配与差分对称 `20%`、隔离与耦合（含无源飞越与局部 BJT 保护环）`15%`、布线复杂度与高层金属占比 `15%`、供电与衬底（估算电流封顶 `8.5/10`）`10%`、真实 `DevFP / DevVoid / AR` 面积效率 `10%`、端口工程规范（差分等高与时钟居中）`5%`；所有渲染图标题栏均明示 `IntDRC: 0 | Calibre/PEX: NOT RUN` 边界。

> **状态声明（Tier 2）**：下表 4 组零硬编码自动综合结果均通过 `PHYSICAL_ROUTING_PASS`、`paud = PASS`、Engine 1/2 及独立 `verify_layout.py --strict`（`INTERNAL_CHECK_PASS`，内部 DRC `0`），同时以 **7 维连续工程质量分（`Quality`）**诚实暴露当前剩余短板（例如 StrongARM 的 `DevFP=42.1%` 与 `M4` 占比、估算电流 `HEURISTIC` 封顶以及尚未执行全电路商业 Calibre DRC/LVS/xRC 后仿闭环）。

| 自动综合基准（零硬编码首版直出） | 胜出架构 & 尺寸 (`AR`) | `DevFP` / `EffOcc` / `DevVoid` | 物理布线审计 & `M1–M3` | Engine 1（栅指 / 共享） | Engine 2（估算 `IR` / `EM`） | `verify_layout --strict` & 7 维 `Quality` |
|---|---|---:|---|---|---|---|
| **Ex06 Miller OTA CDL** | `CAND_B` · `62.31 × 52.89 µm` (`1.18`) | `58.5%` / `85.9%` / `8.9%` | `PASS` · `81.6%`（`0%` 无源飞越，左进右下出） | `PASS`（`78` 指 / `19` 处共享） | `PASS`（`1.85 mV` / `41.8%`） | `INTERNAL_CHECK_PASS` · **`68.5/100`** |
| **CMOS Bandgap（24 单元电阻 + 1:8 BJT + 启动）** | `CAND_B` · `65.29 × 54.25 µm` (`1.20`) | `67.4%` / `96.1%` / `5.7%` | `PASS` · `91.7%`（`0.4%` 飞越 + 本地 BJT 保护环） | `PASS`（`52` 指 / `11` 处共享） | `PASS`（`1.69 mV` / `34.5%`） | `INTERNAL_CHECK_PASS` · **`76.2/100`** |
| **Analog LDO（大宽 Pass-FET + 运放 + 分压）** | `CAND_B` · `49.91 × 43.19 µm` (`1.16`) | `55.1%` / `88.3%` / `7.1%` | `PASS` · `81.3%`（`1.3%` 飞越，零悬空屏蔽） | `PASS`（`86` 指 / `13` 处共享） | `PASS`（`1.85 mV` / `34.5%`） | `INTERNAL_CHECK_PASS` · **`67.6/100`** |
| **盲测 · StrongARM 动态锁存比较器** | `CAND_A` · `24.60 × 35.04 µm` (`0.70`) | `42.1%` / `92.8%` / `11.0%` | `PASS` · `50.1%`（`VOUT` 精确镜像 `ΔL=0%`，`CLK` 居中轴） | `PASS`（`56` 指 / `3` 处共享） | `PASS`（`0.59 mV` / `27.8%`） | `INTERNAL_CHECK_PASS` · **`69.2/100`** |

| 自动综合 · Ex06 Miller OTA (`CAND_B`, `Quality 68.5`) | 自动综合 · CMOS Bandgap (`CAND_B`, `Quality 76.2`) |
|---|---|
| ![Auto-Synthesized Miller OTA](docs/images/auto_synth_ota.png) | ![Auto-Synthesized CMOS Bandgap](docs/images/auto_synth_bandgap.png) |

| 自动综合 · Analog LDO (`CAND_B`, `Quality 67.6`) | 盲测自动综合 · StrongARM 比较器 (`CAND_A`, `Quality 69.2`) |
|---|---|
| ![Auto-Synthesized Analog LDO](docs/images/auto_synth_ldo.png) | ![Auto-Synthesized StrongARM Latch Comparator](docs/images/auto_synth_strongarm.png) |

### 通用自动综合引擎真机商业工艺闭环（Stages C–E）与 5 拓扑全新盲测（Stage F）

为直接验证“通用零硬编码引擎是否真能端到端跑通商业 Foundry 流程，而不仅停留在 Python 抽象几何中”，我们在真实 **Virtuoso IC618 + `smic18mmrf` OA + Mentor Calibre DRC/ANT/ERC/LVS/xRC (`R+C+CC`) + Cadence Spectre** 上完成了三组独立电路的端到端闭环，并对 5 个全新未见拓扑做了冻结与通用修复对照盲测：

| 阶段 & 实证电路 | 原生 OA 实例化 & 尺寸 | Calibre 物理签核（模块级 407 规则） | Calibre xRC + Spectre 前后仿对比 | 诚实记录的当前剩余短板 |
|---|---|---|---|---|
| **Stage C · 盲测 5-T OTA (`OTA5`)** | `20/20` 原生 PCell，`21.12 × 40.99 µm` (`0.000 µm` 落点误差) | DRC `407/407 = 0` · ANT `15/15 = 0` · ERC `8/8 = 0` · **LVS `CORRECT`** | `Av0: 38.37 → 38.18 dB (-0.19 dB)` · `UGB: 85.52 → 84.37 MHz (-1.34%)` · `PM: 85.49° → 85.52°` · `CMRR@1kHz: 64.70 → 64.44 dB` | 仅做 `TT_27` 单角验证，未跑 CMP Density |
| **Stage D · 44 器件 Miller OTA（通用引擎 vs 专用 Rev 6B 同条件对决）** | `44/44` 混合原生 PCell（MOS+R+MIM），`54.78 × 79.89 µm` (`+7.1%` vs Rev 6B) | DRC `407/407 = 0` · ANT `15/15 = 0` · ERC `8/8 = 0` · **LVS `CORRECT`** | `Av0: 81.84 vs 81.86 dB` · `UGB: 42.51 vs 42.20 MHz` · `PM: 80.57° vs 81.35°` · `CMRR@1MHz: 83.26 vs 81.43 dB` · 5-Corner PVT `5/5 PASS` · 同种子 `1000` 次配对 MC `σ_Vos: 1.742 vs 1.723 mV` | `AVSS` 峰值压降 `706.8 µV`（Rev 6B 为 `160.6 µV`），`VINP↔VOUT` 耦合 `0.079 fF`（Rev 6B 为 `0.000 fF`） |
| **Stage E · 0.25 µm StrongARM 动态锁存比较器** | `30/30` 原生短沟道 PCell，`25.02 × 43.89 µm` (`0.000 µm` 落点误差) | DRC `406/407`（仅余 1 条 `V2_2`）· ANT `15/15 = 0` · ERC `8/8 = 0` · **LVS `CORRECT`** | `N_DP/N_DN` 积分节点电容匹配 **`0.40%`**（`10.862 vs 10.905 fF`），`CLK↔VINP/N` 失配仅 `6.9 aF`，`±5 mV` 瞬态双边均正确轨到轨判决（`355.2 / 435.3 ps`） | 仍余 1 条 `V2_2` 与 `-3.184 mV` 系统动态失调（由 `VOUTN/VOUTP` `1.56%` 电容差与锁存支路阻性差引起） |
| **Stage F · 5 拓扑全新盲测套件（离线严格门禁）** | `Telescopic OTA` / `Folded-Cascode OTA` / `Fully-Diff 2-Stage CMFB` / `Beta Multiplier` / `Double-Tail Comp` | 冻结 `8179776` 基线 **`0/5 (0%)`** → 修复 4 项纯通用缺陷后 **`4/5 (80%)` `INTERNAL_CHECK_PASS`**（`5/5` `PAUD=PASS` 零 DRC/短开路） | 通过项：`Telescopic` (`Q=84.4, M1-3=94.0%`)、`Folded-Cascode` (`Q=83.0, M1-3=91.6%`)、`FDIFF-CMFB` (`Q=66.8, M1-3=84.2%`)、`Beta-Mult` (`Q=81.6, M1-3=100%`) | `Double-Tail Comp` 已实现 `PAUD=PASS` 与 `VOUT` 全对称，但内部级间 `N_FN/N_FP` 仍余 `9.4%` 线长失配 |

---

## 商业 PDK 与 Cadence Virtuoso 原生 PCell 适配

针对高校与企业实验室的商业工艺（如 180 nm RF / 模拟 / BCD 工艺），仅靠静态层号映射无法覆盖真实的 PCell 语义、识别层、高压孤岛与 Foundry 验证规则。本仓库采用 **原生 Foundry PCell + SKILL 确定性互联 + 外部 Calibre/PEX 签核闭环** 路线：

- **器件层**：通过 `emit_virtuoso_skill(..., mode="pcell")` 与 `backends/virtuoso/analog_lay_lib.il` 中的 `als_pcell_inst()`（底层调用 `dbCreateParamInstByMasterName`）直接实例化目标 PDK 的原生 MOS / RF MOS / 电阻 / MIM / 电感 PCell；
- **互联与通孔**：金属布线、保护环补强、屏蔽通道、原生 `techFindViaDefByName` 通孔阵与顶层端口由确定性 SKILL 生成；
- **前仿敏感度闭环**：`als/sensitivity.py` 与 `scripts/budget_from_sensitivity.py` 支持导入前仿节点寄生敏感度（$\partial M_i / \partial P_j$），自动生成分网络 `R / C / C_coup` 预算并在 PEX 后仿完成后对比指标退化；
- **SMIC 0.18 µm RF/Analog (`smic18mmrf`) 开箱适配**：仓库内置脱敏后的 [profiles/smic18mmrf.json](profiles/smic18mmrf.json)、完整工程手册 [docs/SMIC18MMRF_GUIDE.md](docs/SMIC18MMRF_GUIDE.md) 及端到端原生 PCell 示例 [examples/04-smic18mmrf-pcell-mirror/](examples/04-smic18mmrf-pcell-mirror/)；
- **NDA 保密边界**：公开仓库不含任何受 NDA 保护的 Foundry 原始规则文件、服务器内部路径/IP 或第三方商业 IP 数据；本地私有 Deck 路径与实验数据存放在 `.gitignore` 自动排除的 `profiles/*.local.json` 与 `work/` 目录中。详见 [docs/SMIC18MMRF_GUIDE.md](docs/SMIC18MMRF_GUIDE.md) 与 [docs/VIRTUOSO_BRIDGE.md](docs/VIRTUOSO_BRIDGE.md)。

---

## 仓库目录

```text
analog-layout-skills/
├── AGENTS.md                          # AI Agent 工作流规范（P0→P4 优先级、五步流程、反虚假通过）
├── profiles/                          # PDK 工艺配置契约（本地私有路径使用 *.local.json，已 gitignore）
│   ├── pdk_schema.json                # PDK Profile Schema 校验规范
│   ├── sky130A_public.json            # 公开开源 SkyWater SKY130A 规则摘要（Apache-2.0）
│   ├── smic18mmrf.json                # SMIC 0.18 µm 1P6M RF/Analog 脱敏适配配置（原生 PCell 映射 + 环境变量占位）
│   └── custom_pdk.template.json       # 通用商业工艺本地适配模板（含 PCell 参数映射与 Deck 占位）
├── skills/                            # 分工协作的 4 套 Agent Skills
│   ├── analog-layout-architect/       # 约束提取、面积预算、LDE/隔离规划、双方案 Floorplan 评审
│   ├── analog-layout-builder/         # 网格化参数原语、对称与屏蔽布线、GDSII & Virtuoso 双后端导出
│   ├── analog-layout-verifier/        # 6 门禁预检、几何连通提取、产物哈希绑定与外部签核台账
│   └── tapeout-auditor/               # 独立对抗式流片风险审查（Critical/High 一票否决）
├── als/                               # 纯 Python 核心库（零重型外部依赖）
│   ├── device_semantics.py            # 统一器件物理语义层（MOS/BJT/Resistor/MIM 唯一真值解析，消除综合与校验分叉）
│   ├── engines/
│   │   ├── geometry_extractor.py      # Engine 1：AA+POLY 逐指提取、寄生 FET、跨实例 S/D 共享与全局扇出安全校验、LOD/Diffusion Break、正交多边形并集阱覆盖与密网格 Tap 距离
│   │   ├── resistive_network.py       # Engine 2：多层正交电阻网提取与真实 MNA（G·V=I）求解器（局部段 EM、局部 Via 瓶颈、电流拥挤、静态 IR、匹配管源极等电位压差、保护环接地阻抗与差分 Thevenin R_eq）
│   │   ├── topology_analyzer.py       # Engine 3：零硬编码图论拓扑识别（差分对/交叉耦合/零 LOD 负载/比例电流镜/安全 Cascode/电阻电容 BJT 阵/WL 同构着色/启动隔离/高阻与供电策略）
│   │   ├── floorplan_solver.py        # Engine 4：软模块 Shape Curve 2D 布局搜索 + L 型角落嵌入（3 家族多目标模拟退火：面积、裸器件空洞、长宽比、敏感度加权 HPWL、对称漂移与相邻等高对齐）
│   │   ├── analog_router.py           # Engine 5：带保护环边界约束与 2-Pass 冲突感知抬升的 3D 正交 PathFinder A* 详布器（物理感知金属成本、镜像差分协同布线与真实接地伴随屏蔽）
│   │   ├── physical_audit.py          # 独立无标签物理审计器（Union-Find 真实短开路、CDL 逐器件面积/比例对账、屏蔽接地确认与匹配器件上方 M2–M6 覆盖对称度检查）
│   │   └── auto_synthesizer.py        # 端到端闭环自动综合器（CDL → Engine 3 → Top-3 全量布线+审计择优 → 内联 Engine 1/2 与 EM 自动加宽）
│   ├── pdk.py                         # PDK 校验、制造网格对齐、宽金属间距与器件边界预检
│   ├── ir.py                          # 统一版图 IR（Cell / Device[role] / InterfaceContract / ChainSymmetry / Matching / DiffPair / FillKeepout）
│   ├── primitives.py                  # 跨实例 S/D 共享条带 (place_abutted_mos_strip)、Well Tap 条、2D ABBA、1:N 共质心、双端栅 MOS、镜像二进制 MIM 阵、LDO 功率管、R-2R 梯阵、双保护环/DNW
│   ├── router.py                      # 正交主干、星型供电、双侧屏蔽与镜像差分走线
│   ├── gds_writer.py                  # 纯 Python 标准二进制 GDSII 导出器与结构回读校验
│   ├── virtuoso_emitter.py            # Cadence Virtuoso SKILL 代码生成器（flat + 原生 PCell 双模式 + 括号平衡校验）
│   ├── verifier.py                    # 6 门禁校验引擎（几何 DRC、Union-Find 连通+接口+器件锁、6 项密度含裸器件空洞、一/二阶匹配矩+布孔跨距+逐段差分、禁穿/限层/寄生、3 层状态机）
│   ├── pex_diff.py                    # PEX 寄生电容矩阵差分审计（单端 ΔC、全邻域差分不平衡 ΔD、跨对直耦/交叉耦合、稀疏缺项诚实示警）
│   ├── plan_checker.py                # 独立 CDL/SPICE 网表驱动 P0–P3 规划防作弊门禁（绑定外部 intent.json 与双方案淘汰理由）
│   ├── gds_diff.py                    # 纯 Python 两版 GDS 冻结层/编辑窗差分器与层级阵列/父子总线越界审计器
│   ├── virtuoso_runner.py             # 隔离 Virtuoso 批处理 PDK 探针、2400px 四层 hiExportImage 截图与 Calibre DRC/LVS/Antenna/xRC 签核台账生成器
│   ├── sensitivity.py                 # 前仿性能敏感度到寄生预算转换与前后仿指标退化审计
│   ├── renderer.py                    # CAD 三视图渲染器（clean/engineering/diagnostic、自动避让标签、按 PDK 真实层名显示）
│   └── templates.py                   # 规划文档与独立审计单脚手架生成器
├── backends/virtuoso/
│   └── analog_lay_lib.il              # PDK 无关 Cadence Virtuoso SKILL 引擎（含原生 PCell 实例化与实时端子坐标回读）
├── scripts/
│   ├── auto_synthesize.py             # 零硬编码首版版图自动综合 CLI（任意 CDL → GDS + 预览图 + Engine 1/2/3/4/5 诊断报告）
│   ├── new_layout_task.py             # 初始化规范版图任务工作区
│   ├── check_plan.py                  # 独立 CDL → P0–P3 规划门禁 CLI
│   ├── verify_layout.py               # 命令行 6 门禁与 3 层签核验证（含报告过期检测）
│   ├── render_layout.py               # 命令行高清三视图渲染
│   ├── diff_gds.py                    # 两版 GDS 冻结层与窗口编辑差分 CLI
│   ├── audit_pex_caps.py              # 两版 PEX 寄生电容差分与邻域耦合审计 CLI
│   ├── run_virtuoso_signoff.py        # 隔离 Virtuoso 探针 / 2400px 截图 / Calibre 签核台账 CLI
│   └── budget_from_sensitivity.py     # 由前仿敏感度 JSON 自动推导分网络寄生预算
├── examples/                          # 6 个可运行端到端示例（3 个 SKY130A + 3 个 SMIC18MMRF 原生 PCell 示范）
├── docs/
│   ├── DESIGN_LEAD_PLAYBOOK.md        # 电路设计负责人实战手册（27 条流片黄金工程律 + 8 类电路检查清单）
│   ├── SMIC18MMRF_GUIDE.md            # SMIC 0.18 µm RF/Analog 工艺规范、Phase 1.5 原生 PCell 标定避坑与签核指南
│   ├── TAPEOUT_QUALITY_STANDARD.md    # 10 维模拟/混合信号/射频版图流片工程标准
│   ├── BEGINNER.md                    # 模拟版图基础概念与工作流入门
│   ├── PAPERS_AND_ECOSYSTEM.md        # 2024–2026 AI 模拟版图论文与开源生态综述
│   └── VIRTUOSO_BRIDGE.md             # 商业 Cadence Virtuoso + Calibre/PEX 签核接入指南
├── tests/                             # 111 项全量回归单测（Engine 1–5、无标签物理审计、18 项对抗/改名洗牌/100% 混淆 StrongARM 盲测、7 维评分区分度、120 组电容矩阵与双后端单测）
└── .github/workflows/ci.yml           # GitHub Actions CI（防泄密守卫 + 全量单测 + Example 06 工程验收 + SKY130 Magic 模板）
```

---

## 相关项目与许可

- 原理图与前仿姊妹仓库：[w1213ph/virtuoso-circuit-skills](https://github.com/w1213ph/virtuoso-circuit-skills)
- 前沿参考文献整理见 [docs/PAPERS_AND_ECOSYSTEM.md](docs/PAPERS_AND_ECOSYSTEM.md)
- 开源协议：[GPL-3.0](LICENSE)（详见 [NOTICE](NOTICE)）
