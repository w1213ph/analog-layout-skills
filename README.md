# analog-layout-skills

**让模拟 IC 新手 + AI Agent 也能画出高密度、可流片、不爆雷的模拟与混合信号版图。**

> 很多 AI 画版图工具只给 Agent 一支“画笔”（如 MCP 画矩形），却不给“流片工程纪律”——结果画出的版图往往面积虚胖 3~5 倍、漏掉双通孔冗余、缺少匹配虚拟器件与保护环，甚至用简化检查掩盖真实流片隐患（正如清华/ETH *BeyondDRC* 论文所揭示：**94.5%** 过了基本 DRC/LVS 的 Agent 版图仍会在流片物理体检上翻车）。
>
> `analog-layout-skills` 把 **真实流片版图规范（P0→P4 优先级）+ 高密度网格化参数原语引擎 + 六重自动化防爆雷门禁（含 BeyondDRC 5 项物理体检与空白区雷达）+ 双后端（零门槛纯 Python/SKY130 GDSII & 商用 Cadence Virtuoso SKILL）** 打包成开箱即用的 Agent Skills。

---

## 一眼看懂：这套系统防哪些“爆雷”？

| 新手 / 普通 AI 最常踩的雷 | 本仓库内置的硬性防爆雷门禁 |
|---|---|
| 不规划直接开画，成品松松散散、到处是黑洞 | **前置规划强制门禁**（5 份约束文档 + 至少 2 套 Floorplan 比选）+ **`density_audit` 空白区雷达**（自动定位最大空白矩形，未达利用率目标直接打回） |
| 只查 DRC/LVS，流片后因单孔开路、EM 烧断、失配过大、差分走线不对称或数模串扰翻车 | **BeyondDRC+ 7 项流片级物理体检自动打分器**：通孔冗余率、EM 电流线宽/通孔、保护环与数模隔离、匹配组 2D 质心（`ΔX/ΔY`）+ 全包 Dummy（LOD/OSE）、WPE 阱边对称、**差分/匹配线全物理镜像对称（`ΔL/ΔC/ΔR/Δvias`）**、**热源中轴对称与天线预警** |
| 前仿指标很好，后仿一提寄生带宽/PM/SFDR 直接跳水 | **后仿保性能引擎（Gate 5）**：逐层 RC/IR Drop 核算 + 平行串扰 `C_cc` + **高敏节点 0 噪声跨层穿越（0 Crossover）** + 双侧静默屏蔽校验 + 精密无源 **CMP Fill Keepout** 校验 |
| 让 LLM 直接手算浮点坐标，动辄短路/间距违例 | **网格化参数原语 + 层次化正交布线**：2D ABBA 共质心、自动重指、3D MIM-over-Active 合法叠层、`M1-M3 / M4-M5 / TM1` 分层布线与 `mod-N` 相位防冲突 |
| 虚假通过（偷改规则、隐藏寄生、只跑 TT 角） | **反虚假通过铁律 + 独立流片审计 Skill**：严格五态标注（`PASS / FAIL / NOT RUN / BLOCKED / N/A`），严禁主设计 Agent 单方面关闭 Critical/High 风险 |
| 没有 Cadence 许可，小白根本跑不起来 | **双后端架构**：零 Cadence 依赖的开源 **Python GDSII + SVG/PNG 渲染 + SKY130 GitHub Actions (Magic DRC / Netgen LVS)**，与实验室 **Cadence Virtuoso SKILL (`pdk_profile.json` 脱敏适配)** 共用同一套设计 IR |

---

## 5 分钟零门槛体验（仅需 Python 3.9+，无需 Cadence）

克隆仓库后，在本地直接生成 **2D ABBA 共质心电流镜** 和 **Folded-Cascode OTA（含 3D MIM 叠层与隔离阱）** 的真实二进制 `.gds`、高清可视化图、Cadence Virtuoso `.il` 脚本，并执行完整六重防爆雷门禁验收：

```bash
git clone https://github.com/<your-username>/analog-layout-skills.git
cd analog-layout-skills

# 1. 运行入门案例：SKY130 2D ABBA 共质心电流镜（输出 GDS + PNG + SKILL + 6重门禁报告）
python examples/01-sky130-current-mirror/build.py

# 2. 运行进阶案例：SKY130 全对称 Folded-Cascode OTA（共享 N-Well + 3D MIM 叠层 + 屏蔽高阻线）
python examples/02-sky130-folded-ota/build.py

# 3. 运行高阶混合信号案例：高密度分段 DAC 架构范式（无缝 Dummy 电阻阵 + 黄金屏蔽脊柱 + 三重护城河数字区）
python examples/03-dense-dac-architecture/build.py

# 4. 运行全量 19 项防爆雷故障注入与双后端单元测试（验证每个违规注入都能被门禁精准拦截！）
python -m unittest discover -s tests -v
```

### 开箱即得的渲染效果（全部 0 DRC · BeyondDRC+ 100/100 · 高紧实利用率）

| 入门：2D ABBA 电流镜（100% 利用率） | 进阶：全对称 Folded-Cascode OTA（98.6% 利用率） |
|---|---|
| ![SKY130 2D ABBA Current Mirror](docs/images/01_current_mirror.png) | ![SKY130 Folded-Cascode OTA](docs/images/02_folded_ota.png) |

**高阶数模混合：高密度分段 DAC 架构范式（92.6% 利用率 · 黄金屏蔽脊柱 · 三重隔离护城河）**

![SKY130 Dense Mixed-Signal DAC Architecture](docs/images/03_dense_dac_arch.png)

执行完第 1、2 条命令后，打开生成目录里的 `layout_preview.png` 和 `signoff_report.md`，你可以直观看到：
- 每一层金属、通孔阵列、保护环与虚拟器件的清晰排布；
- 6 项门禁的逐条定量打分（DRC、端口连通性、面积利用率与最大空白区、BeyondDRC 5 项物理体检、关键线寄生与串扰预算、视觉自检清单）；
- 同步生成的真实 `.gds`（可直接拖入免费开源的 [KLayout](https://www.klayout.de/) 查看）以及可直接导入 Cadence Virtuoso 的通用 `.il` SKILL 脚本。

---

## 给 AI Agent 一句话开始画你的版图

将本仓库放到你的 AI Agent（Claude Code、Codex、Cursor、Windsurf、Antigravity 等）工作区，发给它：

> 请先阅读 `AGENTS.md` 和 `skills/analog-layout-architect/SKILL.md`。这是我的电路网表（或原理图库名/Cell），目标工艺参数见 `profiles/my_pdk.json`（或先用开源 `profiles/sky130A_public.json`）。请严格按五步流片纪律推进：先完成约束提取、器件面积核算和 2 套 Floorplan 方案比选让我确认，再进入参数化版图生成、六重门禁验收和独立流片风险审计。

---

## 仓库核心结构

```text
analog-layout-skills/
├── AGENTS.md                          # AI Agent 最高执行宪法（P0→P4 优先级、反虚假通过、严禁盲画）
├── profiles/                          # PDK 工艺规则契约（零商业机密，换工艺只换 JSON）
│   ├── pdk_schema.json                # 工艺规则强校验 Schema
│   ├── sky130A_public.json            # 开源 SkyWater SKY130A 公开设计规则与叠层寄生
│   └── custom_pdk.template.json       # 高校/企业私有 PDK 本地适配模板（自动被 .gitignore 排除私密拷贝）
├── skills/                            # 4 大分工明确的防爆雷 Agent Skills
│   ├── analog-layout-architect/       # 1. 约束提取、面积预算、匹配规划、双方案 Floorplan 评审
│   ├── analog-layout-builder/         # 2. 网格化参数原语、高密度装箱、层次化无冲突布线、双后端生成
│   ├── analog-layout-verifier/        # 3. 六重门禁验收（DRC/LVS/密度/BeyondDRC 5项体检/寄生/视觉审图）
│   └── tapeout-auditor/               # 4. 独立对抗式流片风险审计（Critical/High 风险一票否决）
├── als/                               # 纯 Python 核心库（零重型外部依赖）
│   ├── pdk.py                         # PDK 配置加载、规则校验、制造网格对齐、PDK 陷阱预警
│   ├── ir.py                          # 统一版图中间表示（Cell / Device / Rect / Via / GuardRing / MatchingGroup）
│   ├── primitives.py                  # 2D ABBA 共质心、自动重指、虚拟器件、3D MIM 叠层、保护环、多孔阵
│   ├── router.py                      # 跨单元正交自动布线（M2/M3 叶单元 + M4/M5 宏互联 + 屏蔽脊柱）
│   ├── gds_writer.py                  # 纯 Python 零依赖标准二进制 GDSII 导出器
│   ├── virtuoso_emitter.py            # 通用 PDK 无关 Cadence Virtuoso SKILL 代码生成器
│   ├── verifier.py                    # 六重防爆雷门禁引擎（DRC + LVS-lite + 密度/空洞 + BeyondDRC + 寄生/耦合）
│   ├── renderer.py                    # 高清版图渲染器（PNG/SVG + 空洞高亮 + 匹配质心标注）
│   └── templates.py                   # 5 份规范规划文档与签核报告脚手架生成器
├── backends/virtuoso/
│   └── analog_lay_lib.il              # 脱敏通用 Cadence Virtuoso SKILL 基础引擎（由 pdk_profile 驱动）
├── scripts/
│   ├── new_layout_task.py             # 一键初始化规范任务目录（含 5 份约束文档 + 审核清单模板）
│   ├── verify_layout.py               # 命令行六重门禁验收入口（支持 --strict 流片模式）
│   └── render_layout.py               # 命令行高清版图与诊断叠加图渲染入口
├── examples/
│   ├── 01-sky130-current-mirror/      # 入门：2D ABBA 电流镜（全 6 门禁 PASS，CI 自动验证）
│   ├── 02-sky130-folded-ota/          # 进阶：Folded-Cascode OTA（隔离阱 + ABBA + 3D MIM + 屏蔽）
│   └── 03-dense-dac-architecture/     # 实战复盘：16-bit DAC 从 14.25 mm² 压至 2.94 mm² (93.7%) 的脱敏架构范式
├── docs/
│   ├── TAPEOUT_QUALITY_STANDARD.md    # 10 维工业级流片质量完整标准（LDE/热对称/保性能/DFM/签核全景）
│   ├── BEGINNER.md                    # 零基础小白图解：30 分钟看懂不爆雷的模拟版图常识
│   ├── PAPERS_AND_ECOSYSTEM.md        # 2024–2026 前沿 AI 画版图论文与 GitHub 开源生态全梳理
│   └── VIRTUOSO_BRIDGE.md             # 接入高校/企业 Cadence Virtuoso + Calibre 签核指南
├── tests/                             # 全量自动化防爆雷单元测试（含故障注入测试）
└── .github/workflows/                 # GitHub Actions CI（Python 门禁全测 + SKY130 Magic/Netgen 集成模板）
```

---

## 致谢与前置阅读

- 原理图与前仿姊妹项目：[w1213ph/virtuoso-circuit-skills](https://github.com/w1213ph/virtuoso-circuit-skills)
- 本项目架构深度吸收了 2024–2026 年模拟版图 AI 前沿研究（`LayoutCopilot`、`GLayout/OpenFASOC`、`LAYGO2`、`PANDA`、`LAMP`、`The Code Behind the Layout`、`AnalogLayoutWorld`、`BeyondDRC`），详见 [docs/PAPERS_AND_ECOSYSTEM.md](docs/PAPERS_AND_ECOSYSTEM.md)。
- 许可协议：[GPL-3.0](LICENSE)（禁止将任何受 NDA 约束的商业 PDK 文件、模型、规则文件或专有 IP 提交至公开仓库）。
