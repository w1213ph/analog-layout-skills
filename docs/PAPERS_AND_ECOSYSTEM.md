# 2024–2026 前沿 AI 模拟版图论文与 GitHub 开源生态全景

`analog-layout-skills` 的双后端架构、网格化参数原语与六重防爆雷门禁，深度吸收了 2024–2026 年学术界与开源社区的核心洞见。以下是值得所有学习者与研究者精读的论文与开源项目清单：

---

## 一、核心学术论文（2024–2026）

| 论文 | 年份 / 机构 | 核心突破 | 对本仓库的设计启发 |
|---|---|---|---|
| **LayoutCopilot** (`arXiv:2406.18873`) | 2024 | 提出多 Agent 交互式模拟版图协同框架，支持自然语言约束理解与人机闭环修改 | 确立“先对话审图再落盘”的 Architect → Builder 协作范式 |
| **GLayout** (OpenFASOC / MLCAD 2024) | 2024 · UMich | PDK 无关的开源 Python 参数化版图框架（支持 SKY130 / GF180MCU） | 确立 `profiles/<pdk>.json` 工艺规则解耦与参数原语思路 |
| **AnalogMaster** (`arXiv:2505.23834`) | 2025 | 领域知识增强的多 Agent 模拟版图生成，自动提取对称、匹配与邻近约束 | 强化前置 5 份规范文档与显式 `MatchingGroup` / `DifferentialPairSpec` IR |
| **PANDA** (DAC 2026 / `arXiv:2511.20161`) | 2025–2026 | 面向大尺度模拟电路的层次化约束感知布局布线，解决寄生与拥塞 | 启发叶单元 M1–M3 / 宏模块 M4–M5 / 屏蔽脊柱分层布线策略 |
| **The Code Behind the Layout** (`arXiv:2610.38426`) | 2026 | 对比发现让 LLM 直接生成**结构化版图代码**远胜直接吐裸坐标 | 确立“写参数化生成器、严禁 LLM 手拼浮点矩形坐标”的 Builder 铁律 |
| **LAMP** (`arXiv:2505.13479`) | 2025 | 多模态视觉-语言大模型直接“看版图渲染图”诊断拥塞、不对称与布线缺陷 | 确立 **Gate 6 强制高清渲染 + 视觉审图**（带对称轴/质心/空白黑洞叠加） |
| **CASCoDe** (`arXiv:2602.00856`) | 2026 | 原理图尺寸与版图物理约束协同闭环优化 | 衔接姊妹仓库 `virtuoso-circuit-skills` 的前/后仿闭环迭代 |
| **AnalogLayoutWorld** (`arXiv:2603.16403`) | 2026 | 构建面向 AI Agent 的可执行模拟版图交互沙盒与标准化基准 | 启发本仓库自带的 3 个梯度端到端验证基准与故障注入单测 |
| **BeyondDRC** (`arXiv:2612.35410`) | 2026 · 清华/ETH | 在 30 个 SKY130A 模拟电路的 270 次 Agent 实验中发现：尽管前沿模型基础验证通过率达 86.7%–100%，通过基础验证的版图中仍有 **94.5%** 在至少一项物理压力测试上落后于人工专家（排除通孔冗余后仍有 45.9% 在其余四项中落后） | 启发本仓库 **Gate 4 · 7 项物理与可靠性风险预筛引擎**（提前检查通孔冗余、EM、隔离、共质心/Dummy、WPE、差分对称与热/天线特征） |

---

## 二、值得参考的 GitHub 开源项目

### 1. 经典开源模拟版图自动化引擎
- **[idea-fasoc/OpenFASOC](https://github.com/idea-fasoc/OpenFASOC)**（含 `glayout`）：最成熟的开源 PDK 无关模拟生成器生态（SKY130 / GF180MCU）。
- **[ALIGN-analoglayout/ALIGN-public](https://github.com/ALIGN-analoglayout/ALIGN-public)**：DARPA 支持的全流程开源模拟网表到 GDSII 布局布线工具。
- **[magical-eda/MAGICAL](https://github.com/magical-eda/MAGICAL)**：UT Austin 开源的端到端全自动模拟布局布线系统（对称约束 + 器件生成 + 布线）。
- **[niftylab/laygo2](https://github.com/niftylab/laygo2)**：UC Berkeley / Hanyang 提出的网格化（Grid-based）模板版图引擎，支持同时导出 GDSII 与 Virtuoso SKILL。
- **[SAGERoute](https://github.com/SAGERoute/SAGERoute)**：融合对称约束的模拟自动布线器。

### 2. AI Agent / MCP + EDA 桥接与评估生态
- **Cadence Virtuoso / KLayout MCP 桥接类**：`EDA_MCP`、`virtuoso-mcp`、`virtuoso-bridge-lite`、`KlayoutClaw`、`klayout-draw-mcp`、`mcp4eda`（赋予 Agent 操作 Virtuoso 或 KLayout 的工具接口）。
- **流片物理体检与基准类**：`BeyondDRC`、`AnalogLayoutWorld`、`analog-agents`。
- **免费开源签核与查看工具链**：
  - **[KLayout](https://www.klayout.de/)**：免费、极快的跨平台 GDSII/OASIS 查看器与 DRC/LVS 引擎；
  - **[Magic VLSI](http://opencircuitdesign.com/magic/)** & **[Netgen](http://opencircuitdesign.com/netgen/)**：SkyWater SKY130 官方开源 DRC / LVS / PEX 签核套件；
  - **[IIC-OSIC-TOOLS](https://github.com/iic-jku/iic-osic-tools)**：开箱即用的开源模拟 IC 全流程 Docker 镜像（预装 SKY130 + Magic + Netgen + KLayout + ngspice）。
