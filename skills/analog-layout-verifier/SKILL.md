---
name: analog-layout-verifier
description: 六重防爆雷门禁验收与视觉审计 Skill。强制执行几何 DRC、连通性/端口一致性、面积密度与空白区雷达、BeyondDRC 5 项流片级物理体检、寄生/串扰预算核查与高清渲染视觉自查。
---

# 模拟版图验收官（六重防爆雷门禁）

任何版图在交付给用户前，**必须依次通过以下 6 道硬门禁**，并生成不可篡改的机器报告 `signoff_report.json` 与可读清单 `signoff_report.md`：

```bash
python scripts/verify_layout.py --layout out/cell.layout.json --pdk profiles/sky130A_public.json --strict
python scripts/render_layout.py --layout out/cell.layout.json --pdk profiles/sky130A_public.json --out out/layout_preview.png --overlay-diagnostics
```

## 六重门禁明细

| 门禁 | 检验内容 | 判定红线（`--strict`） |
|---|---|---|
| **Gate 1 · 几何 DRC** | 制造网格对齐、最小线宽、最小间距、宽金属间距、同层异网短路、电阻单段超长 (`segL <= max_seg_l`)、过孔金属外包 | `shorts=0, spacing_errs=0, width_errs=0, offgrid=0, res_segl_errs=0` |
| **Gate 2 · 连通性与端口 (LVS-Lite)** | 顶层端口集合与原理图/网表契约逐一核对、无浮空无网金属、所有声明节点已连通 | `missing_ports=0, extra_ports=0, floating_nets=0` |
| **Gate 3 · 面积密度与空白区雷达** | 核算器件有效硅利用率、宏单元覆盖率、长宽比，自动扫描**最大空白黑区矩形** | 宏覆盖率 `≥ target` 且最大未解释空白区占比 `≤ max_unexplained_void_ratio` |
| **Gate 4 · BeyondDRC+ 7 项流片体检** | ① 通孔冗余率（电源 ≥ 4 孔，关键信号 ≥ 2 孔）；② EM 电流密度线宽与通孔载流；③ 保护环与数模硬隔离；④ 匹配组 2D 质心偏差 (`|ΔX|, |ΔY|`) + 全包 Dummy（LOD/OSE）+ 同朝向；⑤ WPE 阱边对称性；⑥ **差分/匹配线全物理镜像对称（`ΔL / ΔC / ΔR / Δvias` 与中轴对齐）**；⑦ **热源中轴对称与天线长线预警** | 7 项体检全部达标，总分 `100/100`（或显式记录例外并交审计官） |
| **Gate 5 · 寄生、跨层串扰与后仿保性能预算** | 按 PDK 叠层逐层计算关键网络 `C_area + C_fringe`、`R_series`、静态 `IR_drop`、平行段串扰 `C_cc`、**跨层噪声穿越（0 Crossover）**、双侧屏蔽完备性以及精密无源 **CMP Fill Keepout** | 所有关键线估算值 `≤ critical_nets.md` 预算，高敏节点 `0` 噪声跨层穿越 |
| **Gate 6 · 强制视觉审图** | 渲染整图 + 诊断叠加图（高亮最大空白区、匹配质心、单孔预警），由 Agent 与用户共同肉眼验收 | 肉眼确认规整、紧凑、无大黑洞、无标注遮挡 |

## 外部商业 / 开源签核衔接（严禁冒充！）
- 内置六重门禁用于**秒级开发期拦截 95%+ 常见流片雷区**，但**不能替代最终 Foundry 签核**！
- **开源 SKY130 最终签核**：必须经由 Magic DRC + Netgen LVS + Magic PEX + ngspice PVT 后仿（已内置 GitHub Actions 流水线）。
- **商用 PDK 最终签核**：必须经由 Foundry 官方 Calibre/PVS DRC + LVS + ERC + Antenna + Density + xRC/StarRC/Quantus 分布式 PEX + Spectre PVT/MC 后仿；若当前环境无权访问外部签核规则，必须在报告中明确标为 `BLOCKED`，绝不冒充 `PASS`。
