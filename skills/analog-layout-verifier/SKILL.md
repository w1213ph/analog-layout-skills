---
name: analog-layout-verifier
description: 六重防爆雷门禁验收与视觉审计 Skill。强制执行几何 DRC、连通性/端口一致性、面积密度与空白区雷达、BeyondDRC 5 项流片级物理体检、寄生/串扰预算核查与高清渲染视觉自查。
---

# 模拟版图验证官（6 门禁预检与 3 层签核状态机）

任何版图交付前，必须执行 6 项内部门禁并生成哈希绑定的 `signoff_report.json` 与 `signoff_report.md`：

```bash
python scripts/render_layout.py --layout out/cell.layout.json --pdk profiles/sky130A_public.json --out out/layout_preview.png --overlay-diagnostics
python scripts/verify_layout.py --layout out/cell.layout.json --pdk profiles/sky130A_public.json --preview out/layout_preview.png --gds out/cell.gds --strict
```

## 三层签核状态机（禁止将内部预检冒充流片签核）
- `FAIL`：任意内部门禁失败，或存在过期/篡改的外部签核与产物哈希。
- `INTERNAL_CHECK_PASS`（`--strict`）：6 项内部预检与产物绑定全部通过，但外部 Foundry DRC / LVS / PEX 仍未运行或未闭合。
- `PHYSICAL_VERIFICATION_PASS`（`--require-physical-signoff`）：已导入且 SHA-256 绑定通过的外部 Foundry DRC & LVS `PASS` 记录。
- `TAPEOUT_READY`（`--require-tapeout-ready`）：外部 DRC/LVS/ERC/Antenna/Density、分布式 PEX 全角后仿、独立视觉审查与人工签字全部关闭。

## 六重门禁明细

| 门禁 | 检验内容 | 判定红线 |
|---|---|---|
| **Gate 1 · 几何 DRC** | 制造网格对齐、最小线宽、含宽金属规则的最小间距、异网短路、电阻单段超长 (`segL <= max_seg_l`)、过孔金属外包 | `shorts=0, spacing_errs=0, width_errs=0, offgrid=0, pdk_trap_errs=0` |
| **Gate 2 · 几何连通提取 (Union-Find LVS-Lite)** | 忽略 `rect.net` 标签，按物理接触与过孔构建导体连通域；检测顶层端口契约、**物理开路 (`PHYSICAL_OPEN`)**、**物理短路 (`PHYSICAL_SHORT`)**、**器件端子未连或错连**与浮空金属 | `missing_ports=0, physical_opens=0, physical_shorts=0, terminal_errs=0` |
| **Gate 3 · 5 项面积密度与空洞雷达** | 分别报告 `Active Area Ratio`、`Device Footprint Ratio`、`Effective Occupancy`、`Largest Void Ratio` 与 `Per-Layer Density` | `effective_occupancy >= target` 且 `largest_void <= max_void` |
| **Gate 4 · 7 项物理与可靠性风险预筛** | 启发自 *BeyondDRC*（`arXiv:2612.35410`）：① 通孔冗余；② EM 线宽、通孔载流与**长母线沿程打孔间隔 (`VIA_TAP_SPAN_EXCESS`)**；③ 保护环与数模隔离；④ **1 阶质心 + 2 阶空间矩 (`rms_x/rms_y/cov_xy`)** + 全包 Dummy + 同朝向；⑤ WPE 阱边对称；⑥ 差分线镜像对称（`ΔL/ΔC/ΔR/Δvias`）；⑦ 热源中轴对称与天线预警 | 7 项预筛全部达标（注：仅作几何/规则预筛，不能替代电气压力仿真） |
| **Gate 5 · 寄生与耦合预算** | 逐层 `R / C / IR_drop`、平行串扰 `C_cc`、**`M1/M2` 优先白名单 (`UNAUTHORIZED_UPPER_LAYER`)**、**禁止无关走线飞越有源器件 (`DEVICE_OVERFLIGHT`)**、高敏节点 0 噪声跨层穿越、双侧屏蔽完备性与精密无源 Fill Keepout | 全部满足敏感度预算，高敏节点 0 噪声跨层穿越 |
| **Gate 6 · 产物存在性与哈希绑定** | 校验渲染图与 GDS 真实存在且非空，绑定 `layout_sha256 / gds_sha256 / preview_sha256`，将“已渲染”与“独立视觉审查 / 人工签字”严格分开 | 产物存在且哈希一致；篡改后 `--check-freshness` 立即报错 |

## 增量回归、差分 PEX 与商业 Calibre 签核衔接（严禁冒充！）
- **双 GDS 掩模回归与局部编辑窗锁死**：ECO/微调后执行 `python scripts/diff_gds.py --old <base.gds> --new <cand.gds> --top <TOP> --freeze <L/D> --allow-window <L/D@x0,y0,x1,y1>`，防止改动意外污染冻结层、越界编辑或子单元泄漏至父级总线层。
- **差分 PEX 电容矩阵审计**：提取前后对比执行 `python scripts/audit_pex_caps.py --old <base.pex> --new <cand.pex> --pair IP IN --out out/pex_audit`，定量排查单端寄生增量、差分邻近失配 ΔD 与交叉耦合项（对未导出的稀疏项保持诚实空值，绝不伪造 `0 fF`）。
- **商业 Virtuoso + Calibre 隔离跑批与账本生成**：使用 `scripts/run_virtuoso_signoff.py` 生成只读 PDK 探针 / 2400px 4 视角截屏 SKILL，并将真实 Calibre `drc.sum` / `lvs.rep` / `ant.sum` 严格解析为 SHA-256 绑定的 `external_signoff.json` 供 `verify_layout.py --external-signoff` 晋级。
- 内置六重门禁用于**秒级开发期拦截 95%+ 常见流片雷区**，但**不能替代最终 Foundry 签核**！
- **开源 SKY130 最终签核**：必须经由 Magic DRC + Netgen LVS + Magic PEX + ngspice PVT 后仿（已内置 GitHub Actions 流水线）。
- **商用 PDK 最终签核**：必须经由 Foundry 官方 Calibre/PVS DRC + LVS + ERC + Antenna + Density + xRC/StarRC/Quantus 分布式 PEX + Spectre PVT/MC 后仿；若当前环境无权访问外部签核规则，必须在报告中明确标为 `BLOCKED`，绝不冒充 `PASS`。
