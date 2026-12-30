# 接入商用 Cadence Virtuoso + Calibre 签核指南

本仓库采用 **“脱敏契约 + 本地私有化适配”** 架构：公开仓库里 **不包含任何商业 PDK 规则、模型或服务器信息**；你在高校或企业实验室只需 3 步，就能无缝把同一套防爆雷 Skills 与生成器对接到你们自己的 Cadence Virtuoso 工艺库。

---

## 第一步：创建本地私有 PDK Profile（自动被 `.gitignore` 保护！）

1. 复制脱敏模板为本地私有文件（**必须以 `.local.json` 结尾**，已加入 `.gitignore`，绝对不会被误推到 GitHub）：
   ```bash
   cp profiles/custom_pdk.template.json profiles/my_lab_pdk.local.json
   ```
2. 对照你们工艺厂的 DRM（Design Rule Manual）和 Virtuoso Techfile，填入真实的：
   - `mfg_grid_um`、各层 `virtuoso_name`（如 `M1` / `MET1` / `TM1`）、`gds_layer / datatype`；
   - `min_width_um`、`min_spacing_um`、`wide_threshold_um`、`wide_spacing_um`；
   - 各层 `r_sheet_ohm_sq`、`c_area_fF_um2`、`c_fringe_fF_um`、`j_max_mA_um`；
   - 各层通孔 `virtuoso_via_def`（在 Virtuoso CIW 用 `techGetViaDefs(techGetTechFile(cv))` 查询真实名称）；
   - 器件 Pcell 边界参数（**特别注意填写电阻 `max_seg_l_um`、`min_w_um` 与 MIM `legal_over_active`**，防止踩中隐藏 Pcell 陷阱！）。

---

## 第二步：在本地运行生成器，导出原生 Virtuoso `.il` 脚本

```python
from als.pdk import load_pdk
from als.virtuoso_emitter import emit_virtuoso_skill
from als.verifier import verify_layout

pdk = load_pdk("profiles/my_lab_pdk.local.json")
# ... 用 als/primitives.py & als/router.py 构建 cell ...
report = verify_layout(cell, pdk)
assert report.verification_level in ("INTERNAL_CHECK_PASS", "PHYSICAL_VERIFICATION_PASS", "TAPEOUT_READY")

emit_virtuoso_skill(
    cell,
    pdk,
    out_path="work/my_cell/build_my_cell.il",
    lib_name="MY_LAB_LIB",
    helper_load_path="/path/on/server/analog-layout-skills/backends/virtuoso/analog_lay_lib.il",
    mode="pcell",
)
```

> `emit_virtuoso_skill()` 内置了 **SKILL 括号严格平衡静态校验**，彻底避免因少写一个 `)` 导致 `virtuoso -nograph` 无限挂起！

---

## 第三步：在 Virtuoso 服务器上批处理建图并接入官方签核

将 `backends/virtuoso/analog_lay_lib.il` 与生成的 `build_my_cell.il` 传至服务器后，无界面批处理运行：

```bash
virtuoso -nograph -log build_my_cell.log -replay build_my_cell.il
```

随后务必在服务器执行 Foundry 官方闭环签核（并把结果更新进签核台账，绝不拿内置自检冒充官方签核）：
1. **Calibre / PVS DRC**（`0` 违例，或所有 Waiver 均有物理书面论证）；
2. **Calibre / PVS LVS**（`100% Clean`，核对 W/L/M 参数与软连接）；
3. **ERC / Antenna / CMP Density & Dummy Fill**（注意保护精密无源 Fill Keepout，打完 Fill 后必须重跑 DRC + LVS + PEX！）；
4. **Calibre xRC / StarRC / Quantus 分布式 PEX** + **Spectre 全角 PVT + Monte Carlo 后仿**。

> **安全红线**：严禁把任何 `.tf`、`.drf`、`.scs`、`.lib`、`.cdl`、`.gds`、`.local.json`、SSH 私钥或服务器 IP 提交至公开仓库！
