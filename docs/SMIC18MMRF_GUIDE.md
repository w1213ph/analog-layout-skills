# SMIC 0.18 µm RF/Analog (`smic18mmrf`) 版图工程与原生 PCell 适配指南

本指南说明如何以 [profiles/smic18mmrf.json](../profiles/smic18mmrf.json) 为基础，在 **180 nm 1P6M + 厚顶层金属 (`M6`) + `MIM20`** 工艺上完成从版图规划、原生 Virtuoso PCell 生成、六门禁内部预检到外部 Calibre DRC / LVS / Antenna 与 QRC / EMX 后仿签核的完整闭环。

> **免责与保密边界**：本指南与 `profiles/smic18mmrf.json` 仅包含公开可复用的抽象接口、原生 PCell 参数映射与环境变量占位符，不包含任何受 NDA 保护的 Foundry 原始规则文件、服务器内部路径或第三方商业 IP 版图数据。实际流片签核必须挂载你本地已获授权的官方 PDK 与签核 Deck。

---

## 1. 工艺金属栈与正交分层纪律（1P6M + Thick M6 + MIM20）

| 金属层 | 推荐方向 | 工程定位与推荐线宽 | 关键注意事项 |
|---|---|---|---|
| `M1` | 局部横向 / 器件互联 | 源漏/栅极局部连接、衬底/阱保护环（`>= 0.84 µm`） | 避免长距离跨模块走线 |
| `M2` | **竖直 (`V`)** | 细信号互联、器件列间跳线（`0.28–0.80 µm`） | 与 `M3` 严格正交以降低并行耦合 |
| `M3` | **水平 (`H`)** | 跨阵列信号总线、中等电流偏置线（`0.40–4.0 µm`） | 敏感高阻线两侧配套地屏蔽轨 |
| `M4` | **竖直 (`V`)** | 宏模块级互连、屏蔽背板、中等供电线（`0.60–10.0 µm`） | 宽线（`>= 10 µm`）须满足宽金属间距规则 |
| `M5` | **水平 (`H`)** | `MIM20` 下极板、低阻供电/接地主干、次顶层跨线 | 避免普通数字时钟跨越敏感 `MIM` 下方 |
| `M6`（厚金属） | 低阻主干 / 射频 | 射频信号线、电感线圈、大电流电源/地主干（`>= 2.60 µm`） | 最小宽/间距较粗，大电流换层须配大矩阵 `M6_M5` 通孔阵 |
| `M1B..M6B` | Fill Blockage | 敏感电感、射频核心、精密匹配阵列与高阻节点的 CMP 填充阻挡层 | 防止自动金属填充引入额外寄生电容与频偏 |

---

## 2. 原生 Foundry PCell 参数映射（严禁用手画矩形替代器件！）

在商业 180 nm 工艺中，晶体管/电阻/MIM/电感的识别层、LDE/WPE 标记、护环与版图-仿真一致性高度依赖原生 PCell。使用 `emit_virtuoso_skill(..., mode="pcell")` 时，底层会通过 `als_pcell_inst`（`dbCreateParamInstByMasterName`）实例化原生单元：

| 器件角色 | 原生 PCell | 核心尺寸参数 | 关键可靠性参数 |
|---|---|---|---|
| 1.8V 标准 NMOS / PMOS | `n18_ckt` / `p18_ckt` | `fw`, `l`, `fingers`, `m` | 统一单元指宽；按需配置 `connectGates`、`connectSD`、`leftTap/rightTap`、`editLOD`、`wpeOption` |
| 1.8V 射频 NMOS / PMOS | `n18_ckt_rf` / `p18_ckt_rf` | `w`, `l`, `fingers`, `m` | 必须保留 `Guardring=t`；高频主路与普通偏置管严格区分选型 |
| 深 N 阱隔离 NMOS | `n18_dnw_ckt` | `fw`, `l`, `fingers`, `m` | 混合信号/噪声隔离场景开启 `DNW` 保护环（`rmDnwGR=nil`） |
| 高阻 / 无硅化物多晶电阻 | `rhrpo_ckt` / `rpposab_ckt` | `segW`, `segL`, `segments` | **开启 `leftDummy=t`、`rightDummy=t`、`cntOnDummy=t`**；单段长度严禁超过工艺上限（`100 µm`） |
| 2.0 fF/µm² MIM 电容 | `mim2_ckt` / `mim2_shield_rf` | `w`, `l`, `m`, `aratio` | 建议配合 `M1B..M6B` 填充阻挡层；在噪声允许场景下可 3D 垂直叠于有源区上方 |
| 垂直 PNP BJT | `pnp18` / `pnp18_mis_ckt` | `w`, `l`, `m` | 发射极 `E` 位于中心 `M1` 岛，基极 `B` / 集电极 `C` 为同心外环；LVS 按面积识别为 `pnp18a4` / `pnp18a25` / `pnp18a100` |
| 射频螺旋电感 | 工艺库原生 RF 电感 | 按 EM 仿真与 PDK 选型 | 底部禁止自动金属填充，必要时配图案化地屏蔽（PGS）并走 EMX 提取 |
| 原生通孔定义 | `M1_AA`, `M1_GT`, `M1_SUB`, `M1_NW`, `M2_M1..M6_M5` | `cutRows`, `cutColumns` | **消灭单通孔**：普通信号 `>= 2` 孔（`1x2`/`2x2`），电源与大电流 `>= 4` 孔乃至大阵列 |

### 2.1 原生 OA PCell 标定要点（避免常见 DRC/LVS 踩坑）

1. **`mim2_ckt` 端子出线与离板下孔**：在原生 OA `mim2_ckt` 中，`PLUS` 与 `MINUS` 的实际封装引出端均位于顶层 `M6`（底板内部已通过自带 `V5` 引至 `M6` 悬臂区）。严禁直接在 MIM 介质区或底板悬臂内叠打额外 `M6_M5` 通孔（会触发 MIM 通孔最小间距规则），正确做法是**先用 `M6` 水平拉出电容边界外再下 `M6_M5 -> M5_M4 -> M4_M3` 多孔通孔栈**。
2. **跨实例 S/D 共享 MOS (`leftAbut` / `rightAbut`)**：当 `n18_ckt` / `p18_ckt` 启用 `connectSD="Both"` 时，源极 `S` 的公共横向 `M1` 桥位于有源指上方（高于漏极 `D` 指端，低于栅极 `G` 条）。连接横向供电总线时必须通过真实 OA 端子回读锁定最高 `Y` 的 `S` 横桥，切勿按首条竖向 `S` 指下沿平推（否则会把 `D` 指短接到电源）。
3. **1:N 同心 PNP 阵 (`pnp18`)**：采用中心参考管 + 外围同心环绕（如 3×3 排布 1:8），`B`/`C` 同心环在 `E` 岛下方净空区用 `M1` 短接至地，`E` 岛上孔经 `M2/M3` 同心环对称引出。

---

## 3. 流片级版图工艺清单（来自商业 0.18 µm / 90 nm 收发机实战提炼）

在进入 `smic18mmrf` 实际画图前，推荐把以下 6 条经过真实流片验证的工程纪律作为默认基线：

1. **统一原子单元管 + 单轴栅极朝向**：
   - 同一匹配阵列（差分对、电流镜、级联运放）内将所有匹配 MOS 量化为**相同单指宽度 `fw` 与沟道长度 `l`**；
   - **绝不在同一匹配组内混用 0°/180°（竖栅）与 90°/270°（横栅）朝向**（已纳入 Gate 4 自动检查 `ORIENTATION_AXIS_MISMATCH` 与 `INCONSISTENT_UNIT_SIZE`）；
   - 高精度电流舵 DAC 电流源阵列推荐全部单元与外围 Dummy 采用完全一致的 `R0` 朝向，并配置 **25%–60%** 的完整边缘 Dummy 单元。
2. **精确对称原点与中心差分脊柱**：
   - 垂直信号流的差分模块以 **`X = 0`** 为绝对镜像中心轴（水平信号流以 `Y = 0` 为中心轴），在左右镜像器件之间预留 **`2–4 µm` 中心差分走线脊柱**。
3. **近乎 100% 多孔冗余（零单孔）**：
   - 商业流片模块中标准信号换层普遍做到 `95%–100%` 多孔（`1×2`、`1×3`、`2×2` 起步），电源与射频主干打 `4×4`、`6×8`、`8×8` 以上矩阵阵。
4. **双腔衬底隔离墙 + 去耦隔离带 + 主动天线二极管**：
   - 数字译码/开关阵与模拟精密核心（带隙 BJT、电阻阵、高阻运放）之间使用**贯通全高的宽衬底接触隔离墙**或 **`DECOUPLE_MOS` 去耦电容墙**，同时完成供电去耦与衬底噪声隔离；
   - 长金属栅极、大电容阵列与射频输入栅极主动插入**天线二极管（Antenna Diode）**，而非仅依赖跳层。
5. **通过 3D 堆叠与 Decap 填缝实现高紧凑度（而非盲目压榨 100% 器件占比）**：
   - 真实流片模拟模块的裸器件包围盒占比（`Device Footprint Ratio`）通常在 **55%–85%**——剩余空间用于保护环、中轴脊柱、屏蔽线与宽电源轨；
   - 压面积的正确做法是：**MIM 合法垂直叠于有源区上方** + **用本地 MOSCAP/Decap 填满架构缝隙与边角空位**。
6. **非侵入式独立 Dummy Fill 架构**：
   - 核心电路版图始终保持干净（方便 LVS、QRC PEX 与多轮版图迭代）；
   - 敏感区域预先铺好 **`M1B..M6B`** Fill Blockage，最终流片前再在顶层外挂独立的 `*_DM` / `*_DODPO` 平坦化填充封装层。

---

## 4. 本地运行与 Cadence Virtuoso / Calibre 签核闭环

### Step 1：运行内建 `smic18mmrf` 原生 PCell 示例
```bash
python examples/04-smic18mmrf-pcell-mirror/build.py
python scripts/verify_layout.py \
  --layout examples/04-smic18mmrf-pcell-mirror/out/smic18mmrf_abba_current_mirror.layout.json \
  --pdk profiles/smic18mmrf.json \
  --gds examples/04-smic18mmrf-pcell-mirror/out/smic18mmrf_abba_current_mirror.gds \
  --preview examples/04-smic18mmrf-pcell-mirror/out/layout_preview.png \
  --strict
```

### Step 2：在实验室 Virtuoso IC618 中回放原生 PCell SKILL
将 `backends/virtuoso/analog_lay_lib.il` 与生成的 `*_pcell.il` 复制到实验室工作目录后：
```bash
virtuoso -nograph -replay smic18mmrf_abba_current_mirror_pcell.il
```
> 建议你在本地把真实实验室规则路径写入受 `.gitignore` 保护的 `profiles/smic18mmrf.local.json`（切勿提交至公开仓库），或在 shell 中导出环境变量：
> `SMIC18MMRF_PDK_DIR`、`SMIC18MMRF_CALIBRE_DRC`、`SMIC18MMRF_CALIBRE_ANTENNA`、`SMIC18MMRF_CALIBRE_LVS`、`SMIC18MMRF_QRC_TYP`、`SMIC18MMRF_EMX_KIT`。

### Step 3：导入外部 Foundry 签核结果，推进三层状态机
当 Calibre DRC、Calibre Antenna、Calibre LVS 与 QRC 分布式 PEX 后仿全部真实通过后，使用与当前 `layout_sha256` 绑定的 `external_signoff.json` 回填验证：
```bash
python scripts/verify_layout.py \
  --layout <cell>.layout.json \
  --pdk profiles/smic18mmrf.json \
  --gds <cell>.gds \
  --preview <cell>_preview.png \
  --external-signoff external_signoff.json \
  --visual-review PASS \
  --human-approval PASS \
  --require-tapeout-ready
```
只有当所有外部签核哈希严格匹配当前版图版本时，系统才会放行 `TAPEOUT_READY`。
