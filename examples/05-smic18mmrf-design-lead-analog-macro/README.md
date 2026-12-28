# Example 05 · SMIC 0.18 µm (`smic18mmrf`) 电路设计负责人层次化示范宏模块

本示例把 [docs/DESIGN_LEAD_PLAYBOOK.md](../../docs/DESIGN_LEAD_PLAYBOOK.md) 中的全部核心流片工程能力浓缩进一个可直接运行、通过六门禁与原生 Virtuoso PCell 导出的 `smic18mmrf` 层次化示范宏模块：

1. **1:8 3×3 共质心比例偏置核**（`place_common_centroid_ratio`）：中心 1 颗参考单元 + 外圈 8 颗比例单元 + 两侧绑地 Dummy，一阶质心误差 `0.000 µm`，严格定心在 `X = 0.00 µm`；
2. **双端栅引出差分核心**（`double_sided_gate=True`）：上下双端多晶栅接触（等效栅阻 $R_g$ 降为 1/4），与下方 1:8 核心共享 **`X = 0.00 µm` 多级对称链（`ChainSymmetrySpec`）**；
3. **自顶向下接口引脚契约（`InterfaceContract`）**：模拟核心与右侧可编程 MIM 电容阵在公共竖直边界以 `0.000 µm` 对齐偏差、同层同宽等节距零交叉对接；
4. **可编程二进制 MIM 电容阵**（`place_binary_cap_array`）：`[1, 2, 4]` 二进制权重 + 外圈并联工作固定单元（`FIXED_UNIT_EDGE`）+ 上下真实短接 Dummy（`TRUE_DUMMY`）+ 自动 `M1B..M6B` CMP 填充阻挡；
5. **双保护环 + DNW 深 N 阱隔离**（`place_double_guard_ring(..., use_dnw=True)`）+ **100% 多孔冗余** + **逐段镜像差分布线** + **原生 `smic18mmrf` Virtuoso PCell SKILL 导出**。

## 运行与严格验证

```bash
python examples/05-smic18mmrf-design-lead-analog-macro/build.py
python scripts/verify_layout.py \
  --layout examples/05-smic18mmrf-design-lead-analog-macro/out/smic18mmrf_design_lead_macro.layout.json \
  --pdk profiles/smic18mmrf.json \
  --gds examples/05-smic18mmrf-design-lead-analog-macro/out/smic18mmrf_design_lead_macro.gds \
  --preview examples/05-smic18mmrf-design-lead-analog-macro/out/layout_preview.png \
  --strict
```
