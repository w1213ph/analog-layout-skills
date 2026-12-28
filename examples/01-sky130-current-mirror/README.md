# Example 01 — SKY130 2D ABBA 共质心电流镜（零基础入门）

本案例演示新手如何在 **5 秒内、无需 Cadence** 生成一个严格满足流片级匹配与物理可靠性标准的 `1:1` 精密 NMOS 电流镜：

- **2D ABBA 共质心阵列**（`Row0: D-A-B-B-A-D`，`Row1: D-B-A-A-B-D`），质心误差 `ΔX = 0.000 µm, ΔY = 0.000 µm`；
- **左右全包接地 Dummy 管**（防御 LOD 扩散区应力与刻蚀边缘效应）；
- **双边完全镜像布线**（`IREF` 与 `IOUT` 沿对称中轴 `X_sym` 镜像走线，过孔数完全相等 `Δvias = 0`，长度与寄生高度平衡）；
- **闭环 PSUB 保护环 + 2×2 冗余电源通孔 + 关键信号双孔冗余**；
- **双后端同步输出**：标准二进制 `.gds` + 通用 Cadence Virtuoso `.il` 脚本 + 高清诊断预览图 `layout_preview.png` + 六重门禁报告 `signoff_report.md`。

```bash
python examples/01-sky130-current-mirror/build.py
```
