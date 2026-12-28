# Example 02 — SKY130 全对称 Folded-Cascode OTA（3D MIM 叠层 + WPE 对称 + 屏蔽高阻节点）

本案例演示中阶精密模拟放大器如何在**保持单向美学信号流与高面积利用率**的同时，做到后仿性能几乎不退化：

- **4 级中轴对称堆叠**（从下至上）：NMOS 电流沉（2D ABBA） → NMOS 折叠共源共栅（1D ABBA） → PMOS 差分输入对（2D ABBA + 共享对称 N-Well，`ΔWPE = 0.000 µm`） → PMOS 尾电流源（居中坐落在热对称中轴线上）；
- **3D MIM-over-Active 垂直省面积**：将补偿 MIM 电容阵（M3/MIM/M4）合法叠放在安静的底层 NMOS 电流沉上方，并显式注册 **CMP Fill Keepout Zone**；
- **全物理对称输入线 + 双侧屏蔽高阻输出**：`INP/INN` 沿中轴镜像出线（`Δvias = 0`），高阻节点 `VOUT` 两侧由 `AVSS` 静默屏蔽线包夹且 0 噪声跨层穿越；
- **全量 6 门禁 + 7 项 BeyondDRC+ `100/100` 通过**。

```bash
python examples/02-sky130-folded-ota/build.py
```
