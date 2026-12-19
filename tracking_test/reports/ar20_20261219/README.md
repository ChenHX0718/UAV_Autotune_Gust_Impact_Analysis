# AR20 滚转仿真基准 · 2026-12-19

后续阵风影响分析以本版 UAV_A 为基准。采用 AR20 未变形刚体的机体系惯量和横侧向导数，保留原模型纵向气动、阻力、几何、推进与飞控设置。左右副翼从中立点分别缩放至 ±20°，保留 PWM 标定曲线形状、通道方向、35 ms 时间常数和 4 ms 纯延迟。

[离线交互报告](timing_ar20.html) · [参数对照](parameters.csv) · [闭环指标](closed_loop_metrics.csv) · [实飞与仿真曲线](closed_loop_samples.csv)

![换向后滚转角速度与滚转角](roll_comparison.png)

## 如何读这次对照

实飞为 X6 Pro 的 AUTO 转弯，仿真在无风 FBWA 下回放同一段实飞目标。比较窗为日志 1513 至 1530 s，换向零点为 1517.770335 s。三组仿真均为 ±20° 副翼、14.08 m/s 初始空速和相同的 202 项实飞飞控参数。三组均完成闭环，正式段各 1359 个有效样本，未丢包。输出时钟未按响应曲线平移。

| 曲线与数据标识 | 角速度负峰 °/s | 到峰 ms | 换向后 3 s 角速度 RMSE °/s | 全段角速度 RMSE °/s | 全段滚转角 RMSE ° |
|---|---:|---:|---:|---:|---:|
| 实飞 `Flight` | −30.44 | 278.8 | — | — | — |
| 原回放 `Aileron20`，XFLR5 | −31.31 | 361.7 | 3.044 | 1.374 | 0.581 |
| 提前 40 ms `Preview40`，XFLR5 | −31.26 | 321.7 | 1.404 | 0.763 | 0.516 |
| **本版基准** `Preview40_AR20` | **−31.86** | **321.7** | **1.395** | **0.761** | **0.545** |

两组采用相同提前量时，角速度负峰相差 0.60°/s。AR20 的全段角速度误差相近，负峰偏差和滚转角误差略大。选择 AR20 是为了统一后续研究的参数来源。这段对照仅支持当前转弯工况，不能据此判断阵风力矩预测或弹性响应的精度。

## 哪些设置会影响后续仿真

- [AR20_lateral.json](../../../model/aircraft/UAV_A/input/aero_data/AR20_lateral.json) 保存本次闭环使用的全精度参数、原始 AR20.json 的 SHA-256、行列定义和符号约定。矩阵为机体系重心惯量，xz 元为 −0.03591 kg·m²。五行依次为侧滑角、无量纲滚转速率、无量纲偏航速率、副翼、方向舵，三列为 CY、Cl、Cn。参考速度 13 m/s。方向舵三项已按偏航力矩方向换号，勿重复换号，正偏对应关系仍待实测。
- 默认调用 `uav_config("UAV_A")` 使用 AR20。仅在旧版对照时指定 `uav_config("UAV_A",14.08,"XFLR5")`。两者都使用修正后的副翼行程。12 月 18 日的敏感性分析归档保留当时的模型与行程。
- **40 ms 只用于已知滚转指令的离线对照**。常规仿真、反馈、舵机延迟和自主生成的阵风输入均不提前。36 次较大目标变化的 ATT 记录延迟中位数从 62.221 ms 降至 22.221 ms。AR20 换向时的原生 PWM 在 +1.665 ms 出现明显变化，模型于 +9.665 ms 收到，ATT 在 +21.665 ms 才记录新目标。实飞 RCOU 约 25 Hz，无法直接推出实际舵面运动时刻。
- [固定 PWM 对照](pwm_events.csv) 是四状态横侧向模型的独立复算。123 次事件统计与上方三次闭环试验分开解释。

## 复跑

在已配置 MATLAB、Simulink、Python、WSL 和 ArduPlane 的仓库根目录执行。所需参数已随仓库保存，无需同级 AR20_rigid 目录或原始飞行 BIN。运行前关闭已加载的原始 Simulink 模型。

```matlab
setup_project
disp(test_configuration())
run('tracking_test/run_x6pro_aileron20.m')
run('tracking_test/run_x6pro_timing_ar20.m')
```

第一条回放脚本生成 XFLR5 未提前组，第二条按顺序生成提前 40 ms 的 XFLR5 和 AR20 组。新结果位于 `tracking_test/results`，查看各组的 `run_record.json`、`trace.csv` 和两组提前回放的 `native_timing.csv`。归档来自本次已完成的对照试验，参数从该次 AR20 运行记录提取并逐项核对原文件。之后复跑不会覆盖此处归档。

无需 MATLAB 即可用 Python、NumPy 和 pandas 检查归档参数、时序和误差指标。

```powershell
python -B -m unittest discover -s tracking_test/helpers -p "test_x6pro_ar20.py"
```
