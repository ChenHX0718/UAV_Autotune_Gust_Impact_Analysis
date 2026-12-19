# 姿态跟踪测试

## AR20 滚转基准（2026-12-19）

UAV_A 默认读取仓库内的 AR20 刚体惯量和 15 项横侧向导数。常规仿真不提前发指令。执行 `run('tracking_test/run_x6pro_timing_ar20.m')` 可依次对照旧 XFLR5 与新 AR20 参数，两组仅将滚转指令提前 40 ms，记录 1 ms 原生 PWM。详见[版本说明与离线报告](reports/ar20_20261219/README.md)。

## UAV_A 副翼行程修正（2026-12-19）

左右副翼的安装行程均为 ±20°。模型保留原始 PWM 标定曲线的形状，分别对中立点两侧归一化，再按新行程换算实际偏角。飞控输出通道、方向和中立 PWM 不变。副翼时间常数为 35 ms，纯延迟为 4 ms。

从工程根目录在 MATLAB 执行 `run('tracking_test/run_x6pro_aileron20.m')` 可复跑原 XFLR5 参数的未提前 X6 Pro 转弯对照组。入口先检查左右副翼的中立与端点，结果位于 `results/*_T1_Aileron20_x6pro_native/`。运行记录的 `aileron_limits_deg` 两行依次为左、右副翼的最小和最大偏角。

2026-12-18 的副翼时间常数和惯量归档采用修正前的行程。归档离线复算仍保留原结果。用当前模型重新扫描时应从新批次开始，保留 `reuseArchived35 = false`，避免混用不同行程。

## 展向质量分布与转动惯量敏感性

**直接查看已完成结果**　下载后用浏览器打开 [inertia.html](reports/inertia_20261218/inertia.html)。网页已内嵌 13 组惯量的曲线和指标。另见[结果、图解与离线复核方法](reports/inertia_20261218/README.md)。只有需要新仿真时才执行下面的 MATLAB 入口。

从仓库根目录在 MATLAB 执行 `run('tracking_test/run_x6pro_inertia.m')`。使用与[副翼分析](baselines/x6pro_turn/README.md)相同的 MATLAB、Python、WSL 和 ArduPlane 环境。代码从仓库读取指令、202 项参数及实飞参考，无需本机的原始 BIN、历史转弯数据或旧仿真目录。T1、T2 为本次惯量试验的编号，与通用跟踪测试中的编号独立。

- 本版扫描 Iₓ 相对 7.53261 kg·m²（旧归档为 7.533 kg·m²） 的 0、±2%、±5%、±10%、±15%、±20%、±30%。I_z 同步增加相同绝对量，Iᵧ、xz 项、质量和重心不变。只在仿真副本设置惯量，不更改保存的飞机模型。
- 每组单独启动两个闭环，均预热 20 s。T1 回放实飞转弯指令，取 1513–1530 s。T2 保持配平俯仰，滚转按 0°、10°、0°、−10°、0° 各保持 10 s。固定 35 ms 副翼时间常数及 4 ms 纯延迟。
- 在 `results/X6Pro_inertia_*/` 查看 `status.txt`。每次通过后，`T1_A07.txt` 等文件记录该次仿真的相对目录名。正常中断后重新执行入口可续跑。若 MATLAB 异常退出留下 `running.lock`，先确认原批次已停止，再移除对应批次的锁文件。需完全重跑时将入口的 `newInertiaCampaign` 设为 `true`。
- 以模型真值对同一指令的响应为主。T1 比较换向后 3 s 的角速度负峰、17 s 内的最大同刻角差和请求角跟踪 RMSE。T2 比较四个阶跃各自的峰值和瞬态指标，并对全程计算同刻角差及跟踪 RMSE。实飞 IMU、姿态和行程换算前的 C1、C5 只用于 T1 的对照记录。

批次结束后自动生成 `inertia.html`、`inertia_summary.csv`（两项联合判定）、`inertia_performance.csv`（各项最不利变化）、`inertia_events.csv`（换向和四次阶跃）、`inertia_flight_comparison.csv`（实飞对照）、两份时序表及 `provenance.json`。如需独立复算，在仓库根目录执行下列 PowerShell 命令。仿真期间可在第二行末尾加 `--partial` 核对已完成工况，输出到批次的 `progress` 子目录。

```powershell
$batch = Get-ChildItem tracking_test/results -Directory -Filter 'X6Pro_inertia_*' | Sort-Object Name | Select-Object -Last 1
python -X utf8 tracking_test/helpers/x6pro_inertia.py --campaign $batch.FullName
python -X utf8 -m unittest discover -s tracking_test/helpers -p "test_x6pro*.py" -v
```

判据和计算方式在离线报告末尾。结果只能说明上述测试点的响应变化。无风、固定质量和重心的模拟没有覆盖实际修补导致的其他变化。

## 在另一台电脑复现副翼时间常数分析

从仓库根目录执行以下命令。两种方式均不需要原始飞行日志或旧结果目录。详见 [基准包、依赖和运行说明](baselines/x6pro_turn/README.md)。

- 用 Python 直接重算四组结果和网页，运行 `python -X utf8 tracking_test/helpers/x6pro_tau_replay.py`。
- 用 MATLAB、Simulink 和 SITL 重新运行闭环，执行 `run('tracking_test/run_x6pro_tau_sweep.m')`。本版需四组全跑，保持 `reuseArchived35 = false`。
- 只想看已发布的结果，可打开 [副翼分析原始报告](reports/aileron_tau_20261218/README.md)。

## 零一 X6 Pro 实飞回放和 IMU 对照

从仓库根目录在 MATLAB 命令窗口运行以下脚本。开始前关闭同名 Simulink 模型。脚本只连接项目固定版本的本地 SITL，使用本地日志，不向实机写参数。

```matlab
run('tracking_test/run_x6pro_validation.m')
```

需要下文所列 MATLAB 和 WSL 环境，另需 Windows 的 Python 能导入 numpy、pandas、scipy 和 matplotlib。原始 `data/00000015.BIN`、解析导出、回放窗口及 2026-11-16 的 B 组回放均保存在本机。Git 忽略这些大型输入与结果。只有代码的全新检出还需补齐这些数据。

脚本在 `results/X6Pro_年月日_时分秒_毫秒` 下记录本次 `runs.txt`。每组的原始文件在列表指向的独立目录中。完成后自动打开 `x6pro_comparison.html`。直接双击也能离线查看，图例可切换曲线。页面内嵌绘图数据，另附 CSV 和源码摘录的相对路径。

| 组别 | 飞控配置 | JSON 频率 | 片段 |
|---|---|---|---|
| 旧 B | 历史部分实飞参数，含当时的传感器覆盖项 | 50 Hz | 旧转弯、旧巡航 |
| X6 对照 | 实飞有效配置，SITL 原生传感器 | 50 Hz | 转弯 |
| X6 新接口 | 与对照相同 | 1000 Hz | 转弯、巡航 |

先比较两组 X6 转弯以单独检查更新频率。脚本核对两组命令、通信配置和启动参数，只有内层更新频率允许不同。巡航的 B 与新接口同时存在控制配置和接口差异。目标取自实飞 AUTO 的 ATT.DesRoll 和 ATT.DesPitch，在 FBWA 中重放。每次仿真从配平状态独立预热至少 20 秒，通过后先跟踪 10 秒再统计。巡航为日志 1470 至 1510 秒，完整转弯为 1513 至 1530 秒，换向零点为 1517.770335 秒。未强制匹配全部初始状态，未重放实飞风场或航迹外环。

### 如何看换向对照

有 X6 新接口转弯数据时，网页默认显示「副翼 PWM」。按项目通道定义，C1 为左副翼，C5 为右副翼。实飞和仿真默认都取飞控 RCOU 原始脉宽。可将仿真来源切换到同一轮回放的 `native_link.csv` 中换算前的 C1、C5，不使用 `plant_C1`、`plant_C5`。转弯段按统一时间轴比较，每条记录保持到下一条，按各段持续时间计算差值，最大绝对差会受采样时刻影响。

`turn_pwm_summary.csv` 包含完整转弯 17 秒、换向后 3 秒和换向后 0.4 秒三个窗口。 `turn_pwm_intervals.csv` 保存每个时间段的原值、差值、记录时刻及持续时间。source 为 rcou 或 native，时间和脉宽均使用微秒，差值为仿真减实飞。带载响应示意图仅演示一阶模型，调整滑块不影响回放。

「闭环回放」用同一纵轴并排画出两组 X6 的模型滚转角速度和 IMU0 记录。空心点和实心点分别对应换向后 3 秒内的模型负峰和 IMU 负峰。先比较每组内部的峰值时差和幅值比，再向下查看与实飞的差异。完整转弯的角速度 RMSE 覆盖 17 秒。峰值间隔受记录节拍和波形影响，不能直接用作传感器的固定延迟。

报告核对两组转弯的固件二进制摘要、指令表和配置。X6 的控制参数同时与飞控回读表和 DataFlash 的 PARM 记录比对。报告还逐帧比较模型与外层 JSON 的三轴角速度，并用两种滤波系数复算 50 Hz 接口的滚转角速度记录。输出表中 `request_negative_ms` 和 `target_negative_ms` 分别表示回放指令与飞控 ATT 目标首次转负的记录时间，相对实飞换向时刻计算。

### 如何核对参数和时间

- `helpers/x6pro_parameters.py` 按两个窗口的有效 PARM 生成 `configs/x6pro_controller.param`。回放保持 `INS_GYRO_FILTER=20`、`SCHED_LOOP_RATE=50` 及实飞姿态控制、混控、通道和相关配置。设备 ID、板卡安装方向、硬件零偏、端口及实机校准不移植。SITL 接收机体系数据。原有 MATLAB 传感器误差参数不注入这两种 X6 配置。各通道按实飞行程比例和方向转换至原模型标定，未重新辨识舵机。
- `helpers/x6pro_link.py` 保留模型 50 Hz 的状态交换和控制节拍。新接口在已完成的相邻状态间插值，每个 20 ms 区间向 SITL 发送 20 帧，第一段保持首状态。RC 指令在区间末端才更新。插值不增加动力学带宽。子帧数不代表零一飞控硬件采样率。
- 每组可查 `native_link.csv` 中的原生帧号及 PWM 映射、`sitl_sensor_clock.txt` 中的固件版本及源码、`parameter_validation.csv` 中的飞控回读。报告的 `controller_readback.csv` 汇总实飞与各组回读，`closed_loop.csv` 是闭环指标，`interface.csv` 只对应固定旧模型输入的独立滤波计算。
- `helpers/x6pro_report.py` 复算固件逐帧累加的整数微秒时钟，按原始 TimeUS 精确查回 JSON 帧号，再扣除首帧的 20 ms 起点差。姿态比较按实飞 ATT 时间使用最近的有效历史样本，角速度比较插值到被比较的 IMU 时刻。峰值时间差取自各自的原生样本，不做互相关移相。页面中同输入计算的误差与闭环误差分开。

在工程根目录的 PowerShell 中可执行 `python -m unittest discover -s tracking_test/helpers -p test_x6pro_link.py`。已完成的仿真仅需重建网页时，执行 `python -X utf8 tracking_test/helpers/x6pro_report.py --campaign "结果目录的绝对路径"`。没有 `--campaign` 时只生成旧 B 与独立接口测试。

## 单独运行自定义跟踪

在本机 MATLAB R2024b 的命令窗口运行：

```matlab
run('tracking_test/run_tracking_test.m')
```

使用副本。入口执行前请关闭同名 Simulink 模型，避免 MATLAB 复用已加载的其他版本。需要现有项目的 Simulink、Aerospace Blockset 和 Instrument Control Toolbox（`udpport`），以及 Ubuntu-24.04 WSL 中已固定到 Plane-4.7.0（1511f271）的 ArduPlane SITL 和项目已有的 `venv-ardupilot`。入口运行独立仿真。JSON 使用本机 Windows–WSL 私有虚拟网卡，飞控控制与遥测走 WSL 回环。

## 自定义姿态

打开 `run_tracking_test.m` 并修改开头的 `cfg`。默认是滚转多阶跃。设 `cfg.suite = true` 可依次运行 T0–T3，每次独立初始化。设为 `false` 使用自己的指令表。可改 `cfg.name` 给结果起名字。

- 多阶跃使用 `type = "table"`、`interpolation = "previous"`，在 `time_s`、`roll_deg` 和 `pitch_deg` 填长度相同的数组。首个时间为 0，后续时间严格递增，末值保持到 `duration_s`。使用 `"linear"` 可在各点间线性变化。
- 斜坡使用 `type = "ramp"`。指令从 `offset_deg` 开始，以 `rate_deg_s` 的速率大小变化，累计变化达到 `amplitude_deg` 后保持。幅值可为负。向量顺序为滚转、俯仰。
- 正弦使用 `type = "sine"`，通过 `amplitude_deg`、`period_s` 和 `offset_deg` 分别指定两轴幅值、周期和偏置。
- `pitch_mode = "offset_from_trim"` 时，俯仰 2° 表示比本次配平俯仰高 2°。`"absolute"` 直接输入绝对俯仰角。绘图统一使用绝对角度。
- `cfg.warmup_s` 是最短预热时间，正式段以实际通过预热检查的时间为 0 s。预热和正式时长以 0.02 s 为单位。默认留空 `cfg.initial.airspeed_mps` 以采用工程默认配平，设指定空速时须通过配平及运行条件检查。油门沿用工程的配平油门加空速误差比例修正。FBWA 姿态指令旁路了高度和航迹外环，空速和高度由原动力学演化。
- 自定义跟踪和单独的日志回放默认使用 `"x6pro_native"`。保留 `"project_original"` 和 `"flightlog_matched"` 复现历史 A、B 组。旧 B 只叠加 `configs/flightlog_matched.param` 的部分参数。

例如，用正弦同时测试滚转和俯仰，设 `cfg.suite = false`，再修改这些值：

```matlab
cfg.command.type = "sine";
cfg.command.pitch_mode = "offset_from_trim";
cfg.command.amplitude_deg = [5 1];
cfg.command.period_s = [24 24];
cfg.command.offset_deg = [0 0];
cfg.duration_s = 48;
```

入口对绝对指令限幅、表长度和时间顺序做检查。连续指令的变化率过大时会提示。阶跃保留给定的跳变。油门补偿、限幅、RC 量化和飞控状态均可能造成控制器实际目标与请求角不同。

## 查看结果

入口在终端打印每个结果文件夹，路径位于 `tracking_test/results`。开启 `plot_live` 时，MATLAB 在每次仿真结束后自动显示完整图，闭环期间无需等待绘图刷新。先看滚转、俯仰目标与响应图，再看误差、空速、高度和舵面辅助图。运行中止时先读 `run_record.json` 及该目录下的控制台日志。

- 用户请求是入口换算后的绝对角，飞控目标来自 ArduPlane，模型真实响应来自 Simulink，飞控估计为单独曲线。飞控目标和真值之差作为主要误差，同时保留请求角到飞控目标及模型真值的误差。缺失通道或未经鉴别的目标不参与相应指标。
- `metrics.csv` 给出有效正式时间内的采样点 RMSE 和最大绝对误差。`step_metrics.csv` 给出定值阶段的末段平均误差、超调和调节时间。对完整阶段，用实际目标末尾 20% 中位数标定该阶段目标。调节带为 ±max(0.5°, 阶跃幅度的 5%)，要求实际目标稳定在标定值 ±0.1° 内，误差连续保持到下次切换至少 1 秒。零幅值不计百分比超调，缺段或跨切换未收敛均有单独状态。
- `trace.csv` 和 MAT 保存用于分析的时序。模型时间、飞控时间及通信证据见每次运行的原始文件。`sample_timing.csv` 和 `diagnostics.csv` 分别记录采样和异常。图保存为 PNG，通常同时保存可编辑 FIG。
- 实飞图及片段指标单列在日志分析结果中。其时间轴使用飞控启动后的秒数，仿真使用模型时间。两者未做响应时移。
