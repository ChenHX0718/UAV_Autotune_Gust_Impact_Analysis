# 姿态跟踪测试

在本机 MATLAB R2024b 的命令窗口运行：

```matlab
run('E:\模型搭建\稳定飞行控制\UAV_Autotune_v5_4_1_Validation_Fix\tracking_test\run_tracking_test.m')
```

使用副本。入口执行前请关闭同名 Simulink 模型，避免 MATLAB 复用已加载的其他版本。需要现有项目的 Simulink、Aerospace Blockset 和 Instrument Control Toolbox（`udpport`），以及 Ubuntu-24.04 WSL 中已固定到 Plane-4.7.0（1511f271）的 ArduPlane SITL 和项目已有的 `venv-ardupilot`。入口运行独立仿真。JSON 使用本机 Windows–WSL 私有虚拟网卡，飞控控制与遥测走 WSL 回环。

## 自定义姿态

打开 `run_tracking_test.m` 并修改开头的 `cfg`。默认是滚转多阶跃。设 `cfg.suite = true` 可依次运行 T0–T3，每次独立初始化。设为 `false` 使用自己的指令表。可改 `cfg.name` 给结果起名字。

- 多阶跃使用 `type = "table"`、`interpolation = "previous"`，在 `time_s`、`roll_deg` 和 `pitch_deg` 填长度相同的数组。首个时间为 0，后续时间严格递增，末值保持到 `duration_s`。使用 `"linear"` 可在各点间线性变化。
- 斜坡使用 `type = "ramp"`。指令从 `offset_deg` 开始，以 `rate_deg_s` 的速率大小变化，累计变化达到 `amplitude_deg` 后保持。幅值可为负。向量顺序为滚转、俯仰。
- 正弦使用 `type = "sine"`，通过 `amplitude_deg`、`period_s` 和 `offset_deg` 分别指定两轴幅值、周期和偏置。
- `pitch_mode = "offset_from_trim"` 时，俯仰 2° 表示比本次配平俯仰高 2°。`"absolute"` 直接输入绝对俯仰角。绘图统一使用绝对角度。
- `cfg.warmup_s` 是最短预热时间，正式段以实际通过预热检查的时间为 0 s。预热和正式时长以 0.02 s 为单位。默认留空 `cfg.initial.airspeed_mps` 以采用工程默认配平，设指定空速时须通过配平及运行条件检查。油门沿用工程的配平油门加空速误差比例修正。FBWA 姿态指令旁路了高度和航迹外环，空速和高度由原动力学演化。
- `"project_original"` 使用工程控制参数。`"flightlog_matched"` 只叠加 `configs/flightlog_matched.param` 里的已核对参数。两套方案的模型、舵机接口及同名工况的输入一致。B 方案是部分参数迁移。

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
