# 副翼时间常数分析的复现数据

转动惯量试验也使用这里的回放指令。附加的 `flight_aileron_pwm.csv` 只保留实飞 RCOU 的 TimeUS、C1、C5 共 428 行，覆盖 17 s 转弯及边界保持所需的相邻样本。已按 ByteOffset 核对原始 BIN。惯量分析脚本在使用前校验文件摘要，两列 PWM 均为映射到模型舵机行程之前的微秒值。

本目录保存 35 ms 基准和 50、70、100 ms 三组仿真中用于分析的信号。无需复制原电脑的 `data/`、`results/`、实飞 BIN、历史 B 组或巡航仿真。以下命令均从仓库根目录运行，仓库可以换盘符和目录名。

## 1. 用原仿真信号重算

适合先在新电脑核对结果。Windows Python 参考环境为 Python 3.11.9、NumPy 2.1.3、pandas 2.2.3、SciPy 1.14.1。环境已有这些依赖时可跳过第一行。

```powershell
python -m pip install numpy==2.1.3 pandas==2.2.3 scipy==1.14.1
python -X utf8 tracking_test/helpers/x6pro_tau_replay.py
```

终端会打印新网页路径。每次创建独立的 `tracking_test/results/tau_offline_*/`，生成交互报告 `turn_tau.html`、指标表 `turn_tau_summary.csv`、曲线表 `turn_tau_samples.csv` 和来源记录 `provenance.json`。只使用 [已发布曲线](../../reports/aileron_tau_20261218/turn_tau_samples.csv) 中标为 F 的实飞对照。仿真曲线、舵角复算、PWM 峰值和所有统计量均从归档信号重新计算。实飞曲线保留 7 位小数，RMSE 最末几位可能与原表不同。

以下测试在临时目录重算并与[原试验](../../reports/aileron_tau_20261218/README.md)逐项比对，允许指标绝对误差不超过 1e-7。

```powershell
python -X utf8 -m unittest discover -s tracking_test/helpers -p "test_x6pro_tau*.py" -v
```

## 2. 重新运行 MATLAB、Simulink 和 SITL 闭环

需要上述 Python 环境、MATLAB R2024b、Simulink、Aerospace Blockset、Instrument Control Toolbox 和 WSL2 的 Ubuntu-24.04。MATLAB 的 `system('python --version')` 需能找到安装依赖的 Python。使用项目原有的 WSL 默认非 root 用户，固定 ArduPlane 4.7.0 提交 `1511f27194f1dcc3728270883047bdf022b3fd53`，仓库与虚拟环境分别位于该用户的 `~/ardupilot-v5_1`、`~/venv-ardupilot`。

若尚未编译，先按项目要求准备 Ubuntu 24.04 环境（包括 Git、GCC 和项目脚本检查的发行版升级设置）。以下两条 PowerShell 命令会安装依赖、检出固定提交并编译 SITL。已有同名源码目录时，先确认其中没有未保存的个人修改。已配置好同版本的电脑可直接跳到 MATLAB。

```powershell
.\scripts\sitl\setup_wsl_ardupilot.ps1 -Distro Ubuntu-24.04
.\scripts\sitl\build_ardupilot_wsl.ps1 -Distro Ubuntu-24.04
```

在 MATLAB 中把当前目录切换到仓库根目录，关闭已打开的同名 Simulink 模型，执行

```matlab
run('tracking_test/run_x6pro_tau_sweep.m')
```

[扫描入口](../../run_x6pro_tau_sweep.m) 默认重新运行 35、50、70、100 ms 四组。四组必须使用同一固件二进制、控制参数、初始条件、回放指令及接口设置。另一台电脑编译的二进制摘要可与原电脑不同，输出中会记录差异。若确认使用与原电脑相同的二进制，可把入口开头的 `reuseArchived35` 设为 `true`，沿用归档基准并重跑后三组。若固件摘要、参数快照或初始化设置不同，程序会拒绝合并。

结果写入 `tracking_test/results/X6Pro_tau_*/`。该目录的 `tau_runs.txt` 使用相对于清单目录的路径，`archive:35` 表示仓库自带的基准。如果仿真已完成，只想重建网页，可用以下命令，将末尾路径替换为该批次目录。

```powershell
python -X utf8 tracking_test/helpers/x6pro_tau_replay.py --campaign "tracking_test/results/X6Pro_tau_年月日_时分秒_毫秒"
```

## 3. 数据范围与校验

- `config.json` 来自 35 ms 仿真配置，保留 676 个滚转和俯仰指令时刻、初始状态、预热及窗口设置。所需控制参数在 [x6pro_controller.param](../../configs/x6pro_controller.param)。每组预热 20 s，回放 27.16 s，包含统计前 10 s 和末尾 0.16 s 保持段。
- 四个 NPZ 是 NumPy 压缩数值数组，按时间排序。仿真 IMU 和姿态时间已依据该次 JSON 时钟映射到实飞参考时间轴。角速度用 °/s，舵角和姿态用 °，时间用 s，PWM 用 μs。
- `manifest.json` 记录固件版本及 SHA-256、各组来源名和校验值。文本校验统一换行符，NPZ 按原始字节校验。若缺少或改变输入，脚本会报错。
- 原始飞行日志和整套历史仿真不在此包内。它支持本次副翼分析，原始传感器解码、巡航、旧 B 组和完整 X6 Pro 综合对照仍需各自的原始文件。

| 数组 | 各列含义 |
|---|---|
| `trace` | 相对预热结束时间、模型时间、左右副翼模型 PWM、左右副翼舵角 |
| `link` | JSON 时间、行程映射前的 C1、C5 |
| `imu` | 参考时间、仿真 IMU0 滚转角速度 |
| `attitude` | 参考时间、仿真滚转角、仿真滚转目标 |
| `plant` | 参考时间、模型滚转角速度 |

如需维护数据包，可对原电脑完整的四组结果运行 `python -X utf8 tracking_test/helpers/x6pro_tau_replay.py --extract "原批次目录" "新的空白目标路径"`。目标目录须尚未创建。正常复现不需要执行此步骤。
