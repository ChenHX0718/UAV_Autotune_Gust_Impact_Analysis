# 固定翼无人机滚转控制与阵风影响分析

本项目用 MATLAB / Simulink 与 ArduPlane SITL 做闭环仿真，并用 X6 Pro 实飞记录对照滚转响应。

## 直接看已有结果

下载仓库并解压后，双击下表中的 HTML 文件。网页内含曲线和指标，可断网浏览，无需安装 MATLAB、Python 或 SITL。只想看一份报告时，也可以在 GitHub 的文件页面选择 **Download raw file**，保存后用浏览器打开。

| 分析 | 离线网页 | 数据和方法 |
|---|---|---|
| 转动惯量敏感性，13 组惯量、26 次闭环 | [inertia.html](tracking_test/reports/inertia_20261218/inertia.html) | [主要结论、图解与复核](tracking_test/reports/inertia_20261218/README.md) |
| 副翼时间常数敏感性，35 / 50 / 70 / 100 ms | [turn_tau.html](tracking_test/reports/aileron_tau_20261218/turn_tau.html) | [结果与复核](tracking_test/reports/aileron_tau_20261218/README.md) |

## 运行仿真

- [快速使用](README_快速使用.md) · [模型与工程说明](README_详细说明.md)
- [跟踪测试与敏感性分析入口](tracking_test/README_跟踪测试.md) · [回放基准与环境配置](tracking_test/baselines/x6pro_turn/README.md)
