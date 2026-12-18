% 跟踪测试入口。配置中的角度用度，时间用秒，空速用 m/s。
cfg = struct;
cfg.profile = "x6pro_native";       % 实飞参数与 1000 Hz SITL 接口。复现旧测试时才选 project_original。
cfg.suite = false;                  % true：依次独立运行 T0–T3，使用下方预热等全局设置
cfg.name = "custom";
cfg.warmup_s = 20;
cfg.duration_s = 50;                % 不含预热
cfg.initial.airspeed_mps = [];       % 空数组选择已核查的工程默认配平
cfg.plot_live = true;               % 每个工况结束自动显示全部曲线
cfg.save_results = true;            % 写出图和汇总。运行隔离和诊断文件始终保留

cfg.command.type = "table";         % table / ramp / sine
cfg.command.pitch_mode = "offset_from_trim";  % 或 absolute（绝对俯仰角）
cfg.command.time_s = [0 10 20 30 40];        % 正式段首点是 0
cfg.command.roll_deg = [0 10 0 -10 0];
cfg.command.pitch_deg = [0 0 0 0 0];
cfg.command.interpolation = "previous";     % previous（定值段）或 linear

% ramp：从 offset 开始，经 amplitude / rate 秒斜坡到达终点，再保持。
% sine：offset + amplitude*sin(2*pi*t/period)，允许负幅值以及各轴不同周期。
% 两元素向量顺序均为 [滚转 俯仰]。斜坡 rate 填正的速度大小。
cfg.command.offset_deg = [0 0];
cfg.command.amplitude_deg = [5 1];
cfg.command.rate_deg_s = [1 0.2];
cfg.command.period_s = [18 24];

trackingRoot = string(fileparts(mfilename("fullpath")));
addpath(fullfile(trackingRoot,"helpers"),"-begin");
tracking_results = tracking_execute(cfg,trackingRoot);
