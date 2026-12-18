function check_tracking_save_results
% Offline fixture for the metrics helper. These are synthetic samples.

folder = string(tempname);
mkdir(folder);
cleanFolder = onCleanup(@() rmdir(folder,"s")); %#ok<NASGU>
cfg = struct("name","合成数据单元检查", "profile","project_original", ...
    "command",struct("type","table", "pitch_mode","offset_from_trim", ...
    "time_s",[0 4 8], "interpolation","previous"), "duration_s",12, ...
    "plot_live",false, "save_results",true);
time_s = (-1:0.1:12).';
requested = 10*double(time_s >= 4 & time_s < 8);
observed = requested;
observed(time_s >= 4 & time_s <= 4.1) = 8;
observed(abs(time_s-4.2) < 1e-10) = 11;
tracking = table(time_s, time_s+5, requested, requested, observed, observed, ...
    nan(size(time_s)), ...
    VariableNames=["time_s","model_timestamp_s","request_roll_deg","target_roll_deg", ...
    "true_roll_deg","estimate_roll_deg","true_pitch_deg"]);
tracking.valid_for_metrics = true(size(time_s));
tracking.controller_target_valid = true(size(time_s));
tracking.valid_for_metrics(time_s >= 9 & time_s <= 10) = false;
tracking.airspeed_mps = 15*ones(size(time_s));
tracking.servo_saturated = zeros(size(time_s));
tracking.servo_saturated(time_s < 0) = 1;
summary = tracking_save_results(folder,cfg,tracking,struct("synthetic_fixture",true));
assert(isempty(summary.figure_errors), strjoin(summary.figure_errors, " | "));
assert(isfile(fullfile(folder,"attitude.png")));
assert(isfile(fullfile(folder,"auxiliary.fig")));
assert(isfile(fullfile(folder,"trace.csv")));
step = summary.steps(summary.steps.axis == "roll" & summary.steps.start_s == 4,:);
assert(step.overshoot_pct == 10);
assert(abs(step.settling_s - 0.3) < 1e-10);
assert(step.window_status == "完整");
gap = summary.steps(summary.steps.axis == "roll" & summary.steps.start_s == 8,:);
assert(gap.window_status == "不完整或有采样缺口");
assert(isnan(gap.settling_s));
pitch = summary.angles(summary.angles.axis == "pitch",:);
assert(all(pitch.sample_count == 0));
assert(all(isnan(pitch.rmse_deg)));
assert(all(isnan(summary.diagnostics.active_samples(summary.diagnostics.indicator == "communication_error"))));
warmupSaturation = summary.diagnostics.indicator == "servo_saturated" & summary.diagnostics.phase == "warmup";
assert(summary.diagnostics.active_samples(warmupSaturation) == nnz(time_s < 0));

empty = table();
emptySummary = tracking_save_results(fullfile(folder,"empty"),cfg,empty);
assert(all(emptySummary.angles.sample_count == 0));
assert(isfile(fullfile(folder,"empty","tracking.mat")));
fprintf("Tracking result helper offline fixture passed. No aircraft was run.\n");
end
