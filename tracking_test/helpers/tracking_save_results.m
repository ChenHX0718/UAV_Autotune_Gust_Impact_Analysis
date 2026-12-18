function summary = tracking_save_results(runDir, cfg, trace, record)
%TRACKING_SAVE_RESULTS Preserve native samples and evaluate available channels.
% The adapter aligns signals to the native analysis timestamps in time_s.
% It must retain the original timestamps as separate trace columns or in
% record, along with its treatment of sample ages and missing observations.

arguments
    runDir (1,1) string
    cfg (1,1) struct
    trace table
    record (1,1) struct = struct()
end

if width(trace) == 0 && height(trace) == 0
    trace = table(zeros(0,1),VariableNames="time_s");
end
if ~hasColumn(trace,"time_s")
    error("tracking:MissingTime", "trace 必须包含以秒为单位的 time_s 列。");
end

t = trace.time_s;
if ~isnumeric(t) || ~isreal(t) || size(t,2) ~= 1 || ...
        any(~isfinite(t)) || any(diff(t) <= 0)
    error("tracking:InvalidTime", "time_s 必须是有限、严格递增的数值列。");
end

criteria = struct("settling_min_deg", 0.5, "settling_step_fraction", 0.05, ...
    "settling_hold_s", 1, "late_fraction", 0.2, ...
    "target_flat_tolerance_deg", 0.1, "target_mismatch_tolerance_deg", 0.2, ...
    "gap_multiple_of_median_step", 3);
formal = t >= 0 & t <= cfg.duration_s;
usable = formal;
if hasColumn(trace, "valid_for_metrics")
    usable = usable & channel(trace, "valid_for_metrics") == 1;
end
validTarget = true(size(t));
if hasColumn(trace, "controller_target_valid")
    validTarget = channel(trace, "controller_target_valid") == 1;
end
if hasColumn(trace, "communication_error")
    validTarget = validTarget & channel(trace, "communication_error") == 0;
end

nominalDt = median(diff(t), "omitnan");
gapLimit = criteria.gap_multiple_of_median_step * nominalDt;
if ~isfinite(gapLimit)
    gapLimit = 0;
end

axisNames = ["roll", "pitch"];
angleMetrics = table();
stepMetrics = emptyStepTable();
for axisName = axisNames
    requested = channel(trace, "request_" + axisName + "_deg");
    target = channel(trace, "target_" + axisName + "_deg");
    target(~validTarget) = NaN;
    actual = channel(trace, "true_" + axisName + "_deg");
    for comparison = ["controller_minus_truth", "request_minus_controller", "request_minus_truth"]
        switch comparison
            case "controller_minus_truth"
                delta = angleDifference(target, actual, axisName);
            case "request_minus_controller"
                delta = angleDifference(requested, target, axisName);
            case "request_minus_truth"
                delta = angleDifference(requested, actual, axisName);
        end
        measured = usable & isfinite(delta);
        angleMetrics = [angleMetrics; scoreError(axisName, comparison, delta, t, measured, gapLimit)]; %#ok<AGROW>
    end
    if isStepTable(cfg.command)
        stepMetrics = [stepMetrics; scoreSteps(axisName, t, requested, target, actual, ...
            usable, cfg, gapLimit, criteria)]; %#ok<AGROW>
    end
end

timeStatistics = timeStats(trace, t, formal, usable, gapLimit);
diagnostics = checkDiagnostics(trace, t, formal, validTarget, criteria);
summary = struct("angles", angleMetrics, "steps", stepMetrics, ...
    "timing", timeStatistics, "diagnostics", diagnostics, "criteria", criteria, ...
    "figure_errors", strings(0,1));

if cfg.save_results
    if ~isfolder(runDir)
        mkdir(runDir);
    end
    save(fullfile(runDir,"tracking.mat"), "cfg", "trace", "record", "summary", "-v7.3");
    writeJson(fullfile(runDir,"config.json"), cfg);
    writetable(trace, fullfile(runDir,"trace.csv"));
    writetable(angleMetrics, fullfile(runDir,"metrics.csv"));
    writetable(stepMetrics, fullfile(runDir,"step_metrics.csv"));
    writetable(timeStatistics, fullfile(runDir,"sample_timing.csv"));
    writetable(diagnostics, fullfile(runDir,"diagnostics.csv"));
    writeJson(fullfile(runDir,"criteria.json"), criteria);
end

if height(trace) > 0 && (cfg.plot_live || cfg.save_results)
    for plotType = ["attitude", "auxiliary"]
        try
            saveFigure(runDir, cfg, trace, validTarget, gapLimit, plotType);
        catch exception
            summary.figure_errors(end+1,1) = plotType + ": " + string(exception.message);
            warning("tracking:FigureFailed", "%s", summary.figure_errors(end));
        end
    end
end

if cfg.save_results
    record.figure_errors = summary.figure_errors;
    save(fullfile(runDir,"tracking.mat"), "record", "summary", "-append");
    try
        writeJson(fullfile(runDir,"run_record.json"), record);
    catch exception
        warning("tracking:MetadataJsonFailed", ...
            "运行记录已存入 tracking.mat，JSON 导出失败。%s", exception.message);
    end
end
end

function exists = hasColumn(trace, name)
exists = ismember(name, string(trace.Properties.VariableNames));
end

function values = channel(trace, name)
values = nan(height(trace),1);
if hasColumn(trace,name)
    raw = trace.(name);
    if ~(isnumeric(raw) || islogical(raw)) || ~isreal(raw) || size(raw,2) ~= 1
        error("tracking:InvalidChannel", "数值信号 %s 必须是实数列。", name);
    end
    values = double(raw);
end
end

function errorDeg = angleDifference(reference, measured, axisName)
errorDeg = reference - measured;
if axisName == "roll"
    errorDeg = mod(errorDeg + 180, 360) - 180;
end
end

function row = scoreError(axisName, comparison, delta, t, measured, gapLimit)
x = delta(measured);
ts = t(measured);
rmse = NaN;
peak = NaN;
start = NaN;
finish = NaN;
span = NaN;
runs = 0;
status = "无有效配对样本";
if ~isempty(x)
    rmse = sqrt(mean(x.^2));
    peak = max(abs(x));
    start = ts(1);
    finish = ts(end);
    dt = diff(ts);
    span = sum(dt(dt <= gapLimit));
    runs = 1 + nnz(dt > gapLimit);
    status = "已计算";
end
row = table(axisName,comparison,numel(x),start,finish,span,runs,rmse,peak,status, ...
    VariableNames=["axis","comparison","sample_count","first_s","last_s", ...
    "covered_s","continuous_runs","rmse_deg","max_abs_deg","status"]);
end

function yes = isStepTable(cmd)
yes = ~(isfield(cmd,"sampled_replay") && cmd.sampled_replay) && ...
    string(cmd.type) == "table" && isfield(cmd,"time_s") && ...
    (~isfield(cmd,"interpolation") || string(cmd.interpolation) == "previous");
end

function result = emptyStepTable()
result = table(Size=[0 18], ...
    VariableTypes=["string",repmat("double",1,15),"string","string"], ...
    VariableNames=["axis","start_s","end_s","paired_samples","request_deg", ...
    "target_late_deg","target_step_deg","rmse_deg","max_abs_deg","late_mean_error_deg", ...
    "late_paired_samples","overshoot_deg","overshoot_pct","band_deg","settling_s", ...
    "last_paired_s","window_status","settling_status"]);
end

function result = scoreSteps(axisName, t, requested, target, actual, usable, cfg, gapLimit, criteria)
result = emptyStepTable();
switches = unique([0; cfg.command.time_s(:); cfg.duration_s]);
switches = switches(switches >= 0 & switches <= cfg.duration_s);
previousTarget = NaN;
for stage = 1:numel(switches)-1
    start = switches(stage);
    finish = switches(stage+1);
    inStage = t >= start & (t < finish | (t == finish & finish == cfg.duration_s));
    lateStart = finish - criteria.late_fraction*(finish-start);
    measured = usable & inStage & isfinite(target) & isfinite(actual);
    lateMeasured = measured & t >= lateStart;
    measuredTimes = t(measured);
    e = angleDifference(target, actual, axisName);
    req = requested(inStage & isfinite(requested));
    requestLevel = NaN;
    if ~isempty(req)
        requestLevel = req(1);
    end

    lateTarget = target(usable & inStage & t >= lateStart & isfinite(target));
    lateTimes = t(usable & inStage & t >= lateStart & isfinite(target));
    flatTarget = NaN;
    if coversInterval(lateTimes, lateStart, finish, gapLimit) && ...
            max(lateTarget)-min(lateTarget) <= criteria.target_flat_tolerance_deg
        flatTarget = median(lateTarget);
    end
    lateMean = NaN;
    if coversInterval(t(lateMeasured), lateStart, finish, gapLimit)
        lateMean = mean(e(lateMeasured));
    end
    stepAmplitude = angleDifference(flatTarget, previousTarget, axisName);
    band = criteria.settling_min_deg;
    if isfinite(stepAmplitude)
        band = max(band, criteria.settling_step_fraction*abs(stepAmplitude));
    end
    overshootDeg = NaN;
    overshootPct = NaN;
    settling = NaN;
    stageRmse = NaN;
    stagePeak = NaN;
    lastPaired = NaN;
    windowStatus = "无有效配对样本";
    settleStatus = "数据不足";
    if any(measured)
        stageRmse = sqrt(mean(e(measured).^2));
        stagePeak = max(abs(e(measured)));
        lastPaired = measuredTimes(end);
        windowStatus = "不完整或有采样缺口";
        if coversInterval(measuredTimes, start, finish, gapLimit)
            windowStatus = "完整";
            if isfinite(stepAmplitude) && abs(stepAmplitude) > criteria.target_flat_tolerance_deg
                beyondTarget = angleDifference(actual(measured), flatTarget, axisName);
                overshootDeg = max([0; sign(stepAmplitude)*beyondTarget]);
                overshootPct = 100*overshootDeg/abs(stepAmplitude);
            end
        end
        if isfinite(flatTarget)
            withinBand = measured & abs(e) <= band & ...
                abs(angleDifference(target, flatTarget, axisName)) <= criteria.target_flat_tolerance_deg;
            [settling, settleStatus] = settlingTime(t, withinBand & inStage, measured, ...
                start, finish, gapLimit, criteria.settling_hold_s);
        elseif coversInterval(measuredTimes, lateStart, finish, gapLimit)
            settleStatus = "末段控制器目标未保持定值";
        end
    end
    result(end+1,:) = {axisName,start,finish,nnz(measured),requestLevel,flatTarget, ...
        stepAmplitude,stageRmse,stagePeak,lateMean,nnz(lateMeasured),overshootDeg, ...
        overshootPct,band,settling,lastPaired,windowStatus,settleStatus};
    previousTarget = flatTarget;
end
end

function yes = coversInterval(t, start, finish, gapLimit)
yes = numel(t) >= 2 && t(1)-start <= gapLimit && finish-t(end) <= gapLimit && ...
    all(diff(t) <= gapLimit);
end

function [settling, status] = settlingTime(t, good, measured, start, finish, gapLimit, holdTime)
settling = NaN;
status = "数据不足";
times = t(measured);
if isempty(times) || finish-times(end) > gapLimit || finish-start < holdTime
    return
end
if ~coversInterval(times, start, finish, gapLimit)
    return
end
status = "未稳定";
inside = good(measured);
lastOutside = find(~inside, 1, "last");
if isempty(lastOutside)
    lastOutside = 0;
end
k = lastOutside + 1;
if k < numel(times) && times(end)-times(k) >= holdTime
    settling = times(k)-start;
    status = "已稳定";
end
end

function tab = timeStats(trace, t, formal, usable, gapLimit)
sources = "time_s";
for name = string(trace.Properties.VariableNames)
    if name ~= "time_s" && (endsWith(name, "_time_s") || endsWith(name, "timestamp_s") || ...
            endsWith(name, "_time_us") || endsWith(name, "timestamp_us"))
        sources(end+1) = name; %#ok<AGROW>
    end
end
tab = table();
for name = sources
    raw = channel(trace,name);
    stamps = raw(isfinite(raw));
    timeUnit = "s";
    toSeconds = 1;
    if endsWith(name,"_us")
        timeUnit = "μs";
        toSeconds = 1e-6;
    end
    rawDelta = diff(stamps)*toSeconds;
    positive = rawDelta(rawDelta > 0);
    first = NaN;
    finish = NaN;
    if ~isempty(stamps)
        first = stamps(1);
        finish = stamps(end);
    end
    hz = NaN;
    if ~isempty(positive)
        hz = 1/median(positive);
    end
    row = table(name,timeUnit,numel(stamps),first,finish,hz,nnz(rawDelta < 0),nnz(rawDelta == 0), ...
        VariableNames=["timestamp_column","unit","finite_samples","first_timestamp", ...
        "last_timestamp","nominal_hz","backward_steps","repeated_steps"]);
    tab = [tab;row]; %#ok<AGROW>
end
tab.formal_samples = nan(height(tab),1);
tab.formal_usable_samples = nan(height(tab),1);
tab.formal_gaps = nan(height(tab),1);
tab.formal_samples(1) = nnz(formal);
tab.formal_usable_samples(1) = nnz(usable);
tab.formal_gaps(1) = nnz(diff(t(formal)) > gapLimit);
end

function tab = checkDiagnostics(trace, time, formal, validTarget, criteria)
tab = table();
for indicator = ["servo_saturated","airspeed_out_of_range","communication_error", ...
        "controller_target_invalid","roll_target_mismatch","pitch_target_mismatch", ...
        "alpha_out_of_range","envelope_violation"]
    switch indicator
        case "controller_target_invalid"
            data = 1-channel(trace,"controller_target_valid");
        case {"roll_target_mismatch","pitch_target_mismatch"}
            axisName = extractBefore(indicator,"_target");
            request = channel(trace,"request_" + axisName + "_deg");
            target = channel(trace,"target_" + axisName + "_deg");
            raw = angleDifference(request,target,axisName);
            data = double(abs(raw) > criteria.target_mismatch_tolerance_deg);
            data(~isfinite(raw) | ~validTarget) = NaN;
        otherwise
            data = channel(trace, indicator);
    end
    for phase = ["formal","warmup"]
        mask = formal;
        if phase == "warmup"
            mask = time < 0;
        end
        known = mask & (data == 0 | data == 1);
        total = nnz(known);
        active = NaN;
        fraction = NaN;
        if total > 0
            active = nnz(data(known) == 1);
            fraction = active/total;
        end
        row = table(indicator,phase,total,nnz(mask)-total,active,fraction, ...
            VariableNames=["indicator","phase","known_samples","unknown_samples", ...
            "active_samples","fraction_of_known"]);
        tab = [tab;row]; %#ok<AGROW>
    end
end
end

function saveFigure(runDir, cfg, trace, validTarget, gapLimit, plotType)
if plotType == "attitude"
    blocks = attitudeBlocks(trace, validTarget);
else
    blocks = auxiliaryBlocks(trace);
end
if isempty(blocks)
    return
end
visible = "off";
if cfg.plot_live
    visible = "on";
end
canvas = figure("Visible",visible,"Color","white","Position",[100 80 1120 820], ...
    "Name",char(string(cfg.name) + " / " + string(cfg.profile)), "NumberTitle","off");
if ~cfg.plot_live
    closeHidden = onCleanup(@() close(canvas)); %#ok<NASGU>
end
layout = tiledlayout(canvas,ceil(numel(blocks)/2),2, "TileSpacing","compact");
heading = string(cfg.name) + " ｜ " + string(cfg.profile);
if plotType == "attitude" && isfield(cfg.command,"pitch_mode") && ...
        string(cfg.command.pitch_mode) == "offset_from_trim"
    heading = heading + " ｜ 俯仰请求已换算为绝对角";
end
title(layout,heading,"Interpreter","none","FontName","Microsoft YaHei");
xlabel(layout,"正式测试时间 (s)","FontName","Microsoft YaHei");
for i = 1:numel(blocks)
    ax = nexttile(layout);
    hold(ax,"on");
    grid(ax,"on");
    displayBlock(ax, trace.time_s, blocks(i), gapLimit);
    if isStepTable(cfg.command)
        for mark = cfg.command.time_s(:).'
            if mark < trace.time_s(end) && mark > trace.time_s(1)
                xline(ax,mark,":","Color",[0.66 0.66 0.66],"HandleVisibility","off");
            end
        end
    elseif trace.time_s(1) < 0 && trace.time_s(end) > 0
        xline(ax,0,":","Color",[0.66 0.66 0.66],"HandleVisibility","off");
    end
end
if cfg.save_results
    exportgraphics(canvas,fullfile(runDir,plotType + ".png"),"Resolution",150);
    savefig(canvas,fullfile(runDir,plotType + ".fig"));
end
end

function blocks = attitudeBlocks(trace, validTarget)
blocks = struct("title",{},"unit",{},"data",{},"labels",{});
axes = ["roll","pitch"];
titles = ["滚转","俯仰"];
for i = 1:numel(axes)
    axisName = axes(i);
    request = channel(trace,"request_" + axisName + "_deg");
    target = channel(trace,"target_" + axisName + "_deg");
    target(~validTarget) = NaN;
    truth = channel(trace,"true_" + axisName + "_deg");
    estimate = channel(trace,"estimate_" + axisName + "_deg");
    blocks(i) = makeBlock(titles(i) + "角","°",[request,target,truth,estimate], ...
        ["用户请求","控制器实际目标","模型真实姿态","飞控估计姿态"]);
    blocks(i+numel(axes)) = makeBlock(titles(i) + "误差","°", ...
        [angleDifference(target,truth,axisName),angleDifference(request,target,axisName), ...
        angleDifference(request,truth,axisName)], ...
        ["实际目标减真实姿态","请求减实际目标","请求减真实姿态"]);
end
end

function blocks = auxiliaryBlocks(trace)
blocks = struct("title",{},"unit",{},"data",{},"labels",{});
blocks(1) = auxBlock(trace, "机体系角速度","°/s", ...
    ["roll_rate_deg_s","pitch_rate_deg_s","yaw_rate_deg_s"], ["p","q","r"]);
blocks(2) = auxBlock(trace, "舵面偏转","°", ...
    ["aileron_left_deg","aileron_right_deg","elevator_deg","rudder_deg"], ...
    ["左副翼","右副翼","升降舵","方向舵"]);
blocks(3) = auxBlock(trace, "PWM 输出","μs", ...
    ["aileron_left_pwm_us","aileron_right_pwm_us","elevator_pwm_us", ...
    "rudder_pwm_us","throttle_pwm_us"], ["左副翼","右副翼","升降舵","方向舵","油门"]);
blocks(4) = auxBlock(trace, "油门","%", "throttle_pct","油门");
blocks(5) = auxBlock(trace, "空速","m/s", "airspeed_mps","空速");
blocks(6) = auxBlock(trace, "高度","m", "altitude_m","高度");
blocks(7) = auxBlock(trace, "迎角","°", "alpha_deg","迎角");
present = arrayfun(@(b) any(isfinite(b.data),"all"), blocks);
blocks = blocks(present);
end

function block = auxBlock(trace, name, unit, columns, labels)
data = nan(height(trace),numel(columns));
for i = 1:numel(columns)
    data(:,i) = channel(trace,columns(i));
end
block = makeBlock(name,unit,data,labels);
end

function block = makeBlock(name, unit, data, labels)
block = struct("title",name,"unit",unit,"data",data,"labels",labels);
end

function displayBlock(ax, t, block, gapLimit)
styles = [":","--","-","-.",":"];
colors = [0.10 0.37 0.67; 0.78 0.32 0.13; 0.12 0.47 0.27; ...
    0.52 0.33 0.62; 0.62 0.49 0.10];
available = any(isfinite(block.data),1);
for i = find(available)
    [ts, ys] = displayGaps(t, block.data(:,i), gapLimit);
    if nnz(isfinite(ys)) == 1
        plot(ax,ts,ys,".","Color",colors(i,:),"DisplayName",block.labels(i));
    else
        plot(ax,ts,ys,styles(i),"Color",colors(i,:),"LineWidth",1.15, ...
            "DisplayName",block.labels(i));
    end
end
title(ax,block.title,"FontName","Microsoft YaHei");
ylabel(ax,block.unit,"FontName","Microsoft YaHei");
if any(available)
    legend(ax,"Location","best","FontName","Microsoft YaHei");
else
    text(ax,0.5,0.5,"无可评价信号","Units","normalized", ...
        "HorizontalAlignment","center","FontName","Microsoft YaHei");
end
if numel(t) >= 2
    xlim(ax,[t(1),t(end)]);
end
end

function [ts, ys] = displayGaps(t, y, limit)
gaps = find(diff(t) > limit);
ts = nan(numel(t)+numel(gaps),1);
ys = ts;
dest = (1:numel(t)).' + cumsum([0;diff(t)>limit]);
ts(dest) = t;
ys(dest) = y;
end

function writeJson(file, value)
[fid,err] = fopen(file,"w","n","UTF-8");
if fid < 0
    error("tracking:FileOpen","%s",err);
end
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,"%s\n",jsonencode(value,"PrettyPrint",true));
end
