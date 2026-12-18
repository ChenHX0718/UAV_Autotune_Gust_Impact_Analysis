function target = tracking_command(cfg, formal_t_s, trim_pitch_deg)
% Return absolute requested [roll pitch], one row per simulation instant.
% Call with formal_t_s=[] to check the complete command and rate envelope
% once. A trim value is needed for absolute bounds of trim-relative pitch.
arguments
    cfg struct
    formal_t_s double
    trim_pitch_deg double
end
command = cfg.command;
if ~isempty(trim_pitch_deg)
    validateattributes(trim_pitch_deg,{'double'},{'real','finite','scalar'});
end
if isempty(formal_t_s)
    checkCommand(cfg,trim_pitch_deg);
    target = zeros(0,2);
    return
end
t = min(max(formal_t_s(:),0),cfg.duration_s);
switch string(command.type)
    case "table"
        values = [command.roll_deg(:), command.pitch_deg(:)];
        t = min(t,command.time_s(end));
        if numel(command.time_s) == 1
            target = repmat(values,numel(t),1);
        else
            target = interp1(command.time_s(:),values,t,command.interpolation);
        end
    case "ramp"
        amplitude = reshape(command.amplitude_deg,1,2);
        speed = reshape(command.rate_deg_s,1,2);
        target = reshape(command.offset_deg,1,2) + sign(amplitude).*min(t.*speed,abs(amplitude));
    case "sine"
        frequency = 2*pi./reshape(command.period_s,1,2);
        target = reshape(command.offset_deg,1,2) + sin(t.*frequency).*reshape(command.amplitude_deg,1,2);
end
if string(command.pitch_mode) == "offset_from_trim"
    assert(isscalar(trim_pitch_deg),"Tracking:MissingTrim","配平俯仰角未确定。");
    target(:,2) = target(:,2) + trim_pitch_deg;
end
% Negative formal time is reserved for stabilizing at the trim request.
isWarmup = formal_t_s(:) < 0;
if any(isWarmup)
    assert(isscalar(trim_pitch_deg),"Tracking:MissingTrim","预热需确定配平俯仰角。");
    target(isWarmup,1) = 0;
    target(isWarmup,2) = trim_pitch_deg;
end
end

function checkCommand(cfg,trimPitch)
c = cfg.command;
type = string(validatestring(c.type,["table","ramp","sine"]));
pitchMode = string(validatestring(c.pitch_mode,["offset_from_trim","absolute"]));
vectorChecks = {'real','finite','nonempty','vector'};
peakRate = [0 0];
switch type
    case "table"
        validateattributes(c.time_s,{'numeric'},vectorChecks);
        validateattributes(c.roll_deg,{'numeric'},vectorChecks);
        validateattributes(c.pitch_deg,{'numeric'},vectorChecks);
        assert(c.time_s(1) == 0 && all(diff(c.time_s) > 0) && ...
            (isscalar(c.time_s) || c.time_s(end) < cfg.duration_s), ...
            "Tracking:BadTime","时间表须从 0 开始，严格递增，最后切换早于结束。");
        assert(numel(c.time_s) == numel(c.roll_deg) && numel(c.time_s) == numel(c.pitch_deg), ...
            "Tracking:BadArray","时间、滚转、俯仰数组长度须相同。");
        interpolation = string(validatestring(c.interpolation,["linear","previous"]));
        values = [c.roll_deg(:),c.pitch_deg(:)];
        bounds = [min(values,[],1); max(values,[],1)]';
        if size(values,1) > 1
            delta = abs(diff(values));
            if interpolation == "previous" && any(delta(:) > 0) && isempty(trimPitch)
                fprintf('阶跃指令在切换时瞬时改变。保留设定跳变，按设备时钟更新。\n');
            elseif interpolation == "linear"
                peakRate = max(delta./diff(c.time_s(:)),[],1);
            end
        end
    otherwise
        validateattributes(c.offset_deg,{'numeric'},[vectorChecks,{'numel',2}]);
        validateattributes(c.amplitude_deg,{'numeric'},[vectorChecks,{'numel',2}]);
        offset = c.offset_deg(:);
        amplitude = c.amplitude_deg(:);
        if type == "ramp"
            validateattributes(c.rate_deg_s,{'numeric'},[vectorChecks,{'numel',2,'nonnegative'}]);
            assert(all(c.rate_deg_s(:) > 0 | amplitude == 0), ...
                "Tracking:BadRamp","非零斜坡幅值需要正的速率大小。");
            finish = offset + sign(amplitude).*min(cfg.duration_s*c.rate_deg_s(:),abs(amplitude));
            bounds = [min(offset,finish), max(offset,finish)];
            peakRate = (abs(amplitude)>0)'.*c.rate_deg_s(:)';
        else
            validateattributes(c.period_s,{'numeric'},[vectorChecks,{'numel',2,'positive'}]);
            % On t=[0,duration], a sine starts at 0. The positive and negative
            % extrema are reachable once the first respective peaks occur.
            w = 2*pi./c.period_s(:);
            phase = w*cfg.duration_s;
            high = sin(min(phase,pi/2));
            low = min(0,sin(min(phase,3*pi/2)));
            extrema = [amplitude.*low, amplitude.*high];
            bounds = offset+[min(extrema,[],2), max(extrema,[],2)];
            peakRate = (w.*abs(amplitude))';
        end
end
if pitchMode == "offset_from_trim" && ~isempty(trimPitch)
    bounds(2,:) = bounds(2,:) + trimPitch;
end
checkPitch = pitchMode == "absolute" || ~isempty(trimPitch);
for axis = 1:(1+checkPitch)
    limits = cfg.command_limits_deg(axis,:);
    if bounds(axis,1) < limits(1) || bounds(axis,2) > limits(2)
        error("Tracking:AngleLimit", ...
            "第 %d 轴绝对指令区间 [%.3f, %.3f]° 超出允许 [%.3f, %.3f]°。", ...
            axis,bounds(axis,1),bounds(axis,2),limits(1),limits(2));
    end
end
if isempty(trimPitch) && any(peakRate > cfg.command_rate_warning_deg_s)
    warning("Tracking:HighCommandRate", ...
        "连续指令最大变化率 [%.3f, %.3f]°/s，超过测试提醒值 [%.3f, %.3f]°/s。", ...
        peakRate,cfg.command_rate_warning_deg_s);
end
end
