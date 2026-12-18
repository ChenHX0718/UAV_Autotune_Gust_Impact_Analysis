function [trace,diag] = tracking_build_trace(plant,runDir,record,link,P,parameterPass)
rc = readtable(fullfile(runDir,"tracking_command_trace.csv"));
packet = readtable(fullfile(runDir,"packet_trace.csv"));
t = plant.time_s;
formalStart = link.warmup_s + 10;
if isfield(record,"actual_warmup_s") && ~isempty(record.actual_warmup_s) && isfinite(record.actual_warmup_s)
    formalStart = record.actual_warmup_s;
end
[alignedRc,i] = ismember(round(t,9),round(rc.model_time_s,9));
i(~alignedRc) = 1; % placeholders cleared before returning
trace = table(round(t-formalStart,9),t,rc.json_time_s(i), ...
    rc.request_roll_deg(i),rc.request_pitch_deg(i),plant.roll_deg,plant.pitch_deg,plant.yaw_deg, ...
    plant.p_deg_s,plant.q_deg_s,plant.r_deg_s,plant.aileron_left_actual_deg, ...
    plant.aileron_right_actual_deg,plant.elevator_actual_deg,plant.rudder_actual_deg, ...
    100*plant.throttle_actual,plant.airspeed_mps,plant.altitude_m,plant.alpha_deg,plant.beta_deg, ...
    plant.protocol_aileron_left_pwm_us,plant.protocol_aileron_right_pwm_us, ...
    plant.protocol_elevator_pwm_us,plant.protocol_rudder_pwm_us,plant.protocol_throttle_pwm_us, ...
    rc.roll_rc_us(i),rc.pitch_rc_us(i),rc.throttle_rc_us(i), ...
    'VariableNames',{'time_s','model_time_s','json_fdm_time_s','request_roll_deg','request_pitch_deg', ...
    'true_roll_deg','true_pitch_deg','true_yaw_deg','roll_rate_deg_s','pitch_rate_deg_s','yaw_rate_deg_s', ...
    'aileron_left_deg','aileron_right_deg','elevator_deg','rudder_deg','throttle_pct','airspeed_mps', ...
    'altitude_m','alpha_deg','beta_deg','aileron_left_pwm_us','aileron_right_pwm_us', ...
    'elevator_pwm_us','rudder_pwm_us','throttle_pwm_us','roll_rc_us','pitch_rc_us','throttle_rc_us'});
trace{~alignedRc,["json_fdm_time_s","request_roll_deg","request_pitch_deg", ...
    "roll_rc_us","pitch_rc_us","throttle_rc_us"]} = NaN;
trace.firmware_time_s = nan(size(t));
trace.target_roll_deg = nan(size(t));
trace.target_pitch_deg = nan(size(t));
trace.estimate_roll_deg = nan(size(t));
trace.estimate_pitch_deg = nan(size(t));
trace.mode_number = nan(size(t));
trace.target_fresh = false(size(t));
attPath = fullfile(runDir,"internal_ATT.csv");
modePath = fullfile(runDir,"internal_MODE.csv");
diag = struct("simulation_sample_hz",1/link.step_s,"firmware_attitude_sample_hz",NaN, ...
    "time_alignment","JSON fdm.timestamp seeds at 0.02 s on model t=0, tracked each frame from bridge. SITL AP_HAL synthetic clock (ATT.TimeUS) follows JSON timestamp deltas. Latest prior ATT is held up to 2 logging intervals; ±1 ms scheduler rounding allowance. No wall-clock sync or fitted shifts.", ...
    "target_source","FBWA DataFlash ATT.DesRoll and DesPitch, directly used by native angle loops with PTCH_TRIM_DEG=KFF_THR2PTCH=0 verified.");
if isfile(attPath) && isfile(modePath)
    ap = readtable(attPath);
    modes = readtable(modePath);
    [apTime,order] = unique(double(ap.TimeUS)/1e6,"stable");
    ap = ap(order,:);
    interval = median(diff(apTime));
    if isfinite(interval) && height(ap)>1
        diag.firmware_attitude_sample_hz = 1/interval;
        query = trace.json_fdm_time_s+0.001;
        index = interp1(apTime,(1:height(ap))',query,"previous","extrap");
        index = min(max(floor(index),1),height(ap));
        valid = alignedRc & query >= apTime(1) & query <= apTime(end)+2*interval & ...
            query-apTime(index) <= 2*interval+0.001;
        trace.firmware_time_s(valid) = apTime(index(valid));
        trace.target_roll_deg(valid) = ap.DesRoll(index(valid));
        trace.target_pitch_deg(valid) = ap.DesPitch(index(valid));
        trace.estimate_roll_deg(valid) = ap.Roll(index(valid));
        trace.estimate_pitch_deg(valid) = ap.Pitch(index(valid));
        trace.target_fresh = valid;
    end
    [uniqueModes,order] = unique(double(modes.TimeUS)/1e6,"stable");
    modeNumber = modes.ModeNum(order);
    for k = 1:numel(uniqueModes)
        trace.mode_number(trace.json_fdm_time_s+0.001>=uniqueModes(k)) = modeNumber(k);
    end
end
toleranceUs = 1;
trace.airspeed_out_of_range = trace.airspeed_mps < link.safety.airspeed_min_mps | ...
    trace.airspeed_mps > link.safety.airspeed_max_mps;
trace.outside_aero_table_support = trace.airspeed_mps < P.aero.table_speed_min | ...
    trace.airspeed_mps > P.aero.table_speed_max | ...
    trace.alpha_deg < rad2deg(P.aero.table_alpha_min) | trace.alpha_deg > rad2deg(P.aero.table_alpha_max);
% Simulink ToWorkspace is re-sampled independently by writeSimulationData.
% Its previous-hold frame counters can repeat just before an exact 20 ms
% step due to float roundoff. Use native packet trace for communications
% and exact PWM at each native 50 Hz frame instead.
[packetAligned,j] = ismember(round(t,9),round(packet.sim_time_s,9));
pwmColumns = ["aileron_left_pwm_us","aileron_right_pwm_us","elevator_pwm_us", ...
    "rudder_pwm_us","throttle_pwm_us"];
trace{packetAligned,pwmColumns} = packet{j(packetAligned),"protocol_"+pwmColumns};
trace{~packetAligned,pwmColumns} = NaN;
pwm = trace{:,pwmColumns(1:4)};
trace.servo_saturated = any(pwm<=P.actuator.pwm_min(2:5)'+toleranceUs | ...
    pwm>=P.actuator.pwm_max(2:5)'-toleranceUs,2);
lost = [false; diff(packet.frame_count)~=1 | diff(packet.dropped_packets)>0 | diff(packet.invalid_packets)>0];
trace.native_frame_count = nan(size(t));
trace.native_frame_count(packetAligned) = packet.frame_count(j(packetAligned));
trace.communication_error = ~alignedRc | ~packetAligned;
trace.communication_error(packetAligned) = trace.communication_error(packetAligned) | ...
    lost(j(packetAligned)) | abs(packet.frame_rate_hz(j(packetAligned))-1/link.step_s)>0.1;
trace.alpha_out_of_range = trace.alpha_deg<link.alpha_min_deg | trace.alpha_deg>link.alpha_max_deg;
trace.envelope_violation = false(size(t));
if isfield(record,"status") && string(record.status)=="envelope_violation"
    trace.envelope_violation = round(t,9)>=round(record.model_time_s,9);
end
trace.controller_target_valid = trace.target_fresh & trace.mode_number==5 & rc.armed(i)~=0 & parameterPass;
trace.valid_for_metrics = trace.time_s>=0 & trace.time_s<=link.duration_s & trace.controller_target_valid & ...
    ~trace.communication_error & ~trace.airspeed_out_of_range & ~trace.alpha_out_of_range;
if isfield(record,"status") && ismember(string(record.status), ...
        ["envelope_violation","mode_dropout","command_unreachable","link_error"])
    trace.valid_for_metrics = trace.valid_for_metrics & trace.model_time_s < record.model_time_s;
end
diag.packet_dropped = max(packet.dropped_packets);
diag.packet_duplicate = max(packet.duplicate_packets);
diag.packet_invalid = max(packet.invalid_packets);
diag.native_feedback_samples = height(plant);
diag.valid_formal_samples = nnz(trace.valid_for_metrics);
diag.requested_formal_samples = round(link.duration_s/link.step_s)+1;
diag.formal_metric_coverage = diag.valid_formal_samples/diag.requested_formal_samples;
diag.native_packet_aligned_samples = nnz(packetAligned);
diag.formal_model_time_start_s = formalStart;
end

