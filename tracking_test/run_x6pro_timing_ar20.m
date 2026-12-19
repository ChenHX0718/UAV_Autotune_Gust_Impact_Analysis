% Offline paired replay. Only the recorded roll setpoint is previewed.
% The original flight time axis, attitude, sensors and feedback are untouched.
timing_ar20_results = timingPair(string(fileparts(mfilename("fullpath"))));

function results = timingPair(root)
old = path;
restore = onCleanup(@()path(old));
project = fileparts(root);
addpath(fullfile(root,"helpers"),fullfile(project,"matlab"),fullfile(project,"model"),"-begin");
assert(~bdIsLoaded("UAV_Autotune_Model_4Axis"),"Close the original Simulink model first.");
cfg = jsondecode(fileread(fullfile(root,"baselines","x6pro_turn","config.json")));
cfg.profile = string(cfg.profile);
assert(cfg.profile=="x6pro_native" && ~cfg.suite && cfg.command.sampled_replay && ...
    string(cfg.command.interpolation)=="previous" && string(cfg.command.pitch_mode)=="absolute");
P = uav_config("UAV_A",cfg.initial.airspeed_mps);
assert(max(abs(rad2deg([P.limits.delta_LT;P.limits.delta_RT])-[-20 20;-20 20]),[],"all")<1e-9);
assert(all(P.actuator.time_constant(2:3)==.035) && all(P.actuator.delay_s(2:3)==.004));
% Advance the same 50 Hz zero-order-held roll sequence by two frames.
% Pitch and throttle retain their original timing. Terminal hold covers the lookahead.
cfg.roll_preview_s = .04;
assert(cfg.replay.simulation_end_hold_s>=cfg.roll_preview_s);
t = round((0:.02:cfg.duration_s-.02)',9);
u = tracking_command(cfg,t,0);
cfg.command.time_s = t;
cfg.command.roll_deg = u([3:end end end],1);
cfg.command.pitch_deg = u(:,2);
cfg.replay.scheduling = "Offline 40 ms roll-only preview on 50 Hz grid. Original flight clock.";
cfg.name = "T1_Preview40";
% Same commands, actuator and controller in both runs. Only the lateral
% derivatives and CG inertia differ. The second run uses the project default.
assert(P.meta.lateral_model=="AR20");
cfg.uav_a_lateral = "XFLR5";
for k = 1:2
    if k==2
        cfg.name = "T1_Preview40_AR20";
        cfg = rmfield(cfg,"uav_a_lateral");
    end
    fprintf("Offline replay %d/2: %s\n",k,cfg.name);
    results(k) = tracking_execute(cfg,root); %#ok<AGROW>
    assert(string(results(k).status)=="complete","Check %s",results(k).directory);
    fprintf("Complete: %s\n",results(k).directory);
end
end
