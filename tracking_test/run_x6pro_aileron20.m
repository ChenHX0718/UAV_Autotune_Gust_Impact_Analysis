% Single X6 Pro turn with the installed +/-20 deg aileron travel.
% Same attitude commands, timing, initial state and controller as archived 35 ms.
aileron20_result = runAileronTurn(string(fileparts(mfilename("fullpath"))));

function res = runAileronTurn(root)
old = path;
restore = onCleanup(@()path(old));
addpath(fullfile(root,"helpers"),fullfile(fileparts(root),"matlab"), ...
    fullfile(fileparts(root),"model"),"-begin");
assert(~bdIsLoaded("UAV_Autotune_Model_4Axis"),"Close the original Simulink model first.");
cfg = jsondecode(fileread(fullfile(root,"baselines","x6pro_turn","config.json")));
cfg.name = "T1_Aileron20";
cfg.uav_a_lateral = "XFLR5"; % Historical reference before AR20 and preview
cfg.profile = string(cfg.profile);
assert(cfg.profile=="x6pro_native" && string(cfg.replay.output_label)=="turn");
P = uav_config("UAV_A",cfg.initial.airspeed_mps,cfg.uav_a_lateral);
assert(max(abs(rad2deg([P.limits.delta_LT;P.limits.delta_RT])-[-20 20;-20 20]),[],"all")<1e-9);
assert(all(P.actuator.time_constant(2:3)==.035) && all(P.actuator.delay_s(2:3)==.004));
for s = [-1,0,1]
    pwm = P.actuator.pwm_trim;
    if s<0
        pwm(2:3) = P.actuator.pwm_min(2:3);
    elseif s>0
        pwm(2:3) = P.actuator.pwm_max(2:3);
    end
    a = uav_servo_mapping(P,pwm,"pwm_to_command");
    assert(max(abs(rad2deg(a(2:3))-[20;-20]*s))<1e-8,"Unexpected PWM mapping.");
end
fprintf("Aileron travel verified: both +/-20 deg. Starting T1.\n");
res = tracking_execute(cfg,root);
assert(string(res.status)=="complete","Check %s",res.directory);
fprintf("T1 complete: %s\n",res.directory);
end
