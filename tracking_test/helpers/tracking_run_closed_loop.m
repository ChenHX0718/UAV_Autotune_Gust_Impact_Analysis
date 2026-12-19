function [trace,record] = tracking_run_closed_loop(cfg,runDir,projectRoot)
% Run the original model in memory against one fresh, locally owned SITL.
arguments
    cfg struct
    runDir (1,1) string
    projectRoot (1,1) string
end
trace = table;
oldPath = path;
oldDir = pwd;
environmentCleanup = onCleanup(@() restoreEnvironment(oldPath,oldDir));
addpath(fullfile(projectRoot,"model"),fullfile(projectRoot,"matlab"),"-begin");
assert(strcmpi(uav.projectRoot(),projectRoot),"Tracking:WrongProject", ...
    "The resolved project is %s, expected %s.",uav.projectRoot(),projectRoot);
cd(runDir);
projectConfiguration = uav.loadConfiguration("native_roll_autotune");
config = projectConfiguration;
config.scenario.stop_time_s = cfg.warmup_s+10+cfg.duration_s+0.04;
config.scenario.flight_mode = "FBWA";
config.scenario.axis = "roll";
config.scenario.time_s = 0;
config.scenario.rc_roll_normalized = 0;
% The original command and bridge still compute the speed-governor RC
% channel. The test process replaces only attitude RC channels 1 and 2.
requestedSpeed = NaN;
if ~isempty(cfg.initial.airspeed_mps), requestedSpeed = cfg.initial.airspeed_mps; end
lateral = "";
if isfield(cfg,"uav_a_lateral"), lateral = string(cfg.uav_a_lateral); end
[P,~] = uav.configureRun(config,runDir,InitialAirspeed=requestedSpeed,UavALateral=lateral);
if isfield(cfg,"inertia_pct")
    assert(cfg.profile=="x6pro_native" && ~isfield(cfg,"aileron_tau_ms") && ...
        ~isfield(cfg,"turn_factor"),"Inertia sweep requires the unmodified X6 Pro controller.");
    assert(isfield(P.meta,"ar20_lateral") && isequal(P.inertia,P.meta.ar20_lateral.inertia) && ...
        abs(P.mass-11.926)<1e-9 && all(P.actuator.time_constant(2:3)==.035) && ...
        all(P.actuator.delay_s(2:3)==.004),"Unexpected aircraft or servo baseline.");
    validateattributes(cfg.inertia_pct,{'numeric'},{'real','scalar','finite'});
    assert(ismember(abs(cfg.inertia_pct),[0 2 5 10 15 20 30]),"Invalid sweep point.");
    % Spanwise redistribution at fixed mass and CG. Leave pitch and xz unchanged.
    P.inertia = P.inertia + diag([1 0 1])*(P.inertia(1,1)*cfg.inertia_pct/100);
    moments = sort(eig(P.inertia));
    assert(moments(1)>0 && moments(1)+moments(2)>=moments(3),"Invalid principal moments.");
end
if isfield(cfg,"aileron_tau_ms")
    % Local simulation override only. Keep every other actuator at its nominal value.
    assert(isequal(double(P.actuator.time_constant(:)),[0;.035;.035;.035;.035]), ...
        "X6Pro:TauBaseline","The reference actuator time constants have changed.");
    tau = double(cfg.aileron_tau_ms)/1000;
    P.actuator.time_constant(2:3) = tau;
    P.servo.aileron_left.time_constant_s = tau;
    P.servo.aileron_right.time_constant_s = tau;
end
trimSolverAltitude = P.init.altitude;
if isfield(cfg.initial,"altitude_m") && ~isempty(cfg.initial.altitude_m)
    validateattributes(cfg.initial.altitude_m,{'numeric'},{'real','finite','scalar'});
    P.init.altitude = double(cfg.initial.altitude_m);
    P.init.position_ned(3) = -P.init.altitude;
    P.controller.sitl.home(3) = P.init.altitude;
end
if isfield(cfg.initial,"heading_deg") && ~isempty(cfg.initial.heading_deg)
    validateattributes(cfg.initial.heading_deg,{'numeric'},{'real','finite','scalar'});
    heading = mod(double(cfg.initial.heading_deg),360);
    P.init.heading = deg2rad(heading);
    P.init.euler(3) = P.init.heading;
    P.controller.sitl.home(4) = heading;
end
preserveSpeedReference = false;
if isfield(cfg.initial,"preserve_controller_speed_reference")
    validateattributes(cfg.initial.preserve_controller_speed_reference,{'logical'},{'scalar'});
    preserveSpeedReference = cfg.initial.preserve_controller_speed_reference;
end
P.env.wind_ned = [0;0;0];
P.env.gust_enable = false;
P.session.online_safety_enabled = false;
% The export helper's optional Mission Planner metadata field is missing
% from uav_config in this checkout. Use its bundled-schema branch.
P.mp.metadata_file = "";
trimPitch = rad2deg(P.init.euler(2));
h = config.simulation.communication_step_s;
assert(all(abs([cfg.warmup_s,cfg.duration_s]/h - round([cfg.warmup_s,cfg.duration_s]/h)) < 1e-8), ...
    "Tracking:SampleMultiple","Warmup and duration must be multiples of %.3f s.",h);
tracking_command(cfg,[],trimPitch);
sampleTime = round((0:h:cfg.duration_s)',9);
command = tracking_command(cfg,sampleTime,trimPitch);
writetable(table(sampleTime,command(:,1),command(:,2), ...
    'VariableNames',{'formal_time_s','request_roll_deg','request_pitch_deg'}), ...
    fullfile(runDir,"command_schedule.csv"));

safetyData = jsondecode(fileread(fullfile(projectRoot,"config","benchmark","native_autotune_validation.json")));
safety = safetyData.safety;
safety.sideslip_abs_max_deg = min(safety.sideslip_abs_max_deg,P.control_authority.beta_max_deg);
assert(P.init.Va >= safety.airspeed_min_mps && P.init.Va <= safety.airspeed_max_mps, ...
    "Tracking:InitialSpeedEnvelope","Initial speed %.3f lies outside %.3f–%.3f m/s.", ...
    P.init.Va,safety.airspeed_min_mps,safety.airspeed_max_mps);
assert(P.init.altitude >= safety.altitude_min_m, "Tracking:InitialAltitudeEnvelope", ...
    "Initial altitude %.3f m lies below the %.3f m model stop threshold.", ...
    P.init.altitude,safety.altitude_min_m);
rho = P.env.rho0*exp(-P.init.altitude/8500);
qS = 0.5*rho*P.init.Va^2*P.geometry.area;
liftRatio = qS*P.trim.CL/(P.mass*P.g);
thrust = uav_propulsion_model(P,P.trim.throttle,P.init.Va,rho);
requiredThrust = P.trim.required_thrust_N;
if P.init.altitude ~= trimSolverAltitude
    % The original trim solver initializes at its native altitude. Audit
    % the retained trim solution against drag and lift at the new altitude.
    requiredThrust = qS*P.trim.CD;
end
thrustResidual = thrust-requiredThrust;
assert(abs(liftRatio-1) <= 0.03 && abs(thrustResidual) <= 0.3 && ...
    P.trim.throttle>0 && P.trim.throttle<1, ...
    "Tracking:TrimResidual","The requested trim is unresolved (lift/weight %.4f; thrust residual %.4f N).", ...
    liftRatio,thrustResidual);
fprintf("初始空速 %.3f m/s，配平俯仰 %.4f°，配平油门 %.2f%%。\n", ...
    P.init.Va,trimPitch,100*P.trim.throttle);

snapshot = fullfile(runDir,"parameter_snapshot.param");
baseline = uav.readParamFile(fullfile(projectRoot,"config","autotune","baseline.param"));
speedReferenceNames = ["SCALING_SPEED","AIRSPEED_CRUISE"];
if preserveSpeedReference
    for name = speedReferenceNames
        P.ap.(name) = parameterValue(baseline,name);
    end
elseif isfinite(requestedSpeed)
    baseline.Value(ismember(baseline.Name,speedReferenceNames)) = P.init.Va;
end
selected = uav.writeDefaults(P,snapshot);
writetable(selected,fullfile(runDir,"project_defaults.csv"));
x6 = startsWith(cfg.profile,"x6pro_");
if x6
    % Truth passes through the sensor block unchanged. No MATLAB sensor defaults to SITL.
    P.fidelity.sensor = "NATIVE_SITL";
    P.interface.sensor_fidelity = "native_sitl";
    overrides = table;
else
    overrides = uav.sensorParameterOverrides(P);
end
runtime = struct("MAV_SYSID",1,"RC1_REVERSED",0,"RC2_REVERSED",0, ...
    "PTCH_TRIM_DEG",0,"KFF_THR2PTCH",0,"SIM_WIND_SPD",0,"SIM_WIND_TURB",0);
profile = table;
if x6
    profile = uav.readParamFile(fullfile(projectRoot,"tracking_test",cfg.profile_override_file));
    assert(parameterValue(profile,"INS_GYRO_FILTER")==20 && ...
        parameterValue(profile,"SCHED_LOOP_RATE")==50 && ~any(startsWith(profile.Name,"SIM_")), ...
        "X6Pro:Profile","Expected unmodified 20 Hz gyro filter and 50 Hz control loop.");
    nativeHz = 1000;
    if cfg.profile=="x6pro_control50", nativeHz=50; end
    runtime.SIM_RATE_HZ = nativeHz;
    plantMap = zeros(5,4);
    for idx=1:5
        names = "SERVO"+idx+"_"+["MIN","TRIM","MAX","REVERSED"];
        for col=1:4
            plantMap(idx,col) = parameterValue(selected,names(col));
        end
    end
elseif cfg.profile == "flightlog_matched"
    profile = uav.readParamFile(fullfile(projectRoot,"tracking_test",cfg.profile_override_file));
    approved = ["SCALING_SPEED","RLL2SRV_TCONST","RLL2SRV_RMAX", ...
        "PTCH2SRV_TCONST","PTCH2SRV_RMAX_UP","PTCH2SRV_RMAX_DN"];
    for axis = ["RLL","PTCH"]
        approved = [approved,axis+"_RATE_"+["P","I","D","FF","IMAX","FLTT","FLTE","FLTD","SMAX"]]; %#ok<AGROW>
    end
    assert(all(ismember(string(profile.Name),approved)) && all(isfinite(profile.Value)) && ...
        numel(unique(profile.Name)) == height(profile), ...
        "Tracking:UnapprovedOverride","The log profile contains an unapproved or ambiguous entry.");
end
final = uav.mergeParameters(selected,baseline,overrides,runtime,profile);
if x6
    assert(all(ismember(final.Name(startsWith(final.Name,"SIM_")), ...
        ["SIM_RATE_HZ","SIM_WIND_SPD","SIM_WIND_TURB"])),"X6Pro:Overrides","Unexpected sensor override");
end
newReference = P.init.Va;
if isfield(cfg,"turn_factor")
    factor = cfg.turn_factor;
    newReference = factor.speed_reference_mps;
    validateattributes(newReference,{'numeric'}, ...
        {'real','finite','scalar','>=',safety.airspeed_min_mps,'<=',safety.airspeed_max_mps});
    if strlength(factor.yaw_parameter)
        assert(ismember(factor.yaw_parameter,["KFF_RDDRMIX","YAW2SRV_DAMP"]), ...
            "Tracking:YawFactor","This diagnostic takes one mixing or yaw damping parameter.");
        candidate = table(factor.yaw_parameter,factor.yaw_value,'VariableNames',{'Name','Value'});
        metadata = fullfile(projectRoot,"tracking_test","configs","apm.pdef.xml");
        legality = uav.validateParameterSet(candidate,MetadataFile=metadata);
        assert(legality.Pass,"Tracking:YawFactorRange", ...
            "The same-commit parameter metadata rejects %s = %.6g.",factor.yaw_parameter,factor.yaw_value);
        final = uav.mergeParameters(final,candidate);
    end
end
uav.writeParamFile(snapshot,final);
writetable(final,fullfile(runDir,"parameter_values_requested.csv"));
P.controller.sitl.defaults_file_override = snapshot;

link = struct("step_s",h,"trim_pitch_deg",trimPitch,"initial_airspeed_mps",P.init.Va, ...
    "initial_altitude_m",P.init.altitude,"warmup_s",cfg.warmup_s, ...
    "max_warmup_s",cfg.warmup_s+10,"duration_s",cfg.duration_s, ...
    "safety",safety,"alpha_min_deg",P.control_authority.alpha_min_deg, ...
    "alpha_max_deg",P.control_authority.alpha_max_deg, ...
    "home",P.controller.sitl.home,"speedup",config.simulation.speedup, ...
    "commit",config.project.ardupilot.commit,"binary_relative_path", ...
    config.project.ardupilot.binary_relative_path);
if x6
    link.native_rate_hz = nativeHz;
    link.plant_servo_map = plantMap;
end
if newReference ~= P.init.Va
    rcConfig = P.interface.command_mapping.rc;
    link.throttle_speed_probe = struct("reference_mps",newReference,...
        "trim_fraction",P.trim.throttle,"gain_per_mps",0.12, ...
        "min_us",rcConfig.min_us,"max_us",rcConfig.max_us);
end
record = struct("status","initializing","stop_reason","", ...
    "initial_airspeed_mps",P.init.Va,"trim_pitch_deg",trimPitch, ...
    "trim_elevator_deg",rad2deg(P.trim.delta_e),"trim_throttle_pct",100*P.trim.throttle, ...
    "initial_altitude_m",P.init.altitude,"initial_heading_deg",rad2deg(P.init.heading), ...
    "trim_solver_altitude_m",trimSolverAltitude,"trim_lift_to_weight",liftRatio, ...
    "trim_thrust_residual_N",thrustResidual,"mass_kg",P.mass,"inertia_kgm2",P.inertia, ...
    "aero_mode",P.aero.mode, ...
    "airspeed_limits_mps",[safety.airspeed_min_mps,safety.airspeed_max_mps], ...
    "alpha_limits_deg",[link.alpha_min_deg,link.alpha_max_deg], ...
    "aero_table_speed_mps",[P.aero.table_speed_min,P.aero.table_speed_max], ...
    "aero_table_alpha_deg",rad2deg([P.aero.table_alpha_min,P.aero.table_alpha_max]), ...
    "wind_ned_mps",P.env.wind_ned,"gust_enabled",P.env.gust_enable, ...
    "actuator_fidelity",P.fidelity.actuator,"sensor_fidelity",P.fidelity.sensor, ...
    "random_seed",P.sensor.random_seed, ...
    "preserve_controller_speed_reference",preserveSpeedReference, ...
    "bridge_airspeed_reference_mps",newReference, ...
    "sitl_scaling_speed_requested_mps",parameterValue(final,"SCALING_SPEED"), ...
    "sitl_airspeed_cruise_requested_mps",parameterValue(final,"AIRSPEED_CRUISE"), ...
    "throttle_management","Original bridge P trim throttle + 0.12 times (Va_ref - Va); original limiting and FBWA throttle output.", ...
    "parameter_precedence","Clean SITL --wipe, built-in parameters, copied project defaults with baseline.param, project sensor overrides, isolation settings, approved log overrides.");
if isfield(P.meta,"lateral_model"), record.lateral_model = P.meta.lateral_model; end
if isfield(P.meta,"ar20_lateral"), record.ar20_lateral = P.meta.ar20_lateral; end
if x6
    record.aileron_limits_deg = rad2deg([P.limits.delta_LT; P.limits.delta_RT]);
    configured = config.aircraft.surface_limits_deg;
    expected = [configured.aileron_left(:)'; configured.aileron_right(:)'];
    assert(max(abs(record.aileron_limits_deg-expected),[],"all")<1e-9, ...
        "X6Pro:AileronLimits","Airframe and actuator travel limits differ.");
    record.native_rate_hz = nativeHz;
    if isfield(cfg,"roll_preview_s")
        link.record_native_timing = true;
        record.roll_preview_s = cfg.roll_preview_s;
    end
    record.parameter_precedence = "Firmware defaults, isolated project transport, active X6 Pro flight controls. No Simulink sensor overrides.";
    record.sensor_source = "SITL native sensor backend. The model receives remapped servo PWM.";
    record.flight_parameter_count = height(profile);
end
if isfield(cfg,"turn_factor")
    record.turn_factor = factor;
    record.parameter_precedence = record.parameter_precedence+" A diagnostic yaw override, if selected, is applied last.";
    if newReference ~= P.init.Va
        record.throttle_management = "Original throttle formula evaluated in the replay proxy with only a different airspeed reference; RC3 replaced before native FBWA.";
    end
end
if isfield(cfg,"aileron_tau_ms")
    record.aileron_tau_ms = cfg.aileron_tau_ms;
    record.actuator_time_constant_s = P.actuator.time_constant(:);
end
if isfield(cfg,"inertia_pct")
    record.inertia_pct = cfg.inertia_pct;
    record.principal_moments_kgm2 = moments;
    record.actuator_time_constant_s = P.actuator.time_constant(:);
    record.actuator_delay_s = P.actuator.delay_s(:);
end
writeJson(fullfile(runDir,"link_config.json"),link);
writeJson(fullfile(runDir,"initial_conditions.json"),record);

modelName = string(config.project.model_name);
modelFile = fullfile(projectRoot,"model",modelName+".slx");
assert(~bdIsLoaded(modelName),"Tracking:ExistingModel", ...
    "Close existing model %s before the test to avoid using an unrelated loaded copy.",modelName);
if isfield(cfg,"replay") || isfield(cfg,"inertia_pct")
    % Simulink can create an autosave beside the model after adding the
    % in-memory stop monitor. Keep even that backup inside this run.
    runModelFile = fullfile(runDir,modelName+".slx");
    [copied,detail] = copyfile(modelFile,runModelFile);
    assert(copied,"Tracking:ModelCopy","Could not isolate the replay model: %s",detail);
    modelFile = runModelFile;
end
fileGen = Simulink.fileGenControl("getConfig");
fileGenCleanup = onCleanup(@() Simulink.fileGenControl("setConfig","config",fileGen));
Simulink.fileGenControl("set","CacheFolder",fullfile(runDir,"simulink_cache"), ...
    "CodeGenFolder",fullfile(runDir,"simulink_codegen"),"createDir",true);
create_interface_buses;
load_system(modelFile);
modelCleanup = onCleanup(@() close_system(modelName,0));
assert(strcmpi(string(get_param(modelName,"FileName")),modelFile), ...
    "Tracking:WrongModel","Loaded model is not the selected copy.");
% Monitor only a stop marker from the owned process. All original blocks
% and their signal routes stay in use. Do not save this in-memory block.
monitor = modelName+"/Tracking_Termination_Monitor";
add_block("simulink/User-Defined Functions/Level-2 MATLAB S-Function",monitor, ...
    "FunctionName","tracking_stop_sfunc");
set_param(monitor,"UserData",runDir);
stopBlock = modelName+"/Tracking_Termination_Sink";
add_block("simulink/Sinks/Stop Simulation",stopBlock);
add_line(modelName,"Tracking_Termination_Monitor/1","Tracking_Termination_Sink/1");
in = Simulink.SimulationInput(modelName);
in = in.setVariable("P",P);

distro = string(config.project.wsl.preferred_distro);
helper = fullfile(projectRoot,"tracking_test","helpers","tracking_sitl.ps1");
sitlCleanup = onCleanup(@() stopSITL(helper,runDir,distro));
try
    uav.invokePowerShell(helper,["-Action","start","-RunDirectory",runDir,"-Distro",distro]);
    launch = jsondecode(fileread(fullfile(runDir,"tracking_link.json")));
    P.controller.sitl.host = string(launch.windows_virtual_ip);
    P.controller.sitl.servo_port = launch.transport_port;
    in = in.setVariable("P",P);
    in = in.setModelParameter("StopTime",string(P.sim.stop_time), ...
        "SolverType","Fixed-step","Solver","ode4", ...
        "FixedStep",string(config.simulation.base_step_s), ...
        "SimulationMode","normal","ReturnWorkspaceOutputs","on");
    out = sim(in);
    if ~isempty(out.ErrorMessage)
        error("Tracking:SimulationFailed","%s",out.ErrorMessage);
    end
    truth = uav.writeSimulationData(out,P,h,fullfile(runDir,"simulation_data.csv"));
    save(fullfile(runDir,"simulink_raw_timeseries.mat"),"out","-v7.3");
catch ex
    simulationError = string(getReport(ex,"extended","hyperlinks","off"));
    writeText(fullfile(runDir,"simulation_error.txt"),simulationError);
    fprintf(2,"%s\n",simulationError);
end
clear sitlCleanup
awaitCleanup(runDir);
if isfile(fullfile(runDir,"tracking_link.json"))
    record.sitl = jsondecode(fileread(fullfile(runDir,"tracking_link.json")));
end
if isfile(fullfile(runDir,"tracking_status.json"))
    status = jsondecode(fileread(fullfile(runDir,"tracking_status.json")));
    fields = fieldnames(status);
    for k = 1:numel(fields), record.(fields{k}) = status.(fields{k}); end
else
    record.status = "simulation_error";
    record.stop_reason = "No terminal state returned from the WSL bridge.";
end
if exist("simulationError","var")
    record.status = "simulation_error";
    record.stop_reason = simulationError;
end

if isfile(fullfile(runDir,"tracking_link.json"))
    [exportPass,exportDetail] = uav.exportDataFlash(runDir,distro);
else
    exportPass = false;
    exportDetail = "The owned SITL process did not reach startup.";
end
record.dataflash_export_pass = exportPass;
record.dataflash_export_detail = string(exportDetail);
readback = uav.validateParameterReadback(snapshot,fullfile(runDir,"parameter_readback.csv"));
writetable(readback,fullfile(runDir,"parameter_validation.csv"));
record.missing_or_mismatched_parameters = readback.Name(~readback.Pass);
record.sitl_scaling_speed_readback_mps = effectiveParameter(readback,"SCALING_SPEED");
record.sitl_airspeed_cruise_readback_mps = effectiveParameter(readback,"AIRSPEED_CRUISE");
critical = ["RC1_","RC2_","RC3_","SERVO","ARSPD_","AIRSPEED","PTCH_","PTCH2","RLL_", ...
    "RLL2","KFF_","STAB_","MAV_SYSID","SIM_WIND","SCALING_SPEED","FLTMODE","TRIM_THROTTLE"];
mismatch = readback.Name(~readback.Pass);
parameterPass = ~any(startsWith(mismatch,critical));
if x6
    parameterPass = parameterPass && ~any(ismember(mismatch,[profile.Name;"SIM_RATE_HZ"]));
    record.gyro_filter_hz = effectiveParameter(readback,"INS_GYRO_FILTER");
    record.flight_parameters_verified = all(ismember(profile.Name,readback.Name(readback.Pass)));
    record.native_rate_readback = effectiveParameter(readback,"SIM_RATE_HZ");
end
record.critical_parameter_readback_pass = parameterPass;
if exist("truth","var") && isfile(fullfile(runDir,"tracking_command_trace.csv"))
    [trace,diagnostic] = tracking_build_trace(truth,runDir,record,link,P,parameterPass);
    names = fieldnames(diagnostic);
    for k = 1:numel(names), record.(names{k}) = diagnostic.(names{k}); end
    if record.status == "complete" && (~parameterPass || ~any(trace.valid_for_metrics))
        record.status = "evidence_incomplete";
        record.stop_reason = "Completed simulation without verified parameter, mode, and target coverage.";
    end
end
end

function result = parameterValue(parameters,name)
result = parameters.Value(parameters.Name==name);
assert(isscalar(result),"Tracking:MissingSpeedReference", ...
    "Expected exactly one parameter value for %s.",name);
end

function result = effectiveParameter(readback,name)
result = readback.ReadBack(readback.Name==name & readback.Pass);
if isempty(result), result = NaN; end
end

function restoreEnvironment(oldPath,oldDir)
cd(oldDir);
path(oldPath);
end

function awaitCleanup(runDir)
if ~isfile(fullfile(runDir,"tracking_link.json")), return; end
for attempt = 1:60
    if isfile(fullfile(runDir,"tracking_cleanup.json")), return; end
    pause(0.1);
end
end

function stopSITL(helper,runDir,distro)
try
    uav.invokePowerShell(helper,["-Action","stop","-RunDirectory",runDir,"-Distro",distro]);
catch ex
    writeText(fullfile(runDir,"cleanup_error.txt"),ex.message);
end
end

function writeJson(file,value)
writeText(file,jsonencode(value,"PrettyPrint",true));
end

function writeText(file,value)
fid = fopen(file,"w","n","UTF-8");
assert(fid>=0,"Tracking:Output","Cannot write %s.",file);
c = onCleanup(@() fclose(fid));
fprintf(fid,"%s\n",value);
end
