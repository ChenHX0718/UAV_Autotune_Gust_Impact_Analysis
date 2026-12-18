function results = tracking_execute(cfg, trackingRoot)
% Execute each test in a fresh run directory under the copied project.
arguments
    cfg struct
    trackingRoot (1,1) string
end
projectRoot = string(fileparts(trackingRoot));
if ~isfile(fullfile(trackingRoot,"configs","工程_SHA256_测试前.csv")) || ...
        ~isfile(fullfile(projectRoot,"config","project.json"))
    error("Tracking:UnverifiedCopy", "请从已进行测试前校验的工程副本运行此脚本。");
end
cfg.profile = string(validatestring(cfg.profile,["project_original","flightlog_matched","x6pro_native","x6pro_control50"]));
cfg.profile_override_file = "";
if startsWith(cfg.profile,"x6pro_")
    savedPath = path;
    restorePath = onCleanup(@()path(savedPath));
    addpath(fullfile(projectRoot,"matlab"),"-begin");
    assert(~isfield(cfg,"turn_factor"),"X6Pro:Locked","Flight profile cannot use tuning overrides.");
    cfg.profile_override_file = fullfile(trackingRoot,"configs","x6pro_controller.param");
    flightParams = uav.readParamFile(cfg.profile_override_file);
elseif cfg.profile == "flightlog_matched"
    cfg.profile_override_file = fullfile(trackingRoot,"configs","flightlog_matched.param");
    if ~isfile(cfg.profile_override_file)
        error("Tracking:NoFlightProfile","缺少核对后的 flightlog_matched.param，B 方案未启动。");
    end
end
validateattributes(cfg.warmup_s,{'numeric'},{'real','finite','positive','scalar'});
if ~isempty(cfg.initial.airspeed_mps)
    validateattributes(cfg.initial.airspeed_mps,{'numeric'},{'real','finite','positive','scalar'});
end
project = jsondecode(fileread(fullfile(projectRoot,"config","project.json")));
aircraft = jsondecode(fileread(fullfile(projectRoot,"config","aircraft",project.aircraft_id+".json")));
cases = cfg;
if cfg.suite
    cases = standardCases(cfg);
    if isfield(cfg,"standard_cases")
        available = string({cases.name});
        requested = string(cfg.standard_cases);
        assert(~isempty(requested) && all(ismember(requested,available)) && ...
            numel(unique(requested)) == numel(requested), ...
            "Tracking:StandardCases","选定的标准测试须有效且不重复。");
        [~,selection] = ismember(requested,available);
        cases = cases(selection);
    end
end
results = struct("name",{}, "directory",{}, "status",{});
for k = 1:numel(cases)
    test = cases(k);
    validateattributes(test.duration_s,{'numeric'},{'real','finite','positive','scalar'});
    test.command_limits_deg = [-aircraft.roll_limit_deg aircraft.roll_limit_deg; ...
        aircraft.pitch_limit_min_deg aircraft.pitch_limit_max_deg];
    if startsWith(cfg.profile,"x6pro_")
        bank = flightParams.Value(flightParams.Name=="ROLL_LIMIT_DEG");
        test.command_limits_deg = [-bank bank;flightParams.Value(flightParams.Name=="PTCH_LIM_MIN_DEG") ...
            flightParams.Value(flightParams.Name=="PTCH_LIM_MAX_DEG")];
    end
    test.command_rate_warning_deg_s = [10 4];
    tracking_command(test,[],[]);
    if isempty(regexp(test.name,'^[\w-]+$','once'))
        error("Tracking:TestName","测试名仅支持字母、数字、下划线和短横线。");
    end
    stamp = string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
    runDir = fullfile(trackingRoot,"results",stamp+"_"+test.name+"_"+test.profile);
    if isfolder(runDir)
        [~,uniqueSuffix] = fileparts(tempname);
        runDir = runDir+"_"+uniqueSuffix;
    end
    mkdir(runDir);
    writeText(fullfile(runDir,"config.json"),jsonencode(test,"PrettyPrint",true));
    fprintf('\n%s / %s\n%s\n',test.profile,test.name,runDir);
    trace = table(zeros(0,1),VariableNames="time_s");
    try
        [trace,record] = tracking_run_closed_loop(test,runDir,projectRoot);
    catch ex
        details = string(getReport(ex,"extended","hyperlinks","off"));
        writeText(fullfile(runDir,"error.txt"),details);
        fprintf(2,'%s\n',details);
        record = struct("status","error","stop_reason",string(ex.message),"identifier",string(ex.identifier));
    end
    if ~isfield(record,"status")
        record.status = "unknown";
    end
    record.profile = test.profile;
    record.test = string(test.name);
    record.project_version = string(project.version);
    record.expected_firmware_commit = string(project.ardupilot.commit);
    record.matlab_release = string(version("-release"));
    writeText(fullfile(runDir,"run_record.json"),jsonencode(record,"PrettyPrint",true));
    try
        tracking_save_results(runDir,test,trace,record);
    catch ex
        details = string(getReport(ex,"extended","hyperlinks","off"));
        writeText(fullfile(runDir,"postprocessing_error.txt"),details);
        fprintf(2,'%s\n',details);
        save(fullfile(runDir,"trace_recovery.mat"),"trace","record","test");
    end
    results(end+1) = struct("name",test.name,"directory",runDir,"status",record.status); %#ok<AGROW>
    fprintf('%s: %s\n',test.name,record.status);
end
end

function cases = standardCases(cfg)
cases = repmat(cfg,1,4);
names = ["T0_trim_hold","T1_roll_steps","T2_pitch_steps","T3_sine"];
for k = 1:numel(cases)
    cases(k).name = names(k);
    cases(k).command.type = "table";
    cases(k).command.pitch_mode = "offset_from_trim";
    cases(k).command.interpolation = "previous";
    cases(k).command.time_s = 0:10:40;
    cases(k).command.roll_deg = zeros(1,5);
    cases(k).command.pitch_deg = zeros(1,5);
    cases(k).duration_s = 50;
end
cases(1).duration_s = 30;
cases(1).command.time_s = 0;
cases(1).command.roll_deg = 0;
cases(1).command.pitch_deg = 0;
cases(2).command.roll_deg = [0 10 0 -10 0];
cases(3).command.pitch_deg = [0 2 0 -2 0];
cases(4).duration_s = 48;
cases(4).command.type = "sine";
cases(4).command.amplitude_deg = [5 1];
cases(4).command.offset_deg = [0 0];
cases(4).command.period_s = [24 24];
end

function writeText(filename,value)
fid = fopen(filename,"w","n","UTF-8");
assert(fid >= 0,"Tracking:Write","无法写入 %s。",filename);
closer = onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',value);
end
