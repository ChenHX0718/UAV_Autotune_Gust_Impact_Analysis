function results = tracking_execute_replay(root,profile,segment,plotVisible,turnFactor,aileronTauMs)
% Use original DataFlash target timestamps on the existing 50 Hz FBWA bridge.
if nargin < 5, turnFactor = struct; end
segments = ["cruise","turn"];
segment = string(validatestring(segment,["all",segments]));
if segment ~= "all", segments = segment; end
windows = jsondecode(fileread(fullfile(root,"data","flightlog_replay","replay_windows.json")));
results = struct("name",{}, "directory",{}, "status",{});
for name = segments
    ref = windows.(name);
    rows = readtable(fullfile(root,ref.flight_att_csv),"VariableNamingRule","preserve");
    bootUs = rows.TimeUS(:);
    originUs = ref.flight_replay_origin_time_us;
    endUs = ref.flight_end_time_us;
    assert(bootUs(1) <= originUs && bootUs(2) > originUs && ...
        all(diff(bootUs) > 0 & diff(bootUs) <= 80000) && bootUs(end) <= endUs, ...
        "TrackingReplay:Timestamp","回放源时间必须连续且包含起点前的因果保持值。");
    input = [rows.DesRoll(:),rows.DesPitch(:)];
    assert(all(isfinite(input(:))),"TrackingReplay:Targets","回放姿态目标含无效值。");
    % The only inserted schedule point is t=0, held from the last
    % recorded target at/before the replay origin. Other times stay intact.
    schedule = (bootUs-originUs)/1e6;
    schedule(1) = 0;
    duration = (endUs-originUs)/1e6 + 0.16;
    % Keep a short final hold to obtain logger coverage through endUs.
    cfg = struct("profile",profile,"name","Replay_"+name,"suite",false, ...
        "warmup_s",20,"duration_s",duration,"plot_live",plotVisible,"save_results",true);
    cfg.initial = struct("airspeed_mps",ref.initial_tas_mps,"altitude_m",ref.initial_altitude_m, ...
        "heading_deg",ref.initial_heading_deg,"preserve_controller_speed_reference",true);
    cfg.command = struct("type","table","pitch_mode","absolute","time_s",schedule, ...
        "roll_deg",input(:,1),"pitch_deg",input(:,2),"interpolation","previous", ...
        "sampled_replay",true);
    cfg.replay = ref;
    cfg.replay.profile = profile;
    cfg.replay.simulation_end_hold_s = 0.16;
    cfg.replay.command_source = "00000015.BIN DataFlash ATT.DesRoll/DesPitch, original TimeUS";
    cfg.replay.scheduling = "Causal zero-order hold onto 50 Hz native command grid.";
    if nargin >= 6
        assert(profile=="x6pro_native" && name=="turn" && isempty(fieldnames(turnFactor)), ...
            "X6Pro:TauCase","Only the native turn replay supports this sweep.");
        validateattributes(aileronTauMs,{'numeric'},{'real','scalar','finite'});
        assert(ismember(aileronTauMs,[35 50 70 100]),"X6Pro:TauValue","Unexpected time constant.");
        cfg.aileron_tau_ms = aileronTauMs;
    end
    if ~isempty(fieldnames(turnFactor))
        assert(name=="turn","TrackingReplay:TurnFactor","The turn diagnostic uses the turning window.");
        cfg.name = "Turn_"+turnFactor.label;
        cfg.turn_factor = turnFactor;
    end
    item = tracking_execute(cfg,root);
    results = [results,item]; %#ok<AGROW>
end
disp(struct2table(results));
end
