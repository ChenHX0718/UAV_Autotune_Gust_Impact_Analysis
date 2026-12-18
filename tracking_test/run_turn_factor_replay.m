% One-factor replay diagnostics. Each case starts an independent SITL.
turn_case = "B_speed";
speed_reference_mps = 14.80;
if strlength(getenv("TRACKING_TURN_CASE"))
    turn_case = string(getenv("TRACKING_TURN_CASE"));
end
if strlength(getenv("TRACKING_TURN_SPEED"))
    speed_reference_mps = str2double(getenv("TRACKING_TURN_SPEED"));
end
turn_root = string(fileparts(mfilename("fullpath")));
addpath(fullfile(turn_root,"helpers"),"-begin");
factor = struct("label",turn_case,"speed_reference_mps",speed_reference_mps,...
    "yaw_parameter","","yaw_value",[]);
turn_profile = "flightlog_matched";
switch turn_case
    case "A_speed"
        turn_profile = "project_original";
    case "B_ref"
        windows = jsondecode(fileread(fullfile(turn_root,"data","flightlog_replay","replay_windows.json")));
        factor.speed_reference_mps = windows.turn.initial_tas_mps;
    case "B_speed"
        % Base for the yaw comparisons at the new airspeed reference.
    case {"B_speed_mix","B_speed_mix0","B_speed_damp"}
        flight = readtable(fullfile(turn_root,"configs","flightlog_parameters_gentle_turn.csv"),...
            "TextType","string");
        if turn_case == "B_speed_damp"
            factor.yaw_parameter = "YAW2SRV_DAMP";
        else
            factor.yaw_parameter = "KFF_RDDRMIX";
        end
        factor.yaw_value = flight.Value(flight.Name==factor.yaw_parameter);
        if turn_case == "B_speed_mix0", factor.yaw_value = 0; end
        validateattributes(factor.yaw_value,{'numeric'},{'real','finite','scalar'});
    otherwise
        error("Tracking:TurnCase","未知转弯对照工况 %s。",turn_case);
end
turn_results = tracking_execute_replay(turn_root,turn_profile,"turn",false,factor);
