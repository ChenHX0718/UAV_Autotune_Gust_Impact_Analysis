% Replay the cruise and turn targets extracted from the original BIN copy.
replay_profile = "x6pro_native";  % X6 Pro flight settings. x6pro_control50 is the clock-only control.
replay_segment = "all";                % "all", "cruise" or "turn"
replay_plot = true;                    % display per-run tracking plots at the end
% Batch launch uses the same entry point as interactive MATLAB.
if strlength(getenv("TRACKING_REPLAY_PROFILE"))
    replay_profile = string(getenv("TRACKING_REPLAY_PROFILE"));
end
if strlength(getenv("TRACKING_REPLAY_SEGMENT"))
    replay_segment = string(getenv("TRACKING_REPLAY_SEGMENT"));
    replay_plot = false;
end
replay_tracking_root = string(fileparts(mfilename("fullpath")));
addpath(fullfile(replay_tracking_root,"helpers"),"-begin");
flightlog_replay_results = tracking_execute_replay(replay_tracking_root,replay_profile,replay_segment,replay_plot);
