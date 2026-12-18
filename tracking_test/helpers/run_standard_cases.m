% Command-line driver for reproducing independently initialized standard cases.
% Normal interactive use is through run_tracking_test.m.
trackingRoot = string(fileparts(fileparts(mfilename("fullpath"))));
addpath(fullfile(trackingRoot,"helpers"),"-begin");
cfg = struct("profile",string(getenv("TRACKING_PROFILE")),"name","standard", ...
    "suite",true,"warmup_s",20,"duration_s",50,"initial",struct("airspeed_mps",[]), ...
    "plot_live",false,"save_results",true);
cfg.command = struct("type","table","pitch_mode","offset_from_trim", ...
    "time_s",0,"roll_deg",0,"pitch_deg",0,"interpolation","previous");
selection = string(getenv("TRACKING_STANDARD_CASES"));
if strlength(selection)
    cfg.standard_cases = split(selection,",")';
end
tracking_results = tracking_execute(cfg,trackingRoot);
disp(struct2table(tracking_results));
