% X6 Pro turn, without the original flight log or any historical results directory.
% false: run four fresh cases (recommended on a different machine).
% true: reuse the archived 35 ms case only with the identical SITL binary.
reuseArchived35 = false;
x6pro_tau_output = runTauSweep(string(fileparts(mfilename("fullpath"))),reuseArchived35);

function out = runTauSweep(root,reuse)
oldPath = path;
restore = onCleanup(@()path(oldPath));
helpers = fullfile(root,"helpers");
addpath(helpers,fullfile(fileparts(root),"matlab"),"-begin");
baseline = fullfile(root,"baselines","x6pro_turn");
reporter = fullfile(helpers,"x6pro_tau_replay.py");
assert(~bdIsLoaded("UAV_Autotune_Model_4Axis"),"Close UAV_Autotune_Model_4Axis before running.");
[code,detail] = system(sprintf('python -X utf8 "%s" --check',reporter));
assert(code==0,"Verify the baseline and Python environment first. %s",detail);
cfg = jsondecode(fileread(fullfile(baseline,"config.json")));
cfg.name = string(cfg.name);
cfg.profile = string(cfg.profile);
assert(cfg.profile=="x6pro_native" && string(cfg.replay.output_label)=="turn" && ...
    ~isfield(cfg,"aileron_tau_ms") && cfg.command.sampled_replay,"Unexpected reference configuration.");
out = fullfile(root,"results","X6Pro_tau_"+string(datetime("now","Format","yyyyMMdd_HHmmss_SSS")));
assert(~isfolder(out),"Campaign already exists.");
mkdir(out);
fprintf("Campaign: %s\n",out);
try
    tau = [35 50 70 100];
    runs = strings(4,1);
    if reuse
        runs(1) = "archive:35";
    end
    for k = (1+double(reuse)):4
        fprintf("Aileron time constant %g ms (%d/4)\n",tau(k),k);
        writelines("Running "+tau(k)+" ms",fullfile(out,"status.txt"));
        test = cfg;
        if k > 1
            test.aileron_tau_ms = tau(k);
        end
        res = tracking_execute(test,root);
        assert(string(res.status)=="complete","Run status %s. Check %s",res.status,res.directory);
        [~,runName] = fileparts(string(res.directory));
        runs(k) = "../"+runName;
        writelines(runs(1:k),fullfile(out,"tau_runs.txt"),"Encoding","UTF-8");
    end
    writelines("Rebuilding comparison",fullfile(out,"status.txt"));
    [code,detail] = system(sprintf('python -X utf8 "%s" --campaign "%s"',reporter,out));
    disp(detail);
    assert(code==0,"Failed to build the comparison. %s",detail);
    writelines("Complete",fullfile(out,"status.txt"));
    fprintf("Results: %s\n",fullfile(out,"turn_tau.html"));
catch ex
    writelines(string(getReport(ex,"extended","hyperlinks","off")),fullfile(out,"error.txt"));
    rethrow(ex)
end
end
