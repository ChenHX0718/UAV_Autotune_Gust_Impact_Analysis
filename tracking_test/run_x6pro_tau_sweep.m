% Closed-loop sensitivity of the left and right aileron servos only.
x6pro_tau_output = runTauSweep(string(fileparts(mfilename("fullpath"))));

function out = runTauSweep(root)
oldPath = path;
restore = onCleanup(@()path(oldPath));
helpers = fullfile(root,"helpers");
addpath(helpers,fullfile(fileparts(root),"matlab"),"-begin");
out = fullfile(root,"results","X6Pro_20261218_162521_665");
reference = readlines(fullfile(out,"runs.txt"),"Encoding","UTF-8");
folder = fullfile(out,"tau_"+string(datetime("now","Format","yyyyMMdd_HHmmss_SSS")));
mkdir(folder);
try
    assert(~bdIsLoaded("UAV_Autotune_Model_4Axis"),"Close UAV_Autotune_Model_4Axis before running.");
    runs = strings(4,1);
    runs(1) = strip(reference(1));
    assert(endsWith(runs(1),"20261218_162527_544_Replay_turn_x6pro_native") && ...
        isfile(fullfile(runs(1),"trace.csv")),"Missing reference turn replay.");
    tau = [35 50 70 100];
    fprintf("Reference 35 ms  %s\n",runs(1));
    writelines(runs(1),fullfile(folder,"runs.txt"),"Encoding","UTF-8");
    for k = 2:4
        fprintf("Aileron time constant %g ms  (%d/3)\n",tau(k),k-1);
        writelines("Running "+tau(k)+" ms",fullfile(folder,"status.txt"));
        res = tracking_execute_replay(root,"x6pro_native","turn",false,struct(),tau(k));
        assert(string(res.status)=="complete","Run status %s. Check %s",res.status,res.directory);
        runs(k) = string(res.directory);
        writelines(runs(1:k),fullfile(folder,"runs.txt"),"Encoding","UTF-8");
    end
    copyfile(fullfile(folder,"runs.txt"),fullfile(out,"tau_runs.txt"),"f");
    writelines("Rebuilding comparison",fullfile(folder,"status.txt"));
    [code,detail] = system(sprintf('python -X utf8 "%s" --campaign "%s"',fullfile(helpers,"x6pro_report.py"),out));
    disp(detail);
    assert(code==0,"Failed to build the comparison: %s",detail);
    writelines("Complete",fullfile(folder,"status.txt"));
    fprintf("Results  %s\n",fullfile(out,"x6pro_comparison.html"));
catch ex
    writelines(string(getReport(ex,"extended","hyperlinks","off")),fullfile(folder,"error.txt"));
    rethrow(ex)
end
end
