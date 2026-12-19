% Isolated X6 Pro T1 (turn) and T2 (roll steps) campaign.
% Run again to resume the last interrupted campaign. Set true for a fresh pair of baselines.
newInertiaCampaign = false;
inertiaOutput = runInertia(string(fileparts(mfilename("fullpath"))),newInertiaCampaign);

function out = runInertia(root,fresh)
old = path;
restore = onCleanup(@()path(old));
helpers = fullfile(root,"helpers");
addpath(helpers,fullfile(fileparts(root),"matlab"),"-begin");
assert(~bdIsLoaded("UAV_Autotune_Model_4Axis"),"Close the loaded UAV model before running.");
[rc,detail] = system(sprintf('python -X utf8 "%s" --check',fullfile(helpers,"x6pro_tau_replay.py")));
assert(rc==0,"Baseline check failed. %s",detail);
base = jsondecode(fileread(fullfile(root,"baselines","x6pro_turn","config.json")));
base.profile = string(base.profile);
assert(base.profile=="x6pro_native" && base.command.sampled_replay && base.warmup_s==20);
parent = fullfile(root,"results");
if ~isfolder(parent), mkdir(parent); end
prior = dir(fullfile(parent,"X6Pro_inertia_*"));
prior = prior([prior.isdir]);
if ~isempty(prior) && ~fresh && ~isfile(fullfile(parent,prior(end).name,"complete.txt"))
    out = fullfile(parent,prior(end).name);
else
    out = fullfile(parent,"X6Pro_inertia_"+string(datetime("now","Format","yyyyMMdd_HHmmss_SSS")));
    mkdir(out);
end
lock = java.io.File(char(fullfile(out,"running.lock")));
assert(lock.createNewFile(),"Campaign busy. Check status.txt and the running MATLAB session.");
unlock = onCleanup(@()delete(fullfile(out,"running.lock")));
fprintf("Campaign: %s\n",out);
points = [-30 -20 -15 -10 -5 -2 0 2 5 10 15 20 30];
count = 0;
try
    for k = [7 4 10 2 12 1 13 5 9 3 11 6 8]
        for task = ["T1" "T2"]
            count = count+1;
            label = task+compose("_A%02d",k);
            entry = fullfile(out,label+".txt");
            if isfile(entry)
                previous = fullfile(parent,strtrim(fileread(entry)));
                r = jsondecode(fileread(fullfile(previous,"run_record.json")));
                assert(string(r.test)==label && r.inertia_pct==points(k) && ...
                    isfield(r,"lateral_model") && string(r.lateral_model)=="AR20" && ...
                    string(r.status)=="complete" && isfile(fullfile(previous,"trace.csv")), ...
                    "Invalid checkpoint or older aircraft. Set newInertiaCampaign=true. File %s",entry);
                continue
            end
            cfg = base;
            cfg.name = label;
            cfg.inertia_pct = points(k);
            if task=="T2"
                cfg = rmfield(cfg,"replay");
                cfg.duration_s = 50;
                cfg.command = struct("type","table","pitch_mode","offset_from_trim", ...
                    "time_s",0:10:40,"roll_deg",[0 10 0 -10 0],"pitch_deg",zeros(1,5), ...
                    "interpolation","previous");
            end
            msg = compose("%d/26  %s  Ix %+g%%",count,label,points(k));
            fprintf("\n%s\n",msg);
            writelines(msg,fullfile(out,"status.txt"));
            result = tracking_execute(cfg,root);
            assert(string(result.status)=="complete" && isfile(fullfile(result.directory,"trace.csv")), ...
                "Check %s (status %s). Run this script again to resume.",result.directory,result.status);
            [~,name] = fileparts(string(result.directory));
            writelines(name,entry,"Encoding","UTF-8");
        end
    end
    writelines("Checking results",fullfile(out,"status.txt"));
    [rc,detail] = system(sprintf('python -X utf8 "%s" --campaign "%s"',fullfile(helpers,"x6pro_inertia.py"),out));
    disp(detail);
    assert(rc==0,"Analysis failed. %s",detail);
    writelines("Complete",fullfile(out,"complete.txt"));
    writelines("Complete",fullfile(out,"status.txt"));
    fprintf("Report: %s\n",fullfile(out,"inertia.html"));
catch ex
    writelines(string(getReport(ex,"extended","hyperlinks","off")),fullfile(out,"status.txt"));
    rethrow(ex)
end
end
