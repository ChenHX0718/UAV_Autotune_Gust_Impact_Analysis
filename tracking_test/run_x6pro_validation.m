% Re-run X6 Pro replay. Uses only project SITL, no hardware or GCS connection.
% The 50 Hz turn is a matched-parameter control, not the historical B run.
x6pro_output = runCampaign(string(fileparts(mfilename("fullpath"))));

function out = runCampaign(root)
oldPath = path;
restore = onCleanup(@()path(oldPath));
helpers=fullfile(root,"helpers");
addpath(helpers,fullfile(fileparts(root),"matlab"),"-begin");
out=fullfile(root,"results","X6Pro_"+string(datetime("now","Format","yyyyMMdd_HHmmss_SSS")));
assert(~isfolder(out),"Unexpected existing campaign folder");
mkdir(out);
fprintf("X6 Pro replay results: %s\n",out);
try
    assert(~bdIsLoaded("UAV_Autotune_Model_4Axis"),"Close UAV_Autotune_Model_4Axis before running.");
    [code,detail] = system('python -X utf8 -c "import pandas,numpy,scipy,matplotlib"');
    assert(code==0,"Missing Python requirements: %s",detail);
    [code,detail] = system(sprintf('python -X utf8 "%s"',fullfile(helpers,"x6pro_parameters.py")));
    assert(code==0,"Failed to check flight parameters: %s",detail);
    disp(detail);
    cases=["x6pro_native","turn";"x6pro_control50","turn";"x6pro_native","cruise"];
    runs=strings(size(cases,1),1);
    for i=1:size(cases,1)
        res=tracking_execute_replay(root,cases(i,1),cases(i,2),false);
        [~,runName]=fileparts(string(res.directory));
        runs(i)="../"+runName;
        writelines(runs(1:i),fullfile(out,"runs.txt"),"Encoding","UTF-8");
        assert(string(res.status)=="complete","Run status %s. Check %s",res.status,res.directory);
    end
    [code,detail]=system(sprintf('python -X utf8 "%s" --campaign "%s"',fullfile(helpers,"x6pro_report.py"),out));
    disp(detail);
    assert(code==0,"Failed to build the comparison: %s",detail);
    fprintf("Results: %s\n",fullfile(out,"x6pro_comparison.html"));
    if usejava('desktop'), web(fullfile(out,"x6pro_comparison.html"),"-browser"); end
catch ex
    writelines(string(getReport(ex,"extended","hyperlinks","off")),fullfile(out,"error.txt"));
    rethrow(ex)
end
end
