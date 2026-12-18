function tracking_reprocess_run(runDir)
% Regenerate a run's metrics and figures from authoritative stored samples.
arguments
    runDir (1,1) string
end
runDir = string(java.io.File(runDir).getCanonicalPath());
runRecord = fullfile(runDir,"run_record.json");
record = jsondecode(fileread(runRecord));
cfg = jsondecode(fileread(fullfile(runDir,"config.json")));
link = jsondecode(fileread(fullfile(runDir,"link_config.json")));
plant = readtable(fullfile(runDir,"simulation_data.csv"));
readback = readtable(fullfile(runDir,"parameter_validation.csv"),TextType="string");
pwmChannel = ["SERVO3","SERVO1","SERVO5","SERVO2","SERVO4"];
P.actuator.pwm_min = actuatorLimits(readback,pwmChannel+"_MIN");
P.actuator.pwm_max = actuatorLimits(readback,pwmChannel+"_MAX");
P.aero.table_speed_min = record.aero_table_speed_mps(1);
P.aero.table_speed_max = record.aero_table_speed_mps(2);
P.aero.table_alpha_min = deg2rad(record.aero_table_alpha_deg(1));
P.aero.table_alpha_max = deg2rad(record.aero_table_alpha_deg(2));
[trace,diagnostic] = tracking_build_trace(plant,runDir,record,link,P,record.critical_parameter_readback_pass);
fields = fieldnames(diagnostic);
for k=1:numel(fields), record.(fields{k}) = diagnostic.(fields{k}); end
record.reprocessed_from_raw_packet_trace = true;
cfg.plot_live = false;
fid = fopen(runRecord,"w","n","UTF-8");
assert(fid>=0,"Tracking:Output","Cannot update %s.",runRecord);
fprintf(fid,"%s\n",jsonencode(record,"PrettyPrint",true));
fclose(fid);
tracking_save_results(runDir,cfg,trace,record);
end

function values = actuatorLimits(readback,names)
[found,i] = ismember(names,string(readback.Name));
assert(all(found) && all(isfinite(readback.ReadBack(i))),"Tracking:MissingLimits", ...
    "Expected verified servo limit readback.");
values = reshape(readback.ReadBack(i),[],1);
end
