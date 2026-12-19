function result = test_configuration()
%TEST_CONFIGURATION Validate the single V5.4.1 interface/configuration contract.
root = fileparts(fileparts(mfilename("fullpath")));
project = jsondecode(fileread(fullfile(root,"config","project.json")));
assert(string(project.version) == "5.4.1");
assert(double(project.native_autotune.default_level) == 2);
baseline = uav.readParamFile(fullfile(root,"config","autotune","baseline.param"));
level = baseline.Value(baseline.Name == "AUTOTUNE_LEVEL");
assert(isscalar(level) && level == 2);
for axisName = ["roll","pitch"]
    cfg = uav.loadConfiguration("native_"+axisName+"_autotune");
    assert(string(cfg.scenario.command_semantics) == "rc_normalized");
    assert(~isfield(cfg.scenario,"desired_internal_roll_deg"));
    assert(~isfield(cfg.scenario,"desired_internal_pitch_deg"));
end
% The normal runner and direct model initialization must select the same plant.
P = uav_config("UAV_A",14.08);
legacy = uav_config("UAV_A",14.08,"XFLR5");
Q = uav.configureRun(cfg,fullfile(root,"results"),InitialAirspeed=14.08);
assert(P.meta.lateral_model=="AR20" && Q.meta.lateral_model=="AR20");
assert(legacy.meta.lateral_model=="XFLR5" && ~isfield(legacy.meta,"ar20_lateral"));
assert(max(abs(P.inertia-[7.53261 0 -.03591;0 1.15016 0;-.03591 0 8.63343]),[],"all")<1e-12);
assert(isequal(P.inertia,Q.inertia) && abs(legacy.inertia(1,1)-7.533)<1e-12);
assert(abs(P.aero.Cl_da-.402331132075995)<1e-12 && abs(P.aero.Cn_dr+.0519786998896547)<1e-12);
assert(abs(legacy.aero.Cl_da-.396875627)<1e-8 && isequal(P.trim,legacy.trim));
assert(~strcmp(P.meta.aircraft_fingerprint,legacy.meta.aircraft_fingerprint));
keys = ["CY_beta","Cl_beta","Cn_beta";"CY_p","Cl_p","Cn_p";"CY_r","Cl_r","Cn_r"; ...
        "CY_da","Cl_da","Cn_da";"CY_dr","Cl_dr","Cn_dr"];
for k = 1:numel(keys)
    assert(P.aero.(keys(k))==P.meta.ar20_lateral.derivatives(k));
    assert(Q.aero.(keys(k))==P.aero.(keys(k)));
end
for key = ["CL_alpha","Cm_alpha","CL_q","Cm_q","CL_de","Cm_de"]
    assert(P.aero.(key)==legacy.aero.(key));
end
result = struct("status","PASS","version","5.4.1", ...
    "default_autotune_level",2,"command_semantics","rc_normalized");
end
