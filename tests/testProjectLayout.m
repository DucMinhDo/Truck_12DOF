function testProjectLayout()
% Quick project checks without TruckSim, CasADi or a simulation.
paths = setup_paths();
assert(strcmp(which('sim_para'),fullfile(paths.root,'config','sim_para.m')));
assert(strcmp(which('openLoopParameters'),fullfile(paths.open,'openLoopParameters.m')));
assert(isfile(fullfile(paths.root,'models','Truck12DOF_Sim_DLC_Hitch.slx')));
for name = ["run_01_planning","run_02_open_loop","run_03_closed_loop", ...
        "run_04_comparison","run_05_robustness","run_06_paper"]
    assert(isfile(fullfile(paths.root,'runs',name+".m")));
end
cfg = struct('scenario',11,'road',1,'speed',1,'test',"nominal",'reverse',false,'cases',["B","D"]);
validateCases(cfg);
first = resultFolder(paths,cfg);
cfg.speed = 2;
assert(resultFolder(paths,cfg)~=first);
cfg.scenario = 12;
cfg.cases = ["B","C"];
cfg.test = "wet";
validateCases(cfg);
assert(endsWith(resultFolder(paths,cfg),fullfile("robustness","wet")));
cfg.cases = "A";
rejected = false;
try
    validateCases(cfg);
catch
    rejected = true;
end
assert(rejected);
bounded = controllerCase('B');
for id = 'CD'
    other = controllerCase(id);
    assert(strcmp(bounded.planFile,other.planFile));
end
testGeneralTracking
disp('Project layout checks passed.');
end
