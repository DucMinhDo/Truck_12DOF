clearvars
addpath(fileparts(fileparts(mfilename('fullpath'))));
paths = setup_paths();
cfg.tests = ["wet","payload","noise"];
cfg.cases = ["B","C"];
cfg.plot = false;
cfg.save = true;

cfg.scenario = 12;
cfg.speed = 1;
cfg.reverse = false;
assert(~isempty(cfg.tests) && all(ismember(cfg.tests,["wet","payload","noise"])));
for experiment = cfg.tests(:).'
    cfg.test = experiment;
    cfg.road = 1 + double(experiment=="wet");
    simulateCases
end
