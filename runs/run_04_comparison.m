clearvars
addpath(fileparts(fileparts(mfilename('fullpath'))));
paths = setup_paths();
cfg.scenario = 12;      % 11 DLC, 12 dynamic, 13 kinematic
cfg.road = 1;           % 1 dry, 2 wet, 3 snow, 4 ice
cfg.speed = 1;          % DLC index 1..4
cfg.reverse = false;
cfg.cases = ["B","C","D"];
cfg.test = "nominal";   % or "wet", "payload", "noise"
cfg.export = false;
cfg.format = "pdf";

[figs,metrics] = compareResults(paths,cfg);
disp(metrics)
