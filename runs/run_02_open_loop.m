clearvars
addpath(fileparts(fileparts(mfilename('fullpath'))));
paths = setup_paths();
cfg.road = 1;             % Match the TruckSim run
cfg.stopTime = 30;
cfg.simulate = true;      % false to replot saved signals
cfg.plot = true;
cfg.save = true;

openLoopStage
