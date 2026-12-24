% Select task 53 or 54 in main.m. Run in the base workspace.
paths=setup_paths();
cd(paths.root)
cfg=struct('truckSim',true,'scenario',11,'road',1,'speed',3, ...
    'reverse',false,'test',"nominal",'save',false,'plot',false, ...
    'cases',["B","D"]);
cfg.folder=fullfile(paths.results,"trucksim"+task);
if ~isfolder(cfg.folder), mkdir(cfg.folder); end
if task==53
    simulateCases
else
    cfg.scenario=12;
    cfg.cases="B";
    cfg.start=9;
    cfg.duration=4;
    cfg.amplitude=1200; % Total resisting torque at the driven axle [N m]
    simulateCases
end
plotTruckSimPaper(task,cfg.folder);
