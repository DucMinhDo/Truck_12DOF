clearvars
addpath(fileparts(fileparts(mfilename('fullpath'))));
paths = setup_paths();
% Select groups and operations independently.
paper.groups = "S3";        % ["S1","S2","S3","S4","S5"]
paper.replan = false;
paper.resimulate = true;
paper.plot = true;
paper.export = false;       % PDF and CSV for selected figures
paper.tests = strings(1,0); % optional subset, e.g. ["wet","dlc1"]

runPaper
