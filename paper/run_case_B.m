clear; clc; close all;

addpath(fileparts(fileparts(mfilename('fullpath'))));
paths=setup_paths();

%% 1. Closed-loop tracking
paperTests = "nominal";
paperTracking;

%% 2. Export figures
set(groot,'defaultFigureVisible','on');
exportNominalFigures;

%% 3. Performance metrics
B = load(fullfile(paths.paper,'nominal_B.mat'));
C = load(fullfile(paths.paper,'nominal_C.mat'));
D = load(fullfile(paths.paper,'nominal_D.mat'));

Results = [B.metrics; C.metrics; D.metrics];
disp(Results);

%% 4. Open output folder
if usejava('desktop')
    winopen(fullfile(paths.paper,'figures_5_3'));
end