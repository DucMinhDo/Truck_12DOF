clear; clc; close all;

cd('D:\Programs\Git\Truck_12DOF');

%% 1. Closed-loop tracking
paperTests = "nominal";
paperTracking;

%% 2. Export figures
set(groot,'defaultFigureVisible','on');
exportNominalFigures;

%% 3. Performance metrics
B = load('paper_results/nominal_B.mat');
C = load('paper_results/nominal_C.mat');
D = load('paper_results/nominal_D.mat');

Results = [B.metrics; C.metrics; D.metrics];
disp(Results);

%% 4. Open output folder
if usejava('desktop')
    winopen(fullfile(pwd,'paper_results','figures_5_3'));
end