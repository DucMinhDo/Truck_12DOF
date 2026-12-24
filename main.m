% Select a stage. Edit its settings at the top of the matching runs/ script.
close all; clear; clc;
task = 54;
setenv('CASADI_MATLAB_PATH','D:/Apps/Casadi')
setup_paths;
switch task
    case 1
        run_01_planning
    case 2
        run_02_open_loop
    case 3
        run_03_closed_loop
    case 4
        run_04_comparison
    case 5
        run_05_robustness
    case 6
        run_06_paper
    case 7
        run_07_hitch_comparison
    case {53,54}
        run_trucksim_paper
    otherwise
        error('Choose task 1..7, 53 (TruckSim DLC) or 54 (TruckSim tracking).');
end
