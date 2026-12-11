%% Generate and save the reference offline. Run again after changing inputs.
% Edit reference_para.m for scenario, horizon, road and planner options.
close all; clear; clc;
reference_para;

[ref, truck12_plan] = generate_ref12_timeseries( ...
    T_end, scenario_id, speed_case, mu_road, Ctrl);
ref12_ts = ref;
save(referenceFile, 'ref12_ts', 'truck12_plan', 'referenceInputs', '-v7.3');
fprintf('Saved reference: %s\n', referenceFile);

% Plot only after saving, so a graphics error cannot discard the solution.
if ~isempty(truck12_plan)
    plotTruck12States(truck12_plan);
end
