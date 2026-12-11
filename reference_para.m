%% Shared configuration for prepare_reference.m and main.m
scenario_id = 12; % 11: Severe DLC; 12: full-12DOF circular-turn OCP
road_condition = 1;

T_end = 30;
speed_case = 2;

sim_para;
control_para;

Ctrl.Planner12.hyMax = 10000; % Lateral fifth-wheel force in tractor frame [N]
Ctrl.Planner12.hyOnly = true; % Set false to restore actuator, state and road bounds.
Ctrl.Planner12.road.radius = 30; % 90-degree bend, nominal lateral acceleration 1.45 m/s^2.
Ctrl.Planner12.road.transitionLength = 25; % Clothoid length at each end of the circular arc [m].
Ctrl.Planner12.rk4MaxStep = 0.01; % Internal wheel integration only; control mesh is unchanged.
% Add CasADi to the MATLAB path before running, or set its installation path:
Ctrl.Planner12.casadiPath = 'D:\Apps\Casadi';
% Ctrl.Planner12.N = 300; % Increase for finer full-dynamics discretization.
% Ctrl.Planner12.vReference = Sim.Ini_V;

% Save the complete inputs so initialization rejects stale reference data.
referenceInputs = struct('scenario_id', scenario_id, 'road_condition', road_condition, ...
    'T_end', T_end, 'speed_case', speed_case, 'mu_road', mu_road, 'Ts', Ctrl.Ts);
if scenario_id == 12
    referenceInputs.parameters = truck12PlannerParameters();
    referenceInputs.planner = Ctrl.Planner12;
    referenceInputs.defaults = truck12PlannerDefaults(T_end, referenceInputs.parameters);
end
referenceFile = fullfile(fileparts(mfilename('fullpath')), ...
    sprintf('reference_scenario_%g.mat', scenario_id));
