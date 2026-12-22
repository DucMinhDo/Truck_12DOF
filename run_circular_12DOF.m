%% Run from base workspace. Supply the ORIGINAL truck 12DOF sim_para.m.
root = fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'casadi_circular_curve_planner'));
assert(exist('sim_para','file')==2,'Missing original truck 12DOF sim_para.m.');
if ~exist('road_condition','var'), road_condition = 1; end
sim_para;
assert(exist('Tractor','var')==1 && exist('Trailer','var')==1 && exist('Body','var')==1, ...
    'Wrong sim_para.m: use the original truck 12DOF parameters, not MVC27.');
% Tight-corner initial speed: update wheel states BEFORE ESO initialization.
Sim.Ini_V = 4.0;
Sim.Ini_Wf = Sim.Ini_V/Wheel.Rf;
Sim.Ini_Wr = Sim.Ini_V/Wheel.Rr;
Sim.Ini_Ws = Sim.Ini_V/Wheel.Rs;
control_para;

% Scenario-specific overrides; keep the shared control_para.m unchanged.
gammaTarget = deg2rad(18);
Lt = Tractor.Lf + Tractor.Lr;
Ls = Trailer.Lr;
dh = Tractor.Lr - Tractor.Lw;
Rtarget = (Ls - dh*cos(gammaTarget))/sin(gammaTarget);
assert(isfinite(Rtarget) && Rtarget > 0, 'Invalid target radius from vehicle geometry.');
Motion.Steer.deltaMax = deg2rad(12);
PlannerDefaults.deltaMax = Motion.Steer.deltaMax;
PlannerDefaults.steerRateMax = deg2rad(15);
PlannerDefaults.gammaMax = deg2rad(45);
PlannerDefaults.road.radius = Rtarget;
PlannerDefaults.road.turnAngle = pi/2; % Use 2*pi/3 for a longer arc if needed.
PlannerDefaults.road.turnDirection = 1;
PlannerDefaults.road.entryLength = 20;
PlannerDefaults.road.exitLength = 30;
PlannerDefaults.road.laneWidth = 6;
PlannerDefaults.vReference = Sim.Ini_V;
PlannerDefaults.vMin = 3.5;
PlannerDefaults.vMax = 4.5;
fprintf('Target radius %.3f m, nominal steering %.3f deg\n', ...
    Rtarget, rad2deg(atan(Lt/Rtarget)));
assert(exist('mu_road','var')==1,'Set mu_road in your truck parameter script.');
scenario_id = 13;
cfg = defaultPlannerParameters(Tractor,Trailer,Body,Motion,Sim,PlannerDefaults);
if ~isempty(cfg.casadiPath), addpath(cfg.casadiPath); end
checkCasadiInstallation();
road = buildCircularRoad(cfg.road);
[result,diagnostics] = solveCircularCurveOCP(cfg,road);
fprintf('Planned peak articulation: %.3f deg\n', diagnostics.maxArticulationDeg);
if diagnostics.maxArticulationDeg < 15 || diagnostics.maxArticulationDeg > 20
    warning('TightCorner:ArticulationTarget', ...
        'Planned peak is outside 15-20 deg. Adjust target radius or arc length and replan.');
end
[ref12,referenceInfo] = exportTruck12Reference(result,cfg,Sim,mu_road);
ref18 = truckStateReference(ref12.Time,ref12.Data,referenceInfo.Xcg, ...
    referenceInfo.vyKinematic,referenceInfo.delta,Tractor,Trailer,Wheel);
ref = ref18;
save(fullfile(root,'Circular12DOF_results.mat'),'ref12','ref18','result');
plotPlanningResults(result,cfg,road);
% load_system('Truck12DOF_Sim');
% set_param('Truck12DOF_Sim','SimulationCommand','update');
% out = sim('Truck12DOF_Sim');
