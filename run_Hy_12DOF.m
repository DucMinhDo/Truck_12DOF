%% Dynamic bend planner. Run A and B separately. C and D use B's plan.
planCase = 'B';
root = fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'casadi_circular_curve_planner'));
caseCfg = controllerCase(planCase);
clear ref12 ref18 ref
if ~exist('road_condition','var'), road_condition = 1; end
validateattributes(road_condition,{'numeric'},{'scalar','integer','>=',1,'<=',4});
sim_para;
Sim.Ini_V = 4;
Sim.Ini_Wf = Sim.Ini_V/Wheel.Rf;
Sim.Ini_Wr = Sim.Ini_V/Wheel.Rr;
Sim.Ini_Ws = Sim.Ini_V/Wheel.Rs;
Sim.q0(1) = Sim.Ini_V;
control_para;
scenario_id = 12;
muPlanner = mu_road;
Motion.Steer.deltaMax = PlannerDefaults.dynamic.deltaMax;
Motion.Roll.mode = caseCfg.rollMode;
Motion.useDisturbance = double(caseCfg.useDisturbance);

%% Model, limits and numerical settings
P = PlannerDefaults.dynamic;
P.Tractor = Tractor;
P.Trailer = Trailer;
P.Wheel = Wheel;
P.Resistance = Resistance;
P.Aero = Aero;
P.tire = tire;
P.g = g;
P.eps_v = eps_v;
P.mu = muPlanner;
P.hitchAngle = Hitch_roll_angle_deg;
P.hitchMoment = Hitch_roll_moment_Nm;
P.enforceHy = caseCfg.enforceHy;
P.hyMax = PlannerDefaults.hyMax;
P.vRef = Sim.Ini_V;
P.vMin = PlannerDefaults.vMin;
P.rateMax = PlannerDefaults.steerRateMax;
P.driveMax = PlannerDefaults.driveMax;
P.brakeMax = PlannerDefaults.brakeMax;
P.rollScale = Motion.Roll.Mmax;
P.solver = PlannerDefaults.solver;
P.exportHyTolerance = PlannerDefaults.exportHyTolerance;

if exist('casadi.Opti','class') ~= 8 && ~isempty(PlannerDefaults.casadiPath)
    addpath(PlannerDefaults.casadiPath);
end
checkCasadiInstallation();
road = buildCircularRoad(P.road);
result = solveTruck12DynamicOCP(P,road);
if result.feasible
    [ref12,ref18] = exportHyReference(result,P,Sim);
    ref = ref18;
    save(fullfile(root,caseCfg.planFile),'result','P','road','ref12','ref18');
else
    save(fullfile(root,'Hy12DOF_Casadi_debug.mat'),'result','P','road');
    warning('Plan rejected. No new reference exported. Any existing plan is unchanged.');
end
plotTruck12DynamicResults(result,P,road);
