% Dynamic bend planner for stage 01.
planCase = char(options.caseId);
root = paths.references;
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
P.rollScale = 12000; % Preserve the offline OCP scaling (M_a = 0).
P.solver = PlannerDefaults.solver;
P.exportHyTolerance = PlannerDefaults.exportHyTolerance;

P.N = options.N;
if P.enforceHy, P.hyMax = options.hyMax; end
fileName = string(caseCfg.planFile);
if options.reverse
    road = reverseRoad(P.road);
    fileName = "reverse_"+fileName;
else
    road = buildCircularRoad(P.road);
end
result = solveTruck12DynamicOCP(P,road);
if result.feasible
    [ref12,ref18] = exportHyReference(result,P,Sim);
    ref = ref18;
    if options.save
        save(fullfile(root,fileName),'result','P','road','ref12','ref18','options');
    end
else
    if options.save
        debugDir = fullfile(paths.results,'planning');
        if ~isfolder(debugDir), mkdir(debugDir); end
        save(fullfile(debugDir,'Hy12DOF_Casadi_debug.mat'),'result','P','road');
    end
    warning('Plan rejected. Any existing plan is unchanged.');
end
if options.plot, plotTruck12DynamicResults(result,P,road); end
