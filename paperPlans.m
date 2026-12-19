function paperPlans(rows)
% Columns are bound (kN, zero for unbounded), intervals and reverse-bend flag.
if nargin==0
    rows=[3 300 0;0 300 0;2 300 0;4 300 0;5 300 0;3 150 0;3 600 0;3 300 1;0 300 1];
end
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'casadi_circular_curve_planner'));
if ~isfolder(fullfile(root,'paper_results')), mkdir(fullfile(root,'paper_results')); end
road_condition=1;
sim_para;
Sim.Ini_V = 4;
Sim.Ini_Wf = Sim.Ini_V/Wheel.Rf;
Sim.Ini_Wr = Sim.Ini_V/Wheel.Rr;
Sim.Ini_Ws = Sim.Ini_V/Wheel.Rs;
Sim.q0(1) = Sim.Ini_V;
control_para;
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
P.mu = mu_road;
P.hitchAngle = Hitch_roll_angle_deg;
P.hitchMoment = Hitch_roll_moment_Nm;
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
if exist('casadi.Opti','class')~=8, addpath('D:/Apps/Casadi'); end
checkCasadiInstallation();
for row=rows.'
    % Retain the original ordering for the nominal tracking reference.
    P.batch=~isequal(row,[3;300;0]);
    P.enforceHy=row(1)>0;
    P.hyMax=1000*row(1);
    if ~P.enforceHy, P.hyMax=3000; end
    P.N=row(2);
    tag=sprintf('plan%d_%d_%d',row);
    fprintf('Starting %s\n',tag);
    road=buildCircularRoad(P.road);
    if row(3), road=reverseRoad(P.road); end
    result=solveTruck12DynamicOCP(P,road);
    file=fullfile(root,'paper_results',[tag '.mat']);
    if result.feasible
        [ref12,ref18]=exportHyReference(result,P,Sim);
        save(file,'result','P','road','ref12','ref18');
    else
        save([file '.rejected.mat'],'result','P','road');
    end
end
end
