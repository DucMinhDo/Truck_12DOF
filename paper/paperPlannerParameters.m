function [P,Sim] = paperPlannerParameters()
% Shared 12-DOF setup for the paper and hitch comparison.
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
P.rollScale = 12000; % Preserve the offline OCP scaling (M_a = 0).
P.solver = PlannerDefaults.solver;
P.exportHyTolerance = PlannerDefaults.exportHyTolerance;
end
