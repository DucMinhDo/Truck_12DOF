function cfg = truck12PlannerDefaults(T_end, p)

%TRUCK12PLANNERDEFAULTS Scenario 12: full-dynamics circular-turn planner.
% Override fields through Ctrl.Planner12. SI units throughout.
    cfg.parameters = p;
    cfg.casadiPath = ''; % Set if CasADi is not already on the MATLAB path.
    cfg.hyMax = 4000;    % |Hy| in tractor coordinates [N], requested limit.
    cfg.hyOnly = true;
    cfg.rk4MaxStep = inf;
    cfg.N = max(150, ceil(T_end/0.15));
    cfg.vReference = p.Sim.Ini_V;
    cfg.vMin = 1.5;
    cfg.vMax = max(8, 1.5*p.Sim.Ini_V);
    cfg.deltaMax = 30*pi/180;
    cfg.steerRateMax = 15*pi/180;
    cfg.gammaMax = 45*pi/180;
    cfg.driveMax = 20000; % Total front-axle drive torque [Nm], as plant wired.
    cfg.brakeMax = 20000; % Each of six modeled wheel groups [Nm].
    cfg.initialDelta = 0;
    cfg.road.radius = 25;
    cfg.road.transitionLength = 0;
    cfg.road.turnAngle = pi/2;
    cfg.road.turnDirection = 1;
    cfg.road.entryLength = max(18, 3*p.Sim.Ini_V);
    % Empty: extend the exit straight to cover the whole requested horizon
    % at nominal progress. No frozen endpoint or unplanned extrapolation.
    cfg.road.exitLength = [];
    cfg.road.minimumExitLength = 18;
    cfg.road.laneWidth = 7.2;
    cfg.road.startMargin = 5;
    cfg.road.endMargin = 5;
    cfg.road.safetyMargin = 0.15;
    % Body-envelope dimensions are planning assumptions, not tire tracks.
    cfg.body.tractorWidth = 2.45;
    cfg.body.trailerWidth = 2.50;
    cfg.body.frontOverhang = 0.9;
    cfg.body.tractorRearOverhang = 0.7;
    cfg.body.trailerFrontOverhang = 0.25;
    cfg.body.trailerRearOverhang = 1.0;
    cfg.weights.rearLateral = 18;
    cfg.weights.rearLongitudinal = 0.25;
    cfg.weights.frontLateral = 6;
    cfg.weights.trailerLateral = 28;
    cfg.weights.tractorHeading = 8;
    cfg.weights.trailerHeading = 14;
    cfg.weights.speed = 0.8;
    cfg.weights.steering = 0.8;
    cfg.weights.articulation = 1;
    cfg.weights.steeringRate = 18;
    cfg.weights.torque = 0.25; % On torques normalized by actuator limits.
    cfg.weights.torqueRate = 0.05;
    % No terminal penalty: terminal pose/speed/steering are hard constraints.
    cfg.solver.maxIter = 2500;
    cfg.solver.tolerance = 1e-6;
    cfg.solver.acceptableTolerance = 1e-4;
    cfg.solver.printLevel = 5;
    cfg.exportHyTolerance = 1; % Numerical tolerance [N] at exported samples.
end
