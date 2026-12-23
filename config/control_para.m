%% CONTROL PARAMETERS
% Run sim_para.m before this script

% Keep the plant and predictor friction independent in mismatch runs.
muPlant = mu_road;
muController = muPlant;
Motion.useDisturbance = 1;
Motion.Roll.mode = 2;    % 0 passive, 1 damping, 2 nominal PD, 3 stronger PD
% Disable only to study wheel-speed feedback without axle allocation.
Alloc.enableBaseBrake = true;

%% Sampling time
Ctrl.Ts = 0.0005;

%% Base torque allocation
Alloc.wf = 0.35;
Alloc.wr = 0.40;
Alloc.ws = 0.25;

Alloc.w6 = [Alloc.wf/2;
            Alloc.wf/2;
            Alloc.wr/2;
            Alloc.wr/2;
            Alloc.ws/2;
            Alloc.ws/2];

%% Wheel radius vector
Alloc.R6 = [Wheel.Rf;
            Wheel.Rf;
            Wheel.Rr;
            Wheel.Rr;
            Wheel.Rs;
            Wheel.Rs];

WheelGeometry = struct('Lf',Tractor.Lf,'Tf',Tractor.Tf, ...
    'Tr',Tractor.Tr,'Ts',Trailer.Ts,'radii',Alloc.R6);
Supervisor.rearRadius = Wheel.Rr;

%% Actuator limits
Alloc.Tdrive_max = 20000;
Alloc.Tb_max     = 20000;

Alloc.Fdrive_cap = Alloc.Tdrive_max/Wheel.Rf;

%% Road friction limits
Alloc.mu_min = 0;
Alloc.mu_max = 1.20;
Alloc.Fz_min = 0;

Alloc.brake_util = 0.90;

%% Drive / Coast / Brake hysteresis
Supervisor.Fx_drive_on  =  900;
Supervisor.Fx_drive_off =  200;

Supervisor.Fx_brake_on  = -1500;
Supervisor.Fx_brake_off = -400;

Supervisor.Tprev_threshold = 200;

%% Speed guard
Supervisor.speedGuardTest = 1;

Supervisor.ev_under = -0.35;
Supervisor.ev_over  =  0.60;

%% Wheel-speed SMC
WheelCtrl.brakeSmoothMode = 2;

WheelCtrl.Komega_legacy = 60;
WheelCtrl.phi_legacy    = 4;

WheelCtrl.Komega = 40;
WheelCtrl.phi    = 6;
WheelCtrl.dead   = 1;

%% Sampled torque actuators (Ts in s, rates in N m/s)
Drive.Ts = Ctrl.Ts;
Drive.smoothMode = 1; % 1: one stage (paper), 2: adaptive two-stage comparison
Drive.tau_nominal = 0.30;
Drive.rate_nominal = 12000;
Drive.tau_release = 0.18;
Drive.rate_release = 24000;
Drive.ev_release = 0.45;
Drive.tau_overspeed = 0.12;

% Optional second experiment. Blend from fast to quiet by speed error.
Drive.fastError = -0.60;
Drive.quietError = -0.05;
Drive.tau_target_fast = 0.06;
Drive.tau_target_quiet = 0.10;
Drive.tau_drive_fast = 0.22;
Drive.tau_drive_quiet = Drive.tau_nominal;

Brake.Ts = Ctrl.Ts;
Brake.tau = 0.85;
Brake.rate_up = 4000;
Brake.rate_down = 5000;
Brake.underSpeed = Supervisor.ev_under;
Brake.tau_fast_release = 0.435;
Brake.rate_fast_release = 18000;
Alloc.interlockTorque = 300; % front axle drive torque [N m]

assert(abs(sum(Alloc.w6)-1)<1e-12 && all(Alloc.w6>=0),'Invalid axle split.');
assert(ismember(Drive.smoothMode,[1 2]) && Drive.fastError<Drive.quietError, ...
    'Invalid drive filter configuration.');
assert(Ctrl.Ts>0 && all(Alloc.R6>0),'Invalid period or wheel radius.');

%% Initial conditions
Ctrl.u0 = zeros(9,1);
Ctrl.driveTargetLP0 = 0;

%% Tracking controller

% Vehicle
Motion.m = Tractor.M + Trailer.M;
Motion.L = Tractor.Lf + Tractor.Lr;
Motion.Rf = Wheel.Rf;

% Longitudinal feedback
Motion.speedFeedback = struct('c',1,'k',1.80,'h',0.30,'b',0.50);
% Legacy scalar fields for Truck12DOF_Sim_DLC.slx.
Motion.Long.kv = Motion.speedFeedback.k;
Motion.Long.Kv = Motion.speedFeedback.h;
Motion.Long.phi = Motion.speedFeedback.b;
Motion.Long.axPosMax = 1.65;
Motion.Long.axNegMax = 1.80;
Motion.Long.FdriveMax = Alloc.Fdrive_cap;
Motion.Long.Fx_req_neg_max = 15000.0;
Motion.Long.modelDeltaMax = 4800;
% Path SMC
Motion.Path.lambdaY = 0.90;
Motion.Path.lambdaYdot = 0.82;
Motion.Path.lambdaPsi = 1.00;

Motion.Path.Kr = 2.50;
Motion.Path.Kpsi = 1.20;
Motion.Path.KY = 1.40;
Motion.Path.KYdot = 0.35;
Motion.Path.Ksw = 0.35;
Motion.Path.phi = 0.30;

% Articulation SMC
Motion.Art.wn = 2.0;
Motion.Art.zeta = 1.05;
Motion.Art.Kp = Motion.Art.wn^2;
Motion.Art.Kd = 2*Motion.Art.zeta*Motion.Art.wn;
Motion.Art.eta = 0.08;
Motion.Art.phi = 0.08;
Motion.Art.corrMax = 0.35;
Motion.Art.weight = 0.50;

% Shared feedback parameters. Keep scalar names for the original DLC model.
Motion.pathFeedback = struct( ...
    'c',[1; Motion.Path.lambdaPsi; Motion.Path.lambdaY; Motion.Path.lambdaYdot], ...
    'k',[Motion.Path.Kr; Motion.Path.Kpsi; Motion.Path.KY; Motion.Path.KYdot], ...
    'h',Motion.Path.Ksw,'b',Motion.Path.phi);
Motion.artFeedback = struct('c',[1; Motion.Art.wn], ...
    'k',[Motion.Art.Kd; Motion.Art.Kp],'h',Motion.Art.eta,'b',Motion.Art.phi);

Motion.Long.resistance = 0.18;
Motion.Long.frictionFactor = 0.45;
Motion.Long.modelWeight = 0.25;
Motion.Long.deadBand = 350;

% Direct steering and articulation compensation
Motion.Steer.k = [0.16; 0.31; 0.017; 0.045];
Motion.Steer.h = deg2rad(0.70);
Motion.Steer.b = 0.45;
Motion.Steer.headingBand = 0.35;
Motion.Steer.minPriority = 0.30;
Motion.Steer.hitchK = [0.12; 0.30]; % [rate; angle]
Motion.Steer.hitchLimits = [0.50; 0.30];
Motion.Steer.hitchMax = deg2rad(2);
Motion.Steer.disturbanceWeight = 0.10;
Motion.Steer.probeTolerance = 1e-8;
Motion.Steer.minSensitivity = 1;
Motion.Steer.correctionGate = deg2rad(1);

% Model-assisted steering
Motion.Steer.probe = 0.20*pi/180;
Motion.Steer.Breg = 3.0;
Motion.Steer.etaModel = 0.20;
Motion.Steer.corrMax = 0.15*pi/180;
Motion.Steer.deltaMax = 5.0*pi/180.0;
% Continuous steering actuator (new)
Motion.Steer.tau = 0.01;

% Active roll
Motion.Roll.Kp = 80000;
Motion.Roll.Kd = 65000;
Motion.Roll.Mmax = 12000;
Motion.Roll.rateMax = 60000;
Motion.Roll.tau = 0.045;
Motion.Roll.strongKp = 110000;
Motion.Roll.strongKd = 80000;
Motion.Roll.maxRate = 0.7;
Motion.Roll.diagnosticLead = 0.10;
Motion.Roll.lead = 0.075;
Motion.Roll.angleDead = 0.0015;
Motion.Roll.rateDead = 0.004;
Motion.Roll.rateWeight = 0.055;
Motion.Roll.activationStart = 0.0025;
Motion.Roll.activationWidth = 0.009;

% Continuous longitudinal force filter
Motion.Force.tauQuiet = 0.25;
Motion.Force.tauFast = 0.08;
Motion.Force.rateQuiet = 24000;
Motion.Force.rateFast = 60000;

%% Continuous observer

ESO.wo = [5.0;
          0.07;
          0.07;
          0.07;
          0.06];

ESO.dLim = [12.0;
             5.0;
             2.0;
            12.0;
            12.0];

ESO.z0 = zeros(10,1);

ESO.z0(1:2:9) = [
    Sim.Ini_V
    Sim.Ini_rt
    Sim.Ini_rs
    Sim.Ini_pt
    Sim.Ini_ps
];

%% Shared planner settings
% Prefer the current MATLAB path, then a configured or sibling installation.
PlannerDefaults.casadiPath = getenv('CASADI_MATLAB_PATH');
if isempty(PlannerDefaults.casadiPath) && isfolder(fullfile(fileparts(matlabroot),'Casadi'))
    PlannerDefaults.casadiPath = fullfile(fileparts(matlabroot),'Casadi');
end
PlannerDefaults.hyMax = 3000;% |Hy| in tractor coordinates [N], requested limit.
PlannerDefaults.hyOnly = true;
PlannerDefaults.rk4MaxStep = 0.01;
PlannerDefaults.minIntervals = 150;
PlannerDefaults.targetInterval = 0.15;
PlannerDefaults.vReference = Sim.Ini_V;
PlannerDefaults.vMin = 1.5;
PlannerDefaults.vMax = max(8, 1.5*Sim.Ini_V);
PlannerDefaults.deltaMax = Motion.Steer.deltaMax;
PlannerDefaults.steerRateMax = 15*pi/180;
Motion.Steer.rateMax = PlannerDefaults.steerRateMax;
PlannerDefaults.gammaMax = 45*pi/180;
PlannerDefaults.driveMax = Alloc.Tdrive_max; % Total front-axle drive torque [Nm], as plant wired.
PlannerDefaults.brakeMax = Alloc.Tb_max; % Each of six modeled wheel groups [Nm].
PlannerDefaults.initialDelta = 0;
PlannerDefaults.road.radius = 30;
PlannerDefaults.road.transitionLength = 25;
PlannerDefaults.road.turnAngle = pi/2;
PlannerDefaults.road.turnDirection = 1;
PlannerDefaults.road.entryLength = max(18, 3*Sim.Ini_V);
% Empty: extend the exit straight to cover the whole requested horizon
% at nominal progress. No frozen endpoint or unplanned extrapolation.
PlannerDefaults.road.exitLength = 30;
PlannerDefaults.road.minimumExitLength = 18;
PlannerDefaults.road.laneWidth = 4*Body.tractorWidth;
PlannerDefaults.road.startMargin = 5;
PlannerDefaults.road.endMargin = 5;
PlannerDefaults.road.safetyMargin = 0.15;
% Body-envelope dimensions are planning assumptions, not tire tracks.
PlannerDefaults.body = Body;
PlannerDefaults.weights.rearLateral = 18;
PlannerDefaults.weights.rearLongitudinal = 0.25;
PlannerDefaults.weights.frontLateral = 6;
PlannerDefaults.weights.trailerLateral = 28;
PlannerDefaults.weights.tractorHeading = 8;
PlannerDefaults.weights.trailerHeading = 14;
PlannerDefaults.weights.speed = 0.8;
PlannerDefaults.weights.steering = 0.8;
PlannerDefaults.weights.articulation = 1;
PlannerDefaults.weights.steeringRate = 18;
PlannerDefaults.weights.torque = 0.25; % On torques normalized by actuator limits.
PlannerDefaults.weights.torqueRate = 0.05;
% No terminal penalty: terminal pose/speed/steering are hard constraints.
PlannerDefaults.solver.maxIter = 2500;
PlannerDefaults.solver.tolerance = 1e-6;
PlannerDefaults.solver.acceptableTolerance = 1e-4;
PlannerDefaults.solver.printLevel = 5;
PlannerDefaults.exportHyTolerance = 1; % Numerical tolerance [N] at exported samples.
PlannerDefaults.stateScale = [10;2;0.5;0.5;0.5;1;50;50;repmat(30,6,1);0.1;0.5;0.1;0.5;0.5];
PlannerDefaults.solver.hessianDamping = 0.02;
PlannerDefaults.solver.debugTolerance = 1e-4;
PlannerDefaults.exportBatchSize = 256;

PlannerDefaults.curvatureSpeedSquaredFloor = 1e-12;
% Optional per-run overrides passed to planTruck12Circular.
Ctrl.Planner12 = struct();

% Scenario 12. These scales belong to the 19-state dynamic transcription.
PlannerDefaults.dynamic.N = 300;
PlannerDefaults.dynamic.vMax = 6;
PlannerDefaults.dynamic.deltaMax = deg2rad(12);
PlannerDefaults.dynamic.gammaMax = deg2rad(20);
PlannerDefaults.dynamic.enforceGammaTarget = false;
PlannerDefaults.dynamic.gammaMinTarget = deg2rad(15);
PlannerDefaults.dynamic.stateScale = [5;2;.5;.5;.5;2;50;50;repmat(10,6,1);.1;.5;.1;.5;.3];
PlannerDefaults.dynamic.stationScale = 10;
PlannerDefaults.dynamic.controlWeight = 0.1;
PlannerDefaults.dynamic.longitudinalTolerance = 0.5;
PlannerDefaults.dynamic.road = struct( ...
    'radius',(Trailer.Lr-(Tractor.Lr-Tractor.Lw)*cosd(18))/sind(18), ...
    'turnAngle',2*pi/3,'turnDirection',1,'entryLength',20, ...
    'exitLength',30,'laneWidth',6,'plotResolution',500);
