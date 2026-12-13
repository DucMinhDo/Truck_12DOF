%% CONTROL PARAMETERS
% Run sim_para.m before this script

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

%% Actuator limits
Alloc.Tdrive_max = 20000;
Alloc.Tb_max     = 20000;

Alloc.Fdrive_cap = Alloc.Tdrive_max/Wheel.Rf;

%% Road friction limits
Alloc.mu_min = 0.10;
Alloc.mu_max = 1.20;
Alloc.Fz_min = 1.0;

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

%% Drive actuator
Drive.smoothMode = 2;

Drive.tau_nominal  = 0.9;
Drive.rate_nominal = 9000;

Drive.fastReleaseTest  = 1;
Drive.earlyReleaseTest = 1;

Drive.tau_release  = 0.18;
Drive.rate_release = 24000;

Drive.overspeedReleaseTest = 0;
Drive.ev_release = 0.45;

% Adaptive two-stage low-pass filter
Drive.tau_target_fast  = 0.06;
Drive.tau_target_quiet = 0.10;

Drive.tau_drive_fast   = 0.22;
Drive.tau_drive_quiet  = 0.30;

Drive.rate_fast  = 12000;
Drive.rate_quiet = 12000;

%% Brake actuator
Brake.tau = 0.85;

Brake.rate_up   = 4000;
Brake.rate_down = 5000;

Brake.tau_fast_release  = 0.435;
Brake.rate_fast_release = 18000;

%% Drive-brake interlock
Interlock.Tdrive_threshold = 300;

%% Diagnostic filters
Diag.tau_rho = 0.8;
Diag.tau     = 0.7;

Diag.displaySmooth = 1;
Diag.tau_display   = 3.0;

%% Initial conditions
Ctrl.u0 = zeros(9,1);

Ctrl.driveTargetLP0 = 0;
Ctrl.rhoFiltered0   = 0;
Ctrl.diag0          = zeros(5,1);
Ctrl.diagDisplay0   = 0;


%% MODULE 03 - MOTION CONTROL

% Vehicle
Motion.m = Tractor.M + Trailer.M;
Motion.L = Tractor.Lf + Tractor.Lr;
Motion.Rf = Wheel.Rf;

% Longitudinal SMC - DLC7
Motion.Long.kv = 1.80;
Motion.Long.Kv = 0.30;
Motion.Long.phi = 0.50;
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
Motion.Art.Kp = 4.0;
Motion.Art.Kd = 4.2;
Motion.Art.eta = 0.08;
Motion.Art.phi = 0.08;
Motion.Art.corrMax = 0.35;
Motion.Art.weight = 0.50;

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

% Continuous longitudinal force filter
Motion.Force.tauQuiet = 0.25;
Motion.Force.tauFast = 0.08;
Motion.Force.rateQuiet = 24000;
Motion.Force.rateFast = 60000;

%% MODULE 02
ESO.Ts = 0.01;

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

%% Scenario 12 optimizer settings
PlannerDefaults.casadiPath = 'F:\Apps\Casadi'; % Set if CasADi is not already on the MATLAB path.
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
