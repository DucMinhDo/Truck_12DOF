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
Motion.m = 5760 + 6640;
Motion.L = 1.305130208 + 2.194869792;
Motion.Rf = 0.51;

% Longitudinal SMC - DLC7
Motion.Long.kv = 1.80;
Motion.Long.Kv = 0.30;
Motion.Long.phi = 0.50;
Motion.Long.axPosMax = 1.65;
Motion.Long.axNegMax = 1.80;
Motion.Long.FdriveMax = 20000/0.51;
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