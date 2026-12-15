%% Initialize Truck12DOF parameters and the existing Simulink interface
% Snapshot: TruckSim 2016.1, 7DOF, openloop_echo.par, 6000 kg sprung trailer.
% TL = complete unit, SL = sprung body. SI units except hitch angles in degrees.
Tractor = struct();
Trailer = struct();
Wheel = struct();
Aero = struct();
Resistance = struct();
Sim = struct();

%% Environment and numerical regularization
g = 9.80665;                                          % W_TL / M_TL [m/s^2]
eps_v = 1e-4;                                      % Speed denominator regularizer [m/s]
if ~exist('road_condition','var')
    road_condition = 1; % TruckSim MU_ROAD_CONSTANT(1) = 0.85
end
if road_condition < 1.5
    mu_road = 0.85;      % dry
elseif road_condition < 2.5
    mu_road = 0.60;      % wet
elseif road_condition < 3.5
    mu_road = 0.35;      % snow
else
    mu_road = 0.20;      % ice
end
%% Tractor: mass and inertia
Tractor.M = 5760;                                  % Total tractor mass [kg]
Tractor.m_s = 4455;                                % Sprung-body mass [kg]
Tractor.I_zt = 40124.3739;                         % IZZ_TL(1), including both axles [kg*m^2]
Tractor.I_xzt = 1626;                              % Roll-yaw product of inertia [kg*m^2]
% Roll uses sprung-body IXZ_SL. Yaw inertia uses the complete vehicle unit.

%% Tractor: geometry
Tractor.Lf = 1.305130208;                          % CG to front axle, positive distance [m]
Tractor.Lr = 2.194869792;                          % CG to rear axle, positive distance [m]
Tractor.Lw = 1.444869792;                          % CG to fifth wheel, positive distance [m]
Tractor.L_wt = Tractor.Lw;
Tractor.Tf = 2.030;                                % Left-right front wheel spacing [m]
Tractor.Tr = 1.863;                                % Left-right rear wheel spacing [m]
Tractor.h = 0.618064315;                           % Estimated vertical roll lever arm [m]
Tractor.h_t = Tractor.h;
Tractor.Ixx = 2287 + Tractor.m_s*Tractor.h_t^2;    % IXX_SL(1) shifted to roll axis [kg*m^2]
% This lever arm is not the absolute CG height above the road.

%% Tractor: suspension roll stiffness and damping
Tractor.Kf = 250e3*0.89^2/2 + 8500*180/pi;         % Spring pair + MX_AUX [N*m/rad]
Tractor.Kr = 700e3*1^2/2 + 1500*180/pi;            % Spring pair + MX_AUX [N*m/rad]
Tractor.Cf = 15e3*1.1^2/2;                         % FD pair [N*m*s/rad]
Tractor.Cr = 30e3*1^2/2;                           % FD pair [N*m*s/rad]
Tractor.Kroll = Tractor.Kf + ...
    Tractor.Kr;                                    % Total tractor roll stiffness [N*m/rad]
Tractor.Croll = Tractor.Cf + ...
    Tractor.Cr;                                    % Total tractor roll damping [N*m*s/rad]

%% Semitrailer: mass, inertia and geometry
Trailer.M = 6640;                                  % Total semitrailer mass [kg]
Trailer.m_s = 6000;                                % Sprung-body mass [kg]
Trailer.I_zs = 186458.7253;                        % IZZ_TL(2), including trailer axle [kg*m^2]
Trailer.I_xzs = 0;                                 % Roll-yaw product of inertia [kg*m^2]
Trailer.Lc = 5.536144578;                          % Fifth wheel to total CG [m]
Trailer.L_cs = Trailer.Lc;
Trailer.Lr = 8.500000000;                          % Fifth wheel to axle group [m]
Trailer.La = Trailer.Lr - ...
    Trailer.Lc;                                    % CG to axle group [m]
Trailer.Ts = 1.863;                                % Left-right wheel spacing [m]
Trailer.h_s = 0.275000000;                         % Estimated vertical roll lever arm [m]
Trailer.I_xxs = 9959.7 + Trailer.m_s*Trailer.h_s^2;% IXX_SL(2) shifted to roll axis [kg*m^2]
Trailer.Ks = 700e3*1^2/2 + 3000*180/pi;            % Spring pair + MX_AUX [N*m/rad]
Trailer.Kroll = Trailer.Ks;
Trailer.Cs = 30e3*1^2/2;                           % FD pair [N*m*s/rad]
Trailer.Croll = Trailer.Cs;

%% Wheel groups: equivalent radius, inertia and number of physical tires
Wheel.Rf = 0.510;                                  % Tractor front effective radius [m]
Wheel.Rr = 0.510;                                  % Tractor rear effective radius [m]
Wheel.Rs = 0.510;                                  % Trailer effective radius [m]
Wheel.n_f = 1;                                     % Physical tires per modeled front side [-]
Wheel.n_r = 2;                                     % Physical tires per modeled rear side [-]
Wheel.n_s = 2;                                     % Physical tires per modeled trailer side [-]
% One spin DOF per side. IW is the wheel inertia, IT is per physical tire.
Wheel.Jf = 10 + 14*Wheel.n_f;  % [kg*m^2]
Wheel.Jr = 20 + 14*Wheel.n_r;
Wheel.Js = 20 + 14*Wheel.n_s;

%% Aerodynamic and speed-proportional losses
Aero.C_D = 0.56;                                   % Aerodynamic drag coefficient [-]
Aero.A_a = 10.0;                                   % Projected frontal area [m^2]
Aero.rho_a = 1.206;                                % Air density [kg/m^3]
Aero.c_vloss = 0;                                  % No separate linear drag term in this dataset [N*s/m]

%% Rolling resistance
% Frr = -(coefficient + speedCoefficient*abs(vx))*Fz*sign(vx).
Resistance.c_rr_f = 0.0041;                        % Front rolling-resistance coefficient [-]
Resistance.c_rr_r = 0.0041;                        % Rear rolling-resistance coefficient [-]
Resistance.c_rr_s = 0.0041;                        % Trailer rolling-resistance coefficient [-]
Resistance.c_rr_v = 2.56e-5 * 3.6;                 % RR_V [h/km] to [s/m] for Vx in m/s

%% Fifth-wheel roll moment lookup table
Hitch_roll_angle_deg = [-2, -1.5, -0.5, 0.5, 1.5, 2];% Relative roll angle [deg]
Hitch_roll_moment_Nm = [-100000, -50000, -50000, ...
    50000, 50000, 100000];                         % Signed roll moment [N*m]
% Preserve table signs and the existing interpolation/extrapolation settings.
% Matches MX_HITCH_TABLE LINEAR in the current TruckSim run.

%% Initial conditions
Sim.Ini_V = 40/3.6;                                % Tractor body-frame vx [m/s]
Sim.Ini_vy = 0;                                    % Tractor body-frame vy [m/s]
Sim.Ini_rt = 0;                                    % Tractor yaw rate [rad/s]
Sim.Ini_rs = 0;                                    % Semitrailer yaw rate [rad/s]
Sim.Ini_gamma = 0;                                 % Tractor yaw minus trailer yaw [rad]
Sim.Ini_Yaw = 0;                                   % Tractor global heading [rad]
Sim.Ini_X = 0;                                     % Global longitudinal coordinate [m]
Sim.Ini_Y = 0;                                     % Global lateral coordinate [m]
Sim.Ini_phi_t = 0;                                 % Tractor sprung-body roll angle [rad]
Sim.Ini_phi_s = 0;                                 % Trailer sprung-body roll angle [rad]
Sim.Ini_pt = 0;                                    % Tractor roll rate [rad/s]
Sim.Ini_ps = 0;                                    % Trailer roll rate [rad/s]

% Derivative memories initialize the delayed coupling signals, not extra DOFs.
Sim.Ini_dvx = 0;                                   % Initial derivative of vx [m/s^2]
Sim.Ini_dvy = 0;                                   % Initial derivative of vy [m/s^2]
Sim.Ini_drt = 0;                                   % Initial tractor yaw acceleration [rad/s^2]
Sim.Ini_drs = 0;                                   % Initial trailer yaw acceleration [rad/s^2]
Sim.Ini_dpt = 0;                                   % Initial tractor roll acceleration [rad/s^2]
Sim.Ini_dps = 0;                                   % Initial trailer roll acceleration [rad/s^2]

% Pure rolling at initialization; both sides of each axle share this speed.
Sim.Ini_Wf = Sim.Ini_V/Wheel.Rf;                   % [rad/s]
Sim.Ini_Wr = Sim.Ini_V/Wheel.Rr;                   % [rad/s]
Sim.Ini_Ws = Sim.Ini_V/Wheel.Rs;                   % [rad/s]

%% Delayed hitch-force coupling
Sim.load_relaxation = 0.5;                         % New/previous force blend weight [0..1]

%% Delayed coupling initial-condition vector
% 16-element delayed coupling vector used by the fifth-wheel subsystem.
% Order: vx, vy, tractor/trailer yaw rates, articulation, tractor yaw,
% dvx, dvy, tractor/trailer yaw accelerations, tractor roll angle/rate/accel,
% trailer roll angle/rate/accel. Keep this order synchronized with consumers.
Sim.q0 = [Sim.Ini_V; Sim.Ini_vy; Sim.Ini_rt; Sim.Ini_rs; ...
    Sim.Ini_gamma; Sim.Ini_Yaw; ...
    Sim.Ini_dvx; Sim.Ini_dvy; ...
    Sim.Ini_drt; Sim.Ini_drs; ...
    Sim.Ini_phi_t; Sim.Ini_pt; Sim.Ini_dpt; ...
    Sim.Ini_phi_s; Sim.Ini_ps; Sim.Ini_dps];

% State order: vx, vy, rt, rs, gamma, yaw, Y, X, FL, FR, RL, RR, SL, SR, phi_t, pt, phi_s, ps.
Sim.x0 = [Sim.Ini_V; Sim.Ini_vy; Sim.Ini_rt; Sim.Ini_rs; ...
    Sim.Ini_gamma; Sim.Ini_Yaw; Sim.Ini_Y; Sim.Ini_X; ...
    Sim.Ini_Wf; Sim.Ini_Wf; Sim.Ini_Wr; Sim.Ini_Wr; ...
    Sim.Ini_Ws; Sim.Ini_Ws; ...
    Sim.Ini_phi_t; Sim.Ini_pt; Sim.Ini_phi_s; Sim.Ini_ps];

%% Body envelope for path planning [m]
% Overhangs are planner estimates, not values from the solver echo.
Body.tractorWidth = 2.438;   % [m] Chiều rộng đầu kéo
Body.trailerWidth = 2.438;   % [m] Chiều rộng sơ-mi rơ-moóc
Body.frontOverhang = 0.9;
Body.tractorRearOverhang = 0.7;
Body.trailerFrontOverhang = 0.7636; % [m] Kingpin đến mép trước khung
Body.trailerRearOverhang  = 4.1138; % [m] Tâm trục bánh đến mép sau khung

%% Per-tire force tables and optimizer tire-model limits
tire.Fz = [0 7357.5 14715 29430 44145 58860];
tire.Qdelta = [0 2276.6 4390.6 8130.8 11220.5 13822.4];
tire.Qalpha = [0 1253.8 2418 4477.9 6179.4 7612.3];
tire.referenceSlip = 0.025;
tire.referenceAngle = pi/180;
tire.slipMin = -0.95;
tire.slipMax = 5;
tire.denominatorMin = 0.05;
tire.forceSquaredFloor = 1e-16;
Sim.minAxleLoadFraction = 0.02;
Resistance.stopSpeed = 1e-4;

%% Equivalent front steering (12DOF only, 7DOF dry road calibration)
% Independent of TruckSim outputs. Speed in m/s and road-wheel angle in rad.
% Fitted to the 40-80 km/h acceleration and positive 1.3 deg pulse only.
% Offset represents net straight-line pull, not a change in heading.
% Set gain to 1 and bias to zeros for the original ideal steering.
Steering.gain = 0.8595;
Steering.speed = [0 11 16 19.5 22.2];
Steering.bias = deg2rad([0 0.0564 0.0463 0.03985 0.04465]);
