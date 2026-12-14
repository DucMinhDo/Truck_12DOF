%% Initialize Truck12DOF parameters and the existing Simulink interface
Tractor = struct();
Trailer = struct();
Wheel = struct();
Aero = struct();
Resistance = struct();
Sim = struct();

%% Environment and numerical regularization
g = 9.81;                                          % Gravitational acceleration [m/s^2]
eps_v = 1e-4;                                      % Speed denominator regularizer [m/s]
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
Tractor.I_zt = 39504.373902;                       % Yaw inertia about total CG [kg*m^2]
Tractor.Ixx = 3988.825584;                         % Estimated roll-axis inertia [kg*m^2]
Tractor.I_xzt = 1626;                              % Roll-yaw product of inertia [kg*m^2]
% Preserve the product-inertia sign used by the existing equations.

%% Tractor: geometry
Tractor.Lf = 1.305130208;                          % CG to front axle, positive distance [m]
Tractor.Lr = 2.194869792;                          % CG to rear axle, positive distance [m]
Tractor.Lw = 1.444869792;                          % CG to fifth wheel, positive distance [m]
Tractor.L_wt = Tractor.Lw;
Tractor.Tf = 2.030;                                % Left-right front wheel spacing [m]
Tractor.Tr = 1.863;                                % Left-right rear wheel spacing [m]
Tractor.h = 0.618064315;                           % Estimated vertical roll lever arm [m]
Tractor.h_t = Tractor.h;
% This lever arm is not the absolute CG height above the road.

%% Tractor: suspension roll stiffness and damping
Tractor.Kf = 586026.625861;                        % Front axle group [N*m/rad]
Tractor.Kr = 435943.669270;                        % Rear axle group [N*m/rad]
Tractor.Cf = 9075;                                 % Front axle group [N*m*s/rad]
Tractor.Cr = 15000;                                % Rear axle group [N*m*s/rad]
Tractor.Kroll = Tractor.Kf + ...
    Tractor.Kr;                                    % Total tractor roll stiffness [N*m/rad]
Tractor.Croll = Tractor.Cf + ...
    Tractor.Cr;                                    % Total tractor roll damping [N*m*s/rad]

%% Semitrailer: mass, inertia and geometry
Trailer.M = 6640;                                  % Total semitrailer mass [kg]
Trailer.m_s = 6000;                                % Sprung-body mass [kg]
Trailer.I_zs = 186213.725301;                      % Yaw inertia about total CG [kg*m^2]
Trailer.I_xxs = 10413.450000;                      % Estimated roll-axis inertia [kg*m^2]
Trailer.I_xzs = 0;                                 % Roll-yaw product of inertia [kg*m^2]
Trailer.Lc = 5.536144578;                          % Fifth wheel to total CG [m]
Trailer.L_cs = Trailer.Lc;
Trailer.Lr = 8.500000000;                          % Fifth wheel to axle group [m]
Trailer.La = Trailer.Lr - ...
    Trailer.Lc;                                    % CG to axle group [m]
Trailer.Ts = 1.863;                                % Left-right wheel spacing [m]
Trailer.h_s = 0.275000000;                         % Estimated vertical roll lever arm [m]
Trailer.Ks = 521887.338539;                        % Axle-group roll stiffness [N*m/rad]
Trailer.Kroll = Trailer.Ks;
Trailer.Cs = 15000;                                % Axle-group roll damping [N*m*s/rad]
Trailer.Croll = Trailer.Cs;

%% Wheel groups: equivalent radius, inertia and number of physical tires
Wheel.Rf = 0.510;                                  % Tractor front effective radius [m]
Wheel.Rr = 0.510;                                  % Tractor rear effective radius [m]
Wheel.Rs = 0.510;                                  % Trailer effective radius [m]
Wheel.Jf = 40;                                     % Front modeled wheel/group inertia [kg*m^2]
Wheel.Jr = 40;                                     % Rear modeled wheel/group inertia [kg*m^2]
Wheel.Js = 50;                                     % Trailer modeled wheel/group inertia [kg*m^2]
Wheel.n_f = 1;                                     % Physical tires per modeled front side [-]
Wheel.n_r = 2;                                     % Physical tires per modeled rear side [-]
Wheel.n_s = 2;                                     % Physical tires per modeled trailer side [-]
% Tire counts scale the force table, not the wheel inertia, in the library.

%% Aerodynamic and speed-proportional losses
Aero.C_D = 0.56;                                   % Aerodynamic drag coefficient [-]
Aero.A_a = 10.0;                                   % Projected frontal area [m^2]
Aero.rho_a = 1.206;                                % Air density [kg/m^3]
Aero.c_vloss = 30.0;                               % Linear speed loss coefficient [N*s/m]

%% Rolling resistance
% Frr = -(coefficient + speedCoefficient*abs(vx))*Fz*sign(vx).
Resistance.c_rr_f = 0.0041;                        % Front rolling-resistance coefficient [-]
Resistance.c_rr_r = 0.0041;                        % Rear rolling-resistance coefficient [-]
Resistance.c_rr_s = 0.0041;                        % Trailer rolling-resistance coefficient [-]
Resistance.c_rr_v = 0.0000256;                     % Speed-dependent contribution [s/m]

%% Fifth-wheel roll moment lookup table
Hitch_roll_angle_deg = [-2, -1.5, -0.5, 0.5, 1.5, 2];% Relative roll angle [deg]
Hitch_roll_moment_Nm = [-100000, -50000, -50000, ...
    50000, 50000, 100000];                         % Signed roll moment [N*m]
% Preserve table signs and the existing interpolation/extrapolation settings.
% The correspondence to the TruckSim hitch definition still needs validation.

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
