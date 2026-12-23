%% truck7dof_openloop_RK4_2D.m
% Nonlinear 7-DOF tractor/semi-trailer open-loop simulation.
% Fixed-step classical Runge-Kutta 4 (RK4) integration.
%
% Dynamic states (7 DOF):
%   vxt, vyt, rt, rs, omega_f, omega_r, omega_s
%
% Additional kinematic states:
%   psi_t, psi_s, X_t, Y_t, X_s, Y_s
%
% State vector:
%   x = [vxt vyt rt rs omega_f omega_r omega_s ...
%        psi_t psi_s X_t Y_t X_s Y_s]'
%
% Parameter source:
%   Geometric/inertial data and cornering stiffnesses are taken from
%   Table IV of the uploaded paper. Parameters not reported by that paper
%   (longitudinal tire stiffness, wheel equivalent inertias, rolling
%   resistance and aerodynamic coefficients) are listed separately as
%   supplemental assumptions in defaultParameters().
%
% The script contains three selectable input sets:
%   p.inputCase = 1 : Chapter-4 validation input
%                     1.5 deg, 0.4 Hz, one steering cycle, full throttle.
%   p.inputCase = 2 : Open-loop input in the newer uploaded paper
%                     1 deg sine, angular frequency 1 rad/s,
%                     constant rear-wheel torque approximately 1000 Nm.
%   p.inputCase = 3 : Open-loop double lane-change maneuver
%                     two opposite one-cycle sine steering pulses with a
%                     straight holding interval between the lane changes.
%                     This is an open-loop steering scenario; therefore,
%                     exact tracking of the lane center is not guaranteed.
%
% No TruckSim comparison is plotted.
% A simple top-view 2D animation is included using geometric blocks only.

clear; clc; close all;

p = defaultParameters();

% Select input case here:
%   1 = single-cycle steering validation
%   2 = continuous sinusoidal steering
%   3 = double lane change
p.inputCase = 2;

% 2D visualization settings.
vis.enableAnimation   = true;   % true: run top-view 2D animation
vis.showSnapshots     = true;   % show vehicle poses on the static trajectory
vis.followVehicle     = true;   % camera follows the tractor
vis.fps               = 30;     % displayed frames per second
vis.playbackSpeed     = 1;      % 0: fastest; 1: real time; 2: twice real time
vis.windowLength      = 42;     % follow-camera longitudinal span, m
vis.windowWidth       = 18;     % follow-camera lateral span, m
vis.tractorWidth      = 2.45;   % visualization only, m
vis.trailerWidth      = 2.50;   % visualization only, m
vis.frontOverhang     = 0.90;   % visualization only, m
vis.tractorRearOverhang = 0.70; % visualization only, m
vis.trailerFrontOverhang = 0.25;% visualization only, m
vis.trailerRearOverhang  = 1.00;% visualization only, m

% Fixed-step RK4 settings.
t0 = 0;
h  = 0.001;   % s

% Scenario-dependent simulation duration and initial speed.
switch p.inputCase
    case 3
        tf = p.dlc.tf;
        v0 = p.dlc.initialSpeed;
    otherwise
        tf = 15;
        v0 = 20;
end
x0 = zeros(13,1);
x0(1) = v0;
x0(5) = v0/p.Re_f;
x0(6) = v0/p.Re_r;
x0(7) = v0/p.Re_s;

% Initial headings and global tractor position.
x0(8)  = 0;  % psi_t
x0(9)  = 0;  % psi_s
x0(10) = 0;  % X_t
x0(11) = 0;  % Y_t

% Initialize trailer CG behind the tractor so the fifth-wheel joint is
% geometrically closed at t = 0.
Xh0 = x0(10)-p.Lwt*cos(x0(8));
Yh0 = x0(11)-p.Lwt*sin(x0(8));
x0(12) = Xh0-p.Lfs*cos(x0(9));
x0(13) = Yh0-p.Lfs*sin(x0(9));

[t,x] = rk4Fixed(@(tk,xk) vehicleODE(tk,xk,p),t0,tf,h,x0);



%% Recalculate output variables
N = numel(t);
delta   = zeros(N,1);
alpha_f = zeros(N,1);
ay_t    = zeros(N,1);
ay_s    = zeros(N,1);
gamma   = zeros(N,1);
Tr_cmd  = zeros(N,1);

for k = 1:N
    [~,out] = vehicleODE(t(k),x(k,:).',p);
    delta(k)   = out.delta;
    alpha_f(k) = out.alpha_f;
    ay_t(k)    = out.ay_t;
    ay_s(k)    = out.ay_s;
    gamma(k)   = out.gamma;
    Tr_cmd(k)  = out.Tr;
end

%% Geometrically consistent positions for visualization
% Fifth-wheel position from the tractor CG.
Xh = x(:,10)-p.Lwt*cos(x(:,8));
Yh = x(:,11)-p.Lwt*sin(x(:,8));

% Trailer CG reconstructed from the fifth wheel and trailer heading.
% This prevents a visible gap caused by accumulated numerical drift.
Xs_vis = Xh-p.Lfs*cos(x(:,9));
Ys_vis = Yh-p.Lfs*sin(x(:,9));

% Difference between integrated trailer position and rigid-joint geometry.
hitchError = hypot(x(:,12)-Xs_vis,x(:,13)-Ys_vis);
fprintf('\nMaximum trailer-position closure error: %.6e m\n',max(hitchError));

if p.inputCase == 3
    fprintf('\n===== DOUBLE LANE-CHANGE SCENARIO =====\n');
    fprintf('Steering amplitude       : %.3f deg\n', ...
            p.dlc.steerAmplitude*180/pi);
    fprintf('Steering pulse frequency : %.3f Hz\n',p.dlc.steerFrequency);
    fprintf('First pulse interval     : %.2f to %.2f s\n', ...
            p.dlc.firstStart, ...
            p.dlc.firstStart+1/p.dlc.steerFrequency);
    fprintf('Second pulse interval    : %.2f to %.2f s\n', ...
            p.dlc.secondStart, ...
            p.dlc.secondStart+1/p.dlc.steerFrequency);
    fprintf('Constant rear torque     : %.1f N m\n',p.dlc.wheelTorque);
    fprintf('Peak tractor lateral pos.: %.3f m\n',max(x(:,11)));
    fprintf('Minimum tractor lat. pos.: %.3f m\n',min(x(:,11)));
    fprintf('Final tractor lat. pos.  : %.3f m\n',x(end,11));
    fprintf('Peak |articulation angle|: %.3f deg\n', ...
            max(abs(gamma))*180/pi);
end


%% Plots of the 7-DOF model only
figure('Name','Steering input');
plot(t,delta*180/pi,'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Steering angle (deg)');
title('Open-loop steering input');

figure('Name','Front slip angle');
plot(t,alpha_f,'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Front tire slip angle (rad)');
title('Tractor front tire slip angle');

figure('Name','Tractor lateral acceleration');
plot(t,ay_t,'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Lateral acceleration (m/s^2)');
title('Tractor lateral acceleration');

figure('Name','Trailer lateral acceleration');
plot(t,ay_s,'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Lateral acceleration (m/s^2)');
title('Trailer lateral acceleration');

figure('Name','Yaw rates');
plot(t,x(:,3),'LineWidth',1.3); hold on;
plot(t,x(:,4),'--','LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Yaw rate (rad/s)');
legend('Tractor','Trailer','Location','best');
title('Yaw-rate response');

figure('Name','Articulation angle');
plot(t,gamma,'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Articulation angle (rad)');
title('Tractor-trailer articulation angle');

figure('Name','Longitudinal speed');
plot(t,x(:,1),'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Longitudinal speed (m/s)');
title('Tractor longitudinal speed');

figure('Name','Applied wheel torque');
plot(t,Tr_cmd,'LineWidth',1.3);
grid on;
xlabel('Time (s)'); ylabel('Rear wheel torque (N m)');
title('Applied longitudinal torque');

%% Static 2D trajectory
figure('Name','Vehicle trajectory and 2D poses','Color','w');
axTraj = axes;
hold(axTraj,'on');

% Straight-road lane guides for the double lane-change scenario.
if p.inputCase == 3
    xRoadMin = min([x(:,10);Xs_vis])-15;
    xRoadMax = max([x(:,10);Xs_vis])+15;

    laneBoundaries = [-p.dlc.laneWidth/2, ...
                       p.dlc.laneWidth/2, ...
                       3*p.dlc.laneWidth/2];

    for yRoad = laneBoundaries
        plot(axTraj,[xRoadMin xRoadMax],[yRoad yRoad],'k--', ...
             'LineWidth',0.8,'HandleVisibility','off');
    end

    plot(axTraj,[xRoadMin xRoadMax],[0 0],'k:', ...
         'LineWidth',0.8,'HandleVisibility','off');
    plot(axTraj,[xRoadMin xRoadMax], ...
         [p.dlc.laneWidth p.dlc.laneWidth],'k:', ...
         'LineWidth',0.8,'HandleVisibility','off');
end

plot(axTraj,x(:,10),x(:,11),'LineWidth',1.3);
plot(axTraj,Xs_vis,Ys_vis,'--','LineWidth',1.3);
plot(axTraj,Xh,Yh,':','LineWidth',1.0);

if vis.showSnapshots
    poseIndex = unique(round(linspace(1,N,min(12,N))));
    for kk = poseIndex
        drawVehicleSnapshot2D(axTraj, ...
            x(kk,10),x(kk,11),x(kk,8), ...
            Xs_vis(kk),Ys_vis(kk),x(kk,9), ...
            Xh(kk),Yh(kk),p,vis);
    end
end

axis(axTraj,'equal');
grid(axTraj,'on');
xlabel(axTraj,'X (m)');
ylabel(axTraj,'Y (m)');
legend(axTraj,'Tractor CG','Trailer CG','Fifth wheel', ...
       'Location','best');
title(axTraj,'2D trajectory of the 7-DOF tractor-semitrailer');

%% Top-view 2D animation
if vis.enableAnimation
    animateTruck2D(t,x,p,delta,vis);
end

%% ======================== LOCAL FUNCTIONS ==============================

function [t,x] = rk4Fixed(odefun,t0,tf,h,x0)
    % Classical fixed-step fourth-order Runge-Kutta integration.
    if h <= 0
        error('RK4 step h must be positive.');
    end
    if tf <= t0
        error('tf must be greater than t0.');
    end

    t = (t0:h:tf).';
    if t(end) < tf
        t = [t;tf]; %#ok<AGROW>
    end

    nx = numel(x0);
    x = zeros(numel(t),nx);
    x(1,:) = x0(:).';

    for k = 1:numel(t)-1
        hk = t(k+1)-t(k);
        xk = x(k,:).';

        k1 = odefun(t(k),         xk);
        k2 = odefun(t(k)+hk/2,    xk+hk*k1/2);
        k3 = odefun(t(k)+hk/2,    xk+hk*k2/2);
        k4 = odefun(t(k)+hk,      xk+hk*k3);

        xnext = xk + hk*(k1+2*k2+2*k3+k4)/6;

        if any(~isfinite(xnext))
            error('Non-finite state detected at t = %.6f s.',t(k+1));
        end

        x(k+1,:) = xnext.';
    end
end

function [dx,out] = vehicleODE(t,x,p)
    % Force a column state vector. This also prevents accidental row/column
    % expansion in recent MATLAB releases.
    x = x(:);

    %% State unpacking
    vx_state = x(1);
    vx   = max(vx_state,0.5);
    vy   = x(2);
    rt   = x(3);
    rs   = x(4);
    wf   = max(x(5),0.1);
    wr   = max(x(6),0.1);
    ws   = max(x(7),0.1);
    psit = x(8);
    psis = x(9);

    gamma = wrapToPiLocal(psit-psis);

    %% Open-loop inputs
    [delta_f,Tf,Tr,Ts] = openLoopInput(t,wr,p);
    delta_r = 0;
    delta_s = 0;

    %% Static tire normal loads, Eq. (4.7)
    Fzf = p.mt*p.g*p.Lrt/(p.Lft+p.Lrt) ...
        - p.ms*p.g*p.Lrs*(p.Lwt-p.Lrt) ...
        /((p.Lft+p.Lrt)*(p.Lfs+p.Lrs));

    Fzr = p.mt*p.g*p.Lft/(p.Lft+p.Lrt) ...
        + p.ms*p.g*p.Lrs*(p.Lwt+p.Lft) ...
        /((p.Lft+p.Lrt)*(p.Lfs+p.Lrs));

    Fzs = p.ms*p.g*p.Lfs/(p.Lfs+p.Lrs);

    % Protect the tire model against a nonphysical negative static load.
    Fzf = max(Fzf,100);
    Fzr = max(Fzr,100);
    Fzs = max(Fzs,100);

    %% Wheel-center velocities
    vxf_b = vx;
    vyf_b = vy+p.Lft*rt;
    [vlf,vcf] = rotateToWheel(vxf_b,vyf_b,delta_f);

    vxr_b = vx;
    vyr_b = vy-p.Lrt*rt;
    [vlr,vcr] = rotateToWheel(vxr_b,vyr_b,delta_r);

    % Fifth-wheel velocity in tractor coordinates.
    vh_t = [vx;vy-p.Lwt*rt];

    % Vector from fifth wheel to trailer CG, expressed in tractor frame.
    r_hs_t = [-p.Lfs*cos(gamma);p.Lfs*sin(gamma)];
    v_s_t = vh_t + [-rs*r_hs_t(2);rs*r_hs_t(1)];

    % Tractor-frame to trailer-frame velocity transformation.
    R_ts = [cos(gamma),-sin(gamma);sin(gamma),cos(gamma)];
    v_s_s = R_ts*v_s_t;

    vxs = v_s_s(1);
    vys = v_s_s(2);
    vls = vxs;
    vcs = vys-p.Lrs*rs;

    %% Slip angles, Eq. (4.6)
    alpha_f = delta_f-atan2(vcf,max(abs(vlf),0.2));
    alpha_r = delta_r-atan2(vcr,max(abs(vlr),0.2));
    alpha_s = delta_s-atan2(vcs,max(abs(vls),0.2));

    %% Longitudinal slip ratios, Eq. (4.9)
    sig_f = slipRatio(vlf,p.Re_f*wf);
    sig_r = slipRatio(vlr,p.Re_r*wr);
    sig_s = slipRatio(vls,p.Re_s*ws);

    %% Dugoff tire forces, Eq. (4.8)
    [Flf,Fcf] = dugoff(sig_f,alpha_f,Fzf,p.Csf,p.Caf,p.mu);
    [Flr,Fcr] = dugoff(sig_r,alpha_r,Fzr,p.Csr,p.Car,p.mu);
    [Fls,Fcs] = dugoff(sig_s,alpha_s,Fzs,p.Css,p.Cas,p.mu);

    %% Rolling resistance, Eq. (4.10b-c)
    Frf = p.fr_f*Fzf;
    Frr = p.fr_r*Fzr;
    Frs = p.fr_s*Fzs;

    %% Tire-related resultant forces and moments, Eq. (4.5)
    Fxtt = ((Flf-Frf)*cos(delta_f)-Fcf*sin(delta_f)) ...
         + ((Flr-Frr)*cos(delta_r)-Fcr*sin(delta_r));

    Fytt = ((Flf-Frf)*sin(delta_f)+Fcf*cos(delta_f)) ...
         + ((Flr-Frr)*sin(delta_r)+Fcr*cos(delta_r));

    Fxts = ((Fls-Frs)*cos(delta_s)-Fcs*sin(delta_s))*cos(gamma) ...
         + ((Fls-Frs)*sin(delta_s)+Fcs*cos(delta_s))*sin(gamma);

    Fyts = ((Fls-Frs)*sin(delta_s)+Fcs*cos(delta_s))*cos(gamma) ...
         - ((Fls-Frs)*cos(delta_s)-Fcs*sin(delta_s))*sin(gamma);

    Mzt = ((Flf-Frf)*sin(delta_f)+Fcf*cos(delta_f))*p.Lft ...
        - ((Flr-Frr)*sin(delta_r)+Fcr*cos(delta_r))*p.Lrt;

    Mzs = -((Fls-Frs)*sin(delta_s)+Fcs*cos(delta_s))*p.Lrs;

    Fa = 0.5*p.Cd*p.Aa*p.rho*vx^2;

    %% Coupled rigid-body equations, Eq. (4.4)
    Mtotal = p.mt+p.ms;

    A = zeros(4,4);
    A(1,1) = Mtotal;
    A(1,4) = -p.ms*p.Lfs*gamma;

    A(2,2) = Mtotal;
    A(2,3) = -p.ms*p.Lwt;
    A(2,4) = -p.ms*p.Lfs;

    A(3,2) = p.mt*p.Lwt;
    A(3,3) = p.Izt;

    A(4,1) = p.mt*p.Lfs*gamma;
    A(4,2) = p.mt*p.Lfs;
    A(4,4) = p.Izs;

    b = zeros(4,1);

    b(1) = Fxtt+Fxts-Fa ...
         + Mtotal*rt*vy ...
         - p.ms*(p.Lwt*rt^2+p.Lfs*rs^2);

    b(2) = Fytt+Fyts ...
         - Mtotal*rt*vx ...
         + p.ms*p.Lfs*rs^2*gamma;

    b(3) = Mzt+Fytt*p.Lwt ...
         - p.mt*rt*vx*p.Lwt;

    b(4) = Mzs ...
         + (Fxtt-Fa)*gamma*p.Lfs ...
         + Fytt*p.Lfs ...
         + p.mt*rt*vy*p.Lfs*gamma ...
         - p.mt*rt*vx*p.Lfs;

    if any(size(A) ~= [4 4]) || any(size(b) ~= [4 1])
        error('Rigid-body system dimensions are invalid.');
    end

    if rcond(A) < 1e-11
        error('Rigid-body mass matrix is nearly singular at t = %.6f s.',t);
    end

    qdd = A\b;
    dvx = qdd(1);
    dvy = qdd(2);
    drt = qdd(3);
    drs = qdd(4);

    %% Wheel rotational dynamics, Eq. (4.10a)
    dwf = (Tf-Flf*p.Re_f-Frf*p.Re_f)/p.Iew_f;
    dwr = (Tr-Flr*p.Re_r-Frr*p.Re_r)/p.Iew_r;
    dws = (Ts-Fls*p.Re_s-Frs*p.Re_s)/p.Iew_s;

    %% Global kinematics
    dpsit = rt;
    dpsis = rs;

    dXt = vx*cos(psit)-vy*sin(psit);
    dYt = vx*sin(psit)+vy*cos(psit);

    dXs = vxs*cos(psis)-vys*sin(psis);
    dYs = vxs*sin(psis)+vys*cos(psis);

    dx = [dvx;dvy;drt;drs;dwf;dwr;dws; ...
          dpsit;dpsis;dXt;dYt;dXs;dYs];

    %% Output quantities
    ay_t = dvy+rt*vx;

    % Approximate trailer lateral acceleration output. The full trailer CG
    % acceleration requires differentiating the trailer-frame kinematics;
    % this force-based quantity is sufficient for inspecting the response.
    ay_s = Fyts/p.ms;

    out.delta   = delta_f;
    out.alpha_f = alpha_f;
    out.ay_t    = ay_t;
    out.ay_s    = ay_s;
    out.gamma   = gamma;
    out.Tr      = Tr;
end

function [delta_f,Tf,Tr,Ts] = openLoopInput(t,wr,p)
    Tf = 0;
    Ts = 0;

    switch p.inputCase
        case 1
            % Original Chapter-4 validation test:
            % one sine cycle, amplitude 1.5 deg, frequency 0.4 Hz,
            % beginning at t = 1 s; full throttle.
            amp = 1.5*pi/180;
            freqHz = 0.4;
            tStart = 1.0;
            period = 1/freqHz;

            if t >= tStart && t <= tStart+period
                delta_f = amp*sin(2*pi*freqHz*(t-tStart));
            else
                delta_f = 0;
            end

            n_rpm = wr*p.ig*p.i0*60/(2*pi);
            Tengine = engineTorque(n_rpm);
            Tr = Tengine*p.ig*p.i0*p.eta_t;

        case 2
            % Newer paper open-loop model verification:
            % approximately 1 deg amplitude, angular frequency 1 rad/s,
            % constant driving torque and initial speed 20 m/s.
            delta_f = (1*pi/180)*sin(0.5*pi*t);
            % Tr = p.constantWheelTorque;
            Tr = 2550 + (t > 0.05) .* (300 * sin(3.5 * t) .* exp(-0.8 * t)) - (t <= 0.05) .* 2000;

        case 3
            % Open-loop double lane change.
            %
            % The first one-cycle sine pulse moves the articulated vehicle
            % toward the adjacent lane. The second pulse has the opposite
            % sign and commands the return maneuver. A zero-steering
            % interval separates the two lane changes.
            %
            % Because this is an open-loop input rather than a tracking
            % controller, the achieved lateral displacement depends on
            % vehicle speed, tire parameters and payload.

            amp = p.dlc.steerAmplitude;
            freqHz = p.dlc.steerFrequency;
            period = 1/freqHz;

            t1 = p.dlc.firstStart;
            t2 = p.dlc.secondStart;

            if t >= t1 && t <= t1+period
                delta_f = amp*sin(2*pi*freqHz*(t-t1));
            elseif t >= t2 && t <= t2+period
                delta_f = -amp*sin(2*pi*freqHz*(t-t2));
            else
                delta_f = 0;
            end

            Tr = p.dlc.wheelTorque;

        otherwise
            error('Unknown p.inputCase. Select 1, 2 or 3.');
    end
end

function [vl,vc] = rotateToWheel(vx,vy,delta)
    vl =  vx*cos(delta)+vy*sin(delta);
    vc = -vx*sin(delta)+vy*cos(delta);
end

function sigma = slipRatio(vl,Rw)
    epsv = 0.2;
    if vl > Rw
        sigma = (Rw-vl)/max(abs(vl),epsv);
    else
        sigma = (Rw-vl)/max(abs(Rw),epsv);
    end
    sigma = min(max(sigma,-0.95),2.0);
end

function [Fl,Fc] = dugoff(sigma,alpha,Fz,Csigma,Calpha,mu)
    onePlusSigma = max(1+sigma,0.05);
    denominator = 2*sqrt((Csigma*sigma)^2 ...
                        +(Calpha*tan(alpha))^2)+1e-12;

    lambda = mu*Fz*onePlusSigma/denominator;

    if lambda < 1
        fLambda = (2-lambda)*lambda;
    else
        fLambda = 1;
    end

    Fl = Csigma*(sigma/onePlusSigma)*fLambda;
    Fc = Calpha*(tan(alpha)/onePlusSigma)*fLambda;
end

function T = engineTorque(n)
    % Full-throttle engine map from the Chapter-4 source.
    n = min(max(n,500),2100);

    if n < 1300
        T = 1.2725*n+163.75;
    elseif n < 1500
        T = 1898;
    else
        T = -0.6633*n+2893;
    end
end

function a = wrapToPiLocal(a)
    a = atan2(sin(a),cos(a));
end

function p = defaultParameters()
    %% Parameters reported in Table IV of the newer uploaded paper
    p.g   = 9.81;
    p.mt  = 5760;       % tractor mass, kg
    p.ms  = 6640;       % unladen trailer sprung mass, kg
    p.Izt = 34823;      % tractor yaw inertia, kg m^2
    p.Izs = 179992;     % unladen trailer yaw inertia, kg m^2

    p.Lft = 1.100;      % tractor CG to front axle, m
    p.Lrt = 2.390;      % tractor CG to rear axle, m
    p.Lwt = 1.100;      % tractor CG to fifth wheel, m
    p.Lfs = 5.210;      % trailer CG to fifth wheel, m
    p.Lrs = 3.280;      % trailer CG to trailer axle group, m

    p.Re_f = 0.51;
    p.Re_r = 0.51;
    p.Re_s = 0.51;

    % Paper gives Cf = Cr = Cs = 164090 N/rad for an individual tire.
    % The single-track axle uses the aggregate stiffness 2*C.
    Cpaper = 164090;
    p.Caf = 2*Cpaper;
    p.Car = 2*Cpaper;
    p.Cas = 2*Cpaper;

    %% Supplemental assumptions not listed in Table IV
    % Longitudinal Dugoff stiffnesses. These values are required by the
    % 7-DOF wheel-slip model but are not stated in the newer paper.
    p.Csf = 3.0e5;
    p.Csr = 5.0e5;
    p.Css = 6.0e5;

    % Equivalent wheel/axle rotational inertias, kg m^2.
    p.Iew_f = 25;
    p.Iew_r = 120;
    p.Iew_s = 80;

    p.mu = 0.85;

    p.fr_f = 0.008;
    p.fr_r = 0.008;
    p.fr_s = 0.008;

    p.Cd  = 0.70;
    p.Aa  = 8.0;
    p.rho = 1.225;

    % Chapter-4 powertrain parameters.
    p.ig    = 0.73;
    p.i0    = 4.4;
    p.eta_t = 0.92;

    % Approximate constant wheel torque visible in the newer paper's
    % open-loop input plot. Change this if the source simulation used a
    % different exact value.
    p.constantWheelTorque = 1000;

    %% Scenario 3: configurable open-loop double lane change
    % The steering amplitude is tuned for the nominal parameter set so the
    % tractor reaches approximately one 3.5 m lane width before returning.
    % It is an open-loop test input, not an ISO path-tracking controller.
    p.dlc.steerAmplitude = 0.53*pi/180; % rad
    p.dlc.steerFrequency = 0.25;       % Hz, one pulse lasts 4 s
    p.dlc.firstStart     = 3.0;        % s, first lane change
    p.dlc.secondStart    = 11.0;       % s, return lane change
    p.dlc.wheelTorque    = 1600;       % N m, approximate speed-hold torque
    p.dlc.initialSpeed   = 20;         % m/s
    p.dlc.tf             = 20;         % s
    p.dlc.laneWidth      = 3.5;        % m, visualization only
end

function animateTruck2D(t,x,p,delta,vis)
    % Top-view 2D animation using only simple geometric primitives.

    Xt   = x(:,10);
    Yt   = x(:,11);
    psit = x(:,8);
    psis = x(:,9);

    Xh = Xt-p.Lwt*cos(psit);
    Yh = Yt-p.Lwt*sin(psit);

    % Rigid-joint reconstruction for display.
    Xs = Xh-p.Lfs*cos(psis);
    Ys = Yh-p.Lfs*sin(psis);

    gamma = wrapToPiLocal(psit-psis);

    dt = median(diff(t));
    if ~isfinite(dt) || dt <= 0
        drawEvery = 1;
    else
        drawEvery = max(1,round(1/(vis.fps*dt)));
    end

    frameIndex = 1:drawEvery:numel(t);
    if frameIndex(end) ~= numel(t)
        frameIndex(end+1) = numel(t); %#ok<AGROW>
    end

    fig = figure('Name','2D animation - 7-DOF tractor-semitrailer', ...
                 'Color','w');
    ax = axes('Parent',fig);
    hold(ax,'on');
    axis(ax,'equal');
    grid(ax,'on');
    xlabel(ax,'X (m)');
    ylabel(ax,'Y (m)');

    % Straight-road lane guides for scenario 3.
    if p.inputCase == 3
        xRoadMin = min([Xt;Xs])-20;
        xRoadMax = max([Xt;Xs])+20;

        laneBoundaries = [-p.dlc.laneWidth/2, ...
                           p.dlc.laneWidth/2, ...
                           3*p.dlc.laneWidth/2];

        for yRoad = laneBoundaries
            plot(ax,[xRoadMin xRoadMax],[yRoad yRoad],'k--', ...
                 'LineWidth',0.8,'HandleVisibility','off');
        end

        plot(ax,[xRoadMin xRoadMax],[0 0],'k:', ...
             'LineWidth',0.8,'HandleVisibility','off');
        plot(ax,[xRoadMin xRoadMax], ...
             [p.dlc.laneWidth p.dlc.laneWidth],'k:', ...
             'LineWidth',0.8,'HandleVisibility','off');
    end

    % Path histories.
    hTractorPath = plot(ax,nan,nan,'LineWidth',1.2);
    hTrailerPath = plot(ax,nan,nan,'--','LineWidth',1.1);
    hHitchPath   = plot(ax,nan,nan,':','LineWidth',1.0);

    % Initial body polygons.
    tractorXY = tractorPolygon(Xt(1),Yt(1),psit(1),p,vis);
    trailerXY = trailerPolygon(Xs(1),Ys(1),psis(1),p,vis);

    hTractor = patch(ax,tractorXY(:,1),tractorXY(:,2), ...
                     [0.20 0.55 0.88], ...
                     'FaceAlpha',0.82,'LineWidth',1.2);
    hTrailer = patch(ax,trailerXY(:,1),trailerXY(:,2), ...
                     [0.78 0.80 0.84], ...
                     'FaceAlpha',0.88,'LineWidth',1.2);

    % CG and fifth-wheel markers.
    hTractorCG = plot(ax,Xt(1),Yt(1),'ko', ...
                      'MarkerFaceColor','k','MarkerSize',4);
    hTrailerCG = plot(ax,Xs(1),Ys(1),'ks', ...
                      'MarkerFaceColor','k','MarkerSize',4);
    hHitch = plot(ax,Xh(1),Yh(1),'ko', ...
                  'MarkerFaceColor','w','MarkerSize',6,'LineWidth',1.2);

    % Body heading center lines.
    hTractorHeading = plot(ax,nan,nan,'k-','LineWidth',1.1);
    hTrailerHeading = plot(ax,nan,nan,'k-','LineWidth',1.1);

    % Simple wheel pairs represented by line segments.
    hFrontLeft  = plot(ax,nan,nan,'k-','LineWidth',3);
    hFrontRight = plot(ax,nan,nan,'k-','LineWidth',3);
    hRearLeft   = plot(ax,nan,nan,'k-','LineWidth',3);
    hRearRight  = plot(ax,nan,nan,'k-','LineWidth',3);
    hTrailLeft  = plot(ax,nan,nan,'k-','LineWidth',3);
    hTrailRight = plot(ax,nan,nan,'k-','LineWidth',3);

    if ~vis.followVehicle
        margin = 5;
        xlim(ax,[min([Xt;Xs])-margin,max([Xt;Xs])+margin]);
        ylim(ax,[min([Yt;Ys])-margin,max([Yt;Ys])+margin]);
    end

    for ii = 1:numel(frameIndex)
        k = frameIndex(ii);

        tractorXY = tractorPolygon(Xt(k),Yt(k),psit(k),p,vis);
        trailerXY = trailerPolygon(Xs(k),Ys(k),psis(k),p,vis);

        set(hTractor,'XData',tractorXY(:,1),'YData',tractorXY(:,2));
        set(hTrailer,'XData',trailerXY(:,1),'YData',trailerXY(:,2));

        set(hTractorCG,'XData',Xt(k),'YData',Yt(k));
        set(hTrailerCG,'XData',Xs(k),'YData',Ys(k));
        set(hHitch,'XData',Xh(k),'YData',Yh(k));

        set(hTractorPath,'XData',Xt(1:k),'YData',Yt(1:k));
        set(hTrailerPath,'XData',Xs(1:k),'YData',Ys(1:k));
        set(hHitchPath,'XData',Xh(1:k),'YData',Yh(1:k));

        % Heading lines.
        tractorNose = [Xt(k);Yt(k)] + ...
                      (p.Lft+vis.frontOverhang)* ...
                      [cos(psit(k));sin(psit(k))];
        trailerRear = [Xs(k);Ys(k)] - ...
                      (p.Lrs+vis.trailerRearOverhang)* ...
                      [cos(psis(k));sin(psis(k))];

        set(hTractorHeading,'XData',[Xt(k),tractorNose(1)], ...
                            'YData',[Yt(k),tractorNose(2)]);
        set(hTrailerHeading,'XData',[Xs(k),trailerRear(1)], ...
                            'YData',[Ys(k),trailerRear(2)]);

        % Front wheels steer by delta_f; the other wheels follow body yaw.
        [a1,a2] = wheelPairSegments( ...
            Xt(k),Yt(k),psit(k),p.Lft,vis.tractorWidth,delta(k));
        set(hFrontLeft, 'XData',a1(:,1),'YData',a1(:,2));
        set(hFrontRight,'XData',a2(:,1),'YData',a2(:,2));

        [a1,a2] = wheelPairSegments( ...
            Xt(k),Yt(k),psit(k),-p.Lrt,vis.tractorWidth,0);
        set(hRearLeft, 'XData',a1(:,1),'YData',a1(:,2));
        set(hRearRight,'XData',a2(:,1),'YData',a2(:,2));

        [a1,a2] = wheelPairSegments( ...
            Xs(k),Ys(k),psis(k),-p.Lrs,vis.trailerWidth,0);
        set(hTrailLeft, 'XData',a1(:,1),'YData',a1(:,2));
        set(hTrailRight,'XData',a2(:,1),'YData',a2(:,2));

        if vis.followVehicle
            xlim(ax,Xt(k)+[-0.45 0.55]*vis.windowLength);
            ylim(ax,Yt(k)+[-0.50 0.50]*vis.windowWidth);
        end

        title(ax,sprintf(['t = %.2f s   v_x = %.2f m/s   ', ...
                          '\\delta_f = %.2f deg   ', ...
                          'r_t = %.3f rad/s   r_s = %.3f rad/s   ', ...
                          '\\gamma = %.2f deg'], ...
                         t(k),x(k,1),delta(k)*180/pi, ...
                         x(k,3),x(k,4),gamma(k)*180/pi));

        drawnow limitrate;

        if vis.playbackSpeed > 0 && ii < numel(frameIndex)
            frameDt = t(frameIndex(ii+1))-t(k);
            pause(max(0,frameDt/vis.playbackSpeed));
        end
    end
end

function drawVehicleSnapshot2D(ax,Xt,Yt,psit,Xs,Ys,psis,Xh,Yh,p,vis)
    tractorXY = tractorPolygon(Xt,Yt,psit,p,vis);
    trailerXY = trailerPolygon(Xs,Ys,psis,p,vis);

    patch(ax,tractorXY(:,1),tractorXY(:,2),[0.35 0.65 0.90], ...
          'FaceAlpha',0.18,'EdgeColor',[0.30 0.30 0.30], ...
          'HandleVisibility','off');
    patch(ax,trailerXY(:,1),trailerXY(:,2),[0.75 0.78 0.82], ...
          'FaceAlpha',0.18,'EdgeColor',[0.45 0.45 0.45], ...
          'HandleVisibility','off');
    plot(ax,Xh,Yh,'k.','HandleVisibility','off');
end

function XY = tractorPolygon(Xc,Yc,psi,p,vis)
    xFront = p.Lft+vis.frontOverhang;
    xRear  = p.Lrt+vis.tractorRearOverhang;
    XY = orientedRectangle(Xc,Yc,psi,xFront,xRear,vis.tractorWidth);
end

function XY = trailerPolygon(Xc,Yc,psi,p,vis)
    xFront = p.Lfs+vis.trailerFrontOverhang;
    xRear  = p.Lrs+vis.trailerRearOverhang;
    XY = orientedRectangle(Xc,Yc,psi,xFront,xRear,vis.trailerWidth);
end

function XY = orientedRectangle(Xc,Yc,psi,xFront,xRear,width)
    local = [ xFront,  width/2;
              xFront, -width/2;
             -xRear,  -width/2;
             -xRear,   width/2 ];

    R = [cos(psi),-sin(psi);sin(psi),cos(psi)];
    XY = (R*local.').';
    XY(:,1) = XY(:,1)+Xc;
    XY(:,2) = XY(:,2)+Yc;
end

function [leftSeg,rightSeg] = wheelPairSegments(Xc,Yc,psiBody,xLocal,vehicleWidth,steer)
    wheelLength = 0.85;
    lateralOffset = 0.46*vehicleWidth;

    Rbody = [cos(psiBody),-sin(psiBody); ...
             sin(psiBody), cos(psiBody)];

    axleCenter = [Xc;Yc]+Rbody*[xLocal;0];
    leftCenter  = axleCenter+Rbody*[0;lateralOffset];
    rightCenter = axleCenter+Rbody*[0;-lateralOffset];

    wheelHeading = psiBody+steer;
    e = 0.5*wheelLength*[cos(wheelHeading);sin(wheelHeading)];

    leftSeg = [(leftCenter-e).';(leftCenter+e).'];
    rightSeg = [(rightCenter-e).';(rightCenter+e).'];
end

