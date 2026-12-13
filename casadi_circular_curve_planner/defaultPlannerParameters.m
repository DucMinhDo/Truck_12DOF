function cfg = defaultPlannerParameters()
%DEFAULTPLANNERPARAMETERS Default geometry, road, OCP and visualization data.
%
% The main tractor/semitrailer geometric dimensions are inherited from the
% uploaded 7-DOF model. The optimizer itself uses a lower-order kinematic
% model to keep the nonlinear program compact and robust.

    cfg.casadiPath = '';

    %% Shared 12DOF geometry (no legacy 7DOF constants)
    required = {'Tractor','Trailer','Body','Motion','Sim','PlannerDefaults'};
    for k = 1:numel(required)
        assert(evalin('base',sprintf('exist(''%s'',''var'')',required{k})) == 1, ...
            'Run the truck 12DOF sim_para.m and control_para.m first: missing %s.',required{k});
    end
    Tractor = evalin('base','Tractor'); Trailer = evalin('base','Trailer');
    Body = evalin('base','Body'); Motion = evalin('base','Motion');
    Sim = evalin('base','Sim'); P = evalin('base','PlannerDefaults');
    veh.Lft = Tractor.Lf;
    veh.Lrt = Tractor.Lr;
    veh.Lwt = Tractor.Lw;
    veh.Lfs = Trailer.Lc;
    veh.Lrs = Trailer.Lr - Trailer.Lc;
    veh.wheelbase = veh.Lft + veh.Lrt;
    veh.hitchAheadRear = veh.Lrt - veh.Lwt;
    veh.hitchToTrailerAxle = Trailer.Lr;
    validateattributes([veh.Lft veh.Lrt veh.Lfs veh.Lrs],{'numeric'},{'real','finite','positive'});
    fields = {'tractorWidth','trailerWidth','frontOverhang','tractorRearOverhang', ...
              'trailerFrontOverhang','trailerRearOverhang'};
    for k = 1:numel(fields)
        f = fields{k};
        assert(isfield(Body,f),'Missing Body.%s: supply actual body envelope dimension.',f);
        validateattributes(Body.(f),{'numeric'},{'scalar','real','finite','nonnegative'});
        veh.(f) = Body.(f);
    end
    assert(veh.tractorWidth>0 && veh.trailerWidth>0,'Body widths must be positive.');
    cfg.vehicle = veh;
    cfg.casadiPath = P.casadiPath;

    %% Circular road
    % Preserve the requested centerline radius rather than silently enlarging it.
    cfg.road.radius = P.road.radius;
    validateattributes(cfg.road.radius,{'numeric'},{'scalar','real','finite','positive'});
    deltaRequired = atan(veh.wheelbase/cfg.road.radius);
    assert(deltaRequired <= Motion.Steer.deltaMax, ...
        'Nominal steering %.2f deg exceeds limit %.2f deg. Adjust radius or steering limit.', ...
        rad2deg(deltaRequired),rad2deg(Motion.Steer.deltaMax));
    cfg.road.turnAngle = P.road.turnAngle;   % magnitude of turn, rad
    cfg.road.turnDirection = P.road.turnDirection; % +1 left turn, -1 right turn
    cfg.road.entryLength = max(P.road.entryLength, veh.hitchToTrailerAxle + abs(veh.hitchAheadRear) + P.road.startMargin); % straight before the arc, m
    cfg.road.exitLength = max(P.road.exitLength, veh.hitchToTrailerAxle + abs(veh.hitchAheadRear) + P.road.endMargin + 5); % straight after the arc, m
    cfg.road.laneWidth = P.road.laneWidth; % total drivable corridor width, m
    cfg.road.plotResolution = 500;

    %% Direct multiple-shooting problem
    cfg.ocp.N = max(P.minIntervals,ceil((cfg.road.entryLength + cfg.road.exitLength + cfg.road.radius*cfg.road.turnAngle)/(Sim.Ini_V*P.targetInterval)));
    cfg.ocp.vReference = Sim.Ini_V; % desired planning speed, m/s
    cfg.ocp.startMargin = P.road.startMargin; % rear-axle station after road start, m
    cfg.ocp.endMargin = P.road.endMargin; % rear-axle station before road end, m
    cfg.ocp.integration = 'midpoint'; % explicit midpoint (RK2), not RK4

    % State bounds: z = [xRear; yRear; psiTractor; psiTrailer; v; delta].
    cfg.bounds.vMin = P.vMin;
    cfg.bounds.vMax = P.vMax;
    cfg.bounds.deltaMax = Motion.Steer.deltaMax;
    cfg.bounds.gammaMax = P.gammaMax;

    % Control bounds: u = [longitudinalAcceleration; steeringRate].
    cfg.bounds.accelMax = Motion.Long.axPosMax;
    cfg.bounds.decelMax = Motion.Long.axNegMax;
    cfg.bounds.steerRateMax = P.steerRateMax;

    % Road-envelope margin is added to half of the vehicle width.
    cfg.bounds.roadSafetyMargin = P.road.safetyMargin;
    assert(Sim.Ini_V >= P.vMin && Sim.Ini_V <= P.vMax && Sim.Ini_V > 0, ...
        'Initial speed must be positive and within planner bounds.');

    %% Objective weights
    cfg.weights.rearLateral = 18.0;
    cfg.weights.rearLongitudinal = 0.25;
    cfg.weights.frontLateral = 6.0;
    cfg.weights.trailerAxleLateral = 28.0;
    cfg.weights.tractorHeading = 8.0;
    cfg.weights.trailerHeading = 14.0;
    cfg.weights.speed = 0.8;
    cfg.weights.steering = 0.8;
    cfg.weights.articulation = 1.0;
    cfg.weights.acceleration = 0.25;
    cfg.weights.steeringRate = 18.0;
    cfg.weights.terminal = 250.0;

    %% IPOPT options
    cfg.solver.expand = true;
    cfg.solver.maxIter = 2500;
    cfg.solver.tolerance = 1e-6;
    cfg.solver.acceptableTolerance = 1e-4;
    cfg.solver.printLevel = 5;

    %% Plots and animation
    cfg.visual.enableAnimation = true;
    cfg.visual.showSnapshots = true;
    cfg.visual.numberSnapshots = 12;
    cfg.visual.fps = 25;
    cfg.visual.playbackSpeed = 1.0;  % 1 = real time, 0 = no pause
    cfg.visual.followVehicle = false;
    cfg.visual.windowLength = 35;
    cfg.visual.windowWidth = 24;
end
