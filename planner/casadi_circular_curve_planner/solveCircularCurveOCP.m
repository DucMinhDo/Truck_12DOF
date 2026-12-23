function [result, diagnostics] = solveCircularCurveOCP(cfg, road)
%SOLVECIRCULARCURVEOCP Formulate and solve the CasADi Opti problem.
%
% Direct multiple shooting is used. State propagation uses explicit
% midpoint integration (RK2), which is simpler than RK4 but substantially
% more accurate than one forward-Euler step at the same grid size.

    import casadi.*

    veh = cfg.vehicle;
    N = cfg.ocp.N;

    sStart = cfg.ocp.startMargin;
    sEnd = road.totalLength - cfg.ocp.endMargin;
    if sEnd <= sStart
        error('Road is too short for the selected start/end margins.');
    end

    travelLength = sEnd - sStart;
    totalTime = travelLength/cfg.ocp.vReference;
    dt = totalTime/N;
    t = linspace(0, totalTime, N+1);
    sReference = linspace(sStart, sEnd, N+1);

    [xRef, yRef, psiRef, ~] = circularRoadReference(sReference, road);
    [xFrontRef, yFrontRef, psiFrontRef] = circularRoadReference( ...
        sReference + veh.wheelbase, road);

    trailerStationOffset = veh.hitchAheadRear - veh.hitchToTrailerAxle;
    [xTrailerAxleRef, yTrailerAxleRef, psiTrailerRef] = ...
        circularRoadReference(sReference + trailerStationOffset, road);

    opti = Opti();
    X = opti.variable(6, N+1);
    U = opti.variable(2, N);

    % Initial and final state targets.
    xInitial = [xRef(1); yRef(1); psiRef(1); psiTrailerRef(1); ...
                cfg.ocp.vReference; 0];
    xFinal = [xRef(end); yRef(end); psiRef(end); psiTrailerRef(end); ...
              cfg.ocp.vReference; 0];

    opti.subject_to(X(:,1) == xInitial);
    opti.subject_to(X(1:4,end) == xFinal(1:4));
    opti.subject_to(X(5,end) == xFinal(5));
    opti.subject_to(X(6,end) == xFinal(6));

    % State and control bounds. Separate inequalities are used instead of
    % opti.bounded for compatibility with older CasADi MATLAB releases.
    opti.subject_to(X(5,:).' >= cfg.bounds.vMin);
    opti.subject_to(X(5,:).' <= cfg.bounds.vMax);
    opti.subject_to(X(6,:).' >= -cfg.bounds.deltaMax);
    opti.subject_to(X(6,:).' <=  cfg.bounds.deltaMax);

    gamma = atan2(sin(X(3,:)-X(4,:)), cos(X(3,:)-X(4,:)));
    opti.subject_to(gamma.' >= -cfg.bounds.gammaMax);
    opti.subject_to(gamma.' <=  cfg.bounds.gammaMax);

    opti.subject_to(U(1,:).' >= -cfg.bounds.decelMax);
    opti.subject_to(U(1,:).' <=  cfg.bounds.accelMax);
    opti.subject_to(U(2,:).' >= -cfg.bounds.steerRateMax);
    opti.subject_to(U(2,:).' <=  cfg.bounds.steerRateMax);

    % Vehicle-envelope point definitions. The station offsets are used to
    % compare each body point against a nearby cross-section of the road.
    stationOffset = [ ...
        -veh.tractorRearOverhang, ...
         0, ...
         veh.wheelbase, ...
         veh.wheelbase + veh.frontOverhang, ...
         veh.hitchAheadRear + veh.trailerFrontOverhang, ...
         veh.hitchAheadRear - veh.Lfs, ...
         veh.hitchAheadRear - veh.hitchToTrailerAxle, ...
         veh.hitchAheadRear - veh.hitchToTrailerAxle - veh.trailerRearOverhang];

    pointHalfWidth = [ ...
        veh.tractorWidth/2, veh.tractorWidth/2, ...
        veh.tractorWidth/2, veh.tractorWidth/2, ...
        veh.trailerWidth/2, veh.trailerWidth/2, ...
        veh.trailerWidth/2, veh.trailerWidth/2];

    numberPoints = numel(stationOffset);
    roadRefX = zeros(numberPoints, N+1);
    roadRefY = zeros(numberPoints, N+1);
    roadRefPsi = zeros(numberPoints, N+1);

    for j = 1:numberPoints
        [roadRefX(j,:), roadRefY(j,:), roadRefPsi(j,:)] = ...
            circularRoadReference(sReference + stationOffset(j), road);
    end

    laneHalfWidth = road.laneWidth/2;
    J = 0;

    for k = 1:N
        zk = X(:,k);
        uk = U(:,k);

        switch lower(cfg.ocp.integration)
            case 'euler'
                zNext = zk + dt*kinematicTractorTrailer(zk, uk, veh);
            case 'midpoint'
                f1 = kinematicTractorTrailer(zk, uk, veh);
                zMid = zk + 0.5*dt*f1;
                fMid = kinematicTractorTrailer(zMid, uk, veh);
                zNext = zk + dt*fMid;
            otherwise
                error('Unknown integration method: %s', cfg.ocp.integration);
        end

        opti.subject_to(X(:,k+1) == zNext);
    end

    for k = 1:N+1
        points = computeVehicleKeyPoints(X(:,k), veh);

        for j = 1:numberPoints
            normal = [-sin(roadRefPsi(j,k)); cos(roadRefPsi(j,k))];
            center = [roadRefX(j,k); roadRefY(j,k)];
            lateralError = normal.'*(points(:,j)-center);
            availableHalfWidth = laneHalfWidth - pointHalfWidth(j) ...
                - cfg.bounds.roadSafetyMargin;

            if availableHalfWidth <= 0
                error('Road is too narrow for point %d and the chosen margin.', j);
            end

            opti.subject_to(lateralError >= -availableHalfWidth);
            opti.subject_to(lateralError <=  availableHalfWidth);
        end

        rearPosition = X(1:2,k);
        rearReference = [xRef(k); yRef(k)];
        rearTangent = [cos(psiRef(k)); sin(psiRef(k))];
        rearNormal = [-sin(psiRef(k)); cos(psiRef(k))];
        rearError = rearPosition - rearReference;

        eRearLat = rearNormal.'*rearError;
        eRearLong = rearTangent.'*rearError;

        frontAxle = points(:,3);
        frontNormal = [-sin(psiFrontRef(k)); cos(psiFrontRef(k))];
        eFrontLat = frontNormal.'*(frontAxle-[xFrontRef(k); yFrontRef(k)]);

        trailerAxle = points(:,7);
        trailerNormal = [-sin(psiTrailerRef(k)); cos(psiTrailerRef(k))];
        eTrailerLat = trailerNormal.'*( ...
            trailerAxle-[xTrailerAxleRef(k); yTrailerAxleRef(k)]);

        ePsiT = atan2(sin(X(3,k)-psiRef(k)), ...
                      cos(X(3,k)-psiRef(k)));
        ePsiS = atan2(sin(X(4,k)-psiTrailerRef(k)), ...
                      cos(X(4,k)-psiTrailerRef(k)));
        gammaK = atan2(sin(X(3,k)-X(4,k)), ...
                       cos(X(3,k)-X(4,k)));

        stageScale = dt;
        if k == N+1
            stageScale = 1;
        end

        J = J + stageScale*( ...
            cfg.weights.rearLateral*eRearLat^2 + ...
            cfg.weights.rearLongitudinal*eRearLong^2 + ...
            cfg.weights.frontLateral*eFrontLat^2 + ...
            cfg.weights.trailerAxleLateral*eTrailerLat^2 + ...
            cfg.weights.tractorHeading*ePsiT^2 + ...
            cfg.weights.trailerHeading*ePsiS^2 + ...
            cfg.weights.speed*(X(5,k)-cfg.ocp.vReference)^2 + ...
            cfg.weights.steering*X(6,k)^2 + ...
            cfg.weights.articulation*gammaK^2);
    end

    for k = 1:N
        J = J + dt*( ...
            cfg.weights.acceleration*U(1,k)^2 + ...
            cfg.weights.steeringRate*U(2,k)^2);
    end

    terminalError = X(:,end)-xFinal;
    J = J + cfg.weights.terminal*sumsqr(terminalError);
    opti.minimize(J);

    guess = createInitialGuess(cfg, road, sReference, dt);
    opti.set_initial(X, guess.X);
    opti.set_initial(U, guess.U);

    pluginOptions = struct('expand', cfg.solver.expand);
    solverOptions = struct( ...
        'max_iter', cfg.solver.maxIter, ...
        'tol', cfg.solver.tolerance, ...
        'acceptable_tol', cfg.solver.acceptableTolerance, ...
        'print_level', cfg.solver.printLevel);

    opti.solver('ipopt', pluginOptions, solverOptions);

    try
        solution = opti.solve();
    catch ME
        fprintf('\nCasADi/IPOPT failed to solve the problem.\n');
        try
            opti.debug.show_infeasibilities(1e-4);
        catch
            % Older CasADi releases may not expose show_infeasibilities.
        end
        rethrow(ME);
    end

    XValue = solution.value(X);
    UValue = solution.value(U);

    result.t = t;
    result.dt = dt;
    result.X = XValue;
    result.U = UValue;
    result.sReference = sReference;
    result.reference.xRear = xRef;
    result.reference.yRear = yRef;
    result.reference.psiTractor = psiRef;
    result.reference.xFrontAxle = xFrontRef;
    result.reference.yFrontAxle = yFrontRef;
    result.reference.psiFrontAxle = psiFrontRef;
    result.reference.xTrailerAxle = xTrailerAxleRef;
    result.reference.yTrailerAxle = yTrailerAxleRef;
    result.reference.psiTrailer = psiTrailerRef;
    result.objective = solution.value(J);

    try
        result.solverStats = solution.stats();
    catch
        result.solverStats = struct();
    end

    diagnostics = evaluatePlanningDiagnostics(result, cfg, road, ...
        roadRefX, roadRefY, roadRefPsi, pointHalfWidth);
end
