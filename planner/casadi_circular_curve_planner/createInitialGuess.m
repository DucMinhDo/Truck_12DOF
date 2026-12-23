function guess = createInitialGuess(cfg, road, sReference, dt)
%CREATEINITIALGUESS Construct a road-following initial guess for IPOPT.

    veh = cfg.vehicle;
    N = numel(sReference)-1;

    [xRear, yRear, psiT, kappa] = circularRoadReference(sReference, road);

    trailerStationOffset = veh.hitchAheadRear - veh.hitchToTrailerAxle;
    [~, ~, psiS] = circularRoadReference( ...
        sReference + trailerStationOffset, road);

    vGuess = cfg.ocp.vReference*ones(1, N+1);
    deltaGuess = atan(veh.wheelbase*kappa);

    X0 = [xRear; yRear; psiT; psiS; vGuess; deltaGuess];

    U0 = zeros(2, N);
    U0(2,:) = diff(deltaGuess)/dt;

    % Respect the configured steering-rate initial bound.
    rateMax = cfg.bounds.steerRateMax;
    U0(2,:) = min(max(U0(2,:), -0.95*rateMax), 0.95*rateMax);

    guess.X = X0;
    guess.U = U0;
end
