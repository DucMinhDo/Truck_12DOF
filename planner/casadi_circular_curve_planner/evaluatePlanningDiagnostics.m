function diagnostics = evaluatePlanningDiagnostics(result, cfg, road, roadRefX, roadRefY, roadRefPsi, pointHalfWidth)
%EVALUATEPLANNINGDIAGNOSTICS Compute numerical constraint-utilization metrics.

    X = result.X;
    veh = cfg.vehicle;
    Np = size(X,2);
    numberPoints = size(roadRefX,1);

    maxUsage = 0;
    for k = 1:Np
        points = computeVehicleKeyPoints(X(:,k), veh);
        for j = 1:numberPoints
            normal = [-sin(roadRefPsi(j,k)); cos(roadRefPsi(j,k))];
            center = [roadRefX(j,k); roadRefY(j,k)];
            eLat = normal.'*(points(:,j)-center);
            available = road.laneWidth/2 - pointHalfWidth(j) ...
                - cfg.bounds.roadSafetyMargin;
            maxUsage = max(maxUsage, abs(eLat)/available);
        end
    end

    gamma = wrapToPiLocal(X(3,:)-X(4,:));

    diagnostics.objective = result.objective;
    diagnostics.maxSteeringDeg = max(abs(X(6,:)))*180/pi;
    diagnostics.maxArticulationDeg = max(abs(gamma))*180/pi;
    diagnostics.minSpeed = min(X(5,:));
    diagnostics.maxSpeed = max(X(5,:));
    diagnostics.maxRoadUsageRatio = maxUsage;

    diagnostics.returnStatus = 'unknown';
    if isfield(result.solverStats, 'return_status')
        diagnostics.returnStatus = result.solverStats.return_status;
    elseif isfield(result.solverStats, 'unified_return_status')
        diagnostics.returnStatus = result.solverStats.unified_return_status;
    end
end
