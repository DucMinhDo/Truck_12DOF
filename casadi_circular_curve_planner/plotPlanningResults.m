function plotPlanningResults(result, cfg, road)
%PLOTPLANNINGRESULTS Plot the road, optimized trajectories and OCP signals.

    X = result.X;
    U = result.U;
    t = result.t;
    veh = cfg.vehicle;
    Np = size(X,2);

    hitchPath = zeros(2,Np);
    trailerAxlePath = zeros(2,Np);
    frontAxlePath = zeros(2,Np);

    for k = 1:Np
        g = vehiclePolygonsFromState(X(:,k), veh);
        hitchPath(:,k) = g.hitch;
        trailerAxlePath(:,k) = g.trailerAxle;
        points = computeVehicleKeyPoints(X(:,k), veh);
        frontAxlePath(:,k) = points(:,3);
    end

    figure('Name','CasADi circular-curve trajectory','Color','w');
    ax = axes;
    hold(ax,'on');

    patch(ax, ...
        [road.xLeftPlot, fliplr(road.xRightPlot)], ...
        [road.yLeftPlot, fliplr(road.yRightPlot)], ...
        [0.92 0.92 0.92], 'EdgeColor','none', ...
        'HandleVisibility','off');
    plot(ax, road.xLeftPlot, road.yLeftPlot, 'k-', 'LineWidth',1.2, ...
        'HandleVisibility','off');
    plot(ax, road.xRightPlot, road.yRightPlot, 'k-', 'LineWidth',1.2, ...
        'HandleVisibility','off');
    plot(ax, road.xCenterPlot, road.yCenterPlot, 'k--', 'LineWidth',0.9, ...
        'HandleVisibility','off');

    plot(ax, X(1,:), X(2,:), 'LineWidth',1.7);
    plot(ax, frontAxlePath(1,:), frontAxlePath(2,:), '--', 'LineWidth',1.1);
    plot(ax, hitchPath(1,:), hitchPath(2,:), ':', 'LineWidth',1.2);
    plot(ax, trailerAxlePath(1,:), trailerAxlePath(2,:), '-.', 'LineWidth',1.5);

    if cfg.visual.showSnapshots
        snapshotIndex = unique(round(linspace(1, Np, ...
            min(cfg.visual.numberSnapshots,Np))));
        for k = snapshotIndex
            drawVehicleSnapshot(ax, X(:,k), veh, 0.16);
        end
    end

    axis(ax,'equal');
    grid(ax,'on');
    xlabel(ax,'X (m)');
    ylabel(ax,'Y (m)');
    title(ax,'Optimized open-loop trajectory through a circular curve');
    legend(ax, 'Tractor rear axle', 'Tractor front axle', ...
        'Fifth wheel', 'Trailer axle group', 'Location','best');

    gamma = wrapToPiLocal(X(3,:)-X(4,:));

    figure('Name','Planned states and controls','Color','w');
    tiledlayout(3,2,'TileSpacing','compact');

    nexttile;
    plot(t, X(5,:), 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel('v (m/s)');
    title('Longitudinal speed');

    nexttile;
    plot(t, X(6,:)*180/pi, 'LineWidth',1.3);
    yline(cfg.bounds.deltaMax*180/pi,'k--');
    yline(-cfg.bounds.deltaMax*180/pi,'k--');
    grid on; xlabel('Time (s)'); ylabel('\delta (deg)');
    title('Front steering angle');

    nexttile;
    plot(t, gamma*180/pi, 'LineWidth',1.3);
    yline(cfg.bounds.gammaMax*180/pi,'k--');
    yline(-cfg.bounds.gammaMax*180/pi,'k--');
    grid on; xlabel('Time (s)'); ylabel('\gamma (deg)');
    title('Articulation angle');

    nexttile;
    plot(t, X(3,:)*180/pi, 'LineWidth',1.3); hold on;
    plot(t, X(4,:)*180/pi, '--', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel('Heading (deg)');
    title('Body headings');
    legend('Tractor','Trailer','Location','best');

    nexttile;
    stairs(t(1:end-1), U(1,:), 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel('a (m/s^2)');
    title('Longitudinal acceleration command');

    nexttile;
    stairs(t(1:end-1), U(2,:)*180/pi, 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel('d\delta/dt (deg/s)');
    title('Steering-rate command');

    
end
