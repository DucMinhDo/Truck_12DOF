function animateCircularTurn(result, cfg, road)
%ANIMATECIRCULARTURN Animate the optimized tractor-semitrailer maneuver.

    X = result.X;
    t = result.t;
    veh = cfg.vehicle;

    if numel(t) < 2
        error('Animation requires at least two trajectory samples.');
    end

    dt = median(diff(t));
    drawEvery = max(1, round(1/(cfg.visual.fps*dt)));
    frameIndex = 1:drawEvery:numel(t);
    if frameIndex(end) ~= numel(t)
        frameIndex(end+1) = numel(t); %#ok<AGROW>
    end

    fig = figure('Name','Animation - circular curve planning','Color','w');
    ax = axes('Parent',fig);
    hold(ax,'on');
    axis(ax,'equal');
    grid(ax,'on');
    xlabel(ax,'X (m)');
    ylabel(ax,'Y (m)');

    patch(ax, ...
        [road.xLeftPlot, fliplr(road.xRightPlot)], ...
        [road.yLeftPlot, fliplr(road.yRightPlot)], ...
        [0.92 0.92 0.92], 'EdgeColor','none');
    plot(ax, road.xLeftPlot, road.yLeftPlot, 'k-', 'LineWidth',1.1);
    plot(ax, road.xRightPlot, road.yRightPlot, 'k-', 'LineWidth',1.1);
    plot(ax, road.xCenterPlot, road.yCenterPlot, 'k--', 'LineWidth',0.8);

    g0 = vehiclePolygonsFromState(X(:,1), veh);

    hTractor = patch(ax, g0.tractorPolygon(:,1), g0.tractorPolygon(:,2), ...
        [0.20 0.55 0.88], 'FaceAlpha',0.85, 'LineWidth',1.2);
    hTrailer = patch(ax, g0.trailerPolygon(:,1), g0.trailerPolygon(:,2), ...
        [0.78 0.80 0.84], 'FaceAlpha',0.90, 'LineWidth',1.2);
    hHitch = plot(ax, g0.hitch(1), g0.hitch(2), 'ko', ...
        'MarkerFaceColor','w','MarkerSize',6,'LineWidth',1.2);

    hRearPath = plot(ax, nan, nan, 'LineWidth',1.2);
    hTrailerPath = plot(ax, nan, nan, '--', 'LineWidth',1.2);

    trailerAxleHistory = zeros(2,numel(t));
    for k = 1:numel(t)
        g = vehiclePolygonsFromState(X(:,k), veh);
        trailerAxleHistory(:,k) = g.trailerAxle;
    end

    if ~cfg.visual.followVehicle
        margin = 5;
        allX = [road.xLeftPlot, road.xRightPlot, X(1,:), trailerAxleHistory(1,:)];
        allY = [road.yLeftPlot, road.yRightPlot, X(2,:), trailerAxleHistory(2,:)];
        xlim(ax,[min(allX)-margin, max(allX)+margin]);
        ylim(ax,[min(allY)-margin, max(allY)+margin]);
    end

    for i = 1:numel(frameIndex)
        k = frameIndex(i);
        g = vehiclePolygonsFromState(X(:,k), veh);

        set(hTractor, 'XData',g.tractorPolygon(:,1), ...
                      'YData',g.tractorPolygon(:,2));
        set(hTrailer, 'XData',g.trailerPolygon(:,1), ...
                      'YData',g.trailerPolygon(:,2));
        set(hHitch, 'XData',g.hitch(1), 'YData',g.hitch(2));

        set(hRearPath, 'XData',X(1,1:k), 'YData',X(2,1:k));
        set(hTrailerPath, 'XData',trailerAxleHistory(1,1:k), ...
                          'YData',trailerAxleHistory(2,1:k));

        if cfg.visual.followVehicle
            xlim(ax, X(1,k)+[-0.45 0.55]*cfg.visual.windowLength);
            ylim(ax, X(2,k)+[-0.50 0.50]*cfg.visual.windowWidth);
        end

        gamma = wrapToPiLocal(X(3,k)-X(4,k));
        title(ax, sprintf(['t = %.2f s   v = %.2f m/s   ', ...
            '\\delta = %.2f deg   \\gamma = %.2f deg'], ...
            t(k), X(5,k), X(6,k)*180/pi, gamma*180/pi));

        drawnow limitrate;

        if cfg.visual.playbackSpeed > 0 && i < numel(frameIndex)
            frameDt = t(frameIndex(i+1))-t(k);
            pause(max(0, frameDt/cfg.visual.playbackSpeed));
        end
    end
end
