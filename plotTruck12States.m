function figures = plotTruck12States(plan)
%PLOTTRUCK12STATES Plot saved 12DOF results without CasADi or optimization.
% Road/vehicle views follow casadi_circular_curve_planner's plotting style.
% Coordinates are X=state(8), Y=state(7); trailer heading=psi_t-gamma.
% Returns figure handles for optional exportgraphics calls.
    arguments
        plan (1,1) struct
    end
    t = plan.t(:).';
    X = plan.X;
    validateattributes(t, {'numeric'}, {'vector','finite','increasing','nonempty'});
    validateattributes(X, {'numeric'}, {'size',[19 numel(t)],'finite'});
    validateattributes(plan.U, {'numeric'}, {'size',[8 numel(t)],'finite'});
    validateattributes(plan.dX, {'numeric'}, {'size',[19 numel(t)],'finite'});
    validateattributes(plan.hitch, {'numeric'}, {'size',[2 numel(t)],'finite'});
    cfg = plan.cfg;
    figures = gobjects(1,4);
    figures(1) = plotRoadAndVehicle(plan);
    figures(2) = plotSignals(plan, t, cfg);
    figures(3) = plotAcceleration(plan, t);
    figures(4) = plotStateOverview(plan, t);
    drawnow;
end

function fig = plotRoadAndVehicle(plan)
    cfg = plan.cfg;
    r = cfg.road;
    transitionLength = 0;
    if isfield(r, 'transitionLength')
        transitionLength = r.transitionLength;
    end
    roadLength = r.entryLength + r.radius*r.turnAngle + transitionLength + r.exitLength;
    stations = linspace(0, roadLength, 1000);
    [center, heading] = truck12RoadReference(stations, cfg);
    normal = [-sin(heading); cos(heading)];
    left = center + r.laneWidth/2*normal;
    right = center - r.laneWidth/2*normal;
    count = numel(plan.t);
    rear = zeros(2,count);
    front = zeros(2,count);
    hitch = zeros(2,count);
    trailer = zeros(2,count);
    for k = 1:count
        points = truck12VehiclePoints(plan.X(:,k), cfg);
        rear(:,k) = points(:,2);
        front(:,k) = points(:,3);
        trailer(:,k) = points(:,7);
        yaw = plan.X(6,k);
        hitch(:,k) = plan.X([8 7],k) - cfg.parameters.Tractor.Lw*[cos(yaw);sin(yaw)];
    end
    fig = newFigure('Truck 12DOF - circular-curve trajectory');
    ax = axes('Parent',fig);
    hold(ax,'on');
    patch(ax, [left(1,:) fliplr(right(1,:))], [left(2,:) fliplr(right(2,:))], ...
        [0.92 0.92 0.92], 'EdgeColor','none','HandleVisibility','off');
    plot(ax,left(1,:),left(2,:),'k-','HandleVisibility','off');
    plot(ax,right(1,:),right(2,:),'k-','HandleVisibility','off');
    plot(ax,center(1,:),center(2,:),'k--','HandleVisibility','off');
    plot(ax,rear(1,:),rear(2,:),'LineWidth',1.7,'DisplayName','Tractor rear axle');
    plot(ax,front(1,:),front(2,:),'--','LineWidth',1.2,'DisplayName','Tractor front axle');
    plot(ax,hitch(1,:),hitch(2,:),':','LineWidth',1.4,'DisplayName','Fifth wheel');
    plot(ax,trailer(1,:),trailer(2,:),'-.','LineWidth',1.5,'DisplayName','Trailer axle group');
    snapshots = unique(round(linspace(1,count,min(12,count))));
    for k = snapshots
        [~, corners] = truck12VehiclePoints(plan.X(:,k), cfg);
        % Front/rear body stations on each side, consistent with OCP geometry.
        tractorPolygon = corners(:,[1 4 12 9]);
        trailerPolygon = corners(:,[5 8 16 13]);
        patch(ax,tractorPolygon(1,:),tractorPolygon(2,:),[0.20 0.55 0.88], ...
            'FaceAlpha',0.16,'EdgeColor',[0.15 0.15 0.15],'HandleVisibility','off');
        patch(ax,trailerPolygon(1,:),trailerPolygon(2,:),[0.78 0.80 0.84], ...
            'FaceAlpha',0.16,'EdgeColor',[0.25 0.25 0.25],'HandleVisibility','off');
        plot(ax,hitch(1,k),hitch(2,k),'ko','MarkerFaceColor','w', ...
            'MarkerSize',3,'HandleVisibility','off');
    end
    plot(ax,rear(1,1),rear(2,1),'go','MarkerFaceColor','g','DisplayName','Start');
    plot(ax,rear(1,end),rear(2,end),'rs','MarkerFaceColor','r','DisplayName','Finish');
    axis(ax,'equal');
    grid(ax,'on');
    xlabel(ax,'X (m)');
    ylabel(ax,'Y (m)');
    title(ax,'Optimized open-loop trajectory (full 12DOF)');
    if cfg.hyOnly
        subtitle(ax,'Road envelope shown for context; road bounds disabled in OCP');
    end
    legend(ax,'Location','best');
end

function fig = plotSignals(plan, t, cfg)
    X = plan.X;
    U = plan.U;
    deg = 180/pi;
    fig = newFigure('Truck 12DOF - planned states and controls');
    layout = tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
    ax = signalTile(layout,t,X(1,:),'Longitudinal speed','v_x (m/s)',{'Tractor'});
    yline(ax,cfg.vReference,'k--','Reference','HandleVisibility','off');
    if ~cfg.hyOnly
        yline(ax,cfg.vMin,'k:','v_{min}','HandleVisibility','off');
        yline(ax,cfg.vMax,'k:','v_{max}','HandleVisibility','off');
    end
    ax = signalTile(layout,t,X(19,:)*deg,'Front steering angle','\delta (deg)',{'Steering'});
    if ~cfg.hyOnly, symmetricBounds(ax,cfg.deltaMax*deg); end
    ax = signalTile(layout,t,X(5,:)*deg,'Articulation angle','\gamma (deg)',{'Tractor - trailer'});
    if ~cfg.hyOnly, symmetricBounds(ax,cfg.gammaMax*deg); end
    signalTile(layout,t,[X(6,:); X(6,:)-X(5,:)]*deg, ...
        'Body headings','Heading (deg)',{'Tractor','Trailer'});
    signalTile(layout,t,U(2:8,:)/1000,'Drive and brake torques','Torque (kN m)', ...
        {'Drive (total front axle)','Brake fL','Brake fR','Brake rL','Brake rR','Brake sL','Brake sR'});
    % OCP controls are piecewise linear at N+1 nodes, not interval constants.
    ax = signalTile(layout,t,U(1,:)*deg,'Steering-rate command','d\delta/dt (deg/s)',{'Steering rate'});
    if ~cfg.hyOnly, symmetricBounds(ax,cfg.steerRateMax*deg); end
    signalTile(layout,t,X([15 17],:)*deg,'Body roll angles','Roll (deg)',{'Tractor','Trailer'});
    ax = signalTile(layout,t,plan.hitch(2,:)/1000, ...
        'Lateral fifth-wheel force (tractor frame)','H_y (kN)',{'Nodes'});
    if isfield(plan,'hitchMid')
        hold(ax,'on');
        plot(ax,(t(1:end-1)+t(2:end))/2,plan.hitchMid(2,:)/1000,'.', ...
            'DisplayName','Midpoints');
        legend(ax,'Location','best');
    end
    symmetricBounds(ax,cfg.hyMax/1000);
    xlabel(layout,'Time (s)');
end

function fig = plotAcceleration(plan, t)
    X = plan.X;
    dX = plan.dX;
    % Inertial acceleration resolved in the rotating tractor body frame.
    % These include sideslip dynamics, unlike the kinematic v^2*tan(delta)/L.
    axBody = dX(1,:) - X(3,:).*X(2,:);
    ayBody = dX(2,:) + X(3,:).*X(1,:);
    fig = newFigure('Truck 12DOF - vehicle speed and acceleration');
    layout = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
    signalTile(layout,t,[X(1,:);hypot(X(1,:),X(2,:))], ...
        'Speed at tractor CG','Speed (m/s)',{'Longitudinal v_x','Planar speed'});
    signalTile(layout,t,[axBody;dX(1,:)],'Longitudinal acceleration at tractor CG', ...
        'Acceleration (m/s^2)',{'a_x = dv_x/dt - r_t v_y','dv_x/dt'});
    signalTile(layout,t,[ayBody;hypot(axBody,ayBody)], ...
        'Lateral and total planar acceleration at tractor CG', ...
        'Acceleration (m/s^2)',{'a_y = dv_y/dt + r_t v_x','Total planar acceleration'});
    xlabel(layout,'Time (s)');
end

function fig = plotStateOverview(plan, t)
    groups = {[1 2], [7 8], [3 4], 6, 5, 19, [15 17], [16 18], 9:14};
    titles = {'Body velocity','Global position','Yaw rate','Tractor heading', ...
        'Articulation','Steering','Roll angle','Roll rate','Wheel speed'};
    units = {'m/s','m','rad/s','rad','rad','rad','rad','rad/s','rad/s'};
    fig = newFigure('Truck 12DOF - all optimized states');
    layout = tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
    for k = 1:numel(groups)
        rows = groups{k};
        ax = signalTile(layout,t,plan.X(rows,:),titles{k},units{k},plan.stateNames(rows));
        legend(ax,'Interpreter','none','Location','best');
    end
    xlabel(layout,'Time (s)');
end

function fig = newFigure(name)
    fig = figure('Name',name,'NumberTitle','off','Color','w');
end

function ax = signalTile(layout, t, data, caption, units, labels)
    ax = nexttile(layout);
    plot(ax,t,data.','LineWidth',1.3);
    title(ax,caption);
    ylabel(ax,units);
    grid(ax,'on');
    legend(ax,labels,'Location','best');
end

function symmetricBounds(ax, limit)
    yline(ax,limit,'k--','Limit','HandleVisibility','off');
    yline(ax,-limit,'k--','HandleVisibility','off');
end
