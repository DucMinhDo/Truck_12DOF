function plotVehicleSpeedAcceleration(result, cfg)
%PLOTVEHICLESPEEDACCELERATION Plot speed and vehicle acceleration signals.
%
% The optimized kinematic model stores:
%   X(5,:)  - tractor longitudinal speed at the shooting nodes [m/s]
%   X(6,:)  - front steering angle at the shooting nodes [rad]
%   U(1,:)  - longitudinal acceleration command on each interval [m/s^2]
%
% In addition to the optimization command, this function estimates dv/dt
% from the optimized speed trajectory and computes the signed lateral
% acceleration at the tractor rear axle as
%
%   a_y = v*r = v^2/L*tan(delta).

    X = result.X;
    U = result.U;
    t = result.t(:).';

    if size(X,1) < 6
        error('result.X must contain at least 6 states.');
    end
    if size(U,1) < 1
        error('result.U must contain the longitudinal acceleration input.');
    end
    if numel(t) ~= size(X,2)
        error('The number of time samples must equal size(result.X,2).');
    end

    v = X(5,:);
    delta = X(6,:);

    % Numerical derivative of the optimized speed trajectory. This is useful
    % for checking that the state trajectory agrees with the acceleration
    % command used by the optimizer.
    if numel(t) >= 3
        aLongFromSpeed = gradient(v, t);
    elseif numel(t) == 2
        aLongFromSpeed = repmat((v(2)-v(1))/(t(2)-t(1)), 1, 2);
    else
        aLongFromSpeed = 0;
    end

    % Signed lateral acceleration of the tractor rear axle according to the
    % kinematic bicycle relation r = v/L*tan(delta), a_y = v*r.
    aLateral = (v.^2/cfg.vehicle.wheelbase).*tan(delta);
    aTotal = hypot(aLongFromSpeed, aLateral);

    figure('Name','Vehicle speed and acceleration','Color','w');
    tiledlayout(3,1,'TileSpacing','compact','Padding','compact');

    nexttile;
    plot(t, v, 'LineWidth',1.5); hold on;
    yline(cfg.ocp.vReference, 'k--', 'Reference');
    yline(cfg.bounds.vMax, 'k:', 'v_{max}');
    yline(cfg.bounds.vMin, 'k:', 'v_{min}');
    grid on;
    xlabel('Time (s)');
    ylabel('v (m/s)');
    title('Longitudinal speed');

    nexttile;
    stairs(t(1:end-1), U(1,:), 'LineWidth',1.5); hold on;
    plot(t, aLongFromSpeed, '--', 'LineWidth',1.2);
    yline(cfg.bounds.accelMax, 'k:', 'a_{max}');
    yline(-cfg.bounds.accelMax, 'k:', '-a_{max}');
    grid on;
    xlabel('Time (s)');
    ylabel('a_x (m/s^2)');
    title('Longitudinal acceleration');
    legend('Optimization command U(1,:)','Numerical dv/dt', ...
        'Location','best');

    nexttile;
    plot(t, aLateral, 'LineWidth',1.5); hold on;
    plot(t, aTotal, '--', 'LineWidth',1.3);
    grid on;
    xlabel('Time (s)');
    ylabel('Acceleration (m/s^2)');
    title('Lateral and total acceleration at tractor rear axle');
    legend('Signed lateral acceleration a_y', ...
        'Total acceleration sqrt(a_x^2+a_y^2)', 'Location','best');
end
