function dz = kinematicTractorTrailer(z, u, veh)
%KINEMATICTRACTORTRAILER Off-axle-hitch kinematic model.
%
% State:
%   z = [xRear; yRear; psiTractor; psiTrailer; v; delta]
% where xRear/yRear are the tractor rear-axle coordinates.
%
% Control:
%   u = [longitudinalAcceleration; steeringRate]
%
% The fifth wheel is veh.hitchAheadRear metres ahead of the rear axle. The
% trailer yaw-rate equation is obtained from the no-lateral-slip condition
% at the trailer axle group.

    xRear = z(1); %#ok<NASGU>
    yRear = z(2); %#ok<NASGU>
    psiT = z(3);
    psiS = z(4);
    v = z(5);
    delta = z(6);

    accel = u(1);
    deltaRate = u(2);

    psiTDot = v/veh.wheelbase*tan(delta);
    gamma = psiT - psiS;

    psiSDot = (v*sin(gamma) + ...
               veh.hitchAheadRear*psiTDot*cos(gamma)) ...
               /veh.hitchToTrailerAxle;

    dz = [v*cos(psiT); ...
          v*sin(psiT); ...
          psiTDot; ...
          psiSDot; ...
          accel; ...
          deltaRate];
end
