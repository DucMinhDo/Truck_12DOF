function points = computeVehicleKeyPoints(z, veh)
%COMPUTEVEHICLEKEYPOINTS Longitudinal body-envelope points.
%
% Output is a 2-by-8 matrix with columns:
%   1 tractor rear bumper
%   2 tractor rear axle
%   3 tractor front axle
%   4 tractor front bumper
%   5 trailer front face center
%   6 trailer CG
%   7 trailer axle group
%   8 trailer rear face center
%
% The function works with numeric MATLAB values and CasADi MX/SX values.

    rear = z(1:2);
    psiT = z(3);
    psiS = z(4);

    eT = [cos(psiT); sin(psiT)];
    eS = [cos(psiS); sin(psiS)];

    hitch = rear + veh.hitchAheadRear*eT;
    trailerCG = hitch - veh.Lfs*eS;
    trailerAxle = hitch - veh.hitchToTrailerAxle*eS;

    tractorRearBumper = rear - veh.tractorRearOverhang*eT;
    tractorFrontAxle = rear + veh.wheelbase*eT;
    tractorFrontBumper = rear + ...
        (veh.wheelbase + veh.frontOverhang)*eT;

    trailerFront = hitch + veh.trailerFrontOverhang*eS;
    trailerRear = trailerAxle - veh.trailerRearOverhang*eS;

    points = [tractorRearBumper, rear, tractorFrontAxle, ...
              tractorFrontBumper, trailerFront, trailerCG, ...
              trailerAxle, trailerRear];
end
