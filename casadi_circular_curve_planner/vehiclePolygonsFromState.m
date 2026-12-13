function geometry = vehiclePolygonsFromState(z, veh)
%VEHICLEPOLYGONSFROMSTATE Compute tractor/trailer polygons and key points.

    rear = z(1:2);
    psiT = z(3);
    psiS = z(4);

    eT = [cos(psiT); sin(psiT)];
    eS = [cos(psiS); sin(psiS)];

    tractorCG = rear + veh.Lrt*eT;
    hitch = rear + veh.hitchAheadRear*eT;
    trailerCG = hitch - veh.Lfs*eS;
    trailerAxle = hitch - veh.hitchToTrailerAxle*eS;

    tractorFront = veh.Lft + veh.frontOverhang;
    tractorRear = veh.Lrt + veh.tractorRearOverhang;
    trailerFront = veh.Lfs + veh.trailerFrontOverhang;
    trailerRear = veh.Lrs + veh.trailerRearOverhang;

    geometry.tractorPolygon = orientedRectangle( ...
        tractorCG(1), tractorCG(2), psiT, ...
        tractorFront, tractorRear, veh.tractorWidth);

    geometry.trailerPolygon = orientedRectangle( ...
        trailerCG(1), trailerCG(2), psiS, ...
        trailerFront, trailerRear, veh.trailerWidth);

    geometry.rearAxle = rear;
    geometry.tractorCG = tractorCG;
    geometry.hitch = hitch;
    geometry.trailerCG = trailerCG;
    geometry.trailerAxle = trailerAxle;
end
