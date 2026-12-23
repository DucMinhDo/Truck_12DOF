function road = buildCircularRoad(roadCfg)
%BUILDCIRCULARROAD Build a straight-arc-straight road description.
%
% The entry road is aligned with the global +X direction. The circular arc
% has constant signed curvature turnDirection/radius. The exit road is
% tangent to the end of the arc.

    if roadCfg.radius <= 0
        error('Road radius must be positive.');
    end
    if roadCfg.turnAngle <= 0 || roadCfg.turnAngle >= pi
        error('turnAngle must be between 0 and pi radians.');
    end
    if ~ismember(roadCfg.turnDirection, [-1, 1])
        error('turnDirection must be +1 for left or -1 for right.');
    end
    if roadCfg.laneWidth <= 0
        error('laneWidth must be positive.');
    end

    road = roadCfg;
    road.sArcStart = road.entryLength;
    road.arcLength = road.radius*road.turnAngle;
    road.sArcEnd = road.entryLength + road.arcLength;
    road.totalLength = road.entryLength + road.arcLength + road.exitLength;
    road.curvature = road.turnDirection/road.radius;
    road.finalHeading = road.turnDirection*road.turnAngle;

    [road.arcEndX, road.arcEndY] = circularRoadReference(road.sArcEnd, road);

    sPlot = linspace(0, road.totalLength, road.plotResolution);
    [xCenter, yCenter, psiCenter] = circularRoadReference(sPlot, road);
    nx = -sin(psiCenter);
    ny =  cos(psiCenter);
    halfWidth = road.laneWidth/2;

    road.sPlot = sPlot;
    road.xCenterPlot = xCenter;
    road.yCenterPlot = yCenter;
    road.xLeftPlot = xCenter + halfWidth*nx;
    road.yLeftPlot = yCenter + halfWidth*ny;
    road.xRightPlot = xCenter - halfWidth*nx;
    road.yRightPlot = yCenter - halfWidth*ny;
end
