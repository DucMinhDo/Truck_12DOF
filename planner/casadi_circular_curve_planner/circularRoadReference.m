function [x, y, psi, kappa] = circularRoadReference(s, road)
%CIRCULARROADREFERENCE Evaluate centerline position, heading and curvature.
%
% Values below s = 0 and above totalLength are extrapolated along the entry
% and exit tangents. This is useful for checking the long trailer body near
% the beginning and end of the planned maneuver.

    if isfield(road,'secondStart')
        [x,y,psi,kappa]=reversePose(s,road);
        return
    end
    originalSize = size(s);
    s = s(:);

    x = zeros(size(s));
    y = zeros(size(s));
    psi = zeros(size(s));
    kappa = zeros(size(s));

    k = road.curvature;

    for i = 1:numel(s)
        si = s(i);

        if si <= road.sArcStart
            x(i) = si - road.entryLength;
            y(i) = 0;
            psi(i) = 0;
            kappa(i) = 0;

        elseif si <= road.sArcEnd
            ell = si - road.sArcStart;
            psi(i) = k*ell;
            x(i) = sin(k*ell)/k;
            y(i) = (1-cos(k*ell))/k;
            kappa(i) = k;

        else
            ellExit = si - road.sArcEnd;
            xArcEnd = sin(k*road.arcLength)/k;
            yArcEnd = (1-cos(k*road.arcLength))/k;
            psiEnd = k*road.arcLength;

            x(i) = xArcEnd + ellExit*cos(psiEnd);
            y(i) = yArcEnd + ellExit*sin(psiEnd);
            psi(i) = psiEnd;
            kappa(i) = 0;
        end
    end

    x = reshape(x, originalSize);
    y = reshape(y, originalSize);
    psi = reshape(psi, originalSize);
    kappa = reshape(kappa, originalSize);
end
