function XY = orientedRectangle(centerX, centerY, heading, frontLength, rearLength, width)
%ORIENTEDRECTANGLE Rectangle vertices for top-view vehicle visualization.

    local = [ frontLength,  width/2; ...
              frontLength, -width/2; ...
             -rearLength,  -width/2; ...
             -rearLength,   width/2];

    R = [cos(heading), -sin(heading); ...
         sin(heading),  cos(heading)];

    XY = (R*local.').';
    XY(:,1) = XY(:,1) + centerX;
    XY(:,2) = XY(:,2) + centerY;
end
