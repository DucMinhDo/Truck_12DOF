function angleWrapped = wrapToPiLocal(angle)
%WRAPTOPILOCAL Wrap numeric angles to [-pi, pi] without Mapping Toolbox.
    angleWrapped = atan2(sin(angle), cos(angle));
end
