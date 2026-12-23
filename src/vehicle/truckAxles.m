function [rear,semi] = truckAxles(X,geometry)
%TRUCKAXLES Coordinates [X,Y] from rows of 18-state vehicle samples.
psi = X(:,6);
trailerYaw = psi-X(:,5);
heading = [cos(psi) sin(psi)];
rear = X(:,[8 7])-geometry(1)*heading;
semi = X(:,[8 7])-geometry(2)*heading-geometry(3)*[cos(trailerYaw) sin(trailerYaw)];
end
