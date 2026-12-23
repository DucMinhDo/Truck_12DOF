
function [h, dh, ddh] = severe_dlc_shape(z)
%#codegen
% C3 smooth transition between 0 and 1.

q = min(max(z,0.0),1.0);

h = 35*q^4 - 84*q^5 + 70*q^6 - 20*q^7;

if z <= 0.0 || z >= 1.0
    dh = 0.0;
    ddh = 0.0;
else
    dh = 140*q^3 - 420*q^4 ...
       + 420*q^5 - 140*q^6;

    ddh = 420*q^2 - 1680*q^3 ...
        + 2100*q^4 - 840*q^5;
end
end
