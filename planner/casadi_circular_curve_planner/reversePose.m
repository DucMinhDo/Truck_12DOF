function [x,y,psi,kappa,halfWidth]=reversePose(s,r)
% Identical piecewise integration for numeric and symbolic road stations.
if isnumeric(s)
    pos=@(z) max(z,0);
else
    pos=@(z) fmax(z,0);
end
a=(pos(s-r.sArcStart)-pos(s-r.sArcEnd))/r.radius;
b=(pos(s-r.secondStart)-pos(s-r.secondEnd))/r.radius;
gap=pos(s-r.sArcEnd)-pos(s-r.secondStart);
psi=a-b;
x=s-r.entryLength-pos(s-r.sArcStart)+r.radius*(2*sin(a)-sin(psi)) ...
    +gap*cos(r.turnAngle)+pos(s-r.secondEnd);
y=r.radius*(1-2*cos(a)+cos(psi))+gap*sin(r.turnAngle);
halfWidth=r.laneWidth/2-.75*b/r.turnAngle;
if isnumeric(s)
    kappa=(double(s>=r.sArcStart & s<r.sArcEnd)-double(s>=r.secondStart & s<r.secondEnd))/r.radius;
else
    kappa=[];
end
end

