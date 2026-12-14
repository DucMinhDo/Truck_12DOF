function gamma=severe_dlc_gamma(t,speed_case,mu,dlc)
%#codegen
if nargin < 4, dlc=[]; end
% Deterministic 1.2 s causal smoothing of geometric fifth-wheel angle.
% Avoid relying on the Unit Delay sample time for the new scenario.
Lh=1.444869792;  % tractor CG to fifth wheel [m]
Ls=8.500;        % hitch to trailer axle [m]
weightSum=0.0;
angleSum=0.0;
for j=0:12
    tau=0.10*j;
    [~,~,~,~,~,~,kap]=severe_dlc_reference(t-tau,speed_case,mu,dlc);
    u=Lh*kap;
    ss=sqrt(1.0+u*u);
    ga=atan(u)+asin(max(-0.98,min(0.98,Ls*kap/ss)));
    ga=max(-0.35,min(0.35,ga));
    w=exp(-tau/0.45);
    angleSum=angleSum+w*ga;
    weightSum=weightSum+w;
end
gamma=angleSum/max(weightSum,1.0e-9);
end
