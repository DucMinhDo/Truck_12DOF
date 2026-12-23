function [v,ax,Y,dY,psi,rt,kappa] = severe_dlc_reference(t,speed_case,mu,dlc)
%#codegen
if nargin < 4 || isempty(dlc)
    % Legacy callers without a scenario configuration.
    laneShift=3.5; Lchange=42; Lgap=12; Tacc=5; Tsettle=0.8;
    vStart=12; vLevels=[13 14.5 16 17.5];
else
    laneShift=dlc.laneShift; Lchange=dlc.Lchange; Lgap=dlc.Lgap;
    Tacc=dlc.Tacc; Tsettle=dlc.Tsettle;
    vStart=dlc.vStart; vLevels=dlc.vLevels;
end
icase=min(max(round(speed_case),1),numel(vLevels));
vRequested=vLevels(icase);

% The closed-loop tracking test is invalid when tire friction is exceeded.
% For 7th-order lateral profile, maximum |d2(shape)/du2| = 7.513189.
kappaBound=laneShift/(Lchange*Lchange)*7.513189 / ...
    sqrt(1.0-(2.1875*laneShift/Lchange)^2);
vFric=sqrt(0.94*max(mu,0.20)*9.81/max(kappaBound,1.0e-6));
vCurve=min(vRequested,vFric);

if t<=0.0
    v=vStart;
    ax=0.0;
elseif t<Tacc
    u=t/Tacc;
    z=u*u*u*(10.0+u*(-15.0+6.0*u));
    zp=30.0*u*u*(1.0-u)*(1.0-u)/Tacc;
    v=vStart+(vCurve-vStart)*z;
    ax=(vCurve-vStart)*zp;
else
    v=vCurve;
    ax=0.0;
end

s=max(t-(Tacc+Tsettle),0.0)*vCurve;

[sh1,dsh1,ddsh1]=severe_dlc_shape(s/Lchange);
[sh2,dsh2,ddsh2]=severe_dlc_shape((s-Lchange-Lgap)/Lchange);

Y=laneShift*(sh1-sh2);
Ys=laneShift*(dsh1-dsh2)/Lchange;
Yss=laneShift*(ddsh1-ddsh2)/(Lchange*Lchange);
Ys=max(min(Ys,0.95),-0.95);
psi=asin(Ys);
dY=v*Ys;
kappa=Yss/sqrt(max(1.0-Ys*Ys,0.05));
rt=v*kappa;
end