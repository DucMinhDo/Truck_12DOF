function [xy, psi, kappa] = truck12RoadReference(station, cfg)
%TRUCK12ROADREFERENCE Straight/arc/straight, aligned with the plant start pose.
% Station refers to the tractor REAR axle, not the plant CG coordinates.
    s=station(:).'; r=cfg.road; p=cfg.parameters;
    curvature=r.turnDirection/r.radius;
    arcLength=r.radius*r.turnAngle;
    local=zeros(2,numel(s)); psi=zeros(size(s)); kappa=zeros(size(s));
    if isfield(r,'transitionLength') && r.transitionLength>0
        [local,psi,kappa]=transitionRoad(s,r,curvature,arcLength);
    else
        for k=1:numel(s)
            if s(k)<=r.entryLength
                local(:,k)=[s(k);0];
            elseif s(k)<=r.entryLength+arcLength
                ell=s(k)-r.entryLength;
                psi(k)=curvature*ell;
                local(:,k)=[r.entryLength+sin(psi(k))/curvature; ...
                    (1-cos(psi(k)))/curvature];
                kappa(k)=curvature;
            else
                yaw=curvature*arcLength;
                ell=s(k)-r.entryLength-arcLength;
                local(:,k)=[r.entryLength+sin(yaw)/curvature; ...
                    (1-cos(yaw))/curvature]+ell*[cos(yaw);sin(yaw)];
                psi(k)=yaw;
            end
        end
    end
    yaw0=p.Sim.Ini_Yaw;
    rotation=[cos(yaw0),-sin(yaw0);sin(yaw0),cos(yaw0)];
    rear0=[p.Sim.Ini_X;p.Sim.Ini_Y]-p.Tractor.Lr*rotation(:,1);
    xy=rotation*(local-[r.startMargin;0])+rear0;
    psi=psi+yaw0;
end

function [xy,yaw,kappa]=transitionRoad(s,r,c,arcLength)
    % Curvature ramps linearly from zero to c, stays constant, then returns
    % to zero. Each ramp contributes half its length to the heading change.
    L=r.transitionLength;
    ell=s-r.entryLength;
    a=min(L,max(0,ell));
    b=min(arcLength-L,max(0,ell-L));
    d=min(L,max(0,ell-arcLength));
    theta=c*L/2;
    turn=c*arcLength;
    z=r.entryLength+min(0,ell)+spiral(a,c,L) ...
        +exp(1i*theta).*expm1(1i*c*b)/(1i*c) ...
        +exp(1i*turn).*conj(spiral(L,c,L)-spiral(L-d,c,L)) ...
        +max(0,ell-arcLength-L).*exp(1i*turn);
    xy=[real(z);imag(z)];
    yaw=c*(a.^2/(2*L)+b+d-d.^2/(2*L));
    kappa=c*(a-d)/L;
end

function z=spiral(s,c,L)
    % Five-point Gauss-Legendre quadrature on [0,s] for the entry clothoid.
    nodes=[0.046910077030668;0.230765344947158;0.5;0.769234655052842;0.953089922969332];
    weights=[0.118463442528095,0.239314335249683,0.284444444444444,0.239314335249683,0.118463442528095];
    z=s.*(weights*exp(1i*c/(2*L)*(nodes*s).^2));
end
