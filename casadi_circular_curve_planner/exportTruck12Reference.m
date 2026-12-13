function [ref12, referenceInfo] = exportTruck12Reference(result,cfg,Sim,mu_road)
% Export the existing controller's 12-channel reference at OCP nodes.
% Planner velocity is at tractor rear axle; plant position is tractor CG.
validateattributes(mu_road,{'numeric'},{'scalar','real','finite','positive'});
t = result.t(:); Z = result.X; U = result.U; v = Z(5,:); d = Z(6,:);
assert(size(Z,1)==6 && size(Z,2)==numel(t) && isequal(size(U),[2,numel(t)-1]));
assert(all(isfinite([Z(:);U(:);t])) && all(diff(t)>0),'Invalid OCP trajectory.');
assert(abs(Sim.Ini_V-v(1))<1e-5 && abs(Sim.Ini_vy)<1e-5 && ...
    abs(Sim.Ini_rt)<1e-5 && abs(Sim.Ini_gamma)<1e-5 && abs(Sim.Ini_rs)<1e-5, ...
    'Planner assumes straight initial motion, zero lateral velocity, yaw rates and articulation.');
% Shift and rotate entire planned pose to actual initial tractor CG pose.
psi = Z(3,:) - Z(3,1) + Sim.Ini_Yaw;
psiS = Z(4,:) - Z(3,1) + Sim.Ini_Yaw;
q = Sim.Ini_Yaw-Z(3,1); R = [cos(q),-sin(q);sin(q),cos(q)];
rear = R*(Z(1:2,:)-Z(1:2,1));
L = cfg.vehicle.wheelbase; b = cfg.vehicle.Lrt;
h = cfg.vehicle.hitchAheadRear; ls = cfg.vehicle.hitchToTrailerAxle;
cg = rear + b*[cos(psi)-cos(psi(1));sin(psi)-sin(psi(1))] + [Sim.Ini_X;Sim.Ini_Y];
% Node controls: average adjacent intervals, one-sided at endpoints.
A = [U(:,1),0.5*(U(:,1:end-1)+U(:,2:end)),U(:,end)];
a = A(1,:); dd = A(2,:);
kappa = tan(d)/L; rt = v.*kappa;
drt = a.*kappa + v.*dd./(L*cos(d).^2);
gamma = atan2(sin(psi-psiS),cos(psi-psiS));
rs = (v.*sin(gamma)+h*rt.*cos(gamma))/ls;
gd = rt-rs;
drs = (a.*sin(gamma)+v.*cos(gamma).*gd+h*drt.*cos(gamma)-h*rt.*sin(gamma).*gd)/ls;
dY = v.*sin(psi)+b*rt.*cos(psi);
D = [v;a;cg(2,:);dY;psi;rt;drt;gamma;rs;drs;kappa;mu_road*ones(size(v))].';
assert(all(isfinite(D(:))),'Nonfinite ref12.');
ref12 = timeseries(D,t,'Name','ref12');
referenceInfo.Xcg = cg(1,:).'; referenceInfo.Ycg = cg(2,:).';
referenceInfo.psiTrailer = psiS(:); referenceInfo.delta = d(:);
referenceInfo.vyKinematic = (b*rt).';
end
