% Independent comparison. Run this file directly from MATLAB.
% The force limit applies ONLY to Proposed planning, never to the Wang inverse fit.
hyLimit = 1500;       % N
intervals = 300;
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths;
if isempty(getenv('CASADI_MATLAB_PATH')) && isfolder('F:/Apps/Casadi')
    setenv('CASADI_MATLAB_PATH','F:/Apps/Casadi');
end
setupCasadi;
P8 = paperPlannerParameters();
P8.N = intervals;
P8.batch = true;
P8.hyMax = hyLimit;
road8 = buildCircularRoad(P8.road);
wang8 = planWang(P8,road8);
% Keep the original Proposed solve, including its unbounded initialization.
P8.enforceHy = false;
seed8 = solveTruck12DynamicOCP(P8,road8);
assert(seed8.feasible,'Rejected initial plan.');
P8.initialPlan = seed8;
P8.enforceHy = true;
proposed8 = solveTruck12DynamicOCP(P8,road8);
assert(proposed8.feasible,'Rejected Proposed plan.');
% Same initialization for the inverse fit, without the Proposed force bound.
fit8 = P8;
fit8.enforceHy = false;
fit8.inversePlan = wang8;
wang8.dynamic = solveTruck12DynamicOCP(fit8,road8);
assert(wang8.dynamic.feasible,'Rejected Wang inverse solution.');
P8 = rmfield(P8,'initialPlan');
clear fit8
proposed8 = pathsAndForce(proposed8,P8);
wang8.dynamic = pathsAndForce(wang8.dynamic,P8);
wang8.rearError = vecnorm(wang8.dynamic.rear-wang8.rear);
wang8.gammaError = rad2deg(wang8.dynamic.X(5,:)-wang8.gamma);
wang8.speedError = wang8.dynamic.X(1,:)-wang8.z(5,:);
fprintf('Wang fit: rear RMS %.4f m, max %.4f m; max gamma %.4f deg; max speed %.4f m/s\n', ...
    sqrt(mean(wang8.rearError.^2)),max(wang8.rearError), ...
    max(abs(wang8.gammaError)),max(abs(wang8.speedError)));
showComparison(proposed8,wang8,road8,hyLimit);

function r = pathsAndForce(r,P)
r.rear = rearXY(r.X,P);
psi = r.X(6,:);
b = psi-r.X(5,:);
r.trailer = r.rear+(P.Tractor.Lr-P.Tractor.Lw)*[cos(psi);sin(psi)] ...
    -P.Trailer.Lr*[cos(b);sin(b)];
r.forceTime = linspace(0,r.t(end),2*P.N+1);
r.Hy = zeros(size(r.forceTime));
r.Hy(1:2:end) = r.H(2,:);
r.Hy(2:2:end) = r.Hmid(2,:);
assert(abs(max(abs(r.Hy))-r.peakHy)<1e-6);
end

function xy = rearXY(x,P)
xy = x([8 7],:)-P.Tractor.Lr*[cos(x(6,:));sin(x(6,:))];
end

function w = planWang(P,r)
% Wang et al. (2025), DOI 10.1109/TITS.2025.3573995, (1),(3),(7).
% Adapted fixed grid, forward motion, no obstacles. Same two axle-centre
% corridor, speed/steering limits and exit pose as the dynamic planner.
import casadi.*
N = P.N;
L = P.Tractor.Lf+P.Tractor.Lr;
d = P.Tractor.Lr-P.Tractor.Lw;
Ls = P.Trailer.Lr;
s = linspace(0,r.totalLength,N+1);
[x,y,h,k] = circularRoadReference(s,r);
[xs,ys,hs] = circularRoadReference(s-(Ls-d),r);
dt = r.totalLength/(P.vRef*N);
o = Opti();
z = o.variable(6,N+1); % xRear,yRear,tractor yaw,trailer yaw,v,steering
u = o.variable(2,N);   % acceleration, steering rate
a = z(3,:); b = z(4,:); v = z(5,:); delta = z(6,:);
gamma = a-b;
yaw = v.*tan(delta)/L;
% Positive d is forward of rear axle, opposite Wang's signed offset.
trailerYaw = (v.*sin(gamma)+d*yaw.*cos(gamma))/Ls;
dz = [v.*cos(a);v.*sin(a);yaw;trailerYaw];
defect = z(:,2:end)-z(:,1:end-1)-dt*[dz(:,1:N);u];
o.subject_to(defect(:)==0);
o.subject_to(z(:,1)==[x(1);y(1);0;0;P.vRef;0]);
o.subject_to(z([1 2 3 6],end)==[x(end);y(end);h(end);0]);
applyBounds(o,P.vMin,v.',P.vMax);
applyBounds(o,-P.deltaMax,delta.',P.deltaMax);
applyBounds(o,-P.gammaMax,gamma.',P.gammaMax);
applyBounds(o,-P.rateMax,u(2,:).',P.rateMax);
applyBounds(o,-1.8,u(1,:).',1.65); % config/control_para.m
tx = z(1,:)+d*cos(a)-Ls*cos(b);
ty = z(2,:)+d*sin(a)-Ls*sin(b);
et = -sin(h).*(z(1,:)-x)+cos(h).*(z(2,:)-y);
es = -sin(hs).*(tx-xs)+cos(hs).*(ty-ys);
along = cos(h).*(z(1,:)-x)+sin(h).*(z(2,:)-y);
applyBounds(o,-P.longitudinalTolerance,along.',P.longitudinalTolerance);
applyBounds(o,-r.laneWidth/2,[et es].',r.laneWidth/2);
% Normalized geometric and control costs. No force or gamma target.
o.minimize(dt*(sumsqr(et)+sumsqr(es)+sumsqr((a-h)/.2)+sumsqr((b-hs)/.2) ...
    +P.controlWeight*(sumsqr(u(1,:)/1.65)+sumsqr(u(2,:)/P.rateMax))));
o.set_initial(z,[x;y;h;hs;P.vRef*ones(size(s));atan(L*k)]);
o.set_initial(u,0);
o.solver('ipopt',struct('print_time',false),struct('print_level',0,'tol',1e-8));
sol = o.solve();
w.z = full(sol.value(z));
w.u = full(sol.value(u));
w.t = (0:N)*dt;
w.rear = w.z(1:2,:);
w.gamma = w.z(3,:)-w.z(4,:);
w.reference = [w.z([1 2 3 5],:);full(sol.value(yaw))];
assert(max(abs(full(sol.value(defect))),[],'all')<1e-6);
end

function showComparison(proposed,wang,r,limit)
figure('Name','Proposed vs Wang-based','Color','w','Position',[50 70 1250 700]);
tl = tiledlayout(2,2,'TileSpacing','compact');
a = nexttile(tl,1); hold(a,'on'); grid(a,'on');
b = nexttile(tl,3); hold(b,'on'); grid(b,'on');
m = nexttile(tl,2,[2 1]); hold(m,'on'); axis(m,'equal'); grid(m,'on');
fill(m,[r.xLeftPlot fliplr(r.xRightPlot)],[r.yLeftPlot fliplr(r.yRightPlot)], ...
    [.91 .93 .95],'EdgeColor',[.4 .45 .5],'HandleVisibility','off');
plot(m,r.xCenterPlot,r.yCenterPlot,'--','Color',[.5 .54 .58],'HandleVisibility','off');
plans = {proposed,wang.dynamic};
names = ["Proposed","Wang-based"];
colors = [0 .35 .7; .84 .29 .03];
for i = 1:2
    v = plans{i}; c = colors(i,:);
    opts = {'Color',c,'LineWidth',1.7,'DisplayName',names(i)};
    if i==2, opts = [opts {'LineStyle','--'}]; end
    plot(a,v.t,rad2deg(v.X(5,:)),opts{:});
    plot(b,v.forceTime,v.Hy/1000,opts{:});
    plot(m,v.rear(1,:),v.rear(2,:),'-','Color',c,'LineWidth',1.5, ...
        'DisplayName',names(i)+" | rear axle");
    plot(m,v.trailer(1,:),v.trailer(2,:),'--','Color',c,'LineWidth',1.4, ...
        'DisplayName',names(i)+" | trailer axle");
end
plot(m,wang.rear(1,:),wang.rear(2,:),':k','LineWidth',1.2,'DisplayName','Wang | kinematic rear');
yline(b,[-limit limit]/1000,':k','HandleVisibility','off');
ylabel(a,'Hitch angle \gamma (deg)'); ylabel(b,'Lateral hitch force H_y (kN)');
xlabel(b,'Time (s)'); linkaxes([a b],'x');
title(a,'12-DOF trajectories'); legend(a,'Location','best'); legend(b,'Location','best');
title(m,'Road and axle paths'); xlabel(m,'X (m)'); ylabel(m,'Y (m)');
legend(m,'Location','southoutside','NumColumns',2,'FontSize',9);
end

function applyBounds(o,lo,z,hi)
o.subject_to(z>=lo);
o.subject_to(z<=hi);
end
