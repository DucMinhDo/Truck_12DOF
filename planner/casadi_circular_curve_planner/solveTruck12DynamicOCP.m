function result = solveTruck12DynamicOCP(P,road)
%SOLVETRUCK12DYNAMICOCP Plan a bend with trapezoidal vehicle dynamics.
% Both cases evaluate Hy at nodes and interval centres for diagnostics.
import casadi.*
assert(P.mu > 0 && P.hyMax > 0,'Friction and force scale must be positive.');
model = truck12DynamicsCasadi(P);
opti = Opti();
v = decisionVariables(opti,P);
nominal = nominalTrajectory(P,road);
addBoundaryAndVehicleLimits(opti,v,nominal.x(:,1),P,road);
if isfield(P,'batch') && P.batch
    v=paperTranscription(opti,v,model,P,road,nominal.q);
else
    addTranscription(opti,v,model,P,road);
end
setObjectiveAndGuess(opti,v,nominal,P,road);
result = solveAndValidate(opti,v,model,P);
result.steeringCalibration = truckSteeringCalibration();
fprintf('Peak |Hy| = %.2f N; peak |gamma| = %.2f deg; feasible = %d\n', ...
    result.peakHy,result.peakGamma,result.feasible);
end

function v = decisionVariables(opti,P)
v.Z = opti.variable(19,P.N+1);
v.V = opti.variable(9,P.N+1);
v.tf = opti.variable();
v.q = opti.variable(1,P.N+1);
inputScale = [P.rateMax; P.driveMax; repmat(P.brakeMax,6,1); P.rollScale];
v.inputScale = inputScale;
v.X = diag(P.stateScale)*v.Z;
v.U = diag(inputScale)*v.V;
end

function nominal = nominalTrajectory(P,road)
T = P.Tractor;
W = P.Wheel;
x0 = zeros(19,1);
x0(1) = P.vRef;
x0(8) = -road.entryLength + T.Lr;
x0(9:14) = P.vRef./repelem([W.Rf; W.Rr; W.Rs],2);
nominal.q = linspace(0,road.totalLength,P.N+1);
[x,y,psi,kappa] = circularRoadReference(nominal.q,road);
guess = repmat(x0,1,P.N+1);
guess(6,:) = psi;
guess(8,:) = x + T.Lr*cos(psi);
guess(7,:) = y + T.Lr*sin(psi);
guess(3,:) = P.vRef*kappa;
guess(4,:) = guess(3,:);
guess(5,:) = atan((P.Trailer.Lr-T.Lr+T.Lw)*kappa);
guess(19,:) = atan((T.Lf+T.Lr)*kappa);
guess(:,1) = x0;
nominal.x = guess;
end

function addBoundaryAndVehicleLimits(o,v,x0,P,road)
o.subject_to(v.tf >= 0);
o.subject_to(v.Z(:,1) == x0./P.stateScale);
bound(o,P.vMin,v.X(1,:),P.vMax);
bound(o,-P.gammaMax,v.X(5,:),P.gammaMax);
bound(o,-P.deltaMax,v.X(19,:),P.deltaMax);
wheels = v.X(9:14,:);
o.subject_to(wheels(:) >= 0);
bound(o,-1,v.V(1,:),1);
bound(o,0,v.V(2:8,:),1);
o.subject_to(v.V(9,:) == 0);
o.subject_to(v.q(1) == 0);
o.subject_to(v.q(end) == road.totalLength);
o.subject_to(v.q(2:end) >= v.q(1:end-1));
[x,y,psi] = circularRoadReference(road.totalLength,road);
o.subject_to(v.X([8,7],end) == [x;y]+P.Tractor.Lr*[cos(psi);sin(psi)]);
o.subject_to(v.X(6,end) == psi);
o.subject_to(v.X(19,end) == 0);
if P.enforceGammaTarget
    idx = round((road.sArcStart+.8*road.arcLength)/road.totalLength*P.N)+1;
    o.subject_to(road.turnDirection*v.X(5,idx) >= P.gammaMinTarget);
end
end

function addTranscription(o,v,model,P,road)
h = v.tf/P.N;
for k = 1:P.N+1
    [dx,H] = model(v.X(:,k),v.U(:,k));
    addHitchForceConstraint(o,H,P);
    addRoadConstraints(o,v.X(:,k),v.q(k),P,road);
    if k > 1
        o.subject_to(v.Z(:,k)-v.Z(:,k-1) == h*(dx+dxPrev)./(2*P.stateScale));
        % Evaluate the nonlinear reaction at the mean state and input.
        xm = (v.X(:,k)+v.X(:,k-1))/2;
        um = (v.U(:,k)+v.U(:,k-1))/2;
        [~,Hmid] = model(xm,um);
        addHitchForceConstraint(o,Hmid,P);
    end
    dxPrev = dx;
end
end

function addHitchForceConstraint(o,H,P)
if P.enforceHy
    bound(o,-1,H(2)/P.hyMax,1);
end
end

function addRoadConstraints(o,x,q,P,road)
T = P.Tractor;
S = P.Trailer;
heading = [cos(x(6)); sin(x(6))];
rear = x([8;7],1)-T.Lr*heading;
[xr,yr,psi] = roadPose(q,road);
e = rear-[xr;yr];
halfWidth = road.laneWidth/2;
bound(o,-halfWidth,-sin(psi)*e(1)+cos(psi)*e(2),halfWidth);
tol = P.longitudinalTolerance;
bound(o,-tol,cos(psi)*e(1)+sin(psi)*e(2),tol);
trailerYaw = x(6)-x(5);
trailer = rear+(T.Lr-T.Lw)*heading-S.Lr*[cos(trailerYaw);sin(trailerYaw)];
[xs,ys,ps] = roadPose(q-(S.Lr-T.Lr+T.Lw),road);
e = trailer-[xs;ys];
bound(o,-halfWidth,-sin(ps)*e(1)+cos(ps)*e(2),halfWidth);
end

function setObjectiveAndGuess(o,v,nominal,P,road)
import casadi.*
z0 = nominal.x./P.stateScale;
o.set_initial(v.Z,z0);
o.set_initial(v.V,0);
o.set_initial(v.q,nominal.q);
o.set_initial(v.tf,road.totalLength/P.vRef);
% A paired constrained run may start from its unbounded solution.
if isfield(P,'initialPlan')
    prev = P.initialPlan;
    o.set_initial(v.Z,prev.X./P.stateScale);
    o.set_initial(v.V,prev.U./v.inputScale);
    o.set_initial(v.q,prev.station);
    o.set_initial(v.tf,prev.t(end));
end
% Optional inverse dynamics: fit the prescribed motion on its own time grid.
% No feedback, force cost or force inequality in this mode.
if isfield(P,'inversePlan')
    w = P.inversePlan;
    assert(~P.enforceHy && numel(w.t)==P.N+1 && w.t(1)==0 ...
        && max(abs(diff(w.t)-w.t(end)/P.N))<1e-10);
    o.subject_to(v.tf==w.t(end));
    o.set_initial(v.tf,w.t(end));
    psi = v.X(6,:);
    rear = v.X([8 7],:)-P.Tractor.Lr*[cos(psi);sin(psi)];
    % Residual scales: 10 cm, 0.05 m/s and 0.02 rad on both body headings.
    err = [(rear-w.rear)/.10; (v.X(1,:)-w.z(5,:))/.05; ...
           (psi-w.z(3,:))/.02; (psi-v.X(5,:)-w.z(4,:))/.02];
    o.minimize(sumsqr(err) + P.controlWeight*sumsqr(v.V) ...
        + sumsqr((v.q-nominal.q)/P.stationScale));
    return
end
target = z0;
if isfield(P,'gammaRef')
    validateattributes(P.gammaRef,{'double'},{'size',[1 P.N+1],'real','finite'});
    target(5,:) = P.gammaRef/P.stateScale(5);
end
o.minimize(sumsqr(v.Z-target) + P.controlWeight*sumsqr(v.V) ...
    + sumsqr((v.q-nominal.q)/P.stationScale));
end

function r = solveAndValidate(o,v,model,P)
solver = P.solver;
opts = struct('max_iter',solver.maxIter,'tol',solver.tolerance, ...
    'acceptable_tol',solver.acceptableTolerance,'hessian_approximation','exact');
o.solver('ipopt',struct('expand',false),opts);
r.solverOK = false;
r.message = '';
r.maxConstraintViolation = Inf;
timer = tic;
try
    sol = o.solve();
    r.solverOK = true;
catch ME
    sol = o.debug;
    r.message = ME.message;
    warning('truck:SolverFailure','%s',r.message);
end
r.solveSeconds = toc(timer);
r.iterations = NaN;
if r.solverOK
    stats = sol.stats();
    if isfield(stats,'iter_count')
        r.iterations = stats.iter_count;
    end
    g = full(sol.value(o.g));
    if all(isfinite(g))
        r.maxConstraintViolation = max([0;full(sol.value(o.lbg))-g;g-full(sol.value(o.ubg))]);
    end
end
r.X = full(sol.value(v.X));
r.U = full(sol.value(v.U));
r.t = linspace(0,full(sol.value(v.tf)),P.N+1);
r.station = full(sol.value(v.q));
if isfield(v,'qs'), r.trailerStation=full(sol.value(v.qs)); end
r = sampleReactions(r,model,P);
r.enforceHy = P.enforceHy;
forceOK = ~P.enforceHy || r.peakHy <= P.hyMax + P.exportHyTolerance;
samples = [r.X(:);r.U(:);r.DX(:);r.H(:);r.Hmid(:);r.t(:);r.station(:)];
r.feasible = r.solverOK && all(isfinite(samples)) && all(diff(r.t)>0) ...
    && r.maxConstraintViolation <= solver.debugTolerance && forceOK;
end

function r = sampleReactions(r,model,P)
N=P.N;
if isfield(P,'batch') && P.batch
    [dx,H,Fz,LTR]=model(r.X,r.U);
    [~,Hm]=model((r.X(:,2:end)+r.X(:,1:end-1))/2,(r.U(:,2:end)+r.U(:,1:end-1))/2);
    r.DX=full(dx); r.H=full(H); r.Fz=full(Fz); r.LTR=full(LTR); r.Hmid=full(Hm);
    r.peakHy=max(abs([r.H(2,:) r.Hmid(2,:)]));
    r.peakGamma=rad2deg(max(abs(r.X(5,:))));
    return
end
r.DX = zeros(19,N+1);
r.H = zeros(2,N+1);
r.Fz = zeros(6,N+1);
r.LTR = zeros(3,N+1);
r.Hmid = zeros(2,N);
for k = 1:N+1
    [dx,H,Fz,LTR] = model(r.X(:,k),r.U(:,k));
    r.DX(:,k) = full(dx);
    r.H(:,k) = full(H);
    r.Fz(:,k) = full(Fz);
    r.LTR(:,k) = full(LTR);
    if k > 1
        [~,Hmid] = model(mean(r.X(:,k-1:k),2),mean(r.U(:,k-1:k),2));
        r.Hmid(:,k-1) = full(Hmid);
    end
end
r.peakHy = max(abs([r.H(2,:),r.Hmid(2,:)]));
r.peakGamma = rad2deg(max(abs(r.X(5,:))));
end

function [x,y,p] = roadPose(s,r)
% Symbolic counterpart of circularRoadReference for variable stations.
import casadi.*
k = r.curvature;
a = k*(s-r.sArcStart);
e = s-r.sArcEnd;
pe = r.finalHeading;
x = if_else(s<=r.sArcStart,s-r.entryLength,if_else(s<=r.sArcEnd,sin(a)/k,r.arcEndX+e*cos(pe)));
y = if_else(s<=r.sArcStart,0,if_else(s<=r.sArcEnd,(1-cos(a))/k,r.arcEndY+e*sin(pe)));
p = if_else(s<=r.sArcStart,0,if_else(s<=r.sArcEnd,a,pe));
end

function bound(o,lower,x,upper)
o.subject_to(x(:)>=lower);
o.subject_to(x(:)<=upper);
end

function v=paperTranscription(o,v,model,P,r,q0)
% Stack the same node and midpoint constraints to reduce MATLAB/MEX calls.
X=v.X; U=v.U;
[dx,H]=model(X,U);
[~,Hm]=model((X(:,1:end-1)+X(:,2:end))/2,(U(:,1:end-1)+U(:,2:end))/2);
dz=v.Z(:,2:end)-v.Z(:,1:end-1);
rhs=(v.tf/(2*P.N))*diag(1./P.stateScale)*(dx(:,2:end)+dx(:,1:end-1));
o.subject_to(dz(:)==rhs(:));
if P.enforceHy
    bound(o,-1,[H(2,:) Hm(2,:)]/P.hyMax,1);
end
T=P.Tractor; S=P.Trailer;
rear=X([8 7],:)-T.Lr*[cos(X(6,:));sin(X(6,:))];
a=X(6,:)-X(5,:);
semi=X([8 7],:)-T.Lw*[cos(X(6,:));sin(X(6,:))]-S.Lr*[cos(a);sin(a)];
D=S.Lr-T.Lr+T.Lw;
if isfield(r,'secondStart')
    v.qs=o.variable(1,P.N+1);
    o.set_initial(v.qs,q0-D);
    bound(o,-3,v.qs-v.q+D,3);
    [x,y,p,~,w]=reversePose(v.q,r);
    [xs,ys,ps,~,ws]=reversePose(v.qs,r);
    o.subject_to(cos(ps).*(semi(1,:)-xs)+sin(ps).*(semi(2,:)-ys)==0);
else
    [x,y,p]=roadPose(v.q,r);
    [xs,ys,ps]=roadPose(v.q-D,r);
    w=r.laneWidth/2; ws=w;
end
tol=P.longitudinalTolerance;
bound(o,-tol,cos(p).*(rear(1,:)-x)+sin(p).*(rear(2,:)-y),tol);
bound(o,-1,(-sin(p).*(rear(1,:)-x)+cos(p).*(rear(2,:)-y))./w,1);
bound(o,-1,(-sin(ps).*(semi(1,:)-xs)+cos(ps).*(semi(2,:)-ys))./ws,1);
end
