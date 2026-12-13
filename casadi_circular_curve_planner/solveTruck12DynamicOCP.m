function result=solveTruck12DynamicOCP(P,road)
% Trapezoidal direct transcription with midpoint force constraints.
import casadi.*
F=truck12DynamicsCasadi(P); N=P.N; o=Opti();
sc=[5;2;.5;.5;.5;2;50;50;repmat(10,6,1);.1;.5;.1;.5;.3]; us=[P.rateMax;P.driveMax;repmat(P.brakeMax,6,1);12000];
Z=o.variable(19,N+1); V=o.variable(9,N+1); X=diag(sc)*Z; U=diag(us)*V;
Tf=o.variable(); bound(o,road.totalLength/P.vMax,Tf,road.totalLength/P.vMin); h=Tf/N;
T=P.Tractor; S=P.Trailer; W=P.Wheel;
% Rear axle begins at road start; CG is ahead by Lr.
x0=zeros(19,1); x0(1)=P.vRef; x0(8)=-road.entryLength+T.Lr; x0(9:14)=P.vRef./[W.Rf;W.Rf;W.Rr;W.Rr;W.Rs;W.Rs];
o.subject_to(Z(:,1)==x0./sc); bound(o,P.vMin,X(1,:),P.vMax); bound(o,-P.gammaMax,X(5,:),P.gammaMax); bound(o,-P.deltaMax,X(19,:),P.deltaMax); o.subject_to(vec(X(9:14,:))>=0);
bound(o,-1,V(1,:),1); bound(o,0,V(2:8,:),1); o.subject_to(V(9,:)==0);
% Independent monotonic road station; avoids fixed time/speed profile.
q=o.variable(1,N+1); o.subject_to(q(1)==0); o.subject_to(q(end)==road.totalLength); o.subject_to(q(2:end)>=q(1:end-1));
D=cell(1,N+1); H=cell(1,N+1);
for k=1:N+1
 [D{k},H{k}]=F(X(:,k),U(:,k)); bound(o,-1,H{k}(2)/P.hyMax,1);
 [xr,yr,pr]=ref(q(k),road); psi=X(6,k); ga=X(5,k); rear=X([8,7],k)-T.Lr*[cos(psi);sin(psi)];
 e=rear-[xr;yr]; lat=-sin(pr)*e(1)+cos(pr)*e(2); lon=cos(pr)*e(1)+sin(pr)*e(2);
 bound(o,-road.laneWidth/2,lat,road.laneWidth/2); bound(o,-.5,lon,.5);
 trailer=rear+(T.Lr-T.Lw)*[cos(psi);sin(psi)]-S.Lr*[cos(psi-ga);sin(psi-ga)];
 % approximate trailer axle station, not full body envelope.
 [xs,ys,ps]=ref(q(k)-(S.Lr-T.Lr+T.Lw),road); et=trailer-[xs;ys]; slat=-sin(ps)*et(1)+cos(ps)*et(2);
 bound(o,-road.laneWidth/2,slat,road.laneWidth/2);
 if k>1
  o.subject_to(Z(:,k)-Z(:,k-1)==h*(D{k}+D{k-1})./(2*sc));
  xm=(X(:,k)+X(:,k-1))/2; um=(U(:,k)+U(:,k-1))/2; [~,hm]=F(xm,um); bound(o,-1,hm(2)/P.hyMax,1);
 end
end
% Exit rear axle and heading; no hard terminal wheel equilibrium.
[xe,ye,pe]=circularRoadReference(road.totalLength,road); o.subject_to(X([8,7],end)==[xe;ye]+T.Lr*[cos(pe);sin(pe)]); o.subject_to(X(6,end)==pe); o.subject_to(X(19,end)==0);
if P.enforceGammaTarget
 % Enforce at a fixed late-arc station index (sufficient, not necessary).
 idx=round((road.sArcStart+.8*road.arcLength)/road.totalLength*N)+1;
 o.subject_to(road.turnDirection*X(5,idx)>=P.gammaMinTarget);
end

sg=linspace(0,road.totalLength,N+1); [xx,yy,pp,kk]=circularRoadReference(sg,road); guess=repmat(x0,1,N+1); guess(6,:)=pp; guess(8,:)=xx+T.Lr*cos(pp); guess(7,:)=yy+T.Lr*sin(pp); guess(3,:)=P.vRef*kk; guess(4,:)=guess(3,:); guess(5,:)=atan((S.Lr-T.Lr+T.Lw)*kk); guess(19,:)=atan((T.Lf+T.Lr)*kk); guess(:,1)=x0;
o.set_initial(Z,guess./sc); o.set_initial(V,0); o.set_initial(q,sg); o.set_initial(Tf,road.totalLength/P.vRef);
% Regularize around the geometric guess in scaled state/control coordinates.
% This smooth objective gives a feasible dynamic trajectory while all physical
% and road constraints remain hard. Station and maneuver time stay free.
o.minimize(sumsqr(Z-guess./sc)+.1*sumsqr(V)+sumsqr((q-sg)/10)+.01*(Tf-road.totalLength/P.vRef)^2);
o.solver('ipopt',struct('expand',false),struct('max_iter',2500,'tol',1e-6,'acceptable_tol',1e-4,'hessian_approximation','exact'));
ok=false; msg=''; try sol=o.solve(); ok=true; catch ME, sol=o.debug; msg=ME.message; warning('%s',msg); end
result.maxConstraintViolation=Inf;
if ok
 gv=full(sol.value(o.g)); gl=full(sol.value(o.lbg)); gu=full(sol.value(o.ubg));
 result.maxConstraintViolation=max([0;gl-gv;gv-gu]);
 if any(~isfinite(gv)), result.maxConstraintViolation=Inf; end
end
result.X=full(sol.value(X)); result.U=full(sol.value(U)); result.t=linspace(0,full(sol.value(Tf)),N+1); result.station=full(sol.value(q)); result.solverOK=ok; result.message=msg;
result.DX=zeros(19,N+1); result.H=zeros(2,N+1); result.Fz=zeros(6,N+1); result.LTR=zeros(3,N+1); result.Hmid=zeros(2,N);
for k=1:N+1
 [d,hf,fz,ltr]=F(result.X(:,k),result.U(:,k)); result.DX(:,k)=full(d); result.H(:,k)=full(hf); result.Fz(:,k)=full(fz); result.LTR(:,k)=full(ltr);
 if k>1, [~,hf]=F(mean(result.X(:,k-1:k),2),mean(result.U(:,k-1:k),2)); result.Hmid(:,k-1)=full(hf); end
end
result.peakHy=max(abs([result.H(2,:),result.Hmid(2,:)])); result.peakGamma=max(abs(result.X(5,:)))*180/pi;
result.feasible=ok && all(isfinite([result.X(:);result.U(:);result.DX(:);result.H(:);result.Hmid(:);result.t(:)])) ...
 && all(diff(result.t)>0) && result.maxConstraintViolation<=1e-4 ...
 && isfinite(result.peakHy) && result.peakHy<=P.hyMax+1;
fprintf('Peak |Hy| = %.2f N; peak |gamma| = %.2f deg; feasible = %d\n',result.peakHy,result.peakGamma,result.feasible);
end
function [x,y,p]=ref(s,r)
import casadi.*
k=r.curvature; a=k*(s-r.sArcStart); e=s-r.sArcEnd; pe=r.finalHeading;
x=if_else(s<=r.sArcStart,s-r.entryLength,if_else(s<=r.sArcEnd,sin(a)/k,r.arcEndX+e*cos(pe)));
y=if_else(s<=r.sArcStart,0,if_else(s<=r.sArcEnd,(1-cos(a))/k,r.arcEndY+e*sin(pe)));
p=if_else(s<=r.sArcStart,0,if_else(s<=r.sArcEnd,a,pe));
end

function bound(o,lower,x,upper)
% Scalar inequalities work with older CasADi MATLAB interfaces.
o.subject_to(x(:)>=lower);
o.subject_to(x(:)<=upper);
end
