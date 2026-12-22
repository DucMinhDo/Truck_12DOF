function F=truck12DynamicsCasadi(P)
% Continuous equivalent of the supplied plant; algebraic delays removed.
import casadi.*
x=SX.sym('x',19); u=SX.sym('u',9); a=SX.sym('a',6);
T=P.Tractor; S=P.Trailer; W=P.Wheel; Q=P.Resistance; g=P.g;
v=x(1); vy=x(2); rt=x(3); rs=x(4); ga=x(5); psi=x(6);
pt=x(16); ps=x(18); phit=x(15); phis=x(17); steer=truckSteeringCalibration();
speed=fmin(abs(v),steer.speed(end));
d=steer.gain*x(19)+linearTable(speed,steer.speed,steer.bias);
c=cos(ga); s=sin(ga); cd=cos(d); sd=sin(d);
R=[W.Rf;W.Rf;W.Rr;W.Rr;W.Rs;W.Rs]; J=[W.Jf;W.Jf;W.Jr;W.Jr;W.Js;W.Js];
nt=[W.n_f;W.n_f;W.n_r;W.n_r;W.n_s;W.n_s]; rr=[Q.c_rr_f;Q.c_rr_f;Q.c_rr_r;Q.c_rr_r;Q.c_rr_s;Q.c_rr_s];
Td=u(2); Tb=u(3:8); Ma=u(9); Fa=0.5*P.Aero.rho_a*P.Aero.C_D*P.Aero.A_a*v^2;
clip=@(z,l,h) fmin(fmax(z,l),h);
Fs=S.M*g*S.Lc/S.Lr; Fh=S.M*g-Fs; Ff=(T.M*g*T.Lr+Fh*(T.Lr-T.Lw))/(T.Lf+T.Lr); Fr=T.M*g+Fh-Ff;
axhat=(Td/W.Rf-(Tb(1)+Tb(2))/W.Rf-(Tb(3)+Tb(4))/W.Rr-(Tb(5)+Tb(6))/W.Rs-Fa-Q.c_rr_f*Ff-Q.c_rr_r*Fr-Q.c_rr_s*Fs)/(T.M+S.M);
Ft=Ff+Fr; Ff=clip(Ff-T.M*T.h*axhat/(T.Lf+T.Lr),.02*Ft,.98*Ft); Fr=Ft-Ff;
eta=T.Kf/(T.Kf+T.Kr); df=clip((T.Kf*phit+T.Cf*pt-eta*Ma)/T.Tf,-Ff/2,Ff/2); dr=clip((T.Kr*phit+T.Cr*pt-(1-eta)*Ma)/T.Tr,-Fr/2,Fr/2); ds=clip((S.Ks*phis+S.Cs*ps)/S.Ts,-Fs/2,Fs/2);
Fz=[Ff/2+df;Ff/2-df;Fr/2+dr;Fr/2-dr;Fs/2+ds;Fs/2-ds];
vf=[v-T.Tf*rt/2;v+T.Tf*rt/2]; yf=vy+T.Lf*rt; vh=c*v-s*(vy-T.Lw*rt); yh=s*v+c*(vy-T.Lw*rt)-S.Lr*rs;
Vx=[cd*vf+sd*yf;v-T.Tr*rt/2;v+T.Tr*rt/2;vh-S.Ts*rs/2;vh+S.Ts*rs/2]; Vy=[-sd*vf+cd*yf;vy-T.Lr*rt;vy-T.Lr*rt;yh;yh];
fa=@(z) linearTable(z,P.tire.Fz,P.tire.Qalpha);
fk=@(z) linearTable(z,P.tire.Fz,P.tire.Qdelta);
fm=@(z) linearTable(z,P.hitchAngle,P.hitchMoment);
Fx=SX.zeros(6,1); Fy=SX.zeros(6,1); FxT=SX.zeros(6,1);
for i=1:6
 z=clip(Fz(i)/nt(i),min(P.tire.Fz),max(P.tire.Fz)); Cx=nt(i)*fk(z)/.025; Ca=nt(i)*fa(z)/(pi/180);
 k=clip((R(i)*x(8+i)-Vx(i))/(abs(Vx(i))+P.eps_v),-.95,5); al=-atan2(Vy(i),abs(Vx(i))+P.eps_v); den=fmax(1+k,.05);
 Dx=Cx*k; Dy=Ca*tan(al); lam=P.mu*Fz(i)*den/(2*sqrt(Dx^2+Dy^2+1e-16)); ph=if_else(lam<1,lam*(2-lam),1);
 fx=Dx*ph/den; fy=Dy*ph/den; cap=fmin(1,P.mu*Fz(i)/sqrt(fx^2+fy^2+1e-16));
 FxT(i)=cap*fx; Fy(i)=cap*fy; Fx(i)=FxT(i)+if_else(abs(Vx(i))>=1e-4,-(rr(i)+Q.c_rr_v*abs(Vx(i)))*Fz(i)*sign(Vx(i)),0);
end
% Wheel reaction uses the tire force before rolling resistance (see library).
fxb=[cd*Fx(1:2)-sd*Fy(1:2);Fx(3:4)]; fyb=[sd*Fx(1:2)+cd*Fy(1:2);Fy(3:4)];
Fxt=sum1(fxb)-Fa; Fyt=sum1(fyb); Mzt=T.Lf*sum1(fyb(1:2))-T.Lr*sum1(fyb(3:4))+T.Tf/2*(fxb(2)-fxb(1))+T.Tr/2*(fxb(4)-fxb(3));
Fxs=sum1(Fx(5:6)); Fys=sum1(Fy(5:6)); Mzs=-S.La*Fys+S.Ts/2*(Fx(6)-Fx(5));
% Unknown accelerations [dvx dvy drt drs dpt dps]. Solve six linear equations.
ax=a(1)-rt*vy+T.Lw*rt^2+S.Lc*rs^2*c-S.Lc*a(4)*s;
ay=a(2)+rt*v-T.Lw*a(3)-S.Lc*rs^2*s-S.Lc*a(4)*c;
Hx=c*Fxs+s*Fys-S.M*ax-S.m_s*S.h_s*(-ps*rs*c+a(6)*s);
Hy=-s*Fxs+c*Fys-S.M*ay-S.m_s*S.h_s*(ps*rs*s+a(6)*c);
ays=s*a(1)+c*a(2)-T.Lw*c*a(3)-S.Lc*a(4)+rt*(c*v-s*vy)+s*T.Lw*rt^2;
Mw=fm((phit-phis)*180/pi);
e=[T.M*(a(1)-rt*vy)-Fxt-Hx-T.m_s*T.h_t*pt*rt;
 T.M*(a(2)+rt*v)-Fyt-Hy+T.m_s*T.h_t*a(5);
 T.I_zt*a(3)-Mzt+T.L_wt*Hy-T.I_xzt*a(5);
 S.I_zs*a(4)-Mzs+S.L_cs*(s*Hx+c*Hy)-S.I_xzs*a(6);
 T.Ixx*a(5)-T.I_xzt*a(3)+T.m_s*T.h_t*(a(2)+rt*v)-T.m_s*T.h_t*g*sin(phit)+T.Kroll*phit+T.Croll*pt+Mw-Ma;
 S.I_xxs*a(6)-S.I_xzs*a(4)+S.m_s*S.h_s*ays-S.m_s*S.h_s*g*sin(phis)+S.Kroll*phis+S.Croll*ps-Mw];
A=jacobian(e,a); acc=solve(A,-substitute(e,a,SX.zeros(6,1))); H=substitute([Hx;Hy],a,acc);
dw=([Td/2;Td/2;0;0;0;0]-Tb-R.*FxT)./J;
dx=[acc(1:4);rt-rs;rt;v*sin(psi)+vy*cos(psi);v*cos(psi)-vy*sin(psi);dw;pt;acc(5);ps;acc(6);u(1)];
F=Function('truck12',{x,u},{dx,H,Fz,[2*df/Ff;2*dr/Fr;2*ds/Fs]});
end

function y=linearTable(x,grid,values)
% Piecewise linear interpolation, including linear endpoint extrapolation.
% An explicit SX expression avoids MX interpolants and nested linear solves
% in every derivative evaluation of the direct transcription.
import casadi.*
y=values(1)+(x-grid(1))*(values(2)-values(1))/(grid(2)-grid(1));
for k=2:numel(grid)-1
 segment=values(k)+(x-grid(k))*(values(k+1)-values(k))/(grid(k+1)-grid(k));
 y=if_else(x>=grid(k),segment,y);
end
end
