function model = truck12FullDynamics(p, mu)
%TRUCK12FULLDYNAMICS Continuous coupled version of Truck12DOF_Model.slx.
% Retains all 12 physical DOFs (body longitudinal/lateral, two yaw, two roll,
% six wheel rotations), represented by the plant's 18 states plus steering.
% x = [vx vy rt rs gamma psi_t Y X wfL wfR wrL wrR wsL wsR ...
%      phi_t pt phi_s ps delta]'.
% u = [deltaRate Td Tb_fL Tb_fR Tb_rL Tb_rR Tb_sL Tb_sR]'.
% Td drives FRONT wheels equally, exactly as wired in the supplied plant.
% Ma is zero (no active roll actuator in the planner).
% Numerical Unit Delays / hitch load relaxation are replaced by simultaneous
% force/acceleration balance, not treated as additional physical DOFs.
% Outputs: f(x,u), h(x,u)=[Hx;Hy], aux=[Fz(6);FxWheel(6);FyWheel(6);Mw].
    import casadi.*
    t = p.Tractor; s = p.Trailer; w = p.Wheel; r = p.Resistance;
    x = SX.sym('x',19); u = SX.sym('u',8);
    vx=x(1); vy=x(2); rt=x(3); rs=x(4); gamma=x(5);
    pt=x(16); ps=x(18); delta=x(19);
    cg=cos(gamma); sg=sin(gamma); cd=cos(delta); sd=sin(delta);
    Td=u(2); Tb=u(3:8);
    Fa=0.5*p.Aero.rho_a*p.Aero.C_D*p.Aero.A_a*vx*abs(vx) ...
        + p.Aero.c_vloss*vx;
    Mw=linearTable((x(15)-x(17))*180/pi, ...
        p.Hitch_roll_angle_deg,p.Hitch_roll_moment_Nm,false);

    % load_model (Ma=0), including its existing load clipping.
    Fzs0=s.M*p.g*s.Lc/s.Lr; Fh0=s.M*p.g-Fzs0;
    Fzf0=(t.M*p.g*t.Lr+Fh0*(t.Lr-t.Lw))/(t.Lf+t.Lr);
    Fzr0=t.M*p.g+Fh0-Fzf0;
    Frr0=r.c_rr_f*Fzf0+r.c_rr_r*Fzr0+r.c_rr_s*Fzs0;
    axhat=(Td/w.Rf-sum(Tb(1:2))/w.Rf-sum(Tb(3:4))/w.Rr ...
        -sum(Tb(5:6))/w.Rs-Fa-Frr0)/(t.M+s.M);
    Fzt=Fzf0+Fzr0;
    Fzf=clip(Fzf0-t.M*t.h*axhat/(t.Lf+t.Lr),0.02*Fzt,0.98*Fzt);
    Fzr=Fzt-Fzf;
    df=clip((t.Kf*x(15)+t.Cf*pt)/t.Tf,-Fzf/2,Fzf/2);
    dr=clip((t.Kr*x(15)+t.Cr*pt)/t.Tr,-Fzr/2,Fzr/2);
    ds=clip((s.Ks*x(17)+s.Cs*ps)/s.Ts,-Fzs0/2,Fzs0/2);
    Fz=[Fzf/2+df;Fzf/2-df;Fzr/2+dr;Fzr/2-dr;Fzs0/2+ds;Fzs0/2-ds];

    % Wheel-frame velocities, preserving the front steering transformation.
    vxf=[vx-t.Tf*rt/2;vx+t.Tf*rt/2]; vyf=vy+t.Lf*rt;
    vhxs=cg*vx-sg*(vy-t.Lw*rt);
    vhys=sg*vx+cg*(vy-t.Lw*rt);
    Vx=[cd*vxf+sd*vyf;vx-t.Tr*rt/2;vx+t.Tr*rt/2; ...
        vhxs-s.Ts*rs/2;vhxs+s.Ts*rs/2];
    Vy=[-sd*vxf+cd*vyf;vy-t.Lr*rt;vy-t.Lr*rt; ...
        vhys-s.Lr*rs;vhys-s.Lr*rs];
    R=[w.Rf;w.Rf;w.Rr;w.Rr;w.Rs;w.Rs];
    I=[w.Jf;w.Jf;w.Jr;w.Jr;w.Js;w.Js];
    nt=[w.n_f;w.n_f;w.n_r;w.n_r;w.n_s;w.n_s];
    crr=[r.c_rr_f;r.c_rr_f;r.c_rr_r;r.c_rr_r;r.c_rr_s;r.c_rr_s];
    Fx=SX.zeros(6,1); Fy=SX.zeros(6,1); Frr=SX.zeros(6,1);
    for j=1:6
        slip=clip((R(j)*x(8+j)-Vx(j))/(abs(Vx(j))+p.eps_v),-0.95,5);
        alpha=-atan2(Vy(j),abs(Vx(j))+p.eps_v);
        loadOne=fmax(Fz(j),0)/nt(j);
        Cx=nt(j)*linearTable(loadOne,p.tire.Fz,p.tire.Qdelta,true)/0.025;
        Ca=nt(j)*linearTable(loadOne,p.tire.Fz,p.tire.Qalpha,true)/(pi/180);
        d=fmax(1+slip,0.05); Dx=Cx*slip; Dy=Ca*tan(alpha);
        % Put the floor INSIDE sqrt to keep derivatives finite at zero slip.
        D=sqrt(fmax(Dx^2+Dy^2,1e-16));
        lambda=mu*fmax(Fz(j),0)*d/(2*D);
        Phi=if_else(lambda<1,lambda*(2-lambda),1);
        fx=Dx*Phi/d; fy=Dy*Phi/d;
        scale=fmin(1,mu*fmax(Fz(j),0)/sqrt(fmax(fx^2+fy^2,1e-16)));
        Fx(j)=scale*fx; Fy(j)=scale*fy;
        Frr(j)=if_else(abs(Vx(j))>=1e-4, ...
            -(crr(j)+r.c_rr_v*abs(Vx(j)))*Fz(j)*sign(Vx(j)),0);
    end
    % Wheel spin sees Dugoff Fx only; the body sees Fx + rolling resistance.
    % This distinction follows Single Wheel Model wiring in the library.
    Fxb=Fx+Frr; Fyb=Fy;
    Fxb(1:2)=cd*(Fx(1:2)+Frr(1:2))-sd*Fy(1:2);
    Fyb(1:2)=sd*(Fx(1:2)+Frr(1:2))+cd*Fy(1:2);
    Fxt=sum(Fxb(1:4))-Fa; Fyt=sum(Fyb(1:4));
    Mzt=t.Lf*sum(Fyb(1:2))-t.Lr*sum(Fyb(3:4)) ...
        +t.Tf/2*(Fxb(2)-Fxb(1))+t.Tr/2*(Fxb(4)-Fxb(3));
    Fxs=sum(Fxb(5:6)); Fys=sum(Fyb(5:6));
    Mzs=-s.La*Fys+s.Ts/2*(Fxb(6)-Fxb(5));

    % Six coupled accelerations and two hitch reactions. The residual is
    % linear in a at fixed x,u; solve this 8x8 system symbolically once.
    a=SX.sym('a',8);
    dvx=a(1); dvy=a(2); drt=a(3); drs=a(4); dpt=a(5); dps=a(6);
    Hx=a(7); Hy=a(8);
    axs=dvx-rt*vy+t.Lw*rt^2+s.Lc*rs^2*cg-s.Lc*drs*sg;
    ays=dvy+rt*vx-t.Lw*drt-s.Lc*rs^2*sg-s.Lc*drs*cg;
    ctx=s.m_s*s.h_s*(-ps*rs*cg+dps*sg);
    cty=s.m_s*s.h_s*(ps*rs*sg+dps*cg);
    aysBody=sg*dvx+cg*dvy-t.Lw*cg*drt-s.Lc*drs ...
        +rt*(cg*vx-sg*vy)+sg*t.Lw*rt^2;
    % Assign scalar balances individually. In a bracket concatenation,
    % whitespace followed by unary '-' can start another column in MATLAB.
    residual=SX.zeros(8,1);
    residual(1)=t.M*(dvx-rt*vy)-Fxt-Hx-t.m_s*t.h_t*pt*rt;
    residual(2)=t.M*(dvy+rt*vx)-Fyt-Hy+t.m_s*t.h_t*dpt;
    residual(3)=t.I_zt*drt-Mzt+t.L_wt*Hy-t.I_xzt*dpt;
    residual(4)=s.I_zs*drs-Mzs+s.L_cs*(sg*Hx+cg*Hy)-s.I_xzs*dps;
    residual(5)=t.Ixx*dpt-t.I_xzt*drt+t.m_s*t.h_t*(dvy+rt*vx) ...
        -t.m_s*t.h_t*p.g*sin(x(15))+t.Kroll*x(15)+t.Croll*pt+Mw;
    residual(6)=s.I_xxs*dps-s.I_xzs*drs+s.m_s*s.h_s*aysBody ...
        -s.m_s*s.h_s*p.g*sin(x(17))+s.Kroll*x(17)+s.Croll*ps-Mw;
    residual(7)=Hx-(cg*Fxs+sg*Fys-s.M*axs-ctx);
    residual(8)=Hy-(-sg*Fxs+cg*Fys-s.M*ays-cty);
    A=jacobian(residual,a);
    b=substitute(residual,a,SX.zeros(8,1));
    acc=solve(A,-b);
    drive=[Td/2;Td/2;0;0;0;0];
    dw=(drive-Tb-R.*Fx)./I;
    f=[acc(1:4);rt-rs;rt;vx*sin(x(6))+vy*cos(x(6)); ...
       vx*cos(x(6))-vy*sin(x(6));dw;pt;acc(5);ps;acc(6);u(1)];
    model.f=Function('truck12_f',{x,u},{f});
    model.h=Function('truck12_hitch',{x,u},{acc(7:8)});
    model.aux=Function('truck12_aux',{x,u},{[Fz;Fx;Fy;Mw]});
end

function y=clip(x,lo,hi)
    y=fmin(fmax(x,lo),hi);
end

function y=linearTable(x,grid,values,clampEnds)
% Piecewise-linear interpolation; hitch table uses linear extrapolation.
    if clampEnds
        x=clip(x,grid(1),grid(end));
    end
    n=numel(grid);
    y=values(n-1)+(values(n)-values(n-1))/(grid(n)-grid(n-1))*(x-grid(n-1));
    for k=n-2:-1:1
        segment=values(k)+(values(k+1)-values(k))/(grid(k+1)-grid(k))*(x-grid(k));
        y=if_else(x<grid(k+1),segment,y);
    end
end
