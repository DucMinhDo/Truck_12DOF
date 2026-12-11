function plan = planTruck12Circular(T_end, mu_road, options)
%PLANTRUCK12CIRCULAR Offline full-12DOF OCP for scenario_id=12.
% RK4 multiple shooting, with node and midpoint constraints.
% No tire-utilization, rollover/LTR, or lateral-acceleration OCP bounds.
% Tire friction saturation remains part of the supplied plant physics.
    if nargin<3, options=struct(); end
    validateattributes(T_end,{'numeric'},{'scalar','real','finite','positive'});
    validateattributes(mu_road,{'numeric'},{'scalar','real','finite','nonnegative'});
    if isfield(options,'parameters'), p=options.parameters;
    else, p=truck12PlannerParameters(); end
    cfg=mergeOptions(truck12PlannerDefaults(T_end,p),options);
    if ~isempty(cfg.casadiPath), addpath(cfg.casadiPath); end
    if isempty(which('casadi.Opti'))
        error('Truck12Planner:Casadi','Add CasADi to path or set Ctrl.Planner12.casadiPath.');
    end
    validateConfig(cfg);
    r=cfg.road;
    if isempty(r.exitLength)
        r.exitLength=max(r.minimumExitLength, ...
            cfg.vReference*T_end+r.startMargin+r.endMargin ...
            -r.entryLength-r.radius*r.turnAngle-r.transitionLength);
    end
    cfg.road=r;
    s0=r.startMargin;
    sf=r.entryLength+r.radius*r.turnAngle+r.transitionLength+r.exitLength-r.endMargin;
    if sf<=s0, error('Truck12Planner:Road','Road end must follow its start.'); end
    if ~cfg.hyOnly && (sf-s0)/T_end>cfg.vMax
        error('Truck12Planner:Horizon','Horizon is too short for this road and vMax.');
    end
    import casadi.*
    model=truck12FullDynamics(p,mu_road);
    N=cfg.N; dt=T_end/N; time=linspace(0,T_end,N+1);
    stations=linspace(s0,sf,N+1);
    x0=initialState(p.Sim,cfg.initialDelta);
    [reference,yaw]=truck12RoadReference(sf,cfg);
    finalCG=reference+p.Tractor.Lr*[cos(yaw);sin(yaw)];
    % Hard terminal targets only; no redundant terminal quadratic penalty.
    terminalIndices=[1 5 6 7 8 19];
    terminalValues=[cfg.vReference;0;yaw;finalCG(2);finalCG(1);0];
    % Dimensionless decision variables improve conditioning of wheel speeds,
    % global position, steering and physical torques in one NLP.
    scaleX=[10;2;0.5;0.5;0.5;1;50;50;repmat(30,6,1);0.1;0.5;0.1;0.5;0.5];
    scaleU=[cfg.steerRateMax;cfg.driveMax;repmat(cfg.brakeMax,6,1)];
    opti=Opti();
    Xn=opti.variable(19,N+1); Mn=opti.variable(19,N); Un=opti.variable(8,N+1);
    X=repmat(scaleX,1,N+1).*Xn;
    M=repmat(scaleX,1,N).*Mn;
    U=repmat(scaleU,1,N+1).*Un;
    opti.subject_to(Xn(:,1)==x0./scaleX);
    opti.subject_to(Xn(terminalIndices,end)==terminalValues./scaleX(terminalIndices));
    fNodes=model.f.map(N+1); hNodes=model.h.map(N+1);
    F=fNodes(X,U);
    H=hNodes(X,U);
    Um=(U(:,1:N)+U(:,2:N+1))/2;
    fMid=model.f.map(N); hMid=model.h.map(N);
    Fm=fMid(M,Um);
    Hm=hMid(M,Um);
    % Shoot each half interval independently so the constrained midpoint is
    % an RK4 solution point. Controls vary linearly between the end nodes.
    nSub=max(1,ceil((dt/2)/cfg.rk4MaxStep));
    h=dt/(2*nSub);
    startX=SX.sym('startX',19);
    startU=SX.sym('startU',8);
    endU=SX.sym('endU',8);
    halfU=(startU+endU)/2;
    k1=model.f(startX,startU);
    k2=model.f(startX+h/2*k1,halfU);
    k3=model.f(startX+h/2*k2,halfU);
    k4=model.f(startX+h*k3,endU);
    substep=Function('rk4_substep',{startX,startU,endU}, ...
        {startX+h/6*(k1+2*k2+2*k3+k4)});
    xStart=MX.sym('xStart',19);
    uStart=MX.sym('uStart',8);
    uEnd=MX.sym('uEnd',8);
    xNext=xStart;
    for j=1:nSub
        xNext=substep(xNext,uStart+(j-1)/nSub*(uEnd-uStart),uStart+j/nSub*(uEnd-uStart));
    end
    step=Function('rk4_half_step',{xStart,uStart,uEnd},{xNext});
    steps=step.map(2*N);
    predicted=steps([X(:,1:N),M],[U(:,1:N),Um],[Um,U(:,2:end)]);
    defects=([M,X(:,2:end)]-predicted)./repmat(scaleX,1,2*N);
    opti.subject_to(defects(:)==0);
    constrainStates(opti,X,H,cfg);
    constrainStates(opti,M,Hm,cfg);
    if ~cfg.hyOnly
        opti.subject_to(Un(1,:).' >= -1);
        opti.subject_to(Un(1,:).' <= 1);
        opti.subject_to(reshape(Un(2:8,:),7*(N+1),1)>=0);
        opti.subject_to(reshape(Un(2:8,:),7*(N+1),1)<=1);
    end
    % Piecewise-linear controls: endpoint bounds also bound their midpoints.
    J=0;
    for k=1:N
        L0=stageCostAndRoad(opti,X(:,k),U(:,k),stations(k),cfg,true);
        Lm=stageCostAndRoad(opti,M(:,k),Um(:,k),(stations(k)+stations(k+1))/2,cfg,true);
        L1=stageCostAndRoad(opti,X(:,k+1),U(:,k+1),stations(k+1),cfg,k==N);
        J=J+dt/6*(L0+4*Lm+L1);
        J=J+cfg.weights.torqueRate/dt*sumsqr(Un(2:8,k+1)-Un(2:8,k));
    end
    opti.minimize(J);
    guess=initialGuess(stations,cfg);
    guess(:,1)=x0;
    guess(terminalIndices,end)=terminalValues;
    guessMid=initialGuess((stations(1:N)+stations(2:N+1))/2,cfg);
    ug=zeros(8,N+1);
    ug(1,1:N)=diff(guess(19,:))/dt;
    ug(1,end)=ug(1,end-1);
    ug(1,:)=min(max(ug(1,:),-cfg.steerRateMax),cfg.steerRateMax);
    drag=0.5*p.Aero.rho_a*p.Aero.C_D*p.Aero.A_a*cfg.vReference^2 ...
        +p.Aero.c_vloss*cfg.vReference;
    rollingLoss=(p.Resistance.c_rr_f+p.Resistance.c_rr_v*cfg.vReference) ...
        *(p.Tractor.M+p.Trailer.M)*p.g;
    ug(2,:)=min(cfg.driveMax,(drag+rollingLoss)*p.Wheel.Rf);
    opti.set_initial(Xn,guess./scaleX);
    opti.set_initial(Mn,guessMid./scaleX);
    opti.set_initial(Un,ug./repmat(scaleU,1,N+1));
    solverOptions=struct('expand',false);
    if nSub>1
        % Use the curvature of the tracking cost as a Hessian approximation.
        % IPOPT still evaluates the exact RK4 defects and their Jacobians.
        sigma=MX.sym('objectiveMultiplier');
        lambda=MX.sym('constraintMultipliers',opti.ng);
        % Damp Newton steps in weakly weighted, normalized state directions.
        curvature=hessian(J,opti.x)+0.02*DM.eye(opti.nx);
        solverOptions.hess_lag=Function('tracking_hessian', ...
            {opti.x,opti.p,sigma,lambda},{triu(sigma*curvature)});
    end
    opti.solver('ipopt',solverOptions, ...
        struct('max_iter',cfg.solver.maxIter,'tol',cfg.solver.tolerance, ...
        'acceptable_tol',cfg.solver.acceptableTolerance,'print_level',cfg.solver.printLevel));
    fprintf('Scenario 12: full dynamics, %d intervals, |Hy| <= %.0f N.\n',N,cfg.hyMax);
    try
        sol=opti.solve();
    catch ME
        fprintf('Scenario 12 OCP failed; no reference has been exported.\n');
        try, opti.debug.show_infeasibilities(1e-4); catch, end
        rethrow(ME);
    end
    plan.t=time; plan.X=sol.value(X); plan.U=sol.value(U);
    plan.Xmid=sol.value(M); plan.dX=sol.value(F);
    plan.dXmid=sol.value(Fm);
    plan.hitch=sol.value(H); plan.hitchMid=sol.value(Hm);
    plan.objective=sol.value(J); plan.solverStats=sol.stats();
    plan.cfg=cfg; plan.mu=mu_road; plan.scenario_id=12;
    plan.modelDescription='Full 12DOF continuous coupled dynamics, RK4 multiple shooting';
    plan.stateNames={'vx','vy','rt','rs','gamma','psi_t','Y','X', ...
        'wfL','wfR','wrL','wrR','wsL','wsR','phi_t','pt','phi_s','ps','delta'};
    plan.controlNames={'deltaRate','Td','Tb_fL','Tb_fR','Tb_rL','Tb_rR','Tb_sL','Tb_sR'};
end

function constrainStates(opti,X,H,cfg)
    opti.subject_to(H(2,:).'/cfg.hyMax >= -1);
    opti.subject_to(H(2,:).'/cfg.hyMax <= 1);
    if cfg.hyOnly, return; end
    opti.subject_to(X(1,:).' >= cfg.vMin);
    opti.subject_to(X(1,:).' <= cfg.vMax);
    opti.subject_to(X(19,:).' >= -cfg.deltaMax);
    opti.subject_to(X(19,:).' <= cfg.deltaMax);
    opti.subject_to(X(5,:).' >= -cfg.gammaMax);
    opti.subject_to(X(5,:).' <= cfg.gammaMax);
end

function cost=stageCostAndRoad(opti,x,u,station,cfg,enforceRoad)
    [points,corners,offsets]=truck12VehiclePoints(x,cfg);
    [centers,yaw]=truck12RoadReference(station+offsets,cfg);
    available=cfg.road.laneWidth/2-cfg.road.safetyMargin;
    if enforceRoad && ~cfg.hyOnly
        for j=1:8
            n=[-sin(yaw(j));cos(yaw(j))];
            for side=[j,j+8]
                e=n.'*(corners(:,side)-centers(:,j));
                opti.subject_to(e>=-available);
                opti.subject_to(e<=available);
            end
        end
    end
    n=[-sin(yaw(2));cos(yaw(2))]; tangent=[cos(yaw(2));sin(yaw(2))];
    er=points(:,2)-centers(:,2);
    ef=[-sin(yaw(3)),cos(yaw(3))]*(points(:,3)-centers(:,3));
    es=[-sin(yaw(7)),cos(yaw(7))]*(points(:,7)-centers(:,7));
    et=atan2(sin(x(6)-yaw(2)),cos(x(6)-yaw(2)));
    eh=atan2(sin(x(6)-x(5)-yaw(7)),cos(x(6)-x(5)-yaw(7)));
    w=cfg.weights;
    cost=w.rearLateral*(n.'*er)^2+w.rearLongitudinal*(tangent.'*er)^2 ...
        +w.frontLateral*ef^2+w.trailerLateral*es^2 ...
        +w.tractorHeading*et^2+w.trailerHeading*eh^2 ...
        +w.speed*(x(1)-cfg.vReference)^2+w.steering*x(19)^2 ...
        +w.articulation*x(5)^2+w.steeringRate*u(1)^2 ...
        +w.torque*((u(2)/cfg.driveMax)^2+sumsqr(u(3:8)/cfg.brakeMax));
end

function x=initialState(s,delta)
    x=[s.Ini_V;s.Ini_vy;s.Ini_rt;s.Ini_rs;s.Ini_gamma;s.Ini_Yaw; ...
        s.Ini_Y;s.Ini_X;s.Ini_Wf;s.Ini_Wf;s.Ini_Wr;s.Ini_Wr;s.Ini_Ws;s.Ini_Ws; ...
        s.Ini_phi_t;s.Ini_pt;s.Ini_phi_s;s.Ini_ps;delta];
end

function X=initialGuess(stations,cfg)
    p=cfg.parameters; t=p.Tractor; s=p.Trailer;
    [rear,psi,kappa]=truck12RoadReference(stations,cfg);
    [~,psiS,kappaS]=truck12RoadReference(stations+t.Lr-t.Lw-s.Lr,cfg);
    n=numel(stations); X=zeros(19,n); v=cfg.vReference;
    X(1,:)=v; X(3,:)=v*kappa; X(4,:)=v*kappaS;
    X(5,:)=psi-psiS; X(6,:)=psi;
    X(7,:)=rear(2,:)+t.Lr*sin(psi); X(8,:)=rear(1,:)+t.Lr*cos(psi);
    X(19,:)=atan((t.Lf+t.Lr)*kappa);
    % Geometric rolling speeds for the two sides of each axle.
    X(2,:)=t.Lr*X(3,:);
    side=[-1;1];
    frontVx=v+side*t.Tf/2*X(3,:);
    frontVy=X(2,:)+t.Lf*X(3,:);
    X(9:10,:)=(frontVx.*cos(X(19,:))+frontVy.*sin(X(19,:)))/p.Wheel.Rf;
    X(11:12,:)=(v+side*t.Tr/2*X(3,:))/p.Wheel.Rr;
    hitchVx=v*cos(X(5,:))-(X(2,:)-t.Lw*X(3,:)).*sin(X(5,:));
    X(13:14,:)=(hitchVx+side*s.Ts/2*X(4,:))/p.Wheel.Rs;
end

function dst=mergeOptions(dst,src)
    fields=fieldnames(src);
    for k=1:numel(fields)
        name=fields{k};
        if ~isfield(dst,name)
            error('Truck12Planner:Option','Unknown planner option: %s',name);
        end
        if strcmp(name,'parameters'), dst.(name)=src.(name);
        elseif isstruct(src.(name)), dst.(name)=mergeOptions(dst.(name),src.(name));
        else, dst.(name)=src.(name); end
    end
end

function validateConfig(c)
    validateattributes(c.rk4MaxStep,{'numeric'},{'scalar','real','positive','nonnan'});
    validateattributes(c.hyOnly,{'logical'},{'scalar'});
    validateattributes(c.N,{'numeric'},{'scalar','integer','>=',2});
    positive={'hyMax','vReference','vMin','vMax','deltaMax','steerRateMax', ...
        'gammaMax','driveMax','brakeMax'};
    for k=1:numel(positive)
        validateattributes(c.(positive{k}),{'numeric'},{'scalar','real','finite','positive'},'',positive{k});
    end
    validateattributes(c.road.radius,{'numeric'},{'scalar','finite','positive'});
    validateattributes(c.road.turnAngle,{'numeric'},{'scalar','>',0,'<',pi});
    validateattributes(c.road.transitionLength,{'numeric'}, ...
        {'scalar','real','finite','nonnegative','<=',c.road.radius*c.road.turnAngle});
    validateattributes(c.road.entryLength,{'numeric'},{'scalar','finite','positive'});
    validateattributes(c.road.minimumExitLength,{'numeric'},{'scalar','finite','positive'});
    validateattributes(c.road.startMargin,{'numeric'},{'scalar','finite','nonnegative'});
    validateattributes(c.road.endMargin,{'numeric'},{'scalar','finite','nonnegative'});
    validateattributes(c.road.safetyMargin,{'numeric'},{'scalar','finite','nonnegative'});
    validateattributes(c.road.laneWidth,{'numeric'},{'scalar','finite','positive'});
    validateattributes(c.exportHyTolerance,{'numeric'},{'scalar','finite','nonnegative'});
    if ~isempty(c.road.exitLength)
        validateattributes(c.road.exitLength,{'numeric'},{'scalar','finite','positive'});
    end
    if ~ismember(c.road.turnDirection,[-1 1])
        error('Truck12Planner:Road','turnDirection must be +1 or -1.');
    end
    if c.hyOnly, return; end
    if c.vMin>=c.vMax || c.parameters.Sim.Ini_V<c.vMin || c.parameters.Sim.Ini_V>c.vMax
        error('Truck12Planner:Speed','Initial speed must lie inside [vMin,vMax].');
    end
    if c.vReference<c.vMin || c.vReference>c.vMax
        error('Truck12Planner:Speed','vReference must lie inside [vMin,vMax].');
    end
    if c.road.laneWidth<=max(c.body.tractorWidth,c.body.trailerWidth)+2*c.road.safetyMargin
        error('Truck12Planner:Road','Road corridor is narrower than the vehicle envelope.');
    end
end
