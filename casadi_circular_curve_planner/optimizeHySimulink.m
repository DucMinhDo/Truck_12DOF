function [refBest, report] = optimizeHySimulink(ref0,info,kin,cfg,road,Sim,o)
% Simulation-based nonlinear optimization: exact existing closed-loop plant.
% Decision variables scale speed along the fixed kinematic path. No symbolic
% transcription of the Simulink plant is claimed. fmincon uses finite differences.
assert(exist('fmincon','file')==2,'Optimization Toolbox (fmincon) required.');
validateattributes(o.limit,{'numeric'},{'scalar','positive','finite'});
mdl = 'Truck12DOF_Sim_DLC';
T = evalin('base','Tractor');
S = evalin('base','Trailer');
Wheels = evalin('base','Wheel');
load_system(mdl);
% Actual plant (not Model Predictor): fifth wheel output 3 is Hy in N.
plant = [mdl '/Vehicle Dynamic Model'];
hitch = [plant '/Vehicle Body Dynamic/Fifth wheel'];
ph = get_param(hitch,'PortHandles'); px = get_param(plant,'PortHandles');
assert(numel(ph.Outport)>=3 && numel(px.Outport)>=1,'Unexpected model structure.');
ports = [ph.Outport(3),px.Outport(1)];
names = {'Hy_actual_opt','x_actual_opt'};
old = cell(2,3);
for i=1:2
    old(i,:) = {get_param(ports(i),'DataLogging'),get_param(ports(i),'DataLoggingNameMode'),get_param(ports(i),'DataLoggingName')};
end
oldInit = get_param(mdl,'InitFcn'); oldDirty = get_param(mdl,'Dirty');
cleanup = onCleanup(@restore); %#ok<NASGU>
for i=1:2
    set_param(ports(i),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',names{i});
end
% Do not let original InitFcn overwrite scenario parameters on each run.
set_param(mdl,'InitFcn','');
% Reference block in integrated model reads ref12; do not edit saved SLX.
b = find_system([mdl '/Reference & Scenarios'],'LookUnderMasks','all','BlockType','FromWorkspace');
assert(all(ismember({'ref12','ref18'},get_param(b,'VariableName'))), ...
    'Expected both controller and state references.');
t0 = ref0.Time(:); D0 = ref0.Data;
assert(size(D0,2)==12 && numel(t0)==size(D0,1),'Expected N-by-12 reference.');
% Dense reference grid for smooth time reparameterization.
q = linspace(t0(1),t0(end),max(1001,ceil(t0(end)/0.02)+1)).';
D = interp1(t0,D0,q,'pchip');
Xref = interp1(t0,info.Xcg(:),q,'pchip');
% Geometry mapping follows exportTruck12Reference: road rear axle origin.
psi0 = Sim.Ini_Yaw; A = [cos(psi0),-sin(psi0);sin(psi0),cos(psi0)];
rear0 = [Sim.Ini_X;Sim.Ini_Y]-cfg.vehicle.Lrt*A(:,1);
roadShift = kin.X(1:2,1);
% Sample centerline only for plots. Exact piecewise distance used below.
z0 = ones(o.nInterior,1); cacheZ = []; cache = [];
delta0 = interp1(t0,info.delta(:),q,'pchip');
deltaRate0 = gradient(delta0,q);
base = evaluate(z0);
report.baseline = base;
save(o.outputFile,'report','kin','cfg','road','-v7.3');
opts = optimoptions('fmincon','Algorithm','sqp','Display','iter', ...
    'MaxIterations',o.maxIterations,'MaxFunctionEvaluations',o.maxEvaluations, ...
    'FiniteDifferenceType','forward','FiniteDifferenceStepSize',0.01, ...
    'ConstraintTolerance',1e-4,'StepTolerance',1e-5);
[z,~,flag,output] = fmincon(@objective,z0,[],[],[],[], ...
    0.40*ones(size(z0)),1.35*ones(size(z0)),@nonlinear,opts);
best = evaluate(z);
refBest = best.ref;
report.candidate = best; report.exitflag = flag; report.output = output;
report.speedScales = z; report.constraints = best.c;
report.constraintNames = {'Hy/limit-1','actual speed lower','actual speed upper', ...
    'reference speed lower','reference speed upper','body corridor','terminal position', ...
    'terminal heading','terminal speed','peak gamma upper','peak gamma lower', ...
    'reference accel upper','reference decel upper','reference steering rate'};
report.feasible = all(best.c<=1e-4);
report.limit = o.limit;
save(o.outputFile,'report','refBest','kin','cfg','road','-v7.3');
figure('Name','Full plant Hy constraint verification');
subplot(2,1,1); plot(base.tHy,base.Hy/1000,'--',best.tHy,best.Hy/1000,'-'); hold on;
yline(o.limit/1000,':'); yline(-o.limit/1000,':'); grid on; ylabel('H_y [kN]'); legend('Baseline','Candidate','Limits');
subplot(2,1,2); plot(base.tX,rad2deg(base.X(:,5)),'--',best.tX,rad2deg(best.X(:,5)),'-'); grid on; ylabel('gamma [deg]'); xlabel('Time [s]');
figure('Name','Actual tractor CG'); plot(base.X(:,8),base.X(:,7),'--',best.X(:,8),best.X(:,7),'-',Xref,D(:,3),':'); axis equal; grid on; legend('Baseline','Candidate','Reference');
    function J = objective(zv)
        e = evaluate(zv); J = e.J;
    end
    function [c,ceq] = nonlinear(zv)
        e = evaluate(zv); c = e.c; ceq = [];
    end
    function e = evaluate(zv)
        if isequal(zv,cacheZ), e=cache; return; end
        a = interp1(linspace(q(1),q(end),numel(zv)+2),[1;zv(:);1],q,'pchip');
        % d tau / dt = a, tau is original reference time.
        t = cumtrapz(q,1./a); ap = gradient(a,q);
        B = D;
        B(:,1)=a.*D(:,1);
        B(:,2)=a.^2.*D(:,2)+a.*ap.*D(:,1);
        B(:,4)=a.*D(:,4);
        B(:,6)=a.*D(:,6);
        B(:,7)=a.^2.*D(:,7)+a.*ap.*D(:,6);
        B(:,9)=a.*D(:,9);
        B(:,10)=a.^2.*D(:,10)+a.*ap.*D(:,9);
        rr = timeseries(B,t,'Name','ref12');
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('ref12',rr);
        stateRef = truckStateReference(t,B,Xref,cfg.vehicle.Lrt*B(:,6),delta0,T,S,Wheels);
        in = in.setVariable('ref18',stateRef);
        in = in.setVariable('ref',stateRef);
        in = in.setModelParameter('StopTime',num2str(t(end),17), ...
            'SignalLogging','on','SignalLoggingName','logsHyOpt','ReturnWorkspaceOutputs','on');
        so = sim(in);
        logs = so.get('logsHyOpt');
        yh = logs.getElement(names{1}).Values; xx = logs.getElement(names{2}).Values;
        th = yh.Time(:); hy = reshape(yh.Data,[],1);
        tx = xx.Time(:); x = squeeze(xx.Data);
        if size(x,1)~=numel(tx) && size(x,2)==numel(tx), x=x.'; end
        assert(size(x,1)==numel(tx) && size(x,2)==18,'Unexpected plant state output shape.');
        assert(numel(hy)==numel(th) && all(isfinite([hy;x(:)])) && ...
            tx(end)>=t(end)-1e-3 && th(end)>=t(end)-1e-3,'Invalid or incomplete simulation.');
        % Actual state vector: [vx vy rt rs gamma psi Y X omega(6) phi_t pt phi_s ps].
        peak = max(abs(hy)); gp = max(abs(x(:,5)));
        lateral = bodyViolation(x);
        terminalPos = hypot(x(end,8)-Xref(end),x(end,7)-D(end,3));
        terminalHeading = abs(atan2(sin(x(end,6)-D(end,5)),cos(x(end,6)-D(end,5))));
        gammaLower = -1; gammaUpper = (gp-cfg.bounds.gammaMax)/cfg.bounds.gammaMax;
        if o.enforceGammaTarget
            gammaLower = (o.minPeakGamma-gp)/o.minPeakGamma;
            gammaUpper = (gp-o.maxPeakGamma)/o.maxPeakGamma;
        end
        c = [peak/o.limit-1; cfg.bounds.vMin-min(x(:,1)); max(x(:,1))-cfg.bounds.vMax; ...
             cfg.bounds.vMin-min(B(:,1)); max(B(:,1))-cfg.bounds.vMax; lateral; ...
             terminalPos/o.terminalPositionTolerance-1; terminalHeading/o.terminalHeadingTolerance-1; ...
             abs(x(end,1)-B(end,1))/o.terminalSpeedTolerance-1; gammaUpper; gammaLower; ...
             max(B(:,2))-cfg.bounds.accelMax; -min(B(:,2))-cfg.bounds.decelMax; ...
             max(abs(a.*deltaRate0))/cfg.bounds.steerRateMax-1];
        J = t(end)/t0(end) + 0.15*mean((a-1).^2)+0.05*sum(diff([1;zv(:);1]).^2);
        e = struct('ref',stateRef,'ref12',rr,'tHy',th,'Hy',hy,'tX',tx,'X',x,'peakHy',peak, ...
            'peakGamma',gp,'c',c,'J',J,'duration',t(end));
        cacheZ=zv; cache=e;
        fprintf('T=%.2f s, peak |Hy|=%.1f N, gamma=%.2f deg, max c=%.3g\n',t(end),peak,rad2deg(gp),max(c));
    end
    function violation = bodyViolation(x)
        v = cfg.vehicle;
        % All four corners for each rigid body; road extends along tangents.
        cg = [x(:,8),x(:,7)].'; psi=x(:,6).'; ps=psi-x(:,5).';
        et=[cos(psi);sin(psi)]; nt=[-sin(psi);cos(psi)];
        es=[cos(ps);sin(ps)]; ns=[-sin(ps);cos(ps)];
        rear=cg-v.Lrt*et; h=rear+v.hitchAheadRear*et;
        violation=-inf;
        for signW=[-1,1]
            for l=[-v.tractorRearOverhang,v.wheelbase+v.frontOverhang]
                p=rear+l*et+signW*v.tractorWidth/2*nt;
                violation=max(violation,max(roadDistance(p))-road.laneWidth/2+cfg.bounds.roadSafetyMargin);
            end
            for l=[-v.hitchToTrailerAxle-v.trailerRearOverhang,v.trailerFrontOverhang]
                p=h+l*es+signW*v.trailerWidth/2*ns;
                violation=max(violation,max(roadDistance(p))-road.laneWidth/2+cfg.bounds.roadSafetyMargin);
            end
        end
    end
    function d = roadDistance(p)
        P = A.'*(p-rear0)+roadShift;
        % entry ray x<=0; arc; exit ray along final tangent.
        d1=hypot(max(P(1,:),0),P(2,:));
        R=road.radius; turn=road.turnDirection;
        % For a right turn, x remains positive; use sign-normalized y.
        ang=atan2(P(1,:),R-turn*P(2,:));
        ang=min(max(ang,0),road.turnAngle);
        arc=[R*sin(ang);turn*R*(1-cos(ang))];
        d2=hypot(P(1,:)-arc(1,:),P(2,:)-arc(2,:));
        E=[road.arcEndX;road.arcEndY]; et=[cos(road.finalHeading);sin(road.finalHeading)];
        W=P-E; W=W-et*max(et.'*W,0);
        d3=hypot(W(1,:),W(2,:)); d=min([d1;d2;d3],[],1);
    end
    function restore()
        for j=1:2
            set_param(ports(j),'DataLogging',old{j,1},'DataLoggingNameMode',old{j,2},'DataLoggingName',old{j,3});
        end
        set_param(mdl,'InitFcn',oldInit,'Dirty',oldDirty);
    end
end
