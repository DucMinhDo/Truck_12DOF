function [data, diagnostics] = truck12PlanToRef(plan, time)
%TRUCK12PLANTOREF Sample the OCP polynomial, preserving derivative channels.
% Columns: vx,dvx,Y,dY,psi_t,rt,drt,gamma,rs,drs,path_curvature,mu.
% Use a cubic Hermite interpolant on each RK4 half step. Derivative
% channels are analytic derivatives of the same interpolant.
    time=time(:).';
    if any(~isfinite(time)) || any(diff(time)<=0) || ...
            any(time<plan.t(1)) || any(time>plan.t(end))
        error('Truck12Planner:SampleTime','Sample times must increase and lie inside the solved horizon.');
    end
    knots=plan.t; states=plan.X; rates=plan.dX; controls=plan.U;
    if isfield(plan,'dXmid')
        % Older plans only store derivatives at full-step nodes.
        nodes=1:2:(2*numel(plan.t)-1);
        mids=nodes(1:end-1)+1;
        knots(nodes)=plan.t; knots(mids)=(plan.t(1:end-1)+plan.t(2:end))/2;
        states(:,nodes)=plan.X; states(:,mids)=plan.Xmid;
        rates(:,nodes)=plan.dX; rates(:,mids)=plan.dXmid;
        controls(:,nodes)=plan.U; controls(:,mids)=(plan.U(:,1:end-1)+plan.U(:,2:end))/2;
    end
    idx=discretize(time,knots);
    h=knots(idx+1)-knots(idx);
    tau=(time-knots(idx))./h;
    x0=states(:,idx); x1=states(:,idx+1);
    f0=rates(:,idx); f1=rates(:,idx+1);
    X=x0.*(2*tau.^3-3*tau.^2+1)+h.*f0.*(tau.^3-2*tau.^2+tau) ...
        +x1.*(-2*tau.^3+3*tau.^2)+h.*f1.*(tau.^3-tau.^2);
    dX=x0.*((6*tau.^2-6*tau)./h)+f0.*(3*tau.^2-4*tau+1) ...
        +x1.*((-6*tau.^2+6*tau)./h)+f1.*(3*tau.^2-2*tau);
    ddX=x0.*((12*tau-6)./h.^2)+f0.*((6*tau-4)./h) ...
        +x1.*((-12*tau+6)./h.^2)+f1.*((6*tau-2)./h);
    U=controls(:,idx).*(1-tau)+controls(:,idx+1).*tau;
    speedSquared=dX(8,:).^2+dX(7,:).^2;
    curvature=(dX(8,:).*ddX(7,:)-dX(7,:).*ddX(8,:)) ...
        ./max(speedSquared,1e-12).^(3/2);
    data=[X(1,:);dX(1,:);X(7,:);dX(7,:);X(6,:);X(3,:);dX(3,:); ...
          X(5,:);X(4,:);dX(4,:);curvature;plan.mu*ones(size(time))].';
    if any(~isfinite(data(:)))
        error('Truck12Planner:Nonfinite','The sampled reference contains nonfinite values.');
    end
    % This is an export feasibility gate, not an automatic test/simulation.
    % A coarse mesh can satisfy node constraints but violate them in between.
    model=truck12FullDynamics(plan.cfg.parameters,plan.mu);
    count=numel(time); Hy=zeros(1,count); maxDefect=zeros(19,1);
    batchSize=min(256,count);
    hitchBatch=model.h.map(batchSize); fBatch=model.f.map(batchSize);
    for start=1:batchSize:count
        indices=start:min(start+batchSize-1,count);
        if numel(indices)==batchSize
            H=full(hitchBatch(X(:,indices),U(:,indices)));
            F=full(fBatch(X(:,indices),U(:,indices)));
        else
            hTail=model.h.map(numel(indices)); fTail=model.f.map(numel(indices));
            H=full(hTail(X(:,indices),U(:,indices)));
            F=full(fTail(X(:,indices),U(:,indices)));
        end
        Hy(indices)=H(2,:);
        maxDefect=max(maxDefect,max(abs(dX(:,indices)-F),[],2));
    end
    if any(~isfinite(Hy)) || any(~isfinite(maxDefect))
        error('Truck12Planner:Nonfinite','Nonfinite dynamics at exported sample times.');
    end
    diagnostics.maxAbsHy=max(abs(Hy));
    diagnostics.hyLimit=plan.cfg.hyMax;
    diagnostics.maxInterpolationDynamicsDefect=maxDefect;
    diagnostics.sampleCount=count;
    diagnostics.channelNames={'vx','dvx','Y','dY','psi_t','rt','drt', ...
        'gamma','rs','drs','path_curvature','mu'};
    if diagnostics.maxAbsHy>plan.cfg.hyMax+plan.cfg.exportHyTolerance
        error('Truck12Planner:BetweenNodeHitchViolation', ...
            ['Interpolated |Hy| reaches %.3f N (limit %.3f N). ' ...
             'Increase Ctrl.Planner12.N and solve again; no ref was exported.'], ...
             diagnostics.maxAbsHy,plan.cfg.hyMax);
    end
end
