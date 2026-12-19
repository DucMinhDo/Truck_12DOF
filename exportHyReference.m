function [ref12,ref18]=exportHyReference(result,P,Sim)
% Also accepts a previously saved dynamic OCP solution.
    assert(result.feasible,'Cannot export an infeasible plan.');
    X=result.X; DX=result.DX; t=result.t(:); psi=X(6,:)'; vx=X(1,:)'; vy=X(2,:)';
    % Rotate and translate the local plan to the original initial pose.
    theta=Sim.Ini_Yaw-psi(1); psi=psi+theta; xy=[cos(theta),-sin(theta);sin(theta),cos(theta)]*[X(8,:)-X(8,1);X(7,:)-X(7,1)];
    Y=Sim.Ini_Y+xy(2,:)'; dY=vx.*sin(psi)+vy.*cos(psi);
    kappa=(X(3,:)'+(vx.*DX(2,:)'-vy.*DX(1,:)')./max(vx.^2+vy.^2,1e-12))./sqrt(vx.^2+vy.^2);
    D=[vx,DX(1,:)',Y,dY,psi,X(3,:)',DX(3,:)',X(5,:)',X(4,:)',DX(4,:)',kappa,P.mu*ones(size(t))];
    assert(all(isfinite(D(:))) && all(diff(t)>0),'Invalid dynamic reference.');
    ref12=timeseries(D,t,'Name','ref12'); % Retain solved wheel and roll states.
    states=X(1:18,:).';
    states(:,6:8)=[psi,Y,Sim.Ini_X+xy(1,:)'];
    assert(all(isfinite(states(:))));
    ref18=timeseries(states,t,'Name','ref18');
end
