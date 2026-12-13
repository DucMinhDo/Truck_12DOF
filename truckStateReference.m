function ref18=truckStateReference(t,D,X,vy,delta,T,S,W)
% vx vy rt rs gamma psi Y X wFL wFR wRL wRR wSL wSR phiT pT phiS pS
% Pure rolling estimate. Kinematic plans have no roll data.
v=D(:,1); r=D(:,6); rs=D(:,9); g=D(:,8);
vs=v.*cos(g)-(vy-T.Lw*r).*sin(g);
front=(v+r*[-1 1]*T.Tf/2).*cos(delta)+(vy+T.Lf*r).*sin(delta);
rear=v+r*[-1 1]*T.Tr/2;
semi=vs+rs*[-1 1]*S.Ts/2;
w=max([front/W.Rf rear/W.Rr semi/W.Rs],0);
states=[v vy r rs g D(:,5) D(:,3) X w zeros(numel(t),4)];
assert(isequal(size(states),[numel(t),18]) && all(isfinite(states(:))));
ref18=timeseries(states,t,'Name','ref18');
end
