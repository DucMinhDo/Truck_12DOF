%% CasADi-only dynamic planning. Run in base workspace.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'casadi_circular_curve_planner'));
clear ref12 ref; % Never retain a reference from an earlier failed run.
if ~exist('road_condition','var'), road_condition=1; end % dry road default
validateattributes(road_condition,{'numeric'},{'scalar','real','finite','>=',1,'<=',4});
sim_para;
assert(exist('Tractor','var')==1 && exist('Trailer','var')==1,'Use original 12DOF sim_para.m');
Sim.Ini_V=4; Sim.Ini_Wf=4/Wheel.Rf; Sim.Ini_Wr=4/Wheel.Rr; Sim.Ini_Ws=4/Wheel.Rs;
Sim.q0(1)=Sim.Ini_V; % Keep delayed plant states consistent with the planner.
control_para;
Motion.Steer.deltaMax=deg2rad(12);
PlannerDefaults.deltaMax=Motion.Steer.deltaMax;
scenario_id=12;
P=struct('Tractor',Tractor,'Trailer',Trailer,'Wheel',Wheel,'Resistance',Resistance,'Aero',Aero,'tire',tire,'g',g,'eps_v',eps_v,'mu',mu_road,'hitchAngle',Hitch_roll_angle_deg,'hitchMoment',Hitch_roll_moment_Nm);
P.hyMax=PlannerDefaults.hyMax; P.vRef=4; P.vMin=1.5; P.vMax=6; P.deltaMax=deg2rad(12); P.rateMax=deg2rad(15); P.driveMax=Alloc.Tdrive_max; P.brakeMax=Alloc.Tb_max;
P.gammaMax=deg2rad(20); P.gammaMinTarget=deg2rad(15); P.enforceGammaTarget=false; % enable after first feasible run
P.N=300; P.road=struct('radius',(Trailer.Lr-(Tractor.Lr-Tractor.Lw)*cosd(18))/sind(18),'turnAngle',2*pi/3,'turnDirection',1,'entryLength',20,'exitLength',30,'laneWidth',6,'plotResolution',500);
assert(isscalar(P.mu)&&P.mu>0,'mu_road must be a positive scalar');
if exist('casadi.Opti','class')~=8 && ~isempty(PlannerDefaults.casadiPath), addpath(PlannerDefaults.casadiPath); end
checkCasadiInstallation();
road=buildCircularRoad(P.road);
result=solveTruck12DynamicOCP(P,road);
plotTruck12DynamicResults(result,P,road);
if result.feasible
    X=result.X; DX=result.DX; t=result.t(:); psi=X(6,:)'; vx=X(1,:)'; vy=X(2,:)';
    % Rotate and translate the local plan to the original initial pose.
    theta=Sim.Ini_Yaw-psi(1); psi=psi+theta; xy=[cos(theta),-sin(theta);sin(theta),cos(theta)]*[X(8,:)-X(8,1);X(7,:)-X(7,1)];
    Y=Sim.Ini_Y+xy(2,:)'; dY=vx.*sin(psi)+vy.*cos(psi);
    kappa=(X(3,:)'+(vx.*DX(2,:)'-vy.*DX(1,:)')./max(vx.^2+vy.^2,1e-12))./sqrt(vx.^2+vy.^2);
    D=[vx,DX(1,:)',Y,dY,psi,X(3,:)',DX(3,:)',X(5,:)',X(4,:)',DX(4,:)',kappa,P.mu*ones(size(t))];
    assert(all(isfinite(D(:))) && all(diff(t)>0),'Invalid dynamic reference.');
    ref12=timeseries(D,t,'Name','ref12'); ref=ref12; save('Hy12DOF_Casadi_results.mat','result','P','road','ref12');
else
    save('Hy12DOF_Casadi_debug.mat','result','P','road'); warning('No reference exported: solver failed or sampled constraints violated.');
end
