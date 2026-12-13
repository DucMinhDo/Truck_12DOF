%% Severe double lane change, using the same differences as scenario 11.
clear ref ref12 ref18
if ~exist('road_condition','var'), road_condition=1; end
if ~exist('speed_case','var'), speed_case=1; end
sim_para;
scenario_id=11;
Sim.Ini_V=severe_dlc_reference(0,speed_case,mu_road);
Sim.q0(1)=Sim.Ini_V;
Sim.Ini_Wf=Sim.Ini_V/Wheel.Rf;
Sim.Ini_Wr=Sim.Ini_V/Wheel.Rr;
Sim.Ini_Ws=Sim.Ini_V/Wheel.Rs;
control_para;
Ts=Ctrl.Ts;
% Both 42 m transitions, 12 m gap and 1.2 s filter tail.
t=(0:ceil((7+96/severe_dlc_reference(5,speed_case,mu_road))/Ts))'*Ts;
[ref18,ref12]=dlcSeries(t,Ts,speed_case,mu_road,Tractor,Trailer,Wheel);
ref=ref18;

function [ref18,ref12]=dlcSeries(t,Ts,c,mu,T,S,W)
n=numel(t);
D=zeros(n,12);
g=zeros(n+2,1);
for i=1:n+2
    g(i)=severe_dlc_gamma((i-1)*Ts,c,mu);
end
gd=diff(g)/Ts;
for i=1:n
    [v,a,Y,dY,psi,r,k]=severe_dlc_reference(t(i),c,mu);
    [~,~,~,~,~,r1]=severe_dlc_reference(t(i)+Ts,c,mu);
    dr=clamp((r1-r)/Ts,-0.8,0.8);
    D(i,:)=[v a Y dY psi r dr g(i) r-gd(i) ...
        clamp(dr-(gd(i+1)-gd(i))/Ts,-1,1) k mu];
end
X=cumtrapz(t,D(:,1).*cos(D(:,5)));
% Heading follows the CG tangent, hence zero body-frame vy.
delta=atan(T.Lf*D(:,11));
ref18=truckStateReference(t,D,X,zeros(n,1),delta,T,S,W);
ref12=timeseries(D,t,'Name','ref12');
end
