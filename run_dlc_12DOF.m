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
[ref12,ref18]=dlcSeries(t,Ts,speed_case,mu_road,Tractor,Trailer,Wheel);
ref=ref18;
