
%% Open-loop TruckSim / Truck 12DOF. Chạy từ MATLAB base workspace.
clear;close all;clc;
road_condition = 2;           % Mặt đường 12DOF, chọn tương ứng với TruckSim
stopTime = 30;               % s
folder = fileparts(mfilename('fullpath'));
addpath(folder,fileparts(folder),'C:\Program Files (x86)\TruckSim2016.1_Prog\Programs\solvers\Matlab84+');
run(fullfile(folder,'sim_para.m'));

%% Tín hiệu điều khiển do MATLAB Function1 trong mô hình tạo.
mdl = 'Truck12DOF_Model';
load_system(mdl);
out = sim(mdl,'StopTime',num2str(stopTime,15),'ReturnWorkspaceOutputs','on');
delaySamples = str2double(get_param([mdl '/TRUCKSIM MODEL VALIDATION/Delay'],'DelayLength'));
x = out.x;                    % 18 trạng thái, gồm roll ở cột 15:18
Roll = out.Roll;              % LTR của ba cầu, không phải góc roll
% out.state_TS giữ nguyên 48 kênh sau Delay. Căn thời gian để vẽ với
% extra_TS lấy trước Delay, bỏ mẫu khởi tạo và phần cuối chưa qua Delay.
assert(isequal(out.state_TS.Time,out.extra_TS.Time),'TruckSim sample times differ.');
n = numel(out.state_TS.Time)-delaySamples;
assert(n>=2,'Simulation too short for TruckSim output delay.');
extra_TS = getsamples(out.extra_TS,1:n);
state_TS = getsamples(out.state_TS,delaySamples+(1:n));
state_TS.Time = extra_TS.Time;
assert(abs(state_TS.Data(1,17)/3.6-Sim.Ini_V)<0.01, ...
    'TruckSim and 12DOF initial speeds differ. Check openloop.par and SPEED.');
%%
figures = plot_open_loop(x,Roll,state_TS,extra_TS,Tractor);
