% Run from stage 02. TruckSim writes only to the working copy.
road_condition = cfg.road;
stopTime = cfg.stopTime;
work = fullfile(paths.build,'trucksim');
if ~isfolder(work), mkdir(work); end
for inputName = ["openloop.sim","openloop.par"]
    copyfile(fullfile(paths.open,inputName),work);
end
solver = change_path(work);
addpath(solver);
openLoopParameters
mdl = 'Truck12DOF_Model';
assert(~bdIsLoaded(mdl),'Close Truck12DOF_Model before stage 02.');
load_system(mdl);
try
    block = find_system(mdl,'LookUnderMasks','all','FollowLinks','on','RegExp','on','SIMFILE','openloop.sim');
    assert(isscalar(block),'Expected one TruckSim block with openloop.sim.');
    set_param(block{1},'SIMFILE',fullfile(work,'openloop.sim'));
    out = sim(mdl,'StopTime',num2str(stopTime,15),'ReturnWorkspaceOutputs','on');
    delaySamples = str2double(get_param([mdl '/TRUCKSIM MODEL VALIDATION/Delay'],'DelayLength'));
catch failure
    close_system(mdl,0);
    rethrow(failure)
end
close_system(mdl,0);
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
