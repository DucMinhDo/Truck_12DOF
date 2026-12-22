close all; clear; clc;
%% Chọn kịch bản rồi chạy main.m từ MATLAB base workspace
scenario_id = 12;  % 11 = DLC, 12 = vào cua động lực học (Hy), 13 = vào cua động học
road_condition = 1; % 1 khô, 2 ướt, 3 tuyết, 4 băng

caseId = 'D'; % A: no Hy bound, B: passive, C: passive/no ESO feedback, D: active
matchPlantFriction = true; % false for S4, using a saved nominal bend plan

%% 11 - Chuyển làn kép
speed_case = 1;                     % Chỉ số trong vLevels
dlc.vLevels = [13 14.5 16 17.5];    % m/s, giới hạn theo độ bám
dlc.vStart = 12;                    % m/s
dlc.Tacc = 5;                       % s, thay đổi vận tốc
dlc.Tsettle = 0.8;                  % s, đi thẳng trước chuyển làn
dlc.laneShift = 3.5;                % m
dlc.Lchange = 42;                   % m cho mỗi lần chuyển làn
dlc.Lgap = 12;                      % m giữa hai lần chuyển làn
dlc.deltaMaxDeg = 5;

%% 12 và 13 - Chỉ nạp quỹ đạo đã lưu, không chạy bộ tối ưu
root = fileparts(mfilename('fullpath'));
addpath(root);
caseCfg = controllerCase(caseId);
hyFile = fullfile(root,caseCfg.planFile);        % run_Hy_12DOF.m
kinFile = fullfile(root,'Circular12DOF_results.mat');        % run_circular_12DOF.m

%% Khởi tạo xe và bộ điều khiển
clear ref ref12 ref15 ref18 out runData
plan = struct();
validateattributes(scenario_id,{'numeric'},{'scalar','integer','>=',11,'<=',13});
validateattributes(road_condition,{'numeric'},{'scalar','integer','>=',1,'<=',4});
assert(scenario_id == 12 || caseCfg.enforceHy, ...
    'Case A requires the unbounded dynamic plan (scenario 12).');
assert(scenario_id ~= 11 || matchPlantFriction, ...
    'S4 requires a saved bend reference. Use scenario 12.');
sim_para;
prescribed = scenario_id == 11;
if prescribed
    validateattributes(speed_case,{'numeric'},{'scalar','integer','>=',1,'<=',numel(dlc.vLevels)});
    validateattributes([dlc.vStart dlc.vLevels dlc.Tacc dlc.Lchange dlc.laneShift], ...
        {'numeric'},{'real','finite','positive'});
    assert(dlc.Lchange > 2.1875*dlc.laneShift && dlc.Lgap >= 0 && dlc.Tsettle >= 0, ...
        'Invalid DLC lengths or settling time.');
    Sim.Ini_V = dlc.vStart;
else
    if scenario_id == 12
        planFile = hyFile;
        if ~isfile(planFile)
            planFile = fullfile(root,'paper_results', ...
                sprintf('plan%d_300_0.mat',3*caseCfg.enforceHy));
        end
    else
        planFile = kinFile;
    end
    [ref12,ref18,plan] = loadReference(planFile);
    Sim.Ini_V = ref18.Data(1,1);
    muPlanner = ref12.Data(1,12);
    assert(all(abs(ref12.Data(:,12)-muPlanner)<1e-8), ...
        'Expected a plan with constant friction.');
end
Sim.q0(1) = Sim.Ini_V;
Sim.Ini_Wf = Sim.Ini_V/Wheel.Rf;
Sim.Ini_Wr = Sim.Ini_V/Wheel.Rr;
Sim.Ini_Ws = Sim.Ini_V/Wheel.Rs;
Sim.x0(1) = Sim.Ini_V;

Sim.x0(9:14) = [
    Sim.Ini_Wf;
    Sim.Ini_Wf;
    Sim.Ini_Wr;
    Sim.Ini_Wr;
    Sim.Ini_Ws;
    Sim.Ini_Ws
];
control_para;
Motion.Roll.mode = caseCfg.rollMode;
Motion.useDisturbance = double(caseCfg.useDisturbance);

%% Tạo tín hiệu ref12 và ref18 cho hai khối From Workspace
if prescribed
    muPlanner = muPlant;
    Motion.Steer.deltaMax = deg2rad(dlc.deltaMaxDeg);
    Ts = Ctrl.Ts;
    vCurve = severe_dlc_reference(dlc.Tacc,speed_case,mu_road,dlc);
    % 1.2 s là độ dài bộ lọc góc gập trong severe_dlc_gamma.
    durationDLC = dlc.Tacc + dlc.Tsettle + (2*dlc.Lchange+dlc.Lgap)/vCurve + 1.2;
    t = (0:ceil(durationDLC/Ts))'*Ts;
    [ref12,ref18] = dlcSeries(t,Ts,speed_case,mu_road,Tractor,Trailer,Wheel,dlc);
else
    if ~matchPlantFriction, muController = muPlanner; end
    Motion.Steer.deltaMax = PlannerDefaults.dynamic.deltaMax;
    ref12.Data(:,12) = muController;
end
ref = ref18;
% The To Workspace blocks return the plotting signals in out.
ref15 = steeringReference(ref12,ref18,plan,Motion,Steering);
mdl = 'Truck12DOF_Sim_DLC_Hitch';
assert(~bdIsLoaded(mdl),'Close the loaded model before running main.m.');
load_system(mdl);
try
    configureTrackingModel(mdl);
    out = sim(mdl,'StopTime','ref12.Time(end)','ReturnWorkspaceOutputs','on');
catch failure
    close_system(mdl,0);
    rethrow(failure);
end
close_system(mdl,0);

function [ref12,ref18,plan] = loadReference(file)
assert(isfile(file),'main:MissingPlan','Không tìm thấy file quỹ đạo %s.',file);
data = load(file);
plan = struct();
if isfield(data,'result')
    plan = data.result;
    assert(~isfield(plan,'feasible') || plan.feasible,'Rejected tracking reference.');
end
assert(all(isfield(data,{'ref12','ref18'})) && isa(data.ref12,'timeseries') && ...
    isa(data.ref18,'timeseries'),'main:InvalidPlan', ...
    'File %s cần chứa hai timeseries ref12 và ref18.',file);
ref12 = data.ref12;
ref18 = data.ref18;
t = ref12.Time;
assert(numel(t)>=2 && t(1)==0 && all(isfinite(t)) && all(diff(t)>0) && ...
    isequal(t,ref18.Time) && isequal(size(ref12.Data),[numel(t) 12]) && ...
    isequal(size(ref18.Data),[numel(t) 18]) && all(isfinite(ref12.Data(:))) && ...
    all(isfinite(ref18.Data(:))), 'main:InvalidPlan', ...
    'Kiểm tra thời gian, số kênh và giá trị ref12, ref18 trong %s.',file);
end
plot_scenario;