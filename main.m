%% Chọn kịch bản rồi chạy main.m từ MATLAB base workspace
scenario_id = 11;  % 11 = DLC, 12 = vào cua động lực học (Hy), 13 = vào cua động học
road_condition = 1; % 1 khô, 2 ướt, 3 tuyết, 4 băng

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
hyFile = fullfile(root,'Hy12DOF_Casadi_results.mat');        % run_Hy_12DOF.m
kinFile = fullfile(root,'Circular12DOF_results.mat');        % run_circular_12DOF.m
turnDeltaMaxDeg = 12;              % giới hạn góc lái khi mô phỏng

%% Khởi tạo xe và bộ điều khiển
clear ref ref12 ref18 out
addpath(root);
validateattributes(scenario_id,{'numeric'},{'scalar','integer','>=',11,'<=',13});
validateattributes(road_condition,{'numeric'},{'scalar','integer','>=',1,'<=',4});
sim_para;
if scenario_id == 11
    validateattributes(speed_case,{'numeric'},{'scalar','integer','>=',1,'<=',numel(dlc.vLevels)});
    validateattributes([dlc.vStart dlc.vLevels dlc.Tacc dlc.Lchange dlc.laneShift], ...
        {'numeric'},{'real','finite','positive'});
    assert(dlc.Lchange > 2.1875*dlc.laneShift && dlc.Lgap >= 0 && dlc.Tsettle >= 0, ...
        'Invalid DLC lengths or settling time.');
    Sim.Ini_V = dlc.vStart;
else
    if scenario_id == 12
        planFile = hyFile;
    else
        planFile = kinFile;
    end
    [ref12,ref18] = loadReference(planFile);
    Sim.Ini_V = ref18.Data(1,1);
    % Giữ nguyên quỹ đạo khi thử trên mặt đường khác, cập nhật kênh độ bám.
    if any(abs(ref12.Data(:,12)-mu_road) > 1e-8)
        warning('main:RoadChanged','Độ bám mô phỏng khác độ bám khi lập quỹ đạo.');
        ref12.Data(:,12) = mu_road;
    end
end
Sim.q0(1) = Sim.Ini_V;
Sim.Ini_Wf = Sim.Ini_V/Wheel.Rf;
Sim.Ini_Wr = Sim.Ini_V/Wheel.Rr;
Sim.Ini_Ws = Sim.Ini_V/Wheel.Rs;
control_para;

%% Tạo tín hiệu ref12 và ref18 cho hai khối From Workspace
if scenario_id == 11
    Motion.Steer.deltaMax = deg2rad(dlc.deltaMaxDeg);
    Ts = Ctrl.Ts;
    vCurve = severe_dlc_reference(dlc.Tacc,speed_case,mu_road,dlc);
    % 1.2 s là độ dài bộ lọc góc gập trong severe_dlc_gamma.
    durationDLC = dlc.Tacc + dlc.Tsettle + (2*dlc.Lchange+dlc.Lgap)/vCurve + 1.2;
    t = (0:ceil(durationDLC/Ts))'*Ts;
    [ref18,ref12] = dlcSeries(t,Ts,speed_case,mu_road,Tractor,Trailer,Wheel,dlc);
else
    Motion.Steer.deltaMax = deg2rad(turnDeltaMaxDeg);
end
ref = ref18;
out = sim('Truck12DOF_Sim_DLC_Hitch','StopTime','ref12.Time(end)');

function [ref12,ref18] = loadReference(file)
assert(isfile(file),'main:MissingPlan','Không tìm thấy file quỹ đạo %s.',file);
data = load(file,'ref12','ref18');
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

function [ref18,ref12]=dlcSeries(t,Ts,c,mu,T,S,W,dlc)
n=numel(t);
D=zeros(n,12);
g=zeros(n+2,1);
for i=1:n+2
    g(i)=severe_dlc_gamma((i-1)*Ts,c,mu,dlc);
end
gd=diff(g)/Ts;
for i=1:n
    [v,a,Y,dY,psi,r,k]=severe_dlc_reference(t(i),c,mu,dlc);
    [~,~,~,~,~,r1]=severe_dlc_reference(t(i)+Ts,c,mu,dlc);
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
