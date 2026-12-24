% Shared base-workspace script for the closed-loop and robustness runners.
setupBuild(paths);
scenario_id = cfg.scenario;
speed_case = cfg.speed;
road_condition = cfg.road;
dlc = dlcConfig();
matchPlantFriction = cfg.test ~= "wet";
validateCases(cfg);
useTruckSim = isfield(cfg,'truckSim') && cfg.truckSim;
for selectedCase = cfg.cases(:).'
    caseId = char(selectedCase);
    root = paths.references;
    caseCfg = controllerCase(caseId);
    hyFile = fullfile(root,caseCfg.planFile);        % run_Hy_12DOF.m
    kinFile = fullfile(root,'Circular12DOF_results.mat');        % run_circular_12DOF.m

    %% Khởi tạo xe và bộ điều khiển
    clear ref ref12 ref15 ref18 out runData
    plan = struct();
    validateattributes(scenario_id,{'numeric'},{'scalar','integer','>=',11,'<=',13});
    validateattributes(road_condition,{'numeric'},{'scalar','integer','>=',1,'<=',4});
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
            if useTruckSim
                planFile = fullfile(root,'section52_1500.mat');
                assert(isfile(planFile),'Run task 7 to export the Section 5.2 reference.');
            end
            if ~isfile(planFile)
                planFile = fullfile(paths.paper, ...
                    sprintf('plan%d_300_0.mat',3*caseCfg.enforceHy));
            end
        else
            planFile = kinFile;
        end
        if cfg.reverse
            planFile = fullfile(root,"reverse_"+string(caseCfg.planFile));
        end
        assert(isfile(planFile),'Run run_01_planning first. Missing %s',planFile);
        [ref12,ref18,plan,limit] = loadReference(planFile);
        if cfg.test~="nominal"
            assert(abs(ref12.Data(1,12)-.85)<1e-8, ...
                'Stage 05 needs a dry reference. Run stage 01 with options.road=1.');
        end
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
    if useTruckSim && ~prescribed
        assert(limit==1500 && plan.enforceHy && plan.method=="Proposed" && numel(plan.t)==301, ...
            'Task 54 requires the proposed Section 5.2 trajectory.');
    end
    control_para;
    if ~prescribed && ~isempty(limit), PlannerDefaults.hyMax=limit; end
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
    if useTruckSim && verLessThan('matlab','25.1')
        loadTruckSimCopy(mdl);
    else
        load_system(mdl);
    end
    try
        configureTrackingModel(mdl,useTruckSim);
        if useTruckSim && ~prescribed
            section54Load(mdl,cfg,ref12.Time(end),Ctrl.Ts);
        end
        if ismember(cfg.test,["noise","payload"])
            paperPerturb(mdl,cfg.test,Trailer,ref12.Time(end),Ctrl.Ts);
        end
        out = sim(mdl,'StopTime','ref12.Time(end)','ReturnWorkspaceOutputs','on');
    catch failure
        close_system(mdl,0);
        rethrow(failure);
    end
    close_system(mdl,0);

    if useTruckSim
        saveTruckSimRun(out,ref18,cfg,selectedCase,Ctrl.Ts);
        continue
    end
    capture_scenario;
    assert(abs(runData.t(end)-ref12.Time(end))<1.1*Ctrl.Ts && ...
        all(isfinite([runData.x runData.hy runData.ltr runData.eso]),'all'), ...
        'Incomplete simulation. Previous results left unchanged.');
    [~,metrics] = trackingMetrics(runData);
    disp(metrics)
    if cfg.save
        folder = resultFolder(paths,cfg);
        if ~isfolder(folder), mkdir(folder); end
        file = fullfile(folder,"case_"+selectedCase);
        save(file+".mat",'runData','metrics','cfg','caseId','-v7.3');
        writetable(metrics,file+".csv");
    end
    if cfg.plot
        figs = plotTracking(runData,cfg.test+" | Case "+selectedCase);
    end
end

function loadTruckSimCopy(mdl)
% R2025a SLX. Restore the session setting even if loading fails.
old=get_param(0,'ErrorIfLoadNewModel');
restore=onCleanup(@() set_param(0,'ErrorIfLoadNewModel',old));
set_param(0,'ErrorIfLoadNewModel','off');
load_system('Truck12DOF_Library');
load_system(mdl);
end

function [ref12,ref18,plan,limit] = loadReference(file)
assert(isfile(file),'main:MissingPlan','Không tìm thấy file quỹ đạo %s.',file);
data = load(file);
if isfield(data,'P') && isfield(data.P,'hyMax'), limit=data.P.hyMax; else, limit=[]; end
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
