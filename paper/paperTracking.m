% Run from the project root in a dedicated MATLAB -batch session.
% paperTests selects unbounded (A), nominal (BCD), wet, payload, noise, dlc1..4, reverse.
if ~exist('paperTests','var')
    paperTests=["dlc1","dlc2","dlc3","dlc4","nominal","wet","payload","noise","reverse"];
end
paths=setup_paths();
planDir=paths.paper;
folder=planDir;
if exist('paperOutputDir','var'), folder=paperOutputDir; end
if ~isfolder(folder), mkdir(folder); end
mdl='Truck12DOF_Sim_DLC_Hitch';
assert(~bdIsLoaded(mdl),'Use a fresh batch session.');
setupBuild(paths);
dlc=dlcConfig();
for testName=paperTests
    fprintf('%s Preparing %s\n',string(datetime('now')),testName);
    road_condition=1+double(testName=="wet");
    sim_para;
    scenario_id=12;
    plan=struct();
    cases='BC';
    prescribed=startsWith(testName,"dlc");
    if prescribed
        scenario_id=11;
        speed_case=str2double(extractAfter(testName,3));
        Sim.Ini_V=dlc.vStart;
        cases='BD';
    else
        if testName=="nominal", cases='BCD'; end
        if testName=="unbounded", cases='A'; end
        if testName=="reverse", cases='BD'; end
        planFile=fullfile(planDir,sprintf('plan%d_300_%d.mat', ...
            3*(testName~="unbounded"),testName=="reverse"));
        if ~isfile(planFile)
            alt=controllerCase(cases(1));
            name=string(alt.planFile);
            if testName=="reverse", name="reverse_"+name; end
            planFile=fullfile(paths.references,name);
            assert(isfile(planFile),'Missing %s. Run stage 06 with replan=true.',planFile);
            saved=load(planFile,'P');
            assert(saved.P.N==300 && saved.P.hyMax==3000 && abs(saved.P.mu-.85)<1e-8, ...
                'Use a nominal plan from stage 06.');
        end
        data=load(planFile,'ref12','ref18','result');
        assert(data.result.feasible);
        plan=data.result;
        ref12=data.ref12; ref18=data.ref18;
        Sim.Ini_V=ref18.Data(1,1);
    end
    Sim.q0(1)=Sim.Ini_V;
    Sim.Ini_Wf=Sim.Ini_V/Wheel.Rf;
    Sim.Ini_Wr=Sim.Ini_V/Wheel.Rr;
    Sim.Ini_Ws=Sim.Ini_V/Wheel.Rs;
    Sim.x0(1)=Sim.Ini_V;
    Sim.x0(9:14)=repelem([Sim.Ini_Wf;Sim.Ini_Wr;Sim.Ini_Ws],2);
    control_para;
    muPlanner=.85; muController=.85;
    Ts=Ctrl.Ts;
    if prescribed
        Motion.Steer.deltaMax=deg2rad(dlc.deltaMaxDeg);
        vCurve=severe_dlc_reference(dlc.Tacc,speed_case,mu_road,dlc);
        durationDLC=dlc.Tacc+dlc.Tsettle+(2*dlc.Lchange+dlc.Lgap)/vCurve+1.2;
        t=(0:ceil(durationDLC/Ts))'*Ts;
        [ref12,ref18]=dlcSeries(t,Ts,speed_case,mu_road,Tractor,Trailer,Wheel,dlc);
    else
        Motion.Steer.deltaMax=PlannerDefaults.dynamic.deltaMax;
        ref12.Data(:,12)=muController;
    end
    ref15=steeringReference(ref12,ref18,plan,Motion,Steering);
    ref=ref18;
    load_system(mdl);
    try
        configureTrackingModel(mdl);
        if testName=="payload" || testName=="noise"
            paperPerturb(mdl,testName,Trailer,ref12.Time(end),Ts);
        end
        for caseId=cases
            tag=testName+"_"+caseId;
            fprintf('Simulating %s\n',tag);
            caseCfg=controllerCase(caseId);
            Motion.Roll.mode=caseCfg.rollMode;
            Motion.useDisturbance=double(caseCfg.useDisturbance);
            in=Simulink.SimulationInput(mdl);
            in=in.setModelParameter('StopTime','ref12.Time(end)');
            in=in.setVariable('Motion',Motion);
            out=sim(in);
            capture_scenario;
            assert(abs(runData.t(end)-ref12.Time(end))<1.1*Ts);
            assert(all(isfinite([runData.x runData.hy runData.ltr runData.eso]),'all'));
            [err,metrics]=trackingMetrics(runData);
            assert(metrics.SteerRate_deg_s<=rad2deg(Motion.Steer.rateMax)+1e-6, ...
                'Applied steering exceeds the rate limit.');
            save(fullfile(folder,tag+".mat"),'runData','metrics','-v7.3');
            writetable(metrics,fullfile(folder,tag+".csv"));
            fprintf('%s ',string(datetime('now'))); fprintf('Completed %s, peak Hy %.4f kN\n',tag,metrics.PeakHy_kN);
        end
    catch failure
        close_system(mdl,0);

        rethrow(failure);
    end
    close_system(mdl,0);
end
