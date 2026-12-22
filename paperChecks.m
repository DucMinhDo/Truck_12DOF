function paperChecks(folder)
% Checks on unfiltered logs. Discrete mode occupancy excludes the final sample.
if nargin==0, folder=fullfile(fileparts(mfilename('fullpath')),'paper_results'); end
road_condition=1;
sim_para;
control_para;
rows=table();
for f=dir(fullfile(folder,'*_?.mat'))'
    if startsWith(f.name,'plan'), continue; end
    file=fullfile(folder,f.name);
    data=load(file,'runData','metrics');
    d=data.runData;
    [e,m]=trackingMetrics(d);
    assert(isequaln(m,data.metrics));
    assert(all(isfinite([e d.x d.ltr d.eso d.hy]),'all'));
    a=allocationDiagnostics(d.u,Alloc);
    assert(max(abs(d.t-a.time))<1e-8);
    dt=diff(a.time);
    assert(max(abs(dt-Ctrl.Ts))<1e-8);
    m.Test=erase(string(f.name),'.mat');
    m.Friction=d.mu; m.ControllerFriction=d.muC;
    m.Drive_s=sum(dt(a.mode(1:end-1)==1));
    m.Brake_s=sum(dt(a.mode(1:end-1)==-1));
    m.Coast_s=sum(dt(a.mode(1:end-1)==0));
    m.TorqueViolations=nnz(a.torqueViolation);
    m.InterlockViolations=nnz(a.interlockViolation);
    m.MaxForceClipping_N=max(abs(a.FxRequested-a.FxLimited));
    m.MaxDriveLag_Nm=max(abs(a.driveTarget-a.driveApplied));
    m.MaxBrakeLag_Nm=max(abs(a.brakeTarget-a.brakeApplied),[],'all');
    m.MaxMoment_Nm=max(abs(a.rollMoment));
    m.InnovationRMS=sqrt(mean(d.eso(:,11:15).^2,1));
    m.InitialStateError=norm(d.x(1,1:8)-d.ref(1,1:8));
    m.EndTime_s=d.t(end);
    if d.caseId~="D", assert(m.MaxMoment_Nm<1e-6); end
    if startsWith(f.name,'nominal')
        i=1:10:height(a);
        commands=table(a.time(i),a.FxRequested(i),a.FxLimited(i),a.driveTarget(i),a.driveApplied(i),...
            sum(a.brakeTarget(i,:),2),sum(a.brakeApplied(i,:),2),a.mode(i),...
            'VariableNames',{'time','requested','limited','drive','driveApplied','brake','brakeApplied','mode'});
        writetable(commands,fullfile(folder,m.Test+"_commands.csv"));
    end
    rows=[rows;m]; %#ok<AGROW>
end
rows=movevars(rows,'Test','Before','Case');
writetable(rows,fullfile(folder,'tracking_summary.csv'));
disp(rows(:,{'Test','PeakHy_kN','Peak_Rear_m','MaxMoment_Nm','Exceedance_s'}))
end
