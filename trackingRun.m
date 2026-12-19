function a = trackingRun(out,ref,id,caseId,mu,muC,T,S,limit)
%TRACKINGRUN Collect one completed run in SI units, independent of workspace.
required = {'truckState','truckLTR','truckHy','truckESO','u','Fx','T_target','mode'};
if isstruct(out), names = fieldnames(out); else, names = who(out); end
missing = setdiff(required,names,'stable');
if ~isempty(missing)
    error('trackingRun:MissingOutputs', ...
        'Missing To Workspace signals (%s). Reopen the updated model and run main.m.', ...
        strjoin(missing,', '));
end
a.id = id;
a.caseId = upper(string(caseId));
a.mu = mu;
a.muC = muC;
a.limit = limit;
a.geometry = [T.Lr T.Lw S.Lr];
switch id
    case 11
        a.title = "S5 | Double lane change";
    case 12
        a.title = "S3 | Bend tracking";
        if abs(mu-muC)>1e-9
            a.title = "S4 | Friction mismatch";
        end
    case 13
        a.title = "Scenario 13 | Bend tracking";
    otherwise
        error('Unknown scenario %d.',id);
end
[t,X] = truckSamples(out.truckState,18);
[tr,R] = truckSamples(ref,18);
a.speed = max(R(:,1));
if id==11, a.speed = R(end,1); end % Cruise speed after the initial ramp.
% Use the common time interval. Do not extrapolate a shortened run.
keep = t>=tr(1) & t<=tr(end);
assert(nnz(keep)>1,'No overlap with reference.');
a.t = t(keep);
a.x = X(keep,:);
a.ref = interpolate(tr,R,a.t);
a.ltr = align(out.truckLTR,3,a.t);
a.hy = align(out.truckHy,1,a.t);
a.eso = align(out.truckESO,15,a.t);
a.u = commandTable(out);
end

function u = commandTable(out)
% All four sinks sample at Ctrl.Ts. Never interpolate the discrete mode.
[t,applied] = truckSamples(out.u,9);
[tf,force] = truckSamples(out.Fx,2);
[tt,target] = truckSamples(out.T_target,7);
[tm,mode] = truckSamples(out.mode,1);
assert(numel(t)>1 && isequal(t,tf,tt,tm),'trackingRun:CommandTimes', ...
    'Check Ctrl.Ts and decimation on u, Fx, T_target and mode.');
u = table(t,applied(:,1),applied(:,2),applied(:,3),applied(:,4:9), ...
    force(:,1),force(:,2),target(:,1),target(:,2:7),mode, ...
    'VariableNames',{'time','steering','driveApplied','rollMoment','brakeApplied', ...
    'FxRequested','FxLimited','driveTarget','brakeTarget','mode'});
end

function y = align(ts,n,t)
[s,x] = truckSamples(ts,n);
y = interpolate(s,x,t);
end

function y = interpolate(s,x,t)
if isequal(s,t)
    y = x;
else
    y = interp1(s,x,t,'linear');
    assert(all(isfinite(y(:))),'Signal does not cover the tracking interval.');
end
end
