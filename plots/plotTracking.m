function [figs,metrics] = plotTracking(runs,caption)
%PLOTTRACKING Plot one run or paired cases with the same reference.
% [figs,metrics] = plotTracking([B C D])
% [figs,metrics] = plotTracking([B C],"S4 | Payload mismatch")
base = runs(1);
if nargin<2, caption = base.title; end
caption = string(caption)+sprintf('  |  mu = %.2f, mu_c = %.2f',base.mu,base.muC);
if base.id==11, caption = caption+sprintf('  |  %.2f m/s',base.speed); end
n = numel(runs);
motion = cell(n+1,3);
errors = cell(n,3);
loads = cell(n,3);
observer = cell(n,3);
control = cell(n,3);
motion(1,:) = pathTrace("Reference",base.t,base.ref,base.geometry);
for k = 1:n
    a = runs(k);
    assert(a.id==base.id && a.mu==base.mu && a.muC==base.muC && ...
        a.limit==base.limit && isequal(a.t,base.t) && isequal(a.ref,base.ref), ...
        'Use matched runs with the same reference, time grid, friction and force limit.');
    label = "Case "+a.caseId;
    motion(k+1,:) = pathTrace(label,a.t,a.x,a.geometry);
    [e,stats,steerRate] = trackingMetrics(a);
    if k==1, metrics = stats; else, metrics = [metrics;stats]; end %#ok<AGROW>
    errors(k,:) = {label,a.t,e};
    loads(k,:) = {label,a.t,[a.hy/1e3 rad2deg(a.x(:,[15 17])) a.ltr]};
    observer(k,:) = {label,a.t,[a.eso(:,11) rad2deg(a.eso(:,12:15))]};
    u = a.u;
    [modeTime,mode] = stairs(u.time,u.mode);
    control(k,:) = {label,{u.time,u.time(2:end),u.time,u.time,u.time,modeTime}, ...
        {rad2deg(u.steering),steerRate,u.rollMoment/1e3,u.driveApplied/1e3, ...
        sum(u.brakeApplied,2)/1e3,mode}};
end

figs.motion = truckPanel(caption+" | Tracking", ...
    {'Rear Y (m)','Trailer Y (m)','v_x (m/s)','Y (m)','\psi (deg)','\gamma (deg)'}, ...
    motion,{'Rear X (m)','Trailer X (m)','Time (s)','Time (s)','Time (s)','Time (s)'});
figs.errors = truckPanel(caption+" | Tracking errors", ...
    {'e_v (m/s)','e_Y (m)','e_\psi (deg)','e_\gamma (deg)', ...
    'Rear normal (m)','Trailer normal (m)'},errors);
[figs.loads,ax] = truckPanel(caption+" | Hitch and load transfer", ...
    {'H_y (kN)','\phi_t (deg)','\phi_s (deg)','LTR_f','LTR_r','LTR_s'},loads);
yline(ax(1),[-1 1]*base.limit/1e3,'k:','HandleVisibility','off');
[figs.control,ax] = truckPanel(caption+" | Applied commands", ...
    {'\delta (deg)','d\delta/dt (deg/s)','M_a (kN m)','T_d (kN m)', ...
    'Total T_b (kN m)','Mode'},control);
yticks(ax(6),[-1 0 1]);
yticklabels(ax(6),{'Brake','Coast','Drive'});
ylim(ax(6),[-1.2 1.2]);
figs.eso = truckPanel(caption+" | Observer innovations", ...
    {'v_x (m/s)','r_t (deg/s)','r_s (deg/s)','p_t (deg/s)','p_s (deg/s)'},observer);
if n==1
    figs.allocation = allocationFigure(base.u,caption+" | Case "+base.caseId);
end
end

function row = pathTrace(label,t,X,g)
[rear,semi] = truckAxles(X,g);
row = {label,{rear(:,1),semi(:,1),t,t,t,t}, ...
    [rear(:,2) semi(:,2) X(:,[1 7]) rad2deg(X(:,[6 5]))]};
end

function f = allocationFigure(u,caption)
% Compare the two Fx channels, then T_target against the applied command u.
before = [u.FxRequested u.driveTarget axleTotals(u.brakeTarget)];
after = [u.FxLimited u.driveApplied axleTotals(u.brakeApplied)];
f = truckPanel(caption+" | Force and torque allocation", ...
    {'F_x (kN)','T_d (kN m)','Front T_b (kN m)','Rear T_b (kN m)', ...
    'Trailer T_b (kN m)','Total T_b (kN m)'}, ...
    {'Requested force / target torque',u.time,before/1e3
     'Limited force / applied torque',u.time,after/1e3});
end

function totals = axleTotals(brakes)
% Front L/R, rear L/R, trailer L/R in both brake vectors.
axles = brakes(:,1:2:5)+brakes(:,2:2:6);
totals = [axles sum(axles,2)];
end
