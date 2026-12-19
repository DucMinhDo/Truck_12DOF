function [figs,metrics] = plot_S2(files)
%PLOT_S2 Load accepted A/B plans, including optional force-bound sweeps.
% plot_S2
% plot_S2(["B2.mat","B3.mat","B4.mat","B5.mat"])
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'casadi_circular_curve_planner'),'-end');
if nargin==0
    files = fullfile(root,["Hy12DOF_unbounded_results.mat","Hy12DOF_Casadi_results.mat"]);
    missing = ~isfile(files);
    if any(missing)
        warning('Missing plan(s) %s. Plotting available cases only.',strjoin(files(missing),', '));
    end
    files = files(~missing);
end
files = string(files);
assert(~isempty(files) && all(isfile(files(:))),'Supply existing A/B plan files.');
traces = cell(numel(files),3);
for k = 1:numel(files)
    data = load(files(k),'result','P','road');
    r = data.result;
    p = data.P;
    road = data.road;
    assert(r.feasible,'Rejected plan in %s.',files(k));
    % The original archive predates enforceHy and contains the bounded solution.
    limit = NaN;
    label = "A (unbounded)";
    if ~isfield(r,'enforceHy') || r.enforceHy
        limit = p.hyMax/1000;
        label = string(sprintf('B (%g kN)',limit));
    end
    t = r.t(:);
    q = r.station(:);
    g = [p.Tractor.Lr p.Tractor.Lw p.Trailer.Lr];
    [rear,semi] = truckAxles(r.X.',g);
    offsets = [roadOffset(rear,q,road) roadOffset(semi,q-(g(3)-g(1)+g(2)),road)];
    % Interleave node and midpoint reactions in chronological order.
    th = [t; (t(1:end-1)+t(2:end))/2];
    hy = [r.H(2,:) r.Hmid(2,:)].'/1e3;
    [th,order] = sort(th);
    hy = hy(order);
    gamma = rad2deg(r.X(5,:)).';
    traces(k,:) = {label,{t,th,q,q,t,t}, ...
        {r.X(1,:).',hy,offsets(:,1),offsets(:,2),gamma,rad2deg(r.X(19,:)).'}};
    stats = table(label,limit,t(end)-t(1),min(r.X(1,:)),max(abs(hy)), ...
        max(abs(gamma)),max(abs(offsets(:,1))),max(abs(offsets(:,2))), ...
        optional(r,'iterations'),optional(r,'solveSeconds'), ...
        'VariableNames',{'Plan','Limit_kN','Duration_s','MinSpeed_mps','PeakHy_kN', ...
        'Gamma_deg','Rear_m','Trailer_m','Iterations','Solve_s'});
    if k==1, metrics = stats; else, metrics = [metrics;stats]; end %#ok<AGROW>
end
[figs.plan,ax] = truckPanel("S2 | Planned motion and hitch force", ...
    {'v_x (m/s)','H_y (kN)','Rear offset (m)','Trailer offset (m)', ...
    '\gamma (deg)','\delta (deg)'},traces, ...
    {'Time (s)','Time (s)','Station (m)','Station (m)','Time (s)','Time (s)'});
b = sortrows(metrics(isfinite(metrics.Limit_kN),:),'Limit_kN');
if height(b)==1
    yline(ax(2),[-1 1]*b.Limit_kN,'k:','HandleVisibility','off');
elseif height(b)>1
    assert(numel(unique(b.Limit_kN))==height(b),'Provide one plan per bound for the sweep.');
    values = [b.Duration_s b.MinSpeed_mps b.PeakHy_kN b.Gamma_deg b.Iterations b.Solve_s];
    [figs.sweep,ax] = truckPanel("S2 | Force-bound sweep", ...
        {'Duration (s)','Min v_x (m/s)','Peak |H_y| (kN)', ...
        'Peak |\gamma| (deg)','IPOPT iterations','Solve time (s)'}, ...
        {'Case B',b.Limit_kN,values},repmat({'Force bound (kN)'},1,6));
    set(findobj(ax,'Type','line'),'Marker','o');
    for j = 5:6
        if all(isnan(values(:,j)))
            text(ax(j),.5,.5,'Not recorded','Units','normalized','HorizontalAlignment','center');
        end
    end
end
if nargout<2, disp(metrics); end
end

function e = roadOffset(xy,s,road)
[x,y,psi] = circularRoadReference(s,road);
e = -(xy(:,1)-x).*sin(psi)+(xy(:,2)-y).*cos(psi);
end

function value = optional(r,name)
value = NaN;
if isfield(r,name), value = r.(name); end
end
