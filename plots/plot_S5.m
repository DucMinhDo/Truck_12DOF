function [figs,metrics] = plot_S5(varargin)
%PLOT_S5 Compare B/D runs at one or several DLC reference speeds.
% plot_S5(B,D) or plot_S5([B1 B2 B3 B4],[D1 D2 D3 D4])
% plot_S5("bend",B,D) for a supplied reversed-bend reference.
if nargin>1 && isequal(varargin{1},"bend")
    runs = [varargin{2:end}];
    assert(all([runs.id]==12),'Supply dynamic bend runs for S5b.');
    [figs,metrics] = plotTracking(runs,"S5b | Reversed bend");
    if nargout<2, disp(metrics); end
    return
end
runs = [varargin{:}];
assert(~isempty(runs),'Supply runs from plot_scenario.');
assert(all([runs.id]==11),'Do not mix a bend and a double lane change.');
assert(all([runs.mu]==runs(1).mu) && all([runs.muC]==runs(1).muC) && ...
    all([runs.limit]==runs(1).limit),'Keep friction and force threshold fixed.');
if numel(unique([runs.speed]))==1
    [figs,metrics] = plotTracking(runs);
else
    for k = 1:numel(runs)
        [~,row] = trackingMetrics(runs(k));
        if k==1, metrics = row; else, metrics = [metrics;row]; end %#ok<AGROW>
    end
    metrics = sortrows(metrics,{'Case','Speed_mps'});
    cases = unique(metrics.Case);
    traces = cell(numel(cases),3);
    for k = 1:numel(cases)
        m = metrics(metrics.Case==cases(k),:);
        assert(height(m)==numel(unique(m.Speed_mps)),'Repeated speed in case %s.',cases(k));
        traces(k,:) = {"Case "+cases(k),m.Speed_mps, ...
            [m.RollT_deg m.RollS_deg m.PeakHy_kN m.LTRf m.LTRr m.LTRs]};
    end
    [figs.sweep,ax] = truckPanel(sprintf('S5 | Double lane change | mu = %.2f',runs(1).mu), ...
        {'Peak |\phi_t| (deg)','Peak |\phi_s| (deg)','Peak |H_y| (kN)', ...
        'Peak |LTR_f|','Peak |LTR_r|','Peak |LTR_s|'}, ...
        traces,repmat({'Reference speed (m/s)'},1,6));
    set(findobj(ax,'Type','line'),'Marker','o');
    yline(ax(3),runs(1).limit/1e3,'k:','HandleVisibility','off');
end
if nargout<2, disp(metrics); end
end
