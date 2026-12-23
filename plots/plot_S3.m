function [figs,metrics] = plot_S3(varargin)
%PLOT_S3 Nominal bend. Call plot_S3(B,C,D) with runs from plot_scenario.
runs = [varargin{:}];
assert(~isempty(runs) && all([runs.id]==12) && all([runs.mu]==[runs.muC]), ...
    'Supply nominal dynamic bend runs.');
[figs,metrics] = plotTracking(runs,"S3 | Bend tracking");
if nargout<2, disp(metrics); end
end
