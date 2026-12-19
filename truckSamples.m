function [t,x] = truckSamples(ts,n)
%TRUCKSAMPLES Convert To Workspace timeseries to samples-by-channels.
% A column-vector signal can be stored as n-by-1-by-N instead of N-by-n.
assert(isa(ts,'timeseries'),'Expected To Workspace format Timeseries.');
t = ts.Time(:);
data = ts.Data;
assert(~isempty(t) && all(isfinite(t)) && all(diff(t)>0) && ...
    numel(data)==n*numel(t) && all(isfinite(data(:))), ...
    'Expected %d finite channels and strictly increasing time.',n);
if ts.IsTimeFirst
    x = reshape(data,numel(t),n);
else
    x = reshape(data,n,numel(t)).';
end
end
