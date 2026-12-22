function ref15 = steeringReference(ref12,ref18,plan,Motion,steer)
% Keep the original channels intact. Append Xr, vy_r and steering command.
t=ref12.Time(:);
R=ref12.Data;
X=ref18.Data;
assert(isequal(t,ref18.Time(:)) && all(diff(t)>0) && ...
    isequal(size(R),[numel(t),12]) && isequal(size(X),[numel(t),18]), ...
    'Expected synchronized ref12 and ref18.');
v=abs(X(:,1));
if isfield(plan,'X') && size(plan.X,1)==19
    assert(numel(plan.t)==numel(t) && max(abs(plan.t(:)-t))<1e-8, ...
        'Optimized steering and reference time grids differ.');
    delta=plan.X(19,:).';
    % Old dynamic plans used ideal steering. New plans store the map
    % that converts the optimized command to effective road-wheel angle.
    if isfield(plan,'steeringCalibration')
        src=plan.steeringCalibration;
        delta=src.gain*delta+biasAt(src,v);
    end
elseif isfield(plan,'X') && size(plan.X,1)==6
    assert(numel(plan.t)==numel(t) && max(abs(plan.t(:)-t))<1e-8, ...
        'Kinematic steering and reference time grids differ.');
    delta=plan.X(6,:).';
else
    delta=atan(Motion.L*R(:,11));
end
assert(isfinite(steer.gain) && steer.gain>0,'Invalid steering gain.');
cmd=(delta-biasAt(steer,v))/steer.gain;
data=[R X(:,8) X(:,2) cmd];
assert(all(isfinite(data),'all'),'Invalid steering reference.');
ref15=timeseries(data,t,'Name','ref15');
end

function b=biasAt(s,v)
b=interp1(s.speed,s.bias,min(max(v,s.speed(1)),s.speed(end)),'linear');
end
