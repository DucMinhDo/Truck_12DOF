function d = allocationDiagnostics(u,alloc,displayTau)
%ALLOCATIONDIAGNOSTICS Optional checks on the commands from capture_scenario.
% d = allocationDiagnostics(runData.u,Alloc,0.1)
% The optional display filter acts only on equivalent commanded force [N].
% Each six-column signal follows front L/R, rear L/R, trailer L/R.
if nargin < 3
    displayTau = 0;
end
validateattributes(displayTau,{'numeric'},{'scalar','real','finite','nonnegative'});
d = u;
t = u.time;

% Equivalent force from axle and group torques, not measured tyre force.
r = alloc.R6(:);
d.FxEquivalent = d.driveApplied/r(1) - d.brakeApplied*(1./r);
d.FxDisplay = d.FxEquivalent;
if displayTau > 0
    y = d.FxEquivalent;
    for k = 2:numel(t)
        dt = t(k)-t(k-1);
        y(k) = y(k-1) + dt/(displayTau+dt)*(y(k)-y(k-1));
    end
    d.FxDisplay = y;
end

% Check rated actuator limits only. Tire capacities are internal signals.
tol = 1e-8; % N m
d.torqueViolation = d.driveApplied > alloc.Tdrive_max+tol | d.driveApplied < -tol | ...
    any(d.brakeApplied > alloc.Tb_max+tol | d.brakeApplied < -tol,2);
frontRise = [false; any(diff(d.brakeApplied(:,1:2),1,1)>tol,2)];
d.interlockViolation = (d.driveApplied > alloc.interlockTorque) & frontRise;
end
