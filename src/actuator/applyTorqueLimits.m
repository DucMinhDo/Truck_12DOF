function [drive,brake] = applyTorqueLimits(driveFiltered,brakeFiltered,capacity,previous,p)
%APPLYTORQUELIMITS Enforce current grip after filtering, then interlock.
%#codegen
% Each front group receives half of the common drive torque. A fall in
% available grip must take effect even when it exceeds the normal release slew.
frontLimit = 2*p.R6(1)*min(capacity(1),capacity(2));
drive = clamp(driveFiltered,0,min(p.Tdrive_max,frontLimit));
brake = zeros(6,1);
for i = 1:6
    limit = min(p.Tb_max,p.R6(i)*capacity(i));
    if i <= 2 && drive > p.interlockTorque
        % Allow residual front braking to fall, but never to build against drive.
        limit = min(limit,previous(i+3));
    end
    brake(i) = clamp(brakeFiltered(i),0,limit);
end
end
