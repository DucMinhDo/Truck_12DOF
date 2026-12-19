function [mode,guardError] = selectDriveMode(force,speed,wheelRef,previous,p)
%SELECTDRIVEMODE Use retained torque to select hysteresis thresholds.
%#codegen
drive = p.Fx_drive_on;
brake = p.Fx_brake_on;
if previous(2) > p.Tprev_threshold
    drive = p.Fx_drive_off;
elseif sum(previous(4:9)) > p.Tprev_threshold
    brake = p.Fx_brake_off;
end

mode = double(force >= drive) - double(force <= brake);
rearSpeed = 0.5*p.rearRadius*(max(wheelRef(3),0)+max(wheelRef(4),0));
guardError = speed - rearSpeed;
if p.speedGuardTest > 0.5
    if guardError < p.ev_under
        mode = double(force > p.Fx_drive_off);
    elseif guardError > p.ev_over && mode == 1
        mode = 0;
    end
end
end
