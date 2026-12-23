function [torque,stage] = driveActuatorStep(target,previous,speedError,stagePrev,p)
%DRIVEACTUATORSTEP Filter the front-axle target and limit its slew.
%#codegen
% previous is the last applied axle torque. The optional first filter has
% its own Unit Delay so restarts and multiple instances keep separate states.
stage = 0;
tau = p.tau_nominal;
rate = p.rate_nominal;
if target <= 0
    % Coast or brake. Reset the optional target filter immediately.
    tau = p.tau_release;
    rate = p.rate_release;
    if speedError > p.ev_release
        tau = p.tau_overspeed;
    end
elseif p.smoothMode == 2
    z = clamp((speedError-p.fastError)/(p.quietError-p.fastError),0,1);
    weight = z*z*(3-2*z);
    tauTarget = p.tau_target_fast + weight*(p.tau_target_quiet-p.tau_target_fast);
    tau = p.tau_drive_fast + weight*(p.tau_drive_quiet-p.tau_drive_fast);
    stage = stagePrev + p.Ts/(tauTarget+p.Ts)*(target-stagePrev);
    target = stage;
end
filtered = previous + p.Ts/(tau+p.Ts)*(target-previous);
torque = max(0,rate_limit(filtered,previous,rate*p.Ts));
end
