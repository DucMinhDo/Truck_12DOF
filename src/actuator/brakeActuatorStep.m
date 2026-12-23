function torque = brakeActuatorStep(target,previous,speedError,p)
%BRAKEACTUATORSTEP Filter six saturated group targets with asymmetric slew.
%#codegen
tau = p.tau;
release = p.rate_down;
if speedError < p.underSpeed
    tau = p.tau_fast_release;
    release = p.rate_fast_release;
end
alpha = p.Ts/(tau+p.Ts);
torque = zeros(6,1);
for i = 1:6
    delta = alpha*(target(i)-previous(i));
    torque(i) = previous(i) + clamp(delta,-release*p.Ts,p.rate_up*p.Ts);
end
end
