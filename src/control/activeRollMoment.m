function [moment,activation] = activeRollMoment(phi,rate,previous,mode,Ts,p)
%ACTIVEROLLMOMENT Tractor roll feedback with dead zones and slew limit.
%#codegen
moment = 0;
activation = 0;
if mode < 0.5
    return
end
kp = p.Kp;
kd = p.Kd;
if mode >= 2.5
    kp = p.strongKp;
    kd = p.strongKd;
elseif mode < 1.5
    kp = 0;
end

rate = clamp(rate,-p.maxRate,p.maxRate);
lead = phi + p.lead*rate;
angleEff = lead - clamp(lead,-p.angleDead,p.angleDead);
rateEff = rate - clamp(rate,-p.rateDead,p.rateDead);
metric = abs(lead) + p.rateWeight*abs(rateEff);
activation = smoothstep01((metric-p.activationStart)/p.activationWidth);
target = activation*clamp(-kp*angleEff-kd*rateEff,-p.Mmax,p.Mmax);
filtered = previous + Ts/(p.tau+Ts)*(target-previous);
moment = clamp(rate_limit(filtered,previous,p.rateMax*Ts),-p.Mmax,p.Mmax);
end
