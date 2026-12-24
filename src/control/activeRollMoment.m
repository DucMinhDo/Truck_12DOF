function [moment,activation,sRoll] = activeRollMoment(phi,rate,previous,mode,Ts,p)
% Tractor roll sliding mode in model coordinates. TruckSim reverses sign once.
%#codegen
sRoll=rate+p.lambda*phi;
activation=double(mode~=0);
moment=0;
if mode==0
    return
end
% sign(B_R)=+1 in the model frame. Only one slew limiter.
target=clamp(-p.KR*sRoll-p.Ksw*tanh(sRoll/p.width),-p.Mmax,p.Mmax);
moment=rate_limit(target,previous,p.rateMax*Ts);
end
