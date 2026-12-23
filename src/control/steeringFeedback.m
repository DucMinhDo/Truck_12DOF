function delta = steeringFeedback(kappa,pathData,artData,Motion,deltaFF)
%STEERINGFEEDBACK Reuse path and articulation errors from the yaw requests.
%#codegen
p = Motion.Steer;
sPath = pathData(1);
ePath = reshape(pathData(2:5),4,1); % yaw rate, heading, lateral position, rate
eArt = reshape(artData(2:3),2,1);   % articulation rate, angle
priority = clamp(1-abs(ePath(2))/p.headingBand,p.minPriority,1);
eArt = max(-p.hitchLimits,min(p.hitchLimits,eArt));
hitch = clamp(-priority*(p.hitchK.'*eArt),-p.hitchMax,p.hitchMax);
if nargin<5, deltaFF=atan(Motion.L*kappa); end
delta = deltaFF - p.k.'*ePath - p.h*satfun(sPath/p.b) + hitch;
end
