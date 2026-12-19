function [e,m,steerRate] = trackingMetrics(a)
%TRACKINGMETRICS Signed tracking errors and full-resolution run statistics.
% Normal offsets are projected onto the normal of each reference axle path.
[rear,semi] = truckAxles(a.x,a.geometry);
[r0,s0] = truckAxles(a.ref,a.geometry);
d = a.x-a.ref;
angles = d(:,[6 5]);
e = [d(:,[1 7]) rad2deg(atan2(sin(angles),cos(angles))) ...
    normalError(rear,r0) normalError(semi,s0)];
m = table(a.caseId,a.speed,'VariableNames',{'Case','Speed_mps'});
names = ["Vx_mps","Y_m","Yaw_deg","Gamma_deg","Rear_m","Trailer_m"];
for k = 1:numel(names)
    m.("RMS_"+names(k)) = sqrt(mean(e(:,k).^2));
    m.("Peak_"+names(k)) = max(abs(e(:,k)));
end
[peak,idx] = max(abs(a.hy));
m.PeakHy_kN = peak/1e3;
m.PeakTime_s = a.t(idx);
m.Margin_kN = (a.limit-peak)/1e3;
m.Exceedance_s = sum(diff(a.t).*(abs(a.hy(1:end-1))>a.limit));
m.RollT_deg = max(abs(rad2deg(a.x(:,15))));
m.RollS_deg = max(abs(rad2deg(a.x(:,17))));
m.LTRf = max(abs(a.ltr(:,1)));
m.LTRr = max(abs(a.ltr(:,2)));
m.LTRs = max(abs(a.ltr(:,3)));
m.TrailerEnd_m = e(end,6);
steerRate = rad2deg(diff(a.u.steering))./diff(a.u.time);
m.SteerRate_deg_s = max(abs(steerRate));
end

function e = normalError(p,r)
dx = gradient(r(:,1));
dy = gradient(r(:,2));
distance = hypot(dx,dy);
assert(all(distance>0),'Stationary reference axle has no local path normal.');
e = ((p(:,2)-r(:,2)).*dx-(p(:,1)-r(:,1)).*dy)./distance;
end
