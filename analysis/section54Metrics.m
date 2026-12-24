function m=section54Metrics(b,P)
t=b.t; x=b.x; r=b.ref; u=b.u; d=b.eso;
e=x-r;
normal=e(:,7).*cos(r(:,6))-e(:,8).*sin(r(:,6));
peak=@(v) max(abs(v),[],1);
during=t>=b.cfg.start & t<=b.cfg.start+b.cfg.duration;
tail=t>=t(end)-1;
m.duration=t(end);
m.speedPeak=peak(e(:,1));
m.speedPulse=peak(e(during,1));
m.speedBefore=mean(e(t>=b.cfg.start-1 & t<b.cfg.start,1));
m.speedAfter=mean(e(t>=b.cfg.start+b.cfg.duration+1 & t<b.cfg.start+b.cfg.duration+2,1));
m.speedMin=min(e(during,1));
m.distMin=min(d(during,6));
m.driveBefore=mean(u(t>=b.cfg.start-1 & t<b.cfg.start,2));
m.drivePulse=peak(u(during,2));
m.speedTail=peak(e(tail,1));
m.speedRMS=sqrt(mean(e(:,1).^2));
m.normalPeak=peak(normal);
m.normalTail=peak(normal(tail));
m.normalRMS=sqrt(mean(normal.^2));
m.gammaError=rad2deg(peak(e(:,5)));
m.gamma=rad2deg(peak(x(:,5)));
m.hitchExport=peak(b.fyH)/1000;
m.steer=rad2deg(peak(u(:,1)));
m.slew=rad2deg(peak(diff(u(:,1))./diff(t)));
m.drive=peak(u(:,2));
m.brake=max(abs(u(:,4:9)),[],'all');
m.rollMoment=peak(u(:,3));
m.roll=rad2deg(peak(x(:,[15 17])));
m.yawError=rad2deg(peak(e(:,3:4)));
m.estimated=peak(d(:,6:8));
m.innovation=peak(d(:,11:13));
m.minWheelLoad=min(b.fz(t>.1,:),[],'all');
m.maxLTR=max(abs(b.ltr(t>.1,:)),[],'all');
m.dEquivalent=b.cfg.amplitude/P.Wheel.Rf/(P.Tractor.M+P.Trailer.M);
disp(m)
assert(m.steer<=rad2deg(P.deltaMax)+1e-5 && m.slew<=rad2deg(P.rateMax)+1e-4 ...
    && m.drive<=P.driveMax && m.brake<=P.brakeMax && m.rollMoment<1e-6, ...
    'Check steering, drive, brake or passive roll configuration.');
assert(m.minWheelLoad>0 && all(m.estimated<[12 5 2]) && m.gamma<rad2deg(P.gammaMax), ...
    'Check wheel unloading, disturbance clipping or articulation.');
end
