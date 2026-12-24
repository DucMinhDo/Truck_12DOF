function saveTruckSimRun(out,ref18,cfg,id,Ts)
[t,x]=truckSamples(out.tsFeedback,18);
[te,eso]=truckSamples(out.truckESO,15);
[tu,u]=truckSamples(out.u,9);
[tf,extra]=truckSamples(out.tsExtra,14);
assert(isequal(t,tf));
fz=extra(:,9:14);
left=fz(:,1:2:5);
right=fz(:,2:2:6);
valid=left+right>1;
ltr=(left-right)./max(left+right,1);
ltr(~valid)=NaN;
assert(all(valid(t>=0.1,:),'all'),'Invalid TruckSim axle loads.');
[tr,r]=truckSamples(ref18,18);
assert(isequal(t,te,tu) && abs(t(end)-tr(end))<=1.1*Ts && t(1)==0, ...
    'Incomplete TruckSim run or inconsistent sample times.');
ref=interp1(tr,r,min(t,tr(end)));
assert(all(isfinite(ref),'all'));
if cfg.scenario==12
    [th,fyH]=truckSamples(out.tsHitch,1);
    assert(isequal(t,th) && all(isfinite(fyH)));
    file=fullfile(cfg.folder,'tracking54.mat');
    save(file,'cfg','id','t','x','ref','eso','u','fz','ltr','fyH','-v7.3');
else
    file=fullfile(cfg.folder,"mass100_"+id+".mat");
    save(file,'cfg','id','t','x','ref','eso','u','fz','ltr','-v7.3');
end
fprintf('Saved %s\n',file);
end
