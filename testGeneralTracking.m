function testGeneralTracking
% Fast checks of moving-frame feedback and command calibration without Simulink.
road_condition=1;
sim_para;
control_para;
t=[0;1;2];
X=zeros(3,18); X(:,1)=4; X(:,2)=0.3; X(:,3)=0.2;
X(:,6)=[0;pi/2;2*pi/3]; X(:,7)=4; X(:,8)=-2;
R=zeros(3,12); R(:,[1 3 5 6])=X(:,[1 7 6 3]); R(:,11)=[-.04;0;.04];
r12=timeseries(R,t); r18=timeseries(X,t);
ref=steeringReference(r12,r18,struct(),Motion,Steering);
for k=1:3
    x=X(k,:).'; r=ref.Data(k,:).';
    [y,~]=pathTrackingSMC(x,r,Motion);
    assert(max(abs(y))<1e-10)
    % Apply the same 2 m along-track and -0.4 m lateral shift at each heading.
    h=x(6);
    x(8)=x(8)+2*cos(h)+.4*sin(h);
    x(7)=x(7)+2*sin(h)-.4*cos(h);
    y=pathTrackingSMC(x,r,Motion);
    assert(abs(y(4)+.4)<1e-10 && abs(y(5)+.4)<1e-10)
end
b=interp1(Steering.speed,Steering.bias,4);
angle=atan(Motion.L*R(:,11));
assert(max(abs(Steering.gain*ref.Data(:,15)+b-angle))<1e-12);
for n=[6 19]
    plan=struct('X',zeros(n,3),'t',t);
    plan.X(n,:)=angle.';
    r=steeringReference(r12,r18,plan,Motion,Steering);
    assert(max(abs(r.Data(:,15)-ref.Data(:,15)))<1e-12);
end
plan.steeringCalibration=Steering;
r=steeringReference(r12,r18,plan,Motion,Steering);
assert(max(abs(r.Data(:,15)-angle))<1e-12,'Steering was compensated twice.');
assert(isequal(r.Data(:,1:12),R));
disp('General tracking reference and error tests passed.');
end
