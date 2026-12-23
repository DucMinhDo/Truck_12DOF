function plotTruck12DynamicResults(r,P,road)
t=r.t; X=r.X; status='CasADi solution'; if ~r.feasible, status='INFEASIBLE / DEBUG iterate'; end
names={'vx [m/s]','vy [m/s]','rt [rad/s]','rs [rad/s]','gamma [deg]','psi [deg]','Y [m]','X [m]','omega FL [rad/s]','omega FR [rad/s]','omega RL [rad/s]','omega RR [rad/s]','omega SL [rad/s]','omega SR [rad/s]','phi t [deg]','pt [rad/s]','phi s [deg]','ps [rad/s]','delta [deg]'};
figure('Name',status); tiledlayout(5,4); for i=1:19, nexttile; y=X(i,:); if ismember(i,[5,6,15,17,19]),y=rad2deg(y);end; plot(t,y); grid on; title(names{i}); xlabel('s'); end
figure('Name',['Hitch forces - ' status]); subplot(2,1,1); plot(t,r.H(1,:)/1000); ylabel('Hx [kN]');grid on; subplot(2,1,2); plot(t,r.H(2,:)/1000); hold on; plot((t(1:end-1)+t(2:end))/2,r.Hmid(2,:)/1000,'.'); yline(P.hyMax/1000,'r--'); yline(-P.hyMax/1000,'r--'); ylabel('Hy [kN]');xlabel('s');grid on;
figure('Name',['Inputs - ' status]); subplot(3,1,1);plot(t,rad2deg(r.U(1,:)));ylabel('steer rate [deg/s]');grid on;subplot(3,1,2);plot(t,r.U(2,:));ylabel('Td [Nm]');grid on;subplot(3,1,3);plot(t,r.U(3:8,:)');ylabel('Tb [Nm]');xlabel('s');grid on;
figure('Name',['Loads - ' status]);subplot(2,1,1);plot(t,r.Fz'/1000);ylabel('Fz [kN]');grid on;subplot(2,1,2);plot(t,r.LTR');ylabel('LTR');xlabel('s');grid on;
figure('Name',['Path - ' status]);plot(road.xLeftPlot,road.yLeftPlot,'k--',road.xRightPlot,road.yRightPlot,'k--');hold on; psi=X(6,:); ga=X(5,:); rear=X([8,7],:)-P.Tractor.Lr*[cos(psi);sin(psi)]; trailer=rear+(P.Tractor.Lr-P.Tractor.Lw)*[cos(psi);sin(psi)]-P.Trailer.Lr*[cos(psi-ga);sin(psi-ga)];plot(X(8,:),X(7,:),rear(1,:),rear(2,:),trailer(1,:),trailer(2,:));axis equal;grid on;legend('Left','Right','Tractor CG','Rear axle','Trailer axle');xlabel('X [m]');ylabel('Y [m]');
end
