function plotSection54(folder,dest)
% Use only a recorded TruckSim trial and its matching Section 5.2 plan.
paths=setup_paths();
p=load(fullfile(paths.references,'section52_1500.mat'));
b=load(fullfile(folder,'tracking54.mat'));
t=b.t; r=b.ref; x=b.x; u=b.u; z=b.eso;
assert(b.cfg.truckSim && b.id=="B" && p.result.enforceHy && p.P.hyMax==1500);
assert(max(abs(r-interp1(p.ref18.Time,p.ref18.Data,min(t,p.ref18.Time(end)))),[],'all')<1e-8);
m=section54Metrics(b,p.P);
save(fullfile(folder,'metrics54.mat'),'m');
dest=fullfile(dest,'tracking');
if ~isfolder(dest), mkdir(dest); end
names={'Plan','TruckSim'};
draw('angle',t,rad2deg([r(:,5) x(:,5)]),'Hitch angle (deg)',names);
% The export describes the force on unit 2. Reverse sign for the tractor.
tt=p.result.t(:);
[th,ix]=sort([tt; (tt(1:end-1)+tt(2:end))/2]);
h=[p.result.H(2,:) p.result.Hmid(2,:)]';
draw('force',t,[interp1(th,h(ix),t) -b.fyH]/1000,'Hitch force (kN)', ...
    {'Plan H_y','TruckSim -FY\_H'});
% Return both paths to the road coordinates used in Section 5.2.
theta=p.result.X(6,1)-r(1,6);
rot=[cos(theta) -sin(theta);sin(theta) cos(theta)];
xy=rot*(x(:,[8 7])-r(1,[8 7]))'+p.result.X([8 7],1);
road=buildCircularRoad(p.P.road);
planXY=interp1(tt,p.result.X([8 7],:)',t);
draw('path',[planXY(:,1) xy(1,:)'],[planXY(:,2) xy(2,:)'],'Y (m)',names);
channels=[1 2 3 4 15 17 6];
units={'v_x (m/s)','v_y (m/s)','r_t (deg/s)','r_s (deg/s)', ...
    '\phi_t (deg)','\phi_s (deg)','\psi_t (deg)'};
files={'vx','vy','yawT','yawS','rollT','rollS','heading'};
for k=1:numel(channels)
    c=channels(k);
    y=[r(:,c) x(:,c)];
    if c>=3, y=rad2deg(y); end
    draw(files{k},t,y,units{k},names);
end
draw('steer',t,rad2deg(u(:,1)),'Steering (deg)',{});
draw('drive',t,u(:,2),'Drive torque (N m)',{});
draw('brake',t,u(:,4:9),'Brake torque (N m)',{'FL','FR','RL','RR','SL','SR'});
draw('speedObs',t,[x(:,1) z(:,1)],'v_x (m/s)',{'Measured','ESO'});
draw('speedDist',t,z(:,6),'Estimated d_v (m/s^2)',{});
draw('yawObs',t,rad2deg(z(:,12:13)),'Innovation (deg/s)',{'Tractor','Semitrailer'});
draw('yawDist',t,rad2deg(z(:,7:8)),'Estimated d_r (deg/s^2)',{'Tractor','Semitrailer'});

    function draw(file,time,y,unit,labels)
        height=225;
        if strcmp(file,'path'), height=490; end
        f=figure('Visible','off','Color','w','Position',[40 40 500 height]);
        cleanup=onCleanup(@() close(f));
        ax=axes(f); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        palette=[0 .29 .55; .82 .27 .04; .04 .48 .35; .53 .19 .68; .65 .45 .04; .2 .55 .7];
        styles={'-','--','-.',':','-','--'};
        if strcmp(file,'path')
            fill(ax,[road.xLeftPlot fliplr(road.xRightPlot)], ...
                [road.yLeftPlot fliplr(road.yRightPlot)],[.91 .93 .95], ...
                'EdgeColor','none','HandleVisibility','off');
            plot(ax,road.xCenterPlot,road.yCenterPlot,':k','HandleVisibility','off');
        end
        for j=1:size(y,2)
            plot(ax,time(:,min(j,end)),y(:,j),styles{j},'LineWidth',1.45,'Color',palette(j,:));
        end
        if strcmp(file,'path')
            axis(ax,'equal'); xlim(ax,[-30 40]); ylim(ax,[-6 72]); xlabel(ax,'X (m)');
        else
            pad=max(.00001,.09*(max(y(:))-min(y(:))));
            ylim(ax,[min(y(:))-pad max(y(:))+pad]);
            xlim(ax,[0 t(end)]); xlabel(ax,'Time (s)');
            for at=[b.cfg.start b.cfg.start+b.cfg.duration]
                xline(ax,at,':','Color',[.42 .42 .42],'HandleVisibility','off');
            end
        end
        ylabel(ax,unit);
        set(ax,'FontName','Times New Roman','FontSize',15);
        if ~isempty(labels)
            legend(ax,labels,'Location','northoutside','Orientation','horizontal', ...
                'Box','off','FontSize',13);
        end
        exportgraphics(ax,fullfile(dest,[file '.pdf']),'ContentType','vector');
    end
end
