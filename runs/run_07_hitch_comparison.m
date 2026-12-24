% Run directly or select task 7 in main.m. Does not overwrite paper plans.
hyLimit = 1500;   % N, proposed planner only.
intervals = 300;
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths;
if isempty(getenv('CASADI_MATLAB_PATH')) && isfolder('F:/Apps/Casadi')
    setenv('CASADI_MATLAB_PATH','F:/Apps/Casadi');
end
hitchResults = compareHitchPlans(hyLimit,intervals);
saveSection52(hitchResults{1});

function plans = compareHitchPlans(limit,N)
setupCasadi;
P = paperPlannerParameters();
P.N = N;
P.batch = true;
P.hyMax = limit;
road = buildCircularRoad(P.road);
s = linspace(0,road.totalLength,N+1);
[~,~,~,k] = circularRoadReference(s,road);
L = P.Trailer.Lr;
d = P.Tractor.Lr-P.Tractor.Lw;
refs = [atan((L-d)*k); wangReference(s,road,L,d)];
names = ["Proposed","Wang-based"];
plans = cell(2,1);
for i = 1:2
    P.enforceHy = i == 1;
    P.gammaRef = refs(i,:);
    fprintf('\n%s, enforceHy = %d\n',names(i),P.enforceHy);
    r = solveTruck12DynamicOCP(P,road);
    assert(r.feasible,'Rejected %s. %s',names(i),r.message);
    r.gammaRef = P.gammaRef;
    r.method = names(i);
    plans{i} = r;
    fprintf('Duration %.6f s, max X %.6f m\n',r.t(end),max(r.X(8,:)));
end
% Compare the optimized states directly, without a tracking controller.
plotComparison(plans,limit,road);
end

function gamma = wangReference(s,road,L,d)
% Wang et al. (2025), doi:10.1109/TITS.2025.3573995, Eq. (1)
% adapted to a hitch d ahead of the rear axle. Integrate in station.
% Split exactly at the curvature jumps, even between mesh points.
k = road.curvature;
rhs = @(q,g) k-(sin(g)+d*k*cos(g))/L;
arc = ode45(rhs,[road.sArcStart road.sArcEnd],0, ...
    odeset('RelTol',1e-10,'AbsTol',1e-12));
gamma = zeros(size(s));
inArc = s>road.sArcStart & s<=road.sArcEnd;
gamma(inArc) = deval(arc,s(inArc));
out = s>road.sArcEnd;
% Straight exit: dgamma/ds = -sin(gamma)/L.
gamma(out) = 2*atan(tan(arc.y(end)/2)*exp(-(s(out)-road.sArcEnd)/L));
end

function plotComparison(plans,limit,road)
colors = [0 .36 .68; .02 .48 .33];
styles = {'-','--'};
for key = ["angle","force","path"]
    f = figure('Name',char("planning_"+key),'Color','w', ...
        'Position',[80 80 680 255+300*(key=="path")]);
    ax = axes(f);
    hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    set(ax,'FontName','Times New Roman','FontSize',14);
    if key=="path"
        fill(ax,[road.xLeftPlot fliplr(road.xRightPlot)], ...
            [road.yLeftPlot fliplr(road.yRightPlot)],[.91 .93 .95], ...
            'EdgeColor','none','HandleVisibility','off');
        plot(ax,road.xCenterPlot,road.yCenterPlot,':k','HandleVisibility','off');
        axis(ax,'equal'); xlabel(ax,'X (m)'); ylabel(ax,'Y (m)');
    else
        xlabel(ax,'Time (s)'); xlim(ax,[0 26]);
        if key=="angle"
            ylabel(ax,'Hitch angle \gamma (deg)');
        else
            ylabel(ax,'Lateral hitch force H_y (kN)');
            yline(ax,[-limit limit]/1000,':k','HandleVisibility','off');
        end
    end
    for i=1:2
        r=plans{i};
        switch key
            case "path"
                x=r.X(8,:); y=r.X(7,:);
            case "angle"
                x=r.t; y=rad2deg(r.X(5,:));
            case "force"
                x=linspace(0,r.t(end),2*numel(r.t)-1);
                y=zeros(size(x));
                y(1:2:end)=r.H(2,:)/1000;
                y(2:2:end)=r.Hmid(2,:)/1000;
        end
        plot(ax,x,y,styles{i},'Color',colors(i,:),'LineWidth',1.7, ...
            'DisplayName',r.method);
    end
    legend(ax,'Location','northoutside','Orientation','horizontal','Box','off');
end
end
