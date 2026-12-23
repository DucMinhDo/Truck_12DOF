% Run directly or select task 7 in main.m. Does not overwrite paper plans.
hyLimit = 3000;   % N. Try 2000 for a tighter bound.
intervals = 300;
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths;
if isempty(getenv('CASADI_MATLAB_PATH')) && isfolder('F:/Apps/Casadi')
    setenv('CASADI_MATLAB_PATH','F:/Apps/Casadi');
end
hitchResults = compareHitchPlans(hyLimit,intervals);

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
refs = [atan((L-d)*k);
        asin(L*k./hypot(1,d*k))-atan(d*k);
        wangReference(s,road,L,d)];
names = ["Proposed","Steady-state","Wang-based"];
plans = cell(3,2);
for j = 1:2
    P.enforceHy = j==2;
    for i = 1:3
        P.gammaRef = refs(i,:);
        if P.enforceHy, P.initialPlan = plans{i,1}; end
        fprintf('\n%s, enforceHy = %d\n',names(i),P.enforceHy);
        r = solveTruck12DynamicOCP(P,road);
        assert(r.feasible,'Rejected %s, enforceHy=%d. %s',names(i),P.enforceHy,r.message);
        r.gammaRef = P.gammaRef;
        r.method = names(i);
        plans{i,j} = r;
    end
end
plotComparison(plans,limit);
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

function plotComparison(plans,limit)
figure('Name','12-DOF hitch comparison','Color','w','Position',[80 80 1100 740]);
tl = tiledlayout(2,1,'TileSpacing','compact');
a = nexttile(tl); hold(a,'on'); grid(a,'on');
b = nexttile(tl); hold(b,'on'); grid(b,'on');
colors = [0 .36 .68; .82 .29 .04; .02 .52 .36];
styles = {'-','--'};
labels = ["unbounded",compose("%.2g kN",limit/1000)];
for j = 1:2
    for i = 1:3
        r = plans{i,j};
        opts = {'Color',colors(i,:),'LineStyle',styles{j},'LineWidth',1.6, ...
            'DisplayName',r.method+" | "+labels(j)};
        plot(a,r.t,rad2deg(r.X(5,:)),opts{:});
        % Include the reaction evaluated at the mean state and input.
        t = linspace(0,r.t(end),2*numel(r.t)-1);
        force = zeros(size(t));
        force(1:2:end) = r.H(2,:);
        force(2:2:end) = r.Hmid(2,:);
        plot(b,t,force/1000,opts{:});
    end
end
yline(b,[-limit limit]/1000,':k','HandleVisibility','off');
ylabel(a,'Hitch angle \gamma (deg)');
ylabel(b,'Lateral hitch force H_y (kN)');
xlabel(b,'Time (s)');
linkaxes([a b],'x');
lg = legend(a,'NumColumns',3,'Box','off');
lg.Layout.Tile = 'north';
end
