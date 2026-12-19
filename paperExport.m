function paperExport
% Export only accepted solutions and completed simulations. Use full-rate
% logged signals for statistics, subsample only for plotting.
addpath('casadi_circular_curve_planner');
if exist('casadi.Opti','class')~=8
    location=getenv('CASADI_MATLAB_PATH');
    if isempty(location), location='D:/Apps/Casadi'; end
    addpath(location);
end
checkCasadiInstallation();
folder=fullfile(fileparts(mfilename('fullpath')),'paper_results');
files=dir(fullfile(folder,'*.mat'));
plans=table();
for f=files'
    tag=erase(f.name,'.mat');
    if contains(tag,'rejected'), continue; end
    csv=fullfile(folder,[tag '_series.csv']);
    input=fullfile(folder,f.name);
    old=dir(csv);
    if ~isempty(old) && old.datenum>=f.datenum
        if startsWith(tag,'plan')
            m=readtable(fullfile(folder,[tag '.csv']));
            plans=appendPlan(plans,m,tag);
        end
        continue
    end
    fprintf('Exporting %s\n',tag);
    a=load(input);
    if isfield(a,'result')
        r=a.result; p=a.P; road=a.road;
        assert(r.feasible);
        g=[p.Tractor.Lr p.Tractor.Lw p.Trailer.Lr];
        [pr,ps]=truckAxles(r.X.',g);
        q=r.station(:);
        qs=q-(g(3)-g(1)+g(2));
        if isfield(r,'trailerStation'), qs=r.trailerStation(:); end
        [x,y,h]=circularRoadReference(q,road);
        [xs,ys,hs]=circularRoadReference(qs,road);
        er=(pr(:,2)-y).*cos(h)-(pr(:,1)-x).*sin(h);
        es=(ps(:,2)-ys).*cos(hs)-(ps(:,1)-xs).*sin(hs);
        t=r.t(:);
        hm=[r.Hmid(2,:) r.H(2,end)]'/1000;
        curves=table(t,q,r.X(1,:)',r.H(2,:)'/1000,hm,er,es,rad2deg(r.X(5,:))', ...
            pr(:,1),pr(:,2),ps(:,1),ps(:,2),x,y,'VariableNames',...
            {'t','s','v','hy','mid','rear','semi','gamma','xr','yr','xs','ys','x','y'});
        edges=[road.xLeftPlot(:) road.yLeftPlot(:) road.xRightPlot(:) road.yRightPlot(:)];
        writematrix(edges,fullfile(folder,[tag '_edges.csv']));
        defect=diff(r.X,1,2)-(r.DX(:,1:end-1)+r.DX(:,2:end))*t(end)/(2*p.N);
        m=table(t(end),min(r.X(1,:)),r.peakHy/1000,r.peakGamma,max(abs(er)),max(abs(es)),...
            r.iterations,r.solveSeconds,r.maxConstraintViolation,max(abs(defect./p.stateScale),[],'all'),...
            'VariableNames',{'Duration','Vmin','Peak','Gamma','Rear','Semi','Iterations','Seconds','Violation','Defect'});
        if ~isfield(road,'secondStart') && (p.hyMax==3000 || p.hyMax==2000)
            [m.Peak1,m.End1]=replay(r,p,.001);
            [m.Peak2,m.End2]=replay(r,p,.0005);
        end
        writetable(m,fullfile(folder,[tag '.csv']));
        plans=appendPlan(plans,m,tag);
    else
        d=a.runData;
        [e,m]=trackingMetrics(d);
        [pr,ps]=truckAxles(d.x,d.geometry);
        [rr,rs]=truckAxles(d.ref,d.geometry);
        assert(all(isfinite([e d.u{:,:}]),'all'));
        keep=unique([1:10:numel(d.t) numel(d.t)]);
        curves=array2table([d.t d.x(:,1) d.ref(:,1) d.hy/1000 e(:,5:6) ...
            rad2deg(d.x(:,[15 17])) d.ltr pr ps rr rs rad2deg(d.x(:,5)) d.eso(:,11:15) ...
            d.u.FxRequested/1000 d.u.FxLimited/1000 d.u.mode d.u.rollMoment/1000],...
            'VariableNames',{'t','v','vref','hy','rear','semi','rollt','rolls','lf','lr','ls',...
            'xr','yr','xs','ys','xr0','yr0','xs0','ys0','gamma','ev','ert','ers','ept','eps',...
            'fReq','fLim','mode','moment'});
        curves=curves(keep,:);
    end
    writetable(curves,csv);
end
if ~isempty(plans), writetable(plans,fullfile(folder,'planning_summary.csv')); end
end

function plans=appendPlan(plans,m,tag)
values=sscanf(tag,'plan%d_%d_%d');
m.Plan=string(tag);
m.Bound_kN=values(1);
if values(1)==0, m.Bound_kN=NaN; end
m.Intervals=values(2);
m.Reversed=logical(values(3));
if ~ismember('Peak1',m.Properties.VariableNames)
    m.Peak1=NaN; m.End1=NaN; m.Peak2=NaN; m.End2=NaN;
end
m=movevars(m,{'Plan','Bound_kN','Intervals','Reversed'},'Before',1);
plans=[plans;m];
end

function [peak,terminal]=replay(r,p,dt)
% RK4, with a fixed step per interval chosen to land exactly on all nodes.
import casadi.*
F=truck12DynamicsCasadi(p);
n=ceil(r.t(2)/dt);
h=r.t(2)/n;
x=MX.sym('state',19);
u=MX.sym('control',9);
v=MX.sym('next',9);
mid=(u+v)/2;
[k1,H]=F(x,u);
k2=F(x+h*k1/2,mid);
k3=F(x+h*k2/2,mid);
k4=F(x+h*k3,v);
step=Function('rkstep',{x,u,v},{x+h*(k1+2*k2+2*k3+k4)/6,H(2)});
flow=step.mapaccum(n*p.N);
U=interp1(r.t,r.U.',linspace(0,r.t(end),n*p.N+1),'linear').';
[X,Hy]=flow(r.X(:,1),U(:,1:end-1),U(:,2:end));
last=full(X(:,end));
[~,H]=F(last,U(:,end));
peak=max(abs([full(Hy) full(H(2))]))/1000;
terminal=norm(last(7:8)-r.X(7:8,end));
assert(all(isfinite(full(X)),'all') && isfinite(peak));
fprintf('RK4 %.6g s, %.5f kN, terminal error %.5f m\n',h,peak,terminal);
end
