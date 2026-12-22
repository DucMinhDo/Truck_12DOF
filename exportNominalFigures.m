function outDir = exportNominalFigures(folder)
% Export the two Section 5.3 plots after paperTests="nominal"; paperTracking
if nargin==0, folder=fullfile(fileparts(mfilename('fullpath')),'paper_results'); end
outDir=fullfile(folder,'figures_5_3');
if ~isfolder(outDir), mkdir(outDir); end
planFile=fullfile(folder,'plan3_300_0.mat');
if ~isfile(planFile)
    planFile=fullfile(fileparts(mfilename('fullpath')),'paper_results','plan3_300_0.mat');
end
p=load(planFile,'road');
cases='BCD';
colors=[.05 .28 .50; .80 .25 .06; .02 .46 .33];
styles={'-','--','-.'};
for k=1:3
    file=fullfile(folder,['nominal_' cases(k) '.mat']);
    assert(isfile(file),'Missing %s. Run paperTests="nominal"; paperTracking first.',file);
    s=load(file,'runData');
    d=s.runData;
    assert(d.caseId==string(cases(k)) && d.id==12,'Unexpected case in %s',file);
    [rear,semi]=truckAxles(d.x,d.geometry);
    if k==1
        base=d;
        [r0,s0]=truckAxles(d.ref,d.geometry);
        paths={rear,semi}; refs={r0,s0};
    else
        assert(isequal(d.ref,base.ref) && isequal(d.t,base.t),'Unmatched tracking references.');
    end
    keep=unique([1:10:numel(d.t),numel(d.t)]);
    traces{k}=[offset(rear,r0),offset(semi,s0),d.hy(:)/1000,...
        d.x(:,1)-d.ref(:,1),rad2deg(d.x(:,15)),d.ltr(:,3)]; %#ok<AGROW>
end
r=p.road;
dx=r0(1,1)-r.xLeftPlot(1);
xx=[r.xLeftPlot(:);flipud(r.xRightPlot(:))]+dx;
yy=[r.yLeftPlot(:);flipud(r.yRightPlot(:))];
[f,layout]=canvas('Axle paths',8.5,1);
titles={'Tractor rear axle','Semitrailer axle'};
for j=1:2
    ax=nexttile(layout);
    patch(ax,xx,yy,[.88 .91 .93],'EdgeColor',[.48 .52 .55]);
    hold(ax,'on')
    h1=plot(ax,refs{j}(keep,1),refs{j}(keep,2),'Color',colors(1,:),'LineWidth',1.4);
    h2=plot(ax,paths{j}(keep,1),paths{j}(keep,2),'--','Color',colors(2,:),'LineWidth',1.2);
    axis(ax,'equal'); grid(ax,'on'); title(ax,titles{j});
    xlabel(ax,'X (m)'); ylabel(ax,'Y (m)');
end
lg=legend(ax,[h1 h2],{'Reference','Case B'},'Orientation','horizontal','Box','off');
lg.Layout.Tile='north';
savePlot(f,fullfile(outDir,'paths'));
[f,layout]=canvas('Closed-loop tracking',14,3);
labels={'Rear error (m)','Trailer error (m)','H_y (kN)','v_x - v_{x,ref} (m/s)','\phi_t (deg)','LTR_s'};
for j=1:6
    ax=nexttile(layout); hold(ax,'on'); grid(ax,'on')
    for k=1:3
        plot(ax,base.t(keep),traces{k}(keep,j),styles{k},'Color',colors(k,:),'LineWidth',1.2);
    end
    if j==3, yline(ax,[-3 3],':k','HandleVisibility','off'); end
    xlim(ax,[base.t(1) base.t(end)]); xlabel(ax,'Time (s)'); ylabel(ax,labels{j});
end
lg=legend(ax,{'B, passive','C, no disturbance feedback','D, active roll control'},...
    'Orientation','horizontal','Box','off');
lg.Layout.Tile='north';
savePlot(f,fullfile(outDir,'tracking'));
fprintf('Figures saved in %s\n',outDir);
end

function e=offset(x,r)
dx=gradient(r(:,1)); dy=gradient(r(:,2));
e=((x(:,2)-r(:,2)).*dx-(x(:,1)-r(:,1)).*dy)./hypot(dx,dy);
end

function [f,t]=canvas(name,height,rows)
f=figure('Name',name,'NumberTitle','off','Color','w','Units','centimeters',...
    'Position',[2 2 18 height],'Visible','on','DefaultAxesFontName','Times New Roman');
t=tiledlayout(f,rows,2,'TileSpacing','compact','Padding','compact');
end

function savePlot(f,path)
for ax=reshape(findall(f,'Type','axes'),1,[]), ax.Toolbar.Visible='off'; end
drawnow
exportgraphics(f,[path '.png'],'Resolution',300);
exportgraphics(f,[path '.pdf'],'ContentType','vector');
end

