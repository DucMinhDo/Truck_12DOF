function plotTruckSimPaper(task,folder,dest)
% Rebuild the manuscript figures from saved TruckSim runs.
if nargin<2
    paths=setup_paths();
    folder=fullfile(paths.results,"trucksim"+task);
end
if nargin<3, dest='D:/Code/TEX/Template/image'; end
assert(isfolder(dest),'Set dest to the manuscript image folder.');
read=@(name) load(fullfile(folder,name+".mat"));
b=read("mass100_B");
if task==53
    d=read("mass100_D");
    assert(isequal(b.ref,d.ref) && isequal(b.t,d.t));
    assert(max(abs(b.u(:,3)))<1e-6 && any(abs(d.u(:,3))>1e-6), ...
        'Check the passive and active roll commands.');
    panels("ts_dlc",{b,d},{'Passive','ARC-SMC'}, ...
        ["Tractor roll (deg)" "Trailer roll (deg)" "Roll moment (N m)" "Steering (deg)"], ...
        @(a) [rad2deg(a.x(:,[15 17])) a.u(:,3) rad2deg(a.u(:,1))],2,false,dest);
    panels("ts_ltr",{b,d},{'Passive','ARC-SMC'}, ...
        ["Tractor front" "Tractor rear" "Semitrailer"], ...
        @(a) a.ltr,3,false,dest);
    for a={b,d}
        r=a{1};
        idx=r.t>=5.8;
        values=[rad2deg(r.x(idx,[15 17])) r.u(idx,3) rad2deg(r.u(idx,1)) r.ltr(idx,:)];
        fprintf('%s: roll tractor/trailer, moment, steering, LTR front/rear/trailer\n',r.id);
        fprintf('Peak %g %g %g %g %g %g %g\n',max(abs(values),[],1));
        fprintf('RMS %g %g %g %g %g %g %g\n',sqrt(mean(values.^2,1)));
        fprintf('Minimum Fz %g N, peak Y error %g m\n',min(r.fz(idx,:),[],'all'), ...
            max(abs(r.x(idx,7)-r.ref(idx,7))));
    end
    fprintf('Peak steering difference %g deg\n',max(abs(rad2deg(b.u(:,1)-d.u(:,1)))));
    return
end
runs={b,read("mass100_C"),read("mass120_B"),read("mass120_C")};
for j=2:4
    assert(isequal(runs{j}.t,b.t) && isequal(runs{j}.ref,b.ref),'Unmatched plans.');
end
labels={'Nominal + ESO','Nominal off','Mismatch + ESO','Mismatch off'};
units=["v_x (m/s)" "v_y (m/s)" "r_t (deg/s)" "r_s (deg/s)" ...
    "Hitch (deg)" "Yaw (deg)" "Y (m)" "X (m)" ...
    "Front L (rad/s)" "Front R (rad/s)" "Rear L (rad/s)" "Rear R (rad/s)" ...
    "Trailer L (rad/s)" "Trailer R (rad/s)" "Tractor roll (deg)" ...
    "Tractor rate (deg/s)" "Trailer roll (deg)" "Trailer rate (deg/s)"];
scale=ones(1,18); scale([3:6 15:18])=180/pi;
groups={[1:6],[8 7 15:18],9:14};
names=["ts_motion","ts_pose","ts_wheels"];
for j=1:3
    ix=groups{j};
    panels(names(j),runs,labels,units(ix),@(a) a.x(:,ix).*scale(ix), ...
        2,b.ref(:,ix).*scale(ix),dest);
end
panels("ts_commands",runs,labels,["Steering (deg)" "Drive (N m)" "Roll (N m)" ...
    "Brake FL (N m)" "Brake FR (N m)" "Brake RL (N m)" ...
    "Brake RR (N m)" "Brake SL (N m)" "Brake SR (N m)"], ...
    @(a) [rad2deg(a.u(:,1)) a.u(:,2:9)],3,false,dest);
ch=["v_x" "r_t" "r_s" "p_t" "p_s"]';
titles=reshape(["Estimate "+ch,"Disturbance "+ch,"Innovation "+ch].',1,[]);
order=reshape(reshape(1:15,5,3).',1,[]);
panels("ts_eso",runs,labels,titles,@(a) a.eso(:,order),3,false,dest);
end

function panels(name,runs,labels,titles,getData,cols,ref,dest)
rows=ceil(numel(titles)/cols);
f=figure('Color','w','Position',[40 40 950 190*rows+60]);
tl=tiledlayout(f,rows,cols,'TileSpacing','compact','Padding','compact');
styles={'-','--','-.',':'};
colors=[0 .32 .63;.82 .28 .06;.04 .53 .36;.54 .19 .65];
data=cellfun(getData,runs,'UniformOutput',false);
for k=1:numel(titles)
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    for j=1:numel(runs)
        plot(ax,runs{j}.t,data{j}(:,k),styles{j},'Color',colors(j,:), ...
            'LineWidth',1.25,'DisplayName',labels{j});
    end
    if ~isequal(ref,false)
        plot(ax,runs{1}.t,ref(:,k),'k--','DisplayName','Plan');
    end
    title(ax,titles(k),'FontWeight','normal');
    if name=="ts_ltr", ylabel(ax,'LTR'); end
    set(ax,'FontName','Times New Roman','FontSize',13);
    if k>numel(titles)-cols, xlabel(ax,'Time (s)'); end
    if k==1
        lg=legend(ax,'Orientation','horizontal','Box','off');
        lg.Layout.Tile='north';
    end
end
exportgraphics(tl,fullfile(dest,name+".pdf"),'ContentType','vector');
end
