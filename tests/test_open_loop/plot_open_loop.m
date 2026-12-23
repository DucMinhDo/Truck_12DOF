function [figs,metrics] = plot_open_loop(x,Roll,state_TS,extra_TS,Tractor)
% Vẽ lại từ workspace mà không chạy mô phỏng. Không xuất file ảnh.
[t,X] = samples(x,18);
[s,A] = samples(state_TS,48);
% TruckSim 2016.1: Vx,Vy [km/h], AVz,AVx [deg/s], Art_H,Roll [deg].
[te,B] = samples(extra_TS,14);
[tr,L] = samples(Roll,3);
assert(isequal(te,s),'TruckSim time vectors do not match.');
% Yaw, Xo và Yo tại gốc xe. Quy đổi vị trí về CG, lấy điểm đầu làm gốc.
psi = deg2rad(B(:,1));
Y = A(:,22)-Tractor.Lf*sin(psi);
Xcg = B(:,2)-Tractor.Lf*cos(psi);
Y = Y-Y(1);
Xcg = Xcg-Xcg(1);
% Art_H = yaw sơ-mi rơ-moóc trừ yaw đầu kéo. Mô hình dùng chiều ngược lại.
figs.motion = panel('Vehicle motion',t,[X(:,1:2) rad2deg(X(:,3:6)) X(:,7:8)], ...
    s,[A(:,17:18)/3.6 A(:,19:20) -A(:,13) B(:,1) Y Xcg], ...
    {'v_x (m/s)','v_y (m/s)','r_t (deg/s)','r_s (deg/s)', ...
    '\gamma (deg)','\psi_t (deg)','Y (m)','X (m)'});
figs.wheels = panel('Wheel speeds',t,X(:,9:14),s,B(:,3:8)*(2*pi/60), ...
    {'\omega_{FL} (rad/s)','\omega_{FR} (rad/s)','\omega_{RL} (rad/s)', ...
    '\omega_{RR} (rad/s)','\omega_{SL} (rad/s)','\omega_{SR} (rad/s)'});
% Mô hình 12DOF quy ước roll dương tăng tải bên trái, ngược TruckSim.
figs.roll = panel('Roll dynamics',t,rad2deg(X(:,15:18)),s,-A(:,40:43), ...
    {'\phi_t (deg)','p_t (deg/s)','\phi_s (deg)','p_s (deg/s)'});
% Cùng quy ước LTR = (Fz trái - Fz phải)/(Fz trái + Fz phải).
left = B(:,9:2:13);
right = B(:,10:2:14);
LTR = (left-right)./max(left+right,1);
figs.ltr = panel('Load transfer ratios',tr,L,s,LTR, ...
    {'LTR_f (-)','LTR_r (-)','LTR_s (-)'});
if nargout>1
    use = t>=s(1) & t<=s(end);
    assert(nnz(use)>1,'No common TruckSim time interval.');
    model = [X(use,1) rad2deg(X(use,[3 4 5 15 17]))];
    ts = interp1(s,[A(:,17)/3.6 A(:,19:20) -A(:,[13 40 42])],t(use),'linear');
    Signal = ["vx_mps";"rt_deg_s";"rs_deg_s";"gamma_deg";"rollT_deg";"rollS_deg"];
    RMS = sqrt(mean((model-ts).^2,1)).';
    SignedPeak = (max(abs(model),[],1)-max(abs(ts),[],1)).';
    metrics = table(Signal,RMS,SignedPeak);
end
end

function [t,D] = samples(ts,n)
t = ts.Time(:);
D = ts.Data;
assert(numel(t)>1 && numel(D)==numel(t)*n && all(diff(t)>0), ...
    'Expected %d channels and strictly increasing time.',n);
if ts.IsTimeFirst
    D = reshape(D,numel(t),n);
else
    D = reshape(D,n,numel(t)).';
end
assert(all(isfinite(D(:))),'Nonfinite simulation output.');
end

function f = panel(name,t,X,s,A,labels)
cols = 2;
if numel(labels)==3, cols = 1; end
rows = numel(labels)/cols;
% elsarticle 3p Times 10 pt, textwidth = 468 TeX pt.
width = 468*2.54/72.27;
height = 1.4+4.35*rows;
f = figure('Name',name,'NumberTitle','off','Color','w','Units','centimeters', ...
    'Position',[2 2 width height],'PaperPositionMode','auto');
layout = tiledlayout(f,rows,cols,'TileSpacing','compact','Padding','compact');
for k=1:numel(labels)
    ax = nexttile(layout);
    h1 = plot(ax,s,A(:,k),'-','Color',[0.05 0.27 0.49],'LineWidth',1.3);
    hold(ax,'on');
    h2 = plot(ax,t,X(:,k),'--','Color',[0.8 0.25 0.06],'LineWidth',1.1);
    set(ax,'FontName','Times New Roman','FontUnits','points','FontSize',10, ...
        'LabelFontSizeMultiplier',1,'LineWidth',0.65,'Box','on','TickDir','out', ...
        'XColor','k','YColor','k','GridAlpha',0.13,'XGrid','on','YGrid','on');
    xlim(ax,[max(t(1),s(1)) min(t(end),s(end))]);
    ylabel(ax,labels{k},'Interpreter','tex','FontSize',10);
    if k>numel(labels)-cols
        xlabel(ax,'Time (s)','FontSize',10);
    end
end
lg = legend([h1 h2],{'TruckSim','12-DOF model'},'Orientation','horizontal', ...
    'Box','off','FontName','Times New Roman','FontSize',10);
lg.Layout.Tile = 'north';
end
