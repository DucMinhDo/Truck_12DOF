function [f,ax] = truckPanel(name,labels,traces,xlabels)
%TRUCKPANEL Shared article layout. Each row is {legend, x, Y}.
% Pass cell arrays for x or Y when panels use different coordinates.
n = numel(labels);
if nargin < 4, xlabels = repmat({'Time (s)'},1,n); end
cols = min(2,n);
rows = ceil(n/cols);
colors = [0.02 .32 .56; .80 .26 .05; .00 .47 .35; .49 .25 .60; .45 .33 .18];
styles = {'-','--','-.',':','-'};
f = figure('Name',char(name),'NumberTitle','off','Color','w', ...
    'Units','centimeters','Position',[2 2 18 2+4.3*rows],'PaperPositionMode','auto');
layout = tiledlayout(f,rows,cols,'Padding','compact','TileSpacing','compact');
title(layout,char(name),'FontName','Times New Roman','FontSize',11,'Interpreter','none');
ax = gobjects(1,n);
for j = 1:n
    ax(j) = nexttile(layout);
    hold(ax(j),'on');
    for k = 1:size(traces,1)
        x = traces{k,2};
        if iscell(x), x = x{j}; end
        y = traces{k,3};
        if iscell(y), y = y{j}; else, y = y(:,j); end
        c = mod(k-1,size(colors,1))+1;
        plot(ax(j),x,y,styles{c},'Color',colors(c,:),'LineWidth',1.15, ...
            'DisplayName',char(traces{k,1}));
    end
    set(ax(j),'FontName','Times New Roman','FontSize',10,'Box','on', ...
        'TickDir','out','XGrid','on','YGrid','on','GridAlpha',.14, ...
        'XColor','k','YColor','k');
    xlim(ax(j),'tight');
    ylabel(ax(j),labels{j},'Interpreter','tex');
    if j>n-cols || ~strcmp(xlabels{j},xlabels{j+cols})
        xlabel(ax(j),xlabels{j});
    end
end
lg = legend(ax(1),'Box','off','Orientation','horizontal', ...
    'Interpreter','none','AutoUpdate','off');
lg.Layout.Tile = 'north';
end
