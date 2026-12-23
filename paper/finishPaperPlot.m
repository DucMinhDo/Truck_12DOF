function finishPaperPlot(paths,paper,name,figs,metrics)
disp(metrics)
if paper.export
    folder = fullfile(paths.paper,'figures',name);
    if ~isfolder(folder), mkdir(folder); end
    writetable(metrics,fullfile(folder,'metrics.csv'));
    for key = string(fieldnames(figs)).'
        exportgraphics(figs.(key),fullfile(folder,key+".pdf"),'ContentType','vector');
        if ~paper.plot, close(figs.(key)); end
    end
end
end
