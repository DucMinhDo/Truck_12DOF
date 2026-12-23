function [figs,metrics] = compareResults(paths,cfg)
validateCases(cfg);
folder = resultFolder(paths,cfg);
for k = 1:numel(cfg.cases)
    file = fullfile(folder,"case_"+cfg.cases(k)+".mat");
    assert(isfile(file),'Missing %s. Run stage 03 (nominal) or 05 (robustness).',file);
    data = load(file,'runData');
    assert(data.runData.caseId==cfg.cases(k) && data.runData.id==cfg.scenario,'Wrong run in %s',file);
    runs(k) = data.runData; %#ok<AGROW>
end
[figs,metrics] = plotTracking(runs,"Scenario "+cfg.scenario+" | "+cfg.test);
if cfg.export
    dest = fullfile(strrep(folder,paths.results,fullfile(paths.results,'comparison')),join(cfg.cases(:),""));
    if ~isfolder(dest), mkdir(dest); end
    writetable(metrics,fullfile(dest,'metrics.csv'));
    for key = string(fieldnames(figs)).'
        exportgraphics(figs.(key),fullfile(dest,key+"."+cfg.format));
    end
end
end
