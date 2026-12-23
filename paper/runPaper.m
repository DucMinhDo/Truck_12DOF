groups = paper.groups;
assert(~isempty(groups) && all(ismember(groups,["S1","S2","S3","S4","S5"])), ...
    'Select S1..S5.');
paperTests = strings(1,0);
if any(groups=="S3"), paperTests(end+1)="nominal"; end
if any(groups=="S4"), paperTests=[paperTests "wet" "payload" "noise"]; end
if any(groups=="S5"), paperTests=[paperTests "dlc1" "dlc2" "dlc3" "dlc4" "reverse"]; end
if ~isempty(paper.tests)
    assert(all(ismember(paper.tests,paperTests)),'Select the matching S3, S4 or S5 group.');
    paperTests = paper.tests(:).';
end
if paper.replan
    if any(groups=="S2")
        paperPlans();
    else
        if any(~startsWith(paperTests,"dlc") & paperTests~="reverse"), paperPlans([3 300 0]); end
        if any(paperTests=="reverse"), paperPlans([3 300 1]); end
    end
end
draw = paper.plot || paper.export;
if any(groups=="S1") && (paper.resimulate || draw)
    cfg = struct('road',1,'stopTime',30,'simulate',paper.resimulate,'save',true,'plot',draw);
    openLoopStage
    if draw, finishPaperPlot(paths,paper,"S1",figs,metrics); end
end
if any(groups=="S2") && draw
    files = fullfile(paths.paper,["plan0_300_0.mat","plan3_300_0.mat"]);
    if any(isfile(files))
        [figs,metrics] = plot_S2(files(isfile(files)));
    else
        [figs,metrics] = plot_S2();
    end
    finishPaperPlot(paths,paper,"S2",figs,metrics);
end
if paper.resimulate && ~isempty(paperTests)
    paperTracking
end
if draw
    for name = paperTests
        ids = ["B","C"];
        if name=="nominal", ids=["B","C","D"]; end
        if startsWith(name,"dlc") || name=="reverse", ids=["B","D"]; end
        records = cell(1,numel(ids));
        for k = 1:numel(ids)
            file = fullfile(paths.paper,name+"_"+ids(k)+".mat");
            assert(isfile(file),'Missing %s. Enable paper.resimulate.',file);
            row = load(file,'runData');
            records{k} = row.runData;
        end
        [figs,metrics] = plotTracking([records{:}],"Paper | "+name);
        finishPaperPlot(paths,paper,name,figs,metrics);
    end
end
