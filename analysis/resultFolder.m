function folder = resultFolder(paths,cfg)
if cfg.test~="nominal"
    folder = fullfile(paths.results,"robustness",cfg.test);
    return
end
folder = fullfile(paths.results,"closed_loop","scenario_"+cfg.scenario,"road_"+cfg.road);
if cfg.scenario==11, folder = fullfile(folder,"speed_"+cfg.speed); end
if cfg.reverse, folder = fullfile(folder,"reverse"); end
end
