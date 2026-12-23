folder = fullfile(paths.results,'open_loop');
file = fullfile(folder,"road_"+cfg.road+".mat");
if cfg.simulate
    setupBuild(paths);
    run_open_loop
    if cfg.save
        if ~isfolder(folder), mkdir(folder); end
        save(file,'x','Roll','state_TS','extra_TS','Tractor','cfg','-v7.3');
    end
else
    assert(isfile(file),'Run stage 02 with cfg.simulate=true first.');
    load(file,'x','Roll','state_TS','extra_TS','Tractor');
end
if cfg.plot
    plot_S1
    if cfg.save, writetable(metrics,replace(file,".mat",".csv")); end
end
