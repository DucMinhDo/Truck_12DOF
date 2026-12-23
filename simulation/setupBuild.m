function setupBuild(paths)
Simulink.fileGenControl('set','CacheFolder',fullfile(paths.build,'cache'), ...
    'CodeGenFolder',fullfile(paths.build,'codegen'),'createDir',true);
end
