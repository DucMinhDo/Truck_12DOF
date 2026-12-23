function paths = setup_paths()
% Only add source folders. Never search outputs or archived planner models.
root = fileparts(mfilename('fullpath'));
folders = ["runs","config","models","planner","planner/casadi_circular_curve_planner", ...
    "simulation","analysis","plots","tests","tests/test_open_loop","paper", ...
    "src/vehicle","src/control","src/observer","src/actuator","src/reference","src/utils"];
for folder = folders
    addpath(fullfile(root,folder));
end
paths.root = root;
paths.references = fullfile(root,'data','references');
paths.results = fullfile(root,'results');
paths.paper = fullfile(paths.results,'paper');
paths.open = fullfile(root,'tests','test_open_loop');
paths.build = fullfile(root,'build');
end
