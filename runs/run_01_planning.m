clearvars
addpath(fileparts(fileparts(mfilename('fullpath'))));
paths = setup_paths();
options.type = "dynamic";    % dynamic or kinematic
options.caseId = "B";        % A unbounded, B bounded
options.hyMax = 3000;        % N, dynamic B only
options.N = 300;             % dynamic intervals
options.reverse = false;     % dynamic only
options.road = 1;
options.save = true;
options.plot = true;

road_condition = options.road;
setupCasadi;
if options.type=="dynamic"
    assert(ismember(options.caseId,["A","B"]),'Choose A or B.');
    validateattributes(options.N,{'numeric'},{'scalar','integer','positive'});
    validateattributes(options.hyMax,{'numeric'},{'scalar','finite','positive'});
    run_Hy_12DOF
else
    assert(options.type=="kinematic" && ~options.reverse,'Choose dynamic or kinematic (single bend).');
    run_circular_12DOF
end
