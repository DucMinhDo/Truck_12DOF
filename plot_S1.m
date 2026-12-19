%% S1. Use aligned outputs of test_open_loop/run_open_loop.m.
addpath(fullfile(fileparts(mfilename('fullpath')),'test_open_loop'),'-end');
assert(exist('state_TS','var') && exist('extra_TS','var') && ...
    exist('x','var') && exist('Roll','var'),'Run test_open_loop/run_open_loop.m first.');
[figs,metrics] = plot_open_loop(x,Roll,state_TS,extra_TS,Tractor);
disp(metrics)
