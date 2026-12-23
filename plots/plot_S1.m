%% S1. Aligned TruckSim and plant outputs from stage 02.
assert(exist('state_TS','var') && exist('extra_TS','var') && ...
    exist('x','var') && exist('Roll','var'),'Run run_02_open_loop first.');
[figs,metrics] = plot_open_loop(x,Roll,state_TS,extra_TS,Tractor);
disp(metrics)
