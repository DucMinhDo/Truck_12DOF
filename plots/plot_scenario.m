%% Replot the last closed-loop run in memory.
capture_scenario
[figs,metrics] = plotTracking(runData);
disp(metrics)
