%% Vẽ lần chạy hiện tại của main.m (11, 12 hoặc 13). Không chạy lại xe.
% main clears workspace variables. Save each case before the next run.
% Example for case B: B = runData; save('S3_B.mat','B');
capture_scenario
[figs,metrics] = plotTracking(runData);
disp(metrics)
