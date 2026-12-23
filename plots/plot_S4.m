function [figs,metrics] = plot_S4(B,C,perturbation)
%PLOT_S4 Compare one matched B/C pair for each perturbation.
% plot_S4(B,C) or plot_S4(B,C,"Payload +20%")
if nargin<3
    assert(abs(B.mu-B.muC)>1e-9,'Specify a label for a payload or sensor test.');
    perturbation = "Friction mismatch";
end
assert(B.id==12 && B.caseId=="B" && C.caseId=="C",'Supply bend cases B and C in order.');
[figs,metrics] = plotTracking([B C],"S4 | "+string(perturbation));
if nargout<2, disp(metrics); end
end
