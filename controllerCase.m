function caseCfg = controllerCase(caseId)
%CONTROLLERCASE Paired experiments from the manuscript, Table of comparisons.
% Case A differs from B only in the offline hitch-force constraint.
caseId = validatestring(caseId,{'A','B','C','D'});
caseCfg.enforceHy = ~strcmp(caseId,'A');
caseCfg.useDisturbance = ~strcmp(caseId,'C');
caseCfg.rollMode = 2*double(strcmp(caseId,'D'));
if caseCfg.enforceHy
    caseCfg.planFile = 'Hy12DOF_Casadi_results.mat';
else
    caseCfg.planFile = 'Hy12DOF_unbounded_results.mat';
end
end
