function saveSection52(result)
assert(result.feasible && result.enforceHy && result.method=="Proposed" && ...
    result.peakHy<=1501 && size(result.X,2)==301,'Expected the proposed 1.5 kN plan.');
paths=setup_paths();
[P,Sim]=paperPlannerParameters();
P.hyMax=1500;
P.enforceHy=true;
P.N=300;
[ref12,ref18]=exportHyReference(result,P,Sim);
save(fullfile(paths.references,'section52_1500.mat'),'result','P','ref12','ref18');
end
