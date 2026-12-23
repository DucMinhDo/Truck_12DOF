function paperPlans(rows)
% Columns are bound (kN, zero for unbounded), intervals and reverse-bend flag.
if nargin==0
    rows=[3 300 0;0 300 0;2 300 0;4 300 0;5 300 0;3 150 0;3 600 0;3 300 1;0 300 1];
end
paths=setup_paths();
if ~isfolder(paths.paper), mkdir(paths.paper); end
[P,Sim]=paperPlannerParameters();
setupCasadi;
for row=rows.'
    % Retain the original ordering for the nominal tracking reference.
    P.batch=~isequal(row,[3;300;0]);
    P.enforceHy=row(1)>0;
    P.hyMax=1000*row(1);
    if ~P.enforceHy, P.hyMax=3000; end
    P.N=row(2);
    tag=sprintf('plan%d_%d_%d',row);
    fprintf('Starting %s\n',tag);
    road=buildCircularRoad(P.road);
    if row(3), road=reverseRoad(P.road); end
    result=solveTruck12DynamicOCP(P,road);
    file=fullfile(paths.paper,[tag '.mat']);
    if result.feasible
        [ref12,ref18]=exportHyReference(result,P,Sim);
        save(file,'result','P','road','ref12','ref18');
    else
        save([file '.rejected.mat'],'result','P','road');
        error('Rejected %s. Check the diagnostics before tracking.',tag);
    end
end
end
