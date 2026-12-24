function configureTrackingModel(mdl,useTruckSim)
% Configure only the loaded copy. The caller closes it without saving.
if nargin<2 || ~useTruckSim
    selectPaperPlant(mdl);
else
    assert(strcmp(get_param([mdl '/TRUCKSIM MODEL VALIDATION'],'Commented'),'off') && ...
        strcmp(get_param([mdl '/Vehicle Dynamic Model'],'Commented'),'on'), ...
        'Expected the saved TruckSim configuration.');
    add_block('simulink/Sinks/To Workspace',[mdl '/Feedback states'], ...
        'VariableName','tsFeedback','SaveFormat','Timeseries', ...
        'MaxDataPoints','inf','SampleTime','Ctrl.Ts');
    add_line(mdl,'Delay/1','Feedback states/1','autorouting','on');
    ts=[mdl '/TRUCKSIM MODEL VALIDATION'];
    assert(strcmp(get_param([ts '/Roll sign'],'Gain'),'-1'));
    add_block('simulink/Sinks/To Workspace',[ts '/TruckSim loads'], ...
        'VariableName','tsExtra','SaveFormat','Timeseries', ...
        'MaxDataPoints','inf','SampleTime','Ctrl.Ts');
    add_line(ts,'Split exports/2','TruckSim loads/1','autorouting','on');
end
ctrl=Simulink.ID.getFullName([mdl ':3536']);
path=[ctrl '/Path_Tracking_SMC'];
direct=[ctrl '/Direct_Steering'];
p=find(sfroot,'-isa','Stateflow.EMChart','Path',path);
d=find(sfroot,'-isa','Stateflow.EMChart','Path',direct);
assert(isscalar(p) && isscalar(d),'Missing path or steering MATLAB Function block.');
p.Script=sprintf(['function [pathData,dr_path]=fcn(x,ref12,Motion)\n' ...
    '%%#codegen\n[pathData,dr_path]=pathTrackingSMC(x,ref12,Motion);\nend\n']);
d.Script=sprintf(['function deltaDirect=fcn(x,ref12,pathData,artData,Motion)\n' ...
    '%%#codegen\nassert(numel(x)==18 && numel(ref12)==15);\n' ...
    'deltaDirect=steeringFeedback(ref12(11),pathData,artData,Motion,ref12(15));\nend\n']);
% Only the two steering blocks require the augmented reference.
add_block('simulink/Sources/From Workspace',[ctrl '/Steering reference'], ...
    'VariableName','ref15','Interpolate','on','OutputAfterFinalValue','Holding final value');
for dest={'Path_Tracking_SMC/2','Direct_Steering/2'}
    delete_line(ctrl,'ref/1',dest{1});
    add_line(ctrl,'Steering reference/1',dest{1});
end
delete_line(ctrl,'Saturation1/1','delta_cmd/1');
add_block('simulink/Discontinuities/Rate Limiter',[ctrl '/Steering slew limit'], ...
    'RisingSlewLimit','Motion.Steer.rateMax','FallingSlewLimit','-Motion.Steer.rateMax');
add_line(ctrl,'Saturation1/1','Steering slew limit/1');
add_line(ctrl,'Steering slew limit/1','delta_cmd/1');
end

function selectPaperPlant(mdl)
% Paper simulations use the internal plant. Leave the saved TruckSim wiring intact.
plant='Vehicle Dynamic Model';
ts='TRUCKSIM MODEL VALIDATION';
if strcmp(get_param([mdl '/' plant],'Commented'),'off')
    return
end
assert(strcmp(get_param([mdl '/' ts],'Commented'),'off'), ...
    'Expected the TruckSim validation configuration.');
delete_line(mdl,'Subsystem/1',[ts '/1']);
delete_line(mdl,[ts '/1'],'Delay/1');
destinations={'Subsystem/2','Demux/1','Sum/2'};
for k=1:numel(destinations)
    delete_line(mdl,'Delay/1',destinations{k});
end
set_param([mdl '/' ts],'Commented','on');
set_param([mdl '/Delay'],'Commented','on');
set_param([mdl '/' plant],'Commented','off');
add_line(mdl,'Subsystem/1',[plant '/1']);
for k=1:numel(destinations)
    add_line(mdl,[plant '/1'],destinations{k});
end
end
