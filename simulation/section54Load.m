function section54Load(mdl,cfg,tf,Ts)
% Apply a resisting torque downstream of the controller and command log.
ts=[mdl '/TRUCKSIM MODEL VALIDATION'];
assert(strcmp(get_param([ts '/Gain2'],'Gain'),'1/2'));
t=(0:ceil(tf/Ts))'*Ts;
phase=min(1,max(0,(t-cfg.start)/cfg.duration));
loadNm=-cfg.amplitude*sin(pi*phase).^2;
assignin('base','axleLoad54',timeseries(loadNm,t));
add_block('simulink/Sources/From Workspace',[ts '/External load'], ...
    'VariableName','axleLoad54','SampleTime','Ctrl.Ts','Interpolate','off','OutputAfterFinalValue','Holding final value');
add_block('simulink/Math Operations/Add',[ts '/Net torque'],'Inputs','++');
delete_line(ts,'Demux2/2','Gain2/1');
add_line(ts,'Demux2/2','Net torque/1');
add_line(ts,'External load/1','Net torque/2');
add_line(ts,'Net torque/1','Gain2/1');
add_block('simulink/Sinks/To Workspace',[ts '/Hitch force'], ...
    'VariableName','tsHitch','SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','Ctrl.Ts');
add_line(ts,'Demux1/46','Hitch force/1');
end
