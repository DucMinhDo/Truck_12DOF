function paperPerturb(mdl,test,Trailer,tf,Ts)
% Modify only the in-memory plant or feedback path in the batch session.
plant=Simulink.ID.getFullName([mdl ':1']);
if test=="payload"
    loaded=Trailer;
    loaded.M=1.2*Trailer.M;
    loaded.m_s=Trailer.m_s+loaded.M-Trailer.M;
    loaded.I_zs=1.2*Trailer.I_zs;
    loaded.I_xxs=1.2*Trailer.I_xxs;
    loaded.Lc=Trailer.Lc+.5;
    loaded.L_cs=loaded.Lc;
    loaded.La=loaded.Lr-loaded.Lc;
    assignin('base','loadedTrailer',loaded);
    mask=Simulink.Mask.create(plant);
    mask.addParameter('Type','edit','Name','Trailer','Prompt','Plant trailer','Value','loadedTrailer','Evaluate','on');
else
    rng(1729,'twister');
    t=(0:ceil(tf/Ts))'*Ts;
    delta=zeros(numel(t),18);
    delta(:,[3 4 16 18])=deg2rad(.05+.10*randn(numel(t),4));
    assignin('base','rateError',timeseries(delta,t));
    add_block('simulink/Sources/From Workspace',[mdl '/Sensor error'],...
        'VariableName','rateError','SampleTime','Ctrl.Ts','Interpolate','off','OutputAfterFinalValue','Holding final value');
    add_block('simulink/Math Operations/Add',[mdl '/Measured state'],'Inputs','++');
    % State and observer measurements see the same noisy rates. Logs stay clean.
    for dest=["Subsystem/2","Demux/1"]
        delete_line(mdl,'Vehicle Dynamic Model/1',char(dest));
        add_line(mdl,'Measured state/1',char(dest));
    end
    add_line(mdl,'Vehicle Dynamic Model/1','Measured state/1');
    add_line(mdl,'Sensor error/1','Measured state/2');
end
end


