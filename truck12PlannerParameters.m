function p = truck12PlannerParameters()
%TRUCK12PLANNERPARAMETERS Capture the parameters initialized by sim_para.
% Call sim_para in the base workspace first, or supply an explicit parameter
% snapshot in Ctrl.Planner12.parameters when calling from a function.
    names = {'Tractor','Trailer','Wheel','Aero','Resistance','Sim', ...
             'g','eps_v','Hitch_roll_angle_deg','Hitch_roll_moment_Nm'};
    p = struct();
    for k = 1:numel(names)
        name = names{k};
        if ~evalin('base', sprintf('exist(''%s'',''var'')', name))
            error('Truck12Planner:Parameters', ...
                'Run sim_para first: missing %s in base workspace.', name);
        end
        p.(name) = evalin('base', name);
    end
    % Tables in all six wheel masks of Truck12DOF_Model.slx.
    % Values are per physical tire; group counts are applied in the model.
    p.tire.Fz = [0 7357.5 14715 29430 44145 58860];
    p.tire.Qdelta = [0 2276.6 4390.6 8130.8 11220.5 13822.4];
    p.tire.Qalpha = [0 1253.8 2418 4477.9 6179.4 7612.3];
end
