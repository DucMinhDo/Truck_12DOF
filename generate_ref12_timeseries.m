function [ref, plan] = generate_ref12_timeseries(T_end, scenario_id, speed_case, mu_road, Ctrl)
%GENERATE_REF12_TIMESERIES Generate a 12-channel reference offline.
% Scenario 11: Severe DLC; scenario 12: full-12DOF circular OCP.
% Other IDs retain the zero-reference fallback with mu in channel 12.
% Returns a timeseries and the solved plan ([] for non-OCP scenarios).
% Use prepare_reference.m to save outputs and main.m to load them.
% speed_case applies to scenario 11; scenario 12 uses Planner12.vReference.

    validateattributes(T_end, {'numeric'}, {'scalar','real','finite','positive'});
    validateattributes(Ctrl.Ts, {'numeric'}, {'scalar','real','finite','positive'});
    validateattributes(scenario_id, {'numeric'}, {'scalar','real','finite'});
    validateattributes(mu_road, {'numeric'}, {'scalar','real','finite','nonnegative'});
    Ts = Ctrl.Ts;
    t_vec = (0:Ts:T_end).';
    plan = [];
    refName = 'ref12_trajectory';
    userData = struct('scenario_id', scenario_id);

    if scenario_id >= 10.5 && scenario_id < 11.5
        ref_mat = zeros(numel(t_vec), 12);
        for k = 1:numel(t_vec)
            ref_mat(k, :) = eval_severe_dlc(t_vec(k), speed_case, mu_road, Ts).';
        end
    elseif scenario_id == 12
        options = struct();
        if isfield(Ctrl, 'Planner12')
            options = Ctrl.Planner12;
        end
        plan = planTruck12Circular(T_end, mu_road, options);
        if t_vec(end) < T_end
            t_vec(end+1,1) = T_end;
        end
        [ref_mat, exportDiagnostics] = truck12PlanToRef(plan, t_vec);
        plan.exportDiagnostics = exportDiagnostics;
        refName = 'ref12_full_dynamics_circular';
        userData = struct('scenario_id', 12, 'channels', {exportDiagnostics.channelNames}, ...
            'hyMax', plan.cfg.hyMax, 'model', plan.modelDescription);
    else
        ref_mat = zeros(numel(t_vec), 12);
        ref_mat(:,12) = mu_road;
    end

    ref = timeseries(ref_mat, t_vec);
    ref.Name = refName;
    ref.DataInfo.Units = '';
    ref.TimeInfo.Units = 's';
    ref.UserData = userData;
end

function ref12 = eval_severe_dlc(t, speed_case, mu_road, Ts)
%EVAL_SEVERE_DLC Evaluate the legacy Severe DLC channels at one sample.
    ref12 = zeros(12, 1);
    [v0, a0, Y0, dY0, psi0, rt0, k0] = severe_dlc_reference(t, speed_case, mu_road);
    [~, ~, ~, ~, ~, rt1, ~]         = severe_dlc_reference(t + Ts, speed_case, mu_road);

    g0 = severe_dlc_gamma(t, speed_case, mu_road);
    g1 = severe_dlc_gamma(t + Ts, speed_case, mu_road);
    g2 = severe_dlc_gamma(t + 2.0 * Ts, speed_case, mu_road);

    gd0 = (g1 - g0) / Ts;
    gd1 = (g2 - g1) / Ts;
    dr0 = clamp((rt1 - rt0) / Ts, -0.80, 0.80);

    ref12(1)  = v0;
    ref12(2)  = a0;
    ref12(3)  = Y0;
    ref12(4)  = dY0;
    ref12(5)  = psi0;
    ref12(6)  = rt0;
    ref12(7)  = dr0;
    ref12(8)  = g0;            % x(5) = psi_tractor - psi_trailer
    ref12(9)  = rt0 - gd0;
    ref12(10) = clamp(dr0 - (gd1 - gd0) / Ts, -1.0, 1.0);
    ref12(11) = k0;
    ref12(12) = mu_road;
end
