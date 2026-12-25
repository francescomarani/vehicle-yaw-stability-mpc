function metrics = compute_metrics(data, ctrl, is_mpc)
%COMPUTE_METRICS KPIs of one run, from the moment the controller switches on.
%   Solver diagnostics are only meaningful when the MPC drives the car (in the
%   other modes the solver runs but its output is not applied), else NaN.

active = data.time >= ctrl.control_start;
err = data.yaw_rate_ref(active) - data.yaw_rate(active);
beta = rad2deg(data.beta(active));
alpha_r = rad2deg(data.alpha_r(active));
Mz = data.add_yaw_moment(active);

metrics.rms_yaw_error_radps = sqrt(mean(err.^2));
metrics.peak_abs_beta_deg = max(abs(beta));
metrics.rms_beta_deg = sqrt(mean(beta.^2));
metrics.peak_abs_alpha_r_deg = max(abs(alpha_r));
metrics.rms_alpha_r_deg = sqrt(mean(alpha_r.^2));
metrics.peak_abs_add_yaw_moment_Nm = max(abs(Mz));
metrics.saturation_fraction_pct = 100 * mean(abs(Mz) > 0.995 * ctrl.Mz_max);
% largest excess over the soft limits: 10 deg sideslip, 8 deg rear slip
metrics.max_required_soft_slack_deg = max([0; abs(beta) - 10; abs(alpha_r) - 8]);
metrics.final_speed_mps = data.long_velocity(end);

diagnostics = {'acado_status', 'acado_status_max'; 'acado_kkt_value', 'acado_kkt_max'; ...
    'acado_obj_value', 'acado_obj_value_max'; 'acado_exec_time', 'acado_exec_time_max_s'};
for i = 1:size(diagnostics, 1)
    metrics.(diagnostics{i, 2}) = NaN;
    if is_mpc
        metrics.(diagnostics{i, 2}) = max(data.(diagnostics{i, 1})(active));
    end
end
end
