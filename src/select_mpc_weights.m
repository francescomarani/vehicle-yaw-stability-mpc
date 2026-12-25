function ctrl = select_mpc_weights(ctrl, speed_kmh)
%SELECT_MPC_WEIGHTS Activate the MPC weights of the nearest scheduled speed.

[~, idx] = min(abs([ctrl.mpc_weight_schedule.speed_kmh] - speed_kmh));
weights = ctrl.mpc_weight_schedule(idx);
ctrl.active_mpc_speed_kmh = weights.speed_kmh;
ctrl.mpc_q_r = weights.q_r;
ctrl.mpc_q_beta = weights.q_beta;
ctrl.mpc_q_alpha = weights.q_alpha;
ctrl.mpc_r_mz = weights.r_mz;
ctrl.mpc_q_eps = weights.q_eps;
ctrl.mpc_terminal_scale = weights.terminal_scale;
end
