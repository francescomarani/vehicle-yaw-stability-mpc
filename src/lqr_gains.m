function [Vx_grid, K_beta, K_r] = lqr_gains(par, ctrl)
%LQR_GAINS Speed-scheduled LQR gain table from 60 to 100 km/h.
%   The Q weights are large because sideslip and yaw rate are small numbers
%   in SI units and the input is a moment in Nm.

Vx_grid = linspace(60, 100, ctrl.lqr_points) / 3.6;  % [m/s]
K_beta = zeros(size(Vx_grid));
K_r = zeros(size(Vx_grid));
Q = diag([ctrl.lqr_q_beta, ctrl.lqr_q_yaw]);

for i = 1:numel(Vx_grid)
    [A, B] = bicycle_model(par, Vx_grid(i));
    K = lqr(A, B, Q, ctrl.lqr_R * Vx_grid(i));
    K_beta(i) = K(1);
    K_r(i) = K(2);
end
end
