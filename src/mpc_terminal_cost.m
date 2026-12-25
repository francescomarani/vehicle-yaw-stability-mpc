function WN = mpc_terminal_cost(par, ctrl, Vx, mass_scale, stiffness_scale)
%MPC_TERMINAL_COST Riccati terminal weight on the last predicted [beta, r].
%   Solves the continuous-time Riccati equation of the bicycle model, built
%   with the same (possibly scaled) parameters as the prediction model. The
%   rear slip weight enters Q through alpha_r = C_alpha * [beta; r].

if nargin < 4
    mass_scale = 1;
end
if nargin < 5
    stiffness_scale = 1;
end

Vx = max(abs(Vx), 0.1);
[A, B] = bicycle_model(par, Vx, mass_scale, stiffness_scale);

C_alpha = [-1, par.l_r / Vx];
Q = diag([ctrl.mpc_q_beta, ctrl.mpc_q_r]) + ctrl.mpc_q_alpha * (C_alpha.' * C_alpha);
Q = 0.5 * (Q + Q.');
R = max(ctrl.mpc_r_mz, eps);

P = care(A, B, Q, R);
P = 0.5 * (P + P.');

WN = ctrl.mpc_terminal_scale * P;
if ~all(isfinite(WN(:)))
    error('yaw_stability:terminalCost', 'The Riccati terminal cost is not finite.');
end
end
