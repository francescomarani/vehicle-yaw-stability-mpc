function [input, init] = mpc_initial_condition(ctrl, Np, Vx, WN)
%MPC_INITIAL_CONDITION Warm start, references and weights of the MPC.
%   The car starts straight at speed Vx [m/s] with zero moment. Returns the
%   structures the MPC subsystem reads: input (matrices) and init (the same
%   data flattened to the row vectors of the ACADO bus).

x0 = [Vx 0 0];  % [vx, vy, r]

input.x = repmat(x0, Np + 1, 1).';
input.od = zeros(1, Np + 1);
input.u = zeros(2, Np);
input.y = zeros(5, Np);
input.yN = [0 0];
input.W = diag([ctrl.mpc_q_beta ctrl.mpc_q_r ctrl.mpc_q_alpha ...
    ctrl.mpc_r_mz ctrl.mpc_q_eps]);
input.WN = WN;
input.x0 = x0;

for name = {'x', 'u', 'od', 'y', 'yN', 'W', 'WN', 'x0'}  % order of the ACADOdata bus
    init.(name{1}) = input.(name{1})(:).';
end
end
