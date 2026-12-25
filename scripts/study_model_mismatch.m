function study_model_mismatch()
%STUDY_MODEL_MISMATCH MPC with a wrong prediction model; the car is unchanged.
%   Each solver was generated with the mass or tyre stiffness below, and the
%   terminal cost uses the same scaling.

prefix = 'acado_solver_sfun_np30_3state_';
run_study('mpc_model_mismatch', [ ...
    simulation_case('MPC nominal', 'nominal', 4, [prefix 'nominal'], 30), ...
    simulation_case('MPC mass +20%', 'mass120', 4, [prefix 'mass120'], 30, 1.2, 1.0), ...
    simulation_case('MPC stiffness -20%', 'stiff080', 4, [prefix 'stiff080'], 30, 1.0, 0.8)]);
end
