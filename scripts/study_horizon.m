function study_horizon()
%STUDY_HORIZON MPC looking 10 and 60 steps ahead, with unchanged weights.
%   The 30-step case is the MPC run of study_controllers.

for Np = [10 60]
    solver = sprintf('acado_solver_sfun_horizon_np%d_3state', Np);
    run_study(sprintf('mpc_horizon_np%d', Np), simulation_case('MPC', 'mpc', 4, solver, Np));
end
end
