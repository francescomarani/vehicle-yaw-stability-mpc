function run_case = simulation_case(name, tag, mode, solver, Np, mass_scale, stiffness_scale)
%SIMULATION_CASE One controller configuration to simulate.
%   mode: 1 no control, 2 PD, 3 LQR, 4 MPC (selector inside the model).
%   solver: compiled ACADO S-function in models/solvers.
%   mass_scale, stiffness_scale: parameter error of the MPC prediction model.

if nargin < 4
    solver = 'acado_solver_sfun_horizon_np30_3state';
end
if nargin < 5
    Np = 30;
end
if nargin < 6
    mass_scale = 1;
end
if nargin < 7
    stiffness_scale = 1;
end

run_case = struct('name', name, 'tag', tag, 'mode', mode, 'solver', solver, ...
    'Np', Np, 'mass_scale', mass_scale, 'stiffness_scale', stiffness_scale);
end
