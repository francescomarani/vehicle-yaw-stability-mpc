function run_tests()
%RUN_TESTS Checks of the control maths and KPIs; no Simulink or licences needed.
%   Runs in MATLAB (Control System Toolbox) and in GNU Octave (control package):
%   run tests/run_tests.m

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'src'));
if exist('OCTAVE_VERSION', 'builtin')
    pkg load control
end
par = vehicle_parameters();
ctrl = controller_settings();

test_lqr_gains(par, ctrl);
test_terminal_cost(par, ctrl);
test_initial_condition(ctrl);
test_saved_kpis(root, ctrl);
fprintf('All tests passed.\n');
end

function test_lqr_gains(par, ctrl)
[Vx, K_beta, K_r] = lqr_gains(par, ctrl);
assert(numel(Vx) == 21);
assert_close([K_beta([1 end]); K_r([1 end])], ...
    [77252.4212277934 70665.2492232972; 657228.792887776 514988.621802599], 1e-6);
end

function test_terminal_cost(par, ctrl)
% WN / terminal_scale must solve the Riccati equation of the scaled model.
ctrl = select_mpc_weights(ctrl, 100);
assert(ctrl.active_mpc_speed_kmh == 100);
Vx = 100 / 3.6;
P = mpc_terminal_cost(par, ctrl, Vx, 1.2, 0.8) / ctrl.mpc_terminal_scale;
[A, B] = bicycle_model(par, Vx, 1.2, 0.8);
C_alpha = [-1, par.l_r / Vx];
Q = diag([ctrl.mpc_q_beta, ctrl.mpc_q_r]) + ctrl.mpc_q_alpha * (C_alpha.' * C_alpha);
residual = A.' * P + P * A - P * (B * B.') * P / ctrl.mpc_r_mz + Q;
assert(norm(residual) / norm(Q) < 1e-6);
assert(all(eig(P) > 0));
end

function test_initial_condition(ctrl)
ctrl = select_mpc_weights(ctrl, 60);
[input, init] = mpc_initial_condition(ctrl, 30, 60 / 3.6, eye(2));
assert(isequal(size(input.x), [3 31]) && isequal(size(input.u), [2 30]));
assert(isequal(size(init.x), [1 93]) && isequal(size(init.W), [1 25]));
assert(input.W(2, 2) == ctrl.mpc_q_r);
end

function test_saved_kpis(root, ctrl)
% compute_metrics on the saved histories must give the numbers in results/.
studies = {'controller_comparison', 'mpc_horizon_np10', 'mpc_horizon_np60', ...
    'mpc_model_mismatch'};
for s = 1:numel(studies)
    saved = load(fullfile(root, 'results', 'histories', [studies{s} '.mat']), 'results');
    [header, rows] = read_csv(fullfile(root, 'results', [studies{s} '.csv']));
    assert(numel(saved.results) == size(rows, 1));
    for i = 1:numel(saved.results)
        saved_run = saved.results(i);
        is_mpc = ~strcmp(run_name(saved_run), 'Off') && ~strcmp(run_name(saved_run), 'PD') ...
            && ~strcmp(run_name(saved_run), 'LQR');
        metrics = compute_metrics(saved_run.data, ctrl, is_mpc);
        for name = fieldnames(metrics).'
            expected = str2double(rows{i, strcmp(header, name{1})});
            assert_close(metrics.(name{1}), expected, 1e-9);
        end
    end
    fprintf('%-22s %d runs match\n', studies{s}, numel(saved.results));
end
end

function name = run_name(saved_run)
if isfield(saved_run, 'case')
    name = saved_run.('case').name;
else
    name = saved_run.variant.name;  % histories of the model mismatch study
end
end

function [header, rows] = read_csv(file)
lines = strsplit(strtrim(fileread(file)), sprintf('\n'));
header = strsplit(strtrim(lines{1}), ',');
rows = cell(numel(lines) - 1, numel(header));
for i = 2:numel(lines)
    rows(i - 1, :) = strsplit(strtrim(lines{i}), ',');
end
end

function assert_close(actual, expected, tolerance)
both_nan = isnan(actual) & isnan(expected);
close_enough = abs(actual - expected) <= tolerance * max(abs(expected), 1);
assert(all(both_nan(:) | close_enough(:)), 'got %g, expected %g', actual(1), expected(1));
end
