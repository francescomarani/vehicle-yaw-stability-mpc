function run_study(study_name, cases)
%RUN_STUDY Simulate every case at 60 and 100 km/h and save the results.
%   All cases must share the same horizon. Writes
%   results/histories/<study_name>.mat (time histories) and
%   results/<study_name>.csv (one row of KPIs per run).

root = fileparts(fileparts(mfilename('fullpath')));
model_dir = fullfile(root, 'models');
solver_dir = fullfile(model_dir, 'solvers');
model = 'yaw_stability';
speeds_kmh = [60 100];
Np = cases(1).Np;

clear mex;  % release S-functions loaded by an earlier study
addpath(model_dir, solver_dir);
for i = 1:numel(cases)
    mex_file = fullfile(solver_dir, [cases(i).solver '.' mexext]);
    if ~isfile(mex_file)
        error('yaw_stability:missingSolver', 'Compiled solver not found: %s', mex_file);
    end
end

% The tyre files are found relative to the current folder.
previous_dir = cd(model_dir);
restore_dir = onCleanup(@() cd(previous_dir));

par = vehicle_parameters();
base_ctrl = controller_settings();
define_acado_bus_objects(Np);
assign_model_variables(par, select_mpc_weights(base_ctrl, speeds_kmh(1)), ...
    cases(1), speeds_kmh(1) / 3.6);

if bdIsLoaded(model)
    close_system(model, 0);
end
load_system(model);
discard_model = onCleanup(@() close_system(model, 0));  % never save changes
[mpc_block, sfun_block] = find_mpc_blocks(model);
if Np ~= 30
    set_prediction_horizon(mpc_block, Np);  % the model is built for 30 steps
end

results = struct([]);
rows = struct([]);
for speed_kmh = speeds_kmh
    ctrl = select_mpc_weights(base_ctrl, speed_kmh);
    for run_case = cases
        set_param(sfun_block, 'FunctionName', run_case.solver);
        assign_model_variables(par, ctrl, run_case, speed_kmh / 3.6);

        fprintf('Running %-18s at %3d km/h (Np = %d)...\n', run_case.name, speed_kmh, Np);
        sim_out = sim(model, 'ReturnWorkspaceOutputs', 'on');
        data = collect_signals(sim_out, par);
        metrics = compute_metrics(data, ctrl, run_case.mode == 4);

        n = numel(results) + 1;
        results(n).case = run_case;
        results(n).speed_kmh = speed_kmh;
        results(n).data = data;
        results(n).metrics = metrics;

        row = struct('controller', string(run_case.name), 'tag', string(run_case.tag), ...
            'speed_kmh', speed_kmh, 'Np', Np);
        for name = fieldnames(metrics).'
            row.(name{1}) = metrics.(name{1});
        end
        rows = [rows; row]; %#ok<AGROW>
    end
end

history_dir = fullfile(root, 'results', 'histories');
if ~isfolder(history_dir)
    mkdir(history_dir);
end
save(fullfile(history_dir, [study_name '.mat']), 'results', 'par', 'ctrl', '-v7');
metrics_table = struct2table(rows);
writetable(metrics_table, fullfile(root, 'results', [study_name '.csv']));
disp(metrics_table);
end
