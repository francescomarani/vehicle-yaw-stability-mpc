function main()
%MAIN Run every simulation study of the yaw-stability controllers.
%   Simulates the manoeuvre at 60 and 100 km/h with no control, PD, LQR and
%   MPC, then repeats the MPC with other prediction horizons and with a wrong
%   prediction model. Histories go to results/histories/, KPI tables to
%   results/. Draw the figures afterwards with scripts/plot_results.py.

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'src'), fullfile(root, 'scripts'));
check_model_files(fullfile(root, 'models'));

study_controllers();
study_horizon();
study_model_mismatch();

fprintf('\nDone. Draw the figures with: python scripts/plot_results.py\n');
end

function check_model_files(model_dir)
% The Simulink model, the Delft-Tyre files and the car model are not part of the repository.
names = {'yaw_stability.slx', 'DelftTyre.p', 'readRDF.p', 'readTPF.p', ...
    'TNO_car205_60R15.tir', 'TNO_FlatRoad.rdf', ['Nonlinear_sf.' mexext]};
missing = names(cellfun(@(f) ~isfile(fullfile(model_dir, f)), names));
if ~isempty(missing)
    error('yaw_stability:missingFiles', ...
        'Copy these files into %s first (see the README): %s', ...
        model_dir, strjoin(missing, ', '));
end
end
