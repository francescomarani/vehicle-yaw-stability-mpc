function data = collect_signals(sim_out, par)
%COLLECT_SIGNALS Logged signals of one run, all on the simulation time vector.
%   Adds the sideslip angle beta and the rear slip angle alpha_r [rad].

names = {'long_velocity', 'lat_velocity', 'yaw_rate', 'x_distance', ...
    'y_distance', 'add_yaw_moment', 'acado_status', 'acado_kkt_value', ...
    'acado_obj_value', 'acado_exec_time'};

data.time = read_signal(sim_out, 'time');
for i = 1:numel(names)
    data.(names{i}) = align_to_time(read_signal(sim_out, names{i}), data.time);
end
% the model logs the yaw-rate reference as ref_yaw_rate
data.yaw_rate_ref = align_to_time(read_signal(sim_out, 'ref_yaw_rate'), data.time);

vx = max(abs(data.long_velocity), 0.1);
data.beta = atan(data.lat_velocity ./ vx);
data.alpha_r = -data.beta + par.l_r * data.yaw_rate ./ vx;
end

function value = read_signal(sim_out, name)
% To Workspace blocks end up in the simulation output or in the base workspace.
try
    value = double(sim_out.get(name));
    value = value(:);
catch
    value = double(evalin('base', [name '(:)']));
end
end

function value = align_to_time(value, time)
% Discrete controller signals are held until their next sample.
n = numel(time);
if numel(value) == n
    return
end
if isscalar(value)
    value = repmat(value, n, 1);
    return
end
source_time = linspace(time(1), time(end), numel(value)).';
value = interp1(source_time, value, time, 'previous', 'extrap');
end
