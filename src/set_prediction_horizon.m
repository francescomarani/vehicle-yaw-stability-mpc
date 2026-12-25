function set_prediction_horizon(mpc_block, Np)
%SET_PREDICTION_HORIZON Resize the loaded MPC subsystem to Np steps.
%   Changes the model in memory only: the MATLAB Function block that builds
%   the initial state and the steering preview, and the reshape after it.

chart_path = [mpc_block '/MATLAB Function'];
rt = sfroot;
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', chart_path);
if isempty(chart)
    error('yaw_stability:missingChart', 'MATLAB Function not found at %s.', chart_path);
end
code = {
    'function [x0, od] = vsc3_state_od(X, delta)'
    '%#codegen'
    sprintf('Np = %d;', Np)
    'vx = max(X(1), 0.1);'
    'x0 = [vx, X(2), X(3)];'
    'od = repmat(delta, 1, Np + 1);'
    'end'};
chart(1).Script = strjoin(code.', newline);

reshape_block = find_system(mpc_block, 'SearchDepth', 1, 'BlockType', 'Reshape');
if ~isempty(reshape_block)
    set_param(reshape_block{1}, 'OutputDimensionality', 'Customize', ...
        'OutputDimensions', '[1,Np+1]');
end
end
