function [mpc_block, sfun_block] = find_mpc_blocks(model)
%FIND_MPC_BLOCKS Paths of the MPC subsystem and of its ACADO S-function.

mpc_block = first_match(model, 'SearchDepth', 1, 'RegExp', 'on', 'Name', '^MPC Controller');
sfun_block = first_match(mpc_block, 'BlockType', 'S-Function', 'Name', 'acado_solver_sfun');
end

function block = first_match(parent, varargin)
hits = find_system(parent, 'LookUnderMasks', 'all', varargin{:});
hits = hits(~strcmp(hits, parent));
if isempty(hits)
    error('yaw_stability:missingBlock', 'Expected block not found under %s.', parent);
end
block = hits{1};
end
