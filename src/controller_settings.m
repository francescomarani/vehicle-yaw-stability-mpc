function ctrl = controller_settings()
%CONTROLLER_SETTINGS Gains, limits and MPC weights of all controllers.

ctrl.Mz_max = 10000;               % yaw moment limit [Nm]
ctrl.control_start = 10;           % controllers switch on, KPIs start [s]
ctrl.error_deadband = deg2rad(1);  % yaw-rate error ignored by PD and LQR [rad/s]

% PD on the yaw-rate error
ctrl.Kp = 50000;
ctrl.Kd = 100;
ctrl.derivative_tau = 0.05;        % derivative filter time constant [s]

% LQR on sideslip and yaw rate; gains scheduled over speed
ctrl.lqr_q_beta = 6e12;
ctrl.lqr_q_yaw = 8e12;
ctrl.lqr_R = 1;                    % multiplied by the speed
ctrl.lqr_points = 21;

% MPC stage and terminal weights, one set per test speed
ctrl.mpc_weight_schedule = struct( ...
    'speed_kmh',      {60,               100}, ...
    'q_r',            {164050511.903172, 40353103.969331592}, ...
    'q_beta',         {1145606.34685257, 269357951.22228432}, ...
    'q_alpha',        {907954845.541332, 489977623.82048631}, ...
    'r_mz',           {0.0014131923750721, 0.0047796304360830924}, ...
    'q_eps',          {17022.6817846193, 3197340.446661354}, ...
    'terminal_scale', {1.0,              6.2032694813236917});
end
