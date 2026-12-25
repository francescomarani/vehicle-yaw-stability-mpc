function par = vehicle_parameters()
%VEHICLE_PARAMETERS Parameters of the simulated car (a Toyota Camry).
%   Used by the reference generator inside the Simulink model and by the
%   linear bicycle model behind the LQR gains and the MPC terminal cost.

par.g = 9.81;               % gravity [m/s^2]
par.mass = 1380;            % [kg]
par.Izz = 2634.5;           % yaw inertia [kg m^2]
par.L = 2.79;               % wheelbase [m]
par.l_f = 1.384;            % front axle to centre of gravity [m]
par.l_r = par.L - par.l_f;  % rear axle to centre of gravity [m]
par.i_steer = 15.4;         % steering ratio [-]

par.m_f = par.mass * par.l_r / par.L;  % mass on the front axle [kg]
par.m_r = par.mass * par.l_f / par.L;  % mass on the rear axle [kg]
par.Caf = 120000;                      % front cornering stiffness [N/rad]
par.Car = 190000;                      % rear cornering stiffness [N/rad]
par.Kus = par.m_f / par.Caf - par.m_r / par.Car;  % understeer gradient
end
