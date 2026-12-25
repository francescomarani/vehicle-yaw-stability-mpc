function [A, B] = bicycle_model(par, Vx, mass_scale, stiffness_scale)
%BICYCLE_MODEL Linear bicycle model at constant speed.
%   States [beta; r] (sideslip angle, yaw rate), input Mz (yaw moment).
%   mass_scale and stiffness_scale make the model deliberately wrong for the
%   robustness study.

if nargin < 3
    mass_scale = 1;
end
if nargin < 4
    stiffness_scale = 1;
end

m = par.mass * mass_scale;
Caf = par.Caf * stiffness_scale;
Car = par.Car * stiffness_scale;
lf = par.l_f;
lr = par.l_r;

A = [-(Caf + Car) / (m * Vx),          (Car * lr - Caf * lf) / (m * Vx^2) - 1; ...
     (Car * lr - Caf * lf) / par.Izz,  -(lf^2 * Caf + lr^2 * Car) / (par.Izz * Vx)];
B = [0; 1 / par.Izz];
end
