function [iq, speed, angle] = rt_simulate(actuator, d, vdc, t_reply, t_angle)
%RT_SIMULATE Run the reduced model on a recorded step test and return its telemetry.
%
%   [iq, speed, angle] = rt_simulate(actuator, d, vdc, t_reply, t_angle)
%
%   d is the struct from load_step. iq and speed are returned at t_reply [s], angle [deg] at t_angle.
%   Uses the compiled rt_run_mex when it exists (build it with rt_build_mex), else the MATLAB code.

here = fileparts(mfilename('fullpath'));
addpath(here);
P = rt_params(actuator);
S = rt_state(0);
n = floor(d.t(end) / P.Ts);
tr = (0:n-1)' * P.Ts;
theta_ref = interp1(d.t, d.inputs.theta_ref, tr, 'previous', 'extrap');
omega_ref = interp1(d.t, d.inputs.omega_ref, tr, 'previous', 'extrap');
iq_cmd = interp1(d.t, d.inputs.torque_ref, tr, 'previous', 'extrap') / P.Kt;
pos_valid = interp1(d.t, d.inputs.position_command, tr, 'previous', 'extrap');
mode = double(d.mode ~= "current");
if exist('rt_run_mex', 'file') == 3
    log = rt_run_mex(P, S, mode, theta_ref, omega_ref, iq_cmd, pos_valid, vdc);
else
    log = rt_run(P, S, mode, theta_ref, omega_ref, iq_cmd, pos_valid, vdc);
end
iq = interp1(tr, log(:, 1), t_reply);
speed = rad2deg(interp1(tr, log(:, 2), t_reply));
angle = rad2deg(interp1(tr, log(:, 3), t_angle));
end
