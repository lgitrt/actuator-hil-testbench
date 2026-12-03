function log = rt_run(P, S, mode, theta_ref, omega_ref, iq_cmd, pos_valid, vdc)
%RT_RUN Run the reduced real-time model over command arrays on its own step grid.
%
%   log = rt_run(P, S, mode, theta_ref, omega_ref, iq_cmd, pos_valid, vdc)
%
%   One row of log per step: [iq, filtered speed, angle]. The command arrays are column vectors with
%   one value per step. Written so MATLAB Coder can build a MEX (rt_build_mex), which makes parameter
%   fitting fast.

n = numel(theta_ref);
log = zeros(n, 3);
u = struct('mode', mode, 'pos_valid', 0, 'theta_ref', 0, 'omega_ref', 0, 'iq_cmd', 0, 'vdc', vdc, 'load', 0);
for k = 1:n
    u.pos_valid = pos_valid(k);
    u.theta_ref = theta_ref(k);
    u.omega_ref = omega_ref(k);
    u.iq_cmd = iq_cmd(k);
    [S, y] = actuator_rt_step(S, u, P);
    log(k, 1) = y.iq;
    log(k, 2) = y.omega_f;
    log(k, 3) = y.theta;
end
end
