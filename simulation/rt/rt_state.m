function S = rt_state(theta0)
%RT_STATE Initial state of the reduced real-time model at rest at the absolute shaft angle theta0 [rad].

arguments
    theta0 (1,1) double = 0
end
S.theta = theta0;
S.omega = 0;
S.omega_f = 0;
S.iq = 0;
S.cur_int = 0;
S.spd_int = 0;
S.pos_int = 0;
S.v_pos = 0;
S.plan_pos = theta0;
S.plan_v = 0;
S.omega_ramp = 0;
S.cnt = 0;
S.stuck = true;
end
