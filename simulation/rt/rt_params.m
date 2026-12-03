function P = rt_params(actuator, Ts)
%RT_PARAMS Parameters of the reduced real-time model (actuator_rt_step) from actuator_params.
%
%   P = rt_params(actuator)        base step 200 us (5 kHz, the speed-loop rate of the motor)
%   P = rt_params(actuator, Ts)

arguments
    actuator (1,1) struct
    Ts (1,1) double = 200e-6
end
e = actuator.electrical;
m = actuator.mechanical;
d = actuator.driver;

P.Ts = Ts;
P.Ts_pos = 1e-3;                                   % position loop period of the motor
P.n_pos = round(P.Ts_pos / Ts);
P.alpha = 1 - exp(-2 * pi * d.lowpass_cutoff_f * Ts);

P.Kt = e.Kt_dq_Nm_per_A;
P.p = e.pole_pairs;
P.lambda = e.lambda_m_Wb;
P.R = e.R_phase_ohm;
P.L = e.Lq_H;
P.cur_kp = d.current_kp_V_per_A;
P.cur_ki = d.current_ki_V_per_As;
P.i_max = e.I_max_instant_A;
P.tau_lim = d.torque_limit_Nm;

P.spd_kp = d.speed_kp_Nm_per_radps;
P.spd_ki = d.speed_ki_Nm_per_rad;
P.spd_accel = deg2rad(d.speed_accel_limit_dps2);
P.pos_kp = d.position_kp_radps_per_rad;
P.pos_ki = d.position_ki_radps_per_rad_s;
P.pos_ff = d.position_feedforward;
P.pos_vmax = deg2rad(d.position_max_speed_dps);
P.pos_accel = deg2rad(d.position_accel_limit_dps2);

P.J = m.J_rotor_kg_m2;
P.B = m.B_viscous_Nm_per_radps;
P.T_coulomb = m.T_coulomb_Nm;
P.T_static = m.T_static_Nm;
P.omega_stribeck = deg2rad(m.stribeck_speed_dps);
P.cog_n = numel(m.cogging_theta_rad) - 1;          % the last table point repeats the first
P.cog_table = m.cogging_torque_Nm(1:P.cog_n).';    % N*m
P.theta0 = m.theta0_rad;                           % absolute shaft angle at the start of the run
end
