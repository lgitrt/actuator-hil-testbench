function [S, y] = actuator_rt_step(S, u, P)
%ACTUATOR_RT_STEP One fixed step of the reduced real-time actuator model.
%
%   [S, y] = actuator_rt_step(S, u, P) advances the state S by P.Ts seconds and returns the outputs y.
%   Plain scalars and one struct per argument only, so MATLAB Coder can turn it into C for the STM32
%   plant emulator. Build P with rt_params and the initial state with rt_state.
%
%   Inputs u:   mode        0 current (0xA1), 1 position-speed
%               pos_valid   1 = position command (0xA4), 0 = speed command (0xA2); position-speed mode only
%               theta_ref   position command [rad]
%               omega_ref   speed command [rad/s]
%               iq_cmd      current command [A]
%               vdc         DC bus voltage [V]
%               load        external load torque [N*m]
%   Outputs y:  theta [rad], omega [rad/s], omega_f [rad/s, filtered speed estimate], iq [A]
%   The shaft angle theta is relative to the start; P.theta0 is the absolute start angle for the cogging table.
%
%   Same structure as actuator_model.slx: planner -> position PID (+ planner speed) -> speed PI -> current
%   PI with back-EMF feed-forward -> q-axis current -> Te = 1.5 p lambda iq -> mechanics with Stribeck
%   friction, stiction and cogging. The d-axis current is taken as zero and the cross-coupling is
%   cancelled by the driver's decoupling, so only the q-axis is modelled.

Ts = P.Ts;

% speed measurement: one-pole low-pass on the true speed (encoder quantization is negligible)
S.omega_f = S.omega_f + P.alpha * (S.omega - S.omega_f);

% planner: trapezoid towards the position command, speed limited and with limited acceleration
err_plan = u.theta_ref - S.plan_pos;
v_des = sign(err_plan) * min(sqrt(2 * P.pos_accel * abs(err_plan)), P.pos_vmax);
if u.pos_valid == 0
    v_des = cast(0, 'like', v_des);
    S.plan_pos = S.theta;    % no position command: the planner follows the shaft
end
S.plan_v = S.plan_v + min(max(v_des - S.plan_v, -P.pos_accel * Ts), P.pos_accel * Ts);
S.plan_pos = S.plan_pos + S.plan_v * Ts;

% position loop (1 kHz): PI on the planned position, planner speed fed forward
if S.cnt == 0
    e_p = S.plan_pos - S.theta;
    v_pid = P.pos_kp * e_p + S.pos_int;
    v_sat = min(max(v_pid, -P.pos_vmax), P.pos_vmax);
    if v_pid == v_sat
        S.pos_int = S.pos_int + P.pos_ki * e_p * P.Ts_pos;
    end
    S.v_pos = v_sat + P.pos_ff * S.plan_v;
end
S.cnt = S.cnt + 1;
if S.cnt >= P.n_pos
    S.cnt = cast(0, 'like', S.cnt);
end

% speed command ramp (0xA2 path)
S.omega_ramp = S.omega_ramp + min(max(u.omega_ref - S.omega_ramp, -P.spd_accel * Ts), P.spd_accel * Ts);

% speed loop (5 kHz): PI, torque output limited, clamping anti-windup
if u.pos_valid ~= 0
    speed_ref = S.v_pos;
else
    speed_ref = S.omega_ramp;
end
e_s = speed_ref - S.omega_f;
tau = P.spd_kp * e_s + S.spd_int;
tau_sat = min(max(tau, -P.tau_lim), P.tau_lim);
if tau == tau_sat
    S.spd_int = S.spd_int + P.spd_ki * e_s * Ts;
end

if u.mode == 0
    iq_ref = u.iq_cmd;
else
    iq_ref = tau_sat / P.Kt;
end
iq_ref = min(max(iq_ref, -P.i_max), P.i_max);

% current loop: PI plus back-EMF feed-forward, voltage limited to vdc / sqrt(3)
bemf = P.p * P.lambda * S.omega;
e_i = iq_ref - S.iq;
v_lim = u.vdc / sqrt(3);
v = P.cur_kp * e_i + S.cur_int + bemf;
v_sat = min(max(v, -v_lim), v_lim);
if v == v_sat
    S.cur_int = S.cur_int + P.cur_ki * e_i * Ts;
end
S.iq = S.iq + Ts / P.L * (v_sat - P.R * S.iq - bemf);

% mechanics
Te = 1.5 * P.p * P.lambda * S.iq;
Tnet = Te - cogging_torque(S.theta + P.theta0, P) - u.load;
if S.stuck && abs(Tnet) <= P.T_static
    omega_new = cast(0, 'like', S.omega);
else
    S.stuck = false;
    if S.omega ~= 0
        s = sign(S.omega);
    else
        s = sign(Tnet);
    end
    Tf = s * P.T_coulomb * (1 + (P.T_static / P.T_coulomb - 1) * exp(-(S.omega / P.omega_stribeck)^2));
    omega_new = (S.omega + Ts / P.J * (Tnet - Tf)) / (1 + Ts * P.B / P.J);
    if S.omega ~= 0 && omega_new * S.omega < 0
        omega_new = cast(0, 'like', S.omega);       % friction stops the shaft within this step
        S.stuck = true;
    end
end
S.omega = omega_new;
S.theta = S.theta + Ts * S.omega;

y.theta = S.theta;
y.omega = S.omega;
y.omega_f = S.omega_f;
y.iq = S.iq;
end

function T = cogging_torque(theta, P)
% Linear interpolation in the periodic cogging table (uniform grid over one turn).
x = mod(theta, 2 * pi) / (2 * pi) * P.cog_n;
i = floor(x);
f = x - i;
j = i + 1;
k = j + 1;
if k > P.cog_n
    k = cast(1, 'like', k);
end
T = (1 - f) * P.cog_table(j) + f * P.cog_table(k);
end
