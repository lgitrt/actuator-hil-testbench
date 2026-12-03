function actuator = actuator_params()
%ACTUATOR_PARAMS Parameters of the RMD-L-7015 actuator (MC200 driver).
%
%   actuator = actuator_params() returns a struct with the sub-structs
%     .electrical   motor winding and magnet parameters
%     .mechanical   rotor, friction, and torque/speed limits
%     .driver       MC200 driver limits, current loop, CAN, encoder, temperature
%
%   Every value is tagged in a comment:
%     [datasheet]    copied from data_sheets/rmd_l7015
%     [derived]      computed from datasheet values (formula given)
%     [PLACEHOLDER]  invented value, NOT measured. Must be measured on the bench.
%   Units are in the field names (SI unless stated).

    %% Electrical
    e.V_supply_min_V = 12;           % [datasheet]
    e.V_supply_max_V = 24;           % [datasheet]
    e.V_supply_V     = 24;           % [datasheet] voltage of the characteristic curve (24.04 V)
    e.winding        = 'Y';          % [datasheet]
    e.pole_pairs     = 14;           % [datasheet]
    e.R_line_ohm     = 1.14;         % [datasheet] line-to-line
    e.L_line_H       = 1.25e-3;      % [datasheet] phase-to-phase
    e.Kv_rpm_per_V   = 34;           % [datasheet] taken as rpm per volt of DC bus voltage
    e.Kt_datasheet_Nm_per_A = 0.28;  % [datasheet] equals 1/Kv (BLDC convention), current convention not stated
    e.I_nominal_A    = 3.62;         % [datasheet]
    e.I_max_instant_A = 15;          % [datasheet]

    e.R_phase_ohm = e.R_line_ohm / 2;     % [derived] Y winding: R_phase = R_line / 2
    e.Ld_H = e.L_line_H / 2;              % [derived] Y winding: L_phase = L_line / 2
    e.Lq_H = e.Ld_H;                      % [derived] assumes surface magnets (Ld = Lq); check by measurement
    Kv_radps_per_V = e.Kv_rpm_per_V * 2*pi/60;
    % One flux linkage lambda_m gives both the back-EMF and the torque of the model, as in a real PMSM:
    %   back-EMF   e = p * lambda_m * w_mech                (phase peak)
    %   torque     Te = 1.5 * p * lambda_m * iq             (iq as peak-phase current)
    % lambda_m comes from the back-EMF: with SVPWM the phase-peak voltage limit is Vdc/sqrt(3), and at no load
    % Vdc/sqrt(3) = p * lambda_m * w_mech with w_mech = Kv * Vdc. Kt is then DERIVED (0.243 N*m/A). The
    % datasheet's own Kt of 0.28 N*m/A (= 1/Kv, a line-to-line, current-convention-free number) is 15 % higher
    % and kept only as a reference; the open question is the current convention of the telemetry iq.
    e.lambda_m_Wb = 1 / (sqrt(3) * e.pole_pairs * Kv_radps_per_V);   % [derived]
    e.Kt_dq_Nm_per_A = 1.5 * e.pole_pairs * e.lambda_m_Wb;           % [derived] torque per A of q-axis current used by the model
    e.w_noload_model_rpm = e.V_supply_V / sqrt(3) / (e.pole_pairs * e.lambda_m_Wb) * 60/(2*pi);   % [derived] check vs 805-838 rpm (Kv = 34 rpm/V)

    e.current_sense_noise_A = 0.02;  % [PLACEHOLDER] invented, measure from telemetry at standstill

    %% Mechanical
    % Rotor inertia. Kt/J is fitted to the current-mode step responses, where no loop gain is involved
    % (simulation/fit_model.m, J alone, with friction and the measured cogging in the model): 630 rad/s^2 per A
    % of telemetry iq. Training and validation recordings (measurements/, measurements/validation) agree: the
    % current-mode angle error jumps from about 0.13 to about 0.5 when J is above 0.7 times this value (the
    % shaft stays in the detent), and is flat below. Fitting more parameters (static and Coulomb friction)
    % overfitted the validation data. The cogging model matters here: with the earlier, power-up dependent
    % cogging the fit gave 352. J follows from Kt, so the simulated currents, speeds and angles do not depend
    % on Kt itself, but the torque the actuator exerts on a load (the pendulum) does. J is 4.8x the datasheet
    % value; the datasheet rotor inertia and the true Kt are not resolved.
    m.J_rotor_datasheet_kg_m2 = 933e-7;                    % [datasheet] 933 g*cm^2
    Kt_over_J_radps2_per_A = 630;                          % [FITTED] current-mode steps, validated on separate recordings
    m.J_rotor_kg_m2 = e.Kt_dq_Nm_per_A / Kt_over_J_radps2_per_A;   % [FITTED ratio / derived] used by the model
    m.mass_kg       = 0.36;          % [datasheet]
    m.gear_ratio    = 1;             % assumption: datasheet lists no reducer
    m.T_nominal_Nm      = 1.0;       % [datasheet]
    m.T_max_instant_Nm  = 3.8;       % [datasheet]
    m.w_nominal_rpm     = 580;       % [datasheet]
    m.w_max_noload_rpm  = 805;       % [datasheet]
    m.w_noload_curve_rpm = 838.2;    % [datasheet] first row of the characteristic curve

    % Friction from constant-speed sweeps and the slow acceleration ramps of the motor's speed loop
    % (tools/friction_test.py sweep and curve, 19-2250 deg/s, both directions, measurements/friction_curve.csv),
    % in telemetry iq, converted with Kt (derived from the back-EMF, see above):
    %   iq = 0.180 A * sign(speed) + 4.3e-5 A/(deg/s) * speed, rms 5 mA over 27 points
    % The curve is linear over the whole range: adding a speed^2 term changes the fit by less than
    % 1 mA (7e-10 A/(deg/s)^2), so the Coulomb + viscous blocks in the model are enough.
    % Friction appears once in the model: Te = 1.5*p*lambda_m*iq is the electromagnetic torque, and the
    % mechanical equation subtracts this friction from it. Kt does not contain friction.
    % Not seen: a Stribeck bump down to 20 deg/s. The rest-state holding current of 0.3-0.57 A is larger
    % because of the position-dependent cogging torque (see cogging notes below).
    friction_coulomb_a        = 0.180;     % [MEASURED] A
    friction_viscous_a_per_dps = 4.3e-5;   % [MEASURED] A per deg/s
    friction_static_a         = 0.28;      % [MEASURED] breakaway current minus the cogging current at the break angle, 0.19-0.34 A over the three breakaway runs (tools/friction_test.py breakaway)
    m.T_coulomb_Nm           = friction_coulomb_a * e.Kt_dq_Nm_per_A;                         % [MEASURED] about 0.044 N*m
    m.B_viscous_Nm_per_radps = friction_viscous_a_per_dps * (180/pi) * e.Kt_dq_Nm_per_A;      % [MEASURED] about 6.0e-4 N*m*s/rad
    m.T_static_Nm            = friction_static_a * e.Kt_dq_Nm_per_A;                          % [MEASURED] about 0.068 N*m, holds the shaft at rest below this torque
    m.stribeck_speed_dps     = 3;     % [PLACEHOLDER] speed over which the friction falls from static to Coulomb; the sweeps show no bump at 20 deg/s, so it is below that
    m.stick_speed_dps        = 0.3;   % [PLACEHOLDER] numerical smoothing of the sign: friction reaches its full value above this speed
    % Caution: extrapolated to the 838 rpm (5030 deg/s) no-load point these give about 9 W, more than the
    % 5.82 W input power in the datasheet's no-load row. The motor's speed loop only reaches about
    % 2250 deg/s here (acceleration limit of about 500 deg/s^2), so the range above is not measured.
    % Either the curve bends down above 2250 deg/s, or the torque per telemetry-A is smaller than Kt.

    % Cogging (position-dependent) torque, from three-turn slow sweeps in both directions at 10 and 20 deg/s
    % (python tools/friction_test.py sweep --speeds 10 20 --revs 3, then cogging with --harmonics; the fitted
    % harmonics are read from measurements/friction/cogging.csv, plot docs/figures/cogging.png). As harmonics
    % of the absolute shaft angle theta: iq_cogging = sum A_h * cos(h * theta - phi_h), in telemetry A.
    % Fitted on the 10 deg/s passes, the 18 harmonics (multiples of the 14 pole pairs and of the 24 slots up
    % to 168, the slot-pole period) leave 0.04 A of the independent 20 deg/s passes unexplained, against 0.08 A
    % for five harmonics and 0.12 A without. A raw angle-binned map is noisier than the harmonic fit and put
    % false detents into the model, so the harmonics are used.
    % Caution: the one-per-electrical-turn component (h = 14) fell from 0.18 A to 0.018 A between two sweeps
    % that were separated by a power cycle, while h = 28 and the slot harmonics did not move. A current offset
    % that the driver recalibrates at power-up does this, so h = 14 (and maybe h = 28) is a property of the
    % power-up, not of the motor. Rerun the sweep and the cogging fit after every power cycle, and record the
    % step tests in the same power-up as the sweep.
    % The model applies it as a resisting torque Kt * iq_cogging(theta + theta0), with theta0 the absolute
    % angle at the start of the run (compare_with_hardware reads it from the step test).
    cogging_file = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'measurements', 'friction', 'cogging.csv');
    cog = readtable(cogging_file);
    m.cogging_harmonics   = cog.harmonic';                           % [MEASURED] per mechanical revolution
    m.cogging_amplitude_a = cog.amplitude_a';                        % [MEASURED] A
    m.cogging_phase_rad   = cog.phase_rad';                          % [MEASURED] rad
    m.cogging_theta_rad   = linspace(0, 2*pi, 5761)';                % [derived] lookup table grid, 0.0625 deg
    m.cogging_torque_Nm   = e.Kt_dq_Nm_per_A * sum(m.cogging_amplitude_a .* ...
        cos(m.cogging_harmonics .* m.cogging_theta_rad - m.cogging_phase_rad), 2);   % [derived] N*m
    m.theta0_rad          = 0;         % absolute shaft angle of the model's angle 0 (set per run)

    %% Driver (MC200), encoder, CAN, temperature
    d.I_normal_A  = 8;               % [datasheet]
    d.I_instant_A = 15;              % [datasheet]
    d.encoder_bits = 18;             % [datasheet] magnetic encoder
    d.encoder_resolution_rad = 2*pi / 2^d.encoder_bits;   % [derived]
    d.control_precision_deg = 0.01;  % [datasheet]
    d.can_bitrate_bps = 1e6;         % [datasheet]
    d.T_work_min_C    = -20;         % [datasheet]
    d.T_work_max_C    = 80;          % [datasheet]
    d.T_demagnetize_C = 120;         % [datasheet]

    d.control_period_s = 1e-4;       % driver period of the model (10 kHz; the real current loop runs at 15 kHz, which does not fit the 10 us solver step)
    d.can_command_period_s = 3e-3;   % [MEASURED] the motor handles one command per 3 ms and drops the others (measurements/can_command_timing.csv: 144 commands at 3 ms, 144 replies)
    d.can_latency_s        = 3.6e-3; % [MEASURED] median command-to-reply time, host side incl. USB (same file); the effect on iq starts 3-6 ms after the command
    d.thermal_R_th_K_per_W = 5;      % [PLACEHOLDER] invented, measure with a temperature log
    d.lowpass_cutoff_f = 300; % [Hz]

    % The motor's own controller gains, read with `python tools/rmd_can.py params`. The manual gives them
    % as bare floats without units, so the conversion below is an ASSUMPTION that the model comparison
    % checks: every integral gain acts per control sample (ki_continuous = ki * loop rate), and
    %   current loop   kp in V/A
    %   speed loop     kp in A per rad/s
    %   position loop  kp in deg/s per encoder count (18 bit)
    % With these units the speed loop has a bandwidth of Kt*kp/J = 26 Hz and the position loop 5.8 Hz.
    g.current_kp  = 1;      g.current_ki  = 0.1;     % [MEASURED] 15 kHz loop
    g.speed_kp    = 0.15;   g.speed_ki    = 0.005;   % [MEASURED] 5 kHz loop
    g.position_kp = 0.05;   g.position_ki = 0.005;   g.position_kd = 0;   % [MEASURED] 1 kHz loop
    g.position_accel_dps2 = 5000;  g.position_decel_dps2 = 5000;          % [MEASURED] position planning
    g.speed_accel_dps2    = 500;   g.speed_decel_dps2    = 500;           % [MEASURED] speed planning
    d.motor_gains = g;
    counts_to_rad = 2*pi / 2^d.encoder_bits;

    d.current_kp_V_per_A   = g.current_kp;               % [derived] V/A; also kp = wc*L gives wc = 1600 rad/s (255 Hz)
    d.current_ki_V_per_As  = g.current_ki * 15e3;        % [derived] V/(A*s)
    d.current_loop_bw_Hz   = d.current_kp_V_per_A / (2*pi*e.Lq_H);   % [derived]
    d.iq_limit_A           = e.I_nominal_A;  % [PLACEHOLDER] the vendor software's Max Torque Current is not read yet
    d.torque_limit_Nm      = d.iq_limit_A * e.Kt_dq_Nm_per_A;   % [derived] limit of the speed controller output

    % Speed PI loop (torque output in N*m, from A with Kt) and position PID loop (speed output in rad/s,
    % limited to the maximum speed of the 0xA4 command): a cascade like the motor's. Both run at the driver
    % period (10 kHz instead of 5 kHz and 1 kHz).
    d.out_loop_ts            = d.control_period_s;   % [derived] sample time of the outer-loop subsystem
    % With Kt/J = 550 the step responses of the speed and position modes only match if the speed-loop gains
    % are twice the nominal unit reading above (a scan with J and the gains scaled together: all errors fall
    % up to a factor of 2-2.5). The unit of the speed gains is therefore uncertain by that factor.
    d.speed_gain_scale       = 2;            % [FITTED]
    d.pid_filter_N_radps     = 500;          % [PLACEHOLDER] derivative filter coefficient (needs N*Ts < 2)
    d.speed_kp_Nm_per_radps  = d.speed_gain_scale * g.speed_kp * e.Kt_dq_Nm_per_A;            % [derived] N*m per rad/s
    d.speed_ki_Nm_per_rad    = d.speed_gain_scale * g.speed_ki * 5e3 * e.Kt_dq_Nm_per_A;      % [derived] N*m per rad
    d.speed_kd_Nm_s2_per_rad = 0;                                        % [derived] no derivative in the speed loop
    d.position_kp_radps_per_rad   = g.position_kp * (pi/180) / counts_to_rad;       % [derived] (rad/s) per rad
    d.position_ki_radps_per_rad_s = g.position_ki * 1e3 * (pi/180) / counts_to_rad; % [derived] (rad/s) per (rad*s)
    d.position_kd_radps_per_radps = g.position_kd * 1e3 * (pi/180) / counts_to_rad; % [derived]
    d.position_max_speed_dps = 360;          % speed limit of the position command, as sent by tools/step_test.py (--max-speed)
    % The position loop acts on the planner's trajectory with the planner's speed fed forward. Without the
    % feed-forward the integral gain has to follow the moving reference, and then it winds up against the
    % cogging and stiction at standstill and the simulation hunts (hold speed ripple 23 deg/s against 4 deg/s
    % on the hardware). With it, the integral gain can be small. Both are FITTED to the position step test;
    % the unit of the motor's integral gain is not documented, so 0.1 times the "per sample" reading is used.
    d.position_feedforward   = 1;            % [FITTED] share of the planner's speed added to the position loop output (0..1)
    d.position_ki_scale      = 0.1;          % [FITTED] factor on the position integral gain
    d.position_ki_radps_per_rad_s = d.position_ki_scale * d.position_ki_radps_per_rad_s;
    d.speed_accel_limit_dps2 = g.speed_accel_dps2;       % [MEASURED] speed planning of the 0xA2 command
    d.position_accel_limit_dps2 = g.position_accel_dps2; % [MEASURED] position planning of the 0xA4 command

    % The torque telemetry iq divided by the commanded 0xA1 current, from the 30 ms current steps.
    d.host_current_scale = 1.0;              % [MEASURED] 0.97-1.05 (measurements/step_current.csv)

    actuator.electrical = e;
    actuator.mechanical = m;
    actuator.driver     = d;
end
