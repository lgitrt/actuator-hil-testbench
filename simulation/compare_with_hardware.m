function [results, all_signals] = compare_with_hardware(modes, options)
%COMPARE_WITH_HARDWARE Replay the measured step tests in the Simulink model and plot both.
%
%   compare_with_hardware()                    all three modes
%   compare_with_hardware("speed")             one mode
%   compare_with_hardware(modes, supply_V=20.4, command_delay_s=0.002)
%
%   Reads measurements/step_<mode>.csv (written by tools/step_test.py), feeds the commands that were sent
%   to the actuator into actuator_model for the same control mode, and plots measured against simulated
%   telemetry in docs/figures/compare_<mode>.png. The measurement is never modified. It returns a table
%   with the RMS error of each signal, also as a fraction of the measured peak-to-peak value. The second
%   output holds the measured and simulated signals per mode (all_signals.<mode>.<signal>.hw / .sim / .t).
%
%   The model has two modes, like the driver's command types: controlSelector 0 = current (torque, 0xA1),
%   1 = position-speed. In position-speed mode a position command (position_command_ts = 1) runs planner,
%   position loop and speed loop (0xA4); without it (0) the position loop is bypassed and the ramped
%   speed command drives the speed loop (0xA2). So the speed test replays a speed command with
%   position_command_ts = 0.

arguments
    modes (1,:) string = ["current" "speed" "position"]
    options.supply_V (1,1) double = 20.4          % bench supply voltage of the measurements
    options.command_delay_s (1,1) double = NaN    % shift of the commands; default the CAN round trip of actuator_params, because the telemetry is stamped when the host receives it
    options.driver (1,1) struct = struct()        % overrides of actuator.driver fields, e.g. driver=struct('position_ki_radps_per_rad_s', 400)
    options.mechanical (1,1) struct = struct()    % overrides of actuator.mechanical fields, e.g. mechanical=struct('J_rotor_kg_m2', 4e-4)
    options.plot (1,1) logical = true             % false: only compute the error table (for parameter scans)
    options.reduced (1,1) logical = false         % also run the reduced real-time model (simulation/rt) and overlay it
    options.save (1,1) logical = true
end

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulation', 'rt'));
actuator = actuator_params();
for field = string(fieldnames(options.driver))'
    actuator.driver.(field) = options.driver.(field);
end
for field = string(fieldnames(options.mechanical))'
    actuator.mechanical.(field) = options.mechanical.(field);
end
command_delay_s = options.command_delay_s;
if isnan(command_delay_s)
    command_delay_s = actuator.driver.can_latency_s;
end
mode_number = dictionary(["current" "speed" "position"], [0 1 1]);
summary = table();

for mode = modes
    data = readtable(fullfile(root, 'measurements', "step_" + mode + ".csv"), 'TextType', 'string');
    kind = data.kind;
    cmd = data(kind == "cmd", :);
    reply = data(kind == "reply", :);
    angle = data(kind == "angle", :);
    start = data(kind == "start", :);
    if isempty(start)
        warning('compare_with_hardware:noStart', 'step_%s.csv has no start angle (rerun tools/step_test.py); the cogging phase is wrong.', mode);
        actuator.mechanical.theta0_rad = 0;
    else
        actuator.mechanical.theta0_rad = deg2rad(start.angle_deg(1));
    end
    t_end = max(data.t_s) + 0.05;

    t = (0:1e-4:t_end)';
    setpoint = interp1(cmd.t_s + command_delay_s, cmd.setpoint, t, 'previous', 'extrap');
    setpoint(isnan(setpoint)) = cmd.setpoint(1);
    zero = zeros(size(t));
    inputs = struct('theta_ref', zero, 'omega_ref', zero, 'torque_ref', zero, 'position_command', zero);
    switch mode
        case "current"
            inputs.torque_ref = setpoint * actuator.driver.host_current_scale * actuator.electrical.Kt_dq_Nm_per_A;
        case "speed"
            inputs.omega_ref = deg2rad(setpoint);
        case "position"
            inputs.theta_ref = deg2rad(setpoint);
            inputs.position_command = ones(size(t));
    end

    in = Simulink.SimulationInput('actuator_model');
    in = in.setVariable('actuator', actuator);
    in = in.setVariable('control_mode', mode_number(mode));
    in = in.setVariable('simulation_time', t_end);
    in = in.setVariable('theta_ref_ts', timeseries(inputs.theta_ref, t));
    in = in.setVariable('omega_ref_ts', timeseries(inputs.omega_ref, t));
    in = in.setVariable('torque_ref_ts', timeseries(inputs.torque_ref, t));
    in = in.setVariable('position_command_ts', timeseries(inputs.position_command, t));
    in = in.setVariable('V_dc_ts', timeseries(options.supply_V * ones(size(t)), t));
    in = in.setVariable('load_torque_ts', timeseries(zero, t));
    out = sim(in);

    sim_iq = out.logsout.getElement('iq_sim').Values;
    sim_speed = out.logsout.getElement('omega_est_sim').Values;
    sim_angle = out.logsout.getElement('theta_sim').Values;
    iq_sim = interp1(sim_iq.Time, sim_iq.Data, reply.t_s);
    speed_sim = rad2deg(interp1(sim_speed.Time, squeeze(sim_speed.Data), reply.t_s));
    angle_sim = rad2deg(interp1(sim_angle.Time, squeeze(sim_angle.Data), angle.t_s));

    signals = struct( ...
        'iq', struct('t', reply.t_s, 'hw', reply.iq_a, 'sim', iq_sim, 'label', 'torque current i_q [A]'), ...
        'speed', struct('t', reply.t_s, 'hw', reply.speed_dps, 'sim', speed_sim, 'label', 'speed [deg/s]'), ...
        'angle', struct('t', angle.t_s, 'hw', angle.angle_deg, 'sim', angle_sim, 'label', 'angle [deg]'));
    if options.reduced
        [iq_red, speed_red, angle_red] = run_reduced(actuator, mode, inputs, t, options.supply_V, reply.t_s, angle.t_s);
        signals.iq.red = iq_red;
        signals.speed.red = speed_red;
        signals.angle.red = angle_red;
    end
    for name = ["iq" "speed" "angle"]
        s = signals.(name);
        err = rms(s.hw - s.sim, 'omitnan');
        span = max(s.hw) - min(s.hw);
        red_vs_full = NaN;
        if options.reduced
            red_vs_full = rms(s.red - s.sim, 'omitnan') / max(span, eps);
        end
        summary = [summary; table(mode, name, err, err / max(span, eps), red_vs_full, ...
            'VariableNames', {'mode', 'signal', 'rms_error', 'rms_error_over_range', 'reduced_vs_full_over_range'})]; %#ok<AGROW>
    end
    if mode == "current" && options.plot
        fprintf('current mode: peak measured iq %.3f A for a peak command of %.3f A (ratio %.2f); the model assumes host_current_scale = %.2f\n', ...
            max(abs(reply.iq_a)), max(abs(cmd.setpoint)), max(abs(reply.iq_a)) / max(abs(cmd.setpoint)), actuator.driver.host_current_scale);
    end

    all_signals.(mode) = signals;
    if options.plot
        plot_mode(mode, setpoint, t, signals, root, options.save);
    end
end
if options.plot
    disp(summary);
end
results = summary;
end

function [iq, speed, angle] = run_reduced(actuator, mode, inputs, t, vdc, t_reply, t_angle)
% Run the reduced real-time model (simulation/rt) on the same commands and return its telemetry.
P = rt_params(actuator);
S = rt_state(0);
n = floor(t(end) / P.Ts);
tr = (0:n-1)' * P.Ts;
theta_ref = interp1(t, inputs.theta_ref, tr, 'previous', 'extrap');
omega_ref = interp1(t, inputs.omega_ref, tr, 'previous', 'extrap');
iq_cmd = interp1(t, inputs.torque_ref, tr, 'previous', 'extrap') / P.Kt;
pos_valid = interp1(t, inputs.position_command, tr, 'previous', 'extrap');
u = struct('mode', double(mode ~= "current"), 'pos_valid', 0, 'theta_ref', 0, 'omega_ref', 0, 'iq_cmd', 0, 'vdc', vdc, 'load', 0);
log = zeros(n, 3);
for k = 1:n
    u.pos_valid = pos_valid(k);
    u.theta_ref = theta_ref(k);
    u.omega_ref = omega_ref(k);
    u.iq_cmd = iq_cmd(k);
    [S, y] = actuator_rt_step(S, u, P);
    log(k, :) = [y.iq, y.omega_f, y.theta];
end
iq = interp1(tr, log(:, 1), t_reply);
speed = rad2deg(interp1(tr, log(:, 2), t_reply));
angle = rad2deg(interp1(tr, log(:, 3), t_angle));
end

function plot_mode(mode, setpoint, t, signals, root, do_save)
% Three stacked panels; the main signal of the mode comes first and shows the command (same unit).
order = struct('current', ["iq" "speed" "angle"], 'speed', ["speed" "iq" "angle"], 'position', ["angle" "speed" "iq"]);
units = struct('current', 'current command [A]', 'speed', 'speed command [deg/s]', 'position', 'position command [deg]');
fig = figure('Color', 'w', 'Position', [100 100 900 760], 'Name', char("compare " + mode));
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, char("RMD-L-7015, " + mode + " mode: hardware vs simulation"), 'FontWeight', 'bold');
xlabel(tl, 'time [s]');
for k = 1:3
    name = order.(mode)(k);
    s = signals.(name);
    ax = nexttile(tl);
    hold(ax, 'on');
    if k == 1
        plot(ax, t, setpoint, '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.2, 'DisplayName', units.(mode));
    end
    plot(ax, s.t, s.hw, 'k-', 'LineWidth', 1.6, 'DisplayName', 'hardware');
    plot(ax, s.t, s.sim, '-', 'Color', [0 0.447 0.741], 'LineWidth', 1.4, 'DisplayName', 'simulation');
    if isfield(s, 'red')
        plot(ax, s.t, s.red, '--', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2, 'DisplayName', 'reduced real-time model');
    end
    grid(ax, 'on');
    box(ax, 'on');
    ylabel(ax, s.label);
    if k == 1
        legend(ax, 'Location', 'best');
    end
    ax.FontSize = 10;
end
if do_save
    suffix = "";
    if isfield(signals.iq, 'red')
        suffix = "_reduced";   % keep the three-curve plot apart from the published two-curve plot
    end
    folder = fullfile(root, 'docs', 'figures');
    if ~isfolder(folder)
        mkdir(folder);
    end
    exportgraphics(fig, fullfile(folder, "compare_" + mode + suffix + ".png"), 'Resolution', 200);
end
end
