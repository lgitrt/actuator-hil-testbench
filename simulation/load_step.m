function d = load_step(mode, folder, command_delay_s, actuator)
%LOAD_STEP Read a recorded step test and build the model inputs.
%
%   d = load_step(mode, folder, command_delay_s, actuator)
%
%   mode     "current", "speed" or "position"
%   folder   folder with step_<mode>.csv written by tools/step_test.py
%   d        struct with the measured telemetry (cmd, reply, angle tables), the commands on a 100 us grid
%            (t, setpoint, inputs.theta_ref/omega_ref/torque_ref/position_command), the end time and the
%            absolute start angle theta0_rad (for the cogging torque). The commands are delayed by
%            command_delay_s, because the telemetry is stamped when the host receives it.

arguments
    mode (1,1) string
    folder (1,1) string
    command_delay_s (1,1) double
    actuator (1,1) struct
end

data = readtable(fullfile(folder, "step_" + mode + ".csv"), 'TextType', 'string');
kind = data.kind;
d.mode = mode;
d.cmd = data(kind == "cmd", :);
d.reply = data(kind == "reply", :);
d.angle = data(kind == "angle", :);
start = data(kind == "start", :);
if isempty(start)
    warning('load_step:noStart', 'step_%s.csv has no start angle (rerun tools/step_test.py); the cogging phase is wrong.', mode);
    d.theta0_rad = 0;
else
    d.theta0_rad = deg2rad(start.angle_deg(1));
end
d.t_end = max(data.t_s) + 0.05;

t = (0:1e-4:d.t_end)';
setpoint = interp1(d.cmd.t_s + command_delay_s, d.cmd.setpoint, t, 'previous', 'extrap');
setpoint(isnan(setpoint)) = d.cmd.setpoint(1);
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
d.t = t;
d.setpoint = setpoint;
d.inputs = inputs;
end
