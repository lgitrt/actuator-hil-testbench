%CREATE_INPUTS Workspace setup for running actuator_model by hand (without measurements).
%
%   Puts these variables in the base workspace; press Run in Simulink afterwards:
%     actuator             parameter struct from actuator_params()
%     control_mode         0 current (torque), 1 position-speed       -> controlSelector
%     position_command_ts  1 = position command (planner, position loop, speed loop),
%                          0 = speed command only (position loop bypassed); position-speed mode only
%     theta_ref_ts         position reference [rad]
%     omega_ref_ts         speed reference [rad/s]
%     torque_ref_ts        torque reference [N*m]
%     V_dc_ts              DC bus voltage [V]
%     load_torque_ts       external load torque [N*m]
%     simulation_time      stop time [s]
%
%   To compare with the bench measurements use compare_with_hardware instead.

actuator = actuator_params();
control_mode = 1;
simulation_time = 2;

dt = 1e-4;
t = (0:dt:simulation_time)';
step_at = 0.2;

position_command_ts = timeseries(ones(size(t)), t);                  % set to zeros for a speed command
theta_ref_ts   = timeseries(deg2rad(45) * (t >= step_at), t);      % 45 deg position step
omega_ref_ts   = timeseries(deg2rad(300) * (t >= step_at), t);     % 300 deg/s speed step
torque_ref_ts  = timeseries(0.15 * (t >= step_at & t < step_at + 0.03), t);   % 30 ms torque pulse (control_mode = 0)
V_dc_ts        = timeseries(actuator.electrical.V_supply_V * ones(size(t)), t);
load_torque_ts = timeseries(zeros(size(t)), t);

clear dt t step_at
