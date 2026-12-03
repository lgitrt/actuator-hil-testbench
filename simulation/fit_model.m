function result = fit_model(options)
%FIT_MODEL Fit the actuator parameters to the recorded step tests with the reduced real-time model.
%
%   result = fit_model()                         fit on measurements/step_*.csv
%   result = fit_model(validate="measurements/validation")   also report the error on other recordings
%
%   The reduced model (simulation/rt) matches actuator_model.slx and runs in milliseconds as a MEX
%   (run rt_build_mex once). The cost is the sum over modes and signals of the squared RMS error as a
%   fraction of the measured range (iq weighted 0.5), the same figure compare_with_hardware reports.
%   Nothing is written: the result lists the fitted values, and the numbers worth keeping are copied
%   into actuator_params.m by hand, with the [FITTED] tag.

arguments
    options.folder (1,1) string = ""
    options.validate (1,1) string = ""
    options.modes (1,:) string = ["current" "speed" "position"]
    options.restarts (1,1) double = 3              % extra starts from perturbed values, the cost is not smooth
    options.free (1,:) string = strings(1, 0)      % names of the parameters to fit; default all
    options.verbose (1,1) logical = true
end

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(here, fullfile(here, 'rt'));
if exist('rt_run_mex', 'file') ~= 3
    warning('fit_model:noMex', 'rt_run_mex not built; the fit will be slow. Run rt_build_mex.');
end
folder = options.folder;
if folder == ""
    folder = fullfile(root, 'measurements');
end

base = actuator_params();
spec = parameter_spec(base);
if ~isempty(options.free)
    spec = spec(ismember({spec.name}, options.free));
end
data = load_all(options.modes, folder, base);

x0 = [spec.x0]';
lb = [spec.lb]';
ub = [spec.ub]';
scale = x0;                                       % optimise z = x ./ x0
scale(x0 == 0) = 1;
residual = @(z) residuals(z .* scale, spec, base, data);
opts = optimoptions('lsqnonlin', 'Display', 'off', 'FiniteDifferenceStepSize', 2e-2, ...
    'MaxFunctionEvaluations', 4000, 'MaxIterations', 80, 'StepTolerance', 1e-6, 'FunctionTolerance', 1e-8);

cost0 = sum(residual(x0 ./ scale) .^ 2);
best = struct('x', x0, 'cost', cost0);
rng(1);
for attempt = 0:options.restarts
    start = x0;
    if attempt > 0
        start = min(max(x0 .* (1 + 0.15 * randn(size(x0))), lb), ub);
    end
    [z, ~] = lsqnonlin(residual, start ./ scale, lb ./ scale, ub ./ scale, opts);
    cost = sum(residual(z) .^ 2);
    if options.verbose
        fprintf('start %d: cost %.5f (initial %.5f)\n', attempt, cost, cost0);
    end
    if cost < best.cost
        best = struct('x', z .* scale, 'cost', cost);
    end
end

fitted = apply_all(best.x, spec, base);
result.parameters = table({spec.name}', x0, best.x, lb, ub, 'VariableNames', {'name', 'initial', 'fitted', 'lower', 'upper'});
result.cost_initial = cost0;
result.cost_fitted = best.cost;
result.errors_initial = error_table(base, data, spec, x0);
result.errors_fitted = error_table(base, data, spec, best.x);
if options.verbose
    disp(result.parameters);
    fprintf('cost %.5f -> %.5f\n', cost0, best.cost);
    disp(join(result.errors_initial, result.errors_fitted, 'Keys', {'mode', 'signal'}, 'LeftVariables', {'mode', 'signal', 'rms_over_range'}, 'RightVariables', 'rms_over_range'));
end
if options.validate ~= ""
    vdata = load_all(options.modes, options.validate, base);
    result.validation_initial = error_table(base, vdata, spec, x0);
    result.validation_fitted = error_table(base, vdata, spec, best.x);
    if options.verbose
        disp('validation data (not used in the fit): initial | fitted');
        disp(join(result.validation_initial, result.validation_fitted, 'Keys', {'mode', 'signal'}, ...
            'LeftVariables', {'mode', 'signal', 'rms_over_range'}, 'RightVariables', 'rms_over_range'));
    end
end
result.fitted_actuator = fitted;
end

function spec = parameter_spec(a)
% name, start value, bounds; the value is the parameter itself (scales start at 1).
Tstat_ratio = a.mechanical.T_static_Nm / a.mechanical.T_coulomb_Nm;
spec = struct('name', {'J scale', 'Coulomb scale', 'static / Coulomb', 'viscous scale', 'cogging scale', 'cogging phase [deg]', ...
    'speed kp scale', 'speed ki scale', 'position kp scale', 'position ki scale'}, ...
    'x0', {1, 1, Tstat_ratio, 1, 1, 0, 1, 1, 1, 1}, ...
    'lb', {0.5, 0.5, 1, 0.3, 0.3, -5, 0.3, 0.1, 0.3, 0.05}, ...
    'ub', {2, 2, 3, 3, 1.7, 5, 3, 5, 3, 5});
end

function a = apply_all(x, spec, base)
a = base;
v = containers.Map({spec.name}, num2cell(x));
get = @(name, default) iff(isKey(v, name), @() v(name), default);
a.mechanical.J_rotor_kg_m2 = base.mechanical.J_rotor_kg_m2 * get('J scale', 1);
a.mechanical.T_coulomb_Nm = base.mechanical.T_coulomb_Nm * get('Coulomb scale', 1);
a.mechanical.T_static_Nm = a.mechanical.T_coulomb_Nm * get('static / Coulomb', base.mechanical.T_static_Nm / base.mechanical.T_coulomb_Nm);
a.mechanical.B_viscous_Nm_per_radps = base.mechanical.B_viscous_Nm_per_radps * get('viscous scale', 1);
a.mechanical.cogging_torque_Nm = base.mechanical.cogging_torque_Nm * get('cogging scale', 1);
a.mechanical.cogging_phase_deg = get('cogging phase [deg]', 0);
a.driver.speed_kp_Nm_per_radps = base.driver.speed_kp_Nm_per_radps * get('speed kp scale', 1);
a.driver.speed_ki_Nm_per_rad = base.driver.speed_ki_Nm_per_rad * get('speed ki scale', 1);
a.driver.position_kp_radps_per_rad = base.driver.position_kp_radps_per_rad * get('position kp scale', 1);
a.driver.position_ki_radps_per_rad_s = base.driver.position_ki_radps_per_rad_s * get('position ki scale', 1);
end

function out = iff(condition, f, default)
if condition
    out = f();
else
    out = default;
end
end

function data = load_all(modes, folder, base)
data = struct('mode', {}, 'd', {});
for mode = modes
    data(end+1) = struct('mode', mode, 'd', load_step(mode, folder, base.driver.can_latency_s, base)); %#ok<AGROW>
end
end

function [iq, speed, angle] = simulate(a, d)
a.mechanical.theta0_rad = d.theta0_rad + deg2rad(getfield_default(a.mechanical, 'cogging_phase_deg', 0));
[iq, speed, angle] = rt_simulate(a, d, 20.4, d.reply.t_s, d.angle.t_s);
end

function v = getfield_default(s, name, default)
if isfield(s, name)
    v = s.(name);
else
    v = default;
end
end

function r = residuals(x, spec, base, data)
a = apply_all(x, spec, base);
r = [];
weights = struct('iq', 0.5, 'speed', 1, 'angle', 1);
for k = 1:numel(data)
    d = data(k).d;
    [iq, speed, angle] = simulate(a, d);
    pairs = {'iq', d.reply.iq_a, iq; 'speed', d.reply.speed_dps, speed; 'angle', d.angle.angle_deg, angle};
    for p = 1:3
        hw = pairs{p, 2};
        sm = pairs{p, 3};
        span = max(hw) - min(hw);
        e = (hw - sm) / max(span, eps);
        e(isnan(e)) = 0;
        r = [r; weights.(pairs{p, 1}) * e / sqrt(numel(e))]; %#ok<AGROW>
    end
end
end

function t = error_table(base, data, spec, x)
a = apply_all(x, spec, base);
rows = {};
for k = 1:numel(data)
    d = data(k).d;
    [iq, speed, angle] = simulate(a, d);
    pairs = {'iq', d.reply.iq_a, iq; 'speed', d.reply.speed_dps, speed; 'angle', d.angle.angle_deg, angle};
    for p = 1:3
        hw = pairs{p, 2};
        sm = pairs{p, 3};
        rows(end+1, :) = {data(k).mode, string(pairs{p, 1}), rms(hw - sm, 'omitnan') / max(max(hw) - min(hw), eps)}; %#ok<AGROW>
    end
end
t = cell2table(rows, 'VariableNames', {'mode', 'signal', 'rms_over_range'});
end
