function rt_codegen(options)
%RT_CODEGEN Check the reduced model in single precision and generate C code for the STM32.
%
%   rt_codegen                   check single against double precision, generate C into simulation/rt/build
%
%   The Cortex-M4F of the STM32G4 and F4 families has a single-precision FPU only, so the model is
%   generated in single precision with the parameters (including the cogging table) as constants in
%   flash. Generates code only; it needs no C compiler. The build folder is not committed.

arguments
    options.generate (1,1) logical = true
end

here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(fileparts(here)));
actuator = actuator_params();
actuator.mechanical.theta0_rad = deg2rad(159.94);
P = rt_params(actuator);
S = rt_state(0);

Ps = to_single(P);
Ps.n_pos = P.n_pos;          % integers stay double: single data indexes and compares with them
Ps.cog_n = P.cog_n;
Ss = to_single(S);
Ss.cnt = int32(0);
u = struct('mode', single(1), 'pos_valid', single(1), 'theta_ref', single(0), 'omega_ref', single(0), ...
    'iq_cmd', single(0), 'vdc', single(20.4), 'load', single(0));

% single against double precision on a position step sequence
Pd = P;
Pd.n_pos = double(P.n_pos);
Sd = S;
n = round(5 / P.Ts);
err = zeros(1, 3);
for k = 1:n
    t = k * P.Ts;
    ref = (t > 0.5) * deg2rad(45) - (t > 2) * deg2rad(90) + (t > 3.5) * deg2rad(45);
    ud = u;
    ud.theta_ref = ref;
    us = u;
    us.theta_ref = single(ref);
    [Sd, yd] = actuator_rt_step(Sd, structfun(@double, ud, 'UniformOutput', false), Pd);
    [Ss, ys] = actuator_rt_step(Ss, us, Ps);
    err = max(err, abs([yd.theta - double(ys.theta), yd.omega - double(ys.omega), yd.iq - double(ys.iq)]));
end
fprintf('single vs double over a 5 s position test: max |theta| %.4f deg, |omega| %.2f deg/s, |iq| %.4f A\n', ...
    rad2deg(err(1)), rad2deg(err(2)), err(3));

if ~options.generate
    return
end
build = fullfile(here, 'build');
cfg = coder.config('lib');
cfg.TargetLang = 'C';
cfg.GenCodeOnly = true;
cfg.GenerateReport = false;
cfg.SupportNonFinite = false;
cfg.EnableOpenMP = false;
cfg.HardwareImplementation.ProdHWDeviceType = 'ARM Compatible->ARM Cortex';
Ss0 = rt_state(0);
Ss0 = to_single(Ss0);
Ss0.cnt = int32(0);
codegen('actuator_rt_step', '-args', {Ss0, u, coder.Constant(Ps)}, '-config', cfg, '-d', build, '-silent');
files = dir(fullfile(build, 'actuator_rt_step*.c'));
fprintf('generated %s in %s\n', strjoin(string({files.name}), ', '), build);
end

function t = to_single(s)
% Convert all numeric fields to single; logical stays logical.
t = s;
for name = string(fieldnames(s))'
    if isnumeric(s.(name))
        t.(name) = single(s.(name));
    end
end
end
