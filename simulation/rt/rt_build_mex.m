function rt_build_mex()
%RT_BUILD_MEX Build rt_run_mex, the compiled loop of the reduced model (needs a C compiler, e.g. MinGW).

here = fileparts(mfilename('fullpath'));
addpath(here, fileparts(here));
actuator = actuator_params();
P = rt_params(actuator);
S = rt_state(0);
col = coder.typeof(0, [Inf 1]);
codegen('rt_run', '-args', {P, S, 0, col, col, col, col, 0}, '-config:mex', ...
    '-o', fullfile(here, 'rt_run_mex'), '-d', fullfile(here, 'build_mex'), '-silent');
fprintf('built %s\n', fullfile(here, 'rt_run_mex'));
end
