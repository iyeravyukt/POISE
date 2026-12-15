function run_tests()
%RUN_TESTS Self-checks for the POISE analysis functions.
%   Uses synthetic signals generated here with known parameters, only to
%   check that each function recovers them. These are NOT test results.
%   From analysis/matlab/:  octave --no-gui --eval "addpath('tests'); run_tests"
%   or in MATLAB:           addpath('tests'); run_tests

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
failures = 0;

fprintf('poise analysis self-checks\n');

% --- backlash / stiffness: ideal dead-band spring, known k and gap -------
k = 800; gap = 0.002;  % synthetic: N*m/rad, rad
tq = [linspace(0, 20, 40) linspace(20, -20, 80) linspace(-20, 0, 40)]';
ang = tq / k + sign(tq) * gap / 2;
r = poise_backlash_stiffness(tq, ang);
failures = failures + check(abs(r.stiffness_nm_per_rad - k) < 1e-6 * k, 'stiffness recovered');
failures = failures + check(abs(r.lost_motion_rad - gap) < 1e-9, 'lost motion recovered');
failures = failures + check(abs(r.lost_motion_arcmin - gap * 180 / pi * 60) < 1e-6, 'arcmin conversion');

% --- efficiency ----------------------------------------------------------
N = 20; eta = 0.8;
w_in = [50 100 150]'; tau_in = [0.1 0.2 0.3]';
w_out = w_in / N; tau_out = tau_in * N * eta;
r = poise_efficiency(tau_in, w_in, tau_out, w_out);
failures = failures + check(all(abs(r.efficiency - eta) < 1e-12), 'efficiency per point');
failures = failures + check(all(abs(r.ratio - N) < 1e-12), 'speed ratio');
r = poise_efficiency([0.1; -0.1], [10; 10], [1; 1], [0.5; 0.5]);
failures = failures + check(isnan(r.efficiency(2)) && r.n_valid == 1, 'non-positive input power skipped');

% --- torque constant -----------------------------------------------------
I = linspace(0, 5, 20)'; tq = 1.7 * I + 0.05;
r = poise_torque_constant(I, tq);
failures = failures + check(abs(r.k_nm_per_a - 1.7) < 1e-9 && abs(r.offset_nm - 0.05) < 1e-9, 'k and offset');
failures = failures + check(abs(r.r_squared - 1) < 1e-12, 'r squared of exact line');

% --- force tracking ------------------------------------------------------
t = (0:0.01:2)'; cmd = 5 * ones(size(t)); meas = cmd + 0.1;
meas(t < 0.5) = 0;  % transient before contact
r = poise_force_tracking(t, cmd, meas, 0.5);
failures = failures + check(abs(r.rms_error_n - 0.1) < 1e-12 && abs(r.mean_error_n - 0.1) < 1e-12, 'rms/bias after settle');

% --- CSV reader ----------------------------------------------------------
tmp = [tempname() '.csv'];
fid = fopen(tmp, 'w');
fprintf(fid, '# joint: j1\n# rig: test\ntorque_nm,angle_rad\n1.5,0.01\n-2,-0.02\n');
fclose(fid);
d = poise_read_csv(tmp);
delete(tmp);
failures = failures + check(max(abs(d.torque_nm - [1.5; -2])) < 1e-12 && max(abs(d.angle_rad - [0.01; -0.02])) < 1e-12, 'csv columns');
failures = failures + check(numel(d.meta_) == 2 && strcmp(d.meta_{1}, 'joint: j1'), 'csv metadata');

if failures > 0
    error('poise:tests', '%d check(s) failed', failures);
end
fprintf('all checks passed\n');
end

function failed = check(cond, msg)
if cond
    fprintf('  ok   %s\n', msg);
    failed = 0;
else
    fprintf('  FAIL %s\n', msg);
    failed = 1;
end
end
