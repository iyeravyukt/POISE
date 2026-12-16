%ANALYZE_BACKLASH Process one backlash/stiffness test file and save results.
%   Edit RAW_FILE below, then run this script from analysis/matlab/.
%   Reads test-data/raw/<file>.csv (columns: torque_nm, angle_rad), prints
%   lost motion and stiffness, and saves a plot and a results .txt to
%   test-data/processed/ under the same base name.

RAW_FILE = '';   % e.g. '2027-02-14_j1_backlash_gearbox-v1_run01.csv'

if isempty(RAW_FILE)
    error('Set RAW_FILE at the top of analyze_backlash.m');
end

root = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'test-data');
d = poise_read_csv(fullfile(root, 'raw', RAW_FILE));
r = poise_backlash_stiffness(d.torque_nm, d.angle_rad);

fprintf('Lost motion: %.2f arcmin\n', r.lost_motion_arcmin);
fprintf('Stiffness:   %.1f N*m/rad (pos %.1f, neg %.1f)\n', ...
    r.stiffness_nm_per_rad, r.stiffness_pos, r.stiffness_neg);

[~, base] = fileparts(RAW_FILE);
out = fullfile(root, 'processed', base);

fig = figure('Visible', 'off');
plot(d.angle_rad * 180 / pi * 60, d.torque_nm, '.'); hold on;
xs = linspace(min(d.angle_rad), max(d.angle_rad), 50);
plot(xs * 180 / pi * 60, polyval(r.fit_pos, xs), '-');
plot(xs * 180 / pi * 60, polyval(r.fit_neg, xs), '-');
xlabel('Output angle [arcmin]'); ylabel('Torque [N\cdotm]');
title(sprintf('%s: lost motion %.2f arcmin, k = %.0f N\\cdotm/rad', base, ...
    r.lost_motion_arcmin, r.stiffness_nm_per_rad), 'Interpreter', 'none');
grid on;
print(fig, [out '_hysteresis.png'], '-dpng', '-r150');
close(fig);

fid = fopen([out '_results.txt'], 'w');
fprintf(fid, 'source: %s\nlost_motion_arcmin: %.4f\nstiffness_nm_per_rad: %.4f\n', ...
    RAW_FILE, r.lost_motion_arcmin, r.stiffness_nm_per_rad);
fprintf(fid, 'stiffness_pos: %.4f\nstiffness_neg: %.4f\nload_fraction: %.2f\n', ...
    r.stiffness_pos, r.stiffness_neg, r.load_fraction);
fclose(fid);
fprintf('Saved %s_hysteresis.png and %s_results.txt\n', out, out);
