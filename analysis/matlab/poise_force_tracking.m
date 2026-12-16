function r = poise_force_tracking(t, f_cmd, f_meas, settle_s)
%POISE_FORCE_TRACKING Error statistics for commanded vs measured tip force.
%   r = POISE_FORCE_TRACKING(t, f_cmd, f_meas, settle_s) with time in s and
%   forces in N. Samples before t(1) + settle_s (default 0) are ignored so
%   the initial contact transient doesn't dominate.
%
%     r.rms_error_n, r.max_abs_error_n, r.mean_error_n (bias)
%     r.error_n   per-sample error (meas - cmd) over the analysed window
%     r.t         matching time vector

if nargin < 4 || isempty(settle_s)
    settle_s = 0;
end
t = t(:); f_cmd = f_cmd(:); f_meas = f_meas(:);
keep = t >= t(1) + settle_s;
e = f_meas(keep) - f_cmd(keep);

r.t = t(keep);
r.error_n = e;
r.rms_error_n = sqrt(mean(e .^ 2));
r.max_abs_error_n = max(abs(e));
r.mean_error_n = mean(e);
end
