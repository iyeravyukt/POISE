function r = poise_efficiency(tau_in, w_in, tau_out, w_out)
%POISE_EFFICIENCY Gearbox efficiency from measured input and output power.
%   r = POISE_EFFICIENCY(tau_in, w_in, tau_out, w_out) with torques in N*m
%   and speeds in rad/s, one row per steady-state operating point.
%
%     r.efficiency      P_out / P_in per point (NaN where P_in <= 0)
%     r.ratio           measured speed ratio w_in / w_out per point
%     r.mean_efficiency mean over valid points
%
%   Only use steady-state points (constant speed); averaging over a
%   transient mixes in inertia.

tau_in = tau_in(:); w_in = w_in(:); tau_out = tau_out(:); w_out = w_out(:);
p_in = tau_in .* w_in;
p_out = tau_out .* w_out;
eff = p_out ./ p_in;
eff(p_in <= 0) = NaN;

r.p_in_w = p_in;
r.p_out_w = p_out;
r.efficiency = eff;
r.ratio = w_in ./ w_out;
valid = ~isnan(eff);
r.mean_efficiency = mean(eff(valid));
r.n_valid = nnz(valid);
end
