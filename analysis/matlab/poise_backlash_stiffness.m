function r = poise_backlash_stiffness(torque, angle, load_fraction)
%POISE_BACKLASH_STIFFNESS Lost motion and torsional stiffness from a hysteresis test.
%   r = POISE_BACKLASH_STIFFNESS(torque, angle) takes a torque sweep applied
%   to the joint output (input side locked), with torque in N*m and output
%   angle in rad, cycling through positive and negative loads.
%
%   Points with |torque| >= load_fraction * max|torque| (default 0.5) are fit
%   with a straight line separately on the positive and negative sides:
%       torque = k * angle + b
%   Results:
%     r.stiffness_nm_per_rad   mean of the two slopes
%     r.stiffness_pos / _neg   individual slopes
%     r.lost_motion_rad        gap between the zero-torque intercepts of the
%                              two fits (backlash plus low-load compliance)
%     r.lost_motion_arcmin     same in arcminutes
%     r.fit_pos / r.fit_neg    [k b] polynomial coefficients
%
%   This follows the usual lost-motion definition for precision reducers:
%   extrapolate the stiff high-load regions back to zero torque.

if nargin < 3 || isempty(load_fraction)
    load_fraction = 0.5;
end
torque = torque(:);
angle = angle(:);
if numel(torque) ~= numel(angle)
    error('poise:size', 'torque and angle must be the same length');
end

tmax = max(abs(torque));
pos = torque >= load_fraction * tmax;
neg = torque <= -load_fraction * tmax;
if nnz(pos) < 2 || nnz(neg) < 2
    error('poise:data', 'need at least 2 points on each side above %.0f%% load', 100 * load_fraction);
end

fit_pos = polyfit(angle(pos), torque(pos), 1);
fit_neg = polyfit(angle(neg), torque(neg), 1);

x0_pos = -fit_pos(2) / fit_pos(1);   % angle where the positive fit hits zero torque
x0_neg = -fit_neg(2) / fit_neg(1);

r.stiffness_pos = fit_pos(1);
r.stiffness_neg = fit_neg(1);
r.stiffness_nm_per_rad = mean([fit_pos(1) fit_neg(1)]);
r.lost_motion_rad = abs(x0_pos - x0_neg);
r.lost_motion_arcmin = r.lost_motion_rad * 180 / pi * 60;
r.fit_pos = fit_pos;
r.fit_neg = fit_neg;
r.load_fraction = load_fraction;
end
