function r = poise_torque_constant(current, torque)
%POISE_TORQUE_CONSTANT Fit joint output torque against motor current.
%   r = POISE_TORQUE_CONSTANT(current, torque) fits torque = k*current + b
%   (current in A, torque in N*m measured at the joint output).
%
%     r.k_nm_per_a  effective torque constant at the output (includes gear
%                   ratio and gearbox losses)
%     r.offset_nm   intercept (friction/cogging shows up here)
%     r.r_squared   goodness of fit
%     r.residual    torque - fit, per point
%
%   Compare r.k_nm_per_a against motor Kt * gear ratio * efficiency to see
%   how well current predicts torque (the backup force estimate).

current = current(:);
torque = torque(:);
p = polyfit(current, torque, 1);
fit = polyval(p, current);
res = torque - fit;
ss_res = sum(res .^ 2);
ss_tot = sum((torque - mean(torque)) .^ 2);

r.k_nm_per_a = p(1);
r.offset_nm = p(2);
r.r_squared = 1 - ss_res / ss_tot;
r.residual = res;
end
