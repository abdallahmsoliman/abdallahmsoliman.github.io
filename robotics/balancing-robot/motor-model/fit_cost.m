function c = fit_cost(q, p, t, v, cnt)
% Output error on the encoder angle for inertia q(1) and viscous friction q(2) (scaled by 1e-3).
if any(q <= 0), c = 1e6; return; end
p.J = q(1)*1e-3; p.b = q(2)*1e-3;
[~, ~, th] = sim_motor(p, t, v);
c = sqrt(mean((th - (cnt + 0.5)*2*pi/1320).^2));
end
