function [w, i, th] = sim_motor(p, t, v, x0)
% Integrates the nonlinear motor model with 0.1 ms steps. v is held between samples.
if nargin < 4, x0 = [0; 0; 0]; end
dt = t(2) - t(1);
n = max(1, round(dt / 1e-4)); h = dt / n;
x = x0(:);                              % [current; speed; angle]
w = zeros(size(t)); i = w; th = w;
for k = 1:numel(t)
    i(k) = x(1); w(k) = x(2); th(k) = x(3);
    for s = 1:n
        di = (v(k) - p.R*x(1) - p.Ke*x(2)) / p.L;
        x(1) = x(1) + h*di;
        dw = (p.Kt*x(1) - p.b*x(2) - p.Tc*tanh(x(2)/0.2)) / p.J;
        x(2) = x(2) + h*dw;
        x(3) = x(3) + h*x(2);
    end
end
end
