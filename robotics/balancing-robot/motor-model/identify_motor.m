% DC motor identification from voltage, current and encoder logs.
%  1) steady state of each voltage level  -> R, Ke (electrical) and Kt/b/Tc (mechanical)
%  2) output-error fit on the transients  -> J, b
%  3) validation on data the fit has not seen
clear; close all;
if ~exist('data/staircase.csv', 'file'), make_bench_data; end
D = csvread('data/staircase.csv', 1, 0);
t = D(:,1); v = D(:,2); i = D(:,3); cnt = D(:,4);
rad = 2*pi/1320;

nl = 8; W = zeros(nl,1); I = W; V = W;
for k = 1:nl                                            % last 0.5 s of each level
    s = find(t >= k-0.5 & t < k-0.001);
    c = polyfit(t(s), cnt(s)*rad, 1);
    W(k) = c(1); I(k) = mean(i(s)); V(k) = mean(v(s));
end
x = [I W] \ V;                                          % V = R I + Ke w
p.R = x(1); p.Ke = x(2);
p.L = 2.3e-3;                                           % from an LCR meter / datasheet, not identifiable here
% Kt cannot be separated from friction by steady state alone, so it needs a test with a known torque:
% constant 6 V, then 0.15 N m applied with a pulley and weight.
LT = csvread('data/load_test.csv', 1, 0);
free = LT(:,3) == 0 & LT(:,1) > 0.6; loaded = LT(:,3) > 0 & LT(:,1) > 1.6;
dI = mean(LT(loaded,2)) - mean(LT(free,2)); Tl = 0.15;
w_drop = dI*p.R/p.Ke;                                   % speed lost under load
y = [abs(W) ones(nl,1)] \ abs(I);                       % I = (b/Kt) w + Tc/Kt
p.Kt = Tl / (dI + y(1)*w_drop);
p.b = y(1)*p.Kt; p.Tc = y(2)*p.Kt;

sub = t < 5; z = fminsearch(@(z) fit_cost(z, p, t(sub), v(sub), cnt(sub)), [1 max(p.b*1e3, 0.5)], ...
    optimset('TolX', 1e-2, 'TolFun', 1e-5, 'MaxFunEvals', 60));
p.J = z(1)*1e-3; p.b = z(2)*1e-3;

r = true_motor(); f = {'R','Ke','Kt','J','b','Tc'};
fprintf('%-4s %12s %12s %8s\n', '', 'identified', 'bench', 'error');
for k = 1:numel(f)
    fprintf('%-4s %12.5g %12.5g %7.1f%%\n', f{k}, p.(f{k}), r.(f{k}), 100*(p.(f{k})/r.(f{k}) - 1));
end
save('-v7', 'results/motor_params.mat', 'p');

E = csvread('data/validation.csv', 1, 0);
tv = E(:,1); wm = [0; diff(E(:,4))]*rad/1e-3;
wm = filter(ones(20,1)/20, 1, wm);
[w, ~, th] = sim_motor(p, tv, E(:,2));
wf = filter(ones(20,1)/20, 1, w);
fit = 100*(1 - norm(wm - wf)/norm(wm - mean(wm)));
fprintf('validation fit on speed: %.1f %%\n', fit);

figure('visible', 'off');
subplot(2,1,1); plot(tv, E(:,2)); ylabel('voltage [V]'); grid on; title('Validation run (data not used in the fit)');
subplot(2,1,2); plot(tv, wm, 'Color', [.6 .6 .6]); hold on; plot(tv, wf, 'r', 'LineWidth', 1);
ylabel('speed [rad/s]'); xlabel('time [s]'); legend('bench data', 'identified model'); grid on;
print('-dpng', '-r130', 'results/validation.png');
