% Position control of the identified motor: PID against state feedback with integral action.
% Both are designed on the identified model and tested on the bench model (friction, saturation,
% encoder quantisation) at 1 kHz.
clear; close all;
if exist('OCTAVE_VERSION', 'builtin'), pkg load control; end
load('results/motor_params.mat');
a = (p.b + p.Kt*p.Ke/p.R)/p.J; g = p.Kt/(p.R*p.J);      % w' = -a w + g v

% PID by pole placement: s^3 + (a+g Kd)s^2 + g Kp s + g Ki = (s+wn)(s^2+2 z wn s+wn^2)
wn = 25; z = 0.8;
Kd = ((1+2*z)*wn - a)/g; Kp = (1+2*z)*wn^2/g; Ki = wn^3/g;
% State feedback, states [angle; speed; integral of error]
A = [0 1 0; 0 -a 0; -1 0 0]; B = [0; g; 0];
K = lqr(A, B, diag([400 0.5 4e4]), 1);
fprintf('PID  Kp %.2f  Ki %.1f  Kd %.3f\n', Kp, Ki, Kd);
fprintf('LQI  K = [%.2f %.3f %.2f]\n', K);

q = true_motor(); dt = 1e-3; T = 1.6; N = round(T/dt); t = (0:N-1)*dt;
ref = pi/2; Y = zeros(2, N); U = Y;
for c = 1:2
    x = [0; 0; 0]; xi = 0; wf = 0; yold = 0;
    for k = 1:N
        y = floor(x(3)*1320/(2*pi) + 0.5)*2*pi/1320;
        wf = wf + dt/(4e-3 + dt)*((y - yold)/dt - wf); yold = y;
        e = ref - y;
        if c == 1, u = Kp*e + xi - Kd*wf; kaw = 15; ig = Ki*e;
        else,      u = K(1)*e - K(2)*wf + xi; kaw = 15; ig = -K(3)*e; end
        us = max(min(u, 12), -12);
        xi = xi + dt*(ig + kaw*(us - u));
        Y(c,k) = x(3); U(c,k) = us;
        load_t = 0.15*(t(k) > 0.9);
        for s = 1:10
            h = dt/10;
            x(1) = x(1) + h*(us - q.R*x(1) - q.Ke*x(2))/q.L;
            x(2) = x(2) + h*(q.Kt*x(1) - q.b*x(2) - q.Tc*tanh(x(2)/0.2) - load_t)/q.J;
            x(3) = x(3) + h*x(2);
        end
    end
end
nm = {'PID', 'LQI'};
for c = 1:2
    s = t < 0.9; ys = Y(c,s);
    last = find(abs(ys - ref) > 0.02*ref, 1, 'last');
    d = max(abs(Y(c, t > 0.9) - ref))*180/pi;
    fprintf('%s: overshoot %.1f %%, settling (2%%) %.0f ms, deflection under 0.15 N m load step %.2f deg\n', ...
        nm{c}, max(0, 100*(max(ys)/ref - 1)), 1e3*t(last+1), d);
end
figure('visible', 'off');
subplot(2,1,1); plot(t, Y(1,:)*180/pi, 'b', t, Y(2,:)*180/pi, 'r', t, 90*ones(size(t)), 'k--');
ylabel('angle [deg]'); legend('PID', 'state feedback + integral', 'Location', 'southeast'); grid on;
title('90 deg step, load torque applied at 0.9 s');
subplot(2,1,2); plot(t, U(1,:), 'b', t, U(2,:), 'r'); ylabel('voltage [V]'); xlabel('time [s]'); grid on;
print('-dpng', '-r130', 'results/position_control.png');
