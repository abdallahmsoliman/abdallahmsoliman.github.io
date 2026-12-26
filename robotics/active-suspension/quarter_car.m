% Quarter-car active suspension: passive, PID and LQR on the same roads.
% States: x = [zs-zu; zs'; zu-zr; zu'], inputs: actuator force F, road velocity zr'
clear; close all;
if exist('OCTAVE_VERSION', 'builtin'), pkg load control; end
ms = 290; mu = 59; ks = 16812; cs = 1000; kt = 190000;   % widely used textbook quarter-car values
Fmax = 1500;                                             % N, actuator limit
A = [0 1 0 -1; -ks/ms -cs/ms 0 cs/ms; 0 0 0 1; ks/mu cs/mu -kt/mu -cs/mu];
B = [0; 1/ms; 0; -1/mu]; G = [0; 0; -1; 0];
Ca = A(2,:); Da = B(2);                                  % body acceleration

% LQR on: acceleration^2 + r1 travel^2 + r2 body speed^2 + r3 tyre deflection^2 + r4 F^2
r = [800 50 3e4 1e-7];
Q = Ca'*Ca + diag([r(1) r(2) r(3) 0]); R = Da^2 + r(4); N = Ca'*Da;
K = lqr(A, B, Q, R, N);
% PID on body velocity (reference 0), i.e. PI-D skyhook tuned by hand
pidg = struct('kp', 1800, 'ki', 2500, 'kd', 60);
fprintf('LQR K = [%.0f %.0f %.0f %.0f]\n', K);
fprintf('closed-loop poles:'); fprintf(' %s', num2str(eig(A - B*K).', '%.1f ')); fprintf('\n');

dt = 1e-3;
t1 = 0:dt:3; v = 20/3.6; Lb = 1.0; h = 0.05;             % 5 cm x 1 m bump at 20 km/h
in = t1 >= 0.5 & t1 <= 0.5 + Lb/v;
zd1 = zeros(size(t1)); zd1(in) = h/2*(2*pi*v/Lb)*sin(2*pi*v/Lb*(t1(in) - 0.5));
randn('seed', 3); t2 = 0:dt:20; v2 = 72/3.6;             % ISO 8608 class C at 72 km/h
Gq = 256e-6; n0 = 0.1;                                   % m^3, 1/m
zr = zeros(size(t2)); wn = randn(size(t2))/sqrt(dt); f0 = 0.011*v2;
for k = 1:numel(t2)-1, zr(k+1) = zr(k) + dt*(-2*pi*f0*zr(k) + 2*pi*n0*sqrt(Gq*v2)*wn(k)/sqrt(2)); end
zd2 = [diff(zr)/dt 0];

names = {'passive', 'PID', 'LQR'}; roads = {t1, zd1, 'bump'; t2, zd2, 'class C road'};
sys = c2d(ss(A, [B G], eye(4), zeros(4,2)), dt); Ad = sys.a; Bd = sys.b;
for rd = 1:2
    t = roads{rd,1}; zd = roads{rd,2}; acc = zeros(3, numel(t)); trav = acc; tyre = acc; Fo = acc;
    for c = 1:3
        x = zeros(4,1); I = 0;
        for k = 1:numel(t)
            switch c
                case 1, F = 0;
                case 2
                    a0 = Ca*x + Da*Fo(c, max(k-1,1));    % accelerometer, one sample old
                    I = max(min(I + dt*x(2), 0.1), -0.1);
                    F = -(pidg.kp*x(2) + pidg.ki*I + pidg.kd*a0);
                case 3, F = -K*x;
            end
            F = max(min(F, Fmax), -Fmax);
            acc(c,k) = Ca*x + Da*F; trav(c,k) = x(1); tyre(c,k) = x(3); Fo(c,k) = F;
            x = Ad*x + Bd*[F; zd(k)];
        end
    end
    fprintf('\n%s\n%-8s %14s %14s %16s %12s\n', roads{rd,3}, '', 'RMS acc m/s2', 'peak acc', 'peak travel mm', 'RMS tyre mm');
    for c = 1:3
        fprintf('%-8s %14.2f %14.2f %16.1f %12.2f\n', names{c}, sqrt(mean(acc(c,:).^2)), max(abs(acc(c,:))), ...
            1e3*max(abs(trav(c,:))), 1e3*sqrt(mean(tyre(c,:).^2)));
    end
    if rd == 1
        figure('visible', 'off');
        subplot(3,1,1); plot(t, acc); ylabel('body acc [m/s^2]'); legend(names); grid on; title('5 cm bump at 20 km/h');
        subplot(3,1,2); plot(t, trav*1e3); ylabel('travel [mm]'); grid on;
        subplot(3,1,3); plot(t, Fo); ylabel('force [N]'); xlabel('time [s]'); grid on;
        print('-dpng', '-r130', 'results/bump.png');
    end
end

f = logspace(-1, 1.5, 400); H = zeros(2, numel(f)); Ac = A - B*K; Cc = Ca - Da*K;
for k = 1:numel(f)
    s = 2i*pi*f(k);
    H(1,k) = abs(Ca*((s*eye(4) - A)\G)); H(2,k) = abs(Cc*((s*eye(4) - Ac)\G));
end
figure('visible', 'off'); loglog(f, H(1,:), 'b', f, H(2,:), 'r'); grid on; legend('passive', 'LQR');
xlabel('frequency [Hz]'); ylabel('body acc / road velocity [1/s]'); title('Ride comfort frequency response');
print('-dpng', '-r130', 'results/frequency_response.png');
