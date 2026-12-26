% Robot arm: DH check table for the C code, workspace, Jacobian, pick and place trajectory, joint torques
clear; close all;
qmin = [-90 0 -150 -110]*pi/180; qmax = [90 160 0 80]*pi/180;
rand('seed', 1);

% 200 random poses: the C test reads this file and must reproduce the positions with its own formulas
f = fopen('../test/dh_reference.csv', 'w');
for n = 1:200
    q = qmin + rand(1,4).*(qmax - qmin); T = arm_fk(q);
    fprintf(f, '%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.6f\n', q, T(1:3,4), sum(q(2:4)));
end
fclose(f);

% torque at the joints, masses from cad/arm.py
arm_masses;                                            % m(k), r(k): mass and distance along the stretched arm [kg, m]
g = 9.81; Ts = g*sum(m.*r); past = r > 0.12; Te = g*sum(m(past).*(r(past) - 0.12));
fprintf('stretched arm with 100 g payload: shoulder %.2f N m, elbow %.2f N m\n', Ts, Te);
fprintf('DS3218 stall torque 1.96 N m -> margin %.1f and %.1f\n', 1.96/Ts, 1.96/Te);

% workspace with the tool pointing down
[X, Z] = meshgrid(0:4:380, -40:4:260); ok = false(size(X));
for n = 1:numel(X)
    wz = Z(n) - 95 + 130; c2 = (X(n)^2 + wz^2 - 2*120^2)/(2*120^2);
    if abs(c2) <= 1
        q3 = -acos(c2); q2 = atan2(wz, X(n)) - atan2(120*sin(q3), 120 + 120*cos(q3)); q4 = -pi/2 - q2 - q3;
        ok(n) = all([q2 q3 q4] >= qmin(2:4)) && all([q2 q3 q4] <= qmax(2:4));
    end
end
fprintf('tool down at table height (z = 20 mm): radius %.0f to %.0f mm\n', min(X(ok & Z == 20)), max(X(ok & Z == 20)));

% numeric Jacobian along a straight joint move, to see how far it is from a singularity
P = csvread('../results/trajectory.csv', 1, 0); t = P(:,1); Q = P(:,2:5);
mu = zeros(size(t));
for n = 1:numel(t)
    J = zeros(3,4); T0 = arm_fk(Q(n,:));
    for k = 1:4, dq = Q(n,:); dq(k) = dq(k) + 1e-6; T1 = arm_fk(dq); J(:,k) = (T1(1:3,4) - T0(1:3,4))/1e-6; end
    mu(n) = min(svd(J(:,1:3)/1000));
end
V = diff(Q)./diff(t);
fprintf('pick and place: %.1f s, peak joint speed %.2f rad/s, smallest singular value %.3f m\n', t(end), max(abs(V(:))), min(mu));

figure('visible', 'off');
subplot(1,2,1); plot(X(ok), Z(ok), '.', 'Color', [.6 .75 .9]); hold on;
xyz = zeros(numel(t), 3); for n = 1:numel(t), T = arm_fk(Q(n,:)); xyz(n,:) = T(1:3,4)'; end
plot(hypot(xyz(:,1), xyz(:,2)), xyz(:,3), 'r', 'LineWidth', 1.5); axis equal; grid on;
xlabel('radius [mm]'); ylabel('height [mm]'); title('Workspace, tool down'); legend('reachable', 'pick and place path', 'Location', 'southoutside');
subplot(1,2,2); plot(t, Q*180/pi); grid on; xlabel('time [s]'); ylabel('joint angle [deg]');
legend('yaw', 'shoulder', 'elbow', 'wrist', 'Location', 'southoutside'); title('Joint trajectories');
print('-dpng', '-r130', '../results/workspace_trajectory.png');
