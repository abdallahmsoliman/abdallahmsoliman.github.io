% Creates the test data with a simulated bench: 1 kHz logging, 12-bit current sense with noise,
% 1320 count/rev encoder. Replace the two CSV files with real logs (same columns) to use hardware.
p = true_motor();
randn('seed', 4); rand('seed', 4);
t = (0:1e-3:9-1e-3)';
lev = [3 6 9 12 -3 -6 -9 -12 0];                       % 1 s per level
v1 = lev(floor(t) + 1)';
t2 = (0:1e-3:4-1e-3)';
v2 = 7*sin(2*pi*0.6*t2) + 3*sign(sin(2*pi*1.7*t2));    % different input for validation
runs = {t, v1, 'data/staircase.csv'; t2, v2, 'data/validation.csv'};
for k = 1:2
    [w, i, th] = sim_motor(p, runs{k,1}, runs{k,2});
    lsb = 10/4096;                                      % +-5 A over 12 bits
    im = round((i + 0.02*randn(size(i)))/lsb)*lsb;
    cnt = floor(th*1320/(2*pi));
    f = fopen(runs{k,3}, 'w');
    fprintf(f, 't_s,volt,current_A,count\n');
    fprintf(f, '%.3f,%.3f,%.4f,%d\n', [runs{k,1} runs{k,2} im cnt]');
    fclose(f);
end
% Load test at constant 6 V: free for 1 s, then 0.15 N m on the shaft
t = (0:1e-3:1-1e-3)'; q = p; q.Tc = q.Tc + 0.15;
[w0, i0, a0] = sim_motor(p, t, 6*ones(size(t)));
[~, i1] = sim_motor(q, t, 6*ones(size(t)), [i0(end); w0(end); a0(end)]);
im = round(([i0; i1] + 0.02*randn(2*numel(t), 1))/lsb)*lsb;
f = fopen('data/load_test.csv', 'w');
fprintf(f, 't_s,current_A,torque_Nm\n');
fprintf(f, '%.3f,%.4f,%.2f\n', [[t; t+1] im [0*t; 0*t+0.15]]');
fclose(f);
