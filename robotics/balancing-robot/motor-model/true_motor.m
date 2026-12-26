function p = true_motor()
% Parameters of the VIRTUAL test bench. identify_motor.m never reads these except to report the error.
% Values are typical of a 12 V, 30:1 gearmotor, all seen at the output shaft.
p.R  = 2.9;      % ohm
p.L  = 2.3e-3;   % H
p.Ke = 0.33;     % V s/rad
p.Kt = 0.30;     % N m/A (lower than Ke because of gearbox losses)
p.J  = 1.8e-3;   % kg m^2
p.b  = 2.0e-3;   % N m s/rad
p.Tc = 0.030;    % N m, Coulomb friction
end
