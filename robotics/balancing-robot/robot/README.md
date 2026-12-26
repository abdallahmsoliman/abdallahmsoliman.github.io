# Self-balancing robot (CAD + MATLAB + STM32)

**Status:** design, firmware and simulation finished. Hardware not built yet, so every number below comes from simulation.

CAD gives mass, centre of mass and inertia. MATLAB combines them with the [motor model](../motor-model/), designs a discrete LQR and writes `gains.h`. The firmware runs a Kalman filter and the LQR at 200 Hz.

`sim/` compiles the **same `balance.c` as the firmware** against a nonlinear robot with sensor noise, gyro bias, encoder steps, friction and voltage limits.

![](results/cad.png)
![](results/sil_run.png)

## Results

- Recovers from pushes up to 0.70 N s. A 0.4 N s push gives 12.5 degrees and 145 mm of travel
- Standing: 0.07 degrees RMS
- Arms only when upright, cuts the motors beyond 40 degrees, stops if the IMU goes silent or the battery is low

## Run

```
python cad/robot.py
matlab: cd matlab, design
make -C firmware flash
```

## Next steps on hardware

- [ ] Wheels off the ground: check the sign of each motor, encoder and the gyro
- [ ] Hold the robot by hand for the first tests
- [ ] Repeat the push test and plot it over `sil_run.csv`
