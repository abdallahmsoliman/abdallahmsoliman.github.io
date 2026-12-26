# Ball-on-plate balancer (CAD + MATLAB + Arduino)

**Status:** design, firmware and simulation finished. Hardware not built yet, so every number below comes from simulation.

A resistive touch panel measures the ball, two servos tilt the plate. MATLAB designs an LQR with integral action and writes `gains.h` for the Arduino sketch. PID can be selected for comparison.

![](results/cad.png)
![](results/simavr_run.png)
![](results/matlab_step.png)

## Results

- Arduino firmware in simavr: ball within 3 mm of the centre after 2.8 s from (60, -40) mm, with the plate out of level
- Follows a 30 mm circle with 1.4 mm RMS error
- MATLAB comparison: LQI settles in 2.84 s, the hand-tuned PID in 4.62 s

## Run

```
matlab: cd matlab, design
python cad/plate.py
../tools/build_avr.sh ball_on_plate
```

## Next steps on hardware

- [ ] Calibrate the four panel corners in `readBall()`
- [ ] Level the plate with `TRIM_X` and `TRIM_Y`
- [ ] Film the ball recovering from a push
