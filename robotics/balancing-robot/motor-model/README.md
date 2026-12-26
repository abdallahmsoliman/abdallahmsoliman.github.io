# DC motor identification and control (MATLAB)

**Status:** finished on **synthetic data** from `make_bench_data.m` (sensor noise, 12-bit current, encoder steps). To use a real motor, replace the CSV files with your logs.

Finds R, Ke, Kt, J, viscous and Coulomb friction from voltage, current and encoder data. Then compares PID with state feedback plus integral action for position control.

![](results/validation.png)
![](results/position_control.png)

## Results

- All six parameters within 0.5 % of the synthetic bench, 99.3 % fit on a separate validation run
- Real motors will fit worse: the bench uses the same model structure as the identification
- 90 degree step: PID 17.9 % overshoot, 317 ms; state feedback 8.8 %, 402 ms (2 % band)

## Run

```
identify_motor
control_compare
```

## Next steps on hardware

- [ ] Log a real gearmotor with the [motor control](../motor-control/) and repeat the identification
- [ ] Measure L with an LCR meter
