# 4-DOF robot arm (CAD + MATLAB + STM32 + Arduino)

**Status:** design, firmware and simulation finished. Hardware not built yet, so every number below comes from simulation.

The STM32 solves the inverse kinematics and runs smooth quintic joint moves. An Arduino runs the gripper from project 10 and detects contact from the servo current.

![](results/cad.png)
![](results/workspace_trajectory.png)
![](results/upper_arm_fea.png)

## Results

- C kinematics match an independent MATLAB DH model within 0.0003 mm on 200 poses
- About 16,000 inverse kinematics round trips, error below 0.001 mm (calculation only, not robot accuracy)
- Reach with the tool down: 232 mm
- Stretched with 100 g: 1.01 N m at the shoulder, 1.9 times below the DS3218 stall torque
- Upper arm: 2.8 MPa, 0.29 mm deflection

## Run

```
python cad/arm.py
matlab: cd matlab, arm_study
make -C firmware flash
serial: g 170 -70 60 -90   or   d for the demo
```

## Next steps on hardware

- [ ] Calibrate `us_zero` and `us_per_rad` for every servo
- [ ] Set `CONTACT_A` from the measured servo current
- [ ] Measure repeatability: 20 returns to one point with a dial gauge
