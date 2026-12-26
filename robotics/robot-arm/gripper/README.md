# Parallel gripper (CAD + FEA)

**Status:** CAD and analysis finished, not printed yet.

Two geared parallelogram linkages keep the jaws parallel, driven by one MG996R servo.

![](results/gripper_open.png)
![](results/exploded.png)
![](results/drive_link_fea.png)
![](results/grip_force.png)

## Results

- Opening 0 to 57 mm, 4.6 to 5.6 N per finger at half the servo stall torque
- Holds about 230 g (friction 0.5, safety factor 2)
- Drive link at servo stall: 9.6 MPa, safety factor 4.7. Mid-span stress is within 3 % of beam theory
- No collision between parts over the full stroke

## Run

```
python cad/gripper.py
```

## Next steps on hardware

- [ ] Measure grip force with a kitchen scale and compare with the curve
