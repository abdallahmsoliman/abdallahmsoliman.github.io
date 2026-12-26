# Quarter-car active suspension (MATLAB)

**Status:** simulation study, finished.

Passive, PID and LQR suspension on a 5 cm bump and on an ISO 8608 class C road, with a 1500 N actuator limit.

![](results/bump.png)
![](results/frequency_response.png)

## Results

- Class C road at 72 km/h, RMS body acceleration: passive 1.30, PID 0.99, LQR 0.94 m/s2 (LQR 28 % lower)
- The cost: RMS tyre deflection rises from 5.26 to 5.78 mm, so there is slightly less grip
- No gain near 10 Hz, the wheel-hop frequency. This is a known limit of a force between body and wheel

## Run

```
quarter_car
```
