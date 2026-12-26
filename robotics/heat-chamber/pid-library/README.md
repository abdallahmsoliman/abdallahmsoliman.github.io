# PID controller library (C / C++)

**Status:** finished, unit tested on a PC and used by the [heat chamber](../chamber/) and the [motor control](../../balancing-robot/motor-control/) of the robot.

A small fixed-rate PID in C99 with a C++ wrapper. The derivative acts on the measurement, it is low-pass filtered, and the integrator uses back-calculation anti-windup.

![](results/windup.png)

## Results

- Overshoot with a saturated actuator: 16.6 % without anti-windup, 0 % with it
- 7 unit tests, including derivative kick, saturation and reset

## Run

```
cmake -S . -B build && cmake --build build && ctest --test-dir build
```
