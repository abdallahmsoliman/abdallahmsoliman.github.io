# Balancing Robot

A robot on two wheels that must not fall. **Status:** simulated, not built yet.

| Part | What it is |
|---|---|
| [Robot](robot/) | The 3D design, the balance control and the simulator |
| [Motor control](motor-control/) | Keeps the motor at its speed, with FreeRTOS on an STM32 |
| [Motion sensor](motion-sensor/) | Reads the MPU-6050, written from its data sheet |
| [Motor model](motor-model/) | Finds the hidden numbers of the motor, in MATLAB |

[Play with it on my website](https://abdallahmsoliman.github.io/projects/balancing-robot.html)
