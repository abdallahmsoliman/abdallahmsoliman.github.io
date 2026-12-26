# FreeRTOS motor speed controller (STM32, C)

**Status:** the real ARM firmware runs in QEMU with a simulated motor. PWM and encoder code compiles but **has not run on a board yet**.

Encoder task at 1 kHz, PI control at 200 Hz, UART commands and telemetry at lower priority. Tasks share data through queues. The PI gains come from the [motor model](../motor-model/).

![](results/qemu_run.png)

## Results

- Step to 150 rpm: 0.1 % overshoot, settles (5 %) in 160 ms
- 0.25 N m load step: speed drops by 30 rpm and recovers
- No missed control period in the run
- QEMU does not count CPU cycles, so the `worst_us` column is only valid on real hardware

## Run

```
../../shared/stm32/get_deps.sh
make sim    # QEMU
make flash  # Nucleo-F446RE
```

## Next steps on hardware

- [ ] Measure control-task jitter with a GPIO toggle and an oscilloscope
- [ ] Record the same step on the motor and plot it over the QEMU result
