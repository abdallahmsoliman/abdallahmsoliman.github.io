# MPU-6050 driver from the register map (STM32, C)

**Status:** the sensor logic is tested on a PC against a fake register file. The I2C/DMA layer compiles but **has not run on a board yet**.

No HAL and no sensor library. The data-ready pin starts an interrupt-driven I2C transfer and DMA moves the 14 data bytes. Configuration is read back and verified, and gyro calibration is rejected if the board moves.

## Results

- Tests cover scaling, temperature, bias removal, a register that does not accept writes, bus failure and movement during calibration
- I2C bus recovery at start-up when the sensor holds SDA low

## Run

```
../../shared/stm32/get_deps.sh
make test   # on the PC
make flash  # Nucleo-F446RE
```

## Next steps on hardware

- [ ] Check SCL and SDA with a logic analyser: 400 kHz, 14-byte burst, NACK on the last byte
- [ ] Log 60 s and confirm `dropped` and `errors` stay at 0
- [ ] Turn the board through 90 degrees and compare the integrated gyro angle
