# Motor vibration monitor (Arduino)

**Status:** design, firmware and simulation finished. Hardware not built yet, so every number below comes from simulation.

Learns the healthy vibration level at the rotation frequency, then warns when rotor unbalance makes it grow. Uses a fixed-point 128-point FFT written for the ATmega328P.

![](results/alarm.png)

## Results

- Test signal in simavr: unbalance raised from 40 to 190 mg, alarm on the third frame (0.75 s)
- Frequency 48.99 Hz (true 49), amplitude 39.7 and 190.2 mg (true 40 and 190)
- FFT error at most 5.4 LSB against a double-precision DFT
- 29 % of flash, 47 % of RAM on an Uno

## Run

```
Open vibration_monitor/ in the Arduino IDE, or:
../shared/tools/build_avr.sh vibration_monitor
```

## Next steps on hardware

- [ ] Tape a small mass to a fan or motor disc and record healthy and unbalanced runs
- [ ] Tune `ALARM_RATIO` on that data
