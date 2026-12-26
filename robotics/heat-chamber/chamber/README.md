# Closed-loop temperature chamber (Arduino)

**Status:** design, firmware and simulation finished. Hardware not built yet, so every number below comes from simulation.

One PID output drives a heater and a fan (split range). Stops on sensor failure, over-temperature and thermal runaway. **Wire a 75 C thermal cutoff in series with the heater: software cannot protect against a shorted MOSFET.**

![](results/run.png)

## Results

- 22 to 40 C: 0.8 C overshoot, inside +-0.5 C after 356 s
- Steady state within about +-0.2 C
- Door open for 20 s at 50 C: back inside +-0.5 C 54 s after it was opened
- Weak point: cooling from 50 to 35 C undershoots by 1.8 C and needs 472 s, because the same gains serve heater and fan

## Run

```
Open thermal_chamber/ in the Arduino IDE. Send 45.5 over serial to change the temperature.
```

## Next steps on hardware

- [ ] Test the thermal cutoff first
- [ ] Compare the NTC with a reference thermometer
- [ ] Try separate gains for heating and cooling
