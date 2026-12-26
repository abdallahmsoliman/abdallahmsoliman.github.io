# Robotics projects

Seven projects in C, C++, MATLAB and CAD. Each one has its code, its results and a page that says what is still missing.

| Project | What it does | Made with |
|---|---|---|
| [**Balancing Robot**](balancing-robot/) | Stands on two wheels and recovers from a push | STM32, C, MATLAB, CAD |
| [**Robot Arm**](robot-arm/) | Goes to a point and holds an object | STM32, Arduino, MATLAB, CAD |
| [**Path Planner**](path-planner/) | Finds the shortest way through a room | C++ |
| [**Heat Chamber**](heat-chamber/) | Keeps a box at one temperature | Arduino, C |
| [**Vibration Monitor**](vibration-monitor/) | Warns before a motor breaks | Arduino, C++ |
| [**Planetary Gearbox**](planetary-gearbox/) | Makes a small motor five times stronger | CAD, finite elements |
| [**Active Suspension**](active-suspension/) | Keeps a car calm on a bad road | MATLAB |

**Nothing is built yet.** Every number comes from tests on a computer, an emulator or a simulation.

## Start it

- `./run_tests.sh` builds the firmware and runs the tests on Linux. It needs gcc, cmake, arm-none-eabi-gcc, avr-gcc, qemu-system-arm and simavr
- The MATLAB files need the Control System Toolbox, or GNU Octave with the `control` package
- The 3D designs are Python programs (CadQuery). The STEP files open in SolidWorks
- `shared` holds the start-up code for the STM32 boards and the tools for CAD, strength and plots
