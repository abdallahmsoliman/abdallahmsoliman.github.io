# Machines

The code and the 3D designs of the eight machines on my website.

**Run them in your browser: [abdallahmsoliman.github.io](https://abdallahmsoliman.github.io/#machines)**

![A robot on two wheels, made from the 3D design](pictures/robot.jpg)

*This is a realistic picture of the 3D design, not a photo.*

**Status:** the code, the 3D designs and the calculations are complete. **Nothing is built yet.** Every number comes from tests on a computer, an emulator or a simulation. Each folder says what is still missing.

| Project | What it does | Where the code is |
|---|---|---|
| **Balancing Robot** | Stands on two wheels and does not fall | [Robot](12-balancing-robot/), [motors](04-stm32-freertos-motor/), [motion sensor](03-stm32-mpu6050-driver/), [motor model](07-matlab-dc-motor/) |
| **Robot Arm** | Goes to a point and holds an object | [Arm](13-robot-arm-4dof/), [gripper](10-cad-parallel-gripper/) |
| **Path Planner** | Finds the way through a room | [Planner](02-cpp-path-planner/) |
| **Ball on Plate** | Tilts a plate so the ball stays on it | [Plate](11-ball-on-plate/), [PID library](01-cpp-pid-library/) |
| **Heat Chamber** | Keeps a box at one temperature | [Chamber](06-arduino-thermal-chamber/) |
| **Vibration Monitor** | Warns before a motor breaks | [Monitor](05-arduino-vibration-monitor/) |
| **Planetary Gearbox** | Makes a small motor five times stronger | [Gearbox](09-cad-planetary-gearbox/) |
| **Active Suspension** | Keeps a car calm on a bad road | [Suspension](08-matlab-quarter-car/) |

## Start it

- `./run_tests.sh` builds all firmware and runs all tests on Linux. It needs gcc, cmake, arm-none-eabi-gcc, avr-gcc, qemu-system-arm and simavr
- The MATLAB files need the Control System Toolbox, or GNU Octave with the `control` package
- The 3D designs are Python programs (CadQuery). The STEP files open in SolidWorks, and the STL files are for a 3D printer
- The strength calculations use gmsh and CalculiX
- Boards: Nucleo-F446RE for STM32, Uno for Arduino

<div dir="rtl">

الكود والتصاميم ثلاثية الأبعاد للآلات الثماني على موقعي. يمكنك [تشغيلها في المتصفح](https://abdallahmsoliman.github.io/ar/#machines). لم يُبنَ أي منها بعد، وكل الأرقام من اختبارات على الحاسوب.

</div>
