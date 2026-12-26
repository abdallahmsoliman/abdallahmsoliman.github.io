#!/bin/bash
# Builds every firmware and runs every test that does not need hardware. About one minute.
# Needs: gcc, cmake, arm-none-eabi-gcc, avr-gcc + Arduino AVR core, qemu-system-arm, simavr
cd "$(dirname "$0")"; ROOT=$PWD; L=$(mktemp -d)
common-stm32/get_deps.sh
export SERVO_LIB=${SERVO_LIB:-$ROOT/common-stm32/deps/Servo/src}
[ -d "$SERVO_LIB" ] || git clone -q --depth 1 https://github.com/arduino-libraries/Servo common-stm32/deps/Servo
job() { local n=$1; shift; (set -e; eval "$*") >"$L/$n" 2>&1 && echo "PASS $n" || { echo "FAIL $n"; tail -15 "$L/$n"; touch "$L/failed"; }; }
cm() { echo "cmake -S $1 -B $1/build && cmake --build $1/build && ctest --test-dir $1/build --output-on-failure"; }
job 01-pid     "$(cm 01-cpp-pid-library)" &
job 02-planner "$(cm 02-cpp-path-planner)" &
job 03-mpu6050 "make -C 03-stm32-mpu6050-driver all test" &
job 04-freertos "make -C 04-stm32-freertos-motor; make -C 04-stm32-freertos-motor sim; test \$(wc -l < 04-stm32-freertos-motor/results/qemu_run.csv) -gt 300" &
job 05-vibration "g++ 05-arduino-vibration-monitor/test/test_fft.cpp -o $L/fft && $L/fft
  tools/build_avr.sh 05-arduino-vibration-monitor/vibration_monitor; tools/build_avr.sh 05-arduino-vibration-monitor/vibration_monitor -DSIM
  tools/run_simavr.sh 05-arduino-vibration-monitor/build-sim/vibration_monitor.elf > $L/v.csv; tail -1 $L/v.csv | grep -q ',1\$'; sed -n 25p $L/v.csv | grep -q ',0\$'; cp $L/v.csv 05-arduino-vibration-monitor/results/simavr_run.csv" &
wait
job 06-chamber "tools/build_avr.sh 06-arduino-thermal-chamber/thermal_chamber; tools/build_avr.sh 06-arduino-thermal-chamber/thermal_chamber -DSIM
  tools/run_simavr.sh 06-arduino-thermal-chamber/build-sim/thermal_chamber.elf > $L/t.csv; tail -1 $L/t.csv | awk -F, '{exit !(\$3>34.5 && \$3<35.5 && \$5==0)}'; cp $L/t.csv 06-arduino-thermal-chamber/results/simavr_run.csv" &
job 11-ball "tools/build_avr.sh 11-ball-on-plate/ball_on_plate; tools/build_avr.sh 11-ball-on-plate/ball_on_plate -DSIM
  tools/run_simavr.sh 11-ball-on-plate/build-sim/ball_on_plate.elf > $L/b.csv; awk -F, 'NR>3 && \$1>4 && \$1<5 {if (\$4^2+\$5^2>16) bad=1} END {exit bad}' $L/b.csv; cp $L/b.csv 11-ball-on-plate/results/simavr_run.csv" &
job 12-robot "gcc -O2 -Wall -Wextra -c 12-balancing-robot/firmware/src/balance.c -o $L/bal.o; g++ -O2 -Wall 12-balancing-robot/sim/sim.cpp $L/bal.o -o $L/sim; $L/sim test; $L/sim run > 12-balancing-robot/results/sil_run.csv; make -C 12-balancing-robot/firmware" &
job 13-arm "gcc -O2 -Wall -Wextra -c 13-robot-arm-4dof/firmware/src/arm_kin.c -o $L/ak.o; g++ -O2 -Wall 13-robot-arm-4dof/test/test_arm.cpp $L/ak.o -o $L/arm; cd 13-robot-arm-4dof/test; $L/arm; $L/arm traj > ../results/trajectory.csv; cd ../..; make -C 13-robot-arm-4dof/firmware; tools/build_avr.sh 13-robot-arm-4dof/gripper_node" &
wait
grep -h -E "^  (standing|commanded|largest)|IK round" "$L/12-robot" "$L/13-arm"
[ ! -e "$L/failed" ] && echo "ALL PASSED" || exit 1
