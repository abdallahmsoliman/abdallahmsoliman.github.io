#!/bin/bash
# Builds every firmware and runs every test that does not need hardware. About one minute.
# Needs: gcc, cmake, arm-none-eabi-gcc, avr-gcc + Arduino AVR core, qemu-system-arm, simavr
cd "$(dirname "$0")"; ROOT=$PWD; L=$(mktemp -d)
shared/stm32/get_deps.sh
export SERVO_LIB=${SERVO_LIB:-$ROOT/shared/stm32/deps/Servo/src}
[ -d "$SERVO_LIB" ] || git clone -q --depth 1 https://github.com/arduino-libraries/Servo shared/stm32/deps/Servo
job() { local n=$1; shift; (set -e; eval "$*") >"$L/$n" 2>&1 && echo "PASS $n" || { echo "FAIL $n"; tail -15 "$L/$n"; touch "$L/failed"; }; }
cm() { echo "cmake -S $1 -B $1/build && cmake --build $1/build && ctest --test-dir $1/build --output-on-failure"; }
job pid-library     "$(cm heat-chamber/pid-library)" &
job path-planner "$(cm path-planner)" &
job motion-sensor "make -C balancing-robot/motion-sensor all test" &
job motor-control "make -C balancing-robot/motor-control; make -C balancing-robot/motor-control sim; test \$(wc -l < balancing-robot/motor-control/results/qemu_run.csv) -gt 300" &
job vibration-monitor "g++ vibration-monitor/test/test_fft.cpp -o $L/fft && $L/fft
  shared/tools/build_avr.sh vibration-monitor/vibration_monitor; shared/tools/build_avr.sh vibration-monitor/vibration_monitor -DSIM
  shared/tools/run_simavr.sh vibration-monitor/build-sim/vibration_monitor.elf > $L/v.csv; tail -1 $L/v.csv | grep -q ',1\$'; sed -n 25p $L/v.csv | grep -q ',0\$'; cp $L/v.csv vibration-monitor/results/simavr_run.csv" &
wait
job heat-chamber "shared/tools/build_avr.sh heat-chamber/chamber/thermal_chamber; shared/tools/build_avr.sh heat-chamber/chamber/thermal_chamber -DSIM
  shared/tools/run_simavr.sh heat-chamber/chamber/build-sim/thermal_chamber.elf > $L/t.csv; tail -1 $L/t.csv | awk -F, '{exit !(\$3>34.5 && \$3<35.5 && \$5==0)}'; cp $L/t.csv heat-chamber/chamber/results/simavr_run.csv" &
job balancing-robot "gcc -O2 -Wall -Wextra -c balancing-robot/robot/firmware/src/balance.c -o $L/bal.o; g++ -O2 -Wall balancing-robot/robot/sim/sim.cpp $L/bal.o -o $L/sim; $L/sim test; $L/sim run > balancing-robot/robot/results/sil_run.csv; make -C balancing-robot/robot/firmware" &
job robot-arm "gcc -O2 -Wall -Wextra -c robot-arm/arm/firmware/src/arm_kin.c -o $L/ak.o; g++ -O2 -Wall robot-arm/arm/test/test_arm.cpp $L/ak.o -o $L/arm; cd robot-arm/arm/test; $L/arm; $L/arm traj > ../results/trajectory.csv; cd ../../..; make -C robot-arm/arm/firmware; shared/tools/build_avr.sh robot-arm/arm/gripper_node" &
wait
grep -h -E "^  (standing|commanded|largest)|IK round" "$L/balancing-robot" "$L/robot-arm"
[ ! -e "$L/failed" ] && echo "ALL PASSED" || exit 1
