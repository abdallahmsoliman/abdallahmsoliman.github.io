#!/bin/sh
# Command line build of an Arduino Uno sketch (same core as the IDE, without the IDE).
# usage: build_avr.sh <sketch_dir> [extra flags, e.g. -DSIM]   -> <sketch_dir>/../build/<name>.hex
set -e
CORE=${ARDUINO_AVR:-/usr/share/arduino/hardware/arduino/avr}
SK=$(cd "$1" && pwd); NAME=$(basename "$SK"); shift
OUT="$SK/../build"; case "$*" in *-DSIM*) OUT="$SK/../build-sim";; esac
rm -rf "$OUT"; mkdir -p "$OUT/o"
F="-mmcu=atmega328p -DF_CPU=16000000L -DARDUINO=10819 -DARDUINO_AVR_UNO -DARDUINO_ARCH_AVR -Os -w -ffunction-sections -fdata-sections -flto"
SERVO=${SERVO_LIB:-/usr/share/arduino/libraries/Servo/src}
I="-I$CORE/cores/arduino -I$CORE/variants/standard -I$CORE/libraries/Wire/src -I$CORE/libraries/Wire/src/utility -I$SERVO -I$SK"
CXX="-std=gnu++11 -fno-exceptions -fno-threadsafe-statics -fpermissive"
LIBS=""
grep -q '<Wire.h>' "$SK"/*.ino && LIBS="$CORE/libraries/Wire/src/Wire.cpp $CORE/libraries/Wire/src/utility/twi.c"
grep -q '<Servo.h>' "$SK"/*.ino && LIBS="$LIBS $SERVO/avr/Servo.cpp"
for f in "$CORE"/cores/arduino/*.c "$CORE"/cores/arduino/*.cpp $LIBS; do
  case $f in *.c) avr-gcc $F $I -c "$f" -o "$OUT/o/$(basename $f).o";; *) avr-g++ $F $CXX $I -c "$f" -o "$OUT/o/$(basename $f).o";; esac
done
W="-Wall -Wextra"; FS=$(echo "$F" | sed 's/ -w / /')
for f in "$SK"/*.c; do [ -e "$f" ] && avr-gcc $FS $W $I "$@" -c "$f" -o "$OUT/o/sk_$(basename $f).o"; done
avr-g++ $FS $W $CXX $I "$@" -include Arduino.h -x c++ -c "$SK/$NAME.ino" -o "$OUT/o/sk.o"
avr-gcc $F "$OUT"/o/*.o -Wl,--gc-sections -lm -o "$OUT/$NAME.elf"
avr-objcopy -O ihex -R .eeprom "$OUT/$NAME.elf" "$OUT/$NAME.hex"
avr-size -C --mcu=atmega328p "$OUT/$NAME.elf" | grep -E "Program|Data"
rm -rf "$OUT/o"
