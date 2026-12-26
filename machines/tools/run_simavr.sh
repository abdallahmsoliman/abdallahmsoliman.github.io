#!/bin/sh
# Runs an Arduino .elf in the simavr ATmega328P simulator and prints its serial output.
timeout ${T:-55} simavr -m atmega328p -f 16000000 "$1" 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | sed 's/\.*$//' | grep -E "^-?[0-9a-z_.]+,.*,"
