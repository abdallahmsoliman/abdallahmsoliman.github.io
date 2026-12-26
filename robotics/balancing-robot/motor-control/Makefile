# make        -> firmware for the Nucleo-F446RE
# make SIM=1  -> same tasks with a simulated motor, for QEMU
# make sim    -> build it, run it for a few seconds, save results/qemu_run.csv
TARGET := motor_rtos
K      := ../../shared/stm32/deps/FreeRTOS-Kernel
SRCS   := src/main.c ../../heat-chamber/pid-library/src/pid.c $(K)/tasks.c $(K)/queue.c $(K)/list.c \
          $(K)/portable/GCC/ARM_CM4F/port.c $(K)/portable/MemMang/heap_4.c
INCS   := src ../../heat-chamber/pid-library/src $(K)/include $(K)/portable/GCC/ARM_CM4F
ifdef SIM
BUILD  := build-sim
SRCS   += src/motor_sim.c
DEFS   := -DSIM -DTELEMETRY_MS=10
else
SRCS   += src/motor_hw.c
DEFS   := -DTELEMETRY_MS=50
endif
include ../../shared/stm32/stm32.mk
sim:
	$(MAKE) SIM=1
	-timeout 6 qemu-system-arm -M netduinoplus2 -nographic -monitor none -serial null -serial file:results/qemu_run.csv -kernel build-sim/motor_rtos.elf
.PHONY: sim
