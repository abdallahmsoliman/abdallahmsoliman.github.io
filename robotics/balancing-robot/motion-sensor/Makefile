TARGET := mpu6050_demo
SRCS   := src/main.c src/mpu6050.c src/i2c1_dma.c
INCS   := src
include ../../shared/stm32/stm32.mk
test: | $(BUILD) ; gcc -std=c11 -Wall -Wextra -Isrc test/test_mpu6050.c src/mpu6050.c -lm -o $(BUILD)/host_test && $(BUILD)/host_test
.PHONY: test
