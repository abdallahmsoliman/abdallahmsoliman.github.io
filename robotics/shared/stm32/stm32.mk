# Usage: set TARGET, SRCS, INCS (and optionally DEFS), then include this file.
COMMON := $(dir $(lastword $(MAKEFILE_LIST)))
DEPS   := $(COMMON)deps
CC     := arm-none-eabi-gcc
BUILD  ?= build
CPU    := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
SRCS   += $(COMMON)board.c $(DEPS)/cmsis_device_f4/Source/Templates/system_stm32f4xx.c
ASM    := $(DEPS)/cmsis_device_f4/Source/Templates/gcc/startup_stm32f446xx.s
INCS   += $(COMMON) $(DEPS)/cmsis_device_f4/Include $(DEPS)/CMSIS_5/CMSIS/Core/Include
CFLAGS := $(CPU) -std=c11 -O2 -g -Wall -Wextra -Wdouble-promotion -ffunction-sections -fdata-sections \
          -DSTM32F446xx $(DEFS) $(addprefix -I,$(INCS))
LDFLAGS := $(CPU) -T$(COMMON)stm32f446.ld -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map --specs=nano.specs --specs=nosys.specs
OBJS   := $(addprefix $(BUILD)/,$(notdir $(SRCS:.c=.o))) $(BUILD)/startup.o
vpath %.c $(dir $(SRCS))   # keep the order: the project's own src/ comes first

all: $(BUILD)/$(TARGET).bin
$(BUILD): ; mkdir -p $@
$(BUILD)/%.o: %.c | $(BUILD) ; $(CC) $(CFLAGS) -c $< -o $@
$(BUILD)/startup.o: $(ASM) | $(BUILD) ; $(CC) $(CPU) -c $< -o $@
$(BUILD)/$(TARGET).elf: $(OBJS) ; $(CC) $(LDFLAGS) $^ -lm -o $@ && arm-none-eabi-size $@
$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf ; arm-none-eabi-objcopy -O binary $< $@
flash: all ; st-flash write $(BUILD)/$(TARGET).bin 0x08000000
clean: ; rm -rf $(BUILD)
.PHONY: all flash clean
