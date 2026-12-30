TARGET = pump_controller
BUILD_DIR = build

GCC_PATH ?=
ARM_CC  = $(GCC_PATH)arm-none-eabi-gcc
ARM_CP  = $(GCC_PATH)arm-none-eabi-objcopy
ARM_SZ  = $(GCC_PATH)arm-none-eabi-size
HOST_CC ?= gcc

MCU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

INCLUDES = \
  -Iinclude \
  -Ithird_party/CMSIS/Include \
  -Ithird_party/CMSIS/Device \
  -Ithird_party/FreeRTOS/include \
  -Ithird_party/FreeRTOS/portable

DEFS = -DSTM32F446xx

COMMON_FLAGS = $(MCU) $(DEFS) $(INCLUDES) -std=c99 -O2 -ffunction-sections -fdata-sections -Wall -Wextra
APP_CFLAGS   = $(COMMON_FLAGS) -Werror
RTOS_CFLAGS  = $(COMMON_FLAGS)
AS_FLAGS     = $(MCU) -x assembler-with-cpp
LD_FLAGS     = $(MCU) -specs=nano.specs -TSTM32F446RETx_FLASH.ld -lc -lm -lnosys \
               -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

APP_C_SRCS = \
  src/main.c \
  src/pump_protection.c \
  src/system_stm32f4xx.c \
  src/rcc_clock.c \
  src/pwm_tim3.c \
  src/adc_dma.c \
  src/uart_diag.c \
  src/iwdg_safety.c \
  src/syscalls.c

RTOS_C_SRCS = \
  third_party/FreeRTOS/list.c \
  third_party/FreeRTOS/queue.c \
  third_party/FreeRTOS/tasks.c \
  third_party/FreeRTOS/portable/port.c

ASM_SRCS = \
  src/startup_stm32f446xx.s

APP_OBJS  = $(patsubst %.c,$(BUILD_DIR)/%.o,$(APP_C_SRCS))
RTOS_OBJS = $(patsubst %.c,$(BUILD_DIR)/%.o,$(RTOS_C_SRCS))
ASM_OBJS  = $(patsubst %.s,$(BUILD_DIR)/%.o,$(ASM_SRCS))
OBJS      = $(APP_OBJS) $(RTOS_OBJS) $(ASM_OBJS)

ifeq ($(OS),Windows_NT)
  MKDIR_P = if not exist "$(subst /,\,$(patsubst %/,%,$(dir $@)))" mkdir "$(subst /,\,$(patsubst %/,%,$(dir $@)))"
  MKDIR_BUILD = if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)
  RM_BUILD = if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)
  HOST_TEST_BIN = $(BUILD_DIR)/test_pump_protection.exe
  RUN_HOST_TEST = $(subst /,\,$(HOST_TEST_BIN))
else
  MKDIR_P = mkdir -p $(dir $@)
  MKDIR_BUILD = mkdir -p $(BUILD_DIR)
  RM_BUILD = rm -rf $(BUILD_DIR)
  HOST_TEST_BIN = $(BUILD_DIR)/test_pump_protection
  RUN_HOST_TEST = ./$(HOST_TEST_BIN)
endif

.PHONY: all test clean

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin
	$(ARM_SZ) $(BUILD_DIR)/$(TARGET).elf

$(BUILD_DIR)/src/%.o: src/%.c
	$(MKDIR_P)
	$(ARM_CC) $(APP_CFLAGS) -c $< -o $@

$(BUILD_DIR)/third_party/%.o: third_party/%.c
	$(MKDIR_P)
	$(ARM_CC) $(RTOS_CFLAGS) -c $< -o $@

$(BUILD_DIR)/src/%.o: src/%.s
	$(MKDIR_P)
	$(ARM_CC) $(AS_FLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS) STM32F446RETx_FLASH.ld
	$(ARM_CC) $(OBJS) $(LD_FLAGS) -o $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(ARM_CP) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(ARM_CP) -O binary -S $< $@

test:
	$(MKDIR_BUILD)
	$(HOST_CC) -std=c99 -Wall -Wextra -Werror -Iinclude src/pump_protection.c tests/test_pump_protection.c -o $(HOST_TEST_BIN)
	$(RUN_HOST_TEST)

clean:
	$(RM_BUILD)
