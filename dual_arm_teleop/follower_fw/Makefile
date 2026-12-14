# ======================================================================
# dual_arm_teleop follower_fw — 大疆 C 板（STM32F407IGH6）从臂固件
# 工具链：arm-none-eabi-gcc
#   系统安装：sudo apt install gcc-arm-none-eabi，并把 NEWLIB_DIR 置空
#   本地解包：NEWLIB_DIR 指向解包后的 newlib 库目录（默认 /tmp 路径）
# ======================================================================

TARGET   := follower_fw
BUILD    := build

# ---- 交叉编译工具链 ----
PREFIX   ?= arm-none-eabi-
CC       := $(PREFIX)gcc
AS       := $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY  := $(PREFIX)objcopy
OBJDUMP  := $(PREFIX)objdump
SIZE     := $(PREFIX)size

# ---- 芯片与路径 ----
CPU      := -mcpu=cortex-m4
FPU      := -mfpu=fpv4-sp-d16
FLOAT    := -mfloat-abi=hard
DEFS     := -DSTM32F407xx -DHSE_VALUE=12000000U

# 本地解包工具链的 newlib 库路径（v7e-m+fp/hard 对应 Cortex-M4 硬浮点）。
# 系统安装的 arm-none-eabi-gcc：make NEWLIB_DIR=
NEWLIB_DIR ?= /tmp/arm-toolchain/usr/lib/arm-none-eabi/newlib/thumb/v7e-m+fp/hard

CORE_DIR := Core
BSP_DIR  := bsp
APP_DIR  := app
TUSB_DIR := ThirdParty/TinyUSB

INCLUDES := -I$(CORE_DIR) -I$(CORE_DIR)/shim -I$(BSP_DIR) -I$(APP_DIR) -I$(TUSB_DIR)/src -I$(TUSB_DIR)/hw

C_SOURCES := \
  $(CORE_DIR)/system_stm32f4xx.c \
  $(BSP_DIR)/bsp_clock.c \
  $(BSP_DIR)/bsp_gpio.c \
  $(BSP_DIR)/bsp_can.c \
  $(BSP_DIR)/bsp_uart.c \
  $(BSP_DIR)/bsp_tick.c \
  $(BSP_DIR)/bsp_led.c \
  $(BSP_DIR)/bsp_stream.c \
  $(BSP_DIR)/bsp_usb.c \
  $(BSP_DIR)/bsp_isr.c \
  $(APP_DIR)/joint_config.c \
  $(APP_DIR)/dm_motor.c \
  $(APP_DIR)/joint_ctrl.c \
  $(APP_DIR)/serial_protocol.c \
  $(APP_DIR)/safety.c \
  $(APP_DIR)/app.c \
  $(APP_DIR)/usb_descriptors.c \
  $(APP_DIR)/main.c \
  $(TUSB_DIR)/src/tusb.c \
  $(TUSB_DIR)/src/common/tusb_fifo.c \
  $(TUSB_DIR)/src/device/usbd.c \
  $(TUSB_DIR)/src/device/usbd_control.c \
  $(TUSB_DIR)/src/class/cdc/cdc_device.c \
  $(TUSB_DIR)/src/portable/synopsys/dwc2/dcd_dwc2.c

ASM_SOURCES := $(CORE_DIR)/startup_stm32f407xx.s

LDSCRIPT := $(CORE_DIR)/STM32F407IGHX_FLASH.ld

# ---- 编译选项 ----
CFLAGS   := $(CPU) $(FPU) $(FLOAT) -Os -std=gnu11 -Wall -Wextra -ffunction-sections -fdata-sections
CFLAGS   += $(DEFS) $(INCLUDES)

# -nostdlib：启动文件用自己的 startup.s；_init/_fini 由固件提供 Thumb 空实现
# （system_stm32f4xx.c，避免链接 ARM 模式的 crti/crtn 导致 HardFault）；
# 库按序链接：newlib 全量 libc + libnosys（_exit/_sbrk 等 syscall）+ libgcc
LDFLAGS  := $(CPU) $(FPU) $(FLOAT) -T$(LDSCRIPT) -Wl,--gc-sections \
            -Wl,-Map=$(BUILD)/$(TARGET).map -nostdlib
ifneq ($(strip $(NEWLIB_DIR)),)
LDFLAGS  += -L$(NEWLIB_DIR)
endif
LDFLAGS  += -Wl,--start-group -lc -lnosys -lgcc -Wl,--end-group

OBJECTS  := $(addprefix $(BUILD)/,$(notdir $(C_SOURCES:.c=.o)))
OBJECTS  += $(addprefix $(BUILD)/,$(notdir $(ASM_SOURCES:.s=.o)))

vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex size

$(BUILD)/%.o: %.c
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(BUILD)
	$(AS) $(CPU) $(FPU) $(FLOAT) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

size: $(BUILD)/$(TARGET).elf
	$(SIZE) $<

# ---- 主机单元测试（x86，无需交叉工具链） ----
test:
	$(MAKE) -C host_test run

clean:
	rm -rf $(BUILD)

flash: all
	bash flash/flash.sh

-include $(wildcard $(BUILD)/*.d)

.PHONY: all size test clean flash
