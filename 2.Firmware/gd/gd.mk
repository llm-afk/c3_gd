GD := ../gd
BUILD := build/gd
PYTHON ?= python
CC := arm-none-eabi-gcc
COPY := arm-none-eabi-objcopy
ARCH := -mcpu=cortex-m4 -mthumb
CPPFLAGS := -DC3_GD -DGD32C10X -Iapp -Iplatform -IDriver/CMSIS/core -I$(GD) -I$(GD)/vendor
COMMON := startup vectors gd32c10x_fmc main c3_image
ifeq ($(notdir $(CURDIR)),c3_boot)
TARGET := gd_boot
ARCH += -mfloat-abi=soft
CPPFLAGS += -DGD_BOOT
NAMES := $(COMMON) iap gd_iap
PACK := --max-size 7168
else
TARGET := gd_app
ARCH += -mfpu=fpv4-sp-d16 -mfloat-abi=hard
RTT := third_party/rtt
RTOS := third_party/freertos
PORT := $(RTOS)/portable/GCC/ARM_CM4F
PERIPH := $(GD)/vendor
CPPFLAGS += -DFDB_EXTERNAL_CRC32 -Iaxis -Iplatform/gd -I$(RTT) -I$(RTOS)/include -I$(PORT) -DC3_ENCODER_LAYOUT=2
NAMES := $(COMMON) sys_led com_can od od_table sys_fields sys_params sys_fault host_pdo sys_control sys_update update_pdo
NAMES += axis axis_defaults axis_config axis_encoder axis_current_loop axis_misc axis_torque axis_mit axis_encoder_calib axis_offline_ident axis_resistance axis_winding axis_thermal axis_protection
NAMES += gd_board gd_can gd_update gd_storage kth kth_bus system_gd32c10x tasks list port SEGGER_RTT SEGGER_RTT_ASM_ARMv7M
NAMES += $(addprefix gd32c10x_,gpio rcu spi adc dma can timer misc)
PACK := --app --max-size 57344
vpath %.c axis platform/gd $(RTT) $(RTOS) $(PORT)
vpath %.S $(RTT)
endif
OBJECTS := $(addprefix $(BUILD)/,$(addsuffix .o,$(NAMES)))
ifeq ($(TARGET),gd_app)
include third_party/flashdb/flashdb.mk
OBJECTS := $(filter-out $(BUILD)/fal.o $(BUILD)/fal_flash.o $(BUILD)/fal_partition.o,$(OBJECTS)) $(BUILD)/gd_fal.o
endif
vpath %.c app platform $(GD) $(GD)/vendor
vpath %.S $(GD)
ELF := $(BUILD)/$(TARGET).elf
CFLAGS := $(ARCH) -fno-math-errno -std=gnu11 -Os -g3 -gdwarf-4 -Wall -Wextra -ffunction-sections -fdata-sections -flto
.PHONY: all FORCE
all: $(BUILD)/$(TARGET).bin
$(BUILD):
	"$(PYTHON)" -c "import pathlib;pathlib.Path('$(BUILD)').mkdir(exist_ok=True,parents=True)"
$(BUILD)/%.o: %.c $(GD)/gd.mk | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"
$(BUILD)/%.o: %.S $(GD)/gd.mk | $(BUILD)
	$(CC) $(CPPFLAGS) $(ARCH) -g -c "$<" -o "$@"
$(ELF): $(OBJECTS) gd.ld $(GD)/gd.mk
	$(CC) $(CFLAGS) -Tgd.ld -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-Map=$(BUILD)/$(TARGET).map $(OBJECTS) -lm -o "$@"
	arm-none-eabi-size "$@"
$(BUILD)/$(TARGET).bin: $(ELF) FORCE
	"$(PYTHON)" ../tools/package_bin.py "$<" "$@" --repo . $(PACK) --objcopy $(COPY)
FORCE:
-include $(OBJECTS:.o=.d)
