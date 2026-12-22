.DEFAULT_GOAL := all

TARGET := c3_app
BUILD := build
CMSIS := Driver/CMSIS
DEVICE := $(CMSIS)/device
PERIPH := Driver/n32h47x_48x_std_periph_driver
RTT := third_party/rtt
FREERTOS := third_party/freertos
FREERTOS_PORT := $(FREERTOS)/portable/GCC/ARM_CM4F
LINK_SCRIPT := c3_app.ld
CROSS_COMPILE ?= arm-none-eabi-
PYTHON ?= python
PACKAGER := ../tools/package_bin.py
CC := "$(CROSS_COMPILE)gcc"
OBJCOPY := "$(CROSS_COMPILE)objcopy"
SIZE := "$(CROSS_COMPILE)size"

ARCH := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CPPFLAGS := -DN32H473 -DHSE_VALUE=8000000U -DSYSCLK_FREQ=200000000U -DSYSCLK_SRC=SYSCLK_USE_HSE_PLL
CPPFLAGS += -Iapp -Iaxis -Iplatform -I$(CMSIS)/core -I$(DEVICE) -I$(PERIPH)/inc -I$(RTT)
CPPFLAGS += -I$(FREERTOS)/include -I$(FREERTOS_PORT)
CPPFLAGS += -DVECT_TAB_OFFSET=0x16000U
CFLAGS := $(ARCH) -std=gnu11 -O2 -g3 -gdwarf-4 -Wall -Wextra -ffunction-sections -fdata-sections
LDFLAGS := $(ARCH) -T$(LINK_SCRIPT) -nostartfiles --specs=nosys.specs -Wl,--gc-sections,-Map=$(BUILD)/$(TARGET).map

DRIVERS := adc comp dac dma fdcan gpio pga rcc spi tim
OBJECTS := $(BUILD)/main.o $(BUILD)/sys_led.o $(BUILD)/com_can.o $(BUILD)/od.o $(BUILD)/od_table.o $(BUILD)/sys_fields.o $(BUILD)/sys_params.o $(BUILD)/n32h47x_48x_cfg.o $(BUILD)/n32h47x_48x_it.o $(BUILD)/system_n32h47x_48x.o $(BUILD)/startup.o
OBJECTS += $(BUILD)/axis.o $(BUILD)/axis_defaults.o $(BUILD)/axis_config.o $(BUILD)/axis_encoder.o $(BUILD)/axis_current_loop.o $(BUILD)/axis_misc.o
OBJECTS += $(BUILD)/axis_torque.o $(BUILD)/axis_mit.o $(BUILD)/axis_encoder_calib.o $(BUILD)/axis_encoder_pair.o $(BUILD)/axis_offline_ident.o
OBJECTS += $(BUILD)/axis_resistance.o $(BUILD)/axis_winding.o $(BUILD)/axis_thermal.o $(BUILD)/axis_protection.o
OBJECTS += $(BUILD)/sys_fault.o $(BUILD)/host_pdo.o $(BUILD)/sys_control.o
OBJECTS += $(BUILD)/sys_update.o $(BUILD)/update_pdo.o $(BUILD)/update_port.o $(BUILD)/c3_image.o
OBJECTS += $(addprefix $(BUILD)/n32h47x_48x_,$(addsuffix .o,$(DRIVERS)))
OBJECTS += $(BUILD)/flashdb_port.o $(BUILD)/n32h47x_48x_flash.o
OBJECTS += $(BUILD)/SEGGER_RTT.o $(BUILD)/SEGGER_RTT_ASM_ARMv7M.o
OBJECTS += $(addprefix $(BUILD)/,tasks.o queue.o list.o port.o)
include third_party/flashdb/flashdb.mk
# Dedicated output path prevents an instrumented main.o entering a normal image.
ifeq ($(BUILD),build/bench_rtt)
$(BUILD)/main.o: CPPFLAGS += -DC3_BENCH_RTT
endif
ELF := $(BUILD)/$(TARGET).elf
vpath %.c app axis platform $(DEVICE) $(PERIPH)/src $(RTT) $(FREERTOS) $(FREERTOS_PORT)

.PHONY: all clean size FORCE
all: $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex

$(BUILD):
	mkdir "$@"

$(BUILD)/%.o: %.c Makefile third_party/flashdb/flashdb.mk | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

$(BUILD)/startup.o: $(DEVICE)/startup/startup_n32h47x_48x_gcc.s Makefile | $(BUILD)
	$(CC) $(ARCH) -g -c "$<" -o "$@"

$(BUILD)/SEGGER_RTT_ASM_ARMv7M.o: $(RTT)/SEGGER_RTT_ASM_ARMv7M.S Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(ARCH) -g -MMD -MP -c "$<" -o "$@"

# The device supplies Reset_Handler. Keep newlib's init/fini hooks for constructors.
$(ELF): $(OBJECTS) $(LINK_SCRIPT) Makefile
	$(CC) $(LDFLAGS) -l:crti.o $(OBJECTS) -l:crtn.o -o "$@"
	$(SIZE) "$@"

$(BUILD)/$(TARGET).bin: $(ELF) $(PACKAGER) FORCE
	"$(PYTHON)" "$(PACKAGER)" "$<" "$@" --repo . --app --objcopy $(OBJCOPY)

FORCE:

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex "$<" "$@"

size: $(ELF)
	$(SIZE) "$<"

DEPS := $(patsubst %.o,%.d,$(filter-out $(BUILD)/startup.o,$(OBJECTS)))
PRODUCTS := $(OBJECTS) $(DEPS) $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).map
ifeq ($(OS),Windows_NT)
clean:
	@cmd.exe /D /C "if exist $(BUILD) del /Q $(subst /,\,$(PRODUCTS))"
else
clean:
	$(RM) $(PRODUCTS)
endif

-include $(DEPS)
