.DEFAULT_GOAL := all

TARGET := c3_boot
BUILD := build
CMSIS := Driver/CMSIS
DEVICE := $(CMSIS)/device
PERIPH := Driver/n32h47x_48x_std_periph_driver
LINK_SCRIPT := c3_boot.ld
CROSS_COMPILE ?= arm-none-eabi-
PYTHON ?= python
PACKAGER := ../tools/package_bin.py
CC := "$(CROSS_COMPILE)gcc"
OBJCOPY := "$(CROSS_COMPILE)objcopy"
SIZE := "$(CROSS_COMPILE)size"

# Boot runs directly from reset with CP10/CP11 disabled, including library calls.
ARCH := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft
CPPFLAGS := -DN32H473 -DHSE_VALUE=8000000U -DSYSCLK_FREQ=200000000U -DSYSCLK_SRC=SYSCLK_USE_HSE_PLL
CPPFLAGS += -Iapp -Iplatform -I$(CMSIS)/core -I$(DEVICE) -I$(PERIPH)/inc
CFLAGS := $(ARCH) -std=gnu11 -O2 -g3 -gdwarf-4 -Wall -Wextra -ffunction-sections -fdata-sections
LDFLAGS := $(ARCH) -T$(LINK_SCRIPT) -nostartfiles --specs=nosys.specs -Wl,--gc-sections,-Map=$(BUILD)/$(TARGET).map

OBJECTS := $(BUILD)/iap.o $(BUILD)/iap_port.o $(BUILD)/c3_image.o $(BUILD)/main.o $(BUILD)/platform.o $(BUILD)/startup.o
OBJECTS += $(BUILD)/flashdb_port.o $(BUILD)/n32h47x_48x_flash.o
include third_party/flashdb/flashdb.mk
ELF := $(BUILD)/$(TARGET).elf
vpath %.c app platform $(DEVICE)

.PHONY: all clean size FORCE
all: $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex

$(BUILD):
	mkdir "$@"

$(BUILD)/%.o: %.c Makefile third_party/flashdb/flashdb.mk | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

$(BUILD)/startup.o: $(DEVICE)/startup/startup_n32h47x_48x_gcc.s Makefile | $(BUILD)
	$(CC) $(ARCH) -g -c "$<" -o "$@"

# The device supplies Reset_Handler. Keep newlib's init/fini hooks for constructors.
$(ELF): $(OBJECTS) $(LINK_SCRIPT) Makefile
	$(CC) $(LDFLAGS) -l:crti.o $(OBJECTS) -l:crtn.o -o "$@"
	$(SIZE) "$@"

$(BUILD)/$(TARGET).bin: $(ELF) $(PACKAGER) FORCE
	"$(PYTHON)" "$(PACKAGER)" "$<" "$@" --repo . --objcopy $(OBJCOPY) --max-size 0x8000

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
