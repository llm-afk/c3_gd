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
ifeq ($(PAIR_TEST),1)
ifneq ($(filter 1,$(SWEEP) $(ZERO) $(ADC_TEST) $(BURST) $(VREF)),)
$(error PAIR_TEST requires isolated inputs)
endif
BUILD := build/gd_pair
TARGET := gd_pair
CPPFLAGS += -DGD_PAIR_TEST
endif
ifeq ($(BURST),1)
ifneq ($(filter 1,$(ADC_TEST) $(SWEEP) $(ZERO)),)
$(error BURST is standalone)
endif
BUILD := build/gd_burst
TARGET := gd_burst
CPPFLAGS += -DGD_BURST
ifeq ($(VREF),1)
BUILD := build/gd_vref
TARGET := gd_vref
CPPFLAGS += -DGD_VREF
endif
endif
ifeq ($(ADC_TEST),1)
ifneq ($(filter 1,$(SWEEP) $(ZERO)),)
$(error ADC_TEST cannot be combined with a bridge test)
endif
BUILD := build/gd_adc
TARGET := gd_adc
CPPFLAGS += -DGD_ADC_TEST
endif
ifeq ($(SCOPE_A),1)
ifneq ($(TARGET),gd_app)
$(error SCOPE_A needs a dedicated App)
endif
ifneq ($(filter 1,$(SWEEP) $(ZERO) $(EDGE) $(FULL_A) $(SHORT_BC) $(ID_DRAG)),)
$(error SCOPE_A cannot be combined)
endif
TARGET := gd_scope_a
ifeq ($(SCOPE_200),1)
TARGET := gd_scope_200
CPPFLAGS += -DGD_SCOPE_200
ifeq ($(FIT),1)
TARGET := gd_fit
CPPFLAGS += -DGD_FIT
endif
endif
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_SWEEP -DGD_ID_DRAG -DGD_SHORT_BC -DGD_A2_RUN -DGD_FULL_A -DGD_SCOPE_A
COMMON += gd_sweep
endif
ifeq ($(ID_DRAG),1)
ifneq ($(TARGET),gd_app)
$(error ID_DRAG requires a dedicated App)
endif
ifneq ($(filter 1,$(SWEEP) $(ZERO) $(EDGE) $(SHORT_BC) $(KTH_RTT) $(KTH_RTT_20K)),)
$(error ID_DRAG cannot be mixed with other bench images)
endif
TARGET := gd_id_drag
ifeq ($(DRAG_ABC),1)
TARGET := gd_drag_abc
CPPFLAGS += -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=8 -DGD_KTH_B_AXIS=8 -DGD_KTH_C_AXIS=8
endif
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_SWEEP -DGD_ID_DRAG -DGD_SHORT_BC -DGD_A2_RUN
COMMON += gd_sweep
endif
ifeq ($(FLUX_SHORT),1)
override FLUX_PROBE := 1
endif
ifeq ($(FLUX_PROBE),1)
override VPROBE := 1
endif
ifeq ($(VPROBE),1)
ifneq ($(TARGET),gd_app)
$(error VPROBE is standalone)
endif
ifneq ($(filter 1,$(SWEEP) $(KTH_RTT) $(KTH_RTT_20K) $(KTH_ABC) $(ZERO) $(EDGE) $(FULL_A)),)
$(error VPROBE incompatible build)
endif
ifeq ($(FLUX_PROBE),1)
FLUX_PERCENT ?= 100
FLUX_DIV ?= 1
TARGET := gd_flux_probe
ifneq ($(FLUX_PERCENT)_$(FLUX_DIV),100_1)
TARGET := gd_flux_probe_$(FLUX_PERCENT)_$(FLUX_DIV)
endif
ifeq ($(FLUX_SHORT),1)
TARGET := $(TARGET)_short
CPPFLAGS += -DGD_FLUX_SHORT
endif
CPPFLAGS += -DGD_FLUX_PERCENT=$(FLUX_PERCENT) -DGD_FLUX_DIV=$(FLUX_DIV)
CPPFLAGS += -DGD_FLUX_PROBE -DGD_DYNAMIC_PAIR
else
TARGET := gd_vprobe
endif
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_SWEEP -DGD_SHORT_BC -DGD_A2_RUN -DGD_VPROBE
COMMON += gd_sweep
endif
ifeq ($(SWEEP),1)
BUILD := build/gd_sweep
TARGET := gd_sweep
CPPFLAGS += -DGD_SWEEP
COMMON += gd_sweep
ifeq ($(SHORT_BC),1)
ifneq ($(filter 1,$(ZERO) $(FULL_A) $(EDGE)),)
$(error SHORT_BC requires normal three-phase sampling)
endif
BUILD := build/gd_short_bc
TARGET := gd_short_bc
CPPFLAGS += -DGD_SHORT_BC
ifeq ($(A2_RUN),1)
BUILD := build/gd_a2_run
TARGET := gd_a2_run
CPPFLAGS += -DGD_A2_RUN
ifeq ($(OBSERVE20),1)
ifeq ($(SLOW_RAMP),1)
$(error OBSERVE20 requires a fixed voltage plateau)
endif
BUILD := build/gd_observe20
TARGET := gd_observe20
CPPFLAGS += -DGD_OBSERVE20
ifeq ($(PLANE_TEST),1)
PLANE_B ?= 8
PLANE_C ?= 8
TARGET := gd_plane_$(PLANE_B)_$(PLANE_C)
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_PLANE_TEST -DGD_KTH_B_AXIS=$(PLANE_B) -DGD_KTH_C_AXIS=$(PLANE_C)
endif
endif
ifeq ($(SLOW_RAMP),1)
BUILD := build/gd_slow_ramp
TARGET := gd_slow_ramp
CPPFLAGS += -DGD_SLOW_RAMP
ifeq ($(RAMP300),1)
BUILD := build/gd_ramp300
TARGET := gd_ramp300
CPPFLAGS += -DGD_RAMP300
endif
endif
endif
endif
ifeq ($(ZERO),1)
BUILD := build/gd_zero
TARGET := gd_zero
CPPFLAGS += -DGD_ZERO
ifeq ($(EDGE),1)
BUILD := build/gd_edge
TARGET := gd_edge
CPPFLAGS += -DGD_EDGE
ifeq ($(EDGE10),1)
BUILD := build/gd_edge10
TARGET := gd_edge10
CPPFLAGS += -DGD_EDGE10
ifeq ($(PHASE_A),1)
BUILD := build/gd_phase_a
TARGET := gd_phase_a
CPPFLAGS += -DGD_PHASE_A
ifeq ($(FULL_A),1)
BUILD := build/gd_full_a
TARGET := gd_full_a
CPPFLAGS += -DGD_FULL_A
endif
endif
endif
endif
endif
endif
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
ifeq ($(ABC_RAW),1)
ifneq ($(TARGET),gd_app)
$(error ABC_RAW requires an isolated App)
endif
TARGET := kth_abc_raw
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_KTH_FAST_RTT -DGD_ABC_RAW -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=8 -DGD_KTH_B_AXIS=8 -DGD_KTH_C_AXIS=8
endif
ifeq ($(ABC_RTT),1)
ifneq ($(TARGET),gd_app)
$(error ABC_RTT requires an isolated App)
endif
TARGET := kth_abc_check
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_KTH_FAST_RTT -DGD_ABC_CHECK -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=8 -DGD_KTH_B_AXIS=8 -DGD_KTH_C_AXIS=8
endif
ifeq ($(KTH_RTT),1)
ifneq ($(TARGET),gd_app)
$(error KTH_RTT requires an isolated App)
endif
BUILD := build/kth_fast
TARGET := kth_fast
CPPFLAGS += -DGD_KTH_FAST_RTT
endif
ifeq ($(KTH_RTT_20K),1)
ifneq ($(TARGET),gd_app)
$(error KTH_RTT is an isolated App only)
endif
BUILD := build/kth_rtt
TARGET := kth_rtt
CPPFLAGS += -DGD_KTH_RTT
NAMES := startup vectors kth_rtt kth kth_bus system_gd32c10x gd32c10x_gpio gd32c10x_rcu gd32c10x_spi gd32c10x_misc SEGGER_RTT SEGGER_RTT_ASM_ARMv7M
endif
ifeq ($(TARGET),gd_app)
CPPFLAGS += -DGD_DYNAMIC_PAIR
endif
ifeq ($(DUAL_BENCH),1)
ifneq ($(TARGET),gd_fit)
$(error DUAL_BENCH requires SCOPE_A=1 SCOPE_200=1 FIT=1)
endif
TARGET := gd_dual_fit
BUILD := build/$(TARGET)
CPPFLAGS := $(filter-out -DGD_FULL_A,$(CPPFLAGS)) -DGD_DYNAMIC_PAIR -DGD_DUAL_BENCH
endif
ifeq ($(ENC_HOLD),1)
ifneq ($(TARGET),gd_dual_fit)
$(error ENC_HOLD requires DUAL_BENCH)
endif
ifeq ($(ENC_60),1)
TARGET := gd_enc60
CPPFLAGS += -DGD_ENC_60
else
TARGET := gd_enc_hold
endif
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_ENC_HOLD
endif
ifeq ($(CONSOLE),1)
ifneq ($(TARGET),gd_app)
$(error CONSOLE cannot be combined with diagnostic builds)
endif
TARGET := gd_console
BUILD := build/$(TARGET)
CPPFLAGS += -DGD_CONSOLE -DGD_FD6288_ONLY -DGD_SHORT_BC -DGD_A2_RUN
CPPFLAGS += -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=6 -DGD_KTH_B_AXIS=6 -DGD_KTH_C_AXIS=8
NAMES += gd_console_ident axis_joint
endif
ifeq ($(OBS_RTT),1)
ifeq ($(CONSOLE),1)
TARGET := gd_console_rtt
BUILD := build/gd_console_rtt
CPPFLAGS += -DC3_RTT_OBS
NAMES += c3_rtt_obs
endif
endif
OBJECTS := $(addprefix $(BUILD)/,$(addsuffix .o,$(NAMES)))
ifeq ($(filter gd_boot kth_rtt,$(TARGET)),)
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
