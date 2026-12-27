# dub+special SP-1 Firmware Build System
# Supports:
#   make firmware SMOKE=1
#   make firmware
#   make test
#   make gen-pads
#   make clean

ARM_PREFIX ?= arm-none-eabi-
CC         := $(ARM_PREFIX)gcc
OBJCOPY    := $(ARM_PREFIX)objcopy
SIZE       := $(ARM_PREFIX)size

HOST_CC    ?= cc

BUILD_ARM  := build/arm
ifeq ($(SMOKE),1)
BUILD_ARM  := build/arm-smoke
endif
BUILD_HOST := build/host

LDSCRIPT   := firmware/ld/nrf52840_sp1.ld

ARM_MCU_FLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
ARM_CFLAGS := $(ARM_MCU_FLAGS) -std=c11 -O2 -g3 -MMD -MP \
	-ffile-prefix-map=$(CURDIR)=. \
	-ffunction-sections -fdata-sections -fno-common -fsingle-precision-constant \
	-fno-tree-loop-distribute-patterns -fno-math-errno -fno-trapping-math \
	-Wall -Wextra -Werror \
	-Ifirmware -Ifirmware/bsp -Ifirmware/hal -Ifirmware/dsp -Ifirmware/ui -Ifirmware/modes -Ifirmware/app

ARM_LDFLAGS := $(ARM_MCU_FLAGS) -T$(LDSCRIPT) \
	-Wl,--gc-sections -Wl,-Map=$(BUILD_ARM)/dub_special.map,--cref \
	--specs=nano.specs -Wl,--start-group -lm -lc_nano -lgcc -Wl,--end-group

BSP_SRCS   := firmware/bsp/startup_nrf52840.c firmware/bsp/bsp_sp1.c
HAL_SRCS   := $(sort $(wildcard firmware/hal/*.c))
DSP_SRCS   := $(sort $(wildcard firmware/dsp/*.c))
UI_SRCS    := $(sort $(wildcard firmware/ui/*.c))
MODES_SRCS := $(sort $(wildcard firmware/modes/*.c))
ALL_APP_SRCS := $(sort $(wildcard firmware/app/*.c))
MAIN_APP_SRCS := $(filter-out firmware/app/smoke_main.c,$(ALL_APP_SRCS))

ifdef CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB
ARM_CFLAGS += -DCONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB=1
ARM_DSP_SRCS := $(DSP_SRCS)
else
ARM_DSP_SRCS := $(filter-out firmware/dsp/reverb_modal_spring.c,$(DSP_SRCS))
endif

ifeq ($(SMOKE),1)
FW_SRCS := $(BSP_SRCS) $(HAL_SRCS) firmware/app/smoke_main.c
ARM_CFLAGS += -DDUBSPECIAL_SMOKE=1
else
ifeq ($(strip $(MAIN_APP_SRCS)),)
FW_SRCS := $(BSP_SRCS) $(HAL_SRCS) $(ARM_DSP_SRCS) $(UI_SRCS) $(MODES_SRCS) firmware/app/smoke_main.c
else
FW_SRCS := $(BSP_SRCS) $(HAL_SRCS) $(ARM_DSP_SRCS) $(UI_SRCS) $(MODES_SRCS) $(MAIN_APP_SRCS)
endif
endif

ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI
ARM_CFLAGS += -DCONFIG_DUBSPECIAL_CYBT_BLE_MIDI=1
endif

FW_OBJS := $(patsubst %.c,$(BUILD_ARM)/%.o,$(FW_SRCS))
FW_DEPS := $(FW_OBJS:.o=.d)

ELF := $(BUILD_ARM)/dub_special.elf
BIN := $(BUILD_ARM)/dub_special.bin
HEX := $(BUILD_ARM)/dub_special.hex
MAP := $(BUILD_ARM)/dub_special.map

SANITIZE ?= 1
HOST_SAN_FLAGS :=
ifeq ($(SANITIZE),1)
HOST_SAN_FLAGS := -fsanitize=address,undefined -fno-omit-frame-pointer
endif

HOST_CFLAGS := -std=c11 -O2 -g -DDUBSPECIAL_HOST_TEST=1 \
	-Wall -Wextra -Werror $(HOST_SAN_FLAGS) \
	-Ifirmware -Ifirmware/bsp -Ifirmware/hal -Ifirmware/dsp -Ifirmware/ui -Ifirmware/modes -Ifirmware/app -Itests

HOST_LIB_SRCS := firmware/bsp/bsp_sp1.c $(HAL_SRCS) $(DSP_SRCS) $(UI_SRCS) $(MODES_SRCS) $(sort $(wildcard tests/hal_host_sim.c))
HOST_LIB_OBJS := $(patsubst %.c,$(BUILD_HOST)/%.o,$(HOST_LIB_SRCS))
TEST_SRCS     := $(filter-out tests/hal_host_sim.c,$(sort $(wildcard tests/*.c)))
TEST_BINS     := $(patsubst tests/%.c,$(BUILD_HOST)/%,$(TEST_SRCS))

.PHONY: all firmware test gen-pads clean

all: firmware

firmware: $(ELF) $(BIN) $(HEX)
	$(SIZE) $(ELF)
	python3 tools/verify_resources.py --elf $(ELF) --bin $(BIN) --map $(MAP) $(if $(filter 1,$(SMOKE)),,--require-production --require-nm)

$(BUILD_ARM)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(ARM_CFLAGS) -c $< -o $@

$(ELF): $(FW_OBJS) $(LDSCRIPT)
	@mkdir -p $(dir $@)
	$(CC) $(FW_OBJS) $(ARM_LDFLAGS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

-include $(FW_DEPS)

$(BUILD_HOST)/%.o: %.c
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) -c $< -o $@

$(BUILD_HOST)/%: tests/%.c $(HOST_LIB_OBJS)
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) $< $(HOST_LIB_OBJS) -lm -o $@

test: $(HOST_LIB_OBJS) $(TEST_BINS)
	@if [ -z "$(TEST_BINS)" ]; then \
		echo "Host BSP/HAL library compiled cleanly (no tests/*.c present yet)."; \
	else \
		for t in $(TEST_BINS); do \
			echo "Running $$t..."; \
			$$t || exit 1; \
		done; \
	fi

gen-pads:
	@if [ -f tools/gen_pad_rom.py ]; then \
		python3 tools/gen_pad_rom.py; \
	else \
		echo "tools/gen_pad_rom.py not yet present."; \
	fi

clean:
	rm -rf build
