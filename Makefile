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

# Compile-time reproducible firmware build identity (zero local paths embedded)
SP1_FW_VER_MAJOR ?= 0
SP1_FW_VER_MINOR ?= 9
SP1_FW_VER_PATCH ?= 0
SP1_GIT_SHA      ?= $(shell git rev-parse --short=8 HEAD 2>/dev/null || echo unknown0)
SP1_GIT_DIRTY    ?= $(shell git status --porcelain -- firmware/ Makefile 2>/dev/null | grep -q . && echo 1 || echo 0)
ifdef SOURCE_DATE_EPOCH
SP1_BUILD_EPOCH  := $(SOURCE_DATE_EPOCH)
else
SP1_BUILD_EPOCH  ?= $(shell git log -1 --format=%ct 2>/dev/null || date -u +%s)
endif
SP1_BUILD_DEFS := \
	-DSP1_FW_VER_MAJOR=$(SP1_FW_VER_MAJOR)U \
	-DSP1_FW_VER_MINOR=$(SP1_FW_VER_MINOR)U \
	-DSP1_FW_VER_PATCH=$(SP1_FW_VER_PATCH)U \
	-DSP1_GIT_SHA_STR=\"$(SP1_GIT_SHA)\" \
	-DSP1_GIT_DIRTY=$(SP1_GIT_DIRTY)U \
	-DSP1_BUILD_EPOCH=$(SP1_BUILD_EPOCH)UL

ARM_MCU_FLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
ARM_CFLAGS := $(ARM_MCU_FLAGS) -std=c11 -O2 -g3 -MMD -MP \
	-ffile-prefix-map=$(CURDIR)=. \
	-ffunction-sections -fdata-sections -fno-common -fsingle-precision-constant \
	-fno-tree-loop-distribute-patterns -fno-math-errno -fno-trapping-math \
	-Wall -Wextra -Werror $(SP1_BUILD_DEFS) \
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
	-Wall -Wextra -Werror $(HOST_SAN_FLAGS) $(SP1_BUILD_DEFS) \
	-Ifirmware -Ifirmware/bsp -Ifirmware/hal -Ifirmware/dsp -Ifirmware/ui -Ifirmware/modes -Ifirmware/app -Itests

HOST_LIB_SRCS := firmware/bsp/bsp_sp1.c $(HAL_SRCS) $(DSP_SRCS) $(UI_SRCS) $(MODES_SRCS) $(sort $(wildcard tests/hal_host_sim.c))
HOST_LIB_OBJS := $(patsubst %.c,$(BUILD_HOST)/%.o,$(HOST_LIB_SRCS))
TEST_SRCS     := $(filter-out tests/hal_host_sim.c,$(sort $(wildcard tests/*.c)))
TEST_BINS     := $(patsubst tests/%.c,$(BUILD_HOST)/%,$(TEST_SRCS))

.PHONY: all firmware test gen-pads emu-wasm test-emu clean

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

WASM_CLANG ?= clang
WASM_LD    ?= wasm-ld
WASM_FLAGS := --target=wasm32 -std=c11 -O3 -nostdlib -Wall -Wextra -Werror -ffreestanding -fno-builtin
EMU_DIR    := emu
BUILD_EMU  := build/emu
EMU_CORE   := $(EMU_DIR)/cm4_core.c $(EMU_DIR)/nrf52840_soc.c $(EMU_DIR)/sp1_board.c
EMU_WASM_OBJS := $(BUILD_EMU)/cm4_core.wasm.o $(BUILD_EMU)/nrf52840_soc.wasm.o $(BUILD_EMU)/sp1_board.wasm.o $(BUILD_EMU)/sp1_emu_wasm.wasm.o

$(BUILD_EMU)/%.wasm.o: $(EMU_DIR)/%.c $(EMU_DIR)/cm4_core.h $(EMU_DIR)/nrf52840_soc.h $(EMU_DIR)/sp1_board.h
	@mkdir -p $(dir $@)
	$(WASM_CLANG) $(WASM_FLAGS) -c $< -o $@

emu-wasm: $(EMU_WASM_OBJS)
	$(WASM_LD) --no-entry --export-dynamic --gc-sections -O3 --initial-memory=4194304 --max-memory=8388608 $(EMU_WASM_OBJS) -o $(BUILD_EMU)/sp1-emu.wasm
	@ls -lh $(BUILD_EMU)/sp1-emu.wasm

test-emu: $(EMU_CORE) $(EMU_DIR)/sp1_emu_cli.c $(EMU_DIR)/cm4_core.h $(EMU_DIR)/nrf52840_soc.h $(EMU_DIR)/sp1_board.h $(EMU_DIR)/demo_mp3_44k1.h
	@mkdir -p $(BUILD_HOST)
	$(HOST_CC) -std=c11 -O3 -Wall -Wextra -Werror $(EMU_CORE) $(EMU_DIR)/sp1_emu_cli.c -lm -o $(BUILD_HOST)/sp1_emu_cli
	./$(BUILD_HOST)/sp1_emu_cli $(BIN) $(BUILD_HOST)/emu_m1_siren.wav

clean:
	rm -rf build
