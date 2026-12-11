# Host simulator for the uMyo BLE path. Builds three variants of the same simulator:
#   strict  - working tree, urf_lib options from ../ble_flags.mk (what gets flashed)
#   legacy  - working tree, urf_lib defaults (original link layer) - A/B for the LL changes
#   v311    - v3.1.1 baseline: superproject HEAD main.c + urf_lib 6cb5e9c, extracted with git
#   ungated - strict, but flash writes don't wait for a radio-quiet moment (A/B for the flash gating)
#
#   make            build all three          make run       all scenarios, 5 seeds, strict
#   make ab         every scenario on all three variants
# Requires clang (Xcode command line tools) and git. Built with ASan + UBSan.

FW      := ..
ROOT    := ../..
URF     := $(ROOT)/urf_lib
SDK     := $(URF)/nrf_usdk52
B       := build
V311_REF ?= HEAD
V311_URF ?= 6cb5e9c

include $(FW)/ble_flags.mk

CC      := clang
SAN     ?= -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer
# -fshort-enums / -funsigned-char: same struct layouts and char semantics as arm-none-eabi-gcc
CFLAGS  := -std=gnu11 -g -O1 $(SAN) -fshort-enums -funsigned-char -DNRF52 -DNRF52832_XXAA \
           -Wall -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-function \
           -Wno-pointer-sign -Wno-int-conversion -Wno-incompatible-pointer-types -Wno-missing-braces \
           -Wno-unused-value -Wno-sometimes-uninitialized -Wno-parentheses-equality -Wno-tautological-compare \
           -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Wno-implicit-function-declaration \
           -Wno-comment -Wno-misleading-indentation -Wno-shift-negative-value -Wno-constant-conversion \
           -Wno-unused-label -Wno-incompatible-pointer-types-discards-qualifiers -Wno-strict-prototypes \
           -Wno-deprecated-non-prototype -Wno-unknown-pragmas -Wno-array-bounds
LDFLAGS := $(SAN) -lm

SIM_SRC := sim_main.c central.c sim_hw.c sim_periph.c sim_storage.c
SIM_HDR := sim.h central.h mock/nrf.h mock/core_cm4.h $(FW)/uf1_s2p.h $(FW)/persistent_storage.c $(FW)/persistent_storage.h

# variant: name, firmware dir, urf_lib dir, extra flags
define variant
$(B)/umyo_sim_$(1): $(SIM_SRC) fw_glue.c $(SIM_HDR) $(2)/main.c $(wildcard $(3)/*.c $(3)/*.h $(2)/*.h) | $(B)
	$(CC) $(CFLAGS) $(4) -Imock -I. -I$(2) -I$(3) -I$(SDK)/device -I$(SDK) -I$(FW) \
	  -DFW_MAIN_C='"$(abspath $(2))/main.c"' -DFW_STORAGE_C='"$(abspath $(FW))/persistent_storage.c"' \
	  $(SIM_SRC) fw_glue.c $(3)/urf_ble_peripheral.c $(3)/urf_ble_att_process.c \
	  -o $$@ $(LDFLAGS)
endef

all: $(B)/umyo_sim_strict $(B)/umyo_sim_legacy $(B)/umyo_sim_v311 $(B)/umyo_sim_ungated

$(eval $(call variant,strict,$(FW),$(URF),$(URF_BLE_FLAGS)))
$(eval $(call variant,legacy,$(FW),$(URF),))
$(eval $(call variant,ungated,$(FW),$(URF),$(URF_BLE_FLAGS) -DUMYO_FLASH_UNGATED))
$(eval $(call variant,v311,$(B)/v311/uMyo_fw_v3_1,$(B)/v311/urf_lib,))

$(B):
	mkdir -p $(B)

# v3.1.1 sources straight from git (never the working tree)
$(B)/v311/uMyo_fw_v3_1/main.c: tools/make_v311_main.py | $(B)
	rm -rf $(B)/v311 && mkdir -p $(B)/v311/uMyo_fw_v3_1 $(B)/v311/urf_lib
	git -C $(ROOT) archive $(V311_REF) uMyo_fw_v3_1 | tar -x -C $(B)/v311
	git -C $(URF) archive $(V311_URF) | tar -x -C $(B)/v311/urf_lib
	mv $(B)/v311/uMyo_fw_v3_1/main.c $(B)/v311/uMyo_fw_v3_1/main_orig.c
	python3 tools/make_v311_main.py $(B)/v311/uMyo_fw_v3_1/main_orig.c $@

run: $(B)/umyo_sim_strict
	./$(B)/umyo_sim_strict -s all -n 5

ab: all
	@for v in strict legacy v311 ungated; do echo "=================== $$v"; ./$(B)/umyo_sim_$$v -s all -n 3 | tail -n +1 | grep -E "seed|run\(s\)"; done

clean:
	rm -rf $(B)

.PHONY: all run ab clean
