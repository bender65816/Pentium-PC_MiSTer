# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Standalone Verilator verification harness for et6000_mdram_ctrl + pll_vram.

VERILATOR ?= verilator
ROOT      := ../..
BUILD_DIR := build
BIN       := $(BUILD_DIR)/Vtb_et6k_mdram_wrap
BIN_CL2   := $(BUILD_DIR)_cl2/Vtb_et6k_mdram_wrap

RTL_SRCS  := \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(ROOT)/rtl/pll_vram.v \
	$(ROOT)/rtl/video/et6000_mdram_ctrl.sv \
	tb_et6k_mdram_wrap.sv

.PHONY: all lint build test test-cl2 clean

all: lint test test-cl2

lint:
	$(VERILATOR) --lint-only -Wall $(ROOT)/rtl/pll_vram.v
	$(VERILATOR) --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
		$(ROOT)/rtl/pkg/et6000_pkg.sv $(ROOT)/rtl/video/et6000_mdram_ctrl.sv
	$(VERILATOR) --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -GCAS_LATENCY=2 \
		$(ROOT)/rtl/pkg/et6000_pkg.sv $(ROOT)/rtl/video/et6000_mdram_ctrl.sv

$(BIN): $(RTL_SRCS) tb_et6k_mdram.cpp
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-CFLAGS "-O3 -std=c++17" \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(BUILD_DIR) --top-module tb_et6k_mdram_wrap \
		$(RTL_SRCS) tb_et6k_mdram.cpp -o Vtb_et6k_mdram_wrap

$(BIN_CL2): $(RTL_SRCS) tb_et6k_mdram.cpp
	@mkdir -p $(BUILD_DIR)_cl2
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-CFLAGS "-O3 -std=c++17" \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 -GCAS_LATENCY=2 \
		--Mdir $(BUILD_DIR)_cl2 --top-module tb_et6k_mdram_wrap \
		$(RTL_SRCS) tb_et6k_mdram.cpp -o Vtb_et6k_mdram_wrap

build: $(BIN) $(BIN_CL2)

test: $(BIN)
	./$(BIN)

test-cl2: $(BIN_CL2)
	./$(BIN_CL2)

clean:
	rm -rf $(BUILD_DIR) $(BUILD_DIR)_cl2
