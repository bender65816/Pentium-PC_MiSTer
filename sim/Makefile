# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Top-level Verilator lint, firmware, and per-track simulation harness Makefile.

VERILATOR   ?= verilator
VLINT_FLAGS := --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME

ROOT := ..

PKG_SRCS := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/pkg/aud_sdram_pkg.sv

RTL_SRCS := \
	$(ROOT)/rtl/pll_sys.v \
	$(ROOT)/rtl/pll_aud.v \
	$(ROOT)/rtl/pll_vga.v \
	$(ROOT)/rtl/pll_vram.v \
	$(wildcard $(ROOT)/rtl/cpu/*.sv) \
	$(wildcard $(ROOT)/rtl/cache/*.sv) \
	$(wildcard $(ROOT)/rtl/fpu/*.sv) \
	$(wildcard $(ROOT)/rtl/chipset/*.sv) \
	$(wildcard $(ROOT)/rtl/isa/*.sv) \
	$(wildcard $(ROOT)/rtl/video/*.sv) \
	$(wildcard $(ROOT)/rtl/audio/*.sv) \
	$(wildcard $(ROOT)/rtl/net/*.sv) \
	$(ROOT)/rtl/pentium_pc_top.sv

.PHONY: all lint lint-units fw clean

all: lint fw

lint: lint-units
	$(VERILATOR) $(VLINT_FLAGS) --top-module cpu_pll_reconfig $(ROOT)/rtl/cpu_pll_reconfig.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module pentium_pc_top $(PKG_SRCS) $(RTL_SRCS)
	$(VERILATOR) $(VLINT_FLAGS) -GENABLE_AWE32=0 -GENABLE_GUS=1 --top-module pentium_pc_top $(PKG_SRCS) $(RTL_SRCS)
	$(VERILATOR) $(VLINT_FLAGS) -GENABLE_AWE32=0 -GENABLE_GUS=0 -GENABLE_ET6000=1 --top-module pentium_pc_top $(PKG_SRCS) $(RTL_SRCS)
	$(VERILATOR) $(VLINT_FLAGS) --top-module tb_pentium_full_wrap $(PKG_SRCS) $(filter-out $(ROOT)/rtl/pll_%.v,$(RTL_SRCS)) tb_pentium_full_wrap.sv
	$(VERILATOR) $(VLINT_FLAGS) -GENABLE_AWE32=0 -GENABLE_GUS=1 --top-module tb_pentium_full_wrap $(PKG_SRCS) $(filter-out $(ROOT)/rtl/pll_%.v,$(RTL_SRCS)) tb_pentium_full_wrap.sv
	$(VERILATOR) $(VLINT_FLAGS) -GENABLE_AWE32=0 -GENABLE_GUS=0 -GENABLE_ET6000=1 --top-module tb_pentium_full_wrap $(PKG_SRCS) $(filter-out $(ROOT)/rtl/pll_%.v,$(RTL_SRCS)) tb_pentium_full_wrap.sv

lint-units:
	$(VERILATOR) $(VLINT_FLAGS) --top-module p1a_syn_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv $(ROOT)/rtl/pkg/host_bus_pkg.sv \
		$(wildcard $(ROOT)/rtl/cpu/*.sv) $(wildcard $(ROOT)/rtl/cache/*.sv) \
		$(ROOT)/quartus_unit/p1a_syn/p1a_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) -GDOS_ULTIMATE=1 --top-module p1a_syn_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv $(ROOT)/rtl/pkg/host_bus_pkg.sv \
		$(wildcard $(ROOT)/rtl/cpu/*.sv) $(wildcard $(ROOT)/rtl/cache/*.sv) \
		$(ROOT)/quartus_unit/p1a_syn/p1a_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module p1b_syn_top \
		$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv $(wildcard $(ROOT)/rtl/fpu/*.sv) \
		$(ROOT)/quartus_unit/p1b_syn/p1b_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) -GDOS_ULTIMATE=1 --top-module p1b_syn_top \
		$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv $(wildcard $(ROOT)/rtl/fpu/*.sv) \
		$(ROOT)/quartus_unit/p1b_syn/p1b_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module p1c_syn_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/host_bus_pkg.sv \
		$(ROOT)/rtl/pkg/pci_pkg.sv $(ROOT)/rtl/pkg/et6000_pkg.sv $(ROOT)/rtl/pkg/isa_pkg.sv \
		$(wildcard $(ROOT)/rtl/chipset/*.sv) \
		$(ROOT)/quartus_unit/p1c_syn/p1c_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) -GDOS_ULTIMATE=1 --top-module p1c_syn_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/host_bus_pkg.sv \
		$(ROOT)/rtl/pkg/pci_pkg.sv $(ROOT)/rtl/pkg/et6000_pkg.sv $(ROOT)/rtl/pkg/isa_pkg.sv \
		$(wildcard $(ROOT)/rtl/chipset/*.sv) \
		$(ROOT)/quartus_unit/p1c_syn/p1c_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module p1d_syn_top \
		$(ROOT)/rtl/pkg/isa_pkg.sv $(wildcard $(ROOT)/rtl/isa/*.sv) \
		$(ROOT)/quartus_unit/p1d_syn/p1d_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module p1e_syn_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/pci_pkg.sv $(ROOT)/rtl/pkg/et6000_pkg.sv $(ROOT)/rtl/pkg/isa_pkg.sv \
		$(wildcard $(ROOT)/rtl/video/*.sv) \
		$(ROOT)/quartus_unit/p1e_syn/p1e_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module et6k_syn_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/pci_pkg.sv $(ROOT)/rtl/pkg/et6000_pkg.sv $(ROOT)/rtl/pkg/isa_pkg.sv \
		$(wildcard $(ROOT)/rtl/video/et6000_*.sv) \
		$(ROOT)/quartus_unit/et6k_syn/et6k_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module p1f_syn_top \
		$(ROOT)/rtl/pkg/isa_pkg.sv $(ROOT)/rtl/pkg/aud_sdram_pkg.sv \
		$(ROOT)/rtl/isa/sio_fifo_m10k.sv $(wildcard $(ROOT)/rtl/audio/*.sv) \
		$(ROOT)/quartus_unit/p1f_syn/p1f_syn_top.sv
	$(VERILATOR) $(VLINT_FLAGS) --top-module p2a_sta_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv $(ROOT)/rtl/pkg/host_bus_pkg.sv \
		$(wildcard $(ROOT)/rtl/cpu/*.sv) $(wildcard $(ROOT)/rtl/fpu/*.sv) $(wildcard $(ROOT)/rtl/cache/*.sv) \
		$(ROOT)/quartus_unit/p2a_sta/p2a_sta_top.sv
	$(VERILATOR) $(VLINT_FLAGS) -GDOS_ULTIMATE=1 --top-module p2a_sta_top \
		$(ROOT)/rtl/pkg/ddr3_map_pkg.sv $(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv $(ROOT)/rtl/pkg/host_bus_pkg.sv \
		$(wildcard $(ROOT)/rtl/cpu/*.sv) $(wildcard $(ROOT)/rtl/fpu/*.sv) $(wildcard $(ROOT)/rtl/cache/*.sv) \
		$(ROOT)/quartus_unit/p2a_sta/p2a_sta_top.sv

fw:
	$(MAKE) -C $(ROOT)/fw

clean:
	rm -rf build
	-$(MAKE) -C p1a clean
	-$(MAKE) -C p2a clean

# Per-track simulation Makefiles (added by Wave 1 & Wave 2 tracks)
-include p1a/track.mk
-include p1b/track.mk
-include p1c/track.mk
-include p1d/track.mk
-include p1e/track.mk
-include p1f/track.mk
-include p2a/track.mk
-include p2b/track.mk

# Wave 3 full-system end-to-end Verilator bring-up target (P55C + x87/MMX + 256 KB L2 + SoC)
FULL_BUILD := build/full
FULL_BIN   := $(FULL_BUILD)/Vtb_pentium_full_wrap
FULL_SV    := $(PKG_SRCS) $(filter-out $(ROOT)/rtl/pll_%.v,$(RTL_SRCS)) tb_pentium_full_wrap.sv

FULL_ARCH       ?= native
FULL_ET6K_BUILD := build/full_et6000
FULL_ET6K_BIN   := $(FULL_ET6K_BUILD)/Vtb_pentium_full_wrap

.PHONY: build-full test-full build-full-et6000 test-full-et6000

$(FULL_BIN): $(FULL_SV) tb_pentium_full.cpp
	@mkdir -p $(FULL_BUILD) /tmp/pentium_shots
	$(VERILATOR) --cc --exe --build -j 0 -O3 --threads 4 \
		-CFLAGS "-O3 -march=$(FULL_ARCH) -std=c++17" \
		-MAKEFLAGS 'OPT_FAST="-O3 -march=$(FULL_ARCH)" OPT_SLOW="-O2"' \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(FULL_BUILD) --top-module tb_pentium_full_wrap \
		$(FULL_SV) tb_pentium_full.cpp

$(FULL_ET6K_BIN): $(FULL_SV) tb_pentium_full.cpp
	@mkdir -p $(FULL_ET6K_BUILD) /tmp/pentium_shots
	$(VERILATOR) --cc --exe --build -j 0 -O3 --threads 4 \
		-GENABLE_AWE32=0 -GENABLE_GUS=0 -GENABLE_ET6000=1 \
		-CFLAGS "-O3 -march=$(FULL_ARCH) -std=c++17 -DPENTIUM_VIDEO_ET6000=1" \
		-MAKEFLAGS 'OPT_FAST="-O3 -march=$(FULL_ARCH)" OPT_SLOW="-O2"' \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(FULL_ET6K_BUILD) --top-module tb_pentium_full_wrap \
		$(FULL_SV) tb_pentium_full.cpp

build-full: $(FULL_BIN)

test-full: $(FULL_BIN)
	@mkdir -p /tmp/pentium_shots
	./$(FULL_BIN) $(FULL_ARGS)

build-full-et6000: $(FULL_ET6K_BIN)

test-full-et6000: $(FULL_ET6K_BIN)
	@mkdir -p /tmp/pentium_shots
	./$(FULL_ET6K_BIN) $(FULL_ARGS)
