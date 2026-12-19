# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Track P1E Verilator visual verification harness for Matrox MGA-2064W + TI TVP3026.

P1E_BUILD := build/p1e
P1E_SRCS  := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/video/mga2064w_00_pkg.sv \
	$(ROOT)/rtl/video/mga2064w_vga_dac.sv \
	$(ROOT)/rtl/video/mga2064w_scanout.sv \
	$(ROOT)/rtl/video/mga2064w_storm.sv \
	$(ROOT)/rtl/video/mga2064w_top.sv \
	p1e/tb_matrox_wrap.sv

.PHONY: test-p1e

test-p1e:
	@mkdir -p $(P1E_BUILD) /tmp/pentium_shots
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--Mdir $(P1E_BUILD) --top-module tb_matrox_wrap \
		$(P1E_SRCS) p1e/tb_matrox.cpp -o Vtb_matrox
	./$(P1E_BUILD)/Vtb_matrox
