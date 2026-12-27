# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Track P1C (Intel 430TX + PIIX4) Verilator simulation rules.

P1C_BUILD     := build/p1c
P1C_BIN       := $(P1C_BUILD)/Vtb_chipset_wrap
P1C_DOS_BUILD := build/p1c_dos
P1C_DOS_BIN   := $(P1C_DOS_BUILD)/Vtb_chipset_wrap

P1C_SV := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/chipset/seabios_bios_rom.sv \
	$(ROOT)/rtl/chipset/chipset_bios_flash.sv \
	$(ROOT)/rtl/chipset/piix4_pic_pit.sv \
	$(ROOT)/rtl/chipset/piix4_dma_8237.sv \
	$(ROOT)/rtl/chipset/piix4_rtc_spd.sv \
	$(ROOT)/rtl/chipset/piix4_acpi_smb.sv \
	$(ROOT)/rtl/chipset/piix4_ide_bm.sv \
	$(ROOT)/rtl/chipset/chipset_430tx_piix4.sv \
	p1c/tb_chipset_wrap.sv

.PHONY: test-p1c test-p1c-dos

$(P1C_BIN): $(P1C_SV) p1c/tb_chipset.cpp
	@mkdir -p $(P1C_BUILD)
	$(VERILATOR) --cc --exe --build -j 0 \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-Mdir $(P1C_BUILD) --top-module tb_chipset_wrap \
		$(P1C_SV) p1c/tb_chipset.cpp

$(P1C_DOS_BIN): $(P1C_SV) p1c/tb_chipset.cpp
	@mkdir -p $(P1C_DOS_BUILD)
	$(VERILATOR) --cc --exe --build -j 0 \
		-GDOS_ULTIMATE=1 -CFLAGS "-DDOS_ULTIMATE=1" \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		-Mdir $(P1C_DOS_BUILD) --top-module tb_chipset_wrap \
		$(P1C_SV) p1c/tb_chipset.cpp

test-p1c-dos: $(P1C_DOS_BIN)
	./$(P1C_DOS_BIN)

test-p1c: $(P1C_BIN) $(P1C_DOS_BIN)
	./$(P1C_BIN)
	./$(P1C_DOS_BIN)
