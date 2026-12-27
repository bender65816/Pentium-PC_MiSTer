# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Standalone Verilator real-BIOS + P55C full-stack verification Makefile for
# Tseng Labs ET6000 PCI (100C:3208), CLKDAC, Scanout, Sprite, and ACL 2D Engine.

VERILATOR ?= verilator
AS        ?= as
LD        ?= ld
OBJCOPY   ?= objcopy

ROOT      := ../..
BUILD     := build

RTL_SRCS := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(ROOT)/rtl/cpu/cpu_p55c_pkg.sv \
	$(ROOT)/rtl/cpu/p55c_btb.sv \
	$(ROOT)/rtl/cpu/p55c_tlb_ptw.sv \
	$(ROOT)/rtl/cpu/p55c_l1i.sv \
	$(ROOT)/rtl/cpu/p55c_l1d.sv \
	$(ROOT)/rtl/cpu/p55c_alu.sv \
	$(ROOT)/rtl/cpu/p55c_muldiv.sv \
	$(ROOT)/rtl/cpu/p55c_decode.sv \
	$(ROOT)/rtl/cpu/p55c_urom.sv \
	$(ROOT)/rtl/cpu/p55c_sys_exec.sv \
	$(ROOT)/rtl/cpu/p55c_core.sv \
	$(ROOT)/rtl/video/et6000_00_pkg.sv \
	$(ROOT)/rtl/video/et6000_bios_rom.sv \
	$(ROOT)/rtl/video/et6000_vga_dac.sv \
	$(ROOT)/rtl/video/et6000_scanout.sv \
	$(ROOT)/rtl/video/et6000_acl.sv \
	$(ROOT)/rtl/video/et6000_top.sv \
	tb_et6000_wrap.sv

VFLAGS := --cc --exe --build -j 0 -O3 \
	-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME

.PHONY: all run test-et6k bios build-sim clean

all: run

test-et6k: run

$(BUILD)/sys_bios_test.bin: sys_bios_test.S sys_bios_test.ld
	@mkdir -p $(BUILD)
	$(AS) --32 -o $(BUILD)/sys_bios_test.o sys_bios_test.S
	$(LD) -m elf_i386 -T sys_bios_test.ld -o $(BUILD)/sys_bios_test.elf $(BUILD)/sys_bios_test.o
	$(OBJCOPY) -O binary --pad-to=0x10000 --gap-fill=0x90 $(BUILD)/sys_bios_test.elf $@

bios: $(BUILD)/sys_bios_test.bin

$(BUILD)/Vtb_et6000: $(RTL_SRCS) tb_et6000.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) $(VFLAGS) --Mdir $(BUILD) --top-module tb_et6000_wrap \
		$(RTL_SRCS) tb_et6000.cpp -o Vtb_et6000

build-sim: bios $(BUILD)/Vtb_et6000

run: build-sim
	@mkdir -p /tmp/et6000_shots
	./$(BUILD)/Vtb_et6000 $(BUILD)/sys_bios_test.bin

clean:
	rm -rf $(BUILD)
