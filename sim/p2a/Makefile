# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Track P2A fused P55C + 80-bit x87 FPU / 64-bit MMX + 256 KB L2 simulation Makefile.

VERILATOR ?= verilator
CC        ?= gcc
AS        ?= as
LD        ?= ld
OBJCOPY   ?= objcopy

RTL_DIR := ../../rtl
OBJ     := obj_dir

RTL_SRCS := \
	$(RTL_DIR)/pkg/ddr3_map_pkg.sv \
	$(RTL_DIR)/pkg/p55c_fpu_mmx_pkg.sv \
	$(RTL_DIR)/pkg/host_bus_pkg.sv \
	$(RTL_DIR)/cpu/cpu_p55c_pkg.sv \
	$(RTL_DIR)/cpu/p55c_btb.sv \
	$(RTL_DIR)/cpu/p55c_tlb_ptw.sv \
	$(RTL_DIR)/cpu/p55c_l1i.sv \
	$(RTL_DIR)/cpu/p55c_l1d.sv \
	$(RTL_DIR)/cpu/p55c_alu.sv \
	$(RTL_DIR)/cpu/p55c_muldiv.sv \
	$(RTL_DIR)/cpu/p55c_decode.sv \
	$(RTL_DIR)/cpu/p55c_urom.sv \
	$(RTL_DIR)/cpu/p55c_sys_exec.sv \
	$(RTL_DIR)/cpu/p55c_core.sv \
	$(RTL_DIR)/fpu/fpu_00_pkg.sv \
	$(RTL_DIR)/fpu/fpu_regfile.sv \
	$(RTL_DIR)/fpu/fpu_round.sv \
	$(RTL_DIR)/fpu/fpu_addsub.sv \
	$(RTL_DIR)/fpu/fpu_mul64.sv \
	$(RTL_DIR)/fpu/fpu_divsqrt.sv \
	$(RTL_DIR)/fpu/fpu_trans_rom.sv \
	$(RTL_DIR)/fpu/fpu_trans_ucode.sv \
	$(RTL_DIR)/fpu/fpu_trans.sv \
	$(RTL_DIR)/fpu/mmx_alu.sv \
	$(RTL_DIR)/fpu/p55c_fpu_mmx.sv \
	$(RTL_DIR)/cache/l2_cache.sv \
	tb_p2a_subsys.sv

VFLAGS_EXTRA ?=
VFLAGS := --cc --exe --build -j 0 -O3 -Wall \
	-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
	$(VFLAGS_EXTRA) \
	--top-module tb_p2a_subsys

CFLAGS_X86   := -m32 -march=pentium-mmx -O2 -ffreestanding -fno-pic -fno-pie -fno-stack-protector -Wall -Wextra
DHRY_CFLAGS  := $(CFLAGS_X86) -fno-inline

.PHONY: all test clean

all: $(OBJ)/Vtb_p2a_subsys p1a_reg.bin torture_x86.bin test_x87_mmx.bin dhrystone.bin

$(OBJ)/Vtb_p2a_subsys: $(RTL_SRCS) tb_p2a_subsys.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_p2a_subsys.cpp

p1a_reg.o: ../p1a/test_p55c.S
	$(AS) --32 -o $@ $<

p1a_reg.elf: p1a_reg.o rom_bios.ld
	$(LD) -m elf_i386 -T rom_bios.ld --build-id=none -o $@ $<

p1a_reg.bin: p1a_reg.elf
	$(OBJCOPY) -O binary $< $@

torture_x86.o: torture_x86.S
	$(AS) --32 -o $@ $<

torture_x86.elf: torture_x86.o rom_bios.ld
	$(LD) -m elf_i386 -T rom_bios.ld --build-id=none -o $@ $<

torture_x86.bin: torture_x86.elf
	$(OBJCOPY) -O binary $< $@

crt0_p2a.o: crt0_p2a.S
	$(AS) --32 -o $@ $<

test_x87_mmx.o: test_x87_mmx.c
	$(CC) $(CFLAGS_X86) -c -o $@ $<

test_x87_mmx.elf: crt0_p2a.o test_x87_mmx.o c_bios.ld
	$(LD) -m elf_i386 -T c_bios.ld --build-id=none -o $@ crt0_p2a.o test_x87_mmx.o

test_x87_mmx.bin: test_x87_mmx.elf
	$(OBJCOPY) -O binary -R .bss $< $@

dhry_1.o: dhry_1.c dhry.h
	$(CC) $(DHRY_CFLAGS) -c -o $@ $<

dhry_2.o: dhry_2.c dhry.h
	$(CC) $(DHRY_CFLAGS) -c -o $@ $<

dhrystone.elf: crt0_p2a.o dhry_1.o dhry_2.o c_bios.ld
	$(LD) -m elf_i386 -T c_bios.ld --build-id=none -o $@ crt0_p2a.o dhry_1.o dhry_2.o

dhrystone.bin: dhrystone.elf
	$(OBJCOPY) -O binary -R .bss $< $@

test: all
	./$(OBJ)/Vtb_p2a_subsys p1a_reg.bin
	./$(OBJ)/Vtb_p2a_subsys torture_x86.bin
	./$(OBJ)/Vtb_p2a_subsys test_x87_mmx.bin
	./$(OBJ)/Vtb_p2a_subsys dhrystone.bin

clean:
	rm -rf $(OBJ) *.o *.elf *.bin
