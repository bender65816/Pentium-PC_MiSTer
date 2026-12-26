# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Track P1A Verilator simulation & bare-metal x86 ROM test Makefile.

VERILATOR ?= verilator
AS        ?= as
LD        ?= ld
OBJCOPY   ?= objcopy
CXX       ?= g++

ROOT    := ../..
OBJ     := obj_dir
OBJ_DOS := obj_dir_dos

RTL_SRCS := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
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
	$(ROOT)/rtl/cache/l2_cache.sv \
	tb_p55c_int.sv

VFLAGS_EXTRA ?=
VFLAGS := --cc --exe --build -j 0 -O3 -Wall \
	-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
	$(VFLAGS_EXTRA) \
	--top-module tb_p55c_int

.PHONY: all test test-std test-dos rom clean

all: test

rom: test_p55c.bin

test_p55c.o: test_p55c.S
	$(AS) --32 -o $@ $<

test_p55c.elf: test_p55c.o test_p55c.ld
	$(LD) -m elf_i386 -T test_p55c.ld -o $@ $<

test_p55c.bin: test_p55c.elf
	$(OBJCOPY) -O binary $< $@

$(OBJ)/Vtb_p55c_int: $(RTL_SRCS) tb_p55c_int.cpp
	$(VERILATOR) $(VFLAGS) --Mdir $(OBJ) $(RTL_SRCS) tb_p55c_int.cpp

$(OBJ_DOS)/Vtb_p55c_int: $(RTL_SRCS) tb_p55c_int.cpp
	$(VERILATOR) $(VFLAGS) -GDOS_ULTIMATE=1 --Mdir $(OBJ_DOS) $(RTL_SRCS) tb_p55c_int.cpp

test-std: $(OBJ)/Vtb_p55c_int test_p55c.bin
	./$(OBJ)/Vtb_p55c_int test_p55c.bin

test-dos: $(OBJ_DOS)/Vtb_p55c_int test_p55c.bin
	./$(OBJ_DOS)/Vtb_p55c_int test_p55c.bin

test: test-std test-dos

clean:
	rm -rf $(OBJ) $(OBJ_DOS) test_p55c.o test_p55c.elf test_p55c.bin
