# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Standalone Full-SoC VESA LFB & Memory Hierarchy Verilator Microbenchmark.

VERILATOR ?= verilator
CC        ?= gcc
AS        ?= as
LD        ?= ld
OBJCOPY   ?= objcopy

ROOT := ../..
OBJ  := build

PKG_SRCS := \
	$(ROOT)/rtl/pkg/ddr3_map_pkg.sv \
	$(ROOT)/rtl/pkg/p55c_fpu_mmx_pkg.sv \
	$(ROOT)/rtl/pkg/host_bus_pkg.sv \
	$(ROOT)/rtl/pkg/pci_pkg.sv \
	$(ROOT)/rtl/pkg/et6000_pkg.sv \
	$(ROOT)/rtl/pkg/isa_pkg.sv \
	$(ROOT)/rtl/pkg/aud_sdram_pkg.sv

RTL_SRCS := \
	$(wildcard $(ROOT)/rtl/cpu/*.sv) \
	$(wildcard $(ROOT)/rtl/cache/*.sv) \
	$(wildcard $(ROOT)/rtl/fpu/*.sv) \
	$(wildcard $(ROOT)/rtl/chipset/*.sv) \
	$(wildcard $(ROOT)/rtl/isa/*.sv) \
	$(wildcard $(ROOT)/rtl/video/*.sv) \
	$(wildcard $(ROOT)/rtl/audio/*.sv) \
	$(wildcard $(ROOT)/rtl/net/*.sv) \
	$(ROOT)/rtl/pentium_pc_top.sv \
	../tb_pentium_full_wrap.sv

CFLAGS_X86 := -m32 -march=pentium-mmx -O2 -ffreestanding -fno-pic -fno-pie -fno-stack-protector -Wall -Wextra

OBJ_ET6K := build_et6000

.PHONY: all run all-et6000 run-et6000 clean

all: $(OBJ)/Vtb_pentium_full_wrap rom_boot.bin bench_kernel.bin

all-et6000: $(OBJ_ET6K)/Vtb_pentium_full_wrap rom_boot.bin bench_kernel.bin

rom_boot.o: rom_boot.S
	$(AS) --32 -o $@ $<

rom_boot.elf: rom_boot.o rom_boot.ld
	$(LD) -m elf_i386 -T rom_boot.ld --build-id=none -o $@ $<

rom_boot.bin: rom_boot.elf
	$(OBJCOPY) -O binary $< $@

bench_kernel.o: bench_kernel.c
	$(CC) $(CFLAGS_X86) -c -o $@ $<

bench_kernel.elf: bench_kernel.o kernel.ld
	$(LD) -m elf_i386 -T kernel.ld --build-id=none -o $@ $<

bench_kernel.bin: bench_kernel.elf
	$(OBJCOPY) -O binary $< $@

$(OBJ)/Vtb_pentium_full_wrap: $(PKG_SRCS) $(RTL_SRCS) tb_bench_mem_vesa.cpp
	@mkdir -p $(OBJ)
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-CFLAGS "-O3 -std=c++17" \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(OBJ) --top-module tb_pentium_full_wrap \
		$(PKG_SRCS) $(RTL_SRCS) tb_bench_mem_vesa.cpp

$(OBJ_ET6K)/Vtb_pentium_full_wrap: $(PKG_SRCS) $(RTL_SRCS) tb_bench_mem_vesa.cpp
	@mkdir -p $(OBJ_ET6K)
	$(VERILATOR) --cc --exe --build -j 0 -O3 \
		-GENABLE_AWE32=0 -GENABLE_GUS=0 -GENABLE_ET6000=1 \
		-CFLAGS "-O3 -std=c++17 -DPENTIUM_VIDEO_ET6000=1" \
		-Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
		--x-assign 0 --x-initial 0 \
		--Mdir $(OBJ_ET6K) --top-module tb_pentium_full_wrap \
		$(PKG_SRCS) $(RTL_SRCS) tb_bench_mem_vesa.cpp

run: all
	./$(OBJ)/Vtb_pentium_full_wrap rom_boot.bin bench_kernel.bin

run-et6000: all-et6000
	./$(OBJ_ET6K)/Vtb_pentium_full_wrap rom_boot.bin bench_kernel.bin

clean:
	rm -rf $(OBJ) $(OBJ_ET6K) *.o *.elf *.bin
