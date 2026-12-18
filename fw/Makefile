# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Bare-metal 16->32-bit x86 POST ROM builder (64 KB and 256 KB images).

AS      := as
LD      := ld
OBJCOPY := objcopy
PYTHON  := python3

BUILD_DIR := build
ROM_64K   := $(BUILD_DIR)/post_rom_64k.bin
ROM_256K  := $(BUILD_DIR)/post_rom_256k.bin

.PHONY: all clean

all: $(ROM_64K) $(ROM_256K)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/post_rom.o: post_rom.S | $(BUILD_DIR)
	$(AS) --32 -march=pentium+mmx -o $@ $<

$(BUILD_DIR)/post_rom.elf: $(BUILD_DIR)/post_rom.o post_rom.ld
	$(LD) -m elf_i386 -T post_rom.ld -nostdlib -o $@ $<

$(ROM_64K): $(BUILD_DIR)/post_rom.elf
	$(OBJCOPY) -O binary --gap-fill=0xFF --pad-to=0x100000000 $< $@

$(ROM_256K): $(ROM_64K)
	$(PYTHON) -c "import sys; d=open(sys.argv[1],'rb').read(); assert len(d)==65536; open(sys.argv[2],'wb').write(b'\\xff'*(196608)+d)" $< $@

clean:
	rm -rf $(BUILD_DIR)
