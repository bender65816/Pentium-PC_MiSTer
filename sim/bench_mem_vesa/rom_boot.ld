/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Linker script for 4 KB top-boot BIOS stub mapped at 0xFFFF_F000..0xFFFF_FFFF */
OUTPUT_FORMAT("elf32-i386")
SECTIONS
{
    . = 0xF000;
    .text : {
        *(.text*)
        *(.rodata*)
    }
    . = 0xFFF0;
    .reset : {
        *(.reset)
    }
    . = 0x10000;
}
