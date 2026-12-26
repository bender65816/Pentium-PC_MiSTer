/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Linker script for 64 KB x86 System Test BIOS (0xF000:0x0000..0xFFFF / 0xFFFF_0000..0xFFFF_FFFF) */

OUTPUT_FORMAT("elf32-i386")
OUTPUT_ARCH(i386)

SECTIONS
{
    . = 0x0000;
    .text : {
        *(.text)
        *(.rodata*)
    } = 0x90909090

    . = 0xFFF0;
    .resetvec : {
        *(.resetvec)
    } = 0x90909090
}
