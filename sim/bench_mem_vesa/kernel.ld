/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Linker script for 32-bit benchmark kernel loaded in cacheable Main RAM @ 0x0001_0000 */
OUTPUT_FORMAT("elf32-i386")
ENTRY(_start)
SECTIONS
{
    . = 0x00010000;
    .text : {
        *(.text.start)
        *(.text*)
    }
    .rodata : ALIGN(32) {
        *(.rodata*)
    }
    .data : ALIGN(32) {
        *(.data*)
    }
    .bss : ALIGN(32) {
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        __bss_end = .;
    }
}
