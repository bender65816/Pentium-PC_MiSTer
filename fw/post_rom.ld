/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Linker script for 64 KB x86 POST ROM mapped at 0xFFFF0000..0xFFFFFFFF */

OUTPUT_FORMAT(elf32-i386)
ENTRY(reset_vector)

SECTIONS
{
    . = 0xFFFF0000;
    .text.post : {
        *(.text.post)
        *(.rodata*)
    }

    . = 0xFFFFFFF0;
    .resetvec : {
        *(.resetvec)
    }

    /DISCARD/ : {
        *(.comment)
        *(.note*)
        *(.eh_frame*)
    }
}
