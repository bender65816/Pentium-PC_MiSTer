/* Linker script for 64 KB BIOS test ROM mapped at 0xFFFF_0000..0xFFFF_FFFF */
OUTPUT_FORMAT("elf32-i386")
SECTIONS
{
    . = 0x0000;
    .pad0 : { LONG(0x90909090); }
    . = 0x2000;
    .text : {
        *(.text.entry)
        *(.text*)
        *(.rodata*)
        *(.data*)
    }
    .bss (NOLOAD) : {
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        __bss_end = .;
    }
    . = 0xFFF0;
    .reset : { *(.reset) }
    . = 0x10000;
}
