/* Linker script for 64 KB BIOS ROM C payload (copied to RAM 0x2000..0xEFFF; .bss in RAM @ 0x100000) */
OUTPUT_FORMAT("elf32-i386")
SECTIONS
{
    . = 0x0000;
    .pad0 : { LONG(0x90909090); }
    . = 0x2000;
    .text : {
        *(.text.boot)
        *(.text*)
        *(.rodata*)
        . = ALIGN(16);
        *(.data*)
        . = ALIGN(4);
    }
    ASSERT(. <= 0xF000, "ROM payload exceeds 52 KB window")
    . = 0xFFF0;
    .reset : { *(.reset) }
    . = 0x10000;

    . = 0x00100000;
    .bss (NOLOAD) : {
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    }
}
