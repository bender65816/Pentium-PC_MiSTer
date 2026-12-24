/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Minimal 16-bit -> 32-bit flat protected-mode trampoline jumping to 0x0001_0000 */

    .section .text
    .code16
    .globl boot16
boot16:
    cli
    cld
    /* Enable A20 via fast port 0x92 */
    inb     $0x92, %al
    orb     $0x02, %al
    andb    $0xFE, %al
    outb    %al, $0x92

    /* Load flat 4 GB GDT from CS-relative 16-bit offset */
    cs lgdtl gdt_desc

    /* Enter protected mode and enable L1/L2 caches (CR0.PE=1, CD=0, NW=0) */
    movl    %cr0, %eax
    andl    $0x9FFFFFFF, %eax
    orl     $0x00000001, %eax
    movl    %eax, %cr0

    ljmpl   $0x08, $(0xFFFF0000 + pm32_entry)

    .code32
pm32_entry:
    movw    $0x10, %ax
    movw    %ax, %ds
    movw    %ax, %es
    movw    %ax, %fs
    movw    %ax, %gs
    movw    %ax, %ss
    movl    $0x00080000, %esp

    /* Jump to C benchmark kernel preloaded in Main RAM at 0x0001_0000 */
    movl    $0x00010000, %eax
    jmpl    *%eax

    .balign 16
gdt_table:
    .quad   0x0000000000000000
    .quad   0x00CF9A000000FFFF  /* 0x08: 32-bit flat code */
    .quad   0x00CF92000000FFFF  /* 0x10: 32-bit flat data */
gdt_end:

gdt_desc:
    .word   (gdt_end - gdt_table - 1)
    .long   (0xFFFF0000 + gdt_table)

    .section .reset, "ax"
    .code16
    jmp     boot16
    .byte   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
