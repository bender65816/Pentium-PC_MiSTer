/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/* Bare-metal 16->32-bit x86 POST ROM (mapped at 0xFFFF0000..0xFFFFFFFF). */
/* Reference: Intel Pentium Developer's Manual (241428), Intel 430TX (290559-001). */

    .section .text.post, "ax"
    .code16

    .globl post_entry16
post_entry16:
    cli
    cld

    /* Checkpoint 0x01: Real-mode reset entry reached from 0xFFFFFFF0 */
    movb    $0x01, %al
    outb    %al, $0x80

    /* Checkpoint 0x02: Enable A20 via Fast A20 Port 0x92 */
    inb     $0x92, %al
    orb     $0x02, %al
    andb    $0xFE, %al
    outb    %al, $0x92
    movb    $0x02, %al
    outb    %al, $0x80

    /* Checkpoint 0x10: PCI Type-1 config read of 00:00.0 (430TX VID/DID) */
    movl    $0x80000000, %eax
    movw    $0x0CF8, %dx
    outl    %eax, %dx
    movw    $0x0CFC, %dx
    inl     %dx, %eax
    movb    $0x10, %al
    outb    %al, $0x80

    /* Checkpoint 0x18: Program 430TX PAM0 (0x59) R/W for low shadow test */
    movl    $0x80000058, %eax
    movw    $0x0CF8, %dx
    outl    %eax, %dx
    movw    $0x0CFC, %dx
    inl     %dx, %eax
    orl     $0x00003000, %eax       /* PAM0[5:4] = 2'b11 (RE+WE) */
    outl    %eax, %dx
    movb    $0x18, %al
    outb    %al, $0x80

    /* Checkpoint 0x20: Load GDT and enter 32-bit flat protected mode */
    movb    $0x20, %al
    outb    %al, $0x80
    .byte   0x66                    /* 32-bit operand-size lgdt for full base */
    lgdt    %cs:(gdt_desc - post_entry16)

    movl    %cr0, %eax
    orl     $0x00000001, %eax       /* CR0.PE = 1 */
    andl    $0xFFFFFFF3, %eax       /* Clear CR0.EM and CR0.TS for x87/MMX */
    movl    %eax, %cr0

    /* Far jump to 32-bit code selector 0x08 */
    .byte   0x66, 0xEA
    .long   pm32_entry
    .word   0x0008

    .code32
    .align 16
pm32_entry:
    movw    $0x0010, %ax
    movw    %ax, %ds
    movw    %ax, %es
    movw    %ax, %fs
    movw    %ax, %gs
    movw    %ax, %ss
    movl    $0x00007C00, %esp

    /* Checkpoint 0x30: Protected mode active, test low RAM write/read */
    movb    $0x30, %al
    outb    %al, $0x80
    movl    $0xA55A1234, 0x00001000
    cmpl    $0xA55A1234, 0x00001000
    jne     post_fail

    /* Checkpoint 0x40: CPUID feature probe (Family 5 + MMX) */
    movb    $0x40, %al
    outb    %al, $0x80
    movl    $1, %eax
    cpuid
    movl    %eax, 0x00001004        /* Save CPUID signature */
    movl    %edx, 0x00001008        /* Save CPUID feature flags */

    /* Checkpoint 0x50: x87 FPU sanity check (1.0 + 1.0 == 2) */
    movb    $0x50, %al
    outb    %al, $0x80
    fninit
    fld1
    fadd    %st(0), %st(0)
    fistpl  0x00001010
    cmpl    $2, 0x00001010
    jne     post_fail

    /* Checkpoint 0x60: MMX sanity check (PADDW + EMMS) */
    movb    $0x60, %al
    outb    %al, $0x80
    movl    $0x00010002, %eax
    movd    %eax, %mm0
    movl    $0x00030004, %eax
    movd    %eax, %mm1
    paddw   %mm1, %mm0
    movd    %mm0, %eax
    emms
    cmpl    $0x00040006, %eax
    jne     post_fail

    /* Checkpoint 0x70: PCI Bus 0 device probe (430TX, PIIX4, Matrox, RTL8029) */
    movb    $0x70, %al
    outb    %al, $0x80
    movl    $0x80003800, %eax       /* 00:07.0 PIIX4 */
    call    pci_cfg_rd32
    movl    %eax, 0x00001020
    movl    $0x80004800, %eax       /* 00:09.0 MGA-2064W */
    call    pci_cfg_rd32
    movl    %eax, 0x00001024
    movl    $0x80005800, %eax       /* 00:0B.0 RTL8029AS */
    call    pci_cfg_rd32
    movl    %eax, 0x00001028

    /* Checkpoint 0x80: Write VGA text banner to 0xB8000 */
    movb    $0x80, %al
    outb    %al, $0x80
    movl    $post_banner, %esi
    movl    $0x000B8000, %edi
    movb    $0x0F, %ah              /* Bright white on black */
vga_loop:
    lodsb
    testb   %al, %al
    jz      post_pass
    stosw
    jmp     vga_loop

post_pass:
    movb    $0xFF, %al
    outb    %al, $0x80
halt_loop:
    hlt
    jmp     halt_loop

post_fail:
    movb    $0xEE, %al
    outb    %al, $0x80
fail_loop:
    hlt
    jmp     fail_loop

pci_cfg_rd32:
    movw    $0x0CF8, %dx
    outl    %eax, %dx
    movw    $0x0CFC, %dx
    inl     %dx, %eax
    ret

    .align 8
gdt_table:
    .quad   0x0000000000000000      /* 0x00: Null */
    .quad   0x00CF9A000000FFFF      /* 0x08: 32-bit flat code */
    .quad   0x00CF92000000FFFF      /* 0x10: 32-bit flat data */
gdt_end:

gdt_desc:
    .word   (gdt_end - gdt_table - 1)
    .long   gdt_table

post_banner:
    .asciz  "PENTIUM-PC POST OK"

    /* x86 Hardware Reset Vector at physical 0xFFFFFFF0 */
    .section .resetvec, "ax"
    .code16
    .globl reset_vector
reset_vector:
    jmp     post_entry16
    .fill   13, 1, 0x90
