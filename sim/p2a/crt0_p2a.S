/* SPDX-License-Identifier: GPL-3.0-or-later
 * Bare-metal 16-bit Real Mode -> 32-bit Protected Mode startup and IDT glue for Track P2A C suites.
 */

.section .text.boot, "ax"
.code16
.global real_boot_c
real_boot_c:
    cli
    /* Enable L1I, L1D, and L2 caches (clear CR0.CD & CR0.NW) */
    movl %cr0, %eax
    andl $0x9FFFFFFF, %eax
    movl %eax, %cr0

    xorw %ax, %ax
    movw %ax, %ss
    movw $0x1E00, %sp
    movw %ax, %ds
    movw %ax, %es

    /* Copy 52 KB ROM image (0xFFFF_2000..0xFFFF_EFFF = 0x3400 dwords) to RAM 0x0000_2000 */
    movw $0x2000, %si
    movw $0x2000, %di
    movw $0x3400, %cx
    cld
    rep cs movsl

    lgdt gdt_desc_c
    movl %cr0, %eax
    /* PE=1, MP=1, EM=0, TS=0, NE=1 */
    andl $0xFFFFFFF3, %eax
    orl  $0x00000023, %eax
    movl %eax, %cr0
    ljmpl $0x08, $pm32_c_entry

.code32
pm32_c_entry:
    movw $0x10, %ax
    movw %ax, %ds
    movw %ax, %es
    movw %ax, %fs
    movw %ax, %gs
    movw %ax, %ss
    movl $0x00800000, %esp

    /* Zero .bss */
    movl $__bss_start, %edi
    movl $__bss_end, %ecx
    subl %edi, %ecx
    shrl $2, %ecx
    xorl %eax, %eax
    cld
    rep stosl

    /* Build 256-entry IDT at 0x0002_2000 */
    movl $0x00022000, %edi
    movl $256, %ecx
1:  movl $isr_unhandled, %eax
    movw %ax, (%edi)
    movw $0x0008, 2(%edi)
    movw $0x8E00, 4(%edi)
    shrl $16, %eax
    movw %ax, 6(%edi)
    addl $8, %edi
    loop 1b

    movl $6,    %ebx; movl $isr_ud_c,    %eax; call install_gate_c
    movl $7,    %ebx; movl $isr_nm_c,    %eax; call install_gate_c
    movl $13,   %ebx; movl $isr_gp_c,    %eax; call install_gate_c
    movl $14,   %ebx; movl $isr_pf_c,    %eax; call install_gate_c
    movl $16,   %ebx; movl $isr_mf_c,    %eax; call install_gate_c
    movl $0x75, %ebx; movl $isr_irq13_c, %eax; call install_gate_c
    lidt idt_desc_c

    /* Initialize x87 FPU */
    fninit

    /* Enable P55C CTR0 to count retired instructions (CESR MSR 0x11 = 0x000000D6: OS+USR, event 0x16) */
    movl $0x12, %ecx
    xorl %eax, %eax
    xorl %edx, %edx
    wrmsr
    movl $0x11, %ecx
    movl $0x000000D6, %eax
    xorl %edx, %edx
    wrmsr

    call c_main

    /* Signal suite completion if c_main returns 0, otherwise fail */
    testl %eax, %eax
    jnz 1f
    movl $0xCAFEFFFF, %eax
    outl %eax, $0x84
2:  jmp 2b
1:  orl  $0xDEAD0000, %eax
    outl %eax, $0x84
    jmp 2b

install_gate_c:
    leal 0x00022000(,%ebx,8), %edi
    movw %ax, (%edi)
    movw $0x0008, 2(%edi)
    movw $0x8E00, 4(%edi)
    shrl $16, %eax
    movw %ax, 6(%edi)
    ret

isr_unhandled:
    movl $0xDEAD00FE, %eax
    outl %eax, $0x84
1:  jmp 1b

isr_ud_c:
    pushl %eax
    movl $6, p2a_exc_vec
    incl p2a_exc_cnt
    movl 4(%esp), %eax
    movl %eax, p2a_exc_eip
    movl p2a_exc_resume, %eax
    movl %eax, 4(%esp)
    popl %eax
    iretl

isr_nm_c:
    pushl %eax
    movl $7, p2a_exc_vec
    incl p2a_exc_cnt
    movl 4(%esp), %eax
    movl %eax, p2a_exc_eip
    movl p2a_exc_resume, %eax
    movl %eax, 4(%esp)
    popl %eax
    iretl

isr_gp_c:
    pushl %eax
    movl $13, p2a_exc_vec
    incl p2a_exc_cnt
    movl 4(%esp), %eax
    movl %eax, p2a_exc_err
    movl 8(%esp), %eax
    movl %eax, p2a_exc_eip
    movl p2a_exc_resume, %eax
    movl %eax, 8(%esp)
    popl %eax
    addl $4, %esp
    iretl

isr_pf_c:
    pushl %eax
    movl $14, p2a_exc_vec
    incl p2a_exc_cnt
    movl 4(%esp), %eax
    movl %eax, p2a_exc_err
    movl 8(%esp), %eax
    movl %eax, p2a_exc_eip
    movl %cr2, %eax
    movl %eax, p2a_exc_cr2
    movl p2a_exc_resume, %eax
    movl %eax, 8(%esp)
    popl %eax
    addl $4, %esp
    iretl

isr_mf_c:
    pushl %eax
    movl $16, p2a_exc_vec
    incl p2a_exc_cnt
    movl 4(%esp), %eax
    movl %eax, p2a_exc_eip
    xorl %eax, %eax
    fnstsw %ax
    movl %eax, p2a_mf_fsw
    fnclex
    movl p2a_exc_resume, %eax
    testl %eax, %eax
    jz 1f
    movl %eax, 4(%esp)
1:  popl %eax
    iretl

/* Legacy DOS IRQ13 handler (vector 0x75): assert IGNNE#=0 via port 0xF2, read FSW, FNCLEX, restore IGNNE#=1 */
isr_irq13_c:
    pushl %eax
    incl p2a_irq13_cnt
    movl 4(%esp), %eax
    movl %eax, p2a_exc_eip
    xorl %eax, %eax
    outl %eax, $0xF2       /* sb_ignne_n = 0 */
    fnstsw %ax
    movl %eax, p2a_mf_fsw
    fnclex
    movl $1, %eax
    outl %eax, $0xF2       /* sb_ignne_n = 1 */
    popl %eax
    iretl

/* 16-bit operand-size x87 environment/state helpers (66h prefix in 32-bit CS) */
.global asm_fnstenv16
asm_fnstenv16:
    movl 4(%esp), %eax
    .byte 0x66, 0xD9, 0x30 /* data16 fnstenv (%eax) */
    ret

.global asm_fldenv16
asm_fldenv16:
    movl 4(%esp), %eax
    .byte 0x66, 0xD9, 0x20 /* data16 fldenv (%eax) */
    ret

.global asm_fnsave16
asm_fnsave16:
    movl 4(%esp), %eax
    .byte 0x66, 0xDD, 0x30 /* data16 fnsave (%eax) */
    ret

.global asm_frstor16
asm_frstor16:
    movl 4(%esp), %eax
    .byte 0x66, 0xDD, 0x20 /* data16 frstor (%eax) */
    ret

.align 8
gdt_table_c:
    .quad 0x0000000000000000 /* 0x00: Null */
    .quad 0x00CF9A000000FFFF /* 0x08: Flat 32-bit Ring-0 Code */
    .quad 0x00CF92000000FFFF /* 0x10: Flat 32-bit Ring-0 Data */
gdt_table_c_end:

gdt_desc_c:
    .word (gdt_table_c_end - gdt_table_c - 1)
    .long gdt_table_c

idt_desc_c:
    .word (256 * 8 - 1)
    .long 0x00022000

.global p2a_exc_vec, p2a_exc_cnt, p2a_exc_err, p2a_exc_eip, p2a_exc_cr2
.global p2a_exc_resume, p2a_mf_fsw, p2a_irq13_cnt
p2a_exc_vec:    .long 0
p2a_exc_cnt:    .long 0
p2a_exc_err:    .long 0
p2a_exc_eip:    .long 0
p2a_exc_cr2:    .long 0
p2a_exc_resume: .long 0
p2a_mf_fsw:     .long 0
p2a_irq13_cnt:  .long 0

.section .reset, "ax"
.code16
    jmp real_boot_c
