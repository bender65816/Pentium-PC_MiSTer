/* SPDX-License-Identifier: GPL-3.0-or-later
 * Independent Adversarial Black-Box x86 Torture Suite for P55C + 256KB L2.
 * Assembled with `as --32` + `ld -m elf_i386`.
 */

.macro POST val
    movb $\val, %al
    outb %al, $0x80
.endm

.macro PASS_SUITE tid
    movl $(0xCAFE0000 | \tid), %eax
    outl %eax, $0x84
.endm

/* Report subtest from .code32 without clobbering GPRs or EFLAGS */
.macro QA_EQ tid, exp, act, extra
    pushl \extra
    pushl \act
    pushl \exp
    pushl $\tid
    call qa_check_fn
.endm

/* Check result in %eax and masked EFLAGS ((eflags & mask) == exp_flags) */
.macro QA_ALU tid_res, exp_res, tid_flg, flg_mask, exp_flg
    pushfl
    popl %edx
    QA_EQ \tid_res, $\exp_res, %eax, %edx
    andl $\flg_mask, %edx
    QA_EQ \tid_flg, $\exp_flg, %edx, %eax
.endm

/* ============================================================================
 * 16-bit Real Mode Boot + Suite 4A (16-bit Real-Mode 66h/67h Prefixes & Stack)
 * ============================================================================ */
.section .text
.code16

real_boot:
    /* Enable L1/L2 caches */
    movl %cr0, %eax
    andl $0x9FFFFFFF, %eax
    movl %eax, %cr0

    xorw %ax, %ax
    movw %ax, %ss
    movw $0x1E00, %sp
    movw %ax, %ds
    movw %ax, %es

    /* Copy ROM .text (0x2000..0x5FFF = 0x1000 dwords) to RAM 0x2000 */
    movw $0x2000, %si
    movw $0x2000, %di
    movw $0x1000, %cx
    cld
    rep cs movsl

    ljmp $0x0000, $ram_rm_start

ram_rm_start:
    POST 0x01

    /* Real-mode 16-bit CS: 66h/67h prefix combinations stored to 0x6000..0x601F for verification */
    /* Test RM1: default 16-bit op, 16-bit addr with 16-bit offset wrap (BX=0xFFFF, SI=0x0011 -> 0x0010) */
    movw $0x1234, 0x0010
    movw $0xFFFF, %bx
    movw $0x0011, %si
    movw (%bx,%si), %ax
    movzwl %ax, %eax
    movl %eax, 0x6000             /* expect 0x00001234 */

    /* Test RM2: 66h (32-bit op) + 16-bit addr wrap: addl $0x11223344, (%bx,%si) */
    movl $0x11111111, 0x0010
    addl $0x11223344, (%bx,%si)
    movl 0x0010, %eax
    movl %eax, 0x6004             /* expect 0x22334455 */

    /* Test RM3: 67h (32-bit addr) + 16-bit op: SIB addressing (0x6100 + ESI*4 = 0x610C) */
    movl $0x00006100, %ebx
    movl $3, %esi
    movw $0xBEEF, 0x610C
    movw (%ebx,%esi,4), %ax
    movzwl %ax, %eax
    movl %eax, 0x6008             /* expect 0x0000BEEF */

    /* Test RM4: 66h + 67h (32-bit op + 32-bit addr): addl $0x01020304, 0x10(%ebx,%esi,4) */
    movl $0x10203040, 0x611C
    addl $0x01020304, 0x10(%ebx,%esi,4)
    movl 0x611C, %eax
    movl %eax, 0x600C             /* expect 0x11223344 */

    /* Test RM5: 16-bit LOOP vs 67h (32-bit ECX) LOOP */
    movl $0x00010003, %ecx
    xorl %eax, %eax
1:  incl %eax
    loop 1b                       /* uses CX = 3 -> loops 3 times! */
    movl %eax, 0x6010             /* expect 3 */

    movl $0x00010000, %ecx
    xorl %eax, %eax
    .byte 0x67
    jcxz 2f                       /* 67h JECXZ: ECX != 0, MUST NOT jump! */
    movl $0xCAFE, %eax
2:  movl %eax, 0x6014             /* expect 0xCAFE */

    /* Test RM6: 16-bit PUSH %sp (pre-decrement SP) */
    movw %sp, %bx
    pushw %sp
    popw %ax
    subw %bx, %ax
    movzwl %ax, %eax
    movl %eax, 0x6018             /* expect 0 */

    /* Enter 32-bit Protected Mode */
    cli
    lgdt gdt_desc
    movl %cr0, %eax
    orl $1, %eax
    movl %eax, %cr0
    ljmpl $0x08, $pm32_entry

/* ============================================================================
 * 32-bit Protected Mode Entry
 * ============================================================================ */
.code32
pm32_entry:
    movw $0x10, %ax
    movw %ax, %ds
    movw %ax, %es
    movw %ax, %fs
    movw %ax, %gs
    movw %ax, %ss
    movl $0x0001F000, %esp

    call setup_idt
    lidt idt_desc
    call setup_tss
    movw $0x38, %ax
    ltr %ax

    /* Verify Real-Mode prefix results */
    QA_EQ 0x0401, $0x00001234, 0x6000, $0
    QA_EQ 0x0402, $0x22334455, 0x6004, $0
    QA_EQ 0x0403, $0x0000BEEF, 0x6008, $0
    QA_EQ 0x0404, $0x11223344, 0x600C, $0
    QA_EQ 0x0405, $0x00000003, 0x6010, $0
    QA_EQ 0x0406, $0x0000CAFE, 0x6014, $0
    QA_EQ 0x0407, $0x00000000, 0x6018, $0

    /* ========================================================================
     * SUITE 1: ALU & Flag Edge Cases (0x0101 .. 0x01EF)
     * ======================================================================== */
suite1_alu:
    POST 0x10

    /* --- ADC / SBB carry-in + 0x80000000 signed overflow (all 6 flags: 0x8D5) --- */
    movl $0x7FFFFFFF, %eax; stc; adcl $0, %eax
    QA_ALU 0x0101, 0x80000000, 0x0102, 0x8D5, 0x894

    movl $0x80000000, %eax; stc; adcl $0xFFFFFFFF, %eax
    QA_ALU 0x0103, 0x80000000, 0x0104, 0x8D5, 0x095

    movl $0x80000000, %eax; clc; adcl $0x80000000, %eax
    QA_ALU 0x0105, 0x00000000, 0x0106, 0x8D5, 0x845

    movl $0x80000000, %eax; stc; adcl $0x80000000, %eax
    QA_ALU 0x0107, 0x00000001, 0x0108, 0x8D5, 0x801

    movl $0xFFFFFFFF, %eax; stc; adcl $0, %eax
    QA_ALU 0x0109, 0x00000000, 0x010A, 0x8D5, 0x055

    movl $0x80000000, %eax; stc; sbbl $0, %eax
    QA_ALU 0x010B, 0x7FFFFFFF, 0x010C, 0x8D5, 0x814

    movl $0x7FFFFFFF, %eax; stc; sbbl $0xFFFFFFFF, %eax
    QA_ALU 0x010D, 0x7FFFFFFF, 0x010E, 0x8D5, 0x015

    xorl %eax, %eax; stc; sbbl $0xFFFFFFFF, %eax
    QA_ALU 0x010F, 0x00000000, 0x0110, 0x8D5, 0x055

    xorl %eax, %eax; stc; sbbl $0, %eax
    QA_ALU 0x0111, 0xFFFFFFFF, 0x0112, 0x8D5, 0x095

    /* 16-bit ADC & 8-bit SBB & NEG */
    movl $0xBEEF7FFF, %eax; stc; adcw $0, %ax
    QA_ALU 0x0113, 0xBEEF8000, 0x0114, 0x8D5, 0x894

    movl $0xBEEF0080, %eax; stc; sbbb $0, %al
    QA_ALU 0x0115, 0xBEEF007F, 0x0116, 0x8D5, 0x810

    movl $0x80000000, %eax; negl %eax
    QA_ALU 0x0117, 0x80000000, 0x0118, 0x8D5, 0x885

    xorl %eax, %eax; negl %eax
    QA_ALU 0x0119, 0x00000000, 0x011A, 0x8D5, 0x044

    /* INC/DEC must preserve CF! */
    movl $0x7FFFFFFF, %eax; stc; incl %eax
    QA_ALU 0x011B, 0x80000000, 0x011C, 0x8D5, 0x895
    movl $0x80000000, %eax; clc; decl %eax
    QA_ALU 0x011D, 0x7FFFFFFF, 0x011E, 0x8D5, 0x814

    /* --- SHL / SHR / SAR / SHLD / SHRD / RCL with CL=0,1,16,31,32,33 --- */
    /* CL=0 must preserve ALL 6 flags! */
    movl $0x12345678, %eax; movb $0, %cl
    pushl $0x000008D5; popfl
    shll %cl, %eax
    QA_ALU 0x0130, 0x12345678, 0x0131, 0x8D5, 0x8D5

    /* CL=32 must mask to 0 and preserve ALL 6 flags! */
    movl $0x12345678, %eax; movb $32, %cl
    pushl $0x000008D5; popfl
    shll %cl, %eax
    QA_ALU 0x0132, 0x12345678, 0x0133, 0x8D5, 0x8D5

    movl $0x12345678, %eax; movb $32, %cl
    pushl $0x00000002; popfl
    shll %cl, %eax
    QA_ALU 0x0134, 0x12345678, 0x0135, 0x8D5, 0x000

    /* CL=1: OF defined */
    movl $0x80000001, %eax; movb $1, %cl; shll %cl, %eax
    QA_ALU 0x0136, 0x00000002, 0x0137, 0x8C5, 0x801

    movl $0x80000001, %eax; movb $1, %cl; shrl %cl, %eax
    QA_ALU 0x0138, 0x40000000, 0x0139, 0x8C5, 0x805

    movl $0x80000001, %eax; movb $1, %cl; sarl %cl, %eax
    QA_ALU 0x013A, 0xC0000000, 0x013B, 0x8C5, 0x085

    /* CL=33 (masked to 1) */
    movl $0x80000001, %eax; movb $33, %cl; shll %cl, %eax
    QA_ALU 0x013C, 0x00000002, 0x013D, 0x0C5, 0x001

    /* CL=31 SHR & SAR */
    movl $0x80000001, %eax; movb $31, %cl; shrl %cl, %eax
    QA_ALU 0x013E, 0x00000001, 0x013F, 0x0C5, 0x000

    movl $0x80000001, %eax; movb $31, %cl; sarl %cl, %eax
    QA_ALU 0x0140, 0xFFFFFFFF, 0x0141, 0x0C5, 0x084

    /* SAR CL=32 preserves flags & value */
    movl $0x80000001, %eax; movb $32, %cl
    pushl $0x00000002; popfl
    sarl %cl, %eax
    QA_ALU 0x0142, 0x80000001, 0x0143, 0x8D5, 0x000

    /* 8-bit & 16-bit SHL with CL=16 (masked to 16, NOT 7 or 15!) */
    movl $0x112233FF, %eax; movb $16, %cl; shlb %cl, %al
    QA_ALU 0x0144, 0x11223300, 0x0145, 0x0C5, 0x044

    movl $0x1122FFFF, %eax; movb $16, %cl; shlw %cl, %ax
    QA_ALU 0x0146, 0x11220000, 0x0147, 0x0C5, 0x045

    /* SHLD / SHRD with CL=0, 1, 16, 31, 32, 33 */
    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $0, %cl
    pushl $0x000008D5; popfl
    shldl %cl, %esi, %eax
    QA_ALU 0x0148, 0x12345678, 0x0149, 0x8D5, 0x8D5

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $32, %cl
    pushl $0x000008D5; popfl
    shldl %cl, %esi, %eax
    QA_ALU 0x014A, 0x12345678, 0x014B, 0x8D5, 0x8D5

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $16, %cl
    shldl %cl, %esi, %eax
    QA_ALU 0x014C, 0x5678ABCD, 0x014D, 0x0C5, 0x000

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $31, %cl
    shldl %cl, %esi, %eax
    QA_ALU 0x014E, 0x55E6F780, 0x014F, 0x0C5, 0x000

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $33, %cl
    shldl %cl, %esi, %eax
    QA_ALU 0x0150, 0x2468ACF1, 0x0151, 0x0C5, 0x000

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $16, %cl
    shrdl %cl, %esi, %eax
    QA_ALU 0x0152, 0xEF011234, 0x0153, 0x0C5, 0x080

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $31, %cl
    shrdl %cl, %esi, %eax
    QA_ALU 0x0154, 0x579BDE02, 0x0155, 0x0C5, 0x000

    movl $0x12345678, %eax; movl $0xABCDEF01, %esi; movb $33, %cl
    shrdl %cl, %esi, %eax
    QA_ALU 0x0156, 0x891A2B3C, 0x0157, 0x0C5, 0x084

    /* RCL 8-bit mod 9, 16-bit mod 17, 32-bit mod 32 */
    movl $0x00000081, %eax; movb $9, %cl; stc; rclb %cl, %al
    QA_ALU 0x0158, 0x00000081, 0x0159, 0x001, 0x001

    movl $0x00000081, %eax; movb $10, %cl; stc; rclb %cl, %al
    QA_ALU 0x015A, 0x00000003, 0x015B, 0x801, 0x801

    movl $0x00008001, %eax; movb $17, %cl; stc; rclw %cl, %ax
    QA_ALU 0x015C, 0x00008001, 0x015D, 0x001, 0x001

    movl $0x80000001, %eax; movb $32, %cl; stc; rcll %cl, %eax
    QA_ALU 0x015E, 0x80000001, 0x015F, 0x001, 0x001

    /* --- MUL / IMUL 1/2/3-operand CF/OF --- */
    movl $0xFFFFFFFF, %eax; movl $1, %ecx; mull %ecx
    pushfl; popl %ebx
    QA_EQ 0x0160, $0xFFFFFFFF, %eax, %edx
    QA_EQ 0x0161, $0x00000000, %edx, %ebx
    andl $0x801, %ebx
    QA_EQ 0x0162, $0x00000000, %ebx, %eax

    movl $0x00010000, %eax; movl $0x00010000, %ecx; mull %ecx
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0163, $0x00000000, %eax, %edx
    QA_EQ 0x0164, $0x00000001, %edx, %ebx
    QA_EQ 0x0165, $0x00000801, %ebx, %eax

    /* 16-bit MUL 0xFFFF * 0xFFFF = 0xFFFE0001 (CF=OF=1) */
    movl $0x0000FFFF, %eax; movl $0x0000FFFF, %ecx; mulw %cx
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0166, $0x00000001, %eax, %edx
    QA_EQ 0x0167, $0x0000FFFE, %edx, %ebx
    QA_EQ 0x0168, $0x00000801, %ebx, %eax

    /* 8-bit MUL 0x10 * 0x10 = 0x0100 (AH=1 -> CF=OF=1) */
    movl $0x00000010, %eax; movb $0x10, %cl; mulb %cl
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0169, $0x00000100, %eax, %ebx
    QA_EQ 0x016A, $0x00000801, %ebx, %eax

    /* 1-op IMUL: (-1)*(-1) = 1 (CF=OF=0); (0x80000000)*(-1) = +0x80000000 (CF=OF=1!) */
    movl $-1, %eax; movl $-1, %ecx; imull %ecx
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x016B, $0x00000001, %eax, %edx
    QA_EQ 0x016C, $0x00000000, %edx, %ebx
    QA_EQ 0x016D, $0x00000000, %ebx, %eax

    movl $0x80000000, %eax; movl $-1, %ecx; imull %ecx
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x016E, $0x80000000, %eax, %edx
    QA_EQ 0x016F, $0x00000000, %edx, %ebx
    QA_EQ 0x0170, $0x00000801, %ebx, %eax

    /* 2-op & 3-op IMUL */
    movl $0x80000000, %ecx; imull $-1, %ecx, %eax
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0171, $0x80000000, %eax, %ebx
    QA_EQ 0x0172, $0x00000801, %ebx, %eax

    movl $0x3FFFFFFF, %ecx; imull $2, %ecx, %eax
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0173, $0x7FFFFFFE, %eax, %ebx
    QA_EQ 0x0174, $0x00000000, %ebx, %eax

    movl $0x00004000, %eax; movl $0x00000002, %ecx; imulw %cx, %ax
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0175, $0x00008000, %eax, %ebx
    QA_EQ 0x0176, $0x00000801, %ebx, %eax

    /* 8-bit IMUL: 0x80 * 0xFF = +128 (0x0080, CF=OF=1); 0x80 * 2 = -256 (0xFF00, CF=OF=1) */
    movl $0x00000080, %eax; movb $0xFF, %cl; imulb %cl
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0177, $0x00000080, %eax, %ebx
    QA_EQ 0x0178, $0x00000801, %ebx, %eax

    movl $0x00000080, %eax; movb $0x02, %cl; imulb %cl
    pushfl; popl %ebx; andl $0x801, %ebx
    QA_EQ 0x0179, $0x0000FF00, %eax, %ebx
    QA_EQ 0x017A, $0x00000801, %ebx, %eax

    /* --- DIV / IDIV boundary quotients & #DE fault recovery --- */
    movl $0xFFFFFFFE, %edx; movl $0xFFFFFFFF, %eax; movl $0xFFFFFFFF, %ecx
    divl %ecx
    QA_EQ 0x0180, $0xFFFFFFFF, %eax, %edx
    QA_EQ 0x0181, $0xFFFFFFFE, %edx, %eax

    /* IDIV minimum negative quotient -0x80000000 / 1 = -0x80000000 (MUST NOT fault!) */
    movl $0xFFFFFFFF, %edx; movl $0x80000000, %eax; movl $1, %ecx
    idivl %ecx
    QA_EQ 0x0182, $0x80000000, %eax, %edx
    QA_EQ 0x0183, $0x00000000, %edx, %eax

    /* 8-bit IDIV -128 / 1 & 8-bit DIV 0x0107 / 0x10 */
    movl $0x0000FF80, %eax; movb $1, %cl
    idivb %cl
    QA_EQ 0x0184, $0x00000080, %eax, %ecx

    movl $0x00000107, %eax; movb $0x10, %cl
    divb %cl
    QA_EQ 0x0190, $0x00000710, %eax, %ecx

    /* #DE 1: DIV by zero -> verify saved EIP == faulting insn & EAX/EDX/ESP untouched */
    movl $-1, exc_seen_vec
    movl $de1_resume, exc_resume_eip
    movl $0x12345678, %eax
    movl $0x00000000, %edx
    xorl %ecx, %ecx
    movl %esp, %esi
de1_fault_eip:
    divl %ecx
de1_resume:
    QA_EQ 0x0185, $0, exc_seen_vec, %eax
    QA_EQ 0x0186, $de1_fault_eip, exc_fault_eip, %eax
    QA_EQ 0x0187, $0x12345678, exc_saved_eax, %edx
    QA_EQ 0x0188, $0x00000000, exc_saved_edx, %eax
    QA_EQ 0x0189, %esi, exc_saved_esp, %eax

    /* #DE 2: DIV quotient overflow (EDX >= divisor) */
    movl $-1, exc_seen_vec
    movl $de2_resume, exc_resume_eip
    movl $0x00000010, %edx
    movl $0x00000001, %eax
    movl $0x00000010, %ecx
de2_fault_eip:
    divl %ecx
de2_resume:
    QA_EQ 0x018A, $0, exc_seen_vec, %eax
    QA_EQ 0x018B, $de2_fault_eip, exc_fault_eip, %eax

    /* #DE 3: IDIV -0x80000000 / -1 -> +0x80000000 signed overflow! */
    movl $-1, exc_seen_vec
    movl $de3_resume, exc_resume_eip
    movl $0xFFFFFFFF, %edx
    movl $0x80000000, %eax
    movl $-1, %ecx
de3_fault_eip:
    idivl %ecx
de3_resume:
    QA_EQ 0x018C, $0, exc_seen_vec, %eax
    QA_EQ 0x018D, $de3_fault_eip, exc_fault_eip, %eax

    /* #DE 4: 16-bit IDIV -32768 / -1 */
    movl $-1, exc_seen_vec
    movl $de4_resume, exc_resume_eip
    movw $0xFFFF, %dx
    movw $0x8000, %ax
    movw $-1, %cx
de4_fault_eip:
    idivw %cx
de4_resume:
    QA_EQ 0x018E, $0, exc_seen_vec, %eax

    /* #DE 5: 8-bit IDIV -128 / -1 */
    movl $-1, exc_seen_vec
    movl $de5_resume, exc_resume_eip
    movw $0xFF80, %ax
    movb $-1, %cl
de5_fault_eip:
    idivb %cl
de5_resume:
    QA_EQ 0x018F, $0, exc_seen_vec, %eax

    /* --- BCD: DAA / DAS / AAA / AAS / AAM / AAD --- */
    movl $0x0000009A, %eax; pushl $0x2; popfl; daa
    QA_ALU 0x01A0, 0x00000000, 0x01A1, 0x0D5, 0x055

    movl $0x0000000F, %eax; pushl $0x12; popfl; daa
    QA_ALU 0x01A2, 0x00000015, 0x01A3, 0x0D5, 0x010

    movl $0x00000099, %eax; pushl $0x3; popfl; daa
    QA_ALU 0x01A4, 0x000000F9, 0x01A5, 0x0D5, 0x085

    movl $0x000000FF, %eax; pushl $0x2; popfl; das
    QA_ALU 0x01A6, 0x00000099, 0x01A7, 0x0D5, 0x095

    movl $0x00000000, %eax; pushl $0x13; popfl; das
    QA_ALU 0x01A8, 0x0000009A, 0x01A9, 0x0D5, 0x095

    movl $0x0000001F, %eax; pushl $0x2; popfl; aaa
    QA_ALU 0x01AA, 0x00000105, 0x01AB, 0x011, 0x011

    movl $0x00000102, %eax; pushl $0x12; popfl; aaa
    QA_ALU 0x01AC, 0x00000208, 0x01AD, 0x011, 0x011

    movl $0x000000FA, %eax; pushl $0x2; popfl; aaa
    QA_ALU 0x01E0, 0x00000200, 0x01E1, 0x011, 0x011

    movl $0x00000005, %eax; pushl $0x12; popfl; das
    QA_ALU 0x01E2, 0x000000FF, 0x01E3, 0x0D5, 0x095

    movl $0x0000009F, %eax; pushl $0x2; popfl; daa
    QA_ALU 0x01E4, 0x00000005, 0x01E5, 0x0D5, 0x015

    movl $0x00000502, %eax; pushl $0x12; popfl; aas
    QA_ALU 0x01AE, 0x0000030C, 0x01AF, 0x011, 0x011

    movl $0x000005FF, %eax; pushl $0x2; popfl; aas
    QA_ALU 0x01B0, 0x00000409, 0x01B1, 0x011, 0x011

    movl $0x000000FF, %eax; aam $10
    QA_ALU 0x01B2, 0x00001905, 0x01B3, 0x0C4, 0x004

    movl $0x000000FF, %eax; aam $16
    QA_ALU 0x01B4, 0x00000F0F, 0x01B5, 0x0C4, 0x004

    /* AAM $0 -> #DE! */
    movl $-1, exc_seen_vec
    movl $aam0_resume, exc_resume_eip
    movl $0x00000055, %eax
    .byte 0xD4, 0x00
aam0_resume:
    QA_EQ 0x01B6, $0, exc_seen_vec, %eax

    movl $0x00001905, %eax; aad $10
    QA_ALU 0x01B7, 0x000000FF, 0x01B8, 0x0C4, 0x084

    movl $0x00000F0F, %eax; aad $16
    QA_ALU 0x01B9, 0x000000FF, 0x01BA, 0x0C4, 0x084

    /* --- BSF / BSR (including src=0 ZF=1 dst unmodified) --- */
    movl $0xCAFEBABE, %eax; xorl %ecx, %ecx; bsfl %ecx, %eax
    QA_ALU 0x01C0, 0xCAFEBABE, 0x01C1, 0x040, 0x040

    movl $0xCAFEBABE, %eax; xorl %ecx, %ecx; bsrl %ecx, %eax
    QA_ALU 0x01C2, 0xCAFEBABE, 0x01C3, 0x040, 0x040

    movl $0xBEEF1234, %eax; xorl %ecx, %ecx; bsfw %cx, %ax
    QA_ALU 0x01C4, 0xBEEF1234, 0x01C5, 0x040, 0x040

    movl $0x80000000, %ecx; bsfl %ecx, %eax
    QA_ALU 0x01C6, 0x0000001F, 0x01C7, 0x040, 0x000

    movl $0x00000001, %ecx; bsrl %ecx, %eax
    QA_ALU 0x01C8, 0x00000000, 0x01C9, 0x040, 0x000

    /* --- BT / BTS / BTR / BTC (reg mod 32, mem >31 & negative signed bit offset!) --- */
    movl $0x00000008, %eax; movl $35, %ecx; btl %ecx, %eax
    pushfl; popl %ebx; andl $1, %ebx
    QA_EQ 0x01D0, $1, %ebx, %eax

    movl $0x80000000, %eax; movl $-1, %ecx; btl %ecx, %eax
    pushfl; popl %ebx; andl $1, %ebx
    QA_EQ 0x01D1, $1, %ebx, %eax

    /* Memory bit array at 0x30100..0x30114 */
    movl $0x00000000, 0x30100
    movl $0x80000000, 0x30104     /* offset -1 from 0x30108 */
    movl $0x00000001, 0x30108     /* base = 0x30108 */
    movl $0x00000008, 0x3010C     /* offset +35 from 0x30108 */
    movl $0x00000000, 0x30110

    movl $-1, %ecx
    btl %ecx, 0x30108
    pushfl; popl %ebx; andl $1, %ebx
    QA_EQ 0x01D2, $1, %ebx, %ecx

    movl $35, %ecx
    btrl %ecx, 0x30108
    pushfl; popl %ebx; andl $1, %ebx
    QA_EQ 0x01D3, $1, %ebx, 0x3010C
    QA_EQ 0x01D4, $0x00000000, 0x3010C, %ebx

    movl $-33, %ecx               /* -33 = -2 dwords + bit 31 -> 0x30100 bit 31! */
    btsl %ecx, 0x30108
    pushfl; popl %ebx; andl $1, %ebx
    QA_EQ 0x01D5, $0, %ebx, 0x30100
    QA_EQ 0x01D6, $0x80000000, 0x30100, %ebx

    /* 16-bit mem BTC with CX = 0xFFFF (-1): accesses base-2 bit 15 */
    movl $0x80000000, 0x30104
    movl $0x0000FFFF, %ecx
    btcw %cx, 0x30108
    pushfl; popl %ebx; andl $1, %ebx
    QA_EQ 0x01D7, $1, %ebx, 0x30104
    QA_EQ 0x01D8, $0x00000000, 0x30104, %ebx

    /* Mem imm8 > 31: btsl $35, 0x30108 MUST mask imm8 to 3 and NOT stride +4! */
    movl $0x00000000, 0x30108
    movl $0x00000000, 0x3010C
    btsl $35, 0x30108
    QA_EQ 0x01D9, $0x00000008, 0x30108, 0x3010C
    QA_EQ 0x01DA, $0x00000000, 0x3010C, 0x30108

    PASS_SUITE 1

    /* ========================================================================
     * SUITE 2: Memory, Cache-Line & Page-Boundary Hazards (0x0201 .. 0x027F)
     * ======================================================================== */
suite2_mem:
    POST 0x20

    /* --- 32-byte L1D Cache Line Boundary (base 0x0005_0000, boundary at +0x20) --- */
    /* Zero 64 bytes at 0x0005_0000 */
    movl $0x00050000, %edi
    xorl %eax, %eax
    movl $16, %ecx
    cld
    rep stosl

    /* Unaligned 16-bit store/load at +0x1F..+0x20 */
    movw $0xBEEF, 0x0005001F
    movzwl 0x0005001F, %eax
    QA_EQ 0x0201, $0x0000BEEF, %eax, 0x0005001C
    QA_EQ 0x0202, $0xEF000000, 0x0005001C, 0x00050020
    QA_EQ 0x0203, $0x000000BE, 0x00050020, 0x0005001C

    /* Unaligned 32-bit store + immediate SB bypass load at +0x1D, +0x1E, +0x1F */
    movl $0x12345678, 0x0005001D
    movl 0x0005001D, %eax
    QA_EQ 0x0204, $0x12345678, %eax, 0x0005001C

    movl $0xAABBCCDD, 0x0005001E
    movl 0x0005001E, %eax
    QA_EQ 0x0205, $0xAABBCCDD, %eax, 0x00050020

    movl $0xCAFEBABE, 0x0005001F
    movl 0x0005001F, %eax
    QA_EQ 0x0206, $0xCAFEBABE, %eax, 0x00050020

    /* RMW across 32-byte L1D boundary: ADD [mem], reg & INC [mem] */
    movl $0x102030FF, 0x0005001E
    movl $0x01020301, %ebx
    addl %ebx, 0x0005001E
    movl 0x0005001E, %eax
    QA_EQ 0x0207, $0x11223400, %eax, 0x0005001C

    movl $0x00FFFFFF, 0x0005001F
    incl 0x0005001F
    movl 0x0005001F, %eax
    QA_EQ 0x0208, $0x01000000, %eax, 0x00050020

    /* LOCK CMPXCHG8B straddling 32B boundary at +0x1C (4-aligned) & +0x1D (unaligned) */
    movl $0x11223344, 0x0005001C
    movl $0x55667788, 0x00050020
    movl $0x11223344, %eax
    movl $0x55667788, %edx
    movl $0x99AABBCC, %ebx
    movl $0xDDEEFF00, %ecx
    lock cmpxchg8b 0x0005001C
    pushfl; popl %esi; andl $0x40, %esi
    QA_EQ 0x0209, $0x00000040, %esi, %eax
    QA_EQ 0x020A, $0x99AABBCC, 0x0005001C, 0x00050020
    QA_EQ 0x020B, $0xDDEEFF00, 0x00050020, 0x0005001C

    /* Unaligned LOCK CMPXCHG8B at +0x1D */
    movl $0x01020304, 0x0005001D
    movl $0x05060708, 0x00050021
    movl $0x01020304, %eax
    movl $0x05060708, %edx
    movl $0xF1F2F3F4, %ebx
    movl $0xE1E2E3E4, %ecx
    lock cmpxchg8b 0x0005001D
    pushfl; popl %esi; andl $0x40, %esi
    QA_EQ 0x020C, $0x00000040, %esi, %eax
    QA_EQ 0x020D, $0xF1F2F3F4, 0x0005001D, 0x00050021
    QA_EQ 0x020E, $0xE1E2E3E4, 0x00050021, 0x0005001D

    /* Split cache state: dirty line 0 (0x00050000) in L1D, evict line 1 (0x00050020) out of L1D to L2 */
    movl $0x11112222, 0x00050000
    movl $0x33334444, 0x00050020
    /* Evict set for +0x20 (4 ways at 4KB stride: 0x51020, 0x52020, 0x53020, 0x54020, 0x55020) */
    movl 0x00051020, %eax
    movl 0x00052020, %eax
    movl 0x00053020, %eax
    movl 0x00054020, %eax
    movl 0x00055020, %eax
    /* Keep +0x00 dirty in L1D, straddle load/RMW across +0x1E..+0x21 */
    movl $0xCAFE0000, 0x0005001C
    movl $0x0000BEEF, %ebx
    movl 0x0005001E, %eax
    QA_EQ 0x020F, $0x4444CAFE, %eax, 0x0005001C
    addl %ebx, 0x0005001E
    movl 0x0005001E, %eax
    QA_EQ 0x0210, $0x444589ED, %eax, 0x00050020

    /* --- 4 KB Page Boundary Hazards (VA 0x0040_2FFE .. 0x0040_3002) --- */
    /* Build PD at 0x00040000, PT0 at 0x00041000, PT1 at 0x00042000 */
    movl $0x00040000, %edi; xorl %eax, %eax; movl $1024, %ecx; rep stosl
    movl $0x00041000, %edi; movl $0x00000007, %eax; movl $1024, %ecx
1:  stosl; addl $0x1000, %eax; loop 1b
    movl $0x00042000, %edi; xorl %eax, %eax; movl $1024, %ecx; rep stosl

    /* PD[0] -> PT0 (0x41007), PD[1] -> PT1 (0x42007) */
    movl $0x00041007, 0x00040000
    movl $0x00042007, 0x00040004

    /* Non-contiguous physical pages:
     * VA 0x0040_2000 -> PA 0x0010_0000 (RW, P|RW|US = 0x7, A=0, D=0)
     * VA 0x0040_3000 -> PA 0x0010_7000 (RW, P|RW    = 0x3, A=0, D=0) */
    movl $0x00100007, 0x00042008
    movl $0x00107003, 0x0004200C

    /* Initialize physical backing at PA1+0xFFC and PA2+0x000 */
    movl $0xAABBCCDD, 0x00100FFC
    movl $0x11223344, 0x00107000

    /* Enable paging with CR0.WP = 1 */
    movl $0x00040000, %eax; movl %eax, %cr3
    movl %cr0, %eax; orl $0x80010000, %eax; movl %eax, %cr0

    /* (a) Page 2 CLEAN (A=0, D=0): straddling load at 0x0040_2FFE */
    movl 0x00402FFE, %eax
    QA_EQ 0x0230, $0x3344AABB, %eax, 0x0004200C
    /* Check Page 2 PTE: A=1, D=0 (0x20) */
    movl 0x0004200C, %ebx
    andl $0x60, %ebx
    QA_EQ 0x0231, $0x00000020, %ebx, 0x0004200C

    /* Reset Page 2 A=0, D=0 + INVLPG, then straddling STORE at 0x0040_2FFE */
    movl $0x00107003, 0x0004200C
    invlpg 0x00403000
    movl $0xDEAD5566, 0x00402FFE
    /* Verify physical PA1+0xFFE..0xFFF == 0x5566, PA2+0x000..0x001 == 0xDEAD */
    movl 0x00100FFC, %eax
    QA_EQ 0x0232, $0x5566CCDD, %eax, 0x00107000
    movl 0x00107000, %eax
    QA_EQ 0x0233, $0x1122DEAD, %eax, 0x0004200C
    movl 0x0004200C, %ebx
    andl $0x60, %ebx
    QA_EQ 0x0234, $0x00000060, %ebx, 0x0004200C

    /* Reset Page 2 A=0, D=0 + INVLPG, then straddling ADD [mem], reg on CLEAN Page 2 */
    movl $0x00107003, 0x0004200C
    invlpg 0x00403000
    movl $0x01010101, %ebx
    addl %ebx, 0x00402FFE
    movl 0x00402FFE, %eax
    QA_EQ 0x0235, $0xDFAE5667, %eax, 0x0004200C
    movl 0x0004200C, %ebx
    andl $0x60, %ebx
    QA_EQ 0x0236, $0x00000060, %ebx, 0x0004200C

    /* (b) Page 2 DIRTY (A=1, D=1): INC [0x0040_2FFF] & LOCK CMPXCHG8B [0x0040_2FFD] */
    movl $0x00FFFFFF, 0x00402FFF
    incl 0x00402FFF
    movl 0x00402FFF, %eax
    QA_EQ 0x0237, $0x01000000, %eax, 0x00107000

    movl $0x11223344, 0x00402FFD
    movl $0x55667788, 0x00403001
    movl $0x11223344, %eax
    movl $0x55667788, %edx
    movl $0x99887766, %ebx
    movl $0x55443322, %ecx
    lock cmpxchg8b 0x00402FFD
    pushfl; popl %esi; andl $0x40, %esi
    QA_EQ 0x0238, $0x00000040, %esi, %eax
    QA_EQ 0x0239, $0x99887766, 0x00402FFD, 0x00403001
    QA_EQ 0x023A, $0x55443322, 0x00403001, 0x00402FFD

    /* (c) Page 2 NON-PRESENT (P=0): #PF Precise Fault Rollback! */
    movl $0xCAFEBABE, 0x00100FFC   /* Sentinel in Page 1 */
    movl $0x12345678, 0x00107000   /* Sentinel in Page 2 PA */
    movl $0x00107002, 0x0004200C   /* Mark VA 0x0040_3000 P=0! */
    invlpg 0x00403000

    /* 1. Straddling LOAD across Page 1 (P=1) -> Page 2 (P=0): EAX must remain 0x77778888 */
    movl $-1, exc_seen_vec
    movl $pf_load_res, exc_resume_eip
    movl $0x77778888, %eax
    movl 0x00402FFE, %eax
pf_load_res:
    QA_EQ 0x0240, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0241, $0x00403000, exc_saved_cr2, exc_seen_err
    QA_EQ 0x0242, $0, exc_seen_err, exc_saved_cr2
    QA_EQ 0x0243, $0x77778888, %eax, exc_seen_vec

    /* 2. Straddling STORE across Page 1 (P=1) -> Page 2 (P=0): Page 1 MUST stay 0xCAFEBABE! */
    movl $-1, exc_seen_vec
    movl $pf_store_res, exc_resume_eip
    movl $0xBAD0DEAD, 0x00402FFE
pf_store_res:
    QA_EQ 0x0244, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0245, $0x00403000, exc_saved_cr2, exc_seen_err
    QA_EQ 0x0246, $2, exc_seen_err, exc_saved_cr2
    QA_EQ 0x0247, $0xCAFEBABE, 0x00100FFC, 0x00107000

    /* 3. Straddling RMW (ADD [mem], reg) across Page 1 -> Page 2 (P=0): Page 1 & flags UNMODIFIED! */
    movl $-1, exc_seen_vec
    movl $pf_add_res, exc_resume_eip
    movl $0x11223344, %ebx
    pushl $0x00000002; popfl       /* CF=0, ZF=0, etc. */
    addl %ebx, 0x00402FFE
pf_add_res:
    pushfl; popl %ecx; andl $0x8D5, %ecx
    QA_EQ 0x0248, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0249, $0x00403000, exc_saved_cr2, exc_seen_err
    QA_EQ 0x024A, $0xCAFEBABE, 0x00100FFC, %ecx
    QA_EQ 0x024B, $0x00000000, %ecx, 0x00100FFC

    /* 4. Straddling INC [0x0040_2FFF] across Page 1 -> Page 2 (P=0) */
    movl $-1, exc_seen_vec
    movl $pf_inc_res, exc_resume_eip
    incl 0x00402FFF
pf_inc_res:
    QA_EQ 0x024C, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x024D, $0x00403000, exc_saved_cr2, exc_seen_err
    QA_EQ 0x024E, $0xCAFEBABE, 0x00100FFC, 0x00107000

    /* 5. Straddling LOCK CMPXCHG8B [0x0040_2FFD] across Page 1 -> Page 2 (P=0) */
    movl $-1, exc_seen_vec
    movl $pf_cx8_res, exc_resume_eip
    movl $0xBABECAFE, %eax         /* purposely matches/mismatches; EDX:EAX & Page 1 must stay intact */
    movl $0x12345678, %edx
    movl $0x11111111, %ebx
    movl $0x22222222, %ecx
    lock cmpxchg8b 0x00402FFD
pf_cx8_res:
    QA_EQ 0x024F, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0250, $0x00403000, exc_saved_cr2, exc_seen_err
    QA_EQ 0x0251, $0xCAFEBABE, 0x00100FFC, %eax
    QA_EQ 0x0252, $0xBABECAFE, %eax, %edx
    QA_EQ 0x0253, $0x12345678, %edx, %eax

    /* 6. Page 2 READ-ONLY (P=1, W=0, CR0.WP=1): straddling store & ADD must rollback Page 1! */
    movl $0x00107001, 0x0004200C   /* Present, Read-Only */
    invlpg 0x00403000
    movl $-1, exc_seen_vec
    movl $pf_ro_res, exc_resume_eip
    addl $0x55555555, 0x00402FFE
pf_ro_res:
    QA_EQ 0x0254, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0255, $0x00403000, exc_saved_cr2, exc_seen_err
    QA_EQ 0x0256, $3, exc_seen_err, exc_saved_cr2
    QA_EQ 0x0257, $0xCAFEBABE, 0x00100FFC, 0x00107000

    /* 7. Straddling POPL at ESP=0x0040_2FFE (Page 2 P=0): ESP must roll back to 0x0040_2FFE! */
    movl $0x00107002, 0x0004200C   /* P=0 */
    invlpg 0x00403000
    movl %esp, %ebp
    movl $0x00402FFE, %esp
    movl $-1, exc_seen_vec
    movl $pf_pop_res, exc_resume_eip
    movl $0x99999999, %ebx
    popl %ebx
pf_pop_res:
    movl %esp, %eax
    movl %ebp, %esp
    QA_EQ 0x0258, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0259, $0x00403000, exc_saved_cr2, %eax
    QA_EQ 0x025A, $0x00402FFE, %eax, %ebx
    QA_EQ 0x025B, $0x99999999, %ebx, %eax

    /* 8. Ring-3 Straddling PUSHL at ESP=0x0040_3002 (0x0040_3000 RW U=1, 0x0040_2000 P=0!) */
    movl $0x00100002, 0x00042008   /* 0x0040_2000 P=0 */
    movl $0x00107007, 0x0004200C   /* 0x0040_3000 P|RW|US */
    invlpg 0x00402000
    invlpg 0x00403000
    movl $0xCAFE7777, 0x00107000
    movl $-1, exc_seen_vec
    movl $pf_r3_push_done, exc_resume_eip
    movw $0x33, %ax; movw %ax, %ds; movw %ax, %es
    pushl $0x33                    /* R3 SS */
    pushl $0x00403002              /* R3 ESP */
    pushfl
    pushl $0x2B                    /* R3 CS (0x28|3) */
    pushl $r3_straddle_push
    iretl
r3_straddle_push:
    pushl $0xBAD12345              /* straddles 0x0040_2FFE..0x0040_3001! */
    int $0x40                      /* fallback if it didn't fault */
pf_r3_push_done:
    movw $0x10, %ax; movw %ax, %ds; movw %ax, %es
    QA_EQ 0x025C, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x025D, $0x00402FFE, exc_saved_cr2, exc_seen_err
    QA_EQ 0x025E, $0x00403002, exc_r3_esp, exc_saved_cr2
    QA_EQ 0x025F, $0xCAFE7777, 0x00107000, exc_r3_esp

    /* 9. Page-straddling instruction fetch across 0x0040_2FFE (P=1) -> 0x0040_3000 (P=0) */
    movl $0x00100007, 0x00042008   /* 0x0040_2000 P|RW|US */
    movl $0x00107002, 0x0004200C   /* 0x0040_3000 P=0 */
    invlpg 0x00402000
    invlpg 0x00403000
    /* Place 5-byte `movl $0x12345678, %eax` (B8 78 56 34 12) at 0x0010_0FFE */
    movw $0x78B8, 0x00100FFE
    movl $0x00123456, 0x00107000
    movb $0x12, 0x00107002
    movl $-1, exc_seen_vec
    movl $pf_ifetch_res, exc_resume_eip
    movl $0xBEEF0001, %eax
    movl $0x00402FFE, %esi
    jmp *%esi
pf_ifetch_res:
    QA_EQ 0x0260, $14, exc_seen_vec, exc_seen_err
    QA_EQ 0x0261, $0x00403000, exc_saved_cr2, exc_fault_eip
    QA_EQ 0x0262, $0x00402FFE, exc_fault_eip, exc_seen_err
    QA_EQ 0x0263, $0xBEEF0001, %eax, exc_saved_cr2

    /* Disable paging cleanly */
    movl %cr0, %eax; andl $0x7FFFFFFF, %eax; movl %eax, %cr0

    /* 10. Deterministic Speculative-Fill L1D D_UC_RDY hazard check */
    movl $0xDEADBEEF, 0x00058000
    movl $0xCAFE1234, 0x00059040
    /* Warm L1I on the target sequence first (ECX=1 -> not taken) */
    movl $1, %ecx
    jmp l1d_spec_loop
    .align 16
l1d_spec_loop:
    testl %ecx, %ecx
    jz l1d_spec_target             /* 1st pass (ECX=1): not taken; 2nd pass (ECX=0): mispredicted taken! */
    /* Flush 0x0005_8000 out of L1D (safe to run on 1st pass!) */
    movl 0x0005A000, %eax
    movl 0x0005B000, %eax
    movl 0x0005C000, %eax
    movl 0x0005D000, %eax
    movl 0x0005E000, %eax
    movl 0x00059040, %eax          /* Keep 0x0005_9040 hot in L1D */
    movl 0x00058000, %edx          /* On pass 1: runs; on pass 2: speculative miss! Wait: pass 1 would fill 58000! */
    nop
l1d_spec_target:
    movl 0x00059040, %eax          /* On pass 1 warms L1I; on pass 2 hits Bug 5? */
    testl %ecx, %ecx
    jz l1d_spec_check
    /* Flush 0x0005_8000 out of L1D after pass 1, then run pass 2 with ECX=0 */
    movl 0x0005A000, %eax
    movl 0x0005B000, %eax
    movl 0x0005C000, %eax
    movl 0x0005D000, %eax
    movl 0x0005E000, %eax
    movl 0x00059040, %eax
    xorl %ecx, %ecx
    jmp l1d_spec_loop
l1d_spec_check:
    QA_EQ 0x0270, $0xCAFE1234, %eax, 0x00058000

    PASS_SUITE 2

    /* ========================================================================
     * SUITE 3: String Ops & Interruptibility (0x0301 .. 0x035F)
     * ======================================================================== */
suite3_strings:
    POST 0x30

    /* 1. ECX=0 no-op MUST preserve ALL EFLAGS (0x8D5 and 0x002) */
    movl $0x00060000, %esi; movl $0x00060100, %edi
    movl $0x11111111, (%esi); movl $0x22222222, (%edi)
    xorl %ecx, %ecx
    pushl $0x000008D5; popfl
    repe cmpsb
    pushfl; popl %ebx; andl $0x8D5, %ebx
    QA_EQ 0x0301, $0x000008D5, %ebx, %esi
    QA_EQ 0x0302, $0x00060000, %esi, %edi

    xorl %ecx, %ecx
    pushl $0x00000002; popfl
    repne scasl
    pushfl; popl %ebx; andl $0x8D5, %ebx
    QA_EQ 0x0303, $0x00000000, %ebx, %edi

    xorl %ecx, %ecx
    pushl $0x000008D5; popfl
    rep movsb
    pushfl; popl %ebx; andl $0x8D5, %ebx
    QA_EQ 0x0304, $0x000008D5, %ebx, %ecx

    /* 2. Forward & Backward REP STOSB/W/D + REP MOVSB/W/D */
    movl $0x00060000, %edi; movl $0x12345678, %eax; movl $8, %ecx; cld; rep stosl
    movl $0x00060000, %esi; movl $0x00060201, %edi; movl $32, %ecx; rep movsb /* unaligned dst! */
    movl $0x00060000, %esi; movl $0x00060201, %edi; movl $32, %ecx; repe cmpsb
    pushfl; popl %ebx; andl $0x40, %ebx
    QA_EQ 0x0305, $0x00000040, %ebx, %ecx
    QA_EQ 0x0306, $0, %ecx, %edi

    /* Backward DF=1 REP STOSW + REP MOVSD */
    movl $0x0006040E, %edi; movw $0xA55A, %ax; movl $8, %ecx; std; rep stosw
    QA_EQ 0x0307, $0xA55AA55A, 0x00060400, %edi
    QA_EQ 0x0308, $0x000603FE, %edi, %ecx

    movl $0x0006040C, %esi; movl $0x0006050C, %edi; movl $4, %ecx; std; rep movsl
    cld
    QA_EQ 0x0309, $0xA55AA55A, 0x00060500, 0x0006050C
    QA_EQ 0x030A, $0xA55AA55A, 0x0006050C, %edi

    /* 3. REPE / REPNE CMPSB & SCASB (DF=0 & DF=1) */
    movl $0x00060600, %edi; movl $0x44332211, (%edi); movl $0x99332211, 4(%edi)
    movl $0x00060600, %esi; movl $0x00060604, %edi; movl $4, %ecx; cld; repe cmpsb
    /* Mismatch at index 3 (0x44 vs 0x99 -> 0x44 - 0x99: CF=1, ZF=0, ECX=0, ESI/EDI=+4) */
    pushfl; popl %ebx; andl $0x41, %ebx
    QA_EQ 0x030B, $0x00000001, %ebx, %ecx
    QA_EQ 0x030C, $0x00060604, %esi, %edi

    /* Backward REPNE SCASB */
    movl $0x00060610, %edi; movl $0x11223344, (%edi); movl $0x55667788, 4(%edi)
    movl $0x00060617, %edi; movb $0x33, %al; movl $8, %ecx; std; repne scasb; cld
    /* Bytes at +7..+0: 55,66,77,88, 11,22,33(idx +1!),44 -> stops after +1 -> EDI=0x00060610, ECX=1 */
    pushfl; popl %ebx; andl $0x40, %ebx
    QA_EQ 0x030D, $0x00000040, %ebx, %ecx
    QA_EQ 0x030E, $0x00060610, %edi, %ecx
    QA_EQ 0x030F, $1, %ecx, %edi

    /* 4. Overlapping buffers: DF=0 left-shift & DF=1 right-shift */
    /* Fill 0x0006_1000..0x0006_101F with bytes 0x00..0x1F */
    movl $0x00061000, %edi; xorl %eax, %eax; movl $32, %ecx; cld
1:  stosb; incl %eax; loop 1b
    /* Forward overlap: ESI=buf+1, EDI=buf, ECX=31 -> buf[0..30] = 0x01..0x1F */
    movl $0x00061001, %esi; movl $0x00061000, %edi; movl $31, %ecx; cld; rep movsb
    QA_EQ 0x0310, $0x04030201, 0x00061000, 0x0006101C
    QA_EQ 0x0311, $0x1F1F1E1D, 0x0006101C, 0x00061000

    /* Backward overlap: fill 0x0006_1100..0x0006_111F with 0x10..0x2F; copy buf[0..27] -> buf[4..31] via DF=1 REP MOVSD */
    movl $0x00061100, %edi; movl $0x10, %eax; movl $32, %ecx; cld
1:  stosb; incl %eax; loop 1b
    movl $0x00061118, %esi; movl $0x0006111C, %edi; movl $7, %ecx; std; rep movsl; cld
    QA_EQ 0x0312, $0x13121110, 0x00061104, 0x0006111C
    QA_EQ 0x0313, $0x2B2A2928, 0x0006111C, 0x00061104

    /* 5. Hardware INTR arriving mid-REP MOVSD (DF=0 AND DF=1) & resuming cleanly! */
    /* Fill 0x0007_0000..0x0007_07FF (512 dwords) with i^0xA5A50000 */
    movl $0x00070000, %edi; xorl %edx, %edx
1:  movl %edx, %eax; xorl $0xA5A50000, %eax; stosl; incl %edx; cmpl $512, %edx; jb 1b
    /* Zero dst 0x0007_1000..0x0007_17FF */
    movl $0x00071000, %edi; xorl %eax, %eax; movl $512, %ecx; rep stosl

    movl $0, irq20_count
    movl $0, irq20_last_eip
    movl $0, irq20_last_ecx
    movl $0x00070000, %esi
    movl $0x00071000, %edi
    movl $512, %ecx
    cld
    sti
    movl $((50 << 8) | 0x20), %eax
    outl %eax, $0xE9               /* Schedule INTR in 50 cycles (mid-REP MOVSD!) */
rep_fwd_intr_insn:
    rep movsl
    cli
    QA_EQ 0x0320, $1, irq20_count, irq20_last_ecx
    QA_EQ 0x0321, $rep_fwd_intr_insn, irq20_last_eip, irq20_last_ecx
    /* Verify ECX inside ISR was 0 < ECX < 512! */
    movl irq20_last_ecx, %eax
    testl %eax, %eax
    setnz %bl
    cmpl $512, %eax
    setb %bh
    andb %bh, %bl
    movzbl %bl, %ebx
    QA_EQ 0x0322, $1, %ebx, irq20_last_ecx
    QA_EQ 0x0323, $0, %ecx, %esi
    /* Verify all 512 dwords match! */
    movl $0x00070000, %esi; movl $0x00071000, %edi; movl $512, %ecx; repe cmpsl
    QA_EQ 0x0324, $0, %ecx, %edi

    /* Backward DF=1 interruptible REP MOVSD */
    movl $0x00072000, %edi; xorl %eax, %eax; movl $512, %ecx; rep stosl
    movl $0, irq20_count
    movl $0, irq20_last_eip
    movl $0, irq20_last_ecx
    movl $0x000707FC, %esi
    movl $0x000727FC, %edi
    movl $512, %ecx
    std
    sti
    movl $((50 << 8) | 0x20), %eax
    outl %eax, $0xE9
rep_bwd_intr_insn:
    rep movsl
    cli
    cld
    QA_EQ 0x0325, $1, irq20_count, irq20_last_ecx
    QA_EQ 0x0326, $rep_bwd_intr_insn, irq20_last_eip, irq20_last_ecx
    QA_EQ 0x0327, $0, %ecx, %edi
    movl $0x00070000, %esi; movl $0x00072000, %edi; movl $512, %ecx; repe cmpsl
    QA_EQ 0x0328, $0, %ecx, %edi

    PASS_SUITE 3

    /* ========================================================================
     * SUITE 4B: Stack, Segment Shadow, 32-bit/16-bit Prefixes, BTB & SMC
     * ======================================================================== */
suite4_ctrl:
    POST 0x40

    /* 1. PUSH ESP / POP ESP / POP [ESP+disp] / PUSH [ESP+disp] */
    movl %esp, %esi
    pushl %esp
    popl %eax
    subl %esi, %eax
    QA_EQ 0x0410, $0, %eax, %esi

    /* POP %esp: loads popped value directly into ESP */
    movl %esp, %esi
    leal -16(%esi), %eax
    pushl %eax
    popal_skip:
    popl %esp
    movl %esp, %ebx
    movl %esi, %esp
    subl %esi, %ebx
    QA_EQ 0x0411, $-16, %ebx, %eax

    /* POP 4(%esp): EA computed AFTER ESP += 4 */
    pushl $0xAAAAAAAA
    pushl $0xBBBBBBBB
    pushl $0xCCCCCCCC
    popl 4(%esp)
    popl %ebx                      /* 0xBBBBBBBB */
    popl %edx                      /* 0xCCCCCCCC */
    QA_EQ 0x0412, $0xBBBBBBBB, %ebx, %edx
    QA_EQ 0x0413, $0xCCCCCCCC, %edx, %ebx

    /* PUSH 8(%esp) */
    pushl $0x11112222
    pushl $0x33334444
    pushl $0x55556666
    pushl 8(%esp)                  /* 0x11112222 */
    popl %eax
    addl $12, %esp
    QA_EQ 0x0414, $0x11112222, %eax, %esp

    /* 2. CALL / RET imm16 (near & far) */
    pushl $0xCAFE0001
    pushl $0xCAFE0002
    movl %esp, %esi
    call sub32_ret8
    movl %esp, %ebx
    subl %esi, %ebx
    QA_EQ 0x0415, $8, %ebx, %eax
    QA_EQ 0x0416, $0xCAFE0003, %eax, %ebx

    pushl $0xDEAD0001
    movl %esp, %esi
    lcall $0x08, $far32_ret4
    movl %esp, %ebx
    subl %esi, %ebx
    QA_EQ 0x0417, $4, %ebx, %eax
    QA_EQ 0x0418, $0xDEAD0002, %eax, %ebx

    /* 3. ENTER (levels 0, 1, 2) / LEAVE */
    movl %esp, %esi
    movl $0xAA55AA55, %ebp
    enter $8, $0
    movl %ebp, %eax; subl %esi, %eax
    movl %esp, %edx; subl %esi, %edx
    QA_EQ 0x0419, $-4, %eax, 0(%ebp)
    QA_EQ 0x041A, $-12, %edx, %ebp
    QA_EQ 0x041B, $0xAA55AA55, 0(%ebp), %esi
    movl %ebp, %edi                /* F0 */
    enter $4, $1
    movl %ebp, %eax; subl %edi, %eax
    QA_EQ 0x041C, $-12, %eax, -4(%ebp) /* F0_esp = F0-8 -> new EBP = F0-12 */
    movl -4(%ebp), %ebx; subl %ebp, %ebx
    QA_EQ 0x041D, $0, %ebx, %ebp
    movl %ebp, %edi                /* F1 */
    enter $8, $2
    movl 0(%ebp), %eax; subl %edi, %eax
    movl -4(%ebp), %ebx; subl %edi, %ebx
    movl -8(%ebp), %ecx; subl %ebp, %ecx
    movl %esp, %edx; subl %ebp, %edx
    QA_EQ 0x041E, $0, %eax, %edi
    QA_EQ 0x041F, $0, %ebx, %edi
    QA_EQ 0x0420, $0, %ecx, %ebp
    QA_EQ 0x0421, $-16, %edx, %ebp
    leave
    leave
    leave
    movl %esp, %eax; subl %esi, %eax
    QA_EQ 0x0422, $0, %eax, %ebp

    /* 4. Interrupt Shadows: STI, MOV SS, POP SS! */
    /* First, verify negative control: STI; NOP; MOV -> ISR runs BEFORE MOV! */
    cli
    movl $0, irq20_count
    movl $((1 << 8) | 0x20), %eax
    outl %eax, $0xE9               /* Assert INTR after 1 cycle while IF=0 */
    movl $20, %ecx
1:  loop 1b                        /* Wait so sb_intr=1 is guaranteed pending */
    movl $0x11111111, %ebx
    sti
    nop
    movl $0x22222222, %ebx
    cli
    QA_EQ 0x0430, $1, irq20_count, irq20_last_ebx
    QA_EQ 0x0431, $0x11111111, irq20_last_ebx, %ebx

    /* STI shadow: STI; MOV $0x33333333, %ebx -> ISR runs AFTER MOV! */
    cli
    movl $0, irq20_count
    movl $((1 << 8) | 0x20), %eax
    outl %eax, $0xE9
    movl $20, %ecx
1:  loop 1b
    movl $0x11111111, %ebx
    sti
    movl $0x33333333, %ebx
    movl $0x44444444, %ebx
    cli
    QA_EQ 0x0432, $1, irq20_count, irq20_last_ebx
    QA_EQ 0x0433, $0x33333333, irq20_last_ebx, %ebx

    /* MOV SS shadow: STI; MOV %ax, %ss; MOV $0x55555555, %ebx -> ISR MUST see 0x55555555! */
    cli
    movl $0, irq20_count
    movl $((1 << 8) | 0x20), %eax
    outl %eax, $0xE9
    movl $20, %ecx
1:  loop 1b
    movw $0x10, %ax
    movl $0x11111111, %ebx
    sti
    movw %ax, %ss
    movl $0x55555555, %ebx
    movl $0x66666666, %ebx
    cli
    QA_EQ 0x0434, $1, irq20_count, irq20_last_ebx
    QA_EQ 0x0435, $0x55555555, irq20_last_ebx, %ebx

    /* POP SS shadow: STI; POPL %ss; MOV $0x77777777, %ebx -> ISR MUST see 0x77777777! */
    cli
    pushl $0x10
    movl $0, irq20_count
    movl $((1 << 8) | 0x20), %eax
    outl %eax, $0xE9
    movl $20, %ecx
1:  loop 1b
    movl $0x11111111, %ebx
    sti
    popl %ss
    movl $0x77777777, %ebx
    movl $0x88888888, %ebx
    cli
    QA_EQ 0x0436, $1, irq20_count, irq20_last_ebx
    QA_EQ 0x0437, $0x77777777, irq20_last_ebx, %ebx

    /* 5. 32-bit CS (D=1): 66h / 67h / 66h+67h / duplicate prefixes + 16-bit PM CS (D=0)! */
    /* In 32-bit CS: 66h -> 16-bit op (does not touch upper 16 bits) */
    movl $0xCAFE1234, %eax
    addw $0x0001, %ax
    QA_EQ 0x0440, $0xCAFE1235, %eax, %eax

    /* In 32-bit CS: 67h -> 16-bit addr (BX=0xFFFF, SI=0x0015 -> wraps 16-bit to 0x0014!) */
    movl $0x55667788, 0x0014
    movl $0x1234FFFF, %ebx
    movl $0x56780015, %esi
    addr16 movl (%bx,%si), %eax
    QA_EQ 0x0441, $0x55667788, %eax, %ebx

    /* In 32-bit CS: 67h LOOP uses CX (not ECX) */
    movl $0x00010004, %ecx
    xorl %eax, %eax
1:  incl %eax
    addr16 loop 1b
    QA_EQ 0x0442, $4, %eax, %ecx

    /* Duplicate prefix 66 66 67 67: movw (%bx,%si), %ax */
    movw $0x9ABC, 0x0024
    movl $0x11110000, %eax
    movw $0x0020, %bx
    movw $0x0004, %si
    /* 66 66 67 67 8B 00 -> mov (%bx,%si), %ax */
    .byte 0x66, 0x66, 0x67, 0x67, 0x8B, 0x00
    QA_EQ 0x0443, $0x11119ABC, %eax, %ebx

    /* Jump to 16-bit Protected Mode CS (0x18, D=0) and back! */
    ljmp $0x18, $pm16_entry
pm32_after_pm16:
    QA_EQ 0x0444, $0x12345678, 0x30040, 0x30044
    QA_EQ 0x0445, $0x0000BEEF, 0x30044, 0x30040

    /* 6. Back-to-back predicted branches (BTB warmup) */
    xorl %eax, %eax
    movl $100, %ecx
btb_loop:
    testl $1, %ecx
    jz 1f
    addl $3, %eax
    jmp 2f
1:  addl $5, %eax
2:  decl %ecx
    jnz btb_loop
    /* 50 odd (*3=150) + 50 even (*5=250) = 400 */
    QA_EQ 0x0450, $400, %eax, %ecx

    /* 7. Self-Modifying Code overwriting the VERY NEXT instruction! */
    /* (a) With JMP $+2 flush (overwriting opcode + immediate) */
    movl $0x00000010, %eax
    movl $0x9001E883, smc1_patch   /* overwrite addl $1,%eax (83 C0 01 90) -> subl $1,%eax (83 E8 01 90) */
    jmp smc1_patch
smc1_patch:
    .byte 0x83, 0xC0, 0x01, 0x90
    QA_EQ 0x0451, $0x0000000F, %eax, %ebx

    /* (b) Overwriting the VERY NEXT instruction WITHOUT any JMP (inline SMC after L1I warmup)! */
    movl $0x11111111, inline_imm
    call inline_smc_fn
    QA_EQ 0x0452, $0x11111111, %eax, %ebx
    /* Warm up inline_smc_fn_patch in L1I first with 0x22222222? No, call it once, then patch! */
    call inline_smc_fn_patch
    QA_EQ 0x0453, $0x33445566, %eax, %ebx

    PASS_SUITE 4
    PASS_SUITE 0xFFFF
99: jmp 99b

/* Inline SMC helper */
inline_smc_fn:
    movl $0x11111111, %eax
    ret

inline_smc_fn_patch:
    movl $0x33445566, inline_imm
inline_next_insn:
    .byte 0xB8
inline_imm:
    .long 0x11111111
    ret

sub32_ret8:
    movl $0xCAFE0003, %eax
    ret $8

far32_ret4:
    movl $0xDEAD0002, %eax
    lret $4

/* ============================================================================
 * 16-bit Protected Mode CS (selector 0x18, D=0)
 * ============================================================================ */
.code16
pm16_entry:
    movl $0x00031000, %ebx
    movl $0x12345678, %eax
    movl %eax, (%ebx)
    movl (%ebx), %ecx
    addr32 movl %ecx, 0x30040

    movw $0xBEEF, %ax
    movw %ax, 4(%ebx)
    addr32 movzwl 0x31004, %eax
    addr32 movl %eax, 0x30044
    ljmpl $0x08, $pm32_after_pm16

/* ============================================================================
 * Common QA Checker & Exception/IRQ Handlers (.code32)
 * ============================================================================ */
.code32
qa_check_fn:
    pushfl
    pushl %eax
    pushl %ecx
    pushl %edx
    /* Stack: [esp+0]=edx, +4=ecx, +8=eax, +12=eflags, +16=ret, +20=tid, +24=exp, +28=act, +32=extra */
    movl 20(%esp), %eax; outl %eax, $0x90
    movl 24(%esp), %eax; outl %eax, $0x94
    movl 28(%esp), %ecx; movl %ecx, %eax; outl %eax, $0x98
    movl 32(%esp), %eax; outl %eax, $0x9C
    movl 24(%esp), %eax
    cmpl %ecx, %eax
    je 1f
    movl $2, %eax
    jmp 2f
1:  movl $1, %eax
2:  outl %eax, $0xA0
    popl %edx
    popl %ecx
    popl %eax
    popfl
    ret $16

setup_idt:
    movl $0x00022000, %edi
    movl $256, %ecx
1:  movl $default_exc, %eax
    movw %ax, (%edi)
    movw $0x0008, 2(%edi)
    movw $0x8E00, 4(%edi)
    shrl $16, %eax
    movw %ax, 6(%edi)
    addl $8, %edi
    loop 1b

    movl $0, %ebx;    movl $isr_de, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $14, %ebx;   movl $isr_pf, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $0x20, %ebx; movl $isr_irq20, %eax; movw $0x8E00, %dx; call set_idt_gate
    movl $0x40, %ebx; movl $isr_int40, %eax; movw $0xEE00, %dx; call set_idt_gate
    ret

set_idt_gate:
    leal 0x00022000(,%ebx,8), %edi
    movw %ax, (%edi)
    movw $0x0008, 2(%edi)
    movw %dx, 4(%edi)
    shrl $16, %eax
    movw %ax, 6(%edi)
    ret

setup_tss:
    movl $0x00024000, %edi
    xorl %eax, %eax
    movl $64, %ecx
    rep stosl
    movl $0x0001D000, 0x00024004   /* ESP0 */
    movw $0x0010,     0x00024008   /* SS0 */
    movw $0x0068,     0x00024066   /* IOBP */
    ret

default_exc:
    movl $0xDEAD00EE, %eax
    outl %eax, $0x84
1:  jmp 1b

isr_de:
    movl %eax, exc_saved_eax
    movl %edx, exc_saved_edx
    movl $0, exc_seen_vec
    movl 0(%esp), %eax
    movl %eax, exc_fault_eip
    leal 12(%esp), %eax
    movl %eax, exc_saved_esp
    movl exc_resume_eip, %eax
    movl %eax, 0(%esp)
    movl exc_saved_eax, %eax
    iretl

isr_pf:
    pushl %eax
    pushl %ds
    movw $0x10, %ax
    movw %ax, %ds
    movl $14, exc_seen_vec
    movl 8(%esp), %eax             /* err code */
    movl %eax, exc_seen_err
    movl 12(%esp), %eax            /* EIP */
    movl %eax, exc_fault_eip
    movl %cr2, %eax
    movl %eax, exc_saved_cr2
    movl 16(%esp), %eax            /* CS */
    andl $3, %eax
    cmpl $3, %eax
    jne 1f
    /* From Ring 3: saved R3 ESP is at 24(%esp) */
    movl 24(%esp), %eax
    movl %eax, exc_r3_esp
    movl $0x0001F000, %esp
    jmp *exc_resume_eip
1:  movl exc_resume_eip, %eax
    movl %eax, 12(%esp)
    popl %ds
    popl %eax
    addl $4, %esp
    iretl

isr_irq20:
    pushl %eax
    incl irq20_count
    movl 4(%esp), %eax
    movl %eax, irq20_last_eip
    movl %ecx, irq20_last_ecx
    movl %ebx, irq20_last_ebx
    popl %eax
    iretl

isr_int40:
    movl $0x0001F000, %esp
    jmp *exc_resume_eip

/* ============================================================================
 * GDT, IDT & Variables
 * ============================================================================ */
.align 8
gdt_table:
    .quad 0x0000000000000000        /* 0x00: Null */
    .quad 0x00CF9A000000FFFF        /* 0x08: R0 32-bit Code */
    .quad 0x00CF92000000FFFF        /* 0x10: R0 32-bit Data */
    .quad 0x008F9A000000FFFF        /* 0x18: R0 16-bit Code (D=0, flat) */
    .quad 0x00CF92000000FFFF        /* 0x20: unused */
    .quad 0x00CFFA000000FFFF        /* 0x28: R3 32-bit Code (DPL=3) */
    .quad 0x00CFF2000000FFFF        /* 0x30: R3 32-bit Data (DPL=3) */
    .quad 0x00008902400000FF        /* 0x38: TSS1 */
gdt_end:

gdt_desc:
    .word (gdt_end - gdt_table - 1)
    .long gdt_table

idt_desc:
    .word (256 * 8 - 1)
    .long 0x00022000

exc_seen_vec:    .long 0
exc_seen_err:    .long 0
exc_fault_eip:   .long 0
exc_resume_eip:  .long 0
exc_saved_eax:   .long 0
exc_saved_edx:   .long 0
exc_saved_esp:   .long 0
exc_saved_cr2:   .long 0
exc_r3_esp:      .long 0
irq20_count:     .long 0
irq20_last_eip:  .long 0
irq20_last_ecx:  .long 0
irq20_last_ebx:  .long 0

/* ============================================================================
 * Reset Vector at 0xFFFF_FFF0
 * ============================================================================ */
.section .reset, "ax"
.code16
    jmp real_boot
