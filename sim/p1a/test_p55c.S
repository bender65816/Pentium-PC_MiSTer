/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (c) 2026 bender
 *
 * Comprehensive bare-metal x86 test ROM for P55C integer core + 256 KB L2 cache.
 * Assembled with GNU as --32; linked at 0x2000 (ROM 0xFFFF_2000, copied to RAM 0x2000).
 * Reference: Intel Pentium Processor Family Developer's Manual (241428 / 243192).
 */

.macro POST val
    movb $\val, %al
    outb %al, $0x80
.endm

.macro PASS tid
    movl $(0xCAFE0000 | \tid), %eax
    outl %eax, $0x84
.endm

.macro FAIL code
    movl $(0xDEAD0000 | \code), %eax
    outl %eax, $0x84
99: jmp 99b
.endm

/* ============================================================================
 * 16-bit Real Mode Boot & Tests 1-3 (Reset, ALU/BCD/MUL/DIV/Unaligned, Strings/A20)
 * ============================================================================ */
.section .text
.code16

real_boot:
    /* EDX must hold P55C stepping 0x0000_0543 from hardware reset */
    cmpl $0x00000543, %edx
    je 1f
    FAIL 0x0001
1:
    POST 0x01
    /* Enable L1/L2 caches (clear CR0.CD and CR0.NW) */
    movl %cr0, %eax
    andl $0x9FFFFFFF, %eax
    movl %eax, %cr0
    /* Setup real-mode stack at 0x0000:0x1E00 and copy ROM 0x2000..0x3FFF -> RAM 0x2000 */
    xorw %ax, %ax
    movw %ax, %ss
    movw $0x1E00, %sp
    movw %ax, %es
    movw %ax, %ds
    movw $0x2000, %si
    movw $0x2000, %di
    movw $0x0800, %cx
    cld
    rep cs movsl

    ljmp $0x0000, $ram_main

ram_main:
    PASS 1

    /* ------------------------------------------------------------------------
     * Test 2: Real-Mode 8/16/32 ALU, Shifts, Bit Ops, BCD, MUL/IMUL, DIV/IDIV,
     *         0-cycle Load-Use, Store-Buffer Bypass & Unaligned Accesses
     * ------------------------------------------------------------------------ */
    POST 0x02

    /* 32-bit ADD / ADC / SUB / SBB / flags */
    movl $0x7FFFFFFF, %eax
    addl $1, %eax
    jno fail_t2
    jns fail_t2
    cmpl $0x80000000, %eax
    jne fail_t2

    movl $0xFFFFFFFF, %eax
    addl $1, %eax
    jnc fail_t2
    jnz fail_t2
    adcl $5, %eax
    cmpl $6, %eax
    jne fail_t2

    subl $10, %eax
    jnc fail_t2
    sbbl $0, %eax
    cmpl $0xFFFFFFFB, %eax
    jne fail_t2

    /* 8-bit high/low partial register forwarding (AH/AL) + MOVZX/MOVSX over dirty 32-bit GPRs */
    movl $0x11223344, %eax
    movb $0xAA, %al
    movb $0xBB, %ah
    cmpl $0x1122BBAA, %eax
    jne fail_t2

    movl $0xDEADBEEF, %esi
    movzbl %ah, %esi
    cmpl $0x000000BB, %esi
    jne fail_t2
    movl $0xDEADBEEF, %esi
    movsbl %al, %esi
    cmpl $0xFFFFFFAA, %esi
    jne fail_t2
    movl $0x12348005, 0x6010
    movl $0xDEADBEEF, %esi
    movzwl 0x6010, %esi
    cmpl $0x00008005, %esi
    jne fail_t2
    movswl 0x6010, %esi
    cmpl $0xFFFF8005, %esi
    jne fail_t2

    /* Barrel shifts, rotates, SHLD/SHRD, BT/BTS/BTR/BTC, BSF/BSR, BSWAP */
    movl $0x12345678, %eax
    bswap %eax
    cmpl $0x78563412, %eax
    jne fail_t2

    movl $0x80000001, %eax
    roll $1, %eax
    jnc fail_t2
    cmpl $0x00000003, %eax
    jne fail_t2

    movl $0xF0000000, %eax
    sarl $4, %eax
    cmpl $0xFF000000, %eax
    jne fail_t2

    movl $0x12345678, %eax
    movl $0xABCDEF01, %ebx
    shldl $8, %ebx, %eax
    cmpl $0x345678AB, %eax
    jne fail_t2
    shrdl $8, %ebx, %eax
    cmpl $0x01345678, %eax
    jne fail_t2

    movl $0x00100020, %eax
    bsfl %eax, %ecx
    cmpl $5, %ecx
    jne fail_t2
    bsrl %eax, %edx
    cmpl $20, %edx
    jne fail_t2

    btsl $3, %eax
    jc fail_t2
    btcl $3, %eax
    jnc fail_t2
    btrl $20, %eax
    jnc fail_t2
    cmpl $0x00000020, %eax
    jne fail_t2

    /* BCD: DAA, DAS, AAA, AAS, AAM, AAD */
    movw $0x0029, %ax
    addb $0x18, %al
    daa
    cmpb $0x47, %al
    jne fail_t2

    movw $0x0047, %ax
    subb $0x18, %al
    das
    cmpb $0x29, %al
    jne fail_t2

    movw $0x0009, %ax
    addb $0x08, %al
    aaa
    cmpw $0x0107, %ax
    jne fail_t2

    movw $0x0025, %ax
    aam
    cmpw $0x0307, %ax
    jne fail_t2
    aad
    cmpw $0x0025, %ax
    jne fail_t2

    /* 2-cycle DSP MUL/IMUL (32x32->64 + 3-op IMUL) */
    movl $0x12345678, %eax
    movl $0x9ABCDEF0, %ebx
    mull %ebx
    cmpl $0x242D2080, %eax
    jne fail_t2
    cmpl $0x0B00EA4E, %edx
    jne fail_t2

    movl $-100000, %eax
    movl $30000, %ebx
    imull %ebx
    cmpl $-3000000000, %eax
    jne fail_t2
    cmpl $0xFFFFFFFF, %edx
    jne fail_t2

    imull $7, %ebx, %ecx
    cmpl $210000, %ecx
    jne fail_t2

    /* Radix-4 DIV/IDIV (unsigned 64/32 & signed 64/32) */
    movl $0x00000001, %edx
    movl $0x00000007, %eax
    movl $0x00000010, %ebx
    divl %ebx
    cmpl $0x10000000, %eax
    jne fail_t2
    cmpl $7, %edx
    jne fail_t2

    movl $-1000003, %eax
    cdq
    movl $1000, %ebx
    idivl %ebx
    cmpl $-1000, %eax
    jne fail_t2
    cmpl $-3, %edx
    jne fail_t2

    /* 0-cycle load-use + Store Buffer bypass + unaligned 8B-crossing load/store */
    movl $0x00006006, %ebx          /* offset 6 crosses 8-byte boundary! */
    movl $0xDEADBEEF, (%ebx)
    movl (%ebx), %eax               /* Immediate SB bypass across 8B boundary! */
    addl (%ebx), %eax               /* 0-cycle load-use ALU reg, [mem] */
    cmpl $0xBD5B7DDE, %eax
    jne fail_t2

    PASS 2
    jmp test3_start

fail_t2:
    outl %eax, $0xF4
    FAIL 0x0002

    /* ------------------------------------------------------------------------
     * Test 3: Strings (REP MOVS/STOS/CMPS/SCAS), Stack/PUSHA/POPA/ENTER/LEAVE,
     *         XCHG/XADD/CMPXCHG, Control Flow, and A20M# Masking
     * ------------------------------------------------------------------------ */
test3_start:
    POST 0x03

    /* 16-bit Real-Mode backward LOOP & JCXZ EIP wraparound check */
    xorl %eax, %eax
    movw $5, %cx
1:  incl %eax
    loop 1b
    cmpl $5, %eax
    jne fail_t3
    jcxz 2f
    jmp fail_t3
2:

    /* REP STOSD & REP MOVSD & REPE CMPSD */
    movw $0x6100, %di
    movl $0xA5A55A5A, %eax
    movw $8, %cx
    cld
    rep stosl

    movw $0x6100, %si
    movw $0x6200, %di
    movw $8, %cx
    rep movsl

    movw $0x6100, %si
    movw $0x6200, %di
    movw $8, %cx
    repe cmpsl
    jne fail_t3
    testw %cx, %cx
    jnz fail_t3

    /* REPNE SCASB */
    movb $0x77, 0x6205
    movw $0x6200, %di
    movb $0x77, %al
    movw $16, %cx
    repne scasb
    jne fail_t3
    cmpw $0x6206, %di
    jne fail_t3

    /* PUSHA / POPA / ENTER / LEAVE / CALL / RET imm16 */
    movl $0x11111111, %eax
    movl $0x22222222, %ebx
    movl $0x33333333, %ecx
    movl $0x44444444, %edx
    pushal
    xorl %eax, %eax
    xorl %ebx, %ebx
    xorl %ecx, %ecx
    xorl %edx, %edx
    popal
    cmpl $0x11111111, %eax
    jne fail_t3
    cmpl $0x44444444, %edx
    jne fail_t3

    pushw $0x1234
    call sub_ret_imm
    cmpw $0x5678, %ax
    jne fail_t3

    /* XCHG / XADD / CMPXCHG */
    movl $0x100, 0x6300
    movl $0x50, %eax
    xaddl %eax, 0x6300
    cmpl $0x100, %eax
    jne fail_t3
    cmpl $0x150, 0x6300
    jne fail_t3

    movl $0x150, %eax
    movl $0x200, %ebx
    cmpxchgl %ebx, 0x6300
    jnz fail_t3
    cmpl $0x200, 0x6300
    jne fail_t3

    movl $0x999, %eax
    movl $0x300, %ebx
    cmpxchgl %ebx, 0x6300
    jz fail_t3
    cmpl $0x200, %eax
    jne fail_t3

    /* Real-mode A20M# test using 0xFFFF:0x0020 (0x100010) vs 0x0000:0x0010 */
    movl $0x11223344, 0x0500        /* safe low RAM slot 0x0500 */
    movw $0xFFFF, %ax
    movw %ax, %es
    movl $0x55667788, %es:0x0510    /* linear 0x100500 with A20 enabled */
    cmpl $0x11223344, 0x0500
    jne fail_t3

    /* Now assert A20M# = 0 (port 0xEC <- 0): 0x100500 aliases 0x000500! */
    movb $0, %al
    outb %al, $0xEC
    movl %es:0x0510, %eax
    cmpl $0x11223344, %eax
    jne fail_t3

    /* Restore A20M# = 1 */
    movb $1, %al
    outb %al, $0xEC
    xorw %ax, %ax
    movw %ax, %es

    PASS 3
    jmp enter_pmode

sub_ret_imm:
    enter $8, $0
    movw $0x5678, %ax
    leave
    ret $2

fail_t3:
    FAIL 0x0003

/* ============================================================================
 * Switch to 32-bit Protected Mode (CR0.PE = 1)
 * ============================================================================ */
enter_pmode:
    cli
    lgdt gdt_desc
    movl %cr0, %eax
    orl $1, %eax
    movl %eax, %cr0
    ljmpl $0x08, $pm32_entry

/* ============================================================================
 * 32-bit Protected Mode Tests 4-10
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

    /* Build IDT at 0x00022000 (256 entries x 8 bytes) */
    call setup_idt
    lidt idt_desc

    /* Setup TSS1 (0x00024000) & TSS2 (0x00025000) and load TR = 0x38 */
    call setup_tss
    movw $0x38, %ax
    ltr %ax

    /* ------------------------------------------------------------------------
     * Test 4: P55C CPUID, CMPXCHG8B (+ #UD before lock), RDTSC, RDPMC,
     *         RDMSR/WRMSR, MOV TRn (#UD), CR4 Mask (#GP), DR0..7 + CR4.DE
     * ------------------------------------------------------------------------ */
    POST 0x04

    /* CPUID Leaf 0: EAX=1, "GenuineIntel" */
    xorl %eax, %eax
    cpuid
    cmpl $1, %eax
    jne fail_t4
    cmpl $0x756E6547, %ebx
    jne fail_t4
    cmpl $0x49656E69, %edx
    jne fail_t4
    cmpl $0x6C65746E, %ecx
    jne fail_t4

    /* CPUID Leaf 1: EAX=0x0000_0543, EDX=0x0080_01BF */
    movl $1, %eax
    cpuid
    cmpl $0x00000543, %eax
    jne fail_t4
    cmpl $0x008001BF, %edx
    jne fail_t4

    /* CMPXCHG8B match & mismatch */
    movl $0x11223344, 0x00026000
    movl $0x55667788, 0x00026004
    movl $0x11223344, %eax
    movl $0x55667788, %edx
    movl $0xAABBCCDD, %ebx
    movl $0xEEFF0011, %ecx
    lock cmpxchg8b 0x00026000
    jnz fail_t4
    cmpl $0xAABBCCDD, 0x00026000
    jne fail_t4
    cmpl $0xEEFF0011, 0x00026004
    jne fail_t4

    /* Mismatch loads memory into EDX:EAX */
    xorl %eax, %eax
    xorl %edx, %edx
    cmpxchg8b 0x00026000
    jz fail_t4
    cmpl $0xAABBCCDD, %eax
    jne fail_t4
    cmpl $0xEEFF0011, %edx
    jne fail_t4

    /* LOCK CMPXCHG8B EAX (F0 0F C7 C8): MUST #UD BEFORE asserting lock! */
    movl $0x600D0001, %eax
    outl %eax, $0x84                /* Tell TB to watch cpu_req_lock! */
    movl $0, exc_seen_vec
    movl $cx8_ud_resume, exc_resume_eip
    .byte 0xF0, 0x0F, 0xC7, 0xC8
cx8_ud_resume:
    movl $0x600D0000, %eax
    outl %eax, $0x84
    cmpl $6, exc_seen_vec
    jne fail_t4

    /* 486 MOV TR3, EAX (0F 26 D8) & MOV EAX, TR3 (0F 24 D8) -> #UD! */
    movl $0, exc_seen_vec
    movl $tr_ud_1, exc_resume_eip
    .byte 0x0F, 0x26, 0xD8
tr_ud_1:
    cmpl $6, exc_seen_vec
    jne fail_t4

    movl $0, exc_seen_vec
    movl $tr_ud_2, exc_resume_eip
    .byte 0x0F, 0x24, 0xD8
tr_ud_2:
    cmpl $6, exc_seen_vec
    jne fail_t4

    /* RDTSC monotonic */
    rdtsc
    movl %eax, %esi
    nop
    nop
    rdtsc
    cmpl %esi, %eax
    jbe fail_t4

    /* WRMSR / RDMSR (CESR 0x11, CTR0 0x12, TR2 0x04) + RDPMC */
    movl $0x11, %ecx
    movl $0x000000D6, %eax          /* Enable CTR0 counting instructions */
    xorl %edx, %edx
    wrmsr
    rdmsr
    cmpl $0x000000D6, %eax
    jne fail_t4

    movl $0x12, %ecx
    movl $0x12345600, %eax
    xorl %edx, %edx
    wrmsr
    nop
    nop
    xorl %ecx, %ecx
    rdpmc
    cmpl $0x12345600, %eax
    jbe fail_t4

    /* Invalid MSR (ECX=0x99) -> #GP(0) */
    movl $0, exc_seen_vec
    movl $msr_gp_resume, exc_resume_eip
    movl $0x99, %ecx
    rdmsr
msr_gp_resume:
    cmpl $13, exc_seen_vec
    jne fail_t4

    /* MOV CR4 valid (0x15F) vs invalid bit 5 (PAE=0x20 -> #GP(0)) */
    movl $0x0000015F, %eax
    movl %eax, %cr4
    movl %cr4, %ebx
    cmpl $0x0000015F, %ebx
    jne fail_t4

    movl $0, exc_seen_vec
    movl $cr4_gp_resume, exc_resume_eip
    movl $0x00000020, %eax
    movl %eax, %cr4
cr4_gp_resume:
    cmpl $13, exc_seen_vec
    jne fail_t4

    /* DR4 with CR4.DE=1 -> #UD; with CR4.DE=0 -> aliases DR6 */
    movl $0x00000008, %eax          /* CR4.DE = 1 */
    movl %eax, %cr4
    movl $0, exc_seen_vec
    movl $dr4_ud_resume, exc_resume_eip
    .byte 0x0F, 0x21, 0xE0          /* MOV EAX, DR4 */
dr4_ud_resume:
    cmpl $6, exc_seen_vec
    jne fail_t4

    xorl %eax, %eax                 /* CR4.DE = 0 */
    movl %eax, %cr4
    movl $0, exc_seen_vec
    .byte 0x0F, 0x21, 0xE0          /* MOV EAX, DR4 -> succeeds (aliases DR6) */
    cmpl $0, exc_seen_vec
    jne fail_t4

    PASS 4
    jmp test5_start

fail_t4:
    FAIL 0x0004

    /* ------------------------------------------------------------------------
     * Test 5: Protected Mode Rings (0 <-> 3), Call Gate, #NP/#SS/#GP/#TS,
     *         Hardware Task Switch (TSS1 <-> TSS2), and HLT + Hardware INTR
     * ------------------------------------------------------------------------ */
test5_start:
    POST 0x05

    /* #NP (vector 11) loading non-present DS selector 0x28 */
    movl $0, exc_seen_vec
    movl $np_resume, exc_resume_eip
    movw $0x28, %ax
    movw %ax, %es
np_resume:
    cmpl $11, exc_seen_vec
    jne fail_t5

    /* #SS (vector 12) loading non-present SS selector 0x28 */
    movl $0, exc_seen_vec
    movl $ss_resume, exc_resume_eip
    movw $0x28, %ax
    movw %ax, %ss
ss_resume:
    cmpl $12, exc_seen_vec
    jne fail_t5

    /* #GP (vector 13) writing through read-only segment 0x20 */
    movw $0x20, %ax
    movw %ax, %es
    movl $0, exc_seen_vec
    movl $ro_gp_resume, exc_resume_eip
    movl $0x1234, %es:0x00026100
ro_gp_resume:
    cmpl $13, exc_seen_vec
    jne fail_t5
    movw $0x10, %ax
    movw %ax, %es

    /* Drop Ring 0 -> Ring 3 via IRETD (CS=0x1B, DS/SS=0x23? Use GDT 0x18|3=0x1B code, 0x30|3=0x33 data) */
    movw $0x33, %ax
    movw %ax, %ds
    movw %ax, %es
    pushl $0x33                     /* Ring 3 SS */
    pushl $0x0001E000               /* Ring 3 ESP */
    pushfl
    pushl $0x1B                     /* Ring 3 CS */
    pushl $ring3_entry
    iretl

ring3_entry:
    /* Verify CPL==3: attempting MOV EAX, CR0 must trap to #GP(0) */
    movl $0, exc_seen_vec
    movl $r3_gp_resume, exc_resume_eip
    movl %cr0, %eax
r3_gp_resume:
    cmpl $13, exc_seen_vec
    jne fail_t5

    /* Verify CPL==3: attempting LTR must STILL trap to #GP(0) */
    movl $0, exc_seen_vec
    movl $r3_ltr_gp_resume, exc_resume_eip
    movw $0x53, %ax
    ltr %ax
r3_ltr_gp_resume:
    cmpl $13, exc_seen_vec
    jne fail_t5

    /* Call Ring 0 via 32-bit Call Gate (selector 0x48, DPL=3)! */
    movl $0, callgate_ran
    lcall $0x48, $0
    cmpl $0xCAFEBABE, callgate_ran
    jne fail_t5

    /* Ring-3 Hardware Task Switch: LCALL DPL=3 TSS3 (0x53) -> Ring-3 IRETD (NT=1) back! */
    movl $0, task2_ran
    lcall $0x53, $0
    cmpl $0x3333CA11, task2_ran
    jne fail_t5

    /* Ring-3 Hardware Task Switch: LJMP DPL=3 TSS3 (0x53) -> clears TSS1 busy & runs TSS3 -> INT 0x40! */
    ljmp $0x53, $0

ring0_after_r3:
    movw $0x10, %ax
    movw %ax, %ds
    movw %ax, %es
    cmpl $0x33334A4D, task2_ran
    jne fail_t5
    /* Restore TR back to TSS1 (0x38) after Ring-3 LJMP task switch */
    andl $0xFFFFFDFF, gdt_table + 0x38 + 4
    movw $0x0038, %ax
    ltr %ax
    clts

    /* Hardware Task Switch: CALL TSS2 (selector 0x40) -> Task 2 runs -> IRETD back! */
    movl $0, task2_ran
    lcall $0x40, $0
    cmpl $0x7A5C2222, task2_ran
    jne fail_t5
    /* Verify CR0.TS (bit 3) was set by hardware task switch, then CLTS clears it */
    movl %cr0, %eax
    testl $8, %eax
    jz fail_t5
    clts

    /* Hardware INTR waking HLT (HOST_SPEC_HALT + HOST_SPEC_INTA vec 0x20) */
    movl $0, irq20_ran
    sti
    movb $0x20, %al
    outb %al, $0xE8                 /* Assert sideband.intr with vector 0x20 */
    hlt
    cli
    cmpl $0x12340020, irq20_ran
    jne fail_t5

    /* Interruptible REP STOSL: INTR fires mid-REP and resumes cleanly after IRETD */
    movl $0, irq20_ran
    movl $0x00027000, %edi
    movl $0x778899AA, %eax
    movl $128, %ecx
    cld
    sti
    movb $0x20, %dl
    xchgb %dl, %al
    outb %al, $0xE8                 /* Schedule INTR in 32 cycles (during REP STOSL!) */
    xchgb %dl, %al
    rep stosl
    cli
    cmpl $0x12340020, irq20_ran
    jne fail_t5
    testl %ecx, %ecx
    jnz fail_t5
    cmpl $0x778899AA, 0x00027000
    jne fail_t5
    cmpl $0x778899AA, 0x000271FC
    jne fail_t5

    PASS 5
    jmp test6_start

callgate_target:
    /* Running at Ring 0 via Call Gate! */
    movw $0x10, %ax
    movw %ax, %ds
    movl $0xCAFEBABE, callgate_ran
    movw $0x33, %ax
    movw %ax, %ds
    lretl

task2_entry:
    /* Verify EFLAGS.NT (bit 14) is set, record signature, IRETD back to Task 1 */
    pushfl
    popl %eax
    testl $0x4000, %eax
    jz fail_t5
    movl $0x7A5C2222, task2_ran
    iretl

task3_r3_entry:
    /* Running at Ring 3 (CS=0x1B, SS=0x33) inside DPL=3 TSS3!
     * First invocation (via LCALL 0x53): NT==1 -> set 0x3333CA11 & IRETD back to Ring-3 TSS1!
     * Second invocation (via LJMP 0x53): NT==0 -> set 0x33334A4D & INT 0x40 back to Ring 0! */
    movl $0x3333CA11, task2_ran
    iretl
    /* After IRETD task switch returns to TSS1, TSS3 saved EIP points right here! */
    pushfl
    popl %eax
    testl $0x4000, %eax
    jnz fail_t5
    movl $0x33334A4D, task2_ran
    int $0x40

fail_t5:
    FAIL 0x0005

    /* ------------------------------------------------------------------------
     * Test 6: 4 KB + 4 MB (CR4.PSE) Hardware Paging, CR0.WP, A/D Bits, INVLPG, #PF
     * ------------------------------------------------------------------------ */
test6_start:
    POST 0x06

    /* Page Directory at 0x00028000, Page Table 0 at 0x00029000, Page Table 1 at 0x0002A000 */
    /* Zero PD (4 KB) */
    movl $0x00028000, %edi
    xorl %eax, %eax
    movl $1024, %ecx
    cld
    rep stosl

    /* Fill PT0 (0x00029000): identity map 0..4 MB (1024 x 4 KB, P|RW|US = 0x7) */
    movl $0x00029000, %edi
    movl $0x00000007, %eax
    movl $1024, %ecx
1:  stosl
    addl $0x1000, %eax
    loop 1b

    /* Fill PT1 (0x0002A000): entry 0 (VA 0x0040_0000) -> PA 0x0008_0000, P|RW (0x3, A=0,D=0)
     *                        entry 1 (VA 0x0040_1000) -> PA 0x0008_1000, P only (RO, 0x1) */
    movl $0x0002A000, %edi
    xorl %eax, %eax
    movl $1024, %ecx
    rep stosl
    movl $0x00080003, 0x0002A000
    movl $0x00081001, 0x0002A004

    /* PD[0] -> PT0 (0x00029007)
     * PD[1] -> PT1 (0x0002A007)
     * PD[2] -> 4 MB PSE Large Page (VA 0x0080_0000 -> PA 0x0000_0000, P|RW|PS = 0x83)! */
    movl $0x00029007, 0x00028000
    movl $0x0002A007, 0x00028004
    movl $0x00000083, 0x00028008

    /* Enable CR4.PSE=1, load CR3=0x00028000, enable CR0.PG=1 & CR0.WP=1 */
    movl $0x00000010, %eax          /* CR4.PSE */
    movl %eax, %cr4
    movl $0x00028000, %eax
    movl %eax, %cr3
    movl %cr0, %eax
    orl $0x80010000, %eax           /* PG | WP */
    movl %eax, %cr0

    /* Write & read 4 KB mapped page VA 0x0040_0100 -> PA 0x0008_0100 */
    movl $0x5A5A1234, 0x00400100
    cmpl $0x5A5A1234, 0x00080100
    jne fail_t6
    /* Verify hardware PTW set Accessed (bit 5) and Dirty (bit 6) in PT1[0]! */
    movl 0x0002A000, %eax
    andl $0x60, %eax
    cmpl $0x60, %eax
    jne fail_t6

    /* Write to Read-Only page VA 0x0040_1000 with CR0.WP=1 -> #PF (CR2=0x00401000, err=3)! */
    movl $0, exc_seen_vec
    movl $pf_wp_resume, exc_resume_eip
    movl $0x99999999, 0x00401000
pf_wp_resume:
    cmpl $14, exc_seen_vec
    jne fail_t6
    movl %cr2, %eax
    cmpl $0x00401000, %eax
    jne fail_t6
    cmpl $3, exc_seen_err           /* P=1, W=1, U=0 */
    jne fail_t6

    /* 4 MB PSE Large Page test: VA 0x0088_0100 aliases PA 0x0008_0100! */
    cmpl $0x5A5A1234, 0x00880100
    jne fail_t6
    movl $0x4B4B4444, 0x00880104
    cmpl $0x4B4B4444, 0x00080104
    jne fail_t6
    /* Verify PD[2] (4 MB PSE) has A & D set */
    movl 0x00028008, %eax
    andl $0x60, %eax
    cmpl $0x60, %eax
    jne fail_t6

    /* Remap PT1[0] from PA 0x0008_0000 to PA 0x0008_2000 + INVLPG! */
    movl $0xCAFE7777, 0x00082100
    movl $0x00082003, 0x0002A000
    invlpg 0x00400100
    cmpl $0xCAFE7777, 0x00400100
    jne fail_t6

    /* Precise ESP rollback on mid-PUSHAL #PF crossing guard page (0x40201C -> 0x401FFC RO) */
    movl $0x00083003, 0x0002A008    /* PT1[2]: VA 0x0040_2000 -> PA 0x0008_3000 (RW) */
    invlpg 0x00402000
    movl %esp, %ebp
    movl $0x0040201C, %esp          /* 7 pushes fit in 0x402000..0x40201B; 8th hits RO 0x401FFC! */
    movl $0, exc_seen_vec
    movl $pf_esp_rollback_done, exc_resume_eip
    pushal
pf_esp_rollback_done:
    movl %esp, %eax
    movl %ebp, %esp
    cmpl $14, exc_seen_vec
    jne fail_t6
    cmpl $0x0040201C, %eax          /* ESP must roll back to exact pre-PUSHAL 0x0040201C! */
    jne fail_t6

    /* Same-64KB cross-set DTLB aliasing & read->write dirty-upgrade + INVLPG regression:
     * Map VA 0x0040_A000 (set 0xA -> PA 0x0008_4000) and VA 0x0040_B000 (set 0xB -> PA 0x0008_5000)
     * sharing identical tag [31:16] = 0x0040 and identical 12-bit page offset 0x25C. */
    movl $0x00084003, 0x0002A028    /* PT1[0xA]: VA 0x0040_A000 -> PA 0x0008_4000 (P|RW, A=0,D=0) */
    movl $0x00085003, 0x0002A02C    /* PT1[0xB]: VA 0x0040_B000 -> PA 0x0008_5000 (P|RW, A=0,D=0) */
    invlpg 0x0040A25C
    invlpg 0x0040B25C
    movl $0x20585049, 0x0008425C    /* Poison set 0xA offset 0x25C with "IPX " */
    movl $0x00000000, 0x0008525C
    /* Read then write both pages (forcing read PTW + dirty-bit upgrade PTW in place) */
    movl 0x0040A25C, %eax
    cmpl $0x20585049, %eax
    jne fail_t6
    movl %esp, %ebp
    movl $0x0040B260, %esp
    call dtlb_set_alias_callee      /* Pushes return EIP to 0x0040_B25C, touches set 0xA, RET pops 0x0040_B25C */
    movl %ebp, %esp
    cmpl $0x1122A55A, %eax
    jne fail_t6
    /* Remap set 0xA to PA 0x0008_6000 and verify zero duplicate DTLB tags remain */
    movl $0x77889900, 0x0008625C
    movl $0x00086003, 0x0002A028
    invlpg 0x0040A25C
    cmpl $0x77889900, 0x0040A25C
    jne fail_t6

    /* REP INSD demand-paged #PF restart regression (zero dropped I/O FIFO dwords):
     * Map PT1[0xC] (VA 0x0040_C000 -> PA 0x0008_7000, RW) and leave PT1[0xD] (VA 0x0040_D000)
     * not-present (0). Stream 6 dwords from sequential FIFO port 0xF8 into 0x0040_CFF8..0x0040_D00F:
     * dwords 0..1 write to 0x40CFF8..0x40CFFC; dword 2 faults on 0x40D000 BEFORE port 0xF8 is popped;
     * isr_pf maps PT1[0xD] -> PA 0x0008_8003 and IRETD resumes REP INSD with 0 lost FIFO words! */
    movl $0x00087003, 0x0002A030    /* PT1[0xC]: VA 0x0040_C000 -> PA 0x0008_7000 */
    movl $0x00000000, 0x0002A034    /* PT1[0xD]: VA 0x0040_D000 -> P=0 (demand fault) */
    invlpg 0x0040CFF8
    invlpg 0x0040D000
    movl $0, exc_seen_vec
    movl $0x0002A034, pf_fix_pte_addr
    movl $0x00088003, pf_fix_pte_val
    movl $0x51000000, %eax
    outl %eax, $0xF8
    movl $0x0040CFF8, %edi
    movl $6, %ecx
    movw $0x00F8, %dx
    cld
    rep insl
    cmpl $14, exc_seen_vec
    jne fail_t6
    cmpl $2, exc_seen_err           /* P=0, W=1, U=0 */
    jne fail_t6
    movl %cr2, %eax
    cmpl $0x0040D000, %eax
    jne fail_t6
    testl %ecx, %ecx
    jnz fail_t6
    cmpl $0x0040D010, %edi
    jne fail_t6
    cmpl $0x51000000, 0x00087FF8
    jne fail_t6
    cmpl $0x51000001, 0x00087FFC
    jne fail_t6
    cmpl $0x51000002, 0x00088000
    jne fail_t6
    cmpl $0x51000003, 0x00088004
    jne fail_t6
    cmpl $0x51000004, 0x00088008
    jne fail_t6
    cmpl $0x51000005, 0x0008800C
    jne fail_t6
    inl $0xF8, %eax
    cmpl $0x51000006, %eax          /* Next FIFO read must be 6 (proving exact 6 pops, 0 wasted) */
    jne fail_t6

    /* Disable paging cleanly for subsequent physical tests */
    movl %cr0, %eax
    andl $0x7FFFFFFF, %eax
    movl %eax, %cr0

    PASS 6
    jmp test7_start

fail_t6:
    FAIL 0x0006

    /* ------------------------------------------------------------------------
     * Test 7: Virtual-8086 Mode + CR4.VME + 32-byte TSS Interrupt Redirection Bitmap
     * ------------------------------------------------------------------------ */
test7_start:
    POST 0x07

    /* Enable CR4.VME (bit 0) */
    movl $0x00000001, %eax
    movl %eax, %cr4

    /* Real-mode IVT entry 0x30 (0x0000:0x00C0) -> 0x0000:v86_int30_handler */
    movw $v86_int30_handler, 0x00C0
    movw $0x0000, 0x00C2
    movl $0, v86_int30_ran
    movl $0, v86_monitor_hit

    /* In TSS1 (base 0x00024000, limit 0x00FF, IOBP at +0x88):
     * 32-byte VME Interrupt Redirection Bitmap lives at +0x68..+0x87!
     * Set all bits = 1 except bit 0x30 (byte 6, bit 0) = 0 (fast in-V86 IVT!). */
    movl $0x00024068, %edi
    movl $0xFFFFFFFF, %eax
    movl $8, %ecx
    rep stosl
    movb $0xFE, 0x0002406E          /* bit 0x30 = 0, bit 0x31 = 1! */

    /* Enter V86 mode (EFLAGS.VM=1, IOPL=0) via IRETD */
    movl $v86_exit_ring0, v86_exit_ptr
    pushl $0x0000                   /* GS */
    pushl $0x0000                   /* FS */
    pushl $0x0000                   /* DS */
    pushl $0x0000                   /* ES */
    pushl $0x0000                   /* SS */
    pushl $0x00001C00               /* ESP */
    pushl $0x00020002               /* EFLAGS: VM=1, IOPL=0, IF=0 */
    pushl $0x0000                   /* CS */
    pushl $v86_code                 /* EIP */
    iretl

.code16
v86_code:
    /* Under CR4.VME=1 with IOPL=0: STI/CLI/PUSHF/POPF operate on VIF with 0 traps! */
    sti
    pushf
    popw %ax
    testw $0x0200, %ax              /* PUSHF exposes VIF as bit 9 (IF) */
    jz v86_fail
    cli
    pushf
    popw %ax
    testw $0x0200, %ax
    jnz v86_fail

    /* INT 0x30: redirection bit == 0 -> fast in-V86 IVT dispatch! */
    int $0x30
    cmpl $0x86308630, v86_int30_ran
    jne v86_fail

    /* INT 0x31: redirection bit == 1 & IOPL==0 -> traps to Ring-0 #GP(0) monitor! */
    int $0x31
v86_fail:
    FAIL 0x0007

v86_int30_handler:
    movl $0x86308630, v86_int30_ran
    iret

.code32
v86_exit_ring0:
    movw $0x10, %ax
    movw %ax, %ds
    movw %ax, %es
    cmpl $1, v86_monitor_hit
    jne fail_t7
    cmpl $0x86308630, v86_int30_ran
    jne fail_t7

    PASS 7
    jmp test8_start

fail_t7:
    FAIL 0x0007

    /* ------------------------------------------------------------------------
     * Test 8: System Management Mode (SMI# -> 512B State Map & Rev 0x0002_0000 ->
     *         SMBASE Relocation 0x30000 -> 0x40000 -> RSM, + RSM #UD outside SMM)
     * ------------------------------------------------------------------------ */
test8_start:
    POST 0x08

    /* RSM outside SMM MUST raise #UD (vector 6)! */
    movl $0, exc_seen_vec
    movl $rsm_ud_resume, exc_resume_eip
    rsm
rsm_ud_resume:
    cmpl $6, exc_seen_vec
    jne fail_t8

    /* Install SMM Handler 1 at default 0x0003_8000 (SMBASE=0x30000) */
    movl $smm_handler1, %esi
    movl $0x00038000, %edi
    movl $(smm_handler1_end - smm_handler1), %ecx
    cld
    rep movsb

    /* Install SMM Handler 2 at relocated 0x0004_8000 (SMBASE=0x40000) */
    movl $smm_handler2, %esi
    movl $0x00048000, %edi
    movl $(smm_handler2_end - smm_handler2), %ecx
    rep movsb

    /* Trigger 1st SMI# via port 0xB2 write */
    movl $0x11110000, %eax
    outb %al, $0xB2
    nop
    nop
    nop
    nop
    nop
    nop
    /* SMM Handler 1 verified Rev ID 0x0002_0000, relocated SMBASE -> 0x40000,
     * and patched saved EAX at [0x3FFD0] to 0x534D4D31 ("SMM1")! */
    cmpl $0x534D4D31, %eax
    jne fail_t8

    /* Trigger 2nd SMI# -> MUST execute from relocated SMBASE = 0x40000! */
    outb %al, $0xB2
    nop
    nop
    nop
    nop
    nop
    nop
    cmpl $0x534D4D32, %eax
    jne fail_t8

    PASS 8
    jmp test9_start

fail_t8:
    FAIL 0x0008

/* 16-bit Big-Flat Real-Mode SMM Handlers (copied to 0x38000 and 0x48000) */
.code16
smm_handler1:
    /* Verify SMM Rev ID at 0x0003_FEFC == 0x0002_0000 */
    movl $0x0003FEFC, %ebx
    cmpl $0x00020000, (%ebx)
    jne 1f
    /* Verify default SMBASE at 0x0003_FEF8 == 0x0003_0000, then relocate to 0x0004_0000 */
    movl $0x0003FEF8, %ebx
    cmpl $0x00030000, (%ebx)
    jne 1f
    movl $0x00040000, (%ebx)
    /* Patch saved EAX at 0x0003_FFD0 -> 0x534D4D31 */
    movl $0x0003FFD0, %ebx
    movl $0x534D4D31, (%ebx)
    rsm
1:  movl $0x0003FFD0, %ebx
    movl $0xBAD50001, (%ebx)
    rsm
smm_handler1_end:

smm_handler2:
    /* Relocated handler at 0x48000: check Rev ID at 0x0004_FEFC & SMBASE at 0x0004_FEF8 */
    movl $0x0004FEFC, %ebx
    cmpl $0x00020000, (%ebx)
    jne 1f
    movl $0x0004FEF8, %ebx
    cmpl $0x00040000, (%ebx)
    jne 1f
    movl $0x0004FFD0, %ebx
    movl $0x534D4D32, (%ebx)
    rsm
1:  movl $0x0004FFD0, %ebx
    movl $0xBAD50002, (%ebx)
    rsm
smm_handler2_end:

    /* ------------------------------------------------------------------------
     * Test 9: Self-Modifying Code (SMC) L1I Tag-Snoop Invalidation + Flush
     * ------------------------------------------------------------------------ */
.code32
test9_start:
    POST 0x09

    /* Call smc_target once so it is hot in L1I */
    call smc_target
    cmpl $0x11111111, %eax
    jne fail_t9

    /* Patch the immediate inside `movl $0x11111111, %eax` (B8 11 11 11 11) -> 0x22222222 */
    movl $0x22222222, smc_patch_imm
    call smc_target
    cmpl $0x22222222, %eax
    jne fail_t9

    /* Same-set L1I snoop + cold refill + tight-loop BTB same-index write-through check:
     * Place two functions 4 KB apart (0x00088000 and 0x00089000, identical L1I set [11:5]=0). */
    movb $0xB8,       0x00088000
    movl $0x33333333, 0x00088001
    movb $0xC3,       0x00088005
    movb $0xB8,       0x00089000
    movl $0x44444444, 0x00089001
    movb $0xC3,       0x00089005
    movl $0x00088000, %esi
    call *%esi
    cmpl $0x33333333, %eax
    jne fail_t9
    /* Modify hot 0x00088001 and immediately call cold same-set 0x00089000, then re-call 0x00088000 */
    movl $0x55555555, 0x00088001
    movl $0x00089000, %edi
    call *%edi
    cmpl $0x44444444, %eax
    jne fail_t9
    call *%esi
    cmpl $0x55555555, %eax
    jne fail_t9

    /* Tight loop exercising BTB same-index F1 lookup + WB update write-through,
     * plus unaligned mid-chunk branches & fast-loop REP STOS/MOVS edge cases. */
    movl $32, %ecx
    xorl %eax, %eax
1:  addl $3, %eax
    decl %ecx
    jnz 1b
    cmpl $96, %eax
    jne fail_t9

    /* Unaligned 16B BTB multi-branch chunk test (offset +3, +7, +11 inside 16B chunks) */
    .balign 16
    nop
    movl $25, %ecx
    xorl %edx, %edx
2:  nop
    addl $5, %edx
    decl %ecx
    jnz 2b
    cmpl $125, %edx
    jne fail_t9

    /* Fast-loop REP STOS & REP MOVS edge cases:
     *   (a) ECX=0 must neither touch memory nor modify ESI/EDI
     *   (b) Unaligned qword-crossing REP STOSL & REP MOVSL (DF=0 and DF=1)
     *   (c) Overlapping EDI == ESI + 1 REP MOVSB RLE byte propagation
     *   (d) 16-bit address-size (0x67) REP STOSW preserving upper 16 bits of ECX/EDI */
    movl $0x0008A000, %edi
    movl $0xCAFEBABE, (%edi)
    movl $0x12345678, %eax
    xorl %ecx, %ecx
    rep stosl
    cmpl $0x0008A000, %edi
    jne fail_t9
    cmpl $0xCAFEBABE, (%edi)
    jne fail_t9

    /* (b) Unaligned EDI = 0x0008A003 (crosses 8B qword boundary!) REP STOSL + REP MOVSL */
    movl $0x0008A003, %edi
    movl $0xA55A3CC3, %eax
    movl $7, %ecx
    cld
    rep stosl
    cmpl $0x0008A01F, %edi
    jne fail_t9
    cmpl $0, %ecx
    jne fail_t9

    movl $0x0008A003, %esi
    movl $0x0008A105, %edi
    movl $7, %ecx
    rep movsl
    cmpl $0x0008A01F, %esi
    jne fail_t9
    cmpl $0x0008A121, %edi
    jne fail_t9
    cmpl $0xA55A3CC3, 0x0008A105
    jne fail_t9
    cmpl $0xA55A3CC3, 0x0008A11D
    jne fail_t9

    /* DF=1 backward REP MOVSL */
    std
    movl $0x0008A11D, %esi
    movl $0x0008A21D, %edi
    movl $7, %ecx
    rep movsl
    cld
    cmpl $0x0008A101, %esi
    jne fail_t9
    cmpl $0x0008A201, %edi
    jne fail_t9
    cmpl $0xA55A3CC3, 0x0008A205
    jne fail_t9
    cmpl $0xA55A3CC3, 0x0008A21D
    jne fail_t9

    /* (c) Overlapping RLE fill: [0x0008A300] = 0x5A, ESI=0x8A300, EDI=0x8A301, ECX=19 */
    movb $0x5A, 0x0008A300
    movl $0x0008A301, %edi
    xorl %eax, %eax
    movl $5, %ecx
    rep stosl
    movl $0x0008A300, %esi
    movl $0x0008A301, %edi
    movl $19, %ecx
    rep movsb
    cmpl $0x5A5A5A5A, 0x0008A300
    jne fail_t9
    cmpl $0x5A5A5A5A, 0x0008A310
    jne fail_t9

    PASS 9
    jmp test10_start

dtlb_set_alias_callee:
    /* Touch set 0xA (VA 0x0040_A25C) right before RET pops from set 0xB (VA 0x0040_B25C) */
    movl $0x20585049, 0x0040A25C
    movl $0x1122A55A, %eax
    ret

smc_target:
    .byte 0xB8
smc_patch_imm:
    .long 0x11111111
    ret

fail_t9:
    FAIL 0x0009

    /* ------------------------------------------------------------------------
     * Test 10: L1D + 256 KB L2 Write-Back, 5-Way Eviction, DMA Snoop Coherency,
     *          and WBINVD Flush
     * ------------------------------------------------------------------------ */
test10_start:
    POST 0x0A

    /* Write a dirty line at PA 0x0009_0000 (cached in L1D + L2) */
    /* Allocate and dirty 0x0009_0000 in L1D (no-write-allocate on P55C), then evict to L2 */
    movl $0x00090000, %edi
    movl (%edi), %eax
    movl $0xC0FFEE01, (%edi)

    /* Force L1D eviction into L2 by reading 4 other ways in same L1D set (stride 4 KB) */
    movl 0x00091000, %eax
    movl 0x00092000, %eax
    movl 0x00093000, %eax
    movl 0x00094000, %eax
    movl 0x00095000, %eax

    /* Trigger DMA READ Snoop (inv=0) on 0x0009_0000: must flush dirty L1D/L2 line to RAM! */
    movl $0x00090000, %eax
    outl %eax, $0xE4
    movl $0, %eax                   /* inv=0, no DMA write */
    outl %eax, $0xE0
    nop
    nop
    nop
    nop
    inl $0xE0, %eax                 /* bit 0 = hit_dirty, bit 1 = wb_done */
    cmpl $3, %eax
    jne fail_t10
    inl $0xE4, %eax                 /* Direct backing-RAM peek must equal 0xC0FFEE01! */
    cmpl $0xC0FFEE01, %eax
    jne fail_t10

    /* Now load 0x0009_0000 back into L1D/L2, then trigger DMA WRITE Snoop (inv=1)
     * with DMA writing 0xD00DCAFE to backing RAM! CPU must see 0xD00DCAFE! */
    movl 0x00090000, %eax
    cmpl $0xC0FFEE01, %eax
    jne fail_t10

    movl $0xD00DCAFE, %eax
    outl %eax, $0xE6
    movl $3, %eax                   /* inv=1 | do_dma_write=2 */
    outl %eax, $0xE0
    nop
    nop
    nop
    nop
    movl 0x00090000, %eax
    cmpl $0xD00DCAFE, %eax
    jne fail_t10

    /* Allocate & dirty another line 0x0009_0040, execute WBINVD, verify backing RAM receives it! */
    movl $0x00090040, %edi
    movl (%edi), %eax
    movl $0x55AA7788, (%edi)
    wbinvd
    movl $0x00090040, %eax
    outl %eax, $0xE4
    inl $0xE4, %eax
    cmpl $0x55AA7788, %eax
    jne fail_t10

    /* L1I 4-way victim-set partial-refill flush regression (IF_WR0/IF_WR1 vs WB branch flush):
     * Populate 4 32-byte functions at 0x000A0200..0x000A3200 (all mapping to L1I set 0x10,
     * spanning both 16-byte half-lines +0x00 and +0x10), then sweep 1-cycle-stepped unseen
     * fall-through branches at 0x000A41FE..0x000AE1FE into INT3-filled 0x000A4200..0x000AE200
     * (also L1I set 0x10) while an EX IMUL delays WB branch resolution across IF_WAIT/IF_WR0/IF_WR1. */
    xorl %ebx, %ebx                 /* way index w = 0..3 */
1:  movl %ebx, %edi
    shll $12, %edi
    addl $0x000A0200, %edi
    movl $0x90909090, %eax
    movl $8, %ecx
    rep stosl                       /* fill 32B with NOPs */
    subl $32, %edi
    leal 1(%ebx), %edx
    imull $0x01000001, %edx, %eax
    movb $0x05, (%edi)              /* half 0 (+0x00): addl $imm_lo, %eax */
    movl %eax, 1(%edi)
    imull $0x10010100, %edx, %eax
    movb $0x05, 16(%edi)            /* half 1 (+0x10): addl $imm_hi, %eax; ret */
    movl %eax, 17(%edi)
    movb $0xC3, 21(%edi)
    incl %ebx
    cmpl $4, %ebx
    jl 1b

    xorl %ebx, %ebx                 /* delay step k = 0..10 */
2:  /* Build unseen branch stub in set 0x0F (0x000A41E0 + k*0x1000) & INT3 poison in set 0x10 (+0x200) */
    movl %ebx, %edi
    shll $12, %edi
    addl $0x000A41E0, %edi
    movl $0x90909090, %eax
    movl $8, %ecx
    rep stosl                       /* +0x1E0..0x1FF = NOPs */
    movl $0xCCCCCCCC, %eax
    movl $8, %ecx
    rep stosl                       /* +0x200..0x21F = INT3 (set 0x10) */
    subl $64, %edi                  /* edi = trap_page + 0x1E0 */
    movb $0xC3, (%edi)              /* +0x1E0: ret */
    movw $0xC985, 28(%edi)          /* +0x1FC: testl %ecx, %ecx */
    movw $0xE075, 30(%edi)          /* +0x1FE: jnz +0x1E0 (fall-through = +0x200) */
    movl $25, %eax
    subl %ebx, %eax                 /* entry offset = 0x1F9 - k */
    movb $0x0F, (%edi,%eax,1)       /* imull %esi, %edx (0F AF D6) */
    movb $0xAF, 1(%edi,%eax,1)
    movb $0xD6, 2(%edi,%eax,1)
    leal (%edi,%eax,1), %ebp        /* save stub entry in %ebp */

    /* Warm all 4 ways of L1I set 0x10 (twice) and verify baseline sum = 0xAA0A0A0A */
    xorl %eax, %eax
    call 0x000A0200
    call 0x000A1200
    call 0x000A2200
    call 0x000A3200
    cmpl $0xAA0A0A0A, %eax
    jne fail_t10
    xorl %eax, %eax
    call 0x000A0200
    call 0x000A1200
    call 0x000A2200
    call 0x000A3200
    cmpl $0xAA0A0A0A, %eax
    jne fail_t10

    /* Trigger speculative L1I set 0x10 refill of +0x200 aborted by WB taken-branch flush */
    movl $1, %ecx
    movl $7, %esi
    movl $3, %edx
    call *%ebp

    /* Call all 4 original lines in set 0x10: any half-line corruption executes INT3 or bad sum! */
    xorl %eax, %eax
    call 0x000A0200
    call 0x000A1200
    call 0x000A2200
    call 0x000A3200
    cmpl $0xAA0A0A0A, %eax
    jne fail_t10

    incl %ebx
    cmpl $11, %ebx
    jl 2b

    /* Regression: WBINVD colliding with an in-flight L1I demand refill on the next cache line
     * (0x000AF1FC: wbinvd; nop; -> 0x000AF200: movl $0x77BB55CC, %eax; ret). */
    movl $0x000AF1F0, %edi
    movl $0x90909090, %eax
    movl $12, %ecx
    rep stosl
    movw $0x090F, 0x000AF1FD        /* +0x1FD..1FE: wbinvd (0F 09), +0x1FF: nop -> crosses into uncached 0x000AF200! */
    movb $0xB8,   0x000AF200        /* +0x200: movl $0x77BB55CC, %eax; ret */
    movl $0x77BB55CC, 0x000AF201
    movb $0xC3,   0x000AF205
    xorl %eax, %eax
    call 0x000AF1FC
    cmpl $0x77BB55CC, %eax
    jne fail_t10

    PASS 10
    jmp test11_start

fail_t10:
    FAIL 0x000A

    /* ------------------------------------------------------------------------
     * Test 11: Demand-Paged F2A ITLB Walk vs Unconsumed f2_pkt_q, Single-Uop
     *          SMC BTB Flush, and VA[12] != PA[12] BTB DMA Snoop Invalidation
     * ------------------------------------------------------------------------ */
test11_start:
    POST 0x0B

    /* (a) Unconsumed 16B f2_pkt_q (iq_cnt > 10) at 0x0041_0FF0..0FFF ending in RET
     *     immediately before not-present (PTE.P=0) page 0x0041_1000:
     *     F2A must stall on !f2_pkt_free rather than clobbering f2_pkt_q with #PF. */
    movl $0x000C0007, 0x0002A040    /* PT1[0x10]: VA 0x0041_0000 -> PA 0x000C_0000 */
    movl $0x000C1007, 0x0002A044    /* PT1[0x11]: VA 0x0041_1000 -> PA 0x000C_1000 (warm-up) */

    movl $0x000C0000, %edi
    movl $0x90909090, %eax
    movl $1024, %ecx
    cld
    rep stosl
    movb $0xC3, 0x000C1000

    movb $0xF7, 0x000C0FD8          /* divl %ecx (36-cycle EX stall fills IQ > 10 bytes) */
    movb $0xF1, 0x000C0FD9
    movb $0x31, 0x000C0FDA          /* xorl %edx, %edx */
    movb $0xD2, 0x000C0FDB
    movb $0xF7, 0x000C0FDC          /* divl %ecx */
    movb $0xF1, 0x000C0FDD
    movb $0xBB, 0x000C0FF0          /* movl $0xCAFEBEEF, %ebx */
    movl $0xCAFEBEEF, 0x000C0FF1
    movb $0xC3, 0x000C0FFF          /* ret at last byte of present page */

    movl $0x00028000, %eax
    movl %eax, %cr3
    movl %cr0, %eax
    orl  $0x80000000, %eax
    movl %eax, %cr0
    jmp  1f
1:
    /* Warm L1I on PA 0x000C_0FD0..0FFF */
    xorl %edx, %edx
    movl $100, %eax
    movl $3, %ecx
    movl $0x00410FD0, %esi
    call *%esi

    /* Unmap VA 0x0041_1000 (PTE.P=0) and flush its ITLB entry */
    movl $0x00000000, 0x0002A044
    invlpg 0x00411000

    movl $0, exc_seen_vec
    movl $0x0002A044, pf_fix_pte_addr
    movl $0x000C1007, pf_fix_pte_val
    xorl %ebx, %ebx
    xorl %edx, %edx
    movl $100, %eax
    movl $3, %ecx
    movl $0x00410FD0, %esi
    call *%esi

    movl $0, pf_fix_pte_addr
    cmpl $0, exc_seen_vec
    jne  fail_t11
    cmpl $0xCAFEBEEF, %ebx
    jne  fail_t11

    /* (b) Single-uop SMC store flushing stale BTB entry (JMP rel8 -> LOOP rel8 with ECX=1) */
    movl $0x000C2800, %edi
    movl $0x90909090, %eax
    movl $32, %ecx
    rep stosl
    movw $0x20EB, 0x000C2800        /* jmp +0x20 -> 0x000C2822 */
    movb $0xBB,   0x000C2802        /* fallthrough: movl $0x11B0600D, %ebx; ret */
    movl $0x11B0600D, 0x000C2803
    movb $0xC3,   0x000C2807
    movb $0xBB,   0x000C2822        /* jump target: movl $0xBAD011B0, %ebx; ret */
    movl $0xBAD011B0, 0x000C2823
    movb $0xC3,   0x000C2827

    call 0x000C2800
    cmpl $0xBAD011B0, %ebx
    jne  fail_t11
    call 0x000C2800
    cmpl $0xBAD011B0, %ebx
    jne  fail_t11

    movw $0x20E2, 0x000C2800        /* single-uop store: loop +0x20 */
    movl $1, %ecx                   /* ECX=1 -> decrements to 0, branch not taken */
    xorl %ebx, %ebx
    call 0x000C2800
    testl %ecx, %ecx
    jnz  fail_t11
    cmpl $0x11B0600D, %ebx
    jne  fail_t11

    /* (c) VA[12] != PA[12] BTB DMA write invalidation (single line, back-to-back 2-line burst,
     *     and 7'h7F page-end 16B-straddling tail entry):
     *     Map VA 0x0041_3000 (VA[12]=1) -> PA 0x000C_4000 (PA[12]=0) and
     *     VA 0x0041_4000 (VA[12]=0) -> PA 0x000C_6000 (PA[12]=0). */
    movl $0x000C4007, 0x0002A04C
    movl $0x000C6007, 0x0002A050
    invlpg 0x00413000
    invlpg 0x00414000

    movl $0x000C4000, %edi
    movl $0x90909090, %eax
    movl $1024, %ecx
    rep stosl
    movl $0x000C6000, %edi
    movl $64, %ecx
    rep stosl

    /* Stub 1 at VA 0x0041_3100 (PA 0x000C_4100) */
    movl $0x909020EB, 0x000C4100    /* jmp +0x20 -> 0x0041_3122 */
    movb $0xBB,       0x000C4104
    movl $0x600DC101, 0x000C4105
    movb $0xC3,       0x000C4109
    movb $0xBB,       0x000C4122
    movl $0xBAC1DEAD, 0x000C4123
    movb $0xC3,       0x000C4127

    /* Stubs 2A & 2B at VA 0x0041_3200 & 0x0041_3220 (PA 0x000C_4200 & 0x000C_4220) */
    movl $0x909010EB, 0x000C4200    /* jmp +0x10 -> 0x0041_3212 */
    movb $0xBB,       0x000C4204
    movl $0x600DC102, 0x000C4205
    movb $0xC3,       0x000C4209
    movb $0xBB,       0x000C4212
    movl $0xBAC2DEAD, 0x000C4213
    movb $0xC3,       0x000C4217

    movl $0x909010EB, 0x000C4220    /* jmp +0x10 -> 0x0041_3232 */
    movb $0xBB,       0x000C4224
    movl $0x600DC103, 0x000C4225
    movb $0xC3,       0x000C4229
    movb $0xBB,       0x000C4232
    movl $0xBAC3DEAD, 0x000C4233
    movb $0xC3,       0x000C4237

    /* Stub 3 straddling VA 0x0041_3FFF..0x0041_4000 (PA 0x000C_4FFF + PA 0x000C_6000) */
    movb $0xEB,       0x000C4FFF    /* 2B jmp +0x20 straddling into 0x0041_4000 -> 0x0041_4021 */
    movb $0x20,       0x000C6000
    movb $0xBB,       0x000C6001
    movl $0x600DC104, 0x000C6002
    movb $0xC3,       0x000C6006
    movb $0xBB,       0x000C6021
    movl $0xBAC4DEAD, 0x000C6022
    movb $0xC3,       0x000C6026

    /* Commit dirty setup lines to backing RAM before warming L1I + BTB */
    wbinvd

    call 0x00413100
    call 0x00413100
    cmpl $0xBAC1DEAD, %ebx
    jne  fail_t11

    call 0x00413200
    call 0x00413200
    cmpl $0xBAC2DEAD, %ebx
    jne  fail_t11

    call 0x00413220
    call 0x00413220
    cmpl $0xBAC3DEAD, %ebx
    jne  fail_t11

    call 0x00413FF0
    call 0x00413FF0
    cmpl $0xBAC4DEAD, %ebx
    jne  fail_t11

    /* DMA write 1: PA 0x000C_4100 <- E2 20 90 90 (loop +0x20) */
    movl $0x000C4100, %eax
    outl %eax, $0xE4
    movl $0x909020E2, %eax
    outl %eax, $0xE6
    movl $3, %eax
    outl %eax, $0xE0
1:  inl  $0xE0, %eax
    testl $0x100, %eax
    jnz  1b

    /* DMA write 2: back-to-back 2-line burst on PA 0x000C_4200 & 0x000C_4220 <- E2 10 90 90 */
    movl $0x000C4200, %eax
    outl %eax, $0xE4
    movl $0x909010E2, %eax
    outl %eax, $0xE6
    movl $7, %eax
    outl %eax, $0xE0
2:  inl  $0xE0, %eax
    testl $0x100, %eax
    jnz  2b

    /* DMA write 3: PA 0x000C_4FFC <- 90 90 90 E2 (patches straddling 0x0041_3FFF to loop +0x20) */
    movl $0x000C4FFC, %eax
    outl %eax, $0xE4
    movl $0xE2909090, %eax
    outl %eax, $0xE6
    movl $3, %eax
    outl %eax, $0xE0
3:  inl  $0xE0, %eax
    testl $0x100, %eax
    jnz  3b

    movl $1, %ecx
    xorl %ebx, %ebx
    call 0x00413100
    cmpl $0x600DC101, %ebx
    jne  fail_t11

    movl $1, %ecx
    xorl %ebx, %ebx
    call 0x00413200
    cmpl $0x600DC102, %ebx
    jne  fail_t11

    movl $1, %ecx
    xorl %ebx, %ebx
    call 0x00413220
    cmpl $0x600DC103, %ebx
    jne  fail_t11

    movl $1, %ecx
    xorl %ebx, %ebx
    call 0x00413FF0
    cmpl $0x600DC104, %ebx
    jne  fail_t11

    movl %cr0, %eax
    andl $0x7FFFFFFF, %eax
    movl %eax, %cr0

    PASS 11
    /* Signal all tests complete! */
    PASS 0xFFFF
4:  jmp 4b

fail_t11:
    FAIL 0x000B

/* ============================================================================
 * Protected-Mode Setup Helpers, GDT, IDT & Exception/IRQ Handlers
 * ============================================================================ */
setup_idt:
    /* Initialize 256 IDT gates at 0x00022000 to default_exc */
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

    /* Install specific handlers */
    movl $6, %ebx;    movl $isr_ud, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $10, %ebx;   movl $isr_ts, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $11, %ebx;   movl $isr_np, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $12, %ebx;   movl $isr_ss, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $13, %ebx;   movl $isr_gp, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $14, %ebx;   movl $isr_pf, %eax;    movw $0x8E00, %dx; call set_idt_gate
    movl $0x20, %ebx; movl $isr_irq20, %eax; movw $0x8E00, %dx; call set_idt_gate
    movl $0x40, %ebx; movl $isr_int40, %eax; movw $0xEE00, %dx; call set_idt_gate /* DPL=3 */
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
    /* Clear TSS1 (0x24000, 256B) & TSS2 (0x25000, 128B) */
    movl $0x00024000, %edi
    xorl %eax, %eax
    movl $64, %ecx
    rep stosl
    movl $0x00025000, %edi
    movl $32, %ecx
    rep stosl

    /* TSS1: ESP0=0x0001D000, SS0=0x10, IOBP=0x0088 (leaves 0x68..0x87 for VME bitmap!) */
    movl $0x0001D000, 0x00024004
    movw $0x0010,     0x00024008
    movw $0x0088,     0x00024066

    /* TSS2: EIP=task2_entry, EFLAGS=0x2, ESP=0x0001C000, CS=0x08, DS/ES/SS=0x10 */
    movl $task2_entry, 0x00025020
    movl $0x00000002,  0x00025024
    movl $0x0001C000,  0x00025038
    movw $0x0010,      0x00025048   /* ES */
    movw $0x0008,      0x0002504C   /* CS */
    movw $0x0010,      0x00025050   /* SS */
    movw $0x0010,      0x00025054   /* DS */
    movw $0x0010,      0x00025058   /* FS */
    movw $0x0010,      0x0002505C   /* GS */
    movw $0x0068,      0x00025066   /* IOBP */

    /* TSS3 (0x00025800, 128B, DPL=3): Ring-3 task (CS=0x1B, DS/ES/SS=0x33, ESP0=0x1B800, SS0=0x10) */
    movl $0x00025800, %edi
    xorl %eax, %eax
    movl $32, %ecx
    rep stosl
    movl $0x0001B800,    0x00025804 /* ESP0 */
    movw $0x0010,        0x00025808 /* SS0 */
    movl $task3_r3_entry,0x00025820 /* EIP */
    movl $0x00003002,    0x00025824 /* EFLAGS (IOPL=3, matching DPMI Ring-3 dispatcher) */
    movl $0x0001B000,    0x00025838 /* ESP */
    movw $0x0033,        0x00025848 /* ES */
    movw $0x001B,        0x0002584C /* CS */
    movw $0x0033,        0x00025850 /* SS */
    movw $0x0033,        0x00025854 /* DS */
    movw $0x0033,        0x00025858 /* FS */
    movw $0x0033,        0x0002585C /* GS */
    movw $0x0068,        0x00025866 /* IOBP */
    ret

default_exc:
    FAIL 0x00EE

isr_ud:
    pushl %eax
    movl $6, exc_seen_vec
    movl exc_resume_eip, %eax
    movl %eax, 4(%esp)
    popl %eax
    iretl

isr_ts:
    pushl %eax
    movl $10, exc_seen_vec
    movl 4(%esp), %eax
    movl %eax, exc_seen_err
    movl exc_resume_eip, %eax
    movl %eax, 8(%esp)
    popl %eax
    addl $4, %esp
    iretl

isr_np:
    pushl %eax
    movl $11, exc_seen_vec
    movl 4(%esp), %eax
    movl %eax, exc_seen_err
    movl exc_resume_eip, %eax
    movl %eax, 8(%esp)
    popl %eax
    addl $4, %esp
    iretl

isr_ss:
    pushl %eax
    movl $12, exc_seen_vec
    movl 4(%esp), %eax
    movl %eax, exc_seen_err
    movl exc_resume_eip, %eax
    movl %eax, 8(%esp)
    popl %eax
    addl $4, %esp
    iretl

isr_gp:
    /* Check if trapped from V86 (saved EFLAGS at 12(%esp) has VM bit 17) */
    pushl %eax
    pushl %ds
    movw $0x10, %ax
    movw %ax, %ds
    movl 16(%esp), %eax             /* saved EFLAGS (err=+8, eip=+12, cs=+16? wait: ds=+0, eax=+4, err=+8, eip=+12, cs=+16, eflags=+20) */
    movl 20(%esp), %eax
    testl $0x00020000, %eax
    jz 1f
    /* V86 #GP monitor hit! Cleanly exit V86 back to Ring 0! */
    movl $1, v86_monitor_hit
    movl $0x0001F000, %esp
    jmp *v86_exit_ptr
1:  movl $13, exc_seen_vec
    movl 8(%esp), %eax
    movl %eax, exc_seen_err
    movl exc_resume_eip, %eax
    movl %eax, 12(%esp)
    popl %ds
    popl %eax
    addl $4, %esp
    iretl

isr_pf:
    pushl %eax
    pushl %edx
    movl $14, exc_seen_vec
    movl 8(%esp), %eax
    movl %eax, exc_seen_err
    movl pf_fix_pte_addr, %edx
    testl %edx, %edx
    jz 1f
    movl pf_fix_pte_val, %eax
    movl %eax, (%edx)
    movl $0, pf_fix_pte_addr
    jmp 2f
1:  movl exc_resume_eip, %eax
    movl %eax, 12(%esp)
2:  popl %edx
    popl %eax
    addl $4, %esp
    iretl

isr_irq20:
    movl $0x12340020, irq20_ran
    iretl

isr_int40:
    /* Ring 3 -> Ring 0 transition: discard R3 frame & jump to ring0_after_r3 */
    movl $0x0001F000, %esp
    jmp ring0_after_r3

/* ============================================================================
 * GDT, Descriptors & Variables
 * ============================================================================ */
.align 8
gdt_table:
    .quad 0x0000000000000000        /* 0x00: Null */
    .quad 0x00CF9A000000FFFF        /* 0x08: Ring-0 32-bit Code (flat 4 GB) */
    .quad 0x00CF92000000FFFF        /* 0x10: Ring-0 32-bit Data (flat 4 GB) */
    .quad 0x00CFFA000000FFFF        /* 0x18: Ring-3 32-bit Code (flat 4 GB, DPL=3) */
    .quad 0x00CF90000000FFFF        /* 0x20: Ring-0 Read-Only Data */
    .quad 0x00CF12000000FFFF        /* 0x28: Non-Present Data (P=0) */
    .quad 0x00CFF2000000FFFF        /* 0x30: Ring-3 32-bit Data (flat 4 GB, DPL=3) */
    .quad 0x00008902400000FF        /* 0x38: TSS1 (base=0x00024000, lim=0xFF, avail 32b) */
    .quad 0x000089025000007F        /* 0x40: TSS2 (base=0x00025000, lim=0x7F, avail 32b) */
    /* 0x48: 32-bit Call Gate -> 0x08:callgate_target (DPL=3, P=1, type=12 = 0xEC00) */
    .word callgate_target
    .word 0x0008
    .word 0xEC00
    .word 0x0000
    .quad 0x0000E9025800007F        /* 0x50: TSS3 (base=0x00025800, lim=0x7F, DPL=3 avail 32b) */
gdt_end:

gdt_desc:
    .word (gdt_end - gdt_table - 1)
    .long gdt_table

idt_desc:
    .word (256 * 8 - 1)
    .long 0x00022000

exc_seen_vec:    .long 0
exc_seen_err:    .long 0
exc_resume_eip:  .long 0
pf_fix_pte_addr: .long 0
pf_fix_pte_val:  .long 0
callgate_ran:    .long 0
task2_ran:       .long 0
irq20_ran:       .long 0
v86_int30_ran:   .long 0
v86_monitor_hit: .long 0
v86_exit_ptr:    .long 0

/* ============================================================================
 * Reset Vector at 0xFFFF_FFF0 (CS.base = 0xFFFF_0000, EIP = 0xFFF0)
 * ============================================================================ */
.section .reset, "ax"
.code16
    jmp real_boot
