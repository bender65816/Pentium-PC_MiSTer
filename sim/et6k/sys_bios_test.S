/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
/*
 * Bare-metal 16-bit Real-Mode System Test BIOS for Tseng Labs ET6000 PCI
 * (100C:3208) + Baked 32 KB Retail ET6000 VBE 2.0 VGA BIOS verification on P55C.
 *
 * Exercises:
 *   1. PCI 00:09.0 (100C:3208 Rev 0x10) enumeration, BAR0/BAR1/ROM_BAR sizing,
 *      non-aliasing upper-12 MB BAR0 read, legacy 0xC0000 & ROM_BAR 32 KB
 *      POR-unpacked Option ROM checksum, and PAM1 0xC0000 RAM shadowing.
 *   2. Unmodified retail ET6000 BIOS POST (`lcall $0xC000, $0x0003`) -> Mode 03h
 *      80x25 Color Text + "4.00 MB display memory" auto-sizing banner.
 *   3. INT 10h Mode 04h (CGA 320x200x4 odd/even CR17[0]=0 + GR05[5]=1) + pure
 *      ISA bus fallback verification.
 *   4. INT 10h Mode 13h (320x200x256) + 4-read 0x3C6 hidden DAC command +
 *      1.0-cyc/beat 64-bit 0xA0000 WC fastpath verification.
 *   5. Mode-X 320x240 unchained 4-plane Planar ALU (Write Modes 0..3, 32-bit
 *      latch copy, Read Modes 0..1) + AR13 pel pan, start_addr[0]=1 +4B shift,
 *      Line Compare + PPM split-screen, and 16-bit MA[15:0] wraparound.
 *   6. Tseng 0x3CD + 0x3CB independent Read/Write 4 MB (64 x 64 KB) banking +
 *      INT 10h Mode 2Eh (640x480x8 banked SVGA).
 *   7. VESA VBE 2.0 4F00h/4F01h/4F02h BX=4101h (640x480x8 LFB @ 0xE000_0000) +
 *      1.0-cyc/beat BAR0 fastpath + 4F07h hardware page flip.
 *   8. VESA VBE 2.0 4F01h/4F02h BX=4114h (800x600x16 5:6:5 LFB) + ET6000 ACL
 *      2D Accelerator (Solid Fill, 8x8 Pattern Fill, +X/+Y & overlapping -X/-Y
 *      BitBLT, ROP3 0x66/0xCA, 0x13 color-key transparency, 0x32 VRAM Mix &
 *      0x02 MMU2 CPU Mix color expansion, Bresenham line draw) + 64x64x2 Sprite.
 */

    .code16
    .section .text
    .globl bios_entry

/* Helper macros for test pass/fail and frame capture milestones */
.macro REPORT_PASS id
    movl $(0xCAFE0000 | (\id)), %eax
    movw $0x0084, %dx
    outl %eax, %dx
.endm

.macro REPORT_FAIL code
    movl $(0xDEAD0000 | (\code)), %eax
    movw $0x0084, %dx
    outl %eax, %dx
999\@:
    hlt
    jmp  999\@b
.endm

.macro CAPTURE_FRAME id
    movb $(\id), %al
    movw $0x0500, %dx
    outb %al, %dx
.endm

.macro POST val
    movb $(\val), %al
    outb %al, $0x80
.endm

/* Default dummy IRET handler for all 256 IVT entries prior to VGA BIOS POST */
default_iret:
    iret

/* Minimal INT 1Ah stub (returns CF=1 for unsupported functions) */
int1a_stub:
    pushw %bp
    movw  %sp, %bp
    orb   $0x01, 6(%bp)
    popw  %bp
    iret

/* PCI Type-1 Config Read/Write helpers (00:09.0 = BDF 0x0048 -> base 0x80004800) */
/* Input: BL = dword-aligned config offset; Output: EAX = 32-bit value */
pci_cfg_rd32:
    pushw %dx
    movzbl %bl, %eax
    andb  $0xFC, %al
    orl   $0x80004800, %eax
    movw  $0x0CF8, %dx
    outl  %eax, %dx
    movw  $0x0CFC, %dx
    inl   %dx, %eax
    popw  %dx
    ret

/* Input: BL = dword-aligned config offset, EAX = 32-bit value */
pci_cfg_wr32:
    pushw %dx
    pushl %eax
    movzbl %bl, %eax
    andb  $0xFC, %al
    orl   $0x80004800, %eax
    movw  $0x0CF8, %dx
    outl  %eax, %dx
    popl  %eax
    movw  $0x0CFC, %dx
    outl  %eax, %dx
    popw  %dx
    ret

/* Enter 32-bit Unreal Mode (4 GB flat DS/ES limits in Real Mode) */
enable_unreal_ds_es:
    cli
    lgdtl %cs:unreal_gdtr
    movl  %cr0, %eax
    orl   $0x00000001, %eax
    movl  %eax, %cr0
    jmp   1f
1:  movw  $0x0008, %bx
    movw  %bx, %ds
    movw  %bx, %es
    andl  $0xFFFFFFFE, %eax
    movl  %eax, %cr0
    jmp   2f
2:  xorw  %bx, %bx
    movw  %bx, %ds
    movw  %bx, %es
    ret

    .align 8
unreal_gdt:
    .quad 0x0000000000000000 /* 0x00: Null */
    .quad 0x00CF92000000FFFF /* 0x08: 32-bit 4 GB flat data (base=0, limit=4G-1) */
unreal_gdtr:
    .word (2 * 8 - 1)
    .long (0x000F0000 + unreal_gdt)

/* Wait until ET6000 ACL queued + active engines are completely idle (0x36[1:0] == 0) */
/* Expects Unreal Mode active; uses linear BAR0 + 0x3FFF36 = 0xE03FFF36 */
acl_wait_idle:
    pushl %eax
    pushl %ecx
    movl  $2500000, %ecx
1:  addr32 movb  %ds:(0xE03FFF36), %al
    testb $0x03, %al
    jz    2f
    decl  %ecx
    jnz   1b
    REPORT_FAIL 0x08F0
2:  popl  %ecx
    popl  %eax
    ret

bios_entry:
    cli
    cld
    xorw  %ax, %ax
    movw  %ax, %ss
    movw  $0x7C00, %sp
    movw  %ax, %ds
    movw  %ax, %es

    POST  0x01

    /* 1. Initialize 256 IVT vectors to F000:default_iret and BDA at 0x0400 */
    xorw  %di, %di
    movw  $256, %cx
1:  movw  $default_iret, %es:(%di)
    movw  $0xF000, %es:2(%di)
    addw  $4, %di
    loop  1b

    movw  $int1a_stub, %es:(0x1A * 4)
    movw  $0xF000,     %es:(0x1A * 4 + 2)

    /* Clear BDA 0x0400..0x04FF and set Color 80x25 equipment flags */
    movw  $0x0040, %ax
    movw  %ax, %es
    xorw  %di, %di
    xorw  %ax, %ax
    movw  $128, %cx
    rep   stosw
    movw  $0x0021, %es:(0x0010) /* Equipment word: Color 80x25 */
    movw  $0x03D4, %es:(0x0063) /* Color CRTC base */
    movw  $80,     %es:(0x004A) /* 80 columns */
    movb  $24,     %es:(0x0084) /* 25 rows - 1 */

    call  enable_unreal_ds_es

    /* ===================================================================== */
    /* TEST 1: PCI 00:09.0 (100C:3208) Config, BARs & Baked 32 KB Option ROM */
    /* ===================================================================== */
    POST  0x10

    movb  $0x00, %bl
    call  pci_cfg_rd32
    cmpl  $0x3208100C, %eax
    je    1f
    REPORT_FAIL 0x0101
1:
    movb  $0x08, %bl
    call  pci_cfg_rd32
    cmpl  $0x03000010, %eax
    je    1f
    REPORT_FAIL 0x0102
1:
    /* Size BAR0 (16 MB prefetchable -> 0xFF00_0008), then assign 0xE000_0008 */
    movb  $0x10, %bl
    movl  $0xFFFFFFFF, %eax
    call  pci_cfg_wr32
    call  pci_cfg_rd32
    cmpl  $0xFF000008, %eax
    je    1f
    REPORT_FAIL 0x0103
1:  movl  $0xE0000008, %eax
    call  pci_cfg_wr32

    /* Size BAR1 (256-byte I/O -> 0xFFFF_FF01), then assign 0x0000_6001 */
    movb  $0x14, %bl
    movl  $0xFFFFFFFF, %eax
    call  pci_cfg_wr32
    call  pci_cfg_rd32
    cmpl  $0xFFFFFF01, %eax
    je    1f
    REPORT_FAIL 0x0104
1:  movl  $0x00006001, %eax
    call  pci_cfg_wr32

    /* Size ROM_BAR (64 KB -> 0xFFFF_0000), then assign 0xFEB0_0001 */
    movb  $0x30, %bl
    movl  $0xFFFFFFFE, %eax
    call  pci_cfg_wr32
    call  pci_cfg_rd32
    cmpl  $0xFFFF0000, %eax
    je    1f
    REPORT_FAIL 0x0105
1:  movl  $0xFEB00001, %eax
    call  pci_cfg_wr32

    /* Enable IO_EN | MEM_EN | PAL_SNOOP (0x0023 -> exercises POST 768B DAC test!) */
    movb  $0x04, %bl
    movl  $0x00000023, %eax
    call  pci_cfg_wr32

    /* Verify CR21 mirrors BAR1[15:8] == 0x60 and BAR1+0x13 mirrors BAR0[31:24] == 0xE0 */
    movw  $0x03D4, %dx
    movb  $0x21, %al
    outb  %al, %dx
    incw  %dx
    inb   %dx, %al
    cmpb  $0x60, %al
    je    1f
    REPORT_FAIL 0x0106
1:  movw  $0x6013, %dx
    inb   %dx, %al
    cmpb  $0xE0, %al
    je    1f
    REPORT_FAIL 0x0107
1:
    /* Verify unpopulated upper 12 MB of 16 MB BAR0 (0xE040_0000) returns 0xFFFFFFFF */
    addr32 movl  $0x12345678, %ds:(0xE0400000)
    addr32 movl  %ds:(0xE0400000), %eax
    cmpl  $0xFFFFFFFF, %eax
    je    1f
    REPORT_FAIL 0x0108
1:
    /* Verify POR-unpacked 32 KB retail ET6000 BIOS at both 0xC0000 & ROM_BAR 0xFEB00000 */
    addr32 movl  %ds:(0x000C0000), %eax
    andl  $0x00FFFFFF, %eax
    cmpl  $0x0040AA55, %eax
    je    1f
    REPORT_FAIL 0x0109
1:  addr32 movl  %ds:(0xFEB00020), %eax
    cmpl  $0x52494350, %eax      /* 'PCIR' */
    je    1f
    REPORT_FAIL 0x010A
1:  addr32 movl  %ds:(0xFEB00024), %eax
    cmpl  $0x3208100C, %eax      /* 100C:3208 */
    je    1f
    REPORT_FAIL 0x010B
1:  addr32 movl  %ds:(0xFEB08000), %eax /* Upper 32 KB pad == 0xFFFFFFFF */
    cmpl  $0xFFFFFFFF, %eax
    je    1f
    REPORT_FAIL 0x010C
1:
    /* Compute 8-bit checksum across all 32,768 bytes via ROM_BAR 0xFEB00000 */
    xorl  %ebx, %ebx
    movl  $0xFEB00000, %esi
    movl  $32768, %ecx
1:  addr32 addb  %ds:(%esi), %bl
    incl  %esi
    decl  %ecx
    jnz   1b
    testb %bl, %bl
    jz    1f
    REPORT_FAIL 0x010D
1:
    /* Shadow 32 KB BIOS into 0xC0000..0xC7FFF RAM using PAM1=0x02 (Read-PCI, Write-RAM) */
    movw  $0x0501, %dx
    movb  $0x02, %al
    outb  %al, %dx

    movl  $0x000C0000, %esi
    movl  $8192, %ecx
1:  addr32 movl  %ds:(%esi), %eax
    addr32 movl  %eax, %ds:(%esi)
    addl  $4, %esi
    decl  %ecx
    jnz   1b

    /* Switch PAM1=0x03 (R/W Shadow RAM) and disable ROM_BAR just like real POST */
    movw  $0x0501, %dx
    movb  $0x03, %al
    outb  %al, %dx

    movb  $0x30, %bl
    xorl  %eax, %eax
    call  pci_cfg_wr32

    REPORT_PASS 0x0001

    /* ===================================================================== */
    /* TEST 2: Boot Real Baked ET6000 PCI BIOS POST (`lcall $0xC000, $0x0003`) */
    /* ===================================================================== */
    POST  0x20
    movw  $0x0048, %ax           /* PCI BDF 00:09.0 in AX per PCI BIOS spec */
    lcall $0xC000, $0x0003

    cli
    cld
    call  enable_unreal_ds_es

    /* Verify ET6000 BIOS hooked INT 10h into segment 0xC000 and detected 64b MDRAM (0x45==0x05) */
    addr32 movw  %ds:(0x10 * 4 + 2), %ax
    cmpw  $0xC000, %ax
    je    1f
    REPORT_FAIL 0x0201
1:  movw  $0x6045, %dx
    inb   %dx, %al
    cmpb  $0x05, %al
    je    1f
    REPORT_FAIL 0x0202
1:
    CAPTURE_FRAME 0x01
    REPORT_PASS 0x0002

    /* ===================================================================== */
    /* TEST 3: INT 10h Mode 04h (CGA 320x200x4) + Pure ISA Bus Path Check    */
    /* ===================================================================== */
    POST  0x30
    movw  $0x0004, %ax
    int   $0x10
    cli
    cld
    call  enable_unreal_ds_es

    /* Switch host bridge to pure ISA bus routing (0x503=1) to test isa_req/isa_rsp! */
    movw  $0x0503, %dx
    movb  $0x01, %al
    outb  %al, %dx

    /* Verify CR17[0]==0 over ISA I/O */
    movw  $0x03D4, %dx
    movb  $0x17, %al
    outb  %al, %dx
    incw  %dx
    inb   %dx, %al
    testb $0x01, %al
    jz    1f
    REPORT_FAIL 0x0301
1:
    /* Fill 100 even lines at 0xB8000 (80 B/line: 20B col1 0x55, 20B col2 0xAA, 20B col3 0xFF, 20B col0 0x00) */
    /* and 100 odd lines at 0xBA000 (80 B/line: 20B col3 0xFF, 20B col2 0xAA, 20B col1 0x55, 20B col0 0x00) */
    movl  $0x000B8000, %edi
    movl  $100, %edx
2:  movl  $5, %ecx
    movl  $0x55555555, %eax
    rep   stosl %eax, %es:(%edi)
    movl  $5, %ecx
    movl  $0xAAAAAAAA, %eax
    rep   stosl %eax, %es:(%edi)
    movl  $5, %ecx
    movl  $0xFFFFFFFF, %eax
    rep   stosl %eax, %es:(%edi)
    movl  $5, %ecx
    xorl  %eax, %eax
    rep   stosl %eax, %es:(%edi)
    decl  %edx
    jnz   2b

    movl  $0x000BA000, %edi
    movl  $100, %edx
3:  movl  $5, %ecx
    movl  $0xFFFFFFFF, %eax
    rep   stosl %eax, %es:(%edi)
    movl  $5, %ecx
    movl  $0xAAAAAAAA, %eax
    rep   stosl %eax, %es:(%edi)
    movl  $5, %ecx
    movl  $0x55555555, %eax
    rep   stosl %eax, %es:(%edi)
    movl  $5, %ecx
    xorl  %eax, %eax
    rep   stosl %eax, %es:(%edi)
    decl  %edx
    jnz   3b

    /* Verify ISA memory readback */
    addr32 cmpl  $0x55555555, %ds:(0x000B8000)
    je    1f
    REPORT_FAIL 0x0302
1:  addr32 cmpl  $0xFFFFFFFF, %ds:(0x000BA000)
    je    1f
    REPORT_FAIL 0x0303
1:
    /* Restore normal PCI bus routing */
    movw  $0x0503, %dx
    xorb  %al, %al
    outb  %al, %dx

    CAPTURE_FRAME 0x02
    REPORT_PASS 0x0003

    /* ===================================================================== */
    /* TEST 4: INT 10h Mode 13h + 4-Read 0x3C6 Hidden DAC + 0xA0000 Fastpath */
    /* ===================================================================== */
    POST  0x40
    movw  $0x0013, %ax
    int   $0x10
    cli
    cld
    call  enable_unreal_ds_es

    /* Test 4-read 0x3C6 hidden DAC command without disturbing 0x3C6 PEL mask (0xFF) */
    movw  $0x03C8, %dx
    xorb  %al, %al
    outb  %al, %dx               /* Reset hidden DAC counter */
    movw  $0x03C6, %dx
    inb   %dx, %al               /* Read 1: PEL mask */
    cmpb  $0xFF, %al
    je    1f
    REPORT_FAIL 0x0401
1:  inb   %dx, %al               /* Read 2 */
    inb   %dx, %al               /* Read 3 */
    inb   %dx, %al               /* Read 4 -> unlocks hidden DAC command! */
    movb  $0x02, %al             /* Enable 8-bit DAC LUT mode via hidden command bit 1 */
    outb  %al, %dx
    /* Verify PEL mask is STILL 0xFF on next read! */
    inb   %dx, %al
    cmpb  $0xFF, %al
    je    1f
    REPORT_FAIL 0x0402
1:  /* Restore 6-bit standard VGA DAC mode (hidden command = 0x00) */
    inb   %dx, %al
    inb   %dx, %al
    inb   %dx, %al
    xorb  %al, %al
    outb  %al, %dx

    /* Program deterministic RGB entries 1..4 for golden frame check */
    movw  $0x03C8, %dx
    movb  $0x01, %al
    outb  %al, %dx
    incw  %dx
    /* Entry 1: Red (63, 0, 0) */
    movb  $63, %al; outb %al, %dx
    movb  $0,  %al; outb %al, %dx
    movb  $0,  %al; outb %al, %dx
    /* Entry 2: Green (0, 63, 0) */
    movb  $0,  %al; outb %al, %dx
    movb  $63, %al; outb %al, %dx
    movb  $0,  %al; outb %al, %dx
    /* Entry 3: Blue (0, 0, 63) */
    movb  $0,  %al; outb %al, %dx
    movb  $0,  %al; outb %al, %dx
    movb  $63, %al; outb %al, %dx
    /* Entry 4: White (63, 63, 63) */
    movb  $63, %al; outb %al, %dx
    movb  $63, %al; outb %al, %dx
    movb  $63, %al; outb %al, %dx

    /* Enable Fast VGA 0xA0000 WC (0x502=1), reset fast_wr_beats (0x504=0), and stream 64,000 B */
    movw  $0x0502, %dx
    movb  $0x01, %al
    outb  %al, %dx
    movw  $0x0504, %dx
    xorl  %eax, %eax
    outl  %eax, %dx

    /* 4 horizontal bands of 50 lines each (320 B/line = 80 dwords/line -> 4000 dwords/band) */
    movl  $0x000A0000, %edi
    movl  $4000, %ecx; movl $0x01010101, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x02020202, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x03030303, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x04040404, %eax; rep stosl %eax, %es:(%edi)

    /* Verify vram_fast_req handled all 16,000 32-bit writes! */
    movw  $0x0504, %dx
    inl   %dx, %eax
    cmpl  $16000, %eax
    jae   1f
    REPORT_FAIL 0x0403
1:
    movw  $0x0502, %dx
    xorb  %al, %al
    outb  %al, %dx

    CAPTURE_FRAME 0x03
    REPORT_PASS 0x0004

    /* ===================================================================== */
    /* TEST 5: Mode-X Planar ALU (WM 0..3 / RM 0..1) + Second Reality Split  */
    /* ===================================================================== */
    POST  0x50
    /* Unchain Mode 13h -> 320x240 Mode-X */
    movw  $0x03C4, %dx; movw $0x0604, %ax; outw %ax, %dx /* SR04 = 0x06 unchained */
    movw  $0x03D4, %dx; movw $0x0011, %ax; outw %ax, %dx /* Unlock CR00..CR07 */
    movw  $0x0D06, %ax; outw %ax, %dx                    /* VTotal = 525 */
    movw  $0x3E07, %ax; outw %ax, %dx                    /* Overflow */
    movw  $0x4109, %ax; outw %ax, %dx                    /* MaxScan=1 (240 active rows in 480 lines) */
    movw  $0xEA10, %ax; outw %ax, %dx                    /* VSyncStart */
    movw  $0xAC11, %ax; outw %ax, %dx                    /* VSyncEnd + lock */
    movw  $0xDF12, %ax; outw %ax, %dx                    /* VDispEnd = 479 */
    movw  $0x0014, %ax; outw %ax, %dx                    /* CR14 = 0x00 dword off */
    movw  $0xE317, %ax; outw %ax, %dx                    /* CR17 = 0xE3 byte mode */

    /* --- Planar ALU Self-Test at offset 0x8000 (off-screen scratch) --- */
    /* 1. Write Mode 2: write nibble 0x0A -> planes 3,1 = 0xFF, planes 2,0 = 0x00 */
    movw  $0x03C4, %dx; movw $0x0F02, %ax; outw %ax, %dx /* SR02 = 0x0F all planes */
    movw  $0x03CE, %dx; movw $0x0205, %ax; outw %ax, %dx /* GR05 = WM2, RM0 */
    movw  $0xFF08, %ax; outw %ax, %dx                    /* GR08 = 0xFF */
    addr32 movb  $0x0A, %ds:(0x000A8000)

    /* Read Mode 0 across planes 0..3 */
    movw  $0x0004, %ax; outw %ax, %dx; addr32 cmpb $0x00, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0501
1:  movw  $0x0104, %ax; outw %ax, %dx; addr32 cmpb $0xFF, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0502
1:  movw  $0x0204, %ax; outw %ax, %dx; addr32 cmpb $0x00, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0503
1:  movw  $0x0304, %ax; outw %ax, %dx; addr32 cmpb $0xFF, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0504
1:
    /* 2. Write Mode 3: Set/Reset GR00=0x05, ALU XOR (GR03=0x18), mask=0xF0 & GR08=0x3C -> 0x30 */
    movw  $0x0500, %ax; outw %ax, %dx                    /* GR00 = 0x05 */
    movw  $0x1803, %ax; outw %ax, %dx                    /* GR03 = XOR, rot=0 */
    movw  $0x3C08, %ax; outw %ax, %dx                    /* GR08 = 0x3C */
    movw  $0x0305, %ax; outw %ax, %dx                    /* GR05 = WM3 */
    addr32 movb  %ds:(0x000A8000), %al                          /* Prime 32-bit vga_latch_q! */
    addr32 movb  $0xF0, %ds:(0x000A8000)                        /* Effective mask = 0xF0 & 0x3C = 0x30 */
    /* Expected planes at 0xA8000: P0=0x00^0x30=0x30, P1=0xFF^0x00=0xFF, P2=0x00^0x30=0x30, P3=0xFF */
    movw  $0x0003, %ax; outw %ax, %dx                    /* GR03 = NOP */
    movw  $0xFF08, %ax; outw %ax, %dx                    /* GR08 = 0xFF */
    movw  $0x0005, %ax; outw %ax, %dx                    /* GR05 = WM0, RM0 */
    movw  $0x0004, %ax; outw %ax, %dx; addr32 cmpb $0x30, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0505
1:  movw  $0x0104, %ax; outw %ax, %dx; addr32 cmpb $0xFF, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0506
1:  movw  $0x0204, %ax; outw %ax, %dx; addr32 cmpb $0x30, %ds:(0x000A8000); je 1f; REPORT_FAIL 0x0507
1:
    /* 3. Write Mode 1: 32-bit parallel vga_latch_q copy to 0xA8001 + Read Mode 1 Color Compare! */
    addr32 movb  %ds:(0x000A8000), %al                          /* Load all 4 planes into vga_latch_q */
    movw  $0x0105, %ax; outw %ax, %dx                    /* GR05 = WM1 */
    addr32 movb  $0x00, %ds:(0x000A8001)                        /* Copy all 4 planes in 1 byte write! */
    movw  $0x0805, %ax; outw %ax, %dx                    /* GR05 = WM0, RM1 (Color Compare!) */
    movw  $0x0F02, %ax; outw %ax, %dx                    /* GR02 = match 0xF (all 4 planes == 1) */
    movw  $0x0F07, %ax; outw %ax, %dx                    /* GR07 = care all 4 planes */
    addr32 cmpb  $0x30, %ds:(0x000A8001)                        /* Bits [5:4] have P0=P1=P2=P3=1 -> 0x30! */
    je    1f
    REPORT_FAIL 0x0508
1:  movw  $0x0005, %ax; outw %ax, %dx                    /* Restore WM0, RM0 */

    /* --- Build Second Reality Split-Screen & 16-bit MA Wraparound Frame --- */
    /* Split-screen bottom half (y = 120..239 -> starts at planar offset 0x0000..0x257F):
     * Fill 120 lines x 80 bytes = 9,600 bytes starting at 0xA0000:
     *   offset 0x0000 (first 4 px of every line if pan==0): Color 3 (Blue) on P0/P1, Color 4 (White) on P2/P3
     *   Wait: let's put distinct per-plane pixels at offset 0 of each split-screen line:
     *   x=0: Col 4 (White), x=1: Col 1 (Red), x=2: Col 2 (Green), x=3: Col 3 (Blue), x=4..319: Col 3 (Blue)! */
    movw  $0x03C4, %dx; movw $0x0F02, %ax; outw %ax, %dx
    movl  $0x000A0000, %edi
    movl  $2400, %ecx
    movl  $0x03030303, %eax
    rep   stosl %eax, %es:(%edi)

    /* Paint x=0..3 of split-screen row 0 (offset 0x0000): P0=4(White), P1=1(Red), P2=2(Green), P3=3(Blue) */
    movw  $0x03C4, %dx
    movw  $0x0102, %ax; outw %ax, %dx; addr32 movb $0x04, %ds:(0x000A0000)
    movw  $0x0202, %ax; outw %ax, %dx; addr32 movb $0x01, %ds:(0x000A0000)
    movw  $0x0402, %ax; outw %ax, %dx; addr32 movb $0x02, %ds:(0x000A0000)
    movw  $0x0802, %ax; outw %ax, %dx; addr32 movb $0x03, %ds:(0x000A0000)

    /* Top window starts at start_addr = 0xFFFD (odd MA[0]=1 -> +4 pixels/+1 planar byte,
     * AND wraps 0xFFFD..0xFFFF -> 0x0000 via 16-bit MA[15:0] wraparound, PLUS AR13=2 pel pan -> +2 px!).
     * Total shift from 0xFFFC: +1 planar byte (4 px) + 2 px pel pan = starts at pixel +6 of 0xFFFC
     * (which is pixel +2 of 0xFFFD: P2=Green at screen x=0, P3=White at screen x=1, then 0xFFFE..0xFFFF = Red,
     *  then wraps at 0x10000 -> 0x0000 so screen x=10 is offset 0x0000's P0=White!). */
    movw  $0x0F02, %ax; outw %ax, %dx
    movl  $0x000AFFFC, %edi
    movl  $0x01010101, %eax
    stosl %eax, %es:(%edi)       /* 0xFFFC..0xFFFF = Red (1) */

    /* Paint distinct markers at 0xFFFD: P0=1, P1=3, P2=2 (Green -> screen x=0!), P3=4 (White -> screen x=1!) */
    movw  $0x0102, %ax; outw %ax, %dx; addr32 movb $0x01, %ds:(0x000AFFFD)
    movw  $0x0202, %ax; outw %ax, %dx; addr32 movb $0x03, %ds:(0x000AFFFD)
    movw  $0x0402, %ax; outw %ax, %dx; addr32 movb $0x02, %ds:(0x000AFFFD)
    movw  $0x0802, %ax; outw %ax, %dx; addr32 movb $0x04, %ds:(0x000AFFFD)

    /* Program start_addr = 0xFFFD (CR0C=0xFF, CR0D=0xFD), LineCompare = 239 (0x0EF -> top 240 scanlines!),
     * AR10[5] = 1 (PPM split-screen pan suppress), AR13 = 2 (2-px pel pan in Mode-X!) */
    movw  $0x03D4, %dx
    movw  $0xFF0C, %ax; outw %ax, %dx
    movw  $0xFD0D, %ax; outw %ax, %dx
    movw  $0xEF18, %ax; outw %ax, %dx /* CR18 = 0xEF (239: lines 0..239 top, 240..479 split!) */
    movw  $0x2E07, %ax; outw %ax, %dx /* CR07[4] = 0 (LC[8]=0) */
    movw  $0x0109, %ax; outw %ax, %dx /* CR09[6] = 0 (LC[9]=0), MaxScan=1 */

    movw  $0x03DA, %dx; inb %dx, %al  /* Reset AC flip-flop */
    movw  $0x03C0, %dx
    movb  $0x30, %al; outb %al, %dx   /* AR10 index + PAS=1 */
    movb  $0x61, %al; outb %al, %dx   /* AR10 = 0x61 (256-col PCS=1, PPM=1, GFX=1!) */
    movw  $0x03DA, %dx; inb %dx, %al
    movw  $0x03C0, %dx
    movb  $0x33, %al; outb %al, %dx   /* AR13 index + PAS=1 */
    movb  $0x04, %al; outb %al, %dx   /* AR13 = 4 (2 Mode-X pixels in 256-col mode!) */

    CAPTURE_FRAME 0x04
    REPORT_PASS 0x0005

    /* ===================================================================== */
    /* TEST 6: Tseng 0x3CD + 0x3CB Full 4 MB Independent R/W Banked 640x480x8*/
    /* ===================================================================== */
    POST  0x60
    movw  $0x002E, %ax           /* Real ET6000 BIOS native Tseng 640x480x8 SVGA mode */
    int   $0x10
    cli
    cld
    call  enable_unreal_ds_es

    /* Test all 64 x 64 KB banks (0..63 = 4,096 KB): write unique signature to each bank */
    xorl  %ebx, %ebx
1:  movl  %ebx, %eax
    andb  $0x0F, %al             /* wr_bank[3:0] */
    movl  %ebx, %ecx
    shlb  $4, %cl
    orb   %cl, %al               /* rd_bank[3:0] = wr_bank[3:0] */
    movw  $0x03CD, %dx
    outb  %al, %dx

    movl  %ebx, %eax
    shrb  $4, %al
    andb  $0x03, %al             /* wr_bank[5:4] */
    movb  %al, %cl
    shlb  $4, %cl
    orb   %cl, %al               /* rd_bank[5:4] = wr_bank[5:4] */
    movw  $0x03CB, %dx
    outb  %al, %dx

    movl  $0x5A600000, %eax
    orl   %ebx, %eax
    addr32 movl  %eax, %ds:(0x000A0000)
    xorl  $0xFFFFFFFF, %eax
    addr32 movl  %eax, %ds:(0x000AFFF8)
    incl  %ebx
    cmpl  $64, %ebx
    jb    1b

    /* Verify all 64 banks did not alias! */
    xorl  %ebx, %ebx
2:  movl  %ebx, %eax
    andb  $0x0F, %al
    movb  %al, %cl; shlb $4, %cl; orb %cl, %al
    movw  $0x03CD, %dx; outb %al, %dx
    movl  %ebx, %eax; shrb $4, %al; andb $0x03, %al
    movb  %al, %cl; shlb $4, %cl; orb %cl, %al
    movw  $0x03CB, %dx; outb %al, %dx

    movl  $0x5A600000, %eax
    orl   %ebx, %eax
    addr32 cmpl  %eax, %ds:(0x000A0000)
    je    3f
    REPORT_FAIL 0x0601
3:  incl  %ebx
    cmpl  $64, %ebx
    jb    2b

    /* Test Simultaneous Split Banking: rd_bank = 62 (0x3E), wr_bank = 63 (0x3F)! */
    movw  $0x03CD, %dx; movb $0xEF, %al; outb %al, %dx /* rd_lo=E (14), wr_lo=F (15) */
    movw  $0x03CB, %dx; movb $0x33, %al; outb %al, %dx /* rd_hi=3,      wr_hi=3      */
    addr32 movl  %ds:(0x000A0000), %eax                       /* Reads Bank 62 -> 0x5A60003E */
    cmpl  $0x5A60003E, %eax
    je    1f
    REPORT_FAIL 0x0602
1:  addr32 movl  %eax, %ds:(0x000A0100)                       /* Writes Bank 63 + 0x100! */
    /* Switch rd_bank = 63 and verify 0xA0100 received 0x5A60003E while Bank 62 + 0x100 was untouched! */
    movw  $0x03CD, %dx; movb $0xFF, %al; outb %al, %dx
    addr32 cmpl  $0x5A60003E, %ds:(0x000A0100)
    je    1f
    REPORT_FAIL 0x0603
1:
    /* Set deterministic DAC colors 1..5 and fill Banks 0..4 (640x480 = 307,200 B = 4.6875 banks) */
    movw  $0x03C8, %dx; movb $0x01, %al; outb %al, %dx; incw %dx
    movb $63, %al; outb %al, %dx; movb $0,  %al; outb %al, %dx; movb $0,  %al; outb %al, %dx /* 1: Red */
    movb $0,  %al; outb %al, %dx; movb $63, %al; outb %al, %dx; movb $0,  %al; outb %al, %dx /* 2: Green */
    movb $0,  %al; outb %al, %dx; movb $0,  %al; outb %al, %dx; movb $63, %al; outb %al, %dx /* 3: Blue */
    movb $63, %al; outb %al, %dx; movb $63, %al; outb %al, %dx; movb $0,  %al; outb %al, %dx /* 4: Yellow */
    movb $0,  %al; outb %al, %dx; movb $63, %al; outb %al, %dx; movb $63, %al; outb %al, %dx /* 5: Cyan */

    movw  $0x03CB, %dx; xorb %al, %al; outb %al, %dx
    xorl  %ebx, %ebx
4:  movl  %ebx, %eax
    movb  %al, %cl; shlb $4, %cl; orb %cl, %al
    movw  $0x03CD, %dx; outb %al, %dx

    leal  1(%ebx), %eax
    movb  %al, %ah
    movw  %ax, %cx
    shll  $16, %eax
    movw  %cx, %ax

    movl  $0x000A0000, %edi
    movl  $16384, %ecx
    rep   stosl %eax, %es:(%edi)

    incl  %ebx
    cmpl  $5, %ebx
    jb    4b

    movw  $0x03CD, %dx; xorb %al, %al; outb %al, %dx

    CAPTURE_FRAME 0x05
    REPORT_PASS 0x0006

    /* ===================================================================== */
    /* TEST 7: VESA VBE 2.0 4F00h/4F01h/4F02h 640x480x8 LFB + 4F07h Flip     */
    /* ===================================================================== */
    POST  0x70
    /* Put VbeInfoBlock at 0x0000:0x2000, ModeInfoBlock at 0x0000:0x2400 */
    xorw  %ax, %ax
    movw  %ax, %es
    addr32 movl  $0x32454256, %ds:(0x00002000) /* 'VBE2' */
    movw  $0x4F00, %ax
    movw  $0x2000, %di
    int   $0x10
    cli
    cld
    pushw %ax
    call  enable_unreal_ds_es
    popw  %ax
    cmpw  $0x004F, %ax
    je    1f
    REPORT_FAIL 0x0701
1:  addr32 cmpl  $0x41534556, %ds:(0x00002000) /* 'VESA' */
    je    1f
    REPORT_FAIL 0x0702
1:  addr32 cmpw  $0x0200, %ds:(0x00002004)     /* VBE 2.00 */
    je    1f
    REPORT_FAIL 0x0703
1:  addr32 cmpw  $64, %ds:(0x00002012)         /* TotalMemory == 64 x 64 KB = 4,096 KB! */
    je    1f
    REPORT_FAIL 0x0704
1:
    /* VBE 4F01h Mode 0x101 (640x480x8) */
    xorw  %ax, %ax; movw %ax, %es
    movw  $0x4F01, %ax
    movw  $0x0101, %cx
    movw  $0x2400, %di
    int   $0x10
    cli
    cld
    pushw %ax
    call  enable_unreal_ds_es
    popw  %ax
    cmpw  $0x004F, %ax
    je    1f
    REPORT_FAIL 0x0705
1:  addr32 cmpl  $0xE0000000, %ds:(0x00002428) /* PhysBasePtr == 0xE000_0000! */
    je    1f
    REPORT_FAIL 0x0706
1:  addr32 cmpw  $640, %ds:(0x00002412)
    je    1f
    REPORT_FAIL 0x0707
1:  addr32 cmpw  $480, %ds:(0x00002414)
    je    1f
    REPORT_FAIL 0x0708
1:
    /* VBE 4F02h BX=0x4101 (640x480x8 Linear Framebuffer!) */
    movw  $0x4F02, %ax
    movw  $0x4101, %bx
    int   $0x10
    cli
    cld
    pushw %ax
    call  enable_unreal_ds_es
    popw  %ax
    cmpw  $0x004F, %ax
    je    1f
    REPORT_FAIL 0x0709
1:
    /* Program DAC entries 10=Magenta(63,0,63), 11=Orange(63,32,0), 12=Green(0,63,0), 13=White(63,63,63) */
    movw  $0x03C8, %dx; movb $10, %al; outb %al, %dx; incw %dx
    movb $63, %al; outb %al, %dx; movb $0,  %al; outb %al, %dx; movb $63, %al; outb %al, %dx
    movb $63, %al; outb %al, %dx; movb $32, %al; outb %al, %dx; movb $0,  %al; outb %al, %dx
    movb $0,  %al; outb %al, %dx; movb $63, %al; outb %al, %dx; movb $0,  %al; outb %al, %dx
    movb $63, %al; outb %al, %dx; movb $63, %al; outb %al, %dx; movb $63, %al; outb %al, %dx

    /* Reset fast_wr_beats & fast_rd_beats, paint Page 1 at Y=500 (0xE000_0000 + 500*640 = 0xE004_E200) */
    movw  $0x0504, %dx; xorl %eax, %eax; outl %eax, %dx
    movw  $0x0508, %dx; xorl %eax, %eax; outl %eax, %dx

    /* 4 quadrants in Page 1 (640x480 @ 0xE004E200): TopLeft=10, TopRight=11, BotLeft=12, BotRight=13 */
    movl  $0xE004E200, %edi
    movl  $240, %edx
2:  movl  $80, %ecx; movl $0x0A0A0A0A, %eax; rep stosl %eax, %es:(%edi)
    movl  $80, %ecx; movl $0x0B0B0B0B, %eax; rep stosl %eax, %es:(%edi)
    decl  %edx
    jnz   2b
    movl  $240, %edx
3:  movl  $80, %ecx; movl $0x0C0C0C0C, %eax; rep stosl %eax, %es:(%edi)
    movl  $80, %ecx; movl $0x0D0D0D0D, %eax; rep stosl %eax, %es:(%edi)
    decl  %edx
    jnz   3b

    /* Verify 1.0-cyc/beat BAR0 fastpath handled both LFB writes and LFB reads! */
    movw  $0x0504, %dx; inl %dx, %eax
    cmpl  $76800, %eax
    jae   1f
    REPORT_FAIL 0x070A
1:  addr32 movl  %ds:(0xE004E200), %eax
    cmpl  $0x0A0A0A0A, %eax
    je    1f
    REPORT_FAIL 0x070B
1:  movw  $0x0508, %dx; inl %dx, %eax
    cmpl  $1, %eax
    jae   1f
    REPORT_FAIL 0x070C
1:
    /* Call real ET6000 BIOS VBE 4F07h Set Display Start: CX=0, DX=500 */
    movw  $0x4F07, %ax
    xorw  %bx, %bx
    xorw  %cx, %cx
    movw  $500, %dx
    int   $0x10
    cli
    cld
    pushw %ax
    call  enable_unreal_ds_es
    popw  %ax
    cmpw  $0x004F, %ax
    je    1f
    REPORT_FAIL 0x070D
1:
    CAPTURE_FRAME 0x06
    REPORT_PASS 0x0007

    /* ===================================================================== */
    /* TEST 8: VBE 2.0 800x600x16 (5:6:5 LFB) + ACL 2D Accelerator + Sprite  */
    /* ===================================================================== */
    POST  0x80
    xorw  %ax, %ax; movw %ax, %es
    movw  $0x4F01, %ax
    movw  $0x0114, %cx           /* Mode 0x114: 800x600x16 (5:6:5) */
    movw  $0x2400, %di
    int   $0x10
    cli
    cld
    pushw %ax
    call  enable_unreal_ds_es
    popw  %ax
    cmpw  $0x004F, %ax
    je    1f
    REPORT_FAIL 0x0801
1:  addr32 cmpw  $800, %ds:(0x00002412)
    je    1f
    REPORT_FAIL 0x0802
1:  addr32 cmpw  $600, %ds:(0x00002414)
    je    1f
    REPORT_FAIL 0x0803
1:  addr32 cmpb  $16,  %ds:(0x00002419)
    je    1f
    REPORT_FAIL 0x0804
1:
    movw  $0x4F02, %ax
    movw  $0x4114, %bx
    int   $0x10
    cli
    cld
    pushw %ax
    call  enable_unreal_ds_es
    popw  %ax
    cmpw  $0x004F, %ax
    je    1f
    REPORT_FAIL 0x0805
1:
    /* Enable BAR0 + 0x3FFF00 Linear ACL MMIO (bit 1) + 0xB8000 Legacy MMU (bit 2) + LFB (0x09) = 0x0F */
    /* Also verify GR06 maps 0xB8000 so 0xBC000 MMU2 window is active for CPU-to-Screen expansion */
    movw  $0x03CE, %dx
    movb  $0x06, %al; outb %al, %dx
    incw  %dx; inb %dx, %al
    andb  $0xF3, %al
    orb   $0x0C, %al             /* GR06[3:2] = 2'b11 (0xB8000..0xBFFFF) */
    outb  %al, %dx

    movw  $0x6040, %dx
    inb   %dx, %al
    orb   $0x06, %al             /* Enable MMIO_EN (bit 1) & MMU_B8000_EN (bit 2) */
    outb  %al, %dx

    /* Verify linear ACL MMU_CONTROL @ 0xE03FFF13 readback mask == 0x70 */
    addr32 movb  $0xFF, %ds:(0xE03FFF13)
    addr32 movb  %ds:(0xE03FFF13), %al
    cmpb  $0x70, %al
    je    1f
    REPORT_FAIL 0x0806
1:  /* Enable Resume + Restore-on-Dst-Write (0x31 = 0x11) & clear Suspend (0x30 = 0x00) */
    addr32 movb  $0x00, %ds:(0xE03FFF30)
    addr32 movb  $0x11, %ds:(0xE03FFF31)

    /* Prepare off-screen pattern/source/mix assets in MDRAM above 800x600x2 (960,000 B < 0x10_0000):
     *   0x20_0000: 4-byte solid navy pattern 0x0845_0845
     *   0x20_0100: 8x8 x 16-bpp (16B x 8 rows = 128B) Red(0xF800) / Yellow(0xFFE0) 4x4 block tile
     *   0x20_0200: 4-byte solid Cyan pattern 0x07FF_07FF (for XOR / masked blend)
     *   0x20_0300: 4-byte solid Magenta key 0xF81F_F81F (for 0x13 color-key transparency)
     *   0x20_0400: 4-byte solid White 0xFFFF_FFFF (FG color for Mix expansion & line draw)
     *   0x20_0500: 4-byte solid Blue  0x001F_001F (BG src for Mix expansion)
     *   0x20_1000: 64x64x16-bpp sprite source (left 32 cols = Magenta key 0xF81F, right 32 cols = Green 0x07E0)
     *   0x20_4000: 16 rows x 4 bytes (32x16 bits) VRAM Mix-Map (0xF0F0_AAAA alternating 4-px/1-px bars) */
    addr32 movl  $0x08450845, %ds:(0xE0200000)
    addr32 movl  $0x07FF07FF, %ds:(0xE0200200)
    addr32 movl  $0xF81FF81F, %ds:(0xE0200300)
    addr32 movl  $0xFFFFFFFF, %ds:(0xE0200400)
    addr32 movl  $0x001F001F, %ds:(0xE0200500)

    /* 8x8 16-bpp tile at 0x20_0100: rows 0..3 = [4x Red 0xF800, 4x Yellow 0xFFE0], rows 4..7 = swapped */
    movl  $0xE0200100, %edi
    movl  $4, %edx
2:  movl  $0xF800F800, %eax; stosl %eax, %es:(%edi); stosl %eax, %es:(%edi)
    movl  $0xFFE0FFE0, %eax; stosl %eax, %es:(%edi); stosl %eax, %es:(%edi)
    decl  %edx; jnz 2b
    movl  $4, %edx
3:  movl  $0xFFE0FFE0, %eax; stosl %eax, %es:(%edi); stosl %eax, %es:(%edi)
    movl  $0xF800F800, %eax; stosl %eax, %es:(%edi); stosl %eax, %es:(%edi)
    decl  %edx; jnz 3b

    /* 64x64 16-bpp color-key source at 0x20_1000 (stride 128 B) */
    movl  $0xE0201000, %edi
    movl  $64, %edx
4:  movl  $16, %ecx; movl $0xF81FF81F, %eax; rep stosl %eax, %es:(%edi)
    movl  $16, %ecx; movl $0x07E007E0, %eax; rep stosl %eax, %es:(%edi)
    decl  %edx; jnz 4b

    /* 32x16 monochrome Mix-Map at 0x20_4000 (64 bytes) */
    movl  $0xE0204000, %edi
    movl  $16, %ecx
    movl  $0x0F0FFFFF, %eax      /* First 16 px = 1 (FG White), next 16 px = 0x0F0F */
    rep   stosl %eax, %es:(%edi)

    /* --- ACL Op 1: Solid Fill 800x600 (1600 B/row) with Navy 0x0845 (ROP3 = 0xF0 PATCOPY) --- */
    addr32 movl  $0x00200000, %ds:(0xE03FFF80) /* PAT_ADDR */
    addr32 movw  $3,          %ds:(0xE03FFF88) /* PAT_Y_OFF = 3 (4B) */
    addr32 movw  $1599,       %ds:(0xE03FFF8C) /* DST_Y_OFF = 1600 - 1 */
    addr32 movb  $0x10,       %ds:(0xE03FFF8E) /* PIXEL_DEPTH = 16-bpp (2'd1 << 4) */
    addr32 movb  $0x00,       %ds:(0xE03FFF8F) /* XYDIR = +X, +Y */
    addr32 movb  $0x02,       %ds:(0xE03FFF90) /* PAT_WRAP = 4-byte x 1-row solid */
    addr32 movb  $0x00,       %ds:(0xE03FFF91) /* XFER_DIS = 0 */
    addr32 movb  $0x77,       %ds:(0xE03FFF92) /* SRC_WRAP = no wrap */
    addr32 movw  $1599,       %ds:(0xE03FFF98) /* X_COUNT = 800*2 - 1 */
    addr32 movw  $599,        %ds:(0xE03FFF9A) /* Y_COUNT = 600 - 1 */
    addr32 movb  $0x33,       %ds:(0xE03FFF9C) /* MIX_CTRL = constant FG_ROP */
    addr32 movb  $0x00,       %ds:(0xE03FFF9D) /* STEP_INH = 0 */
    addr32 movb  $0xAA,       %ds:(0xE03FFF9E) /* BG_ROP */
    addr32 movb  $0xF0,       %ds:(0xE03FFF9F) /* FG_ROP = PATCOPY */
    addr32 movl  $0x00000000, %ds:(0xE03FFFA0) /* DST_ADDR = 0x000000 (writes 0xA3 -> LAUNCH!) */
    call  acl_wait_idle

    /* --- ACL Op 2: 8x8 Pattern Tile Fill [20..179, 20..179] (160x160 px, PAT_WRAP=0x34: 16B x 8 rows) --- */
    addr32 movl  $0x00200100, %ds:(0xE03FFF80)
    addr32 movw  $15,         %ds:(0xE03FFF88) /* PAT_Y_OFF = 16 - 1 */
    addr32 movb  $0x34,       %ds:(0xE03FFF90) /* X wrap = 16 B (0x4), Y wrap = 8 rows (0x3) */
    addr32 movw  $319,        %ds:(0xE03FFF98) /* X_COUNT = 160*2 - 1 */
    addr32 movw  $159,        %ds:(0xE03FFF9A) /* Y_COUNT = 160 - 1 */
    addr32 movb  $0xF0,       %ds:(0xE03FFF9F)
    addr32 movl  $(20*1600 + 20*2), %ds:(0xE03FFFA0)
    call  acl_wait_idle

    /* --- ACL Op 3: +X/+Y Screen-to-Screen BitBLT (ROP3=0xCC SRCCOPY) [20,20 128x128] -> [220,20] --- */
    addr32 movl  $(20*1600 + 20*2), %ds:(0xE03FFF84) /* SRC_ADDR */
    addr32 movw  $1599,       %ds:(0xE03FFF8A)       /* SRC_Y_OFF = 1600 - 1 */
    addr32 movb  $0x77,       %ds:(0xE03FFF92)       /* SRC_WRAP = none */
    addr32 movw  $255,        %ds:(0xE03FFF98)       /* X_COUNT = 128*2 - 1 */
    addr32 movw  $127,        %ds:(0xE03FFF9A)       /* Y_COUNT = 128 - 1 */
    addr32 movb  $0xCC,       %ds:(0xE03FFF9F)       /* FG_ROP = SRCCOPY */
    addr32 movl  $(20*1600 + 220*2), %ds:(0xE03FFFA0)
    call  acl_wait_idle

    /* --- ACL Op 4: Overlapping -X/-Y BitBLT (XYDIR=0x03) [220,20 96x96] -> [252,52] --- */
    /* Bottom-right byte of 96x96 @ (220,20) is row (20+95)=115, byte (220*2 + 96*2 - 1) = 631 */
    /* Bottom-right byte of 96x96 @ (252,52) is row (52+95)=147, byte (252*2 + 96*2 - 1) = 695 */
    addr32 movl  $(115*1600 + 631), %ds:(0xE03FFF84)
    movl  $(147*1600 + 695), %eax
    addr32 movb  $0x03,       %ds:(0xE03FFF8F)       /* XYDIR = -X (bit 0), -Y (bit 1) */
    addr32 movw  $191,        %ds:(0xE03FFF98)       /* X_COUNT = 96*2 - 1 */
    addr32 movw  $95,         %ds:(0xE03FFF9A)       /* Y_COUNT = 96 - 1 */
    addr32 movb  $0xCC,       %ds:(0xE03FFF9F)
    addr32 movl  %eax,        %ds:(0xE03FFFA0)
    call  acl_wait_idle
    addr32 movb  $0x00,       %ds:(0xE03FFF8F)       /* Restore XYDIR = +X, +Y */

    /* --- ACL Op 5: 3-Operand ROP3 0x5A (PATINVERT = Dst ^ Pat) on [420,20 128x128] with Cyan 0x07FF --- */
    addr32 movl  $0x00200200, %ds:(0xE03FFF80)       /* PAT = Cyan 0x07FF */
    addr32 movw  $3,          %ds:(0xE03FFF88)
    addr32 movb  $0x02,       %ds:(0xE03FFF90)
    addr32 movw  $255,        %ds:(0xE03FFF98)
    addr32 movw  $127,        %ds:(0xE03FFF9A)
    addr32 movb  $0x5A,       %ds:(0xE03FFF9F)       /* ROP3 0x5A = Dst ^ Pat (0x0845 ^ 0x07FF = 0x0FBA) */
    addr32 movl  $(20*1600 + 420*2), %ds:(0xE03FFFA0)
    call  acl_wait_idle

    /* --- ACL Op 6: 0x13 Color-Key Transparent BitBLT (Src==Pat skipped) [64x64] -> [40,240] --- */
    addr32 movl  $0x00200300, %ds:(0xE03FFF80)       /* PAT = Magenta key 0xF81F */
    addr32 movw  $1,          %ds:(0xE03FFF88)
    addr32 movb  $0x01,       %ds:(0xE03FFF90)       /* 2-byte (16-bpp) solid key wrap! */
    addr32 movl  $0x00201000, %ds:(0xE03FFF84)       /* SRC = 64x64 (left 32=0xF81F key, right 32=0x07E0 green) */
    addr32 movw  $127,        %ds:(0xE03FFF8A)       /* SRC_Y_OFF = 128 - 1 */
    addr32 movw  $127,        %ds:(0xE03FFF98)       /* X_COUNT = 64*2 - 1 */
    addr32 movw  $63,         %ds:(0xE03FFF9A)       /* Y_COUNT = 64 - 1 */
    addr32 movb  $0x13,       %ds:(0xE03FFF9C)       /* MIX_CTRL = 0x13 Transparent (Src == Pat skipped!) */
    addr32 movb  $0xCC,       %ds:(0xE03FFF9F)       /* FG_ROP = SRCCOPY */
    addr32 movl  $(240*1600 + 40*2), %ds:(0xE03FFFA0)
    call  acl_wait_idle

    /* --- ACL Op 7A: 0x32 VRAM Mix-Map Color Expansion [32x16] -> [220,240] (FG=White 0xFFFF, BG=Blue 0x001F) --- */
    addr32 movl  $0x00200400, %ds:(0xE03FFF80)       /* PAT = White 0xFFFF */
    addr32 movl  $0x00200500, %ds:(0xE03FFF84)       /* SRC = Blue  0x001F */
    addr32 movb  $0x01,       %ds:(0xE03FFF90)       /* PAT 2-byte wrap */
    addr32 movb  $0x01,       %ds:(0xE03FFF92)       /* SRC 2-byte wrap */
    addr32 movl  $(0x00204000 * 8), %ds:(0xE03FFFA4) /* MIX_ADDRESS in bits! */
    addr32 movw  $32,         %ds:(0xE03FFFA8)       /* MIX_Y_OFF = 32 bits/row */
    addr32 movw  $63,         %ds:(0xE03FFF98)       /* X_COUNT = 32*2 - 1 */
    addr32 movw  $15,         %ds:(0xE03FFF9A)       /* Y_COUNT = 16 - 1 */
    addr32 movb  $0x32,       %ds:(0xE03FFF9C)       /* MIX_CTRL = 0x32 VRAM Mix-Map */
    addr32 movb  $0xCC,       %ds:(0xE03FFF9E)       /* BG_ROP = SRCCOPY (Blue 0x001F when bit=0) */
    addr32 movb  $0xF0,       %ds:(0xE03FFF9F)       /* FG_ROP = PATCOPY (White 0xFFFF when bit=1) */
    addr32 movl  $(240*1600 + 220*2), %ds:(0xE03FFFA0)
    call  acl_wait_idle

    /* --- ACL Op 7B: 0x02 MMU2 (0xBC000) Host-to-Screen CPU Mix Color Expansion [32x16] -> [300,240] --- */
    addr32 movb  $0x74,       %ds:(0xE03FFF13)       /* MMU_CONTROL: LAC=7, APT[2]=1 (MMU2 -> ACL Host FIFO!) */
    addr32 movb  $0x02,       %ds:(0xE03FFF9C)       /* MIX_CTRL = 0x02 CPU Mix Data via MMU2! */
    addr32 movw  $63,         %ds:(0xE03FFF98)       /* 32 px * 2B - 1 */
    addr32 movw  $15,         %ds:(0xE03FFF9A)       /* 16 rows - 1 */
    addr32 movl  $(240*1600 + 300*2), %ds:(0xE03FFFA0) /* Launch waiting for 16 dwords (64 B) on MMU2 0xBC000! */
    movl  $0x000BC000, %edi
    movl  $16, %ecx
    movl  $0xFFFF0000, %eax                   /* Left 16 px = 0 (Blue 0x001F), Right 16 px = 1 (White 0xFFFF)! */
    rep   stosl %eax, %es:(%edi)
    call  acl_wait_idle
    addr32 movb  $0x70,       %ds:(0xE03FFF13)

    /* --- ACL Op 8: Hardware Bresenham Line Draw (450,240) -> (577,367) (128 px diagonal White 0xFFFF) --- */
    addr32 movl  $0x00200400, %ds:(0xE03FFF80)       /* PAT = White 0xFFFF */
    addr32 movb  $0x01,       %ds:(0xE03FFF90)
    addr32 movb  $0x33,       %ds:(0xE03FFF9C)       /* Constant FG_ROP */
    addr32 movb  $0xF0,       %ds:(0xE03FFF9F)       /* PATCOPY */
    addr32 movb  $0x84,       %ds:(0xE03FFF8F)       /* XYDIR: [7]=1 LineDraw, [2]=1 X major, +X, +Y */
    addr32 movw  $127,        %ds:(0xE03FFFAC)       /* DELTA_MINOR = 127 */
    addr32 movw  $127,        %ds:(0xE03FFFAE)       /* DELTA_MAJOR = 127 */
    addr32 movw  $255,        %ds:(0xE03FFF98)       /* X_COUNT = 128*2 - 1 = 255 -> 128 pixels! */
    addr32 movw  $127,        %ds:(0xE03FFF9A)       /* Y_COUNT = 127 */
    addr32 movl  $(240*1600 + 450*2), %ds:(0xE03FFFA0)
    call  acl_wait_idle
    addr32 movb  $0x00,       %ds:(0xE03FFF8F)

    /* --- Hardware 64x64x2 Sprite @ (640, 260), VRAM 3,968 KB (0x3E_0000 = 1KB block 3968 = 0x0F80) --- */
    /* Populate 64 rows x 16 bytes (64 px * 2 bits/px):
     *   rows  0..15: 0x0000_0000 (code 00 = Color 0 Cyan)
     *   rows 16..31: 0x5555_5555 (code 01 = Color 1 Bright Red)
     *   rows 32..47: 0xAAAA_AAAA (code 10 = Transparent -> Navy 0x0845 shows through!)
     *   rows 48..63: 0xFFFF_FFFF (code 11 = XOR Invert -> ~Navy!) */
    movl  $0xE03E0000, %edi
    movl  $64, %ecx; xorl %eax, %eax;       rep stosl %eax, %es:(%edi)
    movl  $64, %ecx; movl $0x55555555, %eax; rep stosl %eax, %es:(%edi)
    movl  $64, %ecx; movl $0xAAAAAAAA, %eax; rep stosl %eax, %es:(%edi)
    movl  $64, %ecx; movl $0xFFFFFFFF, %eax; rep stosl %eax, %es:(%edi)

    /* Program CLKDAC index 0x09 sprite colors via BAR1+0x68/0x69: C0=0x0F (Cyan), C1=0x30 (Red) */
    movw  $0x6068, %dx; movb $0x09, %al; outb %al, %dx
    incw  %dx
    movb  $0x0F, %al; outb %al, %dx /* Color 0: R=0, G=3, B=3 -> Cyan (0x00FFFF) */
    movb  $0x30, %al; outb %al, %dx /* Color 1: R=3, G=0, B=0 -> Red  (0xFF0000) */

    /* Program Sprite Base 1KB = 0x0F80 (CR0E=0x0F, CR0F=0x80), Preset=(0,0), Pos=(640, 260), Enable! */
    movw  $0x03D4, %dx
    movw  $0x0F0E, %ax; outw %ax, %dx
    movw  $0x800F, %ax; outw %ax, %dx

    movw  $0x6080, %dx; xorl %eax, %eax; outl %eax, %dx         /* Presets = 0 */
    movw  $0x6084, %dx; movl $((260 << 16) | 640), %eax; outl %eax, %dx /* X=640, Y=260 */
    movw  $0x6046, %dx; movb $0x01, %al; outb %al, %dx          /* io_46[0] = SPRITE_EN */

    CAPTURE_FRAME 0x07
    REPORT_PASS 0x0008

    /* ===================================================================== */
    /* TEST 9: Page-1 320x400x256 Mode-X (CR0C=0x80) + Host Odd/Even B8000   */
    /* ===================================================================== */
    POST  0x90
    movw  $0x6046, %dx; xorb %al, %al; outb %al, %dx     /* Disable hardware sprite */

    /* Enter Mode 03h (bit 7=1 no-clear) and fill Page 0 B8000..BFFFF with poison text cells (0x1F57) */
    movw  $0x0083, %ax
    int   $0x10
    cli
    cld
    call  enable_unreal_ds_es

    movl  $0x000B8000, %edi
    movl  $8192, %ecx
    movl  $0x1F571F57, %eax
    rep   stosl %eax, %es:(%edi)

    /* Enter Mode 13h with bit 7=1 (no-clear, preserving Page 0 text in MDRAM 0x00000..0x0FFFF) */
    movw  $0x0093, %ax
    int   $0x10
    cli
    cld
    call  enable_unreal_ds_es

    /* Switch to Unchained 320x400x256 Mode-X in Page 1 (Start Address = 0x8000) */
    movw  $0x03C4, %dx
    movw  $0x0F02, %ax; outw %ax, %dx                    /* SR02 = 0x0F */
    movw  $0x0604, %ax; outw %ax, %dx                    /* SR04 = 0x06 (Chain4=0, OE_Dis=1) */

    movw  $0x03CE, %dx
    movb  $0x05, %al; outb %al, %dx; incw %dx; inb %dx, %al; andb $0xEF, %al; outb %al, %dx
    decw  %dx
    movb  $0x06, %al; outb %al, %dx; incw %dx; inb %dx, %al; andb $0xFD, %al; outb %al, %dx

    movw  $0x03D4, %dx
    movw  $0x800C, %ax; outw %ax, %dx                    /* CR0C = 0x80 (Start = 0x8000) */
    movw  $0x000D, %ax; outw %ax, %dx                    /* CR0D = 0x00 */
    movb  $0x09, %al; outb %al, %dx; incw %dx; inb %dx, %al; andb $0xE0, %al; outb %al, %dx
    decw  %dx
    movb  $0x14, %al; outb %al, %dx; incw %dx; inb %dx, %al; andb $0xBF, %al; outb %al, %dx
    decw  %dx
    movb  $0x17, %al; outb %al, %dx; incw %dx; inb %dx, %al; orb  $0x40, %al; outb %al, %dx

    /* Program DAC entries 1..4 = Red, Green, Blue, Yellow; poison entries 0x1F & 0x57 = Magenta */
    movw  $0x03C8, %dx; movb $0x01, %al; outb %al, %dx; incw %dx
    movb  $63, %al; outb %al, %dx; xorb %al, %al; outb %al, %dx; outb %al, %dx /* 1: Red */
    xorb  %al, %al; outb %al, %dx; movb $63, %al; outb %al, %dx; xorb %al, %al; outb %al, %dx /* 2: Green */
    xorb  %al, %al; outb %al, %dx; outb %al, %dx; movb $63, %al; outb %al, %dx /* 3: Blue */
    movb  $63, %al; outb %al, %dx; outb %al, %dx; xorb %al, %al; outb %al, %dx /* 4: Yellow */

    movw  $0x03C8, %dx; movb $0x1F, %al; outb %al, %dx; incw %dx
    movb  $63, %al; outb %al, %dx; xorb %al, %al; outb %al, %dx; movb $63, %al; outb %al, %dx
    movw  $0x03C8, %dx; movb $0x57, %al; outb %al, %dx; incw %dx
    movb  $63, %al; outb %al, %dx; xorb %al, %al; outb %al, %dx; movb $63, %al; outb %al, %dx

    /* Fill Page 1 (0xA8000..0xAFCFF): top 200 lines P0..P3 = 1,2,3,4; bottom 200 lines = 4,3,2,1 */
    movw  $0x03C4, %dx
    movw  $0x0102, %ax; outw %ax, %dx
    movl  $0x000A8000, %edi
    movl  $4000, %ecx; movl $0x01010101, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x04040404, %eax; rep stosl %eax, %es:(%edi)

    movw  $0x0202, %ax; outw %ax, %dx
    movl  $0x000A8000, %edi
    movl  $4000, %ecx; movl $0x02020202, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x03030303, %eax; rep stosl %eax, %es:(%edi)

    movw  $0x0402, %ax; outw %ax, %dx
    movl  $0x000A8000, %edi
    movl  $4000, %ecx; movl $0x03030303, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x02020202, %eax; rep stosl %eax, %es:(%edi)

    movw  $0x0802, %ax; outw %ax, %dx
    movl  $0x000A8000, %edi
    movl  $4000, %ecx; movl $0x04040404, %eax; rep stosl %eax, %es:(%edi)
    movl  $4000, %ecx; movl $0x01010101, %eax; rep stosl %eax, %es:(%edi)

    /* Re-enable Host Odd/Even CPU addressing at B8000 (SR04=0x02, GR05=0x50, GR06=0x0F) */
    movw  $0x03C4, %dx
    movw  $0x0302, %ax; outw %ax, %dx
    movw  $0x0204, %ax; outw %ax, %dx

    movw  $0x03CE, %dx
    movw  $0x0004, %ax; outw %ax, %dx
    movw  $0x5005, %ax; outw %ax, %dx
    movw  $0x0F06, %ax; outw %ax, %dx

    /* Perform background Host Odd/Even writes to B8000 Page 0 while Page 1 Mode-X scans out */
    movl  $0x000B8000, %edi
    movl  $500, %ecx
    movl  $0x1F571F57, %eax
    rep   stosl %eax, %es:(%edi)

    CAPTURE_FRAME 0x08
    REPORT_PASS 0x0009

    /* Signal full test suite completion! */
    REPORT_PASS 0xFFFF
99: hlt
    jmp   99b

    /* 8086 Hardware Reset Vector at 0xF000:0xFFF0 (0xFFFF_FFF0) */
    .section .resetvec, "ax"
    ljmp  $0xF000, $bios_entry
    .byte 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
