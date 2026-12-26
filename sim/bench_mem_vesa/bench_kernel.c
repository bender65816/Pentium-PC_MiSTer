// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Full-SoC P55C memory & VESA LFB bandwidth/latency microbenchmark kernel.
// Measures exact RDTSC cycle counts across:
//   - Matrox MGA-2064W BAR1 VESA LFB (REP STOSD, REP MOVSD, unrolled MOV32, MMX MOVQ)
//   - Non-sequential LFB writes + immediate read-after-write & BAR0 sync coherency
//   - VGA 0x3DA status polling latency
//   - L1D miss -> L2 hit dependent load latency
//   - L1I miss -> L2 hit 32B instruction linefill latency
//   - L2 dirty victim eviction + DDR3 read fill latency
//   - Main RAM bandwidth (L1D-warm 8 KB & L2-warm 32 KB)

#include <stdint.h>

#define TELEM_ADDR  0x00008000u
#define BAR0_BASE   0xE0000000u
#define BAR1_BASE   0xE1000000u

#define RAM_BUF_A   0x00100000u
#define RAM_BUF_B   0x00120000u
#define CHASE_L2    0x00180000u  // 64 KB (>16/32 KB L1D, <256 KB L2)
#define CODE_SLED   0x001A0000u  // 32/64 KB (>16/32 KB L1I, <256 KB L2)
#define CHASE_DDR   0x00200000u  // 512 KB (>256 KB L2)
#define ET6K_IO_BAR 0xD800u

struct __attribute__((packed)) BenchTelem {
    uint32_t magic;
    uint32_t status;
    uint32_t lfb_bytes;
    uint32_t ram_l1_bytes;
    uint32_t ram_l2_bytes;
    uint32_t l2_chase_loads;
    uint32_t l1i_sled_lines;
    uint32_t ddr_dirty_loads;
    uint32_t poll_3da_iters;
    uint32_t raw_err_cnt;

    uint64_t cyc_lfb_stosd;
    uint64_t cyc_lfb_movsd;
    uint64_t cyc_lfb_mov32;
    uint64_t cyc_lfb_movq;
    uint64_t cyc_poll_3da;
    uint64_t cyc_l1d_to_l2_hit;
    uint64_t cyc_l1i_to_l2_hit;
    uint64_t cyc_l2_dirty_miss;
    uint64_t cyc_ram_l1_stosd;
    uint64_t cyc_ram_l1_mov32;
    uint64_t cyc_ram_l1_movq;
    uint64_t cyc_ram_l2_movsd;
    uint64_t cyc_a0000_off_mov32;
    uint64_t cyc_a0000_wc_mov32;
    uint64_t cyc_a0000_wc_movq;
    uint64_t cyc_lfb_read32;
};

static inline void outb(uint16_t port, uint8_t v) {
    __asm__ volatile ("outb %0, %1" :: "a"(v), "Nd"(port) : "memory");
}

static inline uint8_t inb(uint16_t port) {
    uint8_t v;
    __asm__ volatile ("inb %1, %0" : "=a"(v) : "Nd"(port) : "memory");
    return v;
}

static inline void outl(uint16_t port, uint32_t v) {
    __asm__ volatile ("outl %0, %1" :: "a"(v), "Nd"(port) : "memory");
}

static inline uint32_t inl(uint16_t port) {
    uint32_t v;
    __asm__ volatile ("inl %1, %0" : "=a"(v) : "Nd"(port) : "memory");
    return v;
}

static inline uint64_t rdtsc64(void) {
    uint32_t lo, hi;
    __asm__ volatile ("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t reg) {
    uint32_t addr = 0x80000000u | ((uint32_t)bus << 16) | ((uint32_t)dev << 11) |
                    ((uint32_t)fn << 8) | (reg & 0xFCu);
    outl(0x0CF8, addr);
    return inl(0x0CFC);
}

static void pci_cfg_write32(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t reg, uint32_t val) {
    uint32_t addr = 0x80000000u | ((uint32_t)bus << 16) | ((uint32_t)dev << 11) |
                    ((uint32_t)fn << 8) | (reg & 0xFCu);
    outl(0x0CF8, addr);
    outl(0x0CFC, val);
}

static uint32_t init_svga_lfb_640x480x8(int *is_et6000_out) {
    uint32_t vid_did = pci_cfg_read32(0, 9, 0, 0x00);
    if (vid_did == 0x3208100Cu) {
        *is_et6000_out = 1;
        // Program Tseng Labs ET6000 (00:09.0) BAR0 (16 MB MDRAM LFB) & BAR1 (256 B I/O)
        pci_cfg_write32(0, 9, 0, 0x10, BAR0_BASE);
        pci_cfg_write32(0, 9, 0, 0x14, ET6K_IO_BAR | 1u);
        pci_cfg_write32(0, 9, 0, 0x04, 0x00000003u);

        // Tseng KEY unlock + active 640x480x8 linear SVGA scanout
        outb(0x3C2, 0x63);
        outb(0x3BF, 0x03);
        outb(0x3D8, 0xA0);
        outb(0x3C4, 0x01); outb(0x3C5, 0x01);
        outb(0x3C4, 0x04); outb(0x3C5, 0x0E);
        outb(0x3CE, 0x05); outb(0x3CF, 0x40);
        outb(0x3CE, 0x06); outb(0x3CF, 0x05);
        outb(0x3D4, 0x01); outb(0x3D5, 79);   // HDisp = 80 chars = 640 px
        outb(0x3D4, 0x12); outb(0x3D5, 0xDF); // VDisp = 480 lines
        outb(0x3D4, 0x07); outb(0x3D5, 0x12);
        outb(0x3D4, 0x13); outb(0x3D5, 40);   // 640-byte pitch
        outb(0x3D4, 0x36); outb(0x3D5, 0x10); // CR36[4] = Linear aperture enable
        outb(ET6K_IO_BAR + 0x40u, 0x01u);     // SYS_CONF[0] = LIN_EN
        outb(ET6K_IO_BAR + 0x42u, 0x00u);     // 8bpp linear unpacker
        return BAR0_BASE;
    }

    *is_et6000_out = 0;
    // Program Matrox MGA-2064W (00:09.0) BAR0, BAR1, and MSE
    pci_cfg_write32(0, 9, 0, 0x10, BAR0_BASE);
    pci_cfg_write32(0, 9, 0, 0x14, BAR1_BASE);
    pci_cfg_write32(0, 9, 0, 0x04, 0x00000003u);

    // Enable color I/O + RAM decode (MISC = 0x63)
    outb(0x3C2, 0x63);
    // Unblank screen (SR01 = 0x01) so Priority-0 DDR3 scanout fetcher runs realistic traffic
    outb(0x3C4, 0x01); outb(0x3C5, 0x01);
    // Pitch = 640 bytes -> CR13 = 40 (640 / 16 in MGA mode)
    outb(0x3D4, 0x13); outb(0x3D5, 40);
    // Enable MGA native linear mode (CRTCEXT3[7] = mgamode = 1)
    outb(0x3DE, 0x03); outb(0x3DF, 0x80);
    return BAR1_BASE;
}

void bench_main(void);

__attribute__((section(".text.start"), naked))
void _start(void) {
    __asm__ volatile (
        "movl $0x00080000, %%esp\n\t"
        "call bench_main\n\t"
        "1: hlt\n\t"
        "jmp 1b\n\t"
        ::: "memory"
    );
}

void bench_main(void) {
    volatile struct BenchTelem *t = (volatile struct BenchTelem *)TELEM_ADDR;
    for (uint32_t i = 0; i < sizeof(struct BenchTelem) / 4; ++i) {
        ((volatile uint32_t *)TELEM_ADDR)[i] = 0;
    }

    outb(0x80, 0x10);
    int is_et6000 = 0;
    const uint32_t lfb_base = init_svga_lfb_640x480x8(&is_et6000);

    const uint32_t LFB_BYTES = 8192u; // 8 KB per LFB sub-test
    t->lfb_bytes = LFB_BYTES;

    // Pre-fill RAM_BUF_A (8 KB) so source lines are initialized
    volatile uint32_t *ram_a = (volatile uint32_t *)RAM_BUF_A;
    for (uint32_t i = 0; i < LFB_BYTES / 4; ++i) {
        ram_a[i] = 0xA5000000u ^ (i * 0x01010101u) ^ i;
    }

    // -------------------------------------------------------------------------
    // 1. VESA LFB REP STOSD (8 KB -> lfb_base + 0x0000)
    // -------------------------------------------------------------------------
    outb(0x80, 0x11);
    {
        uint32_t dst = lfb_base + 0x0000u;
        uint32_t cnt = LFB_BYTES / 4u;
        uint32_t pat = 0x12345678u;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "cld\n\t"
            "rep stosl\n\t"
            : "+D"(dst), "+c"(cnt)
            : "a"(pat)
            : "memory"
        );
        // Include architectural LFB read sync so posted writes drain completely
        (void)*(volatile uint32_t *)(lfb_base + 0x0000u);
        uint64_t t1 = rdtsc64();
        t->cyc_lfb_stosd = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 2. VESA LFB REP MOVSD (8 KB RAM_BUF_A warm in L1D -> lfb_base + 0x2000)
    // -------------------------------------------------------------------------
    outb(0x80, 0x12);
    {
        // Warm RAM_BUF_A in L1D first so we isolate LFB write throughput
        uint32_t acc = 0;
        for (uint32_t i = 0; i < LFB_BYTES / 4u; i += 8) acc ^= ram_a[i];
        (void)acc;

        uint32_t src = RAM_BUF_A;
        uint32_t dst = lfb_base + 0x2000u;
        uint32_t cnt = LFB_BYTES / 4u;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "cld\n\t"
            "rep movsl\n\t"
            : "+S"(src), "+D"(dst), "+c"(cnt)
            :
            : "memory"
        );
        (void)*(volatile uint32_t *)(lfb_base + 0x2000u);
        uint64_t t1 = rdtsc64();
        t->cyc_lfb_movsd = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 3. VESA LFB Unrolled 32-bit MOV (8 KB -> lfb_base + 0x4000)
    // -------------------------------------------------------------------------
    outb(0x80, 0x13);
    {
        uint32_t dst = lfb_base + 0x4000u;
        uint32_t iters = LFB_BYTES / 64u;
        uint32_t pat = 0xCAFEBABEu;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "1:\n\t"
            "movl %2,  0(%0)\n\t"
            "movl %2,  4(%0)\n\t"
            "movl %2,  8(%0)\n\t"
            "movl %2, 12(%0)\n\t"
            "movl %2, 16(%0)\n\t"
            "movl %2, 20(%0)\n\t"
            "movl %2, 24(%0)\n\t"
            "movl %2, 28(%0)\n\t"
            "movl %2, 32(%0)\n\t"
            "movl %2, 36(%0)\n\t"
            "movl %2, 40(%0)\n\t"
            "movl %2, 44(%0)\n\t"
            "movl %2, 48(%0)\n\t"
            "movl %2, 52(%0)\n\t"
            "movl %2, 56(%0)\n\t"
            "movl %2, 60(%0)\n\t"
            "addl $64, %0\n\t"
            "decl %1\n\t"
            "jnz 1b\n\t"
            : "+r"(dst), "+r"(iters)
            : "r"(pat)
            : "cc", "memory"
        );
        (void)*(volatile uint32_t *)(lfb_base + 0x4000u);
        uint64_t t1 = rdtsc64();
        t->cyc_lfb_mov32 = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 4. VESA LFB Unrolled 64-bit MMX MOVQ (8 KB -> lfb_base + 0x6000)
    // -------------------------------------------------------------------------
    outb(0x80, 0x14);
    {
        static const uint64_t mmx_pat = 0x0123456789ABCDEFULL;
        uint32_t dst = lfb_base + 0x6000u;
        uint32_t iters = LFB_BYTES / 64u;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "movq (%2), %%mm0\n\t"
            "1:\n\t"
            "movq %%mm0,  0(%0)\n\t"
            "movq %%mm0,  8(%0)\n\t"
            "movq %%mm0, 16(%0)\n\t"
            "movq %%mm0, 24(%0)\n\t"
            "movq %%mm0, 32(%0)\n\t"
            "movq %%mm0, 40(%0)\n\t"
            "movq %%mm0, 48(%0)\n\t"
            "movq %%mm0, 56(%0)\n\t"
            "addl $64, %0\n\t"
            "decl %1\n\t"
            "jnz 1b\n\t"
            "emms\n\t"
            : "+r"(dst), "+r"(iters)
            : "r"(&mmx_pat)
            : "cc", "memory"
        );
        (void)*(volatile uint32_t *)(lfb_base + 0x6000u);
        uint64_t t1 = rdtsc64();
        t->cyc_lfb_movq = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 4b. VESA LFB Sequential Burst Read (8 KB from lfb_base + 0x2000 -> MDRAM Cache + BL=8 Prefetch)
    // -------------------------------------------------------------------------
    {
        uint32_t src = lfb_base + 0x2000u;
        uint32_t iters = LFB_BYTES / 32u;
        uint32_t rsum = 0;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "1:\n\t"
            "addl  0(%0), %2\n\t"
            "addl  4(%0), %2\n\t"
            "addl  8(%0), %2\n\t"
            "addl 12(%0), %2\n\t"
            "addl 16(%0), %2\n\t"
            "addl 20(%0), %2\n\t"
            "addl 24(%0), %2\n\t"
            "addl 28(%0), %2\n\t"
            "addl $32, %0\n\t"
            "decl %1\n\t"
            "jnz 1b\n\t"
            : "+r"(src), "+r"(iters), "+r"(rsum)
            :
            : "cc", "memory"
        );
        uint64_t t1 = rdtsc64();
        if (rsum == 0) t->raw_err_cnt |= 128u;
        t->cyc_lfb_read32 = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 5. VESA LFB Non-Sequential Vertical Column + Byte/Word Overwrite + Immediate RAW Verify
    // -------------------------------------------------------------------------
    outb(0x80, 0x15);
    {
        volatile uint8_t  *lfb8  = (volatile uint8_t  *)(lfb_base + 0x8000u);
        volatile uint16_t *lfb16 = (volatile uint16_t *)(lfb_base + 0x8000u);
        volatile uint32_t *lfb32 = (volatile uint32_t *)(lfb_base + 0x8000u);
        uint32_t errs = t->raw_err_cnt;

        // Write 16 vertical columns (stride 640 B = 160 dwords)
        for (uint32_t y = 0; y < 16; ++y) {
            lfb32[y * 160u + 0u] = 0x11223344u + y;
            lfb32[y * 160u + 1u] = 0x55667788u + y;
        }
        // Overwrite sub-bytes & sub-words inside the same qword before reading back immediately
        lfb8[1]  = 0xEEu;
        lfb16[1] = 0xBEEFu;
        lfb8[7]  = 0x99u;
        // Immediate read-after-write without explicit fence!
        uint32_t v0 = lfb32[0];
        uint32_t v1 = lfb32[1];
        if (v0 != 0xBEEFEE44u) errs |= 1u;
        if (v1 != 0x99667788u) errs |= 2u;
        for (uint32_t y = 1; y < 16; ++y) {
            if (lfb32[y * 160u + 0u] != (0x11223344u + y)) errs |= 4u;
            if (lfb32[y * 160u + 1u] != (0x55667788u + y)) errs |= 8u;
        }
        lfb32[3] = 0xDEAD1234u;
        if (!is_et6000) {
            (void)*(volatile uint32_t *)(BAR0_BASE + 0x1E14u);
        } else {
            (void)inb(ET6K_IO_BAR + 0x40u);
        }
        if (lfb32[3] != 0xDEAD1234u) errs |= 16u;
        t->raw_err_cnt = errs;
    }

    // -------------------------------------------------------------------------
    // 6. VGA 0x3DA Retrace Status Poll Latency (256 polls)
    // -------------------------------------------------------------------------
    outb(0x80, 0x16);
    {
        const uint32_t N = 256u;
        t->poll_3da_iters = N;
        uint32_t cnt = N;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "movw $0x03DA, %%dx\n\t"
            "1:\n\t"
            "inb %%dx, %%al\n\t"
            "decl %0\n\t"
            "jnz 1b\n\t"
            : "+r"(cnt)
            :
            : "eax", "edx", "cc"
        );
        uint64_t t1 = rdtsc64();
        t->cyc_poll_3da = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 7. L1D Miss -> L2 Hit Latency (64 KB stride-64 pointer chase, 1024 loads)
    // -------------------------------------------------------------------------
    outb(0x80, 0x17);
    {
        const uint32_t NODES = 1024u; // 1024 * 64B = 64 KB (> 16 KB L1D, fits in 256 KB L2)
        t->l2_chase_loads = NODES;
        for (uint32_t i = 0; i < NODES; ++i) {
            // Permutation stepping by 17 lines mod 1024 visits all 1024 nodes, defeating L1D
            uint32_t cur_idx = (i * 17u) & (NODES - 1u);
            uint32_t nxt_idx = ((i + 1u) * 17u) & (NODES - 1u);
            // Vary critical qword offset (0, 8, 16, 24) across lines!
            uint32_t cur_off = (cur_idx & 3u) * 8u;
            uint32_t nxt_off = (nxt_idx & 3u) * 8u;
            *(volatile uint32_t *)(CHASE_L2 + cur_idx * 64u + cur_off) = CHASE_L2 + nxt_idx * 64u + nxt_off;
        }
        // Warm pass to ensure all 64 KB are resident in L2 (while evicting older nodes from 16 KB L1D)
        uint32_t p = CHASE_L2;
        for (uint32_t i = 0; i < NODES; ++i) p = *(volatile uint32_t *)p;

        // Timed dependent pointer-chase pass (every load misses L1D and hits L2!)
        uint32_t cnt = NODES;
        uint64_t t0 = rdtsc64();
        __asm__ volatile (
            "1:\n\t"
            "movl (%0), %0\n\t"
            "decl %1\n\t"
            "jnz 1b\n\t"
            : "+r"(p), "+r"(cnt)
            :
            : "cc"
        );
        uint64_t t1 = rdtsc64();
        if (p == 0) t->raw_err_cnt++;
        t->cyc_l1d_to_l2_hit = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 8. L1I Miss -> L2 Hit Latency (32/64 KB = 1024/2048 x 32B cache lines of JMP + RET)
    // -------------------------------------------------------------------------
    outb(0x80, 0x18);
    {
        const uint32_t SLED_BYTES = is_et6000 ? 65536u : 32768u;
        t->l1i_sled_lines = SLED_BYTES / 32u;
        volatile uint8_t *sled = (volatile uint8_t *)CODE_SLED;
        // Build 32-byte lines: 8 x `incl %eax` (0x40) padded with 4-byte `leal 0(%esi),%esi` or `nop`
        // Using `JMP +30` (EB 1E) at byte 0 of every 32B line touches 1 fetch per 32-byte L1I line!
        for (uint32_t off = 0; off < SLED_BYTES; off += 32u) {
            sled[off + 0] = 0xEBu; // jmp rel8 (+30 -> next 32B cache line!)
            sled[off + 1] = 30u;
            for (uint32_t k = 2; k < 32u; ++k) sled[off + k] = 0x90u;
        }
        sled[SLED_BYTES - 32u + 0] = 0xC3u; // ret on final line

        void (*fn)(void) = (void (*)(void))CODE_SLED;
        // Warm pass: brings all 32 KB into L2 while overflowing 16 KB L1I
        fn();

        uint64_t t0 = rdtsc64();
        fn();
        uint64_t t1 = rdtsc64();
        t->cyc_l1i_to_l2_hit = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 9. L2 Dirty Miss -> DDR3 Evict + Fill Latency (128 set-aliasing dirty lines)
    // -------------------------------------------------------------------------
    outb(0x80, 0x19);
    {
        // 256 KB 4-way L2 has way stride = 64 KB (0x10000).
        // Touching 8 lines at stride 64 KB that map to the SAME L2 set dirties 4 ways,
        // then touching ways 4..7 forces 4 dirty L2 victim writebacks + 4 DDR3 read fills!
        // Repeat across 32 sets = 128 guaranteed dirty L2 evictions + DDR3 demand fills!
        const uint32_t SETS_TEST = 32u;
        t->ddr_dirty_loads = SETS_TEST * 4u;
        for (uint32_t s = 0; s < SETS_TEST; ++s) {
            for (uint32_t w = 0; w < 8u; ++w) {
                volatile uint32_t *line = (volatile uint32_t *)(CHASE_DDR + w * 0x10000u + s * 64u);
                line[0] = 0x55AA0000u + (w << 8) + s;
            }
        }
        // Prime ways 0..3 as dirty in L2 (and evict from L1D by touching 4 ways; L1D way stride is 4 KB, so 64 KB aliases L1D set too!)
        for (uint32_t s = 0; s < SETS_TEST; ++s) {
            for (uint32_t w = 0; w < 4u; ++w) {
                volatile uint32_t *line = (volatile uint32_t *)(CHASE_DDR + w * 0x10000u + s * 64u);
                (void)line[0];
                line[1] = 0x99000000u + (w << 8) + s;
            }
        }
        // Timed pass: reading ways 4..7 misses both L1D and L2, and every victim in L2 is DIRTY!
        uint32_t sum = 0;
        uint64_t t0 = rdtsc64();
        for (uint32_t s = 0; s < SETS_TEST; ++s) {
            sum += *(volatile uint32_t *)(CHASE_DDR + 4u * 0x10000u + s * 64u);
            sum += *(volatile uint32_t *)(CHASE_DDR + 5u * 0x10000u + s * 64u);
            sum += *(volatile uint32_t *)(CHASE_DDR + 6u * 0x10000u + s * 64u);
            sum += *(volatile uint32_t *)(CHASE_DDR + 7u * 0x10000u + s * 64u);
        }
        uint64_t t1 = rdtsc64();
        if (sum == 0) t->raw_err_cnt++;
        t->cyc_l2_dirty_miss = t1 - t0;
    }

    // -------------------------------------------------------------------------
    // 10. Main RAM Bandwidth (L1D-warm 8 KB & L2-warm 32 KB)
    // -------------------------------------------------------------------------
    outb(0x80, 0x1A);
    {
        const uint32_t L1_BYTES = 8192u;
        const uint32_t L2_BYTES = is_et6000 ? 65536u : 32768u;
        t->ram_l1_bytes = L1_BYTES;
        t->ram_l2_bytes = L2_BYTES;

        // Warm 8 KB target in L1D using loads (L1D is write-around on write miss!)
        uint32_t warm_acc = 0;
        for (uint32_t i = 0; i < L1_BYTES / 4u; i += 8u) {
            ((volatile uint32_t *)RAM_BUF_B)[i] = i;
            warm_acc ^= ((volatile uint32_t *)RAM_BUF_B)[i];
        }
        (void)warm_acc;

        // 10a: L1D-warm REP STOSD (8 KB)
        {
            uint32_t dst = RAM_BUF_B;
            uint32_t cnt = L1_BYTES / 4u;
            uint64_t t0 = rdtsc64();
            __asm__ volatile ("cld\n\trep stosl" : "+D"(dst), "+c"(cnt) : "a"(0x5A5A5A5Au) : "memory");
            uint64_t t1 = rdtsc64();
            t->cyc_ram_l1_stosd = t1 - t0;
        }

        // 10b: L1D-warm Unrolled 32-bit MOV (8 KB)
        {
            uint32_t dst = RAM_BUF_B;
            uint32_t iters = L1_BYTES / 64u;
            uint32_t pat = 0xA5A5A5A5u;
            uint64_t t0 = rdtsc64();
            __asm__ volatile (
                "1:\n\t"
                "movl %2,  0(%0); movl %2,  4(%0); movl %2,  8(%0); movl %2, 12(%0)\n\t"
                "movl %2, 16(%0); movl %2, 20(%0); movl %2, 24(%0); movl %2, 28(%0)\n\t"
                "movl %2, 32(%0); movl %2, 36(%0); movl %2, 40(%0); movl %2, 44(%0)\n\t"
                "movl %2, 48(%0); movl %2, 52(%0); movl %2, 56(%0); movl %2, 60(%0)\n\t"
                "addl $64, %0; decl %1; jnz 1b\n\t"
                : "+r"(dst), "+r"(iters) : "r"(pat) : "cc", "memory"
            );
            uint64_t t1 = rdtsc64();
            t->cyc_ram_l1_mov32 = t1 - t0;
        }

        // 10c: L1D-warm Unrolled 64-bit MMX MOVQ (8 KB)
        {
            static const uint64_t mpat = 0xFEDCBA9876543210ULL;
            uint32_t dst = RAM_BUF_B;
            uint32_t iters = L1_BYTES / 64u;
            uint64_t t0 = rdtsc64();
            __asm__ volatile (
                "movq (%2), %%mm0\n\t"
                "1:\n\t"
                "movq %%mm0,  0(%0); movq %%mm0,  8(%0); movq %%mm0, 16(%0); movq %%mm0, 24(%0)\n\t"
                "movq %%mm0, 32(%0); movq %%mm0, 40(%0); movq %%mm0, 48(%0); movq %%mm0, 56(%0)\n\t"
                "addl $64, %0; decl %1; jnz 1b\n\t"
                "emms\n\t"
                : "+r"(dst), "+r"(iters) : "r"(&mpat) : "cc", "memory"
            );
            uint64_t t1 = rdtsc64();
            t->cyc_ram_l1_movq = t1 - t0;
        }

        // 10d: L2-warm REP MOVSD (32 KB copy -> misses 16 KB L1D, hits 256 KB L2)
        {
            uint32_t wacc = 0;
            for (uint32_t i = 0; i < L2_BYTES / 4u; i += 8u) {
                wacc ^= ((volatile uint32_t *)RAM_BUF_A)[i];
                wacc ^= ((volatile uint32_t *)RAM_BUF_B)[i];
                ((volatile uint32_t *)RAM_BUF_A)[i] = 0x33000000u + i;
                ((volatile uint32_t *)RAM_BUF_B)[i] = 0;
            }
            (void)wacc;
            uint32_t src = RAM_BUF_A;
            uint32_t dst = RAM_BUF_B;
            uint32_t cnt = L2_BYTES / 4u;
            uint64_t t0 = rdtsc64();
            __asm__ volatile ("cld\n\trep movsl" : "+S"(src), "+D"(dst), "+c"(cnt) :: "memory");
            uint64_t t1 = rdtsc64();
            t->cyc_ram_l2_movsd = t1 - t0;
        }
    }

    // -------------------------------------------------------------------------
    // 11. Legacy VGA 0xA0000 Mode-13h (320x200x8 Chain-4) — OSD O[15] Off vs On
    // -------------------------------------------------------------------------
    {
        // Program standard IBM VGA Mode 13h registers (SR02=0x0F, SR04=0x08 Chain-4,
        // GR01=0x00, GR03=0x00, GR05=0x40, GR06=0x05, GR08=0xFF)
        if (is_et6000) {
            outb(ET6K_IO_BAR + 0x40u, 0x00u);
            outb(0x3D4, 0x36); outb(0x3D5, 0x00);
            outb(0x3CD, 0x00);
            outb(0x3CB, 0x00);
        } else {
            outb(0x3DE, 0x03); outb(0x3DF, 0x00);
        }
        outb(0x3C4, 0x02); outb(0x3C5, 0x0F);
        outb(0x3C4, 0x04); outb(0x3C5, 0x08);
        outb(0x3CE, 0x01); outb(0x3CF, 0x00);
        outb(0x3CE, 0x03); outb(0x3CF, 0x00);
        outb(0x3CE, 0x05); outb(0x3CF, 0x40);
        outb(0x3CE, 0x06); outb(0x3CF, 0x05);
        outb(0x3CE, 0x08); outb(0x3CF, 0xFF);

        // 11a: POST 0x20 -> harness holds cfg_vga_a0000_wc = 0 (OSD Off, stock non-WC)
        outb(0x80, 0x20);
        {
            uint32_t dst = 0x000AA000u;
            uint32_t iters = LFB_BYTES / 64u;
            uint32_t pat = 0x13572468u;
            uint64_t t0 = rdtsc64();
            __asm__ volatile (
                "1:\n\t"
                "movl %2,  0(%0); movl %2,  4(%0); movl %2,  8(%0); movl %2, 12(%0)\n\t"
                "movl %2, 16(%0); movl %2, 20(%0); movl %2, 24(%0); movl %2, 28(%0)\n\t"
                "movl %2, 32(%0); movl %2, 36(%0); movl %2, 40(%0); movl %2, 44(%0)\n\t"
                "movl %2, 48(%0); movl %2, 52(%0); movl %2, 56(%0); movl %2, 60(%0)\n\t"
                "addl $64, %0; decl %1; jnz 1b\n\t"
                : "+r"(dst), "+r"(iters) : "r"(pat) : "cc", "memory"
            );
            (void)*(volatile uint32_t *)0x000AA000u;
            uint64_t t1 = rdtsc64();
            t->cyc_a0000_off_mov32 = t1 - t0;
        }

        // 11b: POST 0x21 -> harness asserts cfg_vga_a0000_wc = 1 (OSD On, Mode-13h WC!)
        outb(0x80, 0x21);
        (void)inb(0x3DA); // Allow 2-cycle OSD synchronizer FF in pentium_pc_top to settle
        {
            uint32_t dst = 0x000AC000u;
            uint32_t iters = LFB_BYTES / 64u;
            uint32_t pat = 0x55AA33CCu;
            uint64_t t0 = rdtsc64();
            __asm__ volatile (
                "1:\n\t"
                "movl %2,  0(%0); movl %2,  4(%0); movl %2,  8(%0); movl %2, 12(%0)\n\t"
                "movl %2, 16(%0); movl %2, 20(%0); movl %2, 24(%0); movl %2, 28(%0)\n\t"
                "movl %2, 32(%0); movl %2, 36(%0); movl %2, 40(%0); movl %2, 44(%0)\n\t"
                "movl %2, 48(%0); movl %2, 52(%0); movl %2, 56(%0); movl %2, 60(%0)\n\t"
                "addl $64, %0; decl %1; jnz 1b\n\t"
                : "+r"(dst), "+r"(iters) : "r"(pat) : "cc", "memory"
            );
            (void)*(volatile uint32_t *)0x000AC000u;
            uint64_t t1 = rdtsc64();
            t->cyc_a0000_wc_mov32 = t1 - t0;
        }
        {
            static const uint64_t vga_mpat = 0xA1B2C3D4E5F60718ULL;
            uint32_t dst = 0x000AE000u;
            uint32_t iters = LFB_BYTES / 64u;
            uint64_t t0 = rdtsc64();
            __asm__ volatile (
                "movq (%2), %%mm0\n\t"
                "1:\n\t"
                "movq %%mm0,  0(%0); movq %%mm0,  8(%0); movq %%mm0, 16(%0); movq %%mm0, 24(%0)\n\t"
                "movq %%mm0, 32(%0); movq %%mm0, 40(%0); movq %%mm0, 48(%0); movq %%mm0, 56(%0)\n\t"
                "addl $64, %0; decl %1; jnz 1b\n\t"
                "emms\n\t"
                : "+r"(dst), "+r"(iters) : "r"(&vga_mpat) : "cc", "memory"
            );
            (void)*(volatile uint32_t *)0x000AE000u;
            uint64_t t1 = rdtsc64();
            t->cyc_a0000_wc_movq = t1 - t0;
        }

        // 11c: Immediate RAW + MapMask auto-flush safety check at 0xA9000
        {
            volatile uint8_t  *v8  = (volatile uint8_t  *)0x000A9000u;
            volatile uint16_t *v16 = (volatile uint16_t *)0x000A9000u;
            volatile uint32_t *v32 = (volatile uint32_t *)0x000A9000u;
            v32[0] = 0x11223344u;
            v8[1]  = 0x77u;
            v16[1] = 0xCCDDu;
            if (v32[0] != 0xCCDD7744u) t->raw_err_cnt |= 32u;
            // Change SR02 MapMask to 0x03 (disables WC automatically after flushing pending WC!)
            v32[1] = 0x88776655u;
            outb(0x3C4, 0x02); outb(0x3C5, 0x03);
            v32[1] = 0xEEEEEEEEu; // Only lower 2 bytes [1:0] should overwrite!
            if (v32[1] != 0x8877EEEEu) t->raw_err_cnt |= 64u;
            outb(0x3C4, 0x02); outb(0x3C5, 0x0F);
        }

        // Restore SVGA linear mode
        if (is_et6000) {
            outb(0x3D4, 0x36); outb(0x3D5, 0x10);
            outb(ET6K_IO_BAR + 0x40u, 0x01u);
        } else {
            outb(0x3DE, 0x03); outb(0x3DF, 0x80);
        }
    }

    t->magic  = 0xBEEF2064u;
    t->status = (t->raw_err_cnt == 0) ? 1u : 2u;

    // Flush telemetry from L1D/L2 to DDR3 backing store so C++ harness reads exact values
    __asm__ volatile ("wbinvd" ::: "memory");
    outb(0x80, 0xFE);
}
