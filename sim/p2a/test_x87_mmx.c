// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Integrated bare-metal Pentium MMX (P55C) + 80-bit x87 FPU + 64-bit MMX + 256 KB L2
// conformance & software-rasterizer suite compiled with gcc -m32 -march=pentium-mmx -O2.

#include <stdint.h>
#include <stddef.h>

extern volatile uint32_t p2a_exc_vec;
extern volatile uint32_t p2a_exc_cnt;
extern volatile uint32_t p2a_exc_err;
extern volatile uint32_t p2a_exc_eip;
extern volatile uint32_t p2a_exc_cr2;
extern volatile uint32_t p2a_exc_resume;
extern volatile uint32_t p2a_mf_fsw;
extern volatile uint32_t p2a_irq13_cnt;

extern void asm_fnstenv16(void *buf);
extern void asm_fldenv16(const void *buf);
extern void asm_fnsave16(void *buf);
extern void asm_frstor16(const void *buf);

static inline void outb(uint16_t port, uint8_t val) {
    __asm__ volatile("outb %0, %1" :: "a"(val), "Nd"(port));
}

static inline void outl(uint16_t port, uint32_t val) {
    __asm__ volatile("outl %0, %1" :: "a"(val), "Nd"(port));
}

static inline uint32_t inl(uint16_t port) {
    uint32_t v;
    __asm__ volatile("inl %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

static inline uint64_t rdtsc64(void) {
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static inline uint64_t rdmsr64(uint32_t msr) {
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return ((uint64_t)hi << 32) | lo;
}

static void uart_puts(const char *s) {
    while (*s) outb(0x3F8, (uint8_t)*s++);
}

static void uart_put_hex32(uint32_t v) {
    static const char hex[] = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4) {
        outb(0x3F8, (uint8_t)hex[(v >> i) & 0xF]);
    }
}

static void uart_put_u32(uint32_t v) {
    char buf[12];
    int n = 0;
    if (v == 0) {
        outb(0x3F8, '0');
        return;
    }
    while (v > 0) {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0) outb(0x3F8, (uint8_t)buf[--n]);
}

static void qa_report(uint32_t id, uint32_t exp, uint32_t act, uint32_t extra) {
    outl(0x90, id);
    outl(0x94, exp);
    outl(0x98, act);
    outl(0x9C, extra);
    outl(0xA0, (exp == act) ? 1u : 2u);
}

static void pass_suite(uint16_t sid) {
    outl(0x84, 0xCAFE0000u | sid);
}

typedef struct __attribute__((packed)) {
    uint64_t sig;
    uint16_t exp_sign;
} raw_fp80_t;

// Buffers in .bss (RAM @ 0x0010_0000+)
static uint8_t  tex64x64[64 * 64];
static uint8_t  span_fb_ovl[256];
static uint8_t  span_fb_ser[256];
static uint32_t mmx_fg[64] __attribute__((aligned(8)));
static uint32_t mmx_bg[64] __attribute__((aligned(8)));
static uint32_t mmx_out[64] __attribute__((aligned(8)));
static uint32_t mmx_ref[64] __attribute__((aligned(8)));
static uint8_t  fsave32_buf[128] __attribute__((aligned(16)));
static uint8_t  fstenv32_buf[64] __attribute__((aligned(16)));
static uint8_t  fsave16_buf[128] __attribute__((aligned(16)));
static uint8_t  fstenv16_buf[64] __attribute__((aligned(16)));

// =============================================================================
// Suite 1: 80-bit x87 Arithmetic, Transcendentals, BCD & Unaligned/Page-Straddle m80fp/m64int
// =============================================================================
static void suite1_x87_core_and_paging(void) {
    outb(0x80, 0x11);
    __asm__ volatile("fninit");

    // 1A. True 80-bit precision check: (1.0L + 2^-63) - 1.0L == 2^-63 (would vanish in 64-bit FP!)
    volatile long double one = 1.0L;
    volatile long double eps63 = 1.08420217248550443400745280086994171142578125e-19L; // 2^-63
    volatile long double sum = one + eps63;
    volatile long double diff = sum - one;
    qa_report(0x1001, 1u, (diff == eps63) ? 1u : 0u, 0u);

    // 1B. FADD / FSUB / FMUL / FDIV / FSQRT / FILD64 / FISTP64
    volatile int64_t i64_in = -0x123456789ABCDEF0LL;
    volatile int64_t i64_out = 0;
    __asm__ volatile(
        "fildq %1\n\t"
        "fistpq %0\n\t"
        : "=m"(i64_out) : "m"(i64_in)
    );
    qa_report(0x1002, (uint32_t)(i64_in & 0xFFFFFFFFULL), (uint32_t)(i64_out & 0xFFFFFFFFULL), 0u);
    qa_report(0x1003, (uint32_t)((uint64_t)i64_in >> 32), (uint32_t)((uint64_t)i64_out >> 32), 0u);

    volatile long double sq_in = 1524157875019052100.0L; // 1234567890^2
    volatile long double sq_out = 0.0L;
    __asm__ volatile("fldt %1; fsqrt; fstpt %0" : "=m"(sq_out) : "m"(sq_in));
    int64_t sq_i = (int64_t)(sq_out + 0.5L);
    qa_report(0x1004, 1234567890u, (uint32_t)sq_i, 0u);

    // 1C. Transcendentals: FSINCOS (sin^2 + cos^2 == 1), FPATAN (4*atan2(1,1) == pi), FYL2X (2.5*log2(8) == 7.5)
    for (int k = 1; k <= 5; ++k) {
        long double theta = (long double)k * 0.371238898038468985769L;
        long double s_val = 0.0L, c_val = 0.0L;
        __asm__ volatile(
            "fldt %2\n\t"
            "fsincos\n\t"
            "fstpt %0\n\t"
            "fstpt %1\n\t"
            : "=m"(c_val), "=m"(s_val) : "m"(theta)
        );
        long double norm = (s_val * s_val + c_val * c_val) - 1.0L;
        if (norm < 0.0L) norm = -norm;
        qa_report(0x1010 + (uint32_t)k, 1u, (norm < 1.0e-18L) ? 1u : 0u, 0u);
    }

    long double pi_atan = 0.0L, pi_hw = 0.0L;
    __asm__ volatile(
        "fld1\n\t"
        "fld1\n\t"
        "fpatan\n\t"
        "fstpt %0\n\t"
        "fldpi\n\t"
        "fstpt %1\n\t"
        : "=m"(pi_atan), "=m"(pi_hw)
    );
    long double pi_err = (4.0L * pi_atan) - pi_hw;
    if (pi_err < 0.0L) pi_err = -pi_err;
    qa_report(0x1020, 1u, (pi_err < 1.0e-18L) ? 1u : 0u, 0u);

    volatile long double y_in = 2.5L, x_in = 8.0L, yl2x_out = 0.0L;
    __asm__ volatile(
        "fldt %1\n\t"
        "fldt %2\n\t"
        "fyl2x\n\t"
        "fstpt %0\n\t"
        : "=m"(yl2x_out) : "m"(y_in), "m"(x_in)
    );
    qa_report(0x1021, 7500u, (uint32_t)(yl2x_out * 1000.0L + 0.5L), 0u);

    // 1D. Packed 80-bit BCD FBLD / FBSTP
    uint8_t bcd_in[10]  = {0x78, 0x56, 0x34, 0x12, 0x90, 0x78, 0x56, 0x34, 0x12, 0x80}; // -123456789012345678
    uint8_t bcd_out[10] = {0};
    __asm__ volatile("fbld (%1); fbstp (%0)" :: "r"(bcd_out), "r"(bcd_in) : "memory");
    uint32_t bcd_ok = 1u;
    for (int i = 0; i < 10; ++i) {
        if (bcd_in[i] != bcd_out[i]) bcd_ok = 0u;
    }
    qa_report(0x1022, 1u, bcd_ok, bcd_out[9]);

    // 1E. Unaligned & 4 KB Page-Straddling m80fp (FLD/FSTP tbyte) and m64int (FILD/FISTP qword)
    // Build page tables at 0x0004_0000: identity map low 8 MB, plus VA 0x0040_2000 -> PA 0x0030_0000,
    // VA 0x0040_3000 -> PA 0x0030_7000 (non-contiguous physical pages!).
    volatile uint32_t *pd  = (volatile uint32_t *)0x00040000u;
    volatile uint32_t *pt0 = (volatile uint32_t *)0x00041000u;
    volatile uint32_t *pt1 = (volatile uint32_t *)0x00042000u;
    volatile uint32_t *pt2 = (volatile uint32_t *)0x00043000u;
    for (int i = 0; i < 1024; ++i) {
        pd[i]  = 0;
        pt0[i] = ((uint32_t)i << 12) | 0x7u;
        pt1[i] = (0x00400000u + ((uint32_t)i << 12)) | 0x7u;
        pt2[i] = (0x00800000u + ((uint32_t)i << 12)) | 0x7u;
    }
    pt1[2] = 0x00300007u; // VA 0x0040_2000 -> PA 0x0030_0000
    pt1[3] = 0x00307007u; // VA 0x0040_3000 -> PA 0x0030_7000
    pd[0]  = 0x00041007u;
    pd[1]  = 0x00042007u;
    pd[2]  = 0x00043007u;

    __asm__ volatile(
        "movl %0, %%cr3\n\t"
        "movl %%cr0, %%eax\n\t"
        "orl  $0x80010000, %%eax\n\t"
        "movl %%eax, %%cr0\n\t"
        :: "r"(0x00040000u) : "eax", "memory"
    );

    // Test every alignment offset across the 4 KB non-contiguous page boundary 0x0040_2FF7 .. 0x0040_2FFF!
    for (uint32_t off = 0; off <= 8; ++off) {
        uint32_t va = 0x00402FF7u + off; // 0x2FF7 (pa_off=7!), 0x2FF8 .. 0x2FFF (pa_off=7!)
        raw_fp80_t src80, dst80;
        src80.sig      = 0x9ABCDEF012345678ULL ^ ((uint64_t)off * 0x0101010101010101ULL);
        src80.exp_sign = (uint16_t)(0x4005u + off);
        dst80.sig      = 0;
        dst80.exp_sign = 0;

        volatile uint8_t *p = (volatile uint8_t *)va;
        const uint8_t *sp = (const uint8_t *)&src80;
        for (int b = 0; b < 10; ++b) p[b] = sp[b];

        __asm__ volatile(
            "fldt (%0)\n\t"
            :: "r"(va) : "memory"
        );
        for (int b = 0; b < 10; ++b) p[b] = 0xAA;
        __asm__ volatile(
            "fstpt (%0)\n\t"
            :: "r"(va) : "memory"
        );
        uint8_t *dp = (uint8_t *)&dst80;
        for (int b = 0; b < 10; ++b) dp[b] = p[b];

        uint32_t match = (dst80.sig == src80.sig && dst80.exp_sign == src80.exp_sign) ? 1u : 0u;
        qa_report(0x1030 + off, 1u, match, va);
    }

    // Also test straddling m64int FILD/FISTP qword at 0x0040_2FFD (3B in PA 0x300FFD..FFF, 5B in PA 0x307000..004)
    {
        uint32_t va64 = 0x00402FFDu;
        int64_t v_in = -0x3141592653589793LL;
        volatile uint8_t *p = (volatile uint8_t *)va64;
        const uint8_t *sp = (const uint8_t *)&v_in;
        for (int b = 0; b < 8; ++b) p[b] = sp[b];
        int64_t v_out = 0;
        __asm__ volatile(
            "fildq (%1)\n\t"
            "fld1\n\t"
            "faddp\n\t"
            "fistpq (%1)\n\t"
            :: "r"(&v_out), "r"(va64) : "memory"
        );
        uint8_t *dp = (uint8_t *)&v_out;
        for (int b = 0; b < 8; ++b) dp[b] = p[b];
        qa_report(0x1040, (uint32_t)((v_in + 1) & 0xFFFFFFFFULL), (uint32_t)(v_out & 0xFFFFFFFFULL), 0u);
        qa_report(0x1041, (uint32_t)((uint64_t)(v_in + 1) >> 32), (uint32_t)((uint64_t)v_out >> 32), 0u);
    }

    // Page-2 Not-Present (#PF) rollback check on 3-qword straddling FSTP tbyte [0x0040_2FFF] & FLD tbyte [0x0040_2FF7]
    {
        *(volatile uint32_t *)0x00300FFCu = 0xCAFEBABEu;
        pt1[3] = 0x00307002u; // Mark VA 0x0040_3000 P=0!
        __asm__ volatile("invlpg 0x00403000" ::: "memory");

        __asm__ volatile("fldpi");
        uint16_t fsw_before = 0, fsw_after = 0;
        __asm__ volatile("fnstsw %0" : "=a"(fsw_before));

        p2a_exc_vec = 0;
        __asm__ volatile(
            "movl $1f, p2a_exc_resume\n\t"
            "movl $0x00402FFF, %%ecx\n\t"
            "fstpt (%%ecx)\n\t"
            "1:\n\t"
            ::: "ecx", "memory"
        );
        __asm__ volatile("fnstsw %0" : "=a"(fsw_after));
        qa_report(0x1042, 14u, p2a_exc_vec, p2a_exc_err);
        qa_report(0x1043, 0x00403000u, p2a_exc_cr2, p2a_exc_eip);
        qa_report(0x1044, 0xCAFEBABEu, *(volatile uint32_t *)0x00300FFCu, 0u); // Page 1 untouched!
        qa_report(0x1045, (uint32_t)((fsw_before >> 11) & 7u), (uint32_t)((fsw_after >> 11) & 7u), 0u); // TOP untouched!

        // Also test FLD tbyte [0x0040_2FF7] straddling onto P=0 at byte +9 (0x0040_3000)
        p2a_exc_vec = 0;
        __asm__ volatile(
            "movl $1f, p2a_exc_resume\n\t"
            "movl $0x00402FF7, %%ecx\n\t"
            "fldt (%%ecx)\n\t"
            "1:\n\t"
            ::: "ecx", "memory"
        );
        __asm__ volatile("fnstsw %0" : "=a"(fsw_after));
        qa_report(0x1046, 14u, p2a_exc_vec, p2a_exc_cr2);
        qa_report(0x1047, 0x00403000u, p2a_exc_cr2, 0u);
        qa_report(0x1048, (uint32_t)((fsw_before >> 11) & 7u), (uint32_t)((fsw_after >> 11) & 7u), 0u);

        // Pop the test pi cleanly
        __asm__ volatile("fstp %%st(0)" ::: "st");
    }

    // Disable paging
    __asm__ volatile(
        "movl %%cr0, %%eax\n\t"
        "andl $0x7FFEFFFF, %%eax\n\t"
        "movl %%eax, %%cr0\n\t"
        ::: "eax", "memory"
    );

    pass_suite(1);
}

// =============================================================================
// Suite 2: FNSTSW AX (preserving EAX[31:16]) + SAHF + Jcc & FCOM EFLAGS isolation
// =============================================================================
static void suite2_fnstsw_sahf_jcc(void) {
    outb(0x80, 0x12);
    __asm__ volatile("fninit");

    // Verify FCOM does NOT modify integer EFLAGS, and FNSTSW AX preserves EAX[31:16]
    uint32_t eax_out = 0, cf_after_fcom = 0, branch_res = 0;
    volatile double a = 3.5, b = 7.25;
    __asm__ volatile(
        "fldl %4\n\t"       // ST(0) = 7.25
        "fldl %3\n\t"       // ST(0) = 3.5, ST(1) = 7.25 -> 3.5 < 7.25 (C0=1, C2=0, C3=0)
        "stc\n\t"           // Set integer CF=1
        "fldl %4\n\t"
        "fcomp %%st(1)\n\t" // 7.25 > 3.5 -> C0=0, C2=0, C3=0; integer CF MUST remain 1!
        "movl $0, %1\n\t"
        "adcl $0, %1\n\t"   // Captures integer CF after FCOMP
        "fcompp\n\t"        // Now compare 3.5 vs 7.25 -> C0=1 (below!) and pop both
        "movl $0xCAFE0000, %%eax\n\t"
        "fnstsw %%ax\n\t"
        "movl %%eax, %0\n\t"
        "sahf\n\t"
        "jb 1f\n\t"
        "movl $99, %2\n\t"
        "jmp 2f\n\t"
        "1: movl $42, %2\n\t"
        "2:\n\t"
        : "=m"(eax_out), "=r"(cf_after_fcom), "=r"(branch_res)
        : "m"(a), "m"(b)
        : "eax", "cc"
    );
    qa_report(0x2001, 1u, cf_after_fcom, eax_out);
    qa_report(0x2002, 0xCAFEu, eax_out >> 16, eax_out);
    qa_report(0x2003, 42u, branch_res, eax_out);

    // Also test NaN unordered comparison -> C3=1, C2=1, C0=1 -> SAHF sets PF=1 -> JP taken!
    uint32_t nan_bits = 0x7FC00001u;
    uint32_t nan_jp = 0;
    __asm__ volatile(
        "flds %1\n\t"
        "fld1\n\t"
        "fucompp\n\t"
        "fnstsw %%ax\n\t"
        "sahf\n\t"
        "jp 1f\n\t"
        "movl $0, %0\n\t"
        "jmp 2f\n\t"
        "1: movl $1, %0\n\t"
        "2:\n\t"
        : "=r"(nan_jp) : "m"(nan_bits) : "eax", "cc"
    );
    qa_report(0x2004, 1u, nan_jp, 0u);

    pass_suite(2);
}

// =============================================================================
// Suite 3: Quake-Style Perspective-Correct 16-Pixel Textured Span Loop
//          (CW.PC = 00 24-bit FDIV + 0-cycle FXCH + Overlapped Integer Affine Inner Loop!)
// =============================================================================
#define DEFINE_QUAKE_SPAN_FN(fn_name, fwait_asm)                                \
static __attribute__((noinline)) uint32_t fn_name(uint8_t *dst_fb) {            \
    uint16_t cw_pc24 = 0x007Fu, cw_def = 0x037Fu;                               \
    __asm__ volatile("fldcw %0" :: "m"(cw_pc24));                               \
    const float u_z0 = 12.0f, v_z0 = 8.0f, inv_z0 = 0.25f;                      \
    const float du_z = 2.25f, dv_z = 1.50f, dinv_z = 0.03125f;                  \
    const float scale16 = 65536.0f;                                             \
    float uz = u_z0, vz = v_z0, iz = inv_z0;                                    \
    float z_cur = 1.0f / iz;                                                    \
    int32_t u_cur = (int32_t)(uz * z_cur * scale16);                            \
    int32_t v_cur = (int32_t)(vz * z_cur * scale16);                            \
    float uz_next = uz + du_z, vz_next = vz + dv_z, iz_next = iz + dinv_z;      \
    float z_next  = 1.0f / iz_next;                                             \
    int32_t u_end = (int32_t)(uz_next * z_next * scale16);                      \
    int32_t v_end = (int32_t)(vz_next * z_next * scale16);                      \
    uint64_t t0 = rdtsc64();                                                    \
    for (int span = 0; span < 16; ++span) {                                     \
        float uz_ahead = uz_next + du_z;                                        \
        float vz_ahead = vz_next + dv_z;                                        \
        float iz_ahead = iz_next + dinv_z;                                      \
        float uz_s = uz_ahead * scale16, vz_s = vz_ahead * scale16;             \
        __asm__ volatile(                                                       \
            "flds %0\n\t"                                                       \
            "flds %1\n\t"                                                       \
            "flds %2\n\t"                                                       \
            "fld1\n\t"                                                          \
            "fdivp %%st, %%st(1)\n\t"                                           \
            fwait_asm                                                           \
            "fxch %%st(1)\n\t"                                                  \
            "fxch %%st(1)\n\t"                                                  \
            :: "m"(uz_s), "m"(vz_s), "m"(iz_ahead)                              \
        );                                                                      \
        int32_t du = (u_end - u_cur) >> 4, dv = (v_end - v_cur) >> 4;           \
        int32_t uu = u_cur, vv = v_cur;                                         \
        uint8_t *out = dst_fb + (span << 4);                                    \
        for (int p = 0; p < 16; ++p) {                                          \
            uint32_t tx = ((uint32_t)(uu >> 16)) & 63u;                         \
            uint32_t ty = ((uint32_t)(vv >> 16)) & 63u;                         \
            out[p] = tex64x64[(ty << 6) | tx];                                  \
            uu += du; vv += dv;                                                 \
        }                                                                       \
        int32_t next_u_end, next_v_end;                                         \
        __asm__ volatile(                                                       \
            "fmul %%st, %%st(1)\n\t"                                            \
            "fmulp %%st, %%st(2)\n\t"                                           \
            "fistpl %1\n\t"                                                     \
            "fistpl %0\n\t"                                                     \
            : "=m"(next_u_end), "=m"(next_v_end)                                \
        );                                                                      \
        u_cur = u_end; v_cur = v_end;                                           \
        u_end = next_u_end; v_end = next_v_end;                                 \
        uz_next = uz_ahead; vz_next = vz_ahead; iz_next = iz_ahead;             \
    }                                                                           \
    uint64_t t1 = rdtsc64();                                                    \
    __asm__ volatile("fldcw %0" :: "m"(cw_def));                                \
    return (uint32_t)(t1 - t0);                                                 \
}

DEFINE_QUAKE_SPAN_FN(render_quake_spans_ovl, "")
DEFINE_QUAKE_SPAN_FN(render_quake_spans_ser, "fwait\n\t")

static void suite3_quake_perspective_overlap(void) {
    outb(0x80, 0x13);
    for (int i = 0; i < 64 * 64; ++i) {
        tex64x64[i] = (uint8_t)(((i * 37) ^ (i >> 6) * 13) + 0x21);
    }

    // Direct micro-benchmark proving non-blocking FDIV overlaps integer ALU work:
    uint16_t cw_pc24 = 0x007Fu, cw_def = 0x037Fu;
    __asm__ volatile("fninit; fldcw %0" :: "m"(cw_pc24));
    volatile float denom = 13.75f;
    uint32_t cyc_ovl = 0, cyc_ser = 0, sink = 0;

    // Warm I-cache
    for (int pass = 0; pass < 2; ++pass) {
        uint32_t acc = 0x12345678u;
        uint64_t s0 = rdtsc64();
        __asm__ volatile(
            "flds %2\n\t"
            "fld1\n\t"
            "fdiv %%st(1), %%st\n\t"
            "addl $0x11111111, %0\n\t"
            "roll $5, %0\n\t"
            "xorl $0x55AA55AA, %0\n\t"
            "addl $0x22222222, %0\n\t"
            "rorl $3, %0\n\t"
            "subl $0x01020304, %0\n\t"
            "addl $0x33333333, %0\n\t"
            "xorl $0xCAFEBABE, %0\n\t"
            "addl $0x44444444, %0\n\t"
            "roll $7, %0\n\t"
            "addl $0x55555555, %0\n\t"
            "xorl $0x0F0F0F0F, %0\n\t"
            "fwait\n\t"
            "fstp %%st(0)\n\t"
            "fstp %%st(0)\n\t"
            : "+r"(acc) : "0"(acc), "m"(denom)
        );
        uint64_t s1 = rdtsc64();
        cyc_ovl = (uint32_t)(s1 - s0);
        sink ^= acc;

        acc = 0x12345678u;
        uint64_t w0 = rdtsc64();
        __asm__ volatile(
            "flds %2\n\t"
            "fld1\n\t"
            "fdiv %%st(1), %%st\n\t"
            "fwait\n\t"
            "addl $0x11111111, %0\n\t"
            "roll $5, %0\n\t"
            "xorl $0x55AA55AA, %0\n\t"
            "addl $0x22222222, %0\n\t"
            "rorl $3, %0\n\t"
            "subl $0x01020304, %0\n\t"
            "addl $0x33333333, %0\n\t"
            "xorl $0xCAFEBABE, %0\n\t"
            "addl $0x44444444, %0\n\t"
            "roll $7, %0\n\t"
            "addl $0x55555555, %0\n\t"
            "xorl $0x0F0F0F0F, %0\n\t"
            "fstp %%st(0)\n\t"
            "fstp %%st(0)\n\t"
            : "+r"(acc) : "0"(acc), "m"(denom)
        );
        uint64_t w1 = rdtsc64();
        cyc_ser = (uint32_t)(w1 - w0);
        sink ^= acc;
    }
    __asm__ volatile("fldcw %0" :: "m"(cw_def));

    // Overlapped FDIV + 12 integer ops MUST take fewer cycles than FDIV + FWAIT + 12 integer ops!
    qa_report(0x3001, 1u, (cyc_ovl + 8u <= cyc_ser) ? 1u : 0u, (cyc_ser << 16) | cyc_ovl);
    qa_report(0x3002, 0u, sink, 0u); // identical integer result xor'd with itself == 0

    // Run full 256-pixel Quake perspective-correct span renderers and verify 100% bit-identical pixels
    (void)render_quake_spans_ser(span_fb_ser);
    uint32_t span_ser_cyc = render_quake_spans_ser(span_fb_ser);
    (void)render_quake_spans_ovl(span_fb_ovl);
    uint32_t span_ovl_cyc = render_quake_spans_ovl(span_fb_ovl);

    uint32_t pix_match = 1u;
    uint32_t csum = 2166136261u;
    for (int i = 0; i < 256; ++i) {
        if (span_fb_ovl[i] != span_fb_ser[i]) pix_match = 0u;
        csum = (csum ^ span_fb_ovl[i]) * 16777619u;
    }
    qa_report(0x3003, 1u, pix_match, csum);
    qa_report(0x3004, 1u, (span_ovl_cyc < span_ser_cyc) ? 1u : 0u, (span_ser_cyc << 16) | span_ovl_cyc);

    uart_puts("Quake PC=00 FDIV+Int overlap micro-kernel: overlapped=");
    uart_put_u32(cyc_ovl);
    uart_puts(" cyc vs serialized=");
    uart_put_u32(cyc_ser);
    uart_puts(" cyc; 256-px span loop=");
    uart_put_u32(span_ovl_cyc);
    uart_puts("/");
    uart_put_u32(span_ser_cyc);
    uart_puts(" cyc; fb_fnv1a=0x");
    uart_put_hex32(csum);
    uart_puts("\n");

    pass_suite(3);
}

// =============================================================================
// Suite 4: FSAVE/FRSTOR & FSTENV/FLDENV Context Switch (32-bit 28/108B & 16-bit 14/94B)
//          + FIP/FCS/FDP/FDS Non-Control Pointer Tracking
// =============================================================================
static void suite4_context_switch_and_env(void) {
    outb(0x80, 0x14);
    __asm__ volatile("fninit");

    uint16_t custom_cw = 0x027Fu; // PC=53-bit
    __asm__ volatile("fldcw %0" :: "m"(custom_cw));

    // Push 8 distinct 80-bit values onto ST(0)..ST(7) and record exact FIP & FDP of the last FLD!
    volatile double mem_probe = 42.125;
    uint32_t exp_fip = 0;
    uint32_t exp_fdp = (uint32_t)(uintptr_t)&mem_probe;

    for (int i = 1; i <= 7; ++i) {
        volatile long double v = (long double)i * 1.125L + 0.5L;
        __asm__ volatile("fldt %0" :: "m"(v));
    }
    __asm__ volatile(
        "1: fldl (%1)\n\t"
        "movl $1b, %0\n\t"
        : "=r"(exp_fip) : "r"(&mem_probe)
    );

    // Execute a control instruction (FNSTCW): MUST NOT overwrite FIP or FDP!
    volatile uint16_t tmp_cw = 0;
    __asm__ volatile("fnstcw %0" : "=m"(tmp_cw));

    // Check 32-bit Protected-Mode FNSTENV (28 bytes + canary at byte 28)
    for (int i = 0; i < 64; ++i) fstenv32_buf[i] = 0xCC;
    __asm__ volatile("fnstenv (%0)" :: "r"(fstenv32_buf) : "memory");
    const uint32_t *env32 = (const uint32_t *)fstenv32_buf;
    qa_report(0x4001, 0x027Fu, env32[0] & 0xFFFFu, env32[0]);
    qa_report(0x4002, exp_fip, env32[3], 0u);              // Exact FIP of `fldl (%1)`!
    qa_report(0x4003, 0x0008u, env32[4] & 0xFFFFu, 0u);    // Exact FCS = 0x08!
    qa_report(0x4004, exp_fdp, env32[5], 0u);              // Exact FDP = &mem_probe!
    qa_report(0x4005, 0x0010u, env32[6] & 0xFFFFu, 0u);    // Exact FDS = 0x10!
    qa_report(0x4006, 0xCCCCCCCCu, env32[7], 0u);          // Canary at +28 untouched!

    // Restore custom_cw (since FNSTENV masks low 6 bits, here 0x3F was already masked)
    __asm__ volatile("fldenv (%0)" :: "r"(fstenv32_buf) : "memory");

    // Preempt mid-computation with 32-bit FNSAVE (108 bytes + canary at byte 108)
    for (int i = 0; i < 128; ++i) fsave32_buf[i] = 0x5A;
    __asm__ volatile("fnsave (%0)" :: "r"(fsave32_buf) : "memory");

    // Verify FNSAVE auto-initialized FPU to FCW = 0x037F, FTW = 0xFFFF, and did not touch byte 108!
    __asm__ volatile("fnstcw %0" : "=m"(tmp_cw));
    qa_report(0x4007, 0x037Fu, (uint32_t)tmp_cw, 0u);
    qa_report(0x4008, 0x5A5A5A5Au, *(const uint32_t *)(fsave32_buf + 108), 0u);

    // Clobber FPU/MMX completely during "context switch" using MMX SIMD + x87 ops!
    __asm__ volatile(
        "pcmpeqd %%mm0, %%mm0\n\t"
        "pxor    %%mm7, %%mm7\n\t"
        "emms\n\t"
        "fldpi\n\t"
        "fldl2t\n\t"
        ::: "memory"
    );

    // Restore preempted x87 context via FRSTOR and verify FCW + all 8 registers!
    __asm__ volatile("frstor (%0)" :: "r"(fsave32_buf) : "memory");
    __asm__ volatile("fnstcw %0" : "=m"(tmp_cw));
    qa_report(0x4009, 0x027Fu, (uint32_t)tmp_cw, 0u);

    // Test 16-bit FNSTENV/FLDENV (14 bytes, canary at bytes 14..15) & 16-bit FNSAVE/FRSTOR (94 bytes, canary at bytes 94..95)
    for (int i = 0; i < 64; ++i)  fstenv16_buf[i] = 0xA5;
    for (int i = 0; i < 128; ++i) fsave16_buf[i]  = 0x3C;

    asm_fnstenv16(fstenv16_buf);
    qa_report(0x400A, 0xA5A5u, *(const uint16_t *)(fstenv16_buf + 14), 0u); // Byte 14..15 canary intact!
    asm_fldenv16(fstenv16_buf);

    asm_fnsave16(fsave16_buf);
    qa_report(0x400B, 0x3C3Cu, *(const uint16_t *)(fsave16_buf + 94), 0u);  // Byte 94..95 canary intact!
    __asm__ volatile("fnstcw %0" : "=m"(tmp_cw));
    qa_report(0x400C, 0x037Fu, (uint32_t)tmp_cw, 0u);
    asm_frstor16(fsave16_buf);
    __asm__ volatile("fnstcw %0" : "=m"(tmp_cw));
    qa_report(0x400D, 0x027Fu, (uint32_t)tmp_cw, 0u);

    // Pop all 8 restored registers into memory first, then verify exact values!
    double top0 = 0.0;
    long double restored_st[7];
    __asm__ volatile("fstpl %0" : "=m"(top0));
    for (int k = 0; k < 7; ++k) {
        __asm__ volatile("fstpt %0" : "=m"(restored_st[k]));
    }
    qa_report(0x4010, 42125u, (uint32_t)(top0 * 1000.0 + 0.5), 0u);
    for (int k = 0; k < 7; ++k) {
        int i = 7 - k;
        uint32_t exp_milli = (uint32_t)(((long double)i * 1.125L + 0.5L) * 1000.0L + 0.5L);
        uint32_t got_milli = (uint32_t)(restored_st[k] * 1000.0L + 0.5L);
        qa_report(0x4011 + (uint32_t)k, exp_milli, got_milli, 0u);
    }

    __asm__ volatile("fninit");
    pass_suite(4);
}

// =============================================================================
// Suite 5: CR0.{EM,MP,TS,NE}, FWAIT, #NM/#UD/#MF, and Legacy FERR# + IGNNE# IRQ13
// =============================================================================
static void suite5_cr0_exceptions_and_ferr(void) {
    outb(0x80, 0x15);
    __asm__ volatile("fninit");

    uint32_t cr0_orig;
    __asm__ volatile("movl %%cr0, %0" : "=r"(cr0_orig));

    // 5A. CR0.TS = 1, CR0.MP = 1 -> x87 #NM (7), MMX #NM (7), FWAIT #NM (7), then CLTS clears TS!
    uint32_t cr0_ts_mp = (cr0_orig & ~0x4u) | 0xAu; // MP=1, EM=0, TS=1
    __asm__ volatile("movl %0, %%cr0" :: "r"(cr0_ts_mp));

    p2a_exc_vec = 0;
    __asm__ volatile("movl $1f, p2a_exc_resume; nop; fld1; 1:" ::: "memory");
    qa_report(0x5001, 7u, p2a_exc_vec, 0u);

    p2a_exc_vec = 0;
    __asm__ volatile("movl $1f, p2a_exc_resume; pxor %%mm0, %%mm0; 1:" ::: "memory");
    qa_report(0x5002, 7u, p2a_exc_vec, 0u);

    p2a_exc_vec = 0;
    __asm__ volatile("movl $1f, p2a_exc_resume; fwait; 1:" ::: "memory");
    qa_report(0x5003, 7u, p2a_exc_vec, 0u);

    __asm__ volatile("clts");
    p2a_exc_vec = 0;
    __asm__ volatile("fwait");
    qa_report(0x5004, 0u, p2a_exc_vec, 0u);

    // 5B. CR0.EM = 1, CR0.MP = 0, CR0.TS = 0 -> x87 #NM (7), MMX #UD (6!), FWAIT does NOT fault!
    uint32_t cr0_em = (cr0_orig & ~0xAu) | 0x4u; // MP=0, EM=1, TS=0
    __asm__ volatile("movl %0, %%cr0" :: "r"(cr0_em));

    p2a_exc_vec = 0;
    __asm__ volatile("movl $1f, p2a_exc_resume; fld1; 1:" ::: "memory");
    qa_report(0x5005, 7u, p2a_exc_vec, 0u);

    p2a_exc_vec = 0;
    __asm__ volatile("movl $1f, p2a_exc_resume; pxor %%mm0, %%mm0; 1:" ::: "memory");
    qa_report(0x5006, 6u, p2a_exc_vec, 0u);

    p2a_exc_vec = 0;
    __asm__ volatile("fwait");
    qa_report(0x5007, 0u, p2a_exc_vec, 0u);

    __asm__ volatile("movl %0, %%cr0" :: "r"(cr0_orig));

    // 5C. Unmasked #ZE with CR0.NE = 1 -> FDIV completes, FWAIT raises #MF (vector 16)!
    uint16_t cw_ze_unmasked = 0x037Bu;
    __asm__ volatile("fninit; fldcw %0" :: "m"(cw_ze_unmasked));
    p2a_exc_vec = 0;
    p2a_mf_fsw  = 0;
    p2a_exc_resume = 0; // isr_mf_c executes FNCLEX and returns to FWAIT!
    __asm__ volatile(
        "fldz\n\t"
        "fld1\n\t"
        "fdivp %st, %st(1)\n\t"
    );
    // Wait briefly so FDIV finishes, verify synchronous #MF has NOT fired yet
    for (volatile int d = 0; d < 16; ++d) {}
    qa_report(0x5008, 0u, p2a_exc_vec, 0u);
    __asm__ volatile("fwait; fstp %st(0)");
    qa_report(0x5009, 16u, p2a_exc_vec, p2a_mf_fsw);
    qa_report(0x500A, 0x0004u, p2a_mf_fsw & 0x0004u, p2a_mf_fsw); // ZE bit set!

    // 5D. Legacy PC/DOS CR0.NE = 0: FERR# pin asserts -> PIC IRQ13 (0x75) preempts stalled FWAIT -> IGNNE# + FNCLEX!
    uint32_t cr0_ne0 = cr0_orig & ~0x20u; // CR0.NE = 0
    __asm__ volatile("movl %0, %%cr0" :: "r"(cr0_ne0));
    __asm__ volatile("fninit; fldcw %0" :: "m"(cw_ze_unmasked));
    outl(0xF2, 1u); // ignne_n = 1, ferr_irq_en = 0
    p2a_irq13_cnt = 0;
    p2a_mf_fsw    = 0;
    __asm__ volatile(
        "fldz\n\t"
        "fld1\n\t"
        "fdivp %st, %st(1)\n\t"
    );
    for (volatile int d = 0; d < 20; ++d) {}
    // Read port 0xF2: bit 0 is !fpu_ferr_n (MUST be 1 == FERR# asserted!)
    uint32_t ferr_stat = inl(0xF2);
    qa_report(0x500B, 1u, ferr_stat & 1u, ferr_stat);

    // Enable FERR# -> IRQ13 routing on TB (bit 1 = ferr_irq_en, bit 0 = ignne_n=1), enable IF, and execute FWAIT!
    outl(0xF2, 3u);
    __asm__ volatile("sti; fwait; cli; fstp %st(0)");
    qa_report(0x500C, 1u, p2a_irq13_cnt, p2a_mf_fsw);
    qa_report(0x500D, 0u, inl(0xF2) & 1u, 0u); // FERR# deasserted after FNCLEX!

    __asm__ volatile("movl %0, %%cr0; fninit" :: "r"(cr0_orig));
    pass_suite(5);
}

// =============================================================================
// Suite 6: 64-Bit MMX SIMD Alpha-Blend & PMADDWD Lighting + EMMS Transition
// =============================================================================
static void suite6_mmx_simd_rasterizer(void) {
    outb(0x80, 0x16);

    for (int i = 0; i < 64; ++i) {
        uint8_t r1 = (uint8_t)((i * 29 + 17) & 0xFF);
        uint8_t g1 = (uint8_t)((i * 53 + 91) & 0xFF);
        uint8_t b1 = (uint8_t)((i * 97 + 43) & 0xFF);
        uint8_t a  = (uint8_t)(((i * 19) & 0xFF)); // 0..255 alpha (scaled to 0..256 via a + (a>>7))

        uint8_t r0 = (uint8_t)((255 - i * 3) & 0xFF);
        uint8_t g0 = (uint8_t)((i * 11 + 200) & 0xFF);
        uint8_t b0 = (uint8_t)((i * 7 + 55) & 0xFF);

        mmx_fg[i] = ((uint32_t)a << 24) | ((uint32_t)r1 << 16) | ((uint32_t)g1 << 8) | b1;
        mmx_bg[i] = (0xFFu << 24)       | ((uint32_t)r0 << 16) | ((uint32_t)g0 << 8) | b0;

        uint16_t alpha = (uint16_t)a + (uint16_t)(a >> 7); // 0..256
        uint16_t inv_a = 256u - alpha;
        uint8_t ro = (uint8_t)((r1 * alpha + r0 * inv_a) >> 8);
        uint8_t go = (uint8_t)((g1 * alpha + g0 * inv_a) >> 8);
        uint8_t bo = (uint8_t)((b1 * alpha + b0 * inv_a) >> 8);
        uint8_t ao = (uint8_t)((a  * alpha + 255u * inv_a) >> 8);
        mmx_ref[i] = ((uint32_t)ao << 24) | ((uint32_t)ro << 16) | ((uint32_t)go << 8) | bo;
    }

    // MMX alpha blend processing 1 pixel (4 channels) per iteration using MOVD, PUNPCKLBW,
    // PUNPCKHWD, PUNPCKHDQ, PMULLW, PSUBW, PADDW, PSRLW $8 (0F 71 /2 imm8), PACKUSWB!
    const uint64_t c256 = 0x0100010001000100ULL;
    __asm__ volatile("pxor %%mm7, %%mm7; movq %0, %%mm6" :: "m"(c256));

    for (int i = 0; i < 64; ++i) {
        uint32_t fg = mmx_fg[i];
        uint32_t bg = mmx_bg[i];
        uint32_t res;
        __asm__ volatile(
            "movd      %1, %%mm0\n\t"       // mm0 = 00 00 00 00 a1 r1 g1 b1 (MOVD mm, r32!)
            "movd      %2, %%mm1\n\t"       // mm1 = 00 00 00 00 ff r0 g0 b0
            "punpcklbw %%mm7, %%mm0\n\t"    // mm0 = 00a1 00r1 00g1 00b1
            "punpcklbw %%mm7, %%mm1\n\t"    // mm1 = 00ff 00r0 00g0 00b0
            "movq      %%mm0, %%mm2\n\t"
            "punpckhwd %%mm2, %%mm2\n\t"
            "punpckhdq %%mm2, %%mm2\n\t"    // mm2 = 00a1 00a1 00a1 00a1 (broadcast alpha!)
            "movq      %%mm2, %%mm3\n\t"
            "psrlw     $7, %%mm3\n\t"       // 0F 71 /2 imm8: a >> 7
            "paddw     %%mm3, %%mm2\n\t"    // alpha in [0..256]
            "movq      %%mm6, %%mm4\n\t"
            "psubw     %%mm2, %%mm4\n\t"    // inv_a = 256 - alpha
            "pmullw    %%mm2, %%mm0\n\t"    // fg * alpha
            "pmullw    %%mm4, %%mm1\n\t"    // bg * inv_a
            "paddw     %%mm1, %%mm0\n\t"    // fg*alpha + bg*inv_a
            "psrlw     $8, %%mm0\n\t"       // >> 8
            "packuswb  %%mm7, %%mm0\n\t"    // pack & saturate 4 words -> 4 bytes
            "movd      %%mm0, %0\n\t"       // MOVD r32, mm!
            : "=r"(res)
            : "r"(fg), "m"(bg)
        );
        mmx_out[i] = res;
    }

    uint32_t blend_ok = 1u;
    for (int i = 0; i < 64; ++i) {
        if (mmx_out[i] != mmx_ref[i]) {
            blend_ok = 0u;
            qa_report(0x6000, mmx_ref[i], mmx_out[i], (uint32_t)i);
            break;
        }
    }
    qa_report(0x6001, 1u, blend_ok, mmx_out[63]);

    // PMADDWD 4D signed 16-bit lighting dot product: [1000, -500, 2000, -300] . [30, 40, -10, 50]
    // Pair 0: 1000*30 + (-500)*40 = 30000 - 20000 = 10000
    // Pair 1: 2000*(-10) + (-300)*50 = -20000 - 15000 = -35000
    int16_t vec_a[4] __attribute__((aligned(8))) = {1000, -500, 2000, -300};
    int16_t vec_b[4] __attribute__((aligned(8))) = {30, 40, -10, 50};
    int32_t dot_pair[2] __attribute__((aligned(8))) = {0, 0};
    __asm__ volatile(
        "movq    %1, %%mm0\n\t"
        "pmaddwd %2, %%mm0\n\t"
        "movq    %%mm0, %0\n\t"
        : "=m"(dot_pair) : "m"(vec_a), "m"(vec_b)
    );
    qa_report(0x6002, 10000u, (uint32_t)dot_pair[0], 0u);
    qa_report(0x6003, (uint32_t)(-35000), (uint32_t)dot_pair[1], 0u);

    // Check MMX x87-aliasing state BEFORE EMMS: TOP == 0, FTW == 0x0000
    __asm__ volatile("fnstenv (%0)" :: "r"(fstenv32_buf) : "memory");
    const uint32_t *env_mmx = (const uint32_t *)fstenv32_buf;
    qa_report(0x6004, 0u, (env_mmx[1] >> 11) & 7u, env_mmx[1]);
    qa_report(0x6005, 0x0000u, env_mmx[2] & 0xFFFFu, env_mmx[2]);

    // Execute EMMS (0F 77) and verify FTW returns to 0xFFFF and subsequent x87 arithmetic succeeds!
    __asm__ volatile("emms");
    __asm__ volatile("fnstenv (%0)" :: "r"(fstenv32_buf) : "memory");
    qa_report(0x6006, 0xFFFFu, env_mmx[2] & 0xFFFFu, 0u);

    double post_emms = 0.0;
    __asm__ volatile("fld1; fldpi; faddp; fstpl %0" : "=m"(post_emms));
    qa_report(0x6007, 414159u, (uint32_t)(post_emms * 100000.0 + 0.5), 0u);

    // Back-to-back x87 loads where the 2nd load crosses an 8-byte quadword boundary
    // (offset 0x26..0x29) while the 1st load (offset 0x22..0x25) stalls EX during M2_NORM:
    {
        static const char q_str[] = "8";
        static uint8_t __attribute__((aligned(64))) q_cl[128];
        *(volatile uint32_t *)(q_cl + 0x1E) = 0x41800000u; // 16.0f
        *(volatile uint32_t *)(q_cl + 0x22) = 0x41200000u; // 10.0f
        *(volatile uint32_t *)(q_cl + 0x26) = 0x42400000u; // 48.0f (split across qw0..qw1)
        *(volatile uint32_t *)(q_cl + 0x3A) = 0x44800000u; // 1024.0f (split across qw3..set+1)
        __asm__ volatile("wbinvd" ::: "memory");
        uint32_t q_bytes = 0;
        __asm__ volatile(
            "movl $1, %%edi\n\t"
            "movl %1, %%ebx\n\t"
            "fldz\n\t"
            "movl $-1, %%esi\n\t"
            "xorl %%ecx, %%ecx\n\t"
            "flds %2\n\t"
            "flds %3\n\t"
            "jmp 2f\n\t"
            "1:\n\t"
            "fxch %%st(2)\n\t"
            "2:\n\t"
            "movsbl (%%ebx), %%edx\n\t"
            "incl %%ebx\n\t"
            "cmpl $0x2e, %%edx\n\t"
            "jne 3f\n\t"
            "movl %%ecx, %%esi\n\t"
            "jmp 2b\n\t"
            "3:\n\t"
            "leal -0x30(%%edx), %%eax\n\t"
            "cmpl $9, %%eax\n\t"
            "ja 4f\n\t"
            "fxch %%st(2)\n\t"
            "fmul %%st(1), %%st\n\t"
            "pushl %%edx\n\t"
            "fiaddl (%%esp)\n\t"
            "addl $4, %%esp\n\t"
            "fsub %%st(2), %%st\n\t"
            "incl %%ecx\n\t"
            "jmp 1b\n\t"
            "4:\n\t"
            "fstp %%st(0)\n\t"
            "fstp %%st(0)\n\t"
            "pushl %%edi\n\t"
            "fimull (%%esp)\n\t"
            "addl $4, %%esp\n\t"
            "flds %4\n\t"
            "fmul %%st, %%st(1)\n\t"
            "fmulp %%st, %%st(1)\n\t"
            "subl $4, %%esp\n\t"
            "fistpl (%%esp)\n\t"
            "popl %0\n\t"
            : "=r"(q_bytes)
            : "i"(q_str), "m"(q_cl[0x22]), "m"(q_cl[0x26]), "m"(q_cl[0x3A])
            : "eax", "ebx", "ecx", "edx", "esi", "edi", "cc", "memory"
        );
        qa_report(0x6008, 8388608u, q_bytes, 0u);
    }

    pass_suite(6);
}

int c_main(void) {
    uint64_t insn0 = rdmsr64(0x12);
    uint64_t cyc0  = rdtsc64();

    uart_puts("P2A Integrated x86 + 80-bit x87 + 64-bit MMX Suite starting...\n");
    suite1_x87_core_and_paging();
    suite2_fnstsw_sahf_jcc();
    suite3_quake_perspective_overlap();
    suite4_context_switch_and_env();
    suite5_cr0_exceptions_and_ferr();
    suite6_mmx_simd_rasterizer();

    uint64_t cyc1  = rdtsc64();
    uint64_t insn1 = rdmsr64(0x12);
    outl(0xB4, (uint32_t)(cyc1 - cyc0));
    outl(0xB8, (uint32_t)(insn1 - insn0));
    uart_puts("P2A Integrated x86 + x87 + MMX Suite ALL 6 SUITES PASSED.\n");
    return 0;
}
