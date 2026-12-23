// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// C++ Verilator oracle testbench for Track P1B (80-bit x87 FPU + 64-bit MMX).
// Verifies 100,000+ vectors directly against x86-64 host native 80-bit x87
// hardware (inline x87 & long double) and exact reference MMX C++ models.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192)
//            and Intel Architecture MMX Technology Programmer's Manual (243007).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>
#include <algorithm>
#include <quadmath.h>
#include "Vtb_fpu_wrap.h"
#include "verilated.h"

struct fp80_t {
    uint64_t sig;
    uint16_t exp_sign;
};

static inline fp80_t ld_to_fp80(long double v) {
    fp80_t r{};
    std::memcpy(&r, &v, 10);
    return r;
}

static inline long double fp80_to_ld(fp80_t v) {
    long double r = 0.0L;
    std::memcpy(&r, &v, 10);
    return r;
}

static inline uint32_t flt_to_u32(float v) {
    uint32_t r;
    std::memcpy(&r, &v, 4);
    return r;
}

static inline uint64_t dbl_to_u64(double v) {
    uint64_t r;
    std::memcpy(&r, &v, 8);
    return r;
}

static inline bool is_nan80(fp80_t v) {
    return ((v.exp_sign & 0x7FFF) == 0x7FFF) && ((v.sig & 0x7FFFFFFFFFFFFFFFULL) != 0);
}

static inline bool eq_fp80(fp80_t a, fp80_t b) {
    if (is_nan80(a) && is_nan80(b)) return true;
    return (a.sig == b.sig) && (a.exp_sign == b.exp_sign);
}

// Compute exact mathematical ULP distance between 80-bit DUT result and 113-bit quad reference
static double ulp_dist_q(fp80_t dut, __float128 ref_q) {
    if (is_nan80(dut) && isnanq(ref_q)) return 0.0;
    if (is_nan80(dut) || isnanq(ref_q)) return 1e9;
    bool ds = (dut.exp_sign >> 15) != 0;
    uint16_t de = dut.exp_sign & 0x7FFF;
    if (de == 0x7FFF && isinfq(ref_q)) return (ds == (signbitq(ref_q) != 0)) ? 0.0 : 1e9;
    if (de == 0x7FFF || isinfq(ref_q)) return 1e9;
    if (dut.sig == 0 && de == 0 && ref_q == static_cast<__float128>(0)) return 0.0;

    __float128 d_q = static_cast<__float128>(fp80_to_ld(dut));
    if (d_q == ref_q) return 0.0;
    int exp_r = 0;
    frexpq(ref_q, &exp_r); // ref_q = m * 2^exp_r with m in [0.5, 1)
    __float128 ulp = ldexpq(static_cast<__float128>(1), std::max(exp_r - 64, -16445));
    return static_cast<double>(fabsq(d_q - ref_q) / ulp);
}

// Deterministic xorshift64* PRNG
struct Rng {
    uint64_t s = 0x9E3779B97F4A7C15ULL;
    uint64_t next() {
        uint64_t x = s;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        s = x;
        return x * 0x2545F4914F6CDD1DULL;
    }
    fp80_t rand_fp80(int min_exp = -20, int max_exp = 20) {
        fp80_t v{};
        uint64_t r = next();
        uint16_t sgn = (r & 1) ? 0x8000 : 0x0000;
        int e = min_exp + static_cast<int>((r >> 1) % static_cast<uint64_t>(max_exp - min_exp + 1));
        v.exp_sign = sgn | static_cast<uint16_t>((e + 16383) & 0x7FFF);
        v.sig = next() | 0x8000000000000000ULL;
        return v;
    }
};

// Host x86-64 native x87 hardware oracle wrappers
static fp80_t host_x87_binop(int op, fp80_t a, fp80_t b, uint16_t fcw, uint16_t* fsw_out = nullptr) {
    // op: 0=add, 1=sub(a-b), 2=subr(b-a), 3=mul, 4=div(a/b), 5=divr(b/a)
    fp80_t res{};
    uint16_t old_cw = 0, sw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    switch (op) {
        case 0:
            asm volatile("fldt %2; fldt %1; faddp %%st, %%st(1); fnstsw %3; fstpt %0"
                         : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
            break;
        case 1:
            // Note AT&T syntax quirk: fsubrp = Intel fsubp (st(1) = st(1) - st(0))
            // Use explicit non-popping fld b; fld a; fsub st(1) -> st(0) = a - b
            asm volatile("fldt %2; fldt %1; fsub %%st(1), %%st(0); fnstsw %3; fstpt %0; fstp %%st(0)"
                         : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
            break;
        case 2:
            asm volatile("fldt %2; fldt %1; fsubr %%st(1), %%st(0); fnstsw %3; fstpt %0; fstp %%st(0)"
                         : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
            break;
        case 3:
            asm volatile("fldt %2; fldt %1; fmulp %%st, %%st(1); fnstsw %3; fstpt %0"
                         : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
            break;
        case 4:
            asm volatile("fldt %2; fldt %1; fdiv %%st(1), %%st(0); fnstsw %3; fstpt %0; fstp %%st(0)"
                         : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
            break;
        case 5:
            asm volatile("fldt %2; fldt %1; fdivr %%st(1), %%st(0); fnstsw %3; fstpt %0; fstp %%st(0)"
                         : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
            break;
    }
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    if (fsw_out) *fsw_out = sw;
    return res;
}

static fp80_t host_x87_sqrt(fp80_t a, uint16_t fcw, uint16_t* fsw_out = nullptr) {
    fp80_t res{};
    uint16_t old_cw = 0, sw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %1; fsqrt; fnstsw %2; fstpt %0"
                 : "=m"(res), "+m"(a), "=m"(sw) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    if (fsw_out) *fsw_out = sw;
    return res;
}

static fp80_t host_x87_fprem(fp80_t a, fp80_t b, bool ieee1, uint16_t* fsw_out) {
    fp80_t res{};
    uint16_t old_cw = 0, sw = 0, cw = 0x037F;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(cw));
    if (ieee1) {
        asm volatile("fldt %2; fldt %1; fprem1; fnstsw %3; fstpt %0; fstp %%st(0)"
                     : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
    } else {
        asm volatile("fldt %2; fldt %1; fprem; fnstsw %3; fstpt %0; fstp %%st(0)"
                     : "=m"(res), "+m"(a), "+m"(b), "=m"(sw) :: "st");
    }
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    if (fsw_out) *fsw_out = sw;
    return res;
}

static fp80_t host_x87_frndint(fp80_t a, uint16_t fcw) {
    fp80_t res{};
    uint16_t old_cw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %1; frndint; fstpt %0" : "=m"(res), "+m"(a) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    return res;
}

static fp80_t host_x87_fscale(fp80_t a, fp80_t b, uint16_t fcw) {
    fp80_t res{};
    uint16_t old_cw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %2; fldt %1; fscale; fstpt %0; fstp %%st(0)"
                 : "=m"(res), "+m"(a), "+m"(b) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    return res;
}

static int32_t host_x87_fistp32(fp80_t a, uint16_t fcw) {
    int32_t res = 0;
    uint16_t old_cw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %1; fistpl %0" : "=m"(res), "+m"(a) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    return res;
}

static int64_t host_x87_fistp64(fp80_t a, uint16_t fcw) {
    int64_t res = 0;
    uint16_t old_cw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %1; fistpq %0" : "=m"(res), "+m"(a) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    return res;
}

static uint32_t host_x87_fstp32(fp80_t a, uint16_t fcw) {
    uint32_t res = 0;
    uint16_t old_cw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %1; fstps %0" : "=m"(res), "+m"(a) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    return res;
}

static uint64_t host_x87_fstp64(fp80_t a, uint16_t fcw) {
    uint64_t res = 0;
    uint16_t old_cw = 0;
    asm volatile("fnstcw %0" : "=m"(old_cw));
    asm volatile("fnclex; fldcw %0" :: "m"(fcw));
    asm volatile("fldt %1; fstpl %0" : "=m"(res), "+m"(a) :: "st");
    asm volatile("fnclex; fldcw %0" :: "m"(old_cw));
    return res;
}

// DUT harness
struct Dut {
    Vtb_fpu_wrap* top;
    uint64_t cycles = 0;
    uint64_t vec_count = 0;
    uint64_t fail_count = 0;

    Dut() {
        top = new Vtb_fpu_wrap();
        clear_cmd();
        top->clk_cpu = 0;
        top->rst = 1;
        for (int i = 0; i < 4; ++i) tick();
        top->rst = 0;
        tick();
    }
    ~Dut() { delete top; }

    void clear_cmd() {
        top->cmd_valid         = 0;
        top->cmd_is_mmx        = 0;
        top->cmd_is_fwait      = 0;
        top->cmd_esc_op        = 0;
        top->cmd_modrm         = 0;
        top->cmd_mmx_op        = 0;
        top->cmd_has_mem       = 0;
        top->cmd_mem_sz        = 0;
        top->cmd_mem_rdata_lo  = 0;
        top->cmd_mem_rdata_hi  = 0;
        top->cmd_gpr_rdata     = 0;
        top->cmd_imm8          = 0;
        top->cmd_cr0_em        = 0;
        top->cmd_cr0_ts        = 0;
        top->cmd_cr0_mp        = 1;
        top->cmd_cr0_ne        = 1;
        top->cmd_ignne_n       = 1;
        top->cmd_fninit_rst    = 0;
        top->cmd_flush         = 0;
        top->cmd_env_mode_32   = 1;
        top->cmd_env_prot_mode = 1;
        top->cmd_fip           = 0;
        top->cmd_fcs           = 0;
        top->cmd_fdp           = 0;
        top->cmd_fds           = 0;
        top->cmd_env_rd_valid  = 0;
        top->cmd_env_wr_valid  = 0;
        top->cmd_env_idx       = 0;
        top->cmd_env_wdata     = 0;
    }

    void tick() {
        top->clk_cpu = 0;
        top->eval();
        top->clk_cpu = 1;
        top->eval();
        cycles++;
    }

    // Assert cmd_valid while waiting for rsp_ready (matching p55c_core ex_fpu_cmd_val_q),
    // then wait for rsp_wb_valid on the issued command.
    int exec_cmd(int max_wait = 4000) {
        int guard = 0;
        top->cmd_valid = 1;
        top->eval();
        while (!top->rsp_ready && guard++ < max_wait) {
            if (top->rsp_fault_ud || top->rsp_fault_nm || top->rsp_fault_mf) {
                top->cmd_valid = 0;
                return guard;
            }
            tick();
        }
        if (guard >= max_wait) {
            top->cmd_valid = 0;
            std::fprintf(stderr, "TIMEOUT waiting for rsp_ready!\n");
            fail_count++;
            return -1;
        }
        tick();
        top->cmd_valid = 0;
        int cyc = 1;
        while (!top->rsp_wb_valid && cyc < max_wait) {
            if (top->rsp_fault_ud || top->rsp_fault_nm || top->rsp_fault_mf) return cyc;
            tick();
            cyc++;
        }
        if (cyc >= max_wait) {
            std::fprintf(stderr, "TIMEOUT waiting for rsp_wb_valid!\n");
            fail_count++;
            return -1;
        }
        return cyc;
    }

    // Launch cmd without waiting for completion (used for non-blocking FDIV/FSQRT overlap)
    void launch_cmd() {
        int guard = 0;
        top->cmd_valid = 1;
        top->eval();
        while (!top->rsp_ready && guard++ < 4000) tick();
        tick();
        top->cmd_valid = 0;
    }

    void fninit() {
        clear_cmd();
        top->cmd_esc_op = 3; // DB E3
        top->cmd_modrm  = 0xE3;
        exec_cmd();
    }

    void fnclex() {
        clear_cmd();
        top->cmd_esc_op = 3; // DB E2
        top->cmd_modrm  = 0xE2;
        exec_cmd();
    }

    void fldcw(uint16_t cw) {
        clear_cmd();
        top->cmd_esc_op       = 1; // D9 /5
        top->cmd_modrm        = 0x28;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 0;
        top->cmd_mem_rdata_lo = cw;
        exec_cmd();
    }

    uint16_t fnstcw() {
        clear_cmd();
        top->cmd_esc_op  = 1; // D9 /7
        top->cmd_modrm   = 0x38;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 0;
        exec_cmd();
        return static_cast<uint16_t>(top->rsp_wb_wdata_lo & 0xFFFF);
    }

    uint16_t fnstsw_ax() {
        clear_cmd();
        top->cmd_esc_op = 7; // DF E0
        top->cmd_modrm  = 0xE0;
        exec_cmd();
        return static_cast<uint16_t>(top->rsp_wb_gpr_wdata & 0xFFFF);
    }

    void fld80(fp80_t v) {
        clear_cmd();
        top->cmd_esc_op       = 3; // DB /5
        top->cmd_modrm        = 0x28;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 3;
        top->cmd_mem_rdata_lo = v.sig;
        top->cmd_mem_rdata_hi = v.exp_sign;
        exec_cmd();
    }

    fp80_t fstp80() {
        clear_cmd();
        top->cmd_esc_op  = 3; // DB /7
        top->cmd_modrm   = 0x38;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 3;
        exec_cmd();
        fp80_t r{};
        r.sig      = top->rsp_wb_wdata_lo;
        r.exp_sign = top->rsp_wb_wdata_hi;
        return r;
    }

    void fld32(uint32_t v) {
        clear_cmd();
        top->cmd_esc_op       = 1; // D9 /0
        top->cmd_modrm        = 0x00;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 1;
        top->cmd_mem_rdata_lo = v;
        exec_cmd();
    }

    uint32_t fstp32() {
        clear_cmd();
        top->cmd_esc_op  = 1; // D9 /3
        top->cmd_modrm   = 0x18;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 1;
        exec_cmd();
        return static_cast<uint32_t>(top->rsp_wb_wdata_lo & 0xFFFFFFFFULL);
    }

    void fld64(uint64_t v) {
        clear_cmd();
        top->cmd_esc_op       = 5; // DD /0
        top->cmd_modrm        = 0x00;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 2;
        top->cmd_mem_rdata_lo = v;
        exec_cmd();
    }

    uint64_t fstp64() {
        clear_cmd();
        top->cmd_esc_op  = 5; // DD /3
        top->cmd_modrm   = 0x18;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 2;
        exec_cmd();
        return top->rsp_wb_wdata_lo;
    }

    void fild16(int16_t v) {
        clear_cmd();
        top->cmd_esc_op       = 7; // DF /0
        top->cmd_modrm        = 0x00;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 0;
        top->cmd_mem_rdata_lo = static_cast<uint16_t>(v);
        exec_cmd();
    }

    void fild32(int32_t v) {
        clear_cmd();
        top->cmd_esc_op       = 3; // DB /0
        top->cmd_modrm        = 0x00;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 1;
        top->cmd_mem_rdata_lo = static_cast<uint32_t>(v);
        exec_cmd();
    }

    void fild64(int64_t v) {
        clear_cmd();
        top->cmd_esc_op       = 7; // DF /5
        top->cmd_modrm        = 0x28;
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 2;
        top->cmd_mem_rdata_lo = static_cast<uint64_t>(v);
        exec_cmd();
    }

    int16_t fistp16() {
        clear_cmd();
        top->cmd_esc_op  = 7; // DF /3
        top->cmd_modrm   = 0x18;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 0;
        exec_cmd();
        return static_cast<int16_t>(top->rsp_wb_wdata_lo & 0xFFFF);
    }

    int32_t fistp32() {
        clear_cmd();
        top->cmd_esc_op  = 3; // DB /3
        top->cmd_modrm   = 0x18;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 1;
        exec_cmd();
        return static_cast<int32_t>(top->rsp_wb_wdata_lo & 0xFFFFFFFFULL);
    }

    int64_t fistp64() {
        clear_cmd();
        top->cmd_esc_op  = 7; // DF /7
        top->cmd_modrm   = 0x38;
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 2;
        exec_cmd();
        return static_cast<int64_t>(top->rsp_wb_wdata_lo);
    }

    void fxch(int idx, uint8_t esc = 1) {
        clear_cmd();
        top->cmd_esc_op = esc; // D9/DD/DF C8+idx
        top->cmd_modrm  = static_cast<uint8_t>(0xC8 | (idx & 7));
        exec_cmd();
    }

    void mmx_movq_load(int mm, uint64_t val) {
        clear_cmd();
        top->cmd_is_mmx       = 1;
        top->cmd_mmx_op       = 0x6F;
        top->cmd_modrm        = static_cast<uint8_t>((mm & 7) << 3);
        top->cmd_has_mem      = 1;
        top->cmd_mem_sz       = 2;
        top->cmd_mem_rdata_lo = val;
        exec_cmd();
    }

    uint64_t mmx_movq_store(int mm) {
        clear_cmd();
        top->cmd_is_mmx  = 1;
        top->cmd_mmx_op  = 0x7F;
        top->cmd_modrm   = static_cast<uint8_t>((mm & 7) << 3);
        top->cmd_has_mem = 1;
        top->cmd_mem_sz  = 2;
        exec_cmd();
        return top->rsp_wb_wdata_lo;
    }

    void emms() {
        clear_cmd();
        top->cmd_is_mmx = 1;
        top->cmd_mmx_op = 0x77;
        exec_cmd();
    }

    uint32_t env_read(uint8_t idx, bool mode32 = true, bool prot = true) {
        clear_cmd();
        top->cmd_env_mode_32   = mode32 ? 1 : 0;
        top->cmd_env_prot_mode = prot ? 1 : 0;
        top->cmd_env_rd_valid  = 1;
        top->cmd_env_idx       = idx;
        top->eval();
        uint32_t v = top->rsp_env_rdata;
        tick();
        top->cmd_env_rd_valid = 0;
        return v;
    }

    void env_write(uint8_t idx, uint32_t val, bool mode32 = true, bool prot = true) {
        clear_cmd();
        top->cmd_env_mode_32   = mode32 ? 1 : 0;
        top->cmd_env_prot_mode = prot ? 1 : 0;
        top->cmd_env_wr_valid  = 1;
        top->cmd_env_idx       = idx;
        top->cmd_env_wdata     = val;
        tick();
        top->cmd_env_wr_valid  = 0;
    }
};

// Reference C++ MMX Model (Intel 243007 exact)
static inline int8_t sat_s8(int32_t x)   { return x > 127 ? 127 : (x < -128 ? -128 : static_cast<int8_t>(x)); }
static inline int16_t sat_s16(int32_t x) { return x > 32767 ? 32767 : (x < -32768 ? -32768 : static_cast<int16_t>(x)); }
static inline uint8_t sat_u8(int32_t x)  { return x > 255 ? 255 : (x < 0 ? 0 : static_cast<uint8_t>(x)); }
static inline uint16_t sat_u16(int32_t x){ return x > 65535 ? 65535 : (x < 0 ? 0 : static_cast<uint16_t>(x)); }

static uint64_t ref_mmx_op(uint8_t op, uint8_t reg_ext, uint64_t d, uint64_t s, uint8_t imm8) {
    uint64_t r = 0;
    auto gb = [](uint64_t v, int i) -> uint8_t { return static_cast<uint8_t>(v >> (8 * i)); };
    auto gw = [](uint64_t v, int i) -> uint16_t { return static_cast<uint16_t>(v >> (16 * i)); };
    auto gd = [](uint64_t v, int i) -> uint32_t { return static_cast<uint32_t>(v >> (32 * i)); };
    auto sb = [&](int i, uint8_t x) { r |= static_cast<uint64_t>(x) << (8 * i); };
    auto sw = [&](int i, uint16_t x){ r |= static_cast<uint64_t>(x) << (16 * i); };
    auto sd = [&](int i, uint32_t x){ r |= static_cast<uint64_t>(x) << (32 * i); };

    switch (op) {
        case 0xDB: return d & s;
        case 0xDF: return (~d) & s;
        case 0xEB: return d | s;
        case 0xEF: return d ^ s;
        case 0xFC: for (int i=0;i<8;i++) sb(i, static_cast<uint8_t>(gb(d,i) + gb(s,i))); return r;
        case 0xFD: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(gw(d,i) + gw(s,i))); return r;
        case 0xFE: for (int i=0;i<2;i++) sd(i, gd(d,i) + gd(s,i)); return r;
        case 0xEC: for (int i=0;i<8;i++) sb(i, static_cast<uint8_t>(sat_s8(static_cast<int8_t>(gb(d,i)) + static_cast<int8_t>(gb(s,i))))); return r;
        case 0xED: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(sat_s16(static_cast<int16_t>(gw(d,i)) + static_cast<int16_t>(gw(s,i))))); return r;
        case 0xDC: for (int i=0;i<8;i++) sb(i, sat_u8(static_cast<int32_t>(gb(d,i)) + static_cast<int32_t>(gb(s,i)))); return r;
        case 0xDD: for (int i=0;i<4;i++) sw(i, sat_u16(static_cast<int32_t>(gw(d,i)) + static_cast<int32_t>(gw(s,i)))); return r;
        case 0xF8: for (int i=0;i<8;i++) sb(i, static_cast<uint8_t>(gb(d,i) - gb(s,i))); return r;
        case 0xF9: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(gw(d,i) - gw(s,i))); return r;
        case 0xFA: for (int i=0;i<2;i++) sd(i, gd(d,i) - gd(s,i)); return r;
        case 0xE8: for (int i=0;i<8;i++) sb(i, static_cast<uint8_t>(sat_s8(static_cast<int8_t>(gb(d,i)) - static_cast<int8_t>(gb(s,i))))); return r;
        case 0xE9: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(sat_s16(static_cast<int16_t>(gw(d,i)) - static_cast<int16_t>(gw(s,i))))); return r;
        case 0xD8: for (int i=0;i<8;i++) sb(i, sat_u8(static_cast<int32_t>(gb(d,i)) - static_cast<int32_t>(gb(s,i)))); return r;
        case 0xD9: for (int i=0;i<4;i++) sw(i, sat_u16(static_cast<int32_t>(gw(d,i)) - static_cast<int32_t>(gw(s,i)))); return r;
        case 0x74: for (int i=0;i<8;i++) sb(i, gb(d,i)==gb(s,i) ? 0xFF : 0x00); return r;
        case 0x75: for (int i=0;i<4;i++) sw(i, gw(d,i)==gw(s,i) ? 0xFFFF : 0x0000); return r;
        case 0x76: for (int i=0;i<2;i++) sd(i, gd(d,i)==gd(s,i) ? 0xFFFFFFFFU : 0U); return r;
        case 0x64: for (int i=0;i<8;i++) sb(i, static_cast<int8_t>(gb(d,i)) > static_cast<int8_t>(gb(s,i)) ? 0xFF : 0x00); return r;
        case 0x65: for (int i=0;i<4;i++) sw(i, static_cast<int16_t>(gw(d,i)) > static_cast<int16_t>(gw(s,i)) ? 0xFFFF : 0x0000); return r;
        case 0x66: for (int i=0;i<2;i++) sd(i, static_cast<int32_t>(gd(d,i)) > static_cast<int32_t>(gd(s,i)) ? 0xFFFFFFFFU : 0U); return r;
        case 0xD5: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(static_cast<int32_t>(static_cast<int16_t>(gw(d,i))) * static_cast<int16_t>(gw(s,i)))); return r;
        case 0xE5: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>((static_cast<int32_t>(static_cast<int16_t>(gw(d,i))) * static_cast<int16_t>(gw(s,i))) >> 16)); return r;
        case 0xF5: {
            int32_t p0 = static_cast<int32_t>(static_cast<int16_t>(gw(d,0))) * static_cast<int16_t>(gw(s,0));
            int32_t p1 = static_cast<int32_t>(static_cast<int16_t>(gw(d,1))) * static_cast<int16_t>(gw(s,1));
            int32_t p2 = static_cast<int32_t>(static_cast<int16_t>(gw(d,2))) * static_cast<int16_t>(gw(s,2));
            int32_t p3 = static_cast<int32_t>(static_cast<int16_t>(gw(d,3))) * static_cast<int16_t>(gw(s,3));
            sd(0, static_cast<uint32_t>(p0) + static_cast<uint32_t>(p1));
            sd(1, static_cast<uint32_t>(p2) + static_cast<uint32_t>(p3));
            return r;
        }
        case 0xF1: for (int i=0;i<4;i++) sw(i, s >= 16 ? 0 : static_cast<uint16_t>(gw(d,i) << s)); return r;
        case 0xD1: for (int i=0;i<4;i++) sw(i, s >= 16 ? 0 : static_cast<uint16_t>(gw(d,i) >> s)); return r;
        case 0xE1: for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(s >= 16 ? (static_cast<int16_t>(gw(d,i)) >> 15) : (static_cast<int16_t>(gw(d,i)) >> s))); return r;
        case 0xF2: for (int i=0;i<2;i++) sd(i, s >= 32 ? 0 : (gd(d,i) << s)); return r;
        case 0xD2: for (int i=0;i<2;i++) sd(i, s >= 32 ? 0 : (gd(d,i) >> s)); return r;
        case 0xE2: for (int i=0;i<2;i++) sd(i, static_cast<uint32_t>(s >= 32 ? (static_cast<int32_t>(gd(d,i)) >> 31) : (static_cast<int32_t>(gd(d,i)) >> s))); return r;
        case 0xF3: return s >= 64 ? 0ULL : (d << s);
        case 0xD3: return s >= 64 ? 0ULL : (d >> s);
        case 0x71: {
            uint8_t c = imm8;
            if (reg_ext == 2) for (int i=0;i<4;i++) sw(i, c>=16 ? 0 : static_cast<uint16_t>(gw(d,i)>>c));
            if (reg_ext == 4) for (int i=0;i<4;i++) sw(i, static_cast<uint16_t>(c>=16 ? (static_cast<int16_t>(gw(d,i))>>15) : (static_cast<int16_t>(gw(d,i))>>c)));
            if (reg_ext == 6) for (int i=0;i<4;i++) sw(i, c>=16 ? 0 : static_cast<uint16_t>(gw(d,i)<<c));
            return r;
        }
        case 0x72: {
            uint8_t c = imm8;
            if (reg_ext == 2) for (int i=0;i<2;i++) sd(i, c>=32 ? 0 : (gd(d,i)>>c));
            if (reg_ext == 4) for (int i=0;i<2;i++) sd(i, static_cast<uint32_t>(c>=32 ? (static_cast<int32_t>(gd(d,i))>>31) : (static_cast<int32_t>(gd(d,i))>>c)));
            if (reg_ext == 6) for (int i=0;i<2;i++) sd(i, c>=32 ? 0 : (gd(d,i)<<c));
            return r;
        }
        case 0x73: {
            uint8_t c = imm8;
            if (reg_ext == 2) return c>=64 ? 0ULL : (d>>c);
            if (reg_ext == 6) return c>=64 ? 0ULL : (d<<c);
            return 0;
        }
        case 0x63: for (int i=0;i<4;i++) { sb(i, static_cast<uint8_t>(sat_s8(static_cast<int16_t>(gw(d,i))))); sb(4+i, static_cast<uint8_t>(sat_s8(static_cast<int16_t>(gw(s,i))))); } return r;
        case 0x67: for (int i=0;i<4;i++) { sb(i, sat_u8(static_cast<int16_t>(gw(d,i)))); sb(4+i, sat_u8(static_cast<int16_t>(gw(s,i)))); } return r;
        case 0x6B: for (int i=0;i<2;i++) { sw(i, static_cast<uint16_t>(sat_s16(static_cast<int32_t>(gd(d,i))))); sw(2+i, static_cast<uint16_t>(sat_s16(static_cast<int32_t>(gd(s,i))))); } return r;
        case 0x60: for (int i=0;i<4;i++) { sb(2*i, gb(d,i)); sb(2*i+1, gb(s,i)); } return r;
        case 0x61: for (int i=0;i<2;i++) { sw(2*i, gw(d,i)); sw(2*i+1, gw(s,i)); } return r;
        case 0x62: sd(0, gd(d,0)); sd(1, gd(s,0)); return r;
        case 0x68: for (int i=0;i<4;i++) { sb(2*i, gb(d,4+i)); sb(2*i+1, gb(s,4+i)); } return r;
        case 0x69: for (int i=0;i<2;i++) { sw(2*i, gw(d,2+i)); sw(2*i+1, gw(s,2+i)); } return r;
        case 0x6A: sd(0, gd(d,1)); sd(1, gd(s,1)); return r;
        default: return 0;
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Dut dut;
    Rng rng;

    const uint16_t pcs[3] = {0x0000, 0x0200, 0x0300}; // PC=24, 53, 64
    const uint16_t rcs[4] = {0x0000, 0x0400, 0x0800, 0x0C00}; // RN, RD, RU, RZ

    // 1. x87 Core Arithmetic (FADD/FSUB/FSUBR/FMUL/FDIV/FDIVR/FSQRT)
    //    All 12 (PC x RC) modes + special cases + DC/DE reg swap check
    std::printf("[1/8] Testing x87 FADD/FSUB/FSUBR/FMUL/FDIV/FDIVR/FSQRT across all 12 (PC x RC) modes...\n");
    std::vector<fp80_t> edge_vals = {
        {0x0000000000000000ULL, 0x0000}, // +0.0
        {0x0000000000000000ULL, 0x8000}, // -0.0
        {0x8000000000000000ULL, 0x3FFF}, // +1.0
        {0x8000000000000000ULL, 0xBFFF}, // -1.0
        {0x8000000000000000ULL, 0x7FFF}, // +Inf
        {0x8000000000000000ULL, 0xFFFF}, // -Inf
        {0xC000000000000001ULL, 0x7FFF}, // QNaN
        {0x8000000000000001ULL, 0x7FFF}, // SNaN
        {0x0000000000000001ULL, 0x0000}, // min subnormal +
        {0x0000000000000001ULL, 0x8000}, // min subnormal -
        {0x7FFFFFFFFFFFFFFFULL, 0x0000}, // max subnormal +
        {0xFFFFFFFFFFFFFFFFULL, 0x7FFE}, // max finite +
        {0x8000000000000000ULL, 0x0001}, // min normal +
        {0xC90FDAA22168C235ULL, 0x4000}, // pi
        {0xB17217F7D1CF79ACULL, 0x3FFE}, // ln2
        {0x8000000000000001ULL, 0x3FFF}, // 1 + 2^-63
    };

    // Edge matrix across all 4 RC modes (PC=64)
    for (int rci = 0; rci < 4; ++rci) {
        uint16_t cw = static_cast<uint16_t>(0x007F | 0x0300 | rcs[rci]);
        dut.fninit();
        dut.fldcw(cw);
        for (size_t i = 0; i < edge_vals.size(); ++i) {
            for (size_t j = 0; j < edge_vals.size(); ++j) {
                for (int op = 0; op < 6; ++op) {
                    static const uint8_t reg_map[6] = {0, 4, 5, 1, 6, 7}; // D8 C0/E0/E8/C8/F0/F8
                    dut.fld80(edge_vals[j]);
                    dut.fld80(edge_vals[i]);
                    dut.clear_cmd();
                    dut.top->cmd_esc_op = 0; // D8
                    dut.top->cmd_modrm  = static_cast<uint8_t>(0xC0 | (reg_map[op] << 3) | 1);
                    dut.exec_cmd();
                    fp80_t got = dut.fstp80();
                    (void)dut.fstp80();
                    fp80_t ref = host_x87_binop(op, edge_vals[i], edge_vals[j], cw);
                    dut.vec_count++;
                    if (!eq_fp80(got, ref)) {
                        if (dut.fail_count < 20) {
                            std::fprintf(stderr, "EDGE FAIL op=%d rc=%d a=%04x:%016llx b=%04x:%016llx got=%04x:%016llx ref=%04x:%016llx\n",
                                op, rci, edge_vals[i].exp_sign, (unsigned long long)edge_vals[i].sig,
                                edge_vals[j].exp_sign, (unsigned long long)edge_vals[j].sig,
                                got.exp_sign, (unsigned long long)got.sig,
                                ref.exp_sign, (unsigned long long)ref.sig);
                        }
                        dut.fail_count++;
                    }
                }
            }
        }
    }

    // Randomized vectors across all 12 (PC x RC) modes (24,000 vectors)
    for (int pci = 0; pci < 3; ++pci) {
        for (int rci = 0; rci < 4; ++rci) {
            uint16_t cw = static_cast<uint16_t>(0x007F | pcs[pci] | rcs[rci]);
            dut.fninit();
            dut.fldcw(cw);
            for (int iter = 0; iter < 300; ++iter) {
                fp80_t a = rng.rand_fp80(-40, 40);
                fp80_t b = rng.rand_fp80(-40, 40);
                if (iter % 15 == 0) { // near-cancellation / tie cases
                    b.exp_sign = a.exp_sign ^ ((iter & 1) ? 0x8000 : 0);
                    b.sig = (a.sig & 0xFFFFFFFFFF000000ULL) | (rng.next() & 0xFFFFFFULL);
                }
                for (int op = 0; op < 6; ++op) {
                    static const uint8_t reg_map[6] = {0, 4, 5, 1, 6, 7};
                    dut.fld80(b);
                    dut.fld80(a);
                    dut.clear_cmd();
                    dut.top->cmd_esc_op = 0;
                    dut.top->cmd_modrm  = static_cast<uint8_t>(0xC0 | (reg_map[op] << 3) | 1);
                    dut.exec_cmd();
                    fp80_t got = dut.fstp80();
                    (void)dut.fstp80();
                    fp80_t ref = host_x87_binop(op, a, b, cw);
                    dut.vec_count++;
                    if (!eq_fp80(got, ref)) {
                        if (dut.fail_count < 20) {
                            std::fprintf(stderr, "RAND FAIL op=%d pc=%d rc=%d a=%04x:%016llx b=%04x:%016llx got=%04x:%016llx ref=%04x:%016llx\n",
                                op, pci, rci, a.exp_sign, (unsigned long long)a.sig,
                                b.exp_sign, (unsigned long long)b.sig,
                                got.exp_sign, (unsigned long long)got.sig,
                                ref.exp_sign, (unsigned long long)ref.sig);
                        }
                        dut.fail_count++;
                    }
                }
                // FSQRT
                fp80_t sq_in = a;
                if (iter % 5 != 0) sq_in.exp_sign &= 0x7FFF;
                dut.fld80(sq_in);
                dut.clear_cmd();
                dut.top->cmd_esc_op = 1; // D9 FA
                dut.top->cmd_modrm  = 0xFA;
                dut.exec_cmd();
                fp80_t got_sq = dut.fstp80();
                fp80_t ref_sq = host_x87_sqrt(sq_in, cw);
                dut.vec_count++;
                if (!eq_fp80(got_sq, ref_sq)) {
                    if (dut.fail_count < 20) {
                        std::fprintf(stderr, "SQRT FAIL pc=%d rc=%d a=%04x:%016llx got=%04x:%016llx ref=%04x:%016llx\n",
                            pci, rci, sq_in.exp_sign, (unsigned long long)sq_in.sig,
                            got_sq.exp_sign, (unsigned long long)got_sq.sig,
                            ref_sq.exp_sign, (unsigned long long)ref_sq.sig);
                    }
                    dut.fail_count++;
                }
            }
        }
    }

    // Verify DC/DE FSUB/FSUBR/FDIV/FDIVR encoding swap + FIADD/FIMUL/FISUB/FIDIV
    dut.fninit();
    {
        fp80_t v10 = ld_to_fp80(10.0L), v3 = ld_to_fp80(3.0L);
        // DE E9: FSUBP ST(1), ST(0) -> ST(1) = ST(1) - ST(0) = 10 - 3 = 7
        dut.fld80(v10); dut.fld80(v3);
        dut.clear_cmd(); dut.top->cmd_esc_op = 6; dut.top->cmd_modrm = 0xE9; dut.exec_cmd();
        fp80_t r1 = dut.fstp80();
        dut.vec_count++;
        if (!eq_fp80(r1, ld_to_fp80(7.0L))) { std::fprintf(stderr, "DE E9 FSUBP FAIL\n"); dut.fail_count++; }

        // DE E1: FSUBRP ST(1), ST(0) -> ST(1) = ST(0) - ST(1) = 3 - 10 = -7
        dut.fld80(v10); dut.fld80(v3);
        dut.clear_cmd(); dut.top->cmd_esc_op = 6; dut.top->cmd_modrm = 0xE1; dut.exec_cmd();
        fp80_t r2 = dut.fstp80();
        dut.vec_count++;
        if (!eq_fp80(r2, ld_to_fp80(-7.0L))) { std::fprintf(stderr, "DE E1 FSUBRP FAIL\n"); dut.fail_count++; }

        // DE F9: FDIVP ST(1), ST(0) -> ST(1) = 10 / 2 = 5
        dut.fld80(v10); dut.fld80(ld_to_fp80(2.0L));
        dut.clear_cmd(); dut.top->cmd_esc_op = 6; dut.top->cmd_modrm = 0xF9; dut.exec_cmd();
        fp80_t r3 = dut.fstp80();
        dut.vec_count++;
        if (!eq_fp80(r3, ld_to_fp80(5.0L))) { std::fprintf(stderr, "DE F9 FDIVP FAIL\n"); dut.fail_count++; }

        // DE F1: FDIVRP ST(1), ST(0) -> ST(1) = 2 / 10 = 0.2
        dut.fld80(v10); dut.fld80(ld_to_fp80(2.0L));
        dut.clear_cmd(); dut.top->cmd_esc_op = 6; dut.top->cmd_modrm = 0xF1; dut.exec_cmd();
        fp80_t r4 = dut.fstp80();
        dut.vec_count++;
        if (!eq_fp80(r4, host_x87_binop(4, ld_to_fp80(2.0L), v10, 0x037F))) {
            std::fprintf(stderr, "DE F1 FDIVRP FAIL\n"); dut.fail_count++;
        }
    }

    // 2. Quake PC=00 Perspective Divides + Early-Out Latency + Non-Blocking Overlap
    std::printf("[2/8] Testing Quake PC=00 perspective divides, early-out latency & non-blocking FDIV+FXCH+FADD overlap...\n");
    int div_cyc[3] = {0, 0, 0};
    for (int pci = 0; pci < 3; ++pci) {
        uint16_t cw = static_cast<uint16_t>(0x007F | pcs[pci]);
        dut.fninit();
        dut.fldcw(cw);
        dut.fld80(ld_to_fp80(13.75L));
        dut.fld80(ld_to_fp80(1.0L));
        dut.clear_cmd();
        dut.top->cmd_esc_op = 0;
        dut.top->cmd_modrm  = 0xF1; // FDIV ST(0), ST(1)
        div_cyc[pci] = dut.exec_cmd();
        fp80_t got = dut.fstp80();
        (void)dut.fstp80();
        fp80_t ref = host_x87_binop(4, ld_to_fp80(1.0L), ld_to_fp80(13.75L), cw);
        dut.vec_count++;
        if (!eq_fp80(got, ref)) { std::fprintf(stderr, "QUAKE DIV FAIL pc=%d\n", pci); dut.fail_count++; }
    }
    std::printf("      FDIV latency: PC=24b -> %d cyc, PC=53b -> %d cyc, PC=64b -> %d cyc\n",
                div_cyc[0], div_cyc[1], div_cyc[2]);
    if (!(div_cyc[0] <= 20 && div_cyc[1] <= 34 && div_cyc[2] <= 40 && div_cyc[0] < div_cyc[1] && div_cyc[1] < div_cyc[2])) {
        std::fprintf(stderr, "FDIV EARLY-OUT LATENCY FAIL!\n");
        dut.fail_count++;
    }

    // 500 Quake-style 1/z perspective divides in PC=00
    dut.fninit();
    dut.fldcw(0x007F); // PC=00, RN
    for (int i = 0; i < 500; ++i) {
        fp80_t z = rng.rand_fp80(-8, 12);
        z.exp_sign &= 0x7FFF;
        dut.fld80(z);
        dut.fld80(ld_to_fp80(1.0L));
        dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xF1;
        dut.exec_cmd();
        fp80_t got = dut.fstp80();
        (void)dut.fstp80();
        fp80_t ref = host_x87_binop(4, ld_to_fp80(1.0L), z, 0x007F);
        dut.vec_count++;
        if (!eq_fp80(got, ref)) { dut.fail_count++; break; }
    }

    // Non-blocking FDIV + 0-cycle FXCH + overlapped independent FADD + FWAIT stall check
    dut.fninit();
    dut.fld80(ld_to_fp80(7.0L));  // ST(3)
    dut.fld80(ld_to_fp80(5.0L));  // ST(2)
    dut.fld80(ld_to_fp80(3.0L));  // ST(1)
    dut.fld80(ld_to_fp80(22.0L)); // ST(0)
    // Launch FDIV ST(0), ST(1) = 22/3 in background
    dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xF1;
    dut.launch_cmd();
    dut.top->eval();
    if (!dut.top->rsp_busy) { std::fprintf(stderr, "NON-BLOCKING FDIV NOT BUSY!\n"); dut.fail_count++; }
    // Immediately execute 0-cycle FXCH ST(2) while FDIV is running!
    dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xCA; // FXCH ST(2)
    dut.top->eval();
    if (!dut.top->rsp_ready) { std::fprintf(stderr, "FXCH STALLED DURING FDIV!\n"); dut.fail_count++; }
    dut.exec_cmd();
    // Now ST(0)=5, ST(3)=7, ST(2)=div_dst_phys -> issue independent FADD ST(0), ST(3) = 12 while FDIV STILL busy!
    dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xC3; // FADD ST(0), ST(3)
    dut.top->eval();
    if (!dut.top->rsp_busy || !dut.top->rsp_ready) {
        std::fprintf(stderr, "INDEPENDENT FADD DID NOT OVERLAP FDIV (busy=%d ready=%d)!\n",
                     dut.top->rsp_busy, dut.top->rsp_ready);
        dut.fail_count++;
    }
    dut.exec_cmd();
    // Now issue FWAIT -> must see rsp_fwait_stall while FDIV finishes!
    dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.top->cmd_valid = 1;
    dut.top->eval();
    if (!dut.top->rsp_fwait_stall) { std::fprintf(stderr, "FWAIT DID NOT STALL ON BUSY FDIV!\n"); dut.fail_count++; }
    int wcyc = 0;
    while (dut.top->rsp_busy && wcyc++ < 100) dut.tick();
    dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.exec_cmd();
    fp80_t ov_add = dut.fstp80(); // 5 + 7 = 12
    (void)dut.fstp80();           // 3
    fp80_t ov_div = dut.fstp80(); // 22 / 3
    (void)dut.fstp80();           // 7
    dut.vec_count += 2;
    if (!eq_fp80(ov_add, ld_to_fp80(12.0L)) || !eq_fp80(ov_div, host_x87_binop(4, ld_to_fp80(22.0L), ld_to_fp80(3.0L), 0x037F))) {
        std::fprintf(stderr, "OVERLAP RESULT FAIL!\n"); dut.fail_count++;
    }

    // 3. Conversions: 64-bit FILD/FISTP round-trip, Quake magic-number rounding,
    //    m32fp/m64fp, FRNDINT, FSCALE, FXTRACT, FLD1..FLDZ
    std::printf("[3/8] Testing 64-bit FILD/FISTP, Quake magic-number rounding, FP32/64, FRNDINT, FSCALE, FXTRACT, FLD constants...\n");
    dut.fninit();
    std::vector<int64_t> i64_edges = {
        0, 1, -1, 2, -2, 32767, -32768, 2147483647LL, -2147483648LL,
        INT64_MAX, INT64_MIN, INT64_MAX - 1, INT64_MIN + 1,
        0x123456789ABCDEF0LL, -0x123456789ABCDEF0LL,
        (1LL << 53) + 1, -((1LL << 53) + 1), (1LL << 62) + 3
    };
    for (int i = 0; i < 4000; ++i) {
        int64_t v = (i < static_cast<int>(i64_edges.size())) ? i64_edges[i] : static_cast<int64_t>(rng.next());
        dut.fild64(v);
        int64_t got = dut.fistp64();
        dut.vec_count++;
        if (got != v) {
            if (dut.fail_count < 20) std::fprintf(stderr, "FILD/FISTP64 FAIL in=%lld got=%lld\n", (long long)v, (long long)got);
            dut.fail_count++;
        }
    }

    // Quake magic-number float->int & FISTP32/16 across all 4 RC modes (4,000 vectors)
    fp80_t magic52 = ld_to_fp80(6755399441055744.0L); // 1.5 * 2^52
    for (int rci = 0; rci < 4; ++rci) {
        uint16_t cw = static_cast<uint16_t>(0x037F & ~0x0C00) | rcs[rci];
        dut.fninit();
        dut.fldcw(cw);
        for (int i = 0; i < 1000; ++i) {
            fp80_t x = rng.rand_fp80(-5, 32);
            if (i % 10 == 0) x = ld_to_fp80((i - 500) * 0.5L); // exact half-integers
            dut.fld80(x);
            int32_t g32 = dut.fistp32();
            int32_t r32 = host_x87_fistp32(x, cw);
            dut.vec_count++;
            if (g32 != r32) {
                if (dut.fail_count < 20) std::fprintf(stderr, "FISTP32 FAIL rc=%d got=%d ref=%d\n", rci, g32, r32);
                dut.fail_count++;
            }
            // Quake magic FADD under PC=53
            if (rci == 0 && i < 250) {
                fp80_t xm = rng.rand_fp80(-4, 20);
                uint16_t cw53 = 0x027F;
                dut.fldcw(cw53);
                dut.fld80(magic52);
                dut.fld80(xm);
                dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xC1; dut.exec_cmd();
                uint64_t g_dbl = dut.fstp64();
                (void)dut.fstp80();
                fp80_t ref_sum = host_x87_binop(0, xm, magic52, cw53);
                uint64_t r_dbl = host_x87_fstp64(ref_sum, cw53);
                dut.vec_count++;
                if (g_dbl != r_dbl) { std::fprintf(stderr, "QUAKE MAGIC FAIL!\n"); dut.fail_count++; }
                dut.fldcw(cw);
            }
        }
    }

    // FP32/FP64 load/store + FRNDINT + FSCALE + FXTRACT + FLD constants
    for (int rci = 0; rci < 4; ++rci) {
        uint16_t cw = static_cast<uint16_t>(0x037F & ~0x0C00) | rcs[rci];
        dut.fninit();
        dut.fldcw(cw);
        for (int i = 0; i < 600; ++i) {
            fp80_t x = rng.rand_fp80(-150, 150);
            if (i % 20 == 0) x = rng.rand_fp80(-1080, -1010); // double subnormals
            dut.fld80(x);
            uint32_t g32 = dut.fstp32();
            uint32_t r32 = host_x87_fstp32(x, cw);
            dut.vec_count++;
            if (g32 != r32 && !(((g32 & 0x7F800000) == 0x7F800000) && ((r32 & 0x7F800000) == 0x7F800000))) {
                if (dut.fail_count < 20) std::fprintf(stderr, "FSTP32 FAIL rc=%d got=%08x ref=%08x\n", rci, g32, r32);
                dut.fail_count++;
            }
            dut.fld80(x);
            uint64_t g64 = dut.fstp64();
            uint64_t r64 = host_x87_fstp64(x, cw);
            dut.vec_count++;
            if (g64 != r64 && !(((g64 & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((r64 & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL))) {
                if (dut.fail_count < 20) std::fprintf(stderr, "FSTP64 FAIL rc=%d got=%016llx ref=%016llx\n", rci, (unsigned long long)g64, (unsigned long long)r64);
                dut.fail_count++;
            }
            // FRNDINT
            fp80_t rx = rng.rand_fp80(-3, 65);
            dut.fld80(rx);
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xFC; dut.exec_cmd();
            fp80_t gr = dut.fstp80();
            fp80_t rr = host_x87_frndint(rx, cw);
            dut.vec_count++;
            if (!eq_fp80(gr, rr)) {
                if (dut.fail_count < 20) std::fprintf(stderr, "FRNDINT FAIL rc=%d\n", rci);
                dut.fail_count++;
            }
            // FSCALE
            fp80_t sc = ld_to_fp80(static_cast<long double>((static_cast<int>(rng.next() % 41) - 20)) + 0.75L);
            dut.fld80(sc); dut.fld80(x);
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xFD; dut.exec_cmd();
            fp80_t gs = dut.fstp80();
            (void)dut.fstp80();
            fp80_t rs = host_x87_fscale(x, sc, cw);
            dut.vec_count++;
            if (!eq_fp80(gs, rs)) {
                if (dut.fail_count < 20) std::fprintf(stderr, "FSCALE FAIL rc=%d\n", rci);
                dut.fail_count++;
            }
        }
        // All 7 FLD constants against host x87
        for (int c = 0; c < 7; ++c) {
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = static_cast<uint8_t>(0xE8 + c);
            dut.exec_cmd();
            fp80_t gc = dut.fstp80();
            fp80_t rc_host{};
            uint16_t old_cw = 0;
            asm volatile("fnstcw %0; fnclex; fldcw %1" : "=m"(old_cw) : "m"(cw));
            switch (c) {
                case 0: asm volatile("fld1; fstpt %0"   : "=m"(rc_host) :: "st"); break;
                case 1: asm volatile("fldl2t; fstpt %0" : "=m"(rc_host) :: "st"); break;
                case 2: asm volatile("fldl2e; fstpt %0" : "=m"(rc_host) :: "st"); break;
                case 3: asm volatile("fldpi; fstpt %0"  : "=m"(rc_host) :: "st"); break;
                case 4: asm volatile("fldlg2; fstpt %0" : "=m"(rc_host) :: "st"); break;
                case 5: asm volatile("fldln2; fstpt %0" : "=m"(rc_host) :: "st"); break;
                case 6: asm volatile("fldz; fstpt %0"   : "=m"(rc_host) :: "st"); break;
            }
            asm volatile("fldcw %0" :: "m"(old_cw));
            dut.vec_count++;
            if (!eq_fp80(gc, rc_host)) {
                std::fprintf(stderr, "FLD CONST %d rc=%d FAIL got=%04x:%016llx ref=%04x:%016llx\n",
                    c, rci, gc.exp_sign, (unsigned long long)gc.sig, rc_host.exp_sign, (unsigned long long)rc_host.sig);
                dut.fail_count++;
            }
        }
    }

    // FXTRACT check
    dut.fninit();
    for (int i = 0; i < 200; ++i) {
        fp80_t v = rng.rand_fp80(-500, 500);
        dut.fld80(v);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF4; dut.exec_cmd();
        fp80_t got_sig = dut.fstp80();
        fp80_t got_exp = dut.fstp80();
        fp80_t ref_sig = {v.sig, static_cast<uint16_t>((v.exp_sign & 0x8000) | 0x3FFF)};
        fp80_t ref_exp = ld_to_fp80(static_cast<long double>(static_cast<int>(v.exp_sign & 0x7FFF) - 16383));
        dut.vec_count++;
        if (!eq_fp80(got_sig, ref_sig) || !eq_fp80(got_exp, ref_exp)) {
            std::fprintf(stderr, "FXTRACT FAIL\n"); dut.fail_count++; break;
        }
    }

    // 4. Compares: FCOM / FUCOM / FTST / FXAM
    std::printf("[4/8] Testing FCOM/FUCOM/FTST/FXAM...\n");
    dut.fninit();
    for (size_t i = 0; i < edge_vals.size(); ++i) {
        for (size_t j = 0; j < edge_vals.size(); ++j) {
            dut.fnclex();
            dut.fld80(edge_vals[j]);
            dut.fld80(edge_vals[i]);
            dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xD1; // FCOM ST(1)
            dut.exec_cmd();
            uint16_t gsw = dut.fnstsw_ax();
            (void)dut.fstp80(); (void)dut.fstp80();

            uint16_t rsw = 0, old_cw = 0, cw = 0x037F;
            asm volatile("fnstcw %0; fnclex; fldcw %1" : "=m"(old_cw) : "m"(cw));
            asm volatile("fldt %2; fldt %1; fcom %%st(1); fnstsw %0; fstp %%st(0); fstp %%st(0)"
                         : "=m"(rsw) : "m"(edge_vals[i]), "m"(edge_vals[j]) : "st");
            asm volatile("fnclex; fldcw %0" :: "m"(old_cw));

            uint16_t cc_mask = 0x4500; // C3, C2, C0
            dut.vec_count++;
            if ((gsw & cc_mask) != (rsw & cc_mask) || ((gsw & 1) != (rsw & 1))) {
                if (dut.fail_count < 20)
                    std::fprintf(stderr, "FCOM FAIL i=%zu j=%zu gsw=%04x rsw=%04x\n", i, j, gsw, rsw);
                dut.fail_count++;
            }
        }
        // FXAM
        dut.fld80(edge_vals[i]);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xE5; dut.exec_cmd();
        uint16_t gx = dut.fnstsw_ax();
        (void)dut.fstp80();
        uint16_t rx = 0;
        asm volatile("fldt %1; fxam; fnstsw %0; fstp %%st(0)" : "=m"(rx) : "m"(edge_vals[i]) : "st");
        dut.vec_count++;
        if ((gx & 0x4700) != (rx & 0x4700)) {
            if (dut.fail_count < 20)
                std::fprintf(stderr, "FXAM FAIL i=%zu gx=%04x rx=%04x\n", i, gx, rx);
            dut.fail_count++;
        }
    }

    // 5. Transcendentals (< 1.5 ulp): FSIN, FCOS, FSINCOS, FPTAN, FPATAN, F2XM1, FYL2X, FYL2XP1
    std::printf("[5/8] Testing transcendentals (FSIN/FCOS/FSINCOS/FPTAN/FPATAN/F2XM1/FYL2X/FYL2XP1, < 1.5 ulp)...\n");
    dut.fninit();
    double max_ulp[8] = {0};

    // Trig: 2,500 vectors across tiny, normal, near-pi/2, large angles up to 2^40
    for (int i = 0; i < 1200; ++i) {
        fp80_t x;
        if (i < 300)       x = rng.rand_fp80(-20, -1);
        else if (i < 700)  x = rng.rand_fp80(0, 6);
        else if (i < 1000) x = rng.rand_fp80(7, 25);
        else               x = rng.rand_fp80(26, 45);

        __float128 x_q = static_cast<__float128>(fp80_to_ld(x));
        __float128 ref_s = sinq(x_q);
        __float128 ref_c = cosq(x_q);

        // FSINCOS tests both sin and cos
        dut.fld80(x);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xFB; dut.exec_cmd();
        fp80_t got_c = dut.fstp80();
        fp80_t got_s = dut.fstp80();
        double us = ulp_dist_q(got_s, ref_s);
        double uc = ulp_dist_q(got_c, ref_c);
        max_ulp[0] = std::max(max_ulp[0], us);
        max_ulp[1] = std::max(max_ulp[1], uc);
        dut.vec_count += 2;
        if (us >= 1.5 || uc >= 1.5) {
            if (dut.fail_count < 20)
                std::fprintf(stderr, "FSINCOS ULP FAIL x=%Lg us=%.3f uc=%.3f\n", fp80_to_ld(x), us, uc);
            dut.fail_count++;
        }

        // FSIN / FCOS standalone on subset
        if (i < 300) {
            dut.fld80(x);
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xFE; dut.exec_cmd();
            fp80_t gs = dut.fstp80();
            dut.vec_count++;
            if (ulp_dist_q(gs, ref_s) >= 1.5) dut.fail_count++;

            dut.fld80(x);
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xFF; dut.exec_cmd();
            fp80_t gc = dut.fstp80();
            dut.vec_count++;
            if (ulp_dist_q(gc, ref_c) >= 1.5) dut.fail_count++;
        }

        // FPTAN on subset
        if (i < 500) {
            __float128 ref_t = tanq(x_q);
            dut.fld80(x);
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF2; dut.exec_cmd();
            fp80_t got_one = dut.fstp80();
            fp80_t got_t   = dut.fstp80();
            double ut = ulp_dist_q(got_t, ref_t);
            max_ulp[3] = std::max(max_ulp[3], ut);
            dut.vec_count++;
            if (!eq_fp80(got_one, ld_to_fp80(1.0L)) || ut >= 1.5) {
                if (dut.fail_count < 20)
                    std::fprintf(stderr, "FPTAN ULP FAIL x=%Lg ut=%.3f\n", fp80_to_ld(x), ut);
                dut.fail_count++;
            }
        }
    }
    // Check |x| >= 2^63 out-of-range sets C2=1 and preserves ST(0)
    {
        fp80_t big = ld_to_fp80(std::ldexpl(1.5L, 63));
        dut.fld80(big);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xFE; dut.exec_cmd();
        uint16_t sw = dut.fnstsw_ax();
        fp80_t kept = dut.fstp80();
        dut.vec_count++;
        if (((sw & 0x0400) == 0) || !eq_fp80(kept, big)) {
            std::fprintf(stderr, "FSIN OUT-OF-RANGE C2 FAIL sw=%04x\n", sw);
            dut.fail_count++;
        }
    }

    // FPATAN: 1,500 vectors
    for (int i = 0; i < 1500; ++i) {
        fp80_t y = rng.rand_fp80(-20, 20);
        fp80_t x = rng.rand_fp80(-20, 20);
        dut.fld80(y); dut.fld80(x);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF3; dut.exec_cmd();
        fp80_t got = dut.fstp80();
        __float128 ref = atan2q(static_cast<__float128>(fp80_to_ld(y)), static_cast<__float128>(fp80_to_ld(x)));
        double u = ulp_dist_q(got, ref);
        max_ulp[4] = std::max(max_ulp[4], u);
        dut.vec_count++;
        if (u >= 1.5) {
            if (dut.fail_count < 20) std::fprintf(stderr, "FPATAN ULP FAIL u=%.3f\n", u);
            dut.fail_count++;
        }
    }

    // F2XM1: 1,500 vectors in [-1, +1]
    for (int i = 0; i < 1500; ++i) {
        fp80_t x = rng.rand_fp80(-30, -1);
        dut.fld80(x);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF0; dut.exec_cmd();
        fp80_t got = dut.fstp80();
        __float128 ref = expm1q(static_cast<__float128>(fp80_to_ld(x)) * logq(static_cast<__float128>(2)));
        double u = ulp_dist_q(got, ref);
        max_ulp[5] = std::max(max_ulp[5], u);
        dut.vec_count++;
        if (u >= 1.5) {
            if (dut.fail_count < 20) std::fprintf(stderr, "F2XM1 ULP FAIL x=%Lg u=%.3f\n", fp80_to_ld(x), u);
            dut.fail_count++;
        }
    }

    // FYL2X & FYL2XP1: 2,500 vectors
    for (int i = 0; i < 1500; ++i) {
        fp80_t y = rng.rand_fp80(-10, 10);
        fp80_t x = rng.rand_fp80(-40, 40);
        x.exp_sign &= 0x7FFF; // positive
        if (i < 200) x = ld_to_fp80(1.0L + std::ldexpl(static_cast<long double>(static_cast<int>(rng.next() % 200) - 100), -12));
        dut.fld80(y); dut.fld80(x);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF1; dut.exec_cmd();
        fp80_t got = dut.fstp80();
        __float128 ref = static_cast<__float128>(fp80_to_ld(y)) * log2q(static_cast<__float128>(fp80_to_ld(x)));
        double u = ulp_dist_q(got, ref);
        max_ulp[6] = std::max(max_ulp[6], u);
        dut.vec_count++;
        if (u >= 1.5) {
            if (dut.fail_count < 20) std::fprintf(stderr, "FYL2X ULP FAIL x=%Lg u=%.3f\n", fp80_to_ld(x), u);
            dut.fail_count++;
        }
    }
    for (int i = 0; i < 1000; ++i) {
        fp80_t y = rng.rand_fp80(-10, 10);
        fp80_t x = rng.rand_fp80(-40, -2); // |x| <= 0.5
        dut.fld80(y); dut.fld80(x);
        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF9; dut.exec_cmd();
        fp80_t got = dut.fstp80();
        __float128 ref = static_cast<__float128>(fp80_to_ld(y)) * (log1pq(static_cast<__float128>(fp80_to_ld(x))) / logq(static_cast<__float128>(2)));
        double u = ulp_dist_q(got, ref);
        max_ulp[7] = std::max(max_ulp[7], u);
        dut.vec_count++;
        if (u >= 1.5) {
            if (dut.fail_count < 20) std::fprintf(stderr, "FYL2XP1 ULP FAIL x=%Lg u=%.3f\n", fp80_to_ld(x), u);
            dut.fail_count++;
        }
    }
    std::printf("      Max ULP: sin=%.3f cos=%.3f tan=%.3f atan=%.3f f2xm1=%.3f fyl2x=%.3f fyl2xp1=%.3f\n",
                max_ulp[0], max_ulp[1], max_ulp[3], max_ulp[4], max_ulp[5], max_ulp[6], max_ulp[7]);

    // 6. FPREM / FPREM1 + FBLD / FBSTP (18-digit packed BCD)
    std::printf("[6/8] Testing FPREM/FPREM1 & 18-digit packed BCD FBLD/FBSTP...\n");
    dut.fninit();
    for (int i = 0; i < 1500; ++i) {
        fp80_t a = rng.rand_fp80(-20, 40);
        fp80_t b = rng.rand_fp80(-20, 20);
        if (i % 10 == 0) { // exact half-multiple tie test for FPREM1
            b = ld_to_fp80(2.0L);
            a = ld_to_fp80(static_cast<long double>((i % 20) - 10) + 1.0L);
        }
        for (int ieee1 = 0; ieee1 < 2; ++ieee1) {
            dut.fld80(b); dut.fld80(a);
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = ieee1 ? 0xF5 : 0xF8;
            dut.exec_cmd();
            uint16_t gsw = dut.fnstsw_ax();
            fp80_t got = dut.fstp80();
            (void)dut.fstp80();
            uint16_t rsw = 0;
            fp80_t ref = host_x87_fprem(a, b, ieee1 != 0, &rsw);
            dut.vec_count++;
            if (((rsw & 0x0400) == 0) && ((gsw & 0x0400) == 0)) {
                if (!eq_fp80(got, ref) || ((gsw & 0x4700) != (rsw & 0x4700))) {
                    if (dut.fail_count < 20)
                        std::fprintf(stderr, "FPREM%d FAIL gsw=%04x rsw=%04x got=%04x:%016llx ref=%04x:%016llx\n",
                            ieee1, gsw, rsw, got.exp_sign, (unsigned long long)got.sig, ref.exp_sign, (unsigned long long)ref.sig);
                    dut.fail_count++;
                }
            }
        }
    }

    // FBLD / FBSTP round-trip (2,000 vectors)
    dut.fninit();
    for (int i = 0; i < 2000; ++i) {
        uint64_t val = (i == 0) ? 0ULL :
                       (i == 1) ? 999999999999999999ULL :
                       (i == 2) ? 123456789012345678ULL :
                                  (rng.next() % 1000000000000000000ULL);
        uint8_t sgn = (i & 1) ? 0x80 : 0x00;
        uint64_t bcd_lo = 0;
        uint16_t bcd_hi = static_cast<uint16_t>(sgn) << 8;
        uint64_t tmp = val;
        for (int d = 0; d < 18; ++d) {
            uint64_t dig = tmp % 10;
            tmp /= 10;
            if (d < 16) bcd_lo |= dig << (4 * d);
            else        bcd_hi |= static_cast<uint16_t>(dig << (4 * (d - 16)));
        }
        // FBLD
        dut.clear_cmd();
        dut.top->cmd_esc_op       = 7; // DF /4
        dut.top->cmd_modrm        = 0x20;
        dut.top->cmd_has_mem      = 1;
        dut.top->cmd_mem_sz       = 3;
        dut.top->cmd_mem_rdata_lo = bcd_lo;
        dut.top->cmd_mem_rdata_hi = bcd_hi;
        dut.exec_cmd();
        // FBSTP
        dut.clear_cmd();
        dut.top->cmd_esc_op  = 7; // DF /6
        dut.top->cmd_modrm   = 0x30;
        dut.top->cmd_has_mem = 1;
        dut.top->cmd_mem_sz  = 3;
        dut.exec_cmd();
        dut.vec_count++;
        if (dut.top->rsp_wb_wdata_lo != bcd_lo || dut.top->rsp_wb_wdata_hi != bcd_hi) {
            if (dut.fail_count < 20)
                std::fprintf(stderr, "BCD FAIL in=%04x:%016llx got=%04x:%016llx\n",
                    bcd_hi, (unsigned long long)bcd_lo, dut.top->rsp_wb_wdata_hi, (unsigned long long)dut.top->rsp_wb_wdata_lo);
            dut.fail_count++;
        }
    }

    // 7. 0-Cycle FXCH Shuffling + FSAVE/FRSTOR (16/32b x Real/Prot) + CR0/Exceptions
    std::printf("[7/8] Testing 0-cycle FXCH + FSAVE/FRSTOR (all 4 modes) + CR0/MF/FERR#/IGNNE# semantics...\n");
    for (int m32 = 0; m32 < 2; ++m32) {
        for (int prot = 0; prot < 2; ++prot) {
            dut.fninit();
            dut.fldcw(0x027F);
            fp80_t vals[8];
            for (int i = 0; i < 8; ++i) {
                vals[i] = rng.rand_fp80(-50, 50);
                dut.fld80(vals[i]);
            }
            // Expected stack order before FXCH: ST(0)=vals[7], ..., ST(7)=vals[0]
            fp80_t exp_st[8];
            for (int i = 0; i < 8; ++i) exp_st[i] = vals[7 - i];
            // Shuffle heavily with all 3 FXCH encodings (D9/DD/DF C8..CF)
            for (int k = 0; k < 40; ++k) {
                int idx = 1 + (k % 7);
                uint8_t esc = (k % 3 == 0) ? 1 : ((k % 3 == 1) ? 5 : 7);
                dut.fxch(idx, esc);
                std::swap(exp_st[0], exp_st[idx]);
            }
            // Issue FNSAVE and stream out env_rdata
            dut.clear_cmd();
            dut.top->cmd_esc_op = 5; // DD /6 FNSAVE
            dut.top->cmd_modrm  = 0x30;
            dut.top->cmd_has_mem = 1;
            dut.top->cmd_env_mode_32 = m32;
            dut.top->cmd_env_prot_mode = prot;
            dut.exec_cmd();

            int nwords = m32 ? 27 : 24;
            std::vector<uint32_t> saved(nwords);
            for (int w = 0; w < nwords; ++w) {
                saved[w] = dut.env_read(static_cast<uint8_t>(w), m32 != 0, prot != 0);
            }
            // After reading last word of FNSAVE, FPU must have re-initialized (FCW=037F)
            if (dut.fnstcw() != 0x037F) {
                std::fprintf(stderr, "FNSAVE POST-INIT FAIL m32=%d prot=%d cw=%04x\n", m32, prot, dut.fnstcw());
                dut.fail_count++;
            }
            // Stream back via FRSTOR
            for (int w = 0; w < nwords; ++w) {
                dut.env_write(static_cast<uint8_t>(w), saved[w], m32 != 0, prot != 0);
            }
            dut.clear_cmd(); dut.top->cmd_esc_op = 5; dut.top->cmd_modrm = 0x20; dut.top->cmd_has_mem = 1;
            dut.exec_cmd();

            dut.vec_count++;
            if (dut.fnstcw() != 0x027F) {
                std::fprintf(stderr, "FRSTOR FCW FAIL m32=%d prot=%d cw=%04x\n", m32, prot, dut.fnstcw());
                dut.fail_count++;
            }
            for (int i = 0; i < 8; ++i) {
                fp80_t got = dut.fstp80();
                dut.vec_count++;
                if (!eq_fp80(got, exp_st[i])) {
                    std::fprintf(stderr, "FSAVE/FRSTOR ST(%d) FAIL m32=%d prot=%d got=%04x:%016llx exp=%04x:%016llx\n",
                        i, m32, prot, got.exp_sign, (unsigned long long)got.sig,
                        exp_st[i].exp_sign, (unsigned long long)exp_st[i].sig);
                    dut.fail_count++;
                }
            }

            // Regression 1: FXCH rename preservation across FNSTENV + FLDENV (header-only)
            // and across FRSTOR without an intervening FNSAVE/FNINIT.
            dut.fninit();
            dut.fldcw(0x007F); // PC=24
            for (int i = 0; i < 6; ++i) dut.fld80(vals[i]); // TOP=2, 6 live regs + 2 empty
            fp80_t live_st[6];
            for (int i = 0; i < 6; ++i) live_st[i] = vals[5 - i];
            const int swaps[5] = {1, 4, 2, 5, 3};
            for (int s = 0; s < 5; ++s) {
                dut.fxch(swaps[s], (s & 1) ? 5 : 1);
                std::swap(live_st[0], live_st[swaps[s]]);
            }
            // Save environment via FNSTENV (D9 /6), mask exceptions in FCW, reload via FLDENV (D9 /4)
            dut.clear_cmd();
            dut.top->cmd_esc_op = 1; // D9 /6 FNSTENV
            dut.top->cmd_modrm  = 0x30;
            dut.top->cmd_has_mem = 1;
            dut.top->cmd_env_mode_32 = m32;
            dut.top->cmd_env_prot_mode = prot;
            dut.exec_cmd();
            int nhdr = m32 ? 7 : 4;
            std::vector<uint32_t> hdr(nhdr);
            for (int w = 0; w < nhdr; ++w) {
                hdr[w] = dut.env_read(static_cast<uint8_t>(w), m32 != 0, prot != 0);
            }
            uint32_t orig_ftw = m32 ? (hdr[2] & 0xFFFFu) : (hdr[1] & 0xFFFFu);
            hdr[0] |= 0x003Fu;
            for (int w = 0; w < nhdr; ++w) {
                dut.env_write(static_cast<uint8_t>(w), hdr[w], m32 != 0, prot != 0);
            }
            dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0x20; dut.top->cmd_has_mem = 1;
            dut.exec_cmd();
            uint32_t post_ftw = dut.env_read(m32 ? 2 : 1, m32 != 0, prot != 0) & 0xFFFFu;
            dut.vec_count++;
            if (post_ftw != orig_ftw || ((dut.fnstsw_ax() >> 11) & 7) != 2) {
                std::fprintf(stderr, "FLDENV AFTER FXCH FTW/TOP FAIL m32=%d prot=%d ftw=%04x/%04x sw=%04x\n",
                             m32, prot, post_ftw, orig_ftw, dut.fnstsw_ax());
                dut.fail_count++;
            }
            // Verify all 6 FXCH-renamed live registers survived FLDENV intact
            for (int i = 0; i < 6; ++i) {
                fp80_t got = dut.fstp80();
                dut.vec_count++;
                if (!eq_fp80(got, live_st[i])) {
                    std::fprintf(stderr, "FLDENV AFTER FXCH ST(%d) FAIL m32=%d prot=%d got=%04x:%016llx exp=%04x:%016llx\n",
                                 i, m32, prot, got.exp_sign, (unsigned long long)got.sig,
                                 live_st[i].exp_sign, (unsigned long long)live_st[i].sig);
                    dut.fail_count++;
                }
            }
            // Now test FRSTOR directly while rename_q is non-identity (without intervening FNINIT/FNSAVE)
            for (int w = 0; w < nwords; ++w) {
                dut.env_write(static_cast<uint8_t>(w), saved[w], m32 != 0, prot != 0);
            }
            dut.clear_cmd(); dut.top->cmd_esc_op = 5; dut.top->cmd_modrm = 0x20; dut.top->cmd_has_mem = 1;
            dut.exec_cmd();
            for (int i = 0; i < 8; ++i) {
                fp80_t got = dut.fstp80();
                dut.vec_count++;
                if (!eq_fp80(got, exp_st[i])) {
                    std::fprintf(stderr, "FRSTOR NON-IDENTITY RENAME ST(%d) FAIL m32=%d prot=%d\n", i, m32, prot);
                    dut.fail_count++;
                }
            }
        }
    }

    // Regression 2: Overlapped FDIV/FSQRT writeback collision sweep across all cycle offsets 0..42
    // and precision modes (PC=24, PC=53, PC=64) against overlapped FLD, FMUL, FADD, FXCH, and FFREE.
    {
        const uint16_t pcs[3] = {0x007F, 0x027F, 0x037F};
        const fp80_t v_num = ld_to_fp80(355.0L);
        const fp80_t v_den = ld_to_fp80(113.0L);
        const fp80_t v_c   = ld_to_fp80(6.25L);
        const fp80_t v_d   = ld_to_fp80(2.5L);
        for (uint16_t cw : pcs) {
            fp80_t ref_q   = host_x87_binop(4, v_num, v_den, cw);
            fp80_t ref_mul = host_x87_binop(3, v_c, v_d, cw);
            fp80_t ref_add = host_x87_binop(0, v_c, v_d, cw);
            for (int delay = 0; delay <= 42; ++delay) {
                for (int mode = 0; mode < 4; ++mode) {
                    dut.fninit();
                    dut.fldcw(cw);
                    dut.fld80(v_d);   // ST(3)
                    dut.fld80(v_c);   // ST(2)
                    dut.fld80(v_den); // ST(1)
                    dut.fld80(v_num); // ST(0)
                    // Launch FDIV ST(0), ST(1) in background, then FXCH ST(2) -> quotient targets ST(2)
                    dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xF1;
                    dut.launch_cmd();
                    dut.fxch(2);
                    for (int t = 0; t < delay; ++t) dut.tick();

                    if (mode == 0) {
                        // Overlapped FLD32 (push onto stack right across div_wb_now)
                        dut.fld32(0x41200000u); // 10.0f -> new ST(0), v_c->ST(1), v_den->ST(2), q->ST(3), v_d->ST(4)
                        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.exec_cmd();
                        fp80_t g0 = dut.fstp80();
                        fp80_t g1 = dut.fstp80();
                        fp80_t g2 = dut.fstp80();
                        fp80_t g3 = dut.fstp80();
                        fp80_t g4 = dut.fstp80();
                        dut.vec_count++;
                        if (!eq_fp80(g0, ld_to_fp80(10.0L)) || !eq_fp80(g1, v_c) ||
                            !eq_fp80(g2, v_den) || !eq_fp80(g3, ref_q) || !eq_fp80(g4, v_d) ||
                            (dut.env_read(2, true, true) & 0xFFFFu) != 0xFFFFu) {
                            std::fprintf(stderr, "OVL FDIV+FLD COLLISION FAIL cw=%04x delay=%d\n", cw, delay);
                            dut.fail_count++;
                        }
                    } else if (mode == 1) {
                        // Overlapped FMUL ST(0), ST(3)
                        dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xCB;
                        dut.exec_cmd();
                        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.exec_cmd();
                        fp80_t g0 = dut.fstp80();
                        fp80_t g1 = dut.fstp80();
                        fp80_t g2 = dut.fstp80();
                        fp80_t g3 = dut.fstp80();
                        dut.vec_count++;
                        if (!eq_fp80(g0, ref_mul) || !eq_fp80(g1, v_den) ||
                            !eq_fp80(g2, ref_q) || !eq_fp80(g3, v_d)) {
                            std::fprintf(stderr, "OVL FDIV+FMUL COLLISION FAIL cw=%04x delay=%d\n", cw, delay);
                            dut.fail_count++;
                        }
                    } else if (mode == 2) {
                        // Overlapped FADD ST(0), ST(3)
                        dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xC3;
                        dut.exec_cmd();
                        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.exec_cmd();
                        fp80_t g0 = dut.fstp80();
                        fp80_t g1 = dut.fstp80();
                        fp80_t g2 = dut.fstp80();
                        fp80_t g3 = dut.fstp80();
                        dut.vec_count++;
                        if (!eq_fp80(g0, ref_add) || !eq_fp80(g1, v_den) ||
                            !eq_fp80(g2, ref_q) || !eq_fp80(g3, v_d)) {
                            std::fprintf(stderr, "OVL FDIV+FADD COLLISION FAIL cw=%04x delay=%d\n", cw, delay);
                            dut.fail_count++;
                        }
                    } else {
                        // Overlapped fast FXCH ST(3) + FFREE ST(0)
                        dut.fxch(3);
                        dut.clear_cmd(); dut.top->cmd_esc_op = 5; dut.top->cmd_modrm = 0xC0; // FFREE ST(0)
                        dut.exec_cmd();
                        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.exec_cmd();
                        // Increment TOP past freed ST(0) via FINCSTP (D9 F7)
                        dut.clear_cmd(); dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xF7;
                        dut.exec_cmd();
                        fp80_t g1 = dut.fstp80();
                        fp80_t g2 = dut.fstp80();
                        fp80_t g3 = dut.fstp80();
                        dut.vec_count++;
                        if (!eq_fp80(g1, v_den) || !eq_fp80(g2, ref_q) || !eq_fp80(g3, v_c) ||
                            (dut.env_read(2, true, true) & 0xFFFFu) != 0xFFFFu) {
                            std::fprintf(stderr, "OVL FDIV+FXCH+FFREE COLLISION FAIL cw=%04x delay=%d\n", cw, delay);
                            dut.fail_count++;
                        }
                    }
                }
            }
        }
    }

    // Regression 3: FSTP ST(1)..ST(7) (DD D9..DF and DF D1..DF) must mark popped ST(0) TAG_EMPTY
    // so subsequent pushes across all 8 stack slots never trigger a false stack overflow.
    {
        for (int enc = 0; enc < 2; ++enc) {
            uint8_t esc = (enc == 0) ? 5 : 7; // DD D8+i vs DF D0+i alias
            uint8_t base_modrm = (enc == 0) ? 0xD8 : 0xD0;
            for (int target = 1; target <= 7; ++target) {
                dut.fninit();
                for (int k = 0; k <= target; ++k) {
                    dut.fld80(ld_to_fp80(static_cast<long double>(100 + k)));
                }
                // Top of stack holds (100 + target); FSTP ST(target) overwrites deepest live reg and pops ST(0)
                dut.clear_cmd();
                dut.top->cmd_esc_op = esc;
                dut.top->cmd_modrm  = static_cast<uint8_t>(base_modrm + target);
                dut.exec_cmd();
                // Drain remaining `target` live entries -> stack must now be 100% empty (FTW=0xFFFF)
                fp80_t deepest{};
                for (int k = 0; k < target; ++k) {
                    deepest = dut.fstp80();
                }
                uint32_t ftw_after = dut.env_read(2, true, true) & 0xFFFFu;
                dut.vec_count++;
                if (!eq_fp80(deepest, ld_to_fp80(static_cast<long double>(100 + target))) || ftw_after != 0xFFFFu) {
                    std::fprintf(stderr, "FSTP ST(%d) ZOMBIE TAG FAIL enc=%d ftw=%04x\n", target, enc, ftw_after);
                    dut.fail_count++;
                }
                // Push 8 fresh values onto the drained stack -> zero stack-overflow IE/SF flags allowed!
                dut.fnclex();
                for (int k = 0; k < 8; ++k) {
                    dut.fld80(ld_to_fp80(static_cast<long double>(k + 1)));
                }
                uint16_t sw_full = dut.fnstsw_ax();
                dut.vec_count++;
                if ((sw_full & 0x0041u) != 0) {
                    std::fprintf(stderr, "FSTP ST(%d) FALSE STACK OVERFLOW FAIL enc=%d sw=%04x\n", target, enc, sw_full);
                    dut.fail_count++;
                }
                for (int k = 0; k < 8; ++k) (void)dut.fstp80();
            }
        }
    }

    // CR0 & unmasked exception / FERR# / IGNNE# checks
    {
        dut.fninit();
        // CR0.EM=1 on x87 -> #NM; on MMX -> #UD
        dut.clear_cmd(); dut.top->cmd_cr0_em = 1; dut.top->cmd_esc_op = 1; dut.top->cmd_modrm = 0xE8;
        dut.exec_cmd();
        dut.vec_count++;
        if (!dut.top->rsp_fault_nm) { std::fprintf(stderr, "CR0.EM x87 #NM FAIL\n"); dut.fail_count++; }

        dut.clear_cmd(); dut.top->cmd_cr0_em = 1; dut.top->cmd_is_mmx = 1; dut.top->cmd_mmx_op = 0x77;
        dut.exec_cmd();
        dut.vec_count++;
        if (!dut.top->rsp_fault_ud) { std::fprintf(stderr, "CR0.EM MMX #UD FAIL\n"); dut.fail_count++; }

        dut.clear_cmd(); dut.top->cmd_cr0_ts = 1; dut.top->cmd_is_mmx = 1; dut.top->cmd_mmx_op = 0x77;
        dut.exec_cmd();
        dut.vec_count++;
        if (!dut.top->rsp_fault_nm) { std::fprintf(stderr, "CR0.TS MMX #NM FAIL\n"); dut.fail_count++; }

        // Unmasked ZE: unmask bit 2 (CW=0x037B), divide 1/0 -> FERR# low, FWAIT with NE=1 -> #MF
        dut.fldcw(0x037B);
        dut.fld80(ld_to_fp80(0.0L));
        dut.fld80(ld_to_fp80(1.0L));
        dut.clear_cmd(); dut.top->cmd_esc_op = 0; dut.top->cmd_modrm = 0xF1; dut.exec_cmd();
        dut.top->eval();
        dut.vec_count++;
        if (dut.top->rsp_ferr_n != 0) { std::fprintf(stderr, "FERR# NOT ASSERTED ON UNMASKED ZE!\n"); dut.fail_count++; }

        // FWAIT with NE=1 -> #MF
        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.top->cmd_cr0_ne = 1; dut.exec_cmd();
        dut.vec_count++;
        if (!dut.top->rsp_fault_mf) { std::fprintf(stderr, "FWAIT NE=1 #MF FAIL!\n"); dut.fail_count++; }

        // FWAIT with NE=0, IGNNE#=1 -> fwait_stall; with IGNNE#=0 -> completes!
        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.top->cmd_cr0_ne = 0; dut.top->cmd_ignne_n = 1;
        dut.top->cmd_valid = 1; dut.top->eval();
        dut.vec_count++;
        if (!dut.top->rsp_fwait_stall) { std::fprintf(stderr, "FWAIT NE=0 IGNNE#=1 STALL FAIL!\n"); dut.fail_count++; }
        dut.clear_cmd(); dut.top->cmd_is_fwait = 1; dut.top->cmd_cr0_ne = 0; dut.top->cmd_ignne_n = 0;
        dut.exec_cmd();
        dut.vec_count++;
        if (!dut.top->rsp_wb_valid) { std::fprintf(stderr, "FWAIT NE=0 IGNNE#=0 COMPLETE FAIL!\n"); dut.fail_count++; }
        dut.fnclex();
        dut.top->eval();
        if (dut.top->rsp_ferr_n != 1) { std::fprintf(stderr, "FNCLEX DID NOT CLEAR FERR#!\n"); dut.fail_count++; }
    }

    // 8. All 57 P55C MMX Instructions + EMMS + x87 Aliasing (50,000+ vectors)
    std::printf("[8/8] Testing all 57 P55C MMX instructions + EMMS + x87 aliasing (50,000+ vectors)...\n");
    dut.fninit();

    // Verify x87 aliasing: MMX write sets [79:64]=0xFFFF, TOP=0, FTW=0x0000; EMMS sets FTW=0xFFFF
    dut.fld80(ld_to_fp80(3.14L));
    dut.mmx_movq_load(3, 0x0123456789ABCDEFULL);
    uint16_t sw_mmx = dut.fnstsw_ax();
    uint32_t env_ftw = dut.env_read(2, true, true) & 0xFFFF;
    uint32_t st3_lo  = dut.env_read(7 + 7, true, true); // ST(3) is word 14..16: word14[31:16]=lo16, word15=[47:16], word16=[79:48]
    uint32_t st3_hi  = dut.env_read(16, true, true);
    dut.vec_count += 3;
    if (((sw_mmx >> 11) & 7) != 0 || env_ftw != 0x0000 || (st3_hi >> 16) != 0xFFFF) {
        std::fprintf(stderr, "MMX ALIASING FAIL top=%d ftw=%04x exp=%04x\n", (sw_mmx >> 11) & 7, env_ftw, st3_hi >> 16);
        dut.fail_count++;
    }
    (void)st3_lo;
    dut.emms();
    uint32_t ftw_emms = dut.env_read(2, true, true) & 0xFFFF;
    dut.vec_count++;
    if (ftw_emms != 0xFFFF) { std::fprintf(stderr, "EMMS FTW FAIL ftw=%04x\n", ftw_emms); dut.fail_count++; }

    // MOVD GPR/mem <-> MM + MOVQ reg <-> reg
    for (int i = 0; i < 500; ++i) {
        uint32_t v32 = static_cast<uint32_t>(rng.next());
        int mm = i & 7;
        // MOVD mm, r32 (0F 6E, has_mem=0)
        dut.clear_cmd();
        dut.top->cmd_is_mmx    = 1;
        dut.top->cmd_mmx_op    = 0x6E;
        dut.top->cmd_modrm     = static_cast<uint8_t>(0xC0 | (mm << 3));
        dut.top->cmd_gpr_rdata = v32;
        dut.exec_cmd();
        // Read back via MOVQ store -> upper 32 bits must be 0
        uint64_t q = dut.mmx_movq_store(mm);
        // Read back via MOVD r32, mm (0F 7E, has_mem=0)
        dut.clear_cmd();
        dut.top->cmd_is_mmx = 1;
        dut.top->cmd_mmx_op = 0x7E;
        dut.top->cmd_modrm  = static_cast<uint8_t>(0xC0 | (mm << 3));
        dut.exec_cmd();
        uint32_t g32 = dut.top->rsp_wb_gpr_wdata;
        dut.vec_count += 2;
        if (q != static_cast<uint64_t>(v32) || g32 != v32 || !dut.top->rsp_wb_gpr_we) {
            std::fprintf(stderr, "MOVD GPR FAIL v32=%08x q=%016llx g32=%08x\n", v32, (unsigned long long)q, g32);
            dut.fail_count++;
            break;
        }
    }

    // All 44 binary ALU/Pack/Unpack/Shift-reg/Mul MMX opcodes x 1,000 random/edge vectors = 44,000 vectors
    const uint8_t bin_mmx_ops[] = {
        0xFC, 0xFD, 0xFE, 0xEC, 0xED, 0xDC, 0xDD,
        0xF8, 0xF9, 0xFA, 0xE8, 0xE9, 0xD8, 0xD9,
        0xD5, 0xE5, 0xF5,
        0x74, 0x75, 0x76, 0x64, 0x65, 0x66,
        0xDB, 0xDF, 0xEB, 0xEF,
        0xF1, 0xF2, 0xF3, 0xD1, 0xD2, 0xD3, 0xE1, 0xE2,
        0x63, 0x67, 0x6B,
        0x60, 0x61, 0x62, 0x68, 0x69, 0x6A
    };
    const uint64_t mmx_edges[8] = {
        0x0000000000000000ULL, 0xFFFFFFFFFFFFFFFFULL,
        0x8000800080008000ULL, 0x7FFF7FFF7FFF7FFFULL,
        0x8080808080808080ULL, 0x7F7F7F7F7F7F7F7FULL,
        0x0000000000000007ULL, 0x000000000000003FULL
    };

    for (uint8_t op : bin_mmx_ops) {
        bool is_shift = (op == 0xF1 || op == 0xF2 || op == 0xF3 ||
                         op == 0xD1 || op == 0xD2 || op == 0xD3 ||
                         op == 0xE1 || op == 0xE2);
        for (int i = 0; i < 1000; ++i) {
            uint64_t d = (i < 8) ? mmx_edges[i] : rng.next();
            uint64_t s = (i < 8) ? mmx_edges[(i * 3 + 1) & 7] :
                         (is_shift ? ((i % 4 == 0) ? rng.next() : (rng.next() % 72)) : rng.next());
            int rd = i & 7;
            int rs = (i + 3) & 7;
            bool use_mem = (i & 1) != 0;
            dut.mmx_movq_load(rd, d);
            if (!use_mem) dut.mmx_movq_load(rs, s);
            dut.clear_cmd();
            dut.top->cmd_is_mmx       = 1;
            dut.top->cmd_mmx_op       = op;
            dut.top->cmd_has_mem      = use_mem ? 1 : 0;
            dut.top->cmd_mem_sz       = 2;
            dut.top->cmd_mem_rdata_lo = s;
            dut.top->cmd_modrm        = static_cast<uint8_t>((use_mem ? 0x00 : 0xC0) | (rd << 3) | rs);
            dut.exec_cmd();
            uint64_t got = dut.mmx_movq_store(rd);
            uint64_t ref = ref_mmx_op(op, 0, d, s, 0);
            dut.vec_count++;
            if (got != ref) {
                if (dut.fail_count < 20)
                    std::fprintf(stderr, "MMX OP %02X FAIL d=%016llx s=%016llx got=%016llx ref=%016llx\n",
                        op, (unsigned long long)d, (unsigned long long)s,
                        (unsigned long long)got, (unsigned long long)ref);
                dut.fail_count++;
            }
        }
    }

    // All 8 immediate shift forms (0F 71/72/73 /2,/4,/6) x 1,000 vectors = 8,000 vectors
    struct ImmShift { uint8_t op; uint8_t ext; };
    const ImmShift imm_shifts[8] = {
        {0x71, 2}, {0x71, 4}, {0x71, 6},
        {0x72, 2}, {0x72, 4}, {0x72, 6},
        {0x73, 2}, {0x73, 6}
    };
    for (auto sh : imm_shifts) {
        for (int i = 0; i < 1000; ++i) {
            uint64_t d = rng.next();
            uint8_t imm = (i < 70) ? static_cast<uint8_t>(i) : static_cast<uint8_t>(rng.next() & 0xFF);
            int rd = i & 7;
            dut.mmx_movq_load(rd, d);
            dut.clear_cmd();
            dut.top->cmd_is_mmx = 1;
            dut.top->cmd_mmx_op = sh.op;
            dut.top->cmd_modrm  = static_cast<uint8_t>(0xC0 | (sh.ext << 3) | rd);
            dut.top->cmd_imm8   = imm;
            dut.exec_cmd();
            uint64_t got = dut.mmx_movq_store(rd);
            uint64_t ref = ref_mmx_op(sh.op, sh.ext, d, 0, imm);
            dut.vec_count++;
            if (got != ref) {
                if (dut.fail_count < 20)
                    std::fprintf(stderr, "MMX SHIFT %02X/%d FAIL imm=%u d=%016llx got=%016llx ref=%016llx\n",
                        sh.op, sh.ext, imm, (unsigned long long)d, (unsigned long long)got, (unsigned long long)ref);
                dut.fail_count++;
            }
        }
    }

    std::printf("\n============================================================\n");
    std::printf("P1B FPU/MMX ORACLE RESULT: %llu vectors tested, %llu failures (%llu cycles)\n",
                (unsigned long long)dut.vec_count,
                (unsigned long long)dut.fail_count,
                (unsigned long long)dut.cycles);
    std::printf("============================================================\n");
    return (dut.fail_count == 0 && dut.vec_count >= 100000) ? 0 : 1;
}
