// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Self-checking Verilator visual testbench for Track P1E:
// Matrox Millennium MGA-2064W (10470-MS-0300) & TI TVP3026 (SLAS098B).

#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include "Vtb_matrox_wrap.h"
#include "verilated.h"

namespace {

constexpr uint32_t DDR3_ASCAL_LO   = 0x04000000u;
constexpr uint32_t DDR3_ASCAL_HI   = 0x040FFFFFu;
constexpr uint32_t DDR3_WRAM_BASE  = 0x04800000u;
constexpr uint32_t DDR3_WRAM_WORDS = 0x00100000u; // 8 MB / 8B
constexpr uint32_t DDR3_VBE_BASE   = 0x04908000u;
constexpr uint32_t DDR3_VBE_WORDS  = 0x00002000u; // 64 KB / 8B

constexpr uint16_t PCI_BDF_MATROX  = 0x0048u;
constexpr uint32_t BAR0_BASE       = 0xE0000000u;
constexpr uint32_t BAR1_BASE       = 0xE1000000u;
constexpr uint32_t ROM_BASE        = 0xE2000000u;

// Compact 8x8 -> doubled 8x16 crisp bitmap glyphs for ASCII 0x20..0x7E & box chars
static void get_glyph_8x16(uint8_t ch, uint8_t out[16]) {
    memset(out, 0, 16);
    static const struct { uint8_t c; uint8_t r[8]; } tbl[] = {
        {' ', {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
        {'!', {0x18,0x18,0x18,0x18,0x18,0x00,0x18,0x00}},
        {'-', {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00}},
        {'.', {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}},
        {'/', {0x06,0x0C,0x18,0x30,0x60,0xC0,0x80,0x00}},
        {':', {0x00,0x18,0x18,0x00,0x18,0x18,0x00,0x00}},
        {'+', {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00}},
        {'*', {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}},
        {'>', {0x30,0x18,0x0C,0x06,0x0C,0x18,0x30,0x00}},
        {'(', {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}},
        {')', {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00}},
        {'[', {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00}},
        {']', {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00}},
        {'_', {0x00,0x00,0x00,0x00,0x00,0x00,0xFF,0x00}},
        {'0', {0x3C,0x66,0x6E,0x76,0x66,0x66,0x3C,0x00}},
        {'1', {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}},
        {'2', {0x3C,0x66,0x06,0x1C,0x30,0x60,0x7E,0x00}},
        {'3', {0x3C,0x66,0x06,0x1C,0x06,0x66,0x3C,0x00}},
        {'4', {0x0C,0x1C,0x3C,0x6C,0x7E,0x0C,0x0C,0x00}},
        {'5', {0x7E,0x60,0x7C,0x06,0x06,0x66,0x3C,0x00}},
        {'6', {0x3C,0x60,0x7C,0x66,0x66,0x66,0x3C,0x00}},
        {'7', {0x7E,0x66,0x0C,0x18,0x18,0x18,0x18,0x00}},
        {'8', {0x3C,0x66,0x66,0x3C,0x66,0x66,0x3C,0x00}},
        {'9', {0x3C,0x66,0x66,0x3E,0x06,0x0C,0x38,0x00}},
        {'A', {0x18,0x3C,0x66,0x66,0x7E,0x66,0x66,0x00}},
        {'B', {0x7C,0x66,0x66,0x7C,0x66,0x66,0x7C,0x00}},
        {'C', {0x3C,0x66,0x60,0x60,0x60,0x66,0x3C,0x00}},
        {'D', {0x78,0x6C,0x66,0x66,0x66,0x6C,0x78,0x00}},
        {'E', {0x7E,0x60,0x60,0x78,0x60,0x60,0x7E,0x00}},
        {'F', {0x7E,0x60,0x60,0x78,0x60,0x60,0x60,0x00}},
        {'G', {0x3C,0x66,0x60,0x6E,0x66,0x66,0x3E,0x00}},
        {'H', {0x66,0x66,0x66,0x7E,0x66,0x66,0x66,0x00}},
        {'I', {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}},
        {'J', {0x1E,0x0C,0x0C,0x0C,0x6C,0x6C,0x38,0x00}},
        {'K', {0x66,0x6C,0x78,0x70,0x78,0x6C,0x66,0x00}},
        {'L', {0x60,0x60,0x60,0x60,0x60,0x60,0x7E,0x00}},
        {'M', {0x63,0x77,0x7F,0x6B,0x63,0x63,0x63,0x00}},
        {'N', {0x66,0x76,0x7E,0x7E,0x6E,0x66,0x66,0x00}},
        {'O', {0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}},
        {'P', {0x7C,0x66,0x66,0x7C,0x60,0x60,0x60,0x00}},
        {'Q', {0x3C,0x66,0x66,0x66,0x6A,0x6C,0x36,0x00}},
        {'R', {0x7C,0x66,0x66,0x7C,0x6C,0x66,0x66,0x00}},
        {'S', {0x3C,0x66,0x60,0x3C,0x06,0x66,0x3C,0x00}},
        {'T', {0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x00}},
        {'U', {0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}},
        {'V', {0x66,0x66,0x66,0x66,0x66,0x3C,0x18,0x00}},
        {'W', {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00}},
        {'X', {0x66,0x66,0x3C,0x18,0x3C,0x66,0x66,0x00}},
        {'Y', {0x66,0x66,0x66,0x3C,0x18,0x18,0x18,0x00}},
        {'Z', {0x7E,0x06,0x0C,0x18,0x30,0x60,0x7E,0x00}},
    };
    if (ch >= 'a' && ch <= 'z') ch = static_cast<uint8_t>(ch - 'a' + 'A');
    // Box drawing & block characters
    if (ch == 0xDB) { memset(out, 0xFF, 16); return; }
    if (ch == 0xB1) { for (int i = 0; i < 16; ++i) out[i] = (i & 1) ? 0x55 : 0xAA; return; }
    if (ch == 0xC4) { out[7] = 0xFF; out[8] = 0xFF; return; }
    if (ch == 0xB3) { for (int i = 0; i < 16; ++i) out[i] = 0x18; return; }
    if (ch == 0xDA) { out[7] = 0x1F; out[8] = 0x1F; for (int i = 9; i < 16; ++i) out[i] = 0x18; return; }
    if (ch == 0xBF) { out[7] = 0xF8; out[8] = 0xF8; for (int i = 9; i < 16; ++i) out[i] = 0x18; return; }
    if (ch == 0xC0) { for (int i = 0; i < 7; ++i) out[i] = 0x18; out[7] = 0x1F; out[8] = 0x1F; return; }
    if (ch == 0xD9) { for (int i = 0; i < 7; ++i) out[i] = 0x18; out[7] = 0xF8; out[8] = 0xF8; return; }

    for (const auto& e : tbl) {
        if (e.c == ch) {
            for (int r = 0; r < 8; ++r) {
                out[r * 2]     = e.r[r];
                out[r * 2 + 1] = e.r[r];
            }
            return;
        }
    }
}

struct Ddr3Channel {
    bool     wr_active = false;
    uint32_t wr_addr   = 0;
    int      wr_rem    = 0;

    bool     rd_active = false;
    uint32_t rd_addr   = 0;
    int      rd_rem    = 0;
    int      rd_lat    = 0;
};

struct FrameBuf {
    int width  = 0;
    int height = 0;
    std::vector<uint8_t> rgb; // 3 bytes per pixel (R, G, B)

    void clear(int w, int h) {
        width = w; height = h;
        rgb.assign(static_cast<size_t>(w) * h * 3, 0);
    }
    void set(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
        if (x < 0 || x >= width || y < 0 || y >= height) return;
        size_t idx = (static_cast<size_t>(y) * width + x) * 3;
        rgb[idx + 0] = r;
        rgb[idx + 1] = g;
        rgb[idx + 2] = b;
    }
    void get(int x, int y, uint8_t& r, uint8_t& g, uint8_t& b) const {
        if (x < 0 || x >= width || y < 0 || y >= height) { r = g = b = 0; return; }
        size_t idx = (static_cast<size_t>(y) * width + x) * 3;
        r = rgb[idx + 0]; g = rgb[idx + 1]; b = rgb[idx + 2];
    }
    bool save_ppm(const std::string& path) const {
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) return false;
        fprintf(f, "P6\n%d %d\n255\n", width, height);
        fwrite(rgb.data(), 1, rgb.size(), f);
        fclose(f);
        return true;
    }
};

class MatroxHarness {
public:
    Vtb_matrox_wrap dut;
    std::vector<uint64_t> wram;
    std::vector<uint64_t> vbe_rom;
    Ddr3Channel scan_ch, draw_ch;

    uint64_t cpu_cycles    = 0;
    uint64_t vga_phase_acc = 0;
    uint64_t blk_burst8_cnt = 0;
    uint64_t scan_burst_cnt = 0;
    int tests_pass = 0;
    int tests_fail = 0;

    MatroxHarness() : wram(DDR3_WRAM_WORDS, 0), vbe_rom(DDR3_VBE_WORDS, 0) {
        dut.clk_cpu = 0; dut.pci_ce = 0; dut.clk_vga = 0; dut.rst = 1;
        dut.vbe_download = 0; dut.vbe_index = 0; dut.vbe_wr = 0; dut.vbe_addr = 0; dut.vbe_dout = 0;
        dut.pci_valid = 0; dut.pci_space = 0; dut.pci_we = 0; dut.pci_bdf = 0;
        dut.pci_addr = 0; dut.pci_wdata = 0; dut.pci_be = 0;
        dut.isa_ior = 0; dut.isa_iow = 0; dut.isa_memr = 0; dut.isa_memw = 0;
        dut.isa_aen = 0; dut.isa_addr = 0; dut.isa_wdata = 0; dut.isa_be = 0;
        dut.scan_ready = 1; dut.scan_rvalid = 0; dut.scan_rdata = 0;
        dut.draw_ready = 1; dut.draw_rvalid = 0; dut.draw_rdata = 0;
        for (int i = 0; i < 16; ++i) step_cpu();
        dut.rst = 0;
        for (int i = 0; i < 8; ++i) step_cpu();
    }

    void check(bool cond, const char* msg) {
        if (cond) {
            tests_pass++;
        } else {
            tests_fail++;
            fprintf(stderr, "[FAIL] %s\n", msg);
        }
    }

    uint64_t ddr3_read_word(uint32_t addr) {
        if (addr >= DDR3_ASCAL_LO && addr <= DDR3_ASCAL_HI) {
            fprintf(stderr, "[FATAL] Forbidden ascal DDR3 read at word 0x%08x\n", addr);
            tests_fail++;
            return 0;
        }
        if (addr >= DDR3_WRAM_BASE && addr < DDR3_WRAM_BASE + DDR3_WRAM_WORDS) {
            return wram[addr - DDR3_WRAM_BASE];
        }
        if (addr >= DDR3_VBE_BASE && addr < DDR3_VBE_BASE + DDR3_VBE_WORDS) {
            return vbe_rom[addr - DDR3_VBE_BASE];
        }
        return 0;
    }

    void ddr3_write_word(uint32_t addr, uint64_t data, uint8_t be) {
        if (addr >= DDR3_ASCAL_LO && addr <= DDR3_ASCAL_HI) {
            fprintf(stderr, "[FATAL] Forbidden ascal DDR3 write at word 0x%08x\n", addr);
            tests_fail++;
            return;
        }
        uint64_t mask = 0;
        for (int b = 0; b < 8; ++b) {
            if (be & (1u << b)) mask |= (0xFFull << (b * 8));
        }
        if (addr >= DDR3_WRAM_BASE && addr < DDR3_WRAM_BASE + DDR3_WRAM_WORDS) {
            uint64_t& w = wram[addr - DDR3_WRAM_BASE];
            w = (w & ~mask) | (data & mask);
        } else if (addr >= DDR3_VBE_BASE && addr < DDR3_VBE_BASE + DDR3_VBE_WORDS) {
            uint64_t& w = vbe_rom[addr - DDR3_VBE_BASE];
            w = (w & ~mask) | (data & mask);
        }
    }

    void service_ddr3_edge(Ddr3Channel& ch, bool is_draw,
                           uint8_t valid, uint8_t we, uint32_t addr,
                           uint64_t wdata, uint8_t be, uint8_t bcnt,
                           uint8_t& ready_out, uint8_t& rvalid_out, uint64_t& rdata_out) {
        // Capture accepted request on rising edge BEFORE updating responses
        bool can_accept = !ch.rd_active;
        if (valid && can_accept) {
            if (we) {
                if (!ch.wr_active) {
                    int n = (bcnt == 0) ? 1 : bcnt;
                    if (is_draw && n == 8) blk_burst8_cnt++;
                    ddr3_write_word(addr, wdata, be);
                    if (n > 1) {
                        ch.wr_active = true;
                        ch.wr_addr   = addr + 1;
                        ch.wr_rem    = n - 1;
                    }
                } else {
                    ddr3_write_word(ch.wr_addr, wdata, be);
                    ch.wr_addr++;
                    ch.wr_rem--;
                    if (ch.wr_rem <= 0) ch.wr_active = false;
                }
            } else {
                int n = (bcnt == 0) ? 1 : bcnt;
                if (!is_draw && n >= 8) scan_burst_cnt++;
                ch.rd_active = true;
                ch.rd_addr   = addr;
                ch.rd_rem    = n;
                ch.rd_lat    = 1;
            }
        }

        // Advance read pipeline for next cycle
        rvalid_out = 0;
        rdata_out  = 0;
        if (ch.rd_active) {
            if (ch.rd_lat > 0) {
                ch.rd_lat--;
            } else {
                rvalid_out = 1;
                rdata_out  = ddr3_read_word(ch.rd_addr);
                ch.rd_addr++;
                ch.rd_rem--;
                if (ch.rd_rem <= 0) ch.rd_active = false;
            }
        }
        ready_out = ch.rd_active ? 0 : 1;
    }

    // Advance 1 clk_cpu cycle (80 MHz, pci_ce toggles 1:2 at 40 MHz) + coupled clk_vga (108 MHz)
    void step_cpu(FrameBuf* cap = nullptr, bool* cap_done = nullptr,
                  int* cap_x = nullptr, int* cap_y = nullptr,
                  bool* cap_in_frame = nullptr, bool* cap_prev_vs = nullptr,
                  bool* cap_prev_de = nullptr, bool vs_active_low = true) {
        // pci_ce pulses every 2nd clk_cpu cycle (40 MHz on 80 MHz clk_cpu)
        dut.pci_ce = (cpu_cycles & 1) ? 1 : 0;
        dut.eval();

        // Sample DDR3 requests before rising clk_cpu
        uint8_t  s_val = dut.scan_valid, s_we = dut.scan_we, s_be = dut.scan_be, s_bc = dut.scan_burstcnt;
        uint32_t s_adr = dut.scan_addr;
        uint64_t s_wd  = dut.scan_wdata;

        uint8_t  d_val = dut.draw_valid, d_we = dut.draw_we, d_be = dut.draw_be, d_bc = dut.draw_burstcnt;
        uint32_t d_adr = dut.draw_addr;
        uint64_t d_wd  = dut.draw_wdata;

        dut.clk_cpu = 1;
        dut.eval();

        uint8_t  s_rdy, s_rv, d_rdy, d_rv;
        uint64_t s_rd, d_rd;
        service_ddr3_edge(scan_ch, false, s_val, s_we, s_adr, s_wd, s_be, s_bc, s_rdy, s_rv, s_rd);
        service_ddr3_edge(draw_ch, true,  d_val, d_we, d_adr, d_wd, d_be, d_bc, d_rdy, d_rv, d_rd);
        dut.scan_ready  = s_rdy;
        dut.scan_rvalid = s_rv;
        dut.scan_rdata  = s_rd;
        dut.draw_ready  = d_rdy;
        dut.draw_rvalid = d_rv;
        dut.draw_rdata  = d_rd;

        dut.clk_cpu = 0;
        dut.eval();
        cpu_cycles++;

        // Step clk_vga at 108/80 = 1.35x clk_cpu (27 / 20)
        vga_phase_acc += 27;
        while (vga_phase_acc >= 20) {
            vga_phase_acc -= 20;
            dut.clk_vga = 1;
            dut.eval();
            if (cap && dut.ce_pixel) {
                bool vs_act = vs_active_low ? (dut.vga_vs == 0) : (dut.vga_vs != 0);
                bool de_act = (dut.vga_de != 0);
                if (vs_act && !(*cap_prev_vs)) {
                    if (*cap_in_frame && *cap_y >= cap->height - 1) {
                        *cap_done = true;
                    }
                    *cap_in_frame = true;
                    *cap_x = 0;
                    *cap_y = 0;
                }
                if (*cap_in_frame && !(*cap_done)) {
                    if (de_act) {
                        cap->set(*cap_x, *cap_y, dut.vga_r, dut.vga_g, dut.vga_b);
                        (*cap_x)++;
                    } else if (*cap_prev_de) {
                        *cap_x = 0;
                        (*cap_y)++;
                    }
                }
                *cap_prev_vs = vs_act;
                *cap_prev_de = de_act;
            }
            dut.clk_vga = 0;
            dut.eval();
        }
    }

    // PCI transaction helpers (respecting pci_ce and pci_ready)
    uint32_t pci_xfer(uint8_t space, bool we, uint16_t bdf, uint32_t addr, uint32_t wdata, uint8_t be) {
        dut.pci_valid = 1;
        dut.pci_space = space;
        dut.pci_we    = we ? 1 : 0;
        dut.pci_bdf   = bdf;
        dut.pci_addr  = addr;
        dut.pci_wdata = wdata;
        dut.pci_be    = be;
        uint32_t rdata = 0;
        for (int t = 0; t < 5000; ++t) {
            dut.pci_ce = (cpu_cycles & 1) ? 1 : 0;
            dut.eval();
            bool done_now = dut.pci_ce && dut.pci_devsel && dut.pci_ready;
            if (done_now) rdata = dut.pci_rdata;
            step_cpu();
            if (done_now) break;
        }
        dut.pci_valid = 0;
        dut.eval();
        return rdata;
    }

    uint32_t pci_cfg_r(uint8_t off)                   { return pci_xfer(0, false, PCI_BDF_MATROX, off, 0, 0xF); }
    void     pci_cfg_w(uint8_t off, uint32_t v)       { pci_xfer(0, true,  PCI_BDF_MATROX, off, v, 0xF); }
    uint32_t pci_mem_r(uint32_t addr, uint8_t be=0xF) { return pci_xfer(1, false, 0, addr, 0, be); }
    void     pci_mem_w(uint32_t addr, uint32_t v, uint8_t be=0xF) { pci_xfer(1, true, 0, addr, v, be); }

    uint32_t mga_r(uint32_t off)                      { return pci_mem_r(BAR0_BASE + off, 0xF); }
    void     mga_w(uint32_t off, uint32_t v)          { pci_mem_w(BAR0_BASE + off, v, 0xF); }
    uint8_t  mga_r8(uint32_t off) {
        uint32_t lane = off & 3u;
        uint32_t v = pci_mem_r(BAR0_BASE + (off & ~3u), 1u << lane);
        return static_cast<uint8_t>((v >> (lane * 8)) & 0xFFu);
    }
    void mga_w8(uint32_t off, uint8_t val) {
        uint32_t lane = off & 3u;
        pci_mem_w(BAR0_BASE + (off & ~3u), static_cast<uint32_t>(val) << (lane * 8), 1u << lane);
    }

    // TVP3026 direct & indirect helpers
    void    dac_w(uint8_t reg, uint8_t val)  { mga_w8(0x3C00u + reg, val); }
    uint8_t dac_r(uint8_t reg)               { return mga_r8(0x3C00u + reg); }
    void    dac_xw(uint8_t idx, uint8_t val) { dac_w(0x00, idx); dac_w(0x0A, val); }
    uint8_t dac_xr(uint8_t idx)              { dac_w(0x00, idx); return dac_r(0x0A); }

    // Legacy ISA I/O & Memory helpers
    uint8_t isa_in8(uint16_t port) {
        uint32_t lane = port & 3u;
        dut.isa_ior = 1; dut.isa_iow = 0; dut.isa_memr = 0; dut.isa_memw = 0;
        dut.isa_aen = 0; dut.isa_addr = port & ~3u; dut.isa_wdata = 0; dut.isa_be = 1u << lane;
        uint32_t r = 0;
        for (int t = 0; t < 2000; ++t) {
            dut.pci_ce = (cpu_cycles & 1) ? 1 : 0;
            dut.eval();
            bool done = dut.pci_ce && dut.isa_claim && dut.isa_iochrdy;
            if (done) r = dut.isa_rdata;
            step_cpu();
            if (done) break;
        }
        dut.isa_ior = 0; dut.eval();
        return static_cast<uint8_t>((r >> (lane * 8)) & 0xFFu);
    }

    void isa_out8(uint16_t port, uint8_t val) {
        uint32_t lane = port & 3u;
        dut.isa_ior = 0; dut.isa_iow = 1; dut.isa_memr = 0; dut.isa_memw = 0;
        dut.isa_aen = 0; dut.isa_addr = port & ~3u;
        dut.isa_wdata = static_cast<uint32_t>(val) << (lane * 8);
        dut.isa_be = 1u << lane;
        for (int t = 0; t < 2000; ++t) {
            dut.pci_ce = (cpu_cycles & 1) ? 1 : 0;
            dut.eval();
            bool done = dut.pci_ce && dut.isa_claim && dut.isa_iochrdy;
            step_cpu();
            if (done) break;
        }
        dut.isa_iow = 0; dut.eval();
    }

    void isa_mem_w(uint32_t addr, uint32_t wdata, uint8_t be) {
        dut.isa_ior = 0; dut.isa_iow = 0; dut.isa_memr = 0; dut.isa_memw = 1;
        dut.isa_aen = 0; dut.isa_addr = addr & ~3u; dut.isa_wdata = wdata; dut.isa_be = be;
        for (int t = 0; t < 2000; ++t) {
            dut.pci_ce = (cpu_cycles & 1) ? 1 : 0;
            dut.eval();
            bool done = dut.pci_ce && dut.isa_claim && dut.isa_iochrdy;
            step_cpu();
            if (done) break;
        }
        dut.isa_memw = 0; dut.eval();
    }

    uint32_t isa_mem_r(uint32_t addr, uint8_t be) {
        dut.isa_ior = 0; dut.isa_iow = 0; dut.isa_memr = 1; dut.isa_memw = 0;
        dut.isa_aen = 0; dut.isa_addr = addr & ~3u; dut.isa_wdata = 0; dut.isa_be = be;
        uint32_t r = 0;
        for (int t = 0; t < 2000; ++t) {
            dut.pci_ce = (cpu_cycles & 1) ? 1 : 0;
            dut.eval();
            bool done = dut.pci_ce && dut.isa_claim && dut.isa_iochrdy;
            if (done) r = dut.isa_rdata;
            step_cpu();
            if (done) break;
        }
        dut.isa_memr = 0; dut.eval();
        return r;
    }

    void vga_seq_w(uint8_t idx, uint8_t v)  { isa_out8(0x3C4, idx); isa_out8(0x3C5, v); }
    void vga_gc_w(uint8_t idx, uint8_t v)   { isa_out8(0x3CE, idx); isa_out8(0x3CF, v); }
    void vga_crtc_w(uint8_t idx, uint8_t v) { isa_out8(0x3D4, idx); isa_out8(0x3D5, v); }
    void vga_ext_w(uint8_t idx, uint8_t v)  { isa_out8(0x3DE, idx); isa_out8(0x3DF, v); }
    void vga_attr_w(uint8_t idx, uint8_t v) {
        (void)isa_in8(0x3DA);
        isa_out8(0x3C0, idx);
        isa_out8(0x3C0, v);
    }

    void wait_storm_idle() {
        for (int i = 0; i < 2000000; ++i) {
            if ((mga_r(0x1E14) & (1u << 16)) == 0) return;
        }
        fprintf(stderr, "[FAIL] STORM engine timed out waiting for idle!\n");
        tests_fail++;
    }

    // Capture one complete clean video frame (waits for VSync start, then full frame)
    void capture_frame(FrameBuf& fb, int w, int h, bool vs_active_low = true) {
        fb.clear(w, h);
        bool init_vs = vs_active_low ? (dut.vga_vs == 0) : (dut.vga_vs != 0);
        bool done = false, in_frame = false, prev_vs = init_vs, prev_de = false;
        int cx = 0, cy = 0;
        // First wait until one VSync finishes so fetcher resets cleanly for the new mode
        bool seen_first_vs = false;
        for (int i = 0; i < 4000000 && !done; ++i) {
            step_cpu(seen_first_vs ? &fb : nullptr, &done, &cx, &cy, &in_frame, &prev_vs, &prev_de, vs_active_low);
            if (!seen_first_vs) {
                bool vs_act = vs_active_low ? (dut.vga_vs == 0) : (dut.vga_vs != 0);
                if (vs_act && !prev_vs) {
                    seen_first_vs = true;
                    in_frame = true;
                    cx = 0; cy = 0;
                }
                prev_vs = vs_act;
            }
        }
        check(done, "Video frame captured completely via vga_r/g/b/hs/vs/de");
    }

    // Program compact fast-sim MGA mode (w x h) with full 108 MHz pixel clock for fast capture
    void set_mga_mode(int w, int h, int bpp, bool direct_lut = false) {
        int hchars = w / 8;
        int htot_c = hchars + 8; // compact HBlank
        int vtot_l = h + 10;     // compact VBlank (2 reset + 8 prefetch)
        int pitch_bytes = w * ((bpp == 15) ? 2 : (bpp / 8));
        int offset_u16  = pitch_bytes / 16;

        // Unlock CRTC 0..7
        vga_crtc_w(0x11, 0x00);
        vga_crtc_w(0x00, static_cast<uint8_t>((htot_c - 5) & 0xFF));
        vga_crtc_w(0x01, static_cast<uint8_t>((hchars - 1) & 0xFF));
        vga_crtc_w(0x04, static_cast<uint8_t>(hchars + 1));
        vga_crtc_w(0x05, static_cast<uint8_t>((hchars + 4) & 0x1F));
        vga_crtc_w(0x06, static_cast<uint8_t>((vtot_l - 2) & 0xFF));
        uint8_t cr07 = 0;
        if (((vtot_l - 2) >> 8) & 1) cr07 |= 0x01;
        if (((h - 1)      >> 8) & 1) cr07 |= 0x02;
        if (((h + 2)      >> 8) & 1) cr07 |= 0x04;
        if (((vtot_l - 2) >> 9) & 1) cr07 |= 0x20;
        if (((h - 1)      >> 9) & 1) cr07 |= 0x40;
        if (((h + 2)      >> 9) & 1) cr07 |= 0x80;
        vga_crtc_w(0x07, cr07);
        vga_crtc_w(0x09, 0x00);
        vga_crtc_w(0x0C, 0x00);
        vga_crtc_w(0x0D, 0x00);
        vga_crtc_w(0x10, static_cast<uint8_t>((h + 2) & 0xFF));
        vga_crtc_w(0x11, static_cast<uint8_t>((h + 4) & 0x0F));
        vga_crtc_w(0x12, static_cast<uint8_t>((h - 1) & 0xFF));
        vga_crtc_w(0x13, static_cast<uint8_t>(offset_u16 & 0xFF));

        vga_ext_w(0x00, static_cast<uint8_t>(((offset_u16 >> 8) & 0x03) << 4));
        vga_ext_w(0x01, static_cast<uint8_t>(((htot_c - 5) >> 8) & 0x01));
        uint8_t ext2 = 0;
        ext2 |= static_cast<uint8_t>(((vtot_l - 2) >> 10) & 0x03);
        ext2 |= static_cast<uint8_t>((((h - 1) >> 10) & 0x01) << 2);
        ext2 |= static_cast<uint8_t>((((h + 2) >> 10) & 0x03) << 5);
        vga_ext_w(0x02, ext2);
        uint8_t scale = (bpp == 24) ? 0x02 : 0x00; // /3 packed-24 scale
        vga_ext_w(0x03, static_cast<uint8_t>(0x80 | scale)); // mgamode = 1
        vga_ext_w(0x04, 0x00);

        // Program TVP3026 pixel PLL for full 108 MHz (N=55, M=46, P=1 -> 108.8 MHz -> ce_pixel=1)
        dac_xw(0x2C, 0x00);
        dac_xw(0x2D, 55);
        dac_xw(0x2D, 46);
        dac_xw(0x2D, 1);
        for (int i = 0; i < 40; ++i) step_cpu();

        dac_xw(0x1D, 0x03); // Active-low HSync/VSync
        dac_xw(0x1E, 0x08); // 8-bit DAC mode
        dac_w(0x02, 0xFF);  // PIXMASK

        uint8_t tc_bypass = direct_lut ? 0x00 : 0x40;
        if (bpp == 8) {
            dac_xw(0x18, 0x80);
            dac_xw(0x19, 0x49);
            mga_w(0x1C04, 0x00000000u); // PW8
        } else if (bpp == 15) {
            dac_xw(0x18, static_cast<uint8_t>(tc_bypass | 0x04));
            dac_xw(0x19, 0x54);
            mga_w(0x1C04, 0x80000001u); // PW16 1555
        } else if (bpp == 16) {
            dac_xw(0x18, static_cast<uint8_t>(tc_bypass | 0x05));
            dac_xw(0x19, 0x54);
            mga_w(0x1C04, 0x00000001u); // PW16 565 (dither enabled)
        } else if (bpp == 24) {
            dac_xw(0x18, static_cast<uint8_t>(tc_bypass | 0x07));
            dac_xw(0x19, 0x5C);
            mga_w(0x1C04, 0x40000003u); // PW24 packed-24
        } else {
            dac_xw(0x18, static_cast<uint8_t>(tc_bypass | 0x06));
            dac_xw(0x19, 0x5E);
            mga_w(0x1C04, 0x40000002u); // PW32
        }

        // Default STORM geometry & clipper
        mga_w(0x1C8C, static_cast<uint32_t>(w));     // PITCH
        mga_w(0x1C94, 0x00000000u);                  // YDSTORG
        mga_w(0x1C1C, 0xFFFFFFFFu);                  // PLNWT
        mga_w(0x1C80, static_cast<uint32_t>((w - 1) << 16)); // CXBNDRY
        mga_w(0x1C98, 0x00000000u);                  // YTOP
        mga_w(0x1C9C, static_cast<uint32_t>(w * h)); // YBOT
        vga_seq_w(0x01, 0x01);                       // Screen ON
    }

    // Helper: draw 1bpp text string using STORM ILOAD (BMONOWF MSB-first)
    void storm_draw_text_iload(int x, int y, const char* s, uint32_t fcol, uint32_t bcol, bool transc,
                               bool use_bmonolef = false) {
        mga_w(0x1E54, 0x00000004u); // OPMODE = DMA_BLIT (01)
        mga_w(0x1C24, fcol);
        mga_w(0x1C20, bcol);
        uint32_t bltmod = use_bmonolef ? 0u : 4u;
        uint32_t ctl = 0x00000009u | (1u << 13) | (0x0Cu << 16) | (bltmod << 25) | (transc ? (1u << 29) : 0u);
        mga_w(0x1C00, ctl);
        int cx = x;
        for (const char* p = s; *p; ++p) {
            uint8_t glyph[16];
            get_glyph_8x16(static_cast<uint8_t>(*p), glyph);
            // FXLEFT..FXRIGHT inclusive (8 px wide, 8 rows high for compact HUD)
            mga_w(0x1C84, static_cast<uint32_t>(((cx + 7) << 16) | (cx & 0xFFFF)));
            mga_w(0x1D88, static_cast<uint32_t>((y << 16) | 8)); // YDSTLEN + M_EXEC
            for (int row = 0; row < 8; ++row) {
                uint8_t b = glyph[row * 2];
                if (use_bmonolef) {
                    // Reverse bits for LSB-first BMONOLEF
                    uint8_t rev = 0;
                    for (int k = 0; k < 8; ++k) if (b & (1u << (7 - k))) rev |= (1u << k);
                    b = rev;
                }
                mga_w(0x0000, static_cast<uint32_t>(b)); // 1 DWORD per scanline (exact Total = 8)
            }
            cx += 8;
        }
        wait_storm_idle();
        mga_w(0x1E54, 0x00000000u); // Restore DMA_GENERAL
    }

    // Helper: draw a 3D Gouraud + 16-bit Z-buffered triangle via STORM TRAP (ATYPE=ZI)
    struct Vertex3D { double x, y, z, r, g, b; };

    void storm_draw_trap_zi(int y0, int y1, double xl0, double xl1, double xr0, double xr1,
                            double z_ref, double dzdx, double dzdy,
                            double r_ref, double drdx, double drdy,
                            double g_ref, double dgdx, double dgdy,
                            double b_ref, double dbdx, double dbdy,
                            double x_ref, double y_ref, uint32_t zmode) {
        int dy = y1 - y0;
        if (dy <= 0) return;
        int xl_i0 = static_cast<int>(std::round(xl0));
        int xl_i1 = static_cast<int>(std::round(xl1));
        int xr_i0 = static_cast<int>(std::round(xr0));
        int xr_i1 = static_cast<int>(std::round(xr1));
        int dxl = xl_i1 - xl_i0;
        int dxr = xr_i1 - xr_i0;

        uint32_t sgn = 0;
        if (dxl < 0) sgn |= (1u << 4); // sdxl
        if (dxr < 0) sgn |= (1u << 3); // sdxr

        int adxl = std::abs(dxl);
        int adxr = std::abs(dxr);

        double z_start = z_ref + (xl_i0 - x_ref) * dzdx + (y0 - y_ref) * dzdy;
        double r_start = r_ref + (xl_i0 - x_ref) * drdx + (y0 - y_ref) * drdy;
        double g_start = g_ref + (xl_i0 - x_ref) * dgdx + (y0 - y_ref) * dgdy;
        double b_start = b_ref + (xl_i0 - x_ref) * dbdx + (y0 - y_ref) * dbdy;

        auto to_s16_15 = [](double v) -> uint32_t {
            int32_t iv = static_cast<int32_t>(std::round(v * 32768.0));
            return static_cast<uint32_t>(iv);
        };
        auto to_s8_15 = [](double v) -> uint32_t {
            int32_t iv = static_cast<int32_t>(std::round(v * 32768.0));
            return static_cast<uint32_t>(iv) & 0x00FFFFFFu;
        };

        // DWGCTL: opcode=TRAP(4), atype=ZI(2), zmode, solid=1
        uint32_t ctl = 4u | (2u << 4) | ((zmode & 7u) << 8) | (1u << 11);
        mga_w(0x1C00, ctl);
        mga_w(0x1C58, sgn);
        // Left edge: AR6=dy, AR5=-adxl, AR4=dy/2
        mga_w(0x1C78, static_cast<uint32_t>(dy));
        mga_w(0x1C74, static_cast<uint32_t>(-adxl) & 0x3FFFFu);
        mga_w(0x1C70, static_cast<uint32_t>(dy / 2));
        // Right edge: AR0=dy, AR2=-adxr, AR1=dy/2
        mga_w(0x1C60, static_cast<uint32_t>(dy));
        mga_w(0x1C68, static_cast<uint32_t>(-adxr) & 0x3FFFFu);
        mga_w(0x1C64, static_cast<uint32_t>(dy / 2));

        // DDA registers DR0..DR15
        mga_w(0x1CC0, to_s16_15(z_start));
        mga_w(0x1CC8, to_s16_15(dzdx));
        mga_w(0x1CCC, to_s16_15(dzdy));
        mga_w(0x1CD0, to_s8_15(r_start));
        mga_w(0x1CD8, to_s8_15(drdx));
        mga_w(0x1CDC, to_s8_15(drdy));
        mga_w(0x1CE0, to_s8_15(g_start));
        mga_w(0x1CE8, to_s8_15(dgdx));
        mga_w(0x1CEC, to_s8_15(dgdy));
        mga_w(0x1CF0, to_s8_15(b_start));
        mga_w(0x1CF8, to_s8_15(dbdx));
        mga_w(0x1CFC, to_s8_15(dbdy));

        mga_w(0x1C84, static_cast<uint32_t>(((xr_i0 & 0xFFFF) << 16) | (xl_i0 & 0xFFFF)));
        mga_w(0x1D88, static_cast<uint32_t>(((y0 & 0xFFFF) << 16) | (dy & 0xFFFF))); // YDSTLEN + EXEC
        wait_storm_idle();
    }

    void storm_draw_triangle_zi(Vertex3D v0, Vertex3D v1, Vertex3D v2, uint32_t zmode = 4) {
        // Sort vertices by Y ascending
        if (v1.y < v0.y) std::swap(v0, v1);
        if (v2.y < v0.y) std::swap(v0, v2);
        if (v2.y < v1.y) std::swap(v1, v2);

        double denom = (v1.x - v0.x) * (v2.y - v0.y) - (v2.x - v0.x) * (v1.y - v0.y);
        if (std::fabs(denom) < 1e-6) return;

        auto plane_dx = [&](double a0, double a1, double a2) {
            return ((a1 - a0) * (v2.y - v0.y) - (a2 - a0) * (v1.y - v0.y)) / denom;
        };
        auto plane_dy = [&](double a0, double a1, double a2) {
            return ((v1.x - v0.x) * (a2 - a0) - (v2.x - v0.x) * (a1 - a0)) / denom;
        };

        double dzdx = plane_dx(v0.z, v1.z, v2.z), dzdy = plane_dy(v0.z, v1.z, v2.z);
        double drdx = plane_dx(v0.r, v1.r, v2.r), drdy = plane_dy(v0.r, v1.r, v2.r);
        double dgdx = plane_dx(v0.g, v1.g, v2.g), dgdy = plane_dy(v0.g, v1.g, v2.g);
        double dbdx = plane_dx(v0.b, v1.b, v2.b), dbdy = plane_dy(v0.b, v1.b, v2.b);

        double x_mid = v0.x + (v2.x - v0.x) * ((v1.y - v0.y) / (v2.y - v0.y));
        int y0 = static_cast<int>(std::round(v0.y));
        int y1 = static_cast<int>(std::round(v1.y));
        int y2 = static_cast<int>(std::round(v2.y));

        if (v1.x < x_mid) {
            storm_draw_trap_zi(y0, y1, v0.x, v1.x, v0.x, x_mid,
                               v0.z, dzdx, dzdy, v0.r, drdx, drdy, v0.g, dgdx, dgdy, v0.b, dbdx, dbdy,
                               v0.x, v0.y, zmode);
            storm_draw_trap_zi(y1, y2, v1.x, v2.x, x_mid, v2.x,
                               v0.z, dzdx, dzdy, v0.r, drdx, drdy, v0.g, dgdx, dgdy, v0.b, dbdx, dbdy,
                               v0.x, v0.y, zmode);
        } else {
            storm_draw_trap_zi(y0, y1, v0.x, x_mid, v0.x, v1.x,
                               v0.z, dzdx, dzdy, v0.r, drdx, drdy, v0.g, dgdx, dgdy, v0.b, dbdx, dbdy,
                               v0.x, v0.y, zmode);
            storm_draw_trap_zi(y1, y2, x_mid, v2.x, v1.x, v2.x,
                               v0.z, dzdx, dzdy, v0.r, drdx, drdy, v0.g, dgdx, dgdy, v0.b, dbdx, dbdy,
                               v0.x, v0.y, zmode);
        }
    }

    // DDC2B I2C bit-bang helpers on TVP3026 XGENIOCTRL (0x2A) / XGENIODATA (0x2B)
    void i2c_set(bool scl_hi, bool sda_hi) {
        uint8_t ctl = 0;
        if (!scl_hi) ctl |= 0x10; // drive SCL low
        if (!sda_hi) ctl |= 0x04; // drive SDA low
        dac_xw(0x2B, 0x00);
        dac_xw(0x2A, ctl);
    }
    bool i2c_read_sda() { return (dac_xr(0x2B) & 0x04) != 0; }
    void i2c_start()    { i2c_set(true, true); i2c_set(true, false); i2c_set(false, false); }
    void i2c_stop()     { i2c_set(false, false); i2c_set(true, false); i2c_set(true, true); }
    bool i2c_tx(uint8_t b) {
        for (int i = 7; i >= 0; --i) {
            bool bit = ((b >> i) & 1) != 0;
            i2c_set(false, bit);
            i2c_set(true,  bit);
            i2c_set(false, bit);
        }
        i2c_set(false, true);
        i2c_set(true,  true);
        bool ack = !i2c_read_sda();
        i2c_set(false, true);
        return ack;
    }
    uint8_t i2c_rx(bool send_ack) {
        uint8_t v = 0;
        for (int i = 7; i >= 0; --i) {
            i2c_set(false, true);
            i2c_set(true,  true);
            if (i2c_read_sda()) v |= static_cast<uint8_t>(1u << i);
            i2c_set(false, true);
        }
        i2c_set(false, !send_ack);
        i2c_set(true,  !send_ack);
        i2c_set(false, true);
        return v;
    }

    // -------------------------------------------------------------------------
    // Test 1: PCI Config, BAR sizing, VBE Option ROM ioctl, Overlap Priority, HSTREG
    // -------------------------------------------------------------------------
    void test_pci_rom_hstreg() {
        printf("--- Test 1: PCI Config, VBE Option ROM, Overlap Priority & HSTREG ---\n");
        check(pci_cfg_r(0x00) == 0x0519102Bu, "PCI VID:DID == 102B:0519");
        check(pci_cfg_r(0x08) == 0x03000001u, "PCI Class 0x030000, Rev 0x01");
        check(((pci_cfg_r(0x3C) >> 8) & 0xFF) == 0x01u, "PCI INT_PIN == INTA#");
        check(pci_cfg_r(0x40) == 0x402C1100u, "OPTION reset == 0x402C_1100");

        // MGA-2064W CRTCEXT0..5 are implemented, while CRTCEXT6..7 are unimplemented
        // (Matrox VBE 2.0 ROM probes CRTCEXT7 with 0xA5 and aborts 4F02h if it latches)
        vga_ext_w(0x03, 0x81);
        isa_out8(0x3DE, 0x03);
        check(isa_in8(0x3DF) == 0x81u, "CRTCEXT3 readback == 0x81");
        vga_ext_w(0x03, 0x00);
        vga_ext_w(0x06, 0x5Au);
        isa_out8(0x3DE, 0x06);
        check(isa_in8(0x3DF) != 0x5Au, "CRTCEXT6 unimplemented (does not latch 0x5A)");
        vga_ext_w(0x07, 0xA5u);
        isa_out8(0x3DE, 0x07);
        check(isa_in8(0x3DF) != 0xA5u, "CRTCEXT7 unimplemented (VBE 2.0 0xA5 probe passes)");

        // BAR sizing
        pci_cfg_w(0x10, 0xFFFFFFFFu);
        check(pci_cfg_r(0x10) == 0xFFFFC000u, "BAR0 sizing mask == 0xFFFF_C000 (16 KB)");
        pci_cfg_w(0x14, 0xFFFFFFFFu);
        check(pci_cfg_r(0x14) == 0xFF800008u, "BAR1 sizing mask == 0xFF80_0008 (8 MB pref)");
        pci_cfg_w(0x30, 0xFFFFFFFEu);
        check(pci_cfg_r(0x30) == 0xFFFF0000u, "ROMBASE sizing mask == 0xFFFF_0000 (64 KB)");

        // Map BAR0, BAR1, ROMBASE & enable MEM+IO space
        pci_cfg_w(0x10, BAR0_BASE);
        pci_cfg_w(0x14, BAR1_BASE);
        pci_cfg_w(0x30, ROM_BASE | 1u);
        pci_cfg_w(0x04, 0x00000003u);

        // Download VBE Option ROM words via vbe_ioctl (index == 0x40)
        const uint16_t rom_words[4] = {0xAA55u, 0x2040u, 0x102Bu, 0x0519u};
        dut.vbe_download = 1;
        dut.vbe_index    = 0x40;
        for (int i = 0; i < 4; ++i) {
            dut.vbe_addr = i * 2;
            dut.vbe_dout = rom_words[i];
            dut.vbe_wr   = 1;
            step_cpu();
            dut.vbe_wr   = 0;
            while (dut.vbe_wait) step_cpu();
        }
        dut.vbe_download = 0;
        check(pci_mem_r(ROM_BASE + 0) == 0x2040AA55u, "ROMBASE readback dword 0 (0xAA55 VBE sig)");
        check(pci_mem_r(ROM_BASE + 4) == 0x0519102Bu, "ROMBASE readback dword 1");

        // Test overlap priority: ROMBASE > MGABASE1 > 0xA0000 > MGABASE2
        // Temporarily overlap ROMBASE onto BAR0_BASE -> ROM must win
        pci_cfg_w(0x30, BAR0_BASE | 1u);
        check(pci_mem_r(BAR0_BASE + 0) == 0x2040AA55u, "Overlap priority: ROMBASE > MGABASE1");
        pci_cfg_w(0x30, ROM_BASE | 1u);

        // Indirect MGA_INDEX / MGA_DATA (0x44 / 0x48)
        pci_cfg_w(0x44, 0x1E10u); // FIFOSTATUS
        uint32_t fstat = pci_cfg_r(0x48);
        check((fstat & 0x3Fu) == 32u && ((fstat >> 9) & 1u) == 1u, "MGA_INDEX/DATA FIFOSTATUS free=32, bempty=1");

        // LFB BAR1 direct write/read
        pci_mem_w(BAR1_BASE + 0x100u, 0xDEADBEEFu);
        check(pci_mem_r(BAR1_BASE + 0x100u) == 0xDEADBEEFu, "BAR1 8 MB LFB R/W");
        pci_mem_w(BAR1_BASE + 0x100u, 0x00000000u);

        // HSTREG VSync interrupt -> inta_n -> ICLEAR
        mga_w(0x1E18, 0x00000030u); // Clear pending
        mga_w(0x1E1C, 0x00000010u); // Enable VSync IRQ
        set_mga_mode(64, 32, 8);    // Tiny fast frame to hit VSync rapidly
        bool irq_seen = false;
        for (int i = 0; i < 60000; ++i) {
            step_cpu();
            if (dut.inta_n == 0) { irq_seen = true; break; }
        }
        check(irq_seen, "HSTREG VSync IRQ asserts inta_n low");
        check((mga_r(0x1E14) & 0x10u) != 0, "STATUS.vsyncpen latched");
        mga_w(0x1E18, 0x00000010u); // ICLEAR VSync
        step_cpu(); step_cpu();
        check(dut.inta_n == 1, "ICLEAR deasserts inta_n");
        mga_w(0x1E1C, 0x00000000u); // Disable IRQ
        // Restore standard 640x400 timing so frame_cnt_q stays in cursor-ON phase
        set_mga_mode(640, 400, 8);
    }

    // -------------------------------------------------------------------------
    // Test 2: TI TVP3026 ID, Rev, PLL Lock, Sense, DDC2B 128-Byte EDID, LUT & Cursor RAM
    // -------------------------------------------------------------------------
    void test_tvp3026_edid() {
        printf("--- Test 2: TI TVP3026 RAMDAC, PLL Lock & DDC2B 128-Byte EDID ---\n");
        check(dac_xr(0x3F) == 0x26u, "TVP3026 XID == 0x26");
        check(dac_xr(0x01) == 0x21u, "TVP3026 SILICON_REV == 0x21");
        check(dac_xr(0x3A) == 0x00u, "TVP3026 XSENSETEST == 0 (monitor detected)");

        // PLL lock bit 6 on 0x2D, 0x2E, 0x2F, 0x39
        dac_xw(0x2C, 0x2Au); // Select P index (2) for pixel, mem, loop PLLs
        check((dac_xr(0x2D) & 0x40u) != 0, "TVP3026 Pixel PLL immediate lock bit 6");
        check((dac_xr(0x2E) & 0x40u) != 0, "TVP3026 Memory PLL immediate lock bit 6");
        check((dac_xr(0x2F) & 0x40u) != 0, "TVP3026 Loop PLL immediate lock bit 6");
        check((dac_xr(0x39) & 0x40u) != 0, "TVP3026 XMCLKCTL immediate lock bit 6");

        // Palette LUT 8-bit R/W readback
        dac_xw(0x1E, 0x08u);
        dac_w(0x00, 0x42);
        dac_w(0x01, 0x12); dac_w(0x01, 0x34); dac_w(0x01, 0x56);
        dac_w(0x03, 0x42);
        uint8_t pr = dac_r(0x01), pg = dac_r(0x01), pb = dac_r(0x01);
        check(pr == 0x12 && pg == 0x34 && pb == 0x56, "TVP3026 256x24 LUT R/W");

        // Cursor RAM R/W readback
        dac_xw(0x06, 0x00);
        dac_w(0x00, 0x00);
        dac_w(0x0B, 0xA5); dac_w(0x0B, 0x5A);
        dac_w(0x00, 0x00);
        check(dac_r(0x0B) == 0xA5 && dac_r(0x0B) == 0x5A, "TVP3026 1 KB Cursor RAM R/W");

        // DDC2B 128-byte EDID I2C readback
        i2c_start();
        bool ack_w = i2c_tx(0xA0);
        bool ack_o = i2c_tx(0x00);
        i2c_start();
        bool ack_r = i2c_tx(0xA1);
        uint8_t edid[128];
        uint32_t sum = 0;
        for (int i = 0; i < 128; ++i) {
            edid[i] = i2c_rx(i < 127);
            sum += edid[i];
        }
        i2c_stop();
        check(ack_w && ack_o && ack_r, "DDC2B EDID I2C ACKs");
        const uint8_t hdr[8] = {0x00,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x00};
        check(memcmp(edid, hdr, 8) == 0, "DDC2B EDID 1.3 header 00 FF..FF 00");
        check(edid[38] == 0x81 && edid[56] == 0x00 && edid[58] == 0x51, "DDC2B EDID 1280x1024 descriptor");
        check((sum & 0xFFu) == 0u, "DDC2B EDID 128-byte checksum == 0");
    }

    // -------------------------------------------------------------------------
    // Test 3: VGA 4-Plane Write Modes 0..3, Read Modes 0..1, Rotate, ALU, Set/Reset
    // -------------------------------------------------------------------------
    void test_vga_planar_alu() {
        printf("--- Test 3: IBM VGA 4-Plane Write Modes 0..3 & Read Modes 0..1 ---\n");
        vga_ext_w(0x03, 0x00); // VGA mode
        isa_out8(0x3C2, 0x63); // RAM enable
        vga_seq_w(0x04, 0x06); // Planar (O/E off, Chain-4 off)
        vga_gc_w(0x06, 0x05);  // Graphics, A0000 64 KB
        vga_gc_w(0x08, 0xFF);  // Bit Mask = all
        vga_gc_w(0x03, 0x00);  // Rotate 0, ALU NOP
        vga_gc_w(0x01, 0x00);  // Enable S/R = 0
        vga_gc_w(0x05, 0x00);  // Write Mode 0, Read Mode 0

        // Write Mode 0: write distinct bytes to planes 0..3
        const uint8_t pvals[4] = {0xAA, 0x55, 0xF0, 0x0F};
        for (int p = 0; p < 4; ++p) {
            vga_seq_w(0x02, static_cast<uint8_t>(1u << p));
            isa_mem_w(0xA0000, pvals[p], 0x1);
        }
        // Read Mode 0: verify all 4 planes
        bool rm0_ok = true;
        for (int p = 0; p < 4; ++p) {
            vga_gc_w(0x04, static_cast<uint8_t>(p));
            uint8_t got = static_cast<uint8_t>(isa_mem_r(0xA0000, 0x1) & 0xFF);
            if (got != pvals[p]) rm0_ok = false;
        }
        check(rm0_ok, "VGA Write Mode 0 / Read Mode 0 all 4 planes");

        // Read Mode 1 (Color Compare): pixel bit 7 has planes {0,1,0,1} = 0x5
        vga_gc_w(0x05, 0x08); // Read Mode 1
        vga_gc_w(0x02, 0x05); // Color compare = 0x5 (plane2=1, plane0=1 -> bits 7,5: 0xA0)
        vga_gc_w(0x07, 0x0F); // All planes care
        uint8_t rm1 = static_cast<uint8_t>(isa_mem_r(0xA0000, 0x1) & 0xFF);
        check(rm1 == 0xA0u, "VGA Read Mode 1 Color Compare exact match");

        // Write Mode 1 (32-bit latch copy from 0xA0000 to 0xA0004)
        vga_seq_w(0x02, 0x0F);
        vga_gc_w(0x05, 0x01); // Write Mode 1
        isa_mem_w(0xA0004, 0x00, 0x1);
        vga_gc_w(0x05, 0x00); // Read Mode 0
        vga_gc_w(0x04, 0x02); // Plane 2
        check((isa_mem_r(0xA0004, 0x1) & 0xFF) == 0xF0u, "VGA Write Mode 1 32-bit latch copy");

        // Write Mode 2 + ALU XOR (GR03=0x18) + Bit Mask 0x0F
        vga_gc_w(0x05, 0x02);
        vga_gc_w(0x03, 0x18); // XOR
        vga_gc_w(0x08, 0x0F);
        (void)isa_mem_r(0xA0004, 0x1); // Load latches
        isa_mem_w(0xA0004, 0x04, 0x1); // Plane 2 bit = 1 -> XOR low nibble of 0xF0 -> 0xFF
        vga_gc_w(0x05, 0x00);
        vga_gc_w(0x04, 0x02);
        check((isa_mem_r(0xA0004, 0x1) & 0xFF) == 0xFFu, "VGA Write Mode 2 + ALU XOR + Bit Mask");

        // Write Mode 3 + Barrel Rotate + Set/Reset
        vga_gc_w(0x05, 0x03);
        vga_gc_w(0x00, 0x01); // S/R: plane 0 = 1, others = 0
        vga_gc_w(0x03, 0x04); // Rotate right by 4
        vga_gc_w(0x08, 0xFF);
        (void)isa_mem_r(0xA0004, 0x1);
        isa_mem_w(0xA0004, 0x0F, 0x1); // Rotated -> 0xF0 mask -> plane 0 high nibble becomes 1s
        vga_gc_w(0x05, 0x00);
        vga_gc_w(0x04, 0x00);
        check((isa_mem_r(0xA0004, 0x1) & 0xFF) == 0xFAu, "VGA Write Mode 3 + Barrel Rotate + S/R");

        // Reset GC state
        vga_gc_w(0x03, 0x00); vga_gc_w(0x05, 0x00); vga_gc_w(0x08, 0xFF);
    }

    // -------------------------------------------------------------------------
    // Test 4: VGA 80x25 Color Text Mode (640x400) -> p1e_vga_text.png
    // -------------------------------------------------------------------------
    void test_vga_text_mode() {
        printf("--- Test 4: VGA 80x25 Color Text Mode (640x400) ---\n");
        std::fill(wram.begin(), wram.begin() + 65536, 0);

        // 1) Upload 8x16 bitmap font to Plane 2 (mirrors into 4 KB M10K font cache!)
        vga_ext_w(0x03, 0x00); // VGA mode
        isa_out8(0x3C2, 0x63); // Color, RAM enable
        vga_seq_w(0x02, 0x04); // Plane 2 only
        vga_seq_w(0x04, 0x06); // Planar
        vga_gc_w(0x05, 0x00);
        vga_gc_w(0x06, 0x04);  // A0000 64 KB
        vga_gc_w(0x08, 0xFF);

        const uint8_t upload_chars[] = {
            ' ', '!', '-', '.', '/', ':', '+', '*', '>', '(', ')', '[', ']', '_',
            '0','1','2','3','4','5','6','7','8','9',
            'A','B','C','D','E','F','G','H','I','J','K','L','M',
            'N','O','P','Q','R','S','T','U','V','W','X','Y','Z',
            0xB1, 0xB3, 0xBF, 0xC0, 0xC4, 0xD9, 0xDA, 0xDB
        };
        for (uint8_t ch : upload_chars) {
            uint8_t glyph[16];
            get_glyph_8x16(ch, glyph);
            for (int r = 0; r < 16; r += 4) {
                uint32_t w = glyph[r] | (uint32_t(glyph[r+1]) << 8) |
                             (uint32_t(glyph[r+2]) << 16) | (uint32_t(glyph[r+3]) << 24);
                isa_mem_w(0xA0000u + ch * 32u + r, w, 0xF);
            }
        }

        // 2) Program standard 16-color VGA palette (6-bit DAC)
        dac_xw(0x1E, 0x00); // 6-bit VGA DAC
        dac_xw(0x06, 0x00); // HW cursor off
        dac_w(0x02, 0xFF);
        static const uint8_t vga16[16][3] = {
            {0,0,0},    {0,0,42},   {0,42,0},   {0,42,42},
            {42,0,0},   {42,0,42},  {42,21,0},  {42,42,42},
            {21,21,21}, {21,21,63}, {21,63,21}, {21,63,63},
            {63,21,21}, {63,21,63}, {63,63,21}, {63,63,63}
        };
        dac_w(0x00, 0);
        for (int i = 0; i < 16; ++i) {
            dac_w(0x01, vga16[i][0]);
            dac_w(0x01, vga16[i][1]);
            dac_w(0x01, vga16[i][2]);
            vga_attr_w(static_cast<uint8_t>(i), static_cast<uint8_t>(i));
        }

        // 3) Configure 80x25 Text Mode (640x400, 8-dot chars, compact blanking, 108 MHz pixel clock for fast sim)
        vga_seq_w(0x01, 0x01); // 8-dot mode, screen ON
        vga_seq_w(0x02, 0x03); // Planes 0+1
        vga_seq_w(0x04, 0x02); // Odd/Even text
        vga_gc_w(0x05, 0x10);
        vga_gc_w(0x06, 0x0E);  // Text mode, 0xB8000 32 KB
        vga_attr_w(0x10, 0x04);// Text, 16-bg colors (blink disabled for vivid 16-color bg bars!)
        vga_attr_w(0x14, 0x00);

        // Program fast pixel clock via MISC[3:2]=2 (uses TVP3026 PLL -> 108 MHz)
        isa_out8(0x3C2, 0x6B);
        dac_xw(0x2C, 0x00); dac_xw(0x2D, 55); dac_xw(0x2D, 46); dac_xw(0x2D, 1);
        for (int i = 0; i < 40; ++i) step_cpu();

        vga_crtc_w(0x11, 0x00);
        vga_crtc_w(0x00, 83);   // HTotal = 88 chars = 704 px
        vga_crtc_w(0x01, 79);   // HDisp = 80 chars = 640 px
        vga_crtc_w(0x04, 81);
        vga_crtc_w(0x05, 84 & 0x1F);
        vga_crtc_w(0x06, (410 - 2) & 0xFF);
        vga_crtc_w(0x07, 0x1F); // VT8=1, VDE8=1, VRS8=1
        vga_crtc_w(0x09, 0x0F); // 16 scanlines/char
        vga_crtc_w(0x0A, 0x0C); // Cursor start scanline 12 (enabled)
        vga_crtc_w(0x0B, 0x0F); // Cursor end scanline 15
        vga_crtc_w(0x0C, 0x00);
        vga_crtc_w(0x0D, 0x00);
        vga_crtc_w(0x0E, (18 * 80 + 28) >> 8); // Cursor at row 18, col 28
        vga_crtc_w(0x0F, (18 * 80 + 28) & 0xFF);
        vga_crtc_w(0x10, (402) & 0xFF);
        vga_crtc_w(0x11, (404) & 0x0F);
        vga_crtc_w(0x12, (400 - 1) & 0xFF);
        vga_crtc_w(0x13, 40);   // 80 columns

        // 4) Populate 80x25 Text Screen Buffer at 0xB8000
        auto put_cell = [&](int col, int row, uint8_t ch, uint8_t attr) {
            uint32_t off = static_cast<uint32_t>((row * 80 + col) * 2);
            uint32_t word = static_cast<uint32_t>(ch) | (static_cast<uint32_t>(attr) << 8);
            if (off & 2u) isa_mem_w(0xB8000u + (off & ~3u), word << 16, 0xC);
            else          isa_mem_w(0xB8000u + (off & ~3u), word,       0x3);
        };
        auto put_str = [&](int col, int row, const char* s, uint8_t attr) {
            for (int i = 0; s[i]; ++i) put_cell(col + i, row, static_cast<uint8_t>(s[i]), attr);
        };

        // Deep blue backdrop
        for (int r = 0; r < 25; ++r) {
            for (int c = 0; c < 80; c += 2) {
                isa_mem_w(0xB8000u + (r * 80 + c) * 2, 0x1F201F20u, 0xF);
            }
        }
        // Outer double-accent box
        put_cell(2, 1, 0xDA, 0x1E); put_cell(77, 1, 0xBF, 0x1E);
        put_cell(2, 23, 0xC0, 0x1E); put_cell(77, 23, 0xD9, 0x1E);
        for (int c = 3; c < 77; ++c) { put_cell(c, 1, 0xC4, 0x1E); put_cell(c, 23, 0xC4, 0x1E); }
        for (int r = 2; r < 23; ++r) { put_cell(2, r, 0xB3, 0x1E); put_cell(77, r, 0xB3, 0x1E); }

        // Title header bar (yellow on red)
        for (int c = 4; c < 76; ++c) put_cell(c, 3, ' ', 0x4E);
        put_str(12, 3, "MATROX MILLENNIUM MGA-2064W PCI BIOS V2.0 + TI TVP3026", 0x4E);

        put_str(6, 6,  "PCI DEVICE   : 00:09.0  VENDOR 102B  DEVICE 0519  REV 01", 0x1F);
        put_str(6, 8,  "VIDEO MEMORY : 8192 KB UNIFIED WRAM (64-BIT DUAL-LINE SCANOUT)", 0x1B);
        put_str(6, 10, "RAMDAC       : TI TVP3026-220  ID 26  REV 21  DDC2B 1280X1024", 0x1A);
        put_str(6, 12, "VGA ENGINE   : 80X25 COLOR TEXT + 4KB M10K FONT + MODE 13H/X", 0x1E);

        // 16-color attribute palette bar (row 15)
        put_str(6, 14, "16-COLOR HARDWARE ATTRIBUTE BAR:", 0x1F);
        for (int i = 0; i < 16; ++i) {
            uint8_t attr = static_cast<uint8_t>((i << 4) | ((i < 8) ? 0x0F : 0x00));
            char buf[5];
            snprintf(buf, sizeof(buf), " %X  ", i);
            put_str(6 + i * 4, 15, buf, attr);
        }

        // Prompt line with active hardware cursor at (28, 18)
        put_str(6, 18, "C:/PENTIUM> MGA2064W _", 0x1F);
        put_cell(27, 18, ' ', 0x1F);
        put_cell(28, 18, ' ', 0x1E); // Hardware cursor sits right here!
        put_str(6, 21, "[PASS] CYCLONE V FPGA TRACK P1E VERIFICATION ACTIVE", 0x2F);

        FrameBuf fb;
        capture_frame(fb, 640, 400, true);
        fb.save_ppm("/tmp/pentium_shots/p1e_vga_text.ppm");

        // Pixel-verify banner red background, yellow text glyph, blue backdrop, and hardware cursor!
        uint8_t r, g, b;
        fb.get(8, 8, r, g, b); // Blue backdrop
        check(r == 0 && g == 0 && b > 150, "VGA Text blue backdrop pixel verified");
        fb.get(4 * 8 + 2, 3 * 16 + 2, r, g, b); // Red header bar
        check(r > 150 && g == 0 && b == 0, "VGA Text red title bar verified");
        // Yellow glyph inside title bar ('M' at col 12, row 3 -> pixel x=96, y=48)
        bool found_yellow_glyph = false;
        for (int dy = 0; dy < 16; ++dy) {
            for (int dx = 0; dx < 8; ++dx) {
                fb.get(12 * 8 + dx, 3 * 16 + dy, r, g, b);
                if (r > 220 && g > 220 && b < 100) found_yellow_glyph = true;
            }
        }
        check(found_yellow_glyph, "VGA Text 4 KB M10K font glyph pixel verified");
        // Hardware cursor at col 28, row 18, scanlines 12..15 (yellow fg 0xE on blue bg 0x1)
        fb.get(28 * 8 + 3, 18 * 16 + 13, r, g, b);
        check(r > 220 && g > 220 && b < 100, "VGA Text hardware blinking cursor verified");
    }

    // -------------------------------------------------------------------------
    // Test 5: VGA Mode 13h (320x200 Chain-4) & Planar Mode X (320x200 4-Plane)
    // -------------------------------------------------------------------------
    void test_vga_mode13h_and_modex() {
        printf("--- Test 5: VGA Mode 13h (Chain-4) & Planar Mode X ---\n");
        vga_ext_w(0x03, 0x00); // VGA mode
        dac_xw(0x1E, 0x08);    // 8-bit DAC for clean verification
        dac_w(0x00, 0);
        for (int i = 0; i < 256; ++i) {
            dac_w(0x01, static_cast<uint8_t>(i));
            dac_w(0x01, static_cast<uint8_t>(255 - i));
            dac_w(0x01, static_cast<uint8_t>((i * 3) & 0xFF));
        }

        // Configure compact 64x32 Mode 13h (Chain-4, AR10[6]=1)
        vga_seq_w(0x02, 0x0F);
        vga_seq_w(0x04, 0x0E); // Chain-4 ON
        vga_gc_w(0x05, 0x40);  // 256-color shift
        vga_gc_w(0x06, 0x05);  // Graphics, A0000 64 KB
        vga_attr_w(0x10, 0x41);// 256-color graphics
        vga_crtc_w(0x11, 0x00);
        vga_crtc_w(0x00, 11);  // HTotal = 16*8 = 128
        vga_crtc_w(0x01, 7);   // HDisp = 8*8 = 64 px
        vga_crtc_w(0x04, 9);
        vga_crtc_w(0x05, 11);
        vga_crtc_w(0x06, 40 - 2);
        vga_crtc_w(0x07, 0x00);
        vga_crtc_w(0x09, 0x00); // Non-doubled for quick exact verify
        vga_crtc_w(0x10, 34);
        vga_crtc_w(0x11, 36 & 0x0F);
        vga_crtc_w(0x12, 31);  // VDisp = 32
        vga_crtc_w(0x13, 8);   // Pitch = 8*8 = 64 bytes

        // Write linear Chain-4 pixels at 0xA0000
        for (int y = 0; y < 32; ++y) {
            for (int x = 0; x < 64; x += 4) {
                uint32_t w = uint32_t((x + y) & 0xFF) |
                             (uint32_t((x + 1 + y) & 0xFF) << 8) |
                             (uint32_t((x + 2 + y) & 0xFF) << 16) |
                             (uint32_t((x + 3 + y) & 0xFF) << 24);
                isa_mem_w(0xA0000u + y * 64u + x, w, 0xF);
            }
        }
        FrameBuf fb;
        capture_frame(fb, 64, 32, true);
        uint8_t r, g, b;
        fb.get(17, 9, r, g, b);
        uint8_t exp_idx = static_cast<uint8_t>((17 + 9) & 0xFF);
        check(r == exp_idx && g == static_cast<uint8_t>(255 - exp_idx), "VGA Mode 13h Chain-4 scanout pixel exact");

        // Switch to Planar Mode X (Chain-4 OFF, O/E OFF) and write 4 distinct plane stripes!
        vga_seq_w(0x04, 0x06); // Unchained Mode X
        vga_gc_w(0x05, 0x00);
        vga_gc_w(0x08, 0xFF);
        const uint8_t modex_col[4] = {0x10, 0x50, 0xA0, 0xE0};
        for (int p = 0; p < 4; ++p) {
            vga_seq_w(0x02, static_cast<uint8_t>(1u << p));
            for (int off = 0; off < 16 * 32; off += 4) {
                uint32_t w = uint32_t(modex_col[p]) * 0x01010101u;
                isa_mem_w(0xA0000u + off, w, 0xF);
            }
        }
        capture_frame(fb, 64, 32, true);
        bool modex_ok = true;
        for (int p = 0; p < 4; ++p) {
            fb.get(8 + p, 5, r, g, b);
            if (r != modex_col[p]) modex_ok = false;
        }
        check(modex_ok, "VGA Planar Mode X 4-plane interleaved pixels exact");
    }

    // -------------------------------------------------------------------------
    // Test 6: MGA PW8, PW16 (565 + Bayer Dither), BUYUV, RSTR ROP, IDUMP, CRTCEXT4 Bank
    // -------------------------------------------------------------------------
    void test_mga_pw8_pw16_misc() {
        printf("--- Test 6: MGA PW8, PW16 (565+Dither), BUYUV, RSTR, IDUMP & CRTCEXT4 ---\n");
        // 1) PW8 + CRTCEXT4 VBE 64 KB Bank + IDUMP
        set_mga_mode(64, 32, 8);
        dac_w(0x00, 0);
        for (int i = 0; i < 256; ++i) {
            dac_w(0x01, static_cast<uint8_t>(i));
            dac_w(0x01, static_cast<uint8_t>(i));
            dac_w(0x01, static_cast<uint8_t>(i));
        }
        // CRTCEXT4 bank 1 -> WRAM byte 0x10000
        vga_ext_w(0x04, 0x01);
        pci_mem_w(0x000A0000u, 0xCAFEBABEu);
        check(pci_mem_r(BAR1_BASE + 0x10000u) == 0xCAFEBABEu, "CRTCEXT4 64 KB VBE bank 1 -> WRAM 0x10000");
        vga_ext_w(0x04, 0x00);

        // BLK solid fill + RSTR XOR ROP in PW8
        mga_w(0x1C24, 0x5A5A5A5Au);
        mga_w(0x1C00, 0x00003844u); // TRAP, ATYPE=BLK(4), solid, arzero, sgnzero
        mga_w(0x1C84, (64u << 16) | 0u);
        mga_w(0x1D88, (0u << 16) | 32u);
        wait_storm_idle();

        mga_w(0x1C24, 0x0F0F0F0Fu);
        mga_w(0x1C00, 0x00063814u); // TRAP, ATYPE=RSTR(1), BOP=XOR(6), solid, arzero, sgnzero
        mga_w(0x1C84, (16u << 16) | 0u);
        mga_w(0x1D88, (0u << 16) | 4u);
        wait_storm_idle();

        // IDUMP readback of first 4 pixels (0x5A ^ 0x0F = 0x55)
        mga_w(0x1E54, 0x00000004u); // DMA_BLIT
        mga_w(0x1C00, 0x0000000Au); // IDUMP
        mga_w(0x1C84, (3u << 16) | 0u);
        mga_w(0x1D88, (0u << 16) | 1u);
        uint32_t idump_v = mga_r(0x0000);
        wait_storm_idle();
        check(idump_v == 0x55555555u, "PW8 BLK + RSTR XOR ROP + IDUMP readback == 0x55555555");

        FrameBuf fb;
        capture_frame(fb, 64, 32, true);
        uint8_t r, g, b;
        fb.get(2, 1, r, g, b);
        check(r == 0x55, "MGA PW8 scanout pixel exact");

        // 2) PW16 (565) + BUYUV (YUY2 -> RGB) + Gouraud 4x4 Bayer Dither
        set_mga_mode(64, 32, 16);
        mga_w(0x1E54, 0x00000004u); // DMA_BLIT
        // ILOAD BUYUV (bltmod=6) 4x2 pure white Y=235, U=128, V=128
        mga_w(0x1C00, 0x00000009u | (6u << 25));
        mga_w(0x1C84, (3u << 16) | 0u);
        mga_w(0x1D88, (0u << 16) | 2u);
        uint32_t yuy2_white = 235u | (128u << 8) | (235u << 16) | (128u << 24);
        for (int i = 0; i < 4; ++i) mga_w(0x0000, yuy2_white);
        wait_storm_idle();

        // Gouraud ramp with 4x4 Bayer dither in PW16 565 (R=132 -> triggers Bayer pattern across 4x4!)
        mga_w(0x1C00, 0x00003874u); // TRAP, ATYPE=I(7), solid, arzero, sgnzero
        mga_w(0x1CD0, 132u << 15); mga_w(0x1CD8, 0); mga_w(0x1CDC, 0);
        mga_w(0x1CE0, 64u  << 15); mga_w(0x1CE8, 0); mga_w(0x1CEC, 0);
        mga_w(0x1CF0, 196u << 15); mga_w(0x1CF8, 0); mga_w(0x1CFC, 0);
        mga_w(0x1C84, (16u << 16) | 8u);
        mga_w(0x1D88, (8u << 16) | 8u);
        wait_storm_idle();

        capture_frame(fb, 64, 32, true);
        fb.get(1, 0, r, g, b);
        check(r > 240 && g > 240 && b > 240, "PW16 BUYUV YUY2->RGB white conversion verified");
        uint8_t r0, g0, b0, r1, g1, b1;
        fb.get(8, 8, r0, g0, b0);   // Bayer(0,0) = 0
        fb.get(10, 11, r1, g1, b1); // Bayer(2,3) = 13 -> bumps R5 by +1!
        check(r1 > r0, "PW16 565 Gouraud 4x4 ordered Bayer dither verified");
        mga_w(0x1E54, 0x00000000u);
    }

    // -------------------------------------------------------------------------
    // Test 7: MGA PW24 Packed-24 RGB888 2D Showcase (320x240) -> p1e_storm_2d_pw24.png
    // -------------------------------------------------------------------------
    void test_storm_2d_pw24() {
        printf("--- Test 7: MGA PW24 Packed-24 2D Showcase (320x240) ---\n");
        std::fill(wram.begin(), wram.begin() + 131072, 0);
        set_mga_mode(320, 240, 24);
        dac_xw(0x06, 0x00); // Cursor off
        mga_w(0x1E54, 0x00000000u); // OPMODE = DMA_GENERAL (00)

        uint64_t blk_before = blk_burst8_cnt;

        // 1) DMA_GENERAL 4-tag packet: BLK solid navy backdrop (320x240)
        // Tags: FCOL(0x09), DWGCTL(0x00), FXBNDRY(0x21), YDSTLEN+EXEC(0x62)
        uint32_t hdr = 0x09u | (0x00u << 8) | (0x21u << 16) | (0x62u << 24);
        mga_w(0x0000, hdr);
        mga_w(0x0000, 0x00101830u); // FCOL: deep navy RGB(16,24,48)
        mga_w(0x0000, 0x00003844u); // TRAP, ATYPE=BLK(4), solid, arzero, sgnzero
        mga_w(0x0000, (320u << 16) | 0u);
        mga_w(0x0000, (0u << 16) | 240u);
        wait_storm_idle();
        check(blk_burst8_cnt > blk_before, "PW24 BLK (ATYPE=4) emitted 8-beat 64-byte DDR3 bursts");

        // 2) BLK 8x8 Patterned Rectangle (checkerboard + diagonal hatch, opaque & TRANSC)
        mga_w(0x1C10, 0xCC33CC33u); // PAT0
        mga_w(0x1C14, 0x33CC33CCu); // PAT1
        mga_w(0x1C24, 0x00F0C020u); // FCOL: gold
        mga_w(0x1C20, 0x00284068u); // BCOL: steel blue
        mga_w(0x1C00, 0x10003044u); // TRAP, ATYPE=BLK(4), pattern=1, solid=0, arzero, sgnzero
        mga_w(0x1C84, (140u << 16) | 16u);
        mga_w(0x1D88, (36u << 16) | 84u);
        wait_storm_idle();

        // Transparent (TRANSC=1) diagonal pattern overlay inside top-right box
        mga_w(0x1C10, 0x81422418u);
        mga_w(0x1C14, 0x18244281u);
        mga_w(0x1C24, 0x00FF5080u); // FCOL: pink-coral
        mga_w(0x1C00, 0x30003044u); // TRAP, BLK, pattern=1, transc=1
        mga_w(0x1C84, (140u << 16) | 16u);
        mga_w(0x1D88, (36u << 16) | 84u);
        wait_storm_idle();

        // 3) Clipped ILOAD 1bpp text glyphs (both BMONOWF MSB and BMONOLEF LSB!)
        // Header banner (unclipped)
        storm_draw_text_iload(16, 10, "MGA-2064W PW24 PACKED-24 2D ENGINE", 0x0000FFFFu, 0x00101830u, true, false);
        // Clipped ILOAD box: clip X to [28..128], draw text starting at X=16 (left-clipped & right-clipped!)
        mga_w(0x1C24, 0x00203048u);
        mga_w(0x1C00, 0x00003844u);
        mga_w(0x1C84, (132u << 16) | 24u);
        mga_w(0x1D88, (132u << 16) | 28u);
        wait_storm_idle();

        mga_w(0x1C80, (128u << 16) | 28u); // CXLEFT=28, CXRIGHT=128
        storm_draw_text_iload(16, 136, "CLIPPED BMONOWF!", 0x0040FF60u, 0x00000000u, true, false);
        storm_draw_text_iload(20, 148, "BMONOLEF LSB OK!", 0x00FFE040u, 0x00000000u, true, true);
        // Restore full clipper
        mga_w(0x1C80, (319u << 16) | 0u);
        check((mga_r(0x1E10) & 0x3Fu) == 32u, "Clipped ILOAD consumed exact Total DWORD count (BFIFO empty)");

        // 4) Overlapping 4-Quadrant BITBLT test!
        // Draw a 32x24 multi-colored quadrant sprite at (180, 40)
        auto rect_pw24 = [&](int x0, int y0, int w, int h, uint32_t col) {
            mga_w(0x1C24, col);
            mga_w(0x1C00, 0x00003844u); // BLK solid
            mga_w(0x1C84, static_cast<uint32_t>(((x0 + w) << 16) | x0));
            mga_w(0x1D88, static_cast<uint32_t>((y0 << 16) | h));
            wait_storm_idle();
        };
        rect_pw24(180, 40, 16, 12, 0x00FF2020u); // TL Red
        rect_pw24(196, 40, 16, 12, 0x0020FF20u); // TR Green
        rect_pw24(180, 52, 16, 12, 0x002060FFu); // BL Blue
        rect_pw24(196, 52, 16, 12, 0x00FFFF20u); // BR Yellow

        auto do_bitblt = [&](int sx, int sy, int dx, int dy, int w, int h, bool rev_x, bool rev_y) {
            uint32_t sgn = (rev_x ? 2u : 0u) | (rev_y ? 4u : 0u);
            int src_x = rev_x ? (sx + w - 1) : sx;
            int src_y = rev_y ? (sy + h - 1) : sy;
            int dst_y = rev_y ? (dy + h - 1) : dy;
            int32_t spitch = rev_y ? -320 : 320;
            mga_w(0x1C00, 0x00000008u | (2u << 25)); // BITBLT, RPL, BFCOL
            mga_w(0x1C58, sgn);
            mga_w(0x1C6C, static_cast<uint32_t>(src_y * 320 + src_x)); // AR3
            mga_w(0x1C74, static_cast<uint32_t>(spitch) & 0x3FFFFu);   // AR5
            mga_w(0x1C84, static_cast<uint32_t>(((dx + w - 1) << 16) | dx)); // FXBNDRY inclusive
            mga_w(0x1D88, static_cast<uint32_t>((dst_y << 16) | h));   // YDSTLEN + EXEC
            wait_storm_idle();
        };
        // Overlap down-right (must use rev_x=1, rev_y=1!)
        do_bitblt(180, 40, 192, 48, 32, 24, true, true);
        // Copy right-to-left overlapping left-up (rev_x=0, rev_y=0)
        do_bitblt(192, 48, 248, 40, 32, 24, false, false);
        // Copy with X-/Y+ (rev_x=1, rev_y=0) and X+/Y- (rev_x=0, rev_y=1)
        do_bitblt(248, 40, 260, 40, 32, 24, true, false);
        do_bitblt(260, 40, 260, 72, 32, 24, false, true);

        // 5) AUTOLINE_CLOSE 16-ray Starburst via DMA_VECTOR + AUTOLINE (all 8 octants!)
        int cx = 230, cy = 170;
        const uint32_t ray_cols[4] = {0x00FF4040u, 0x0040FF40u, 0x0040C0FFu, 0x00FFFF40u};
        for (int i = 0; i < 16; ++i) {
            double ang = i * 3.14159265358979 / 8.0;
            int ex = cx + static_cast<int>(std::round(std::cos(ang) * 56.0));
            int ey = cy + static_cast<int>(std::round(std::sin(ang) * 56.0));
            mga_w(0x1C24, ray_cols[i & 3]);
            mga_w(0x1C00, 0x00000803u); // AUTOLINE_CLOSE(3), RPL, solid
            mga_w(0x1C40, static_cast<uint32_t>((cy << 16) | cx));
            mga_w(0x1D44, static_cast<uint32_t>((ey << 16) | ex)); // XYEND + EXEC
            wait_storm_idle();
        }
        // Also draw a polyline box around the starburst using DMA_VECTOR (OPMODE[3:2]=10)
        mga_w(0x1C24, 0x00FFFFFFu);
        mga_w(0x1C00, 0x00000803u);
        mga_w(0x1E54, 0x00000008u); // DMA_VECTOR
        mga_w(0x0000, 0x00000001u); // bit0=1 (XYSTRT), bits1..4=0 (XYEND+EXEC)
        mga_w(0x0000, (108u << 16) | 164u);
        mga_w(0x0000, (108u << 16) | 296u);
        mga_w(0x0000, (232u << 16) | 296u);
        mga_w(0x0000, (232u << 16) | 164u);
        mga_w(0x0000, (108u << 16) | 164u);
        mga_w(0x1E54, 0x00000000u); // Reset DMA_VECTOR count
        wait_storm_idle();

        storm_draw_text_iload(16, 180, "PW24 3*X LANE OK", 0x00FFFFFFu, 0x00101830u, true, false);
        storm_draw_text_iload(16, 196, "4-QUAD BITBLT OK", 0x0080FFFFu, 0x00101830u, true, false);
        storm_draw_text_iload(16, 212, "AUTOLINE 8-OCT OK", 0x00FFFF80u, 0x00101830u, true, false);

        FrameBuf fb;
        capture_frame(fb, 320, 240, true);
        fb.save_ppm("/tmp/pentium_shots/p1e_storm_2d_pw24.ppm");

        // Pixel-verify packed-24 RGB888 outputs across all primitives
        uint8_t r, g, b;
        fb.get(4, 4, r, g, b); // Navy backdrop RGB(16,24,48)
        check(r == 16 && g == 24 && b == 48, "PW24 BLK solid backdrop pixel exact");

        // Check overlapping BITBLT preserved TL Red (at 192+2, 48+2) and BR Yellow (at 192+24, 48+18)
        fb.get(194, 50, r, g, b);
        check(r == 0xFF && g == 0x20 && b == 0x20, "PW24 overlapping BITBLT (rev X/Y) TL red exact");
        fb.get(216, 66, r, g, b);
        check(r == 0xFF && g == 0xFF && b == 0x20, "PW24 overlapping BITBLT (rev X/Y) BR yellow exact");

        // Check left-clipped ILOAD did NOT draw at X=18 (outside CXLEFT=28!)
        fb.get(18, 138, r, g, b);
        check(r == 16 && g == 24 && b == 48, "PW24 ILOAD CXLEFT clip respected");

        // Check starburst center & horizontal/vertical rays & DMA_VECTOR white frame
        fb.get(230 + 30, 170, r, g, b);
        check(r == 0xFF && g == 0x40 && b == 0x40, "PW24 AUTOLINE 0-deg ray exact");
        fb.get(164, 108, r, g, b);
        check(r == 0xFF && g == 0xFF && b == 0xFF, "PW24 DMA_VECTOR polyline corner exact");
    }

    // -------------------------------------------------------------------------
    // Test 8: 3D Intersecting Z-Buffered Gouraud Triangles + 2D HUD + TVP3026 64x64 XGA XOR Cursor
    //         -> p1e_storm_3d_zbuf_cursor.png & latest.png
    // -------------------------------------------------------------------------
    void test_storm_3d_zbuf_cursor() {
        printf("--- Test 8: 3D Z-Buffered Gouraud Triangles + TVP3026 XGA XOR Cursor (320x240) ---\n");
        std::fill(wram.begin(), wram.begin() + 262144, 0);
        set_mga_mode(320, 240, 32);

        // 1) Clear 16-bit Z-buffer at ZORG = 0x100000 to 0xFFFF using STORM BLK fill (PW16)!
        const uint32_t ZORG_BYTES = 0x00100000u;
        mga_w(0x1C0C, ZORG_BYTES);     // ZORG
        mga_w(0x1C04, 0x40000001u);    // Temporarily PW16 for fast Z-clear
        mga_w(0x1C94, ZORG_BYTES / 2); // YDSTORG in 16-bit pixels
        mga_w(0x1C9C, ZORG_BYTES / 2 + 320u * 240u); // YBOT covers Z-buffer
        mga_w(0x1C24, 0xFFFFFFFFu);    // Z = 0xFFFF (far plane)
        mga_w(0x1C00, 0x00003844u);    // BLK solid
        mga_w(0x1C84, (320u << 16) | 0u);
        mga_w(0x1D88, (0u << 16) | 240u);
        wait_storm_idle();

        // Restore PW32 framebuffer at YDSTORG = 0
        mga_w(0x1C04, 0x40000002u);    // PW32
        mga_w(0x1C94, 0x00000000u);
        mga_w(0x1C9C, 320u * 240u);

        // 2) Gouraud vertical gradient sky/space backdrop (ATYPE=I)
        mga_w(0x1C00, 0x00003874u); // TRAP, ATYPE=I(7), solid, arzero, sgnzero
        mga_w(0x1CD0, 12u << 15); mga_w(0x1CD8, 0); mga_w(0x1CDC, 0x00000800u); // R 12->27
        mga_w(0x1CE0, 18u << 15); mga_w(0x1CE8, 0); mga_w(0x1CEC, 0x00001000u); // G 18->48
        mga_w(0x1CF0, 44u << 15); mga_w(0x1CF8, 0); mga_w(0x1CFC, 0x00002000u); // B 44->104
        mga_w(0x1C84, (320u << 16) | 0u);
        mga_w(0x1D88, (0u << 16) | 240u);
        wait_storm_idle();

        // Subtle 2D floor grid lines in lower third
        for (int gx = 20; gx < 320; gx += 30) {
            mga_w(0x1C24, 0x00283C5Cu);
            mga_w(0x1C00, 0x00000803u);
            mga_w(0x1C40, (239u << 16) | static_cast<uint32_t>(gx));
            mga_w(0x1D44, (175u << 16) | static_cast<uint32_t>(160 + (gx - 160) / 2));
            wait_storm_idle();
        }

        // 3) Render TWO INTERSECTING 3D Gouraud-Shaded Z-Buffered Triangles (ZMODE = ZLT = 4)
        // Triangle A: Red(top-left, Z=0x2000 near) -> Green(bottom-left, Z=0x3000 near) -> Blue(right, Z=0xC000 far)
        Vertex3D triA0 = {  50.0,  42.0,  8192.0, 255.0,  30.0,  30.0 };
        Vertex3D triA1 = {  42.0, 206.0, 12288.0,  30.0, 255.0,  40.0 };
        Vertex3D triA2 = { 276.0, 134.0, 49152.0,  30.0,  80.0, 255.0 };
        storm_draw_triangle_zi(triA0, triA1, triA2, 4);

        // Triangle B: Yellow(top-right, Z=0x2000 near) -> Magenta(bottom-right, Z=0x3000 near) -> Cyan(left, Z=0xC000 far)
        Vertex3D triB0 = { 268.0,  46.0,  8192.0, 255.0, 240.0,  20.0 };
        Vertex3D triB1 = { 272.0, 208.0, 12288.0, 255.0,  30.0, 240.0 };
        Vertex3D triB2 = {  44.0, 122.0, 49152.0,  20.0, 240.0, 255.0 };
        storm_draw_triangle_zi(triB0, triB1, triB2, 4);

        // 4) Crisp 2D HUD Banner + Border (38 chars * 8 = 304 px centered in 320 px)
        storm_draw_text_iload(8, 8,   "MGA-2064W STORM 3D ZBUF + TVP3026 DAC", 0x00FFFFFFu, 0x00000000u, true);
        storm_draw_text_iload(8, 224, "GOURAUD S8.15 + 16B ZLT + XGA XOR CUR", 0x00FFE060u, 0x00000000u, true);

        // 5) Program TI TVP3026 64x64 XGA Hardware Cursor (SLAS098B Table 9)
        // Mode 10 (XGA): 00=Col0 (black), 01=Col1 (white), 10=Transparent, 11=1's-complement XOR!
        dac_w(0x04, 0x01); // Cursor palette entry 1 = Col0 (black outline)
        dac_w(0x05, 0x00); dac_w(0x05, 0x00); dac_w(0x05, 0x00);
        // Entry 2 = Col1 (bright white arrow fill)
        dac_w(0x05, 0xFF); dac_w(0x05, 0xFF); dac_w(0x05, 0xFF);

        uint8_t p0[512], p1[512];
        // Initialize entire 64x64 cursor to 10 (Transparent: p1=1, p0=0)
        memset(p0, 0x00, 512);
        memset(p1, 0xFF, 512);
        auto set_cpx = [&](int cx, int cy, uint8_t code) {
            if (cx < 0 || cx >= 64 || cy < 0 || cy >= 64) return;
            int idx = cy * 8 + (cx >> 3);
            uint8_t bit = static_cast<uint8_t>(1u << (7 - (cx & 7)));
            if (code & 1) p0[idx] |= bit; else p0[idx] &= ~bit;
            if (code & 2) p1[idx] |= bit; else p1[idx] &= ~bit;
        };
        // Draw classic arrow in top-left quadrant (cx,cy in 0..22): Col0 outline, Col1 white fill
        for (int y = 0; y < 22; ++y) {
            int w = (y < 15) ? (y + 1) : ((y < 18) ? 7 : 4);
            for (int x = 0; x < w; ++x) {
                bool edge = (x == 0 || x == w - 1 || y == 0 || y == 21 || (y == 14 && x >= 6));
                set_cpx(x, y, edge ? 0 : 1);
            }
        }
        // Draw prominent 1's-complement XOR crosshair/ring reticle centered at (32, 32) (code = 3 = 11!)
        for (int d = 14; d <= 50; ++d) {
            for (int t = -1; t <= 1; ++t) {
                set_cpx(d, 32 + t, 3); // Horizontal XOR bar
                set_cpx(32 + t, d, 3); // Vertical XOR bar
            }
        }
        for (int y = 16; y <= 48; ++y) {
            for (int x = 16; x <= 48; ++x) {
                int r2 = (x - 32) * (x - 32) + (y - 32) * (y - 32);
                if (r2 >= 180 && r2 <= 256) set_cpx(x, y, 3); // Circular XOR ring
            }
        }

        // Write 512B Plane 0 and 512B Plane 1 to TVP3026 Cursor RAM (0x0B)
        for (int blk = 0; blk < 4; ++blk) {
            dac_xw(0x06, static_cast<uint8_t>(blk << 2)); // cur_ram_hi = blk, cursor off while loading
            dac_w(0x00, 0x00);
            for (int i = 0; i < 256; ++i) {
                uint8_t val = (blk < 2) ? p0[blk * 256 + i] : p1[(blk - 2) * 256 + i];
                dac_w(0x0B, val);
            }
        }

        // First capture WITHOUT cursor to verify exact Gouraud + Z-buffer reference pixels!
        FrameBuf fb_nocur;
        capture_frame(fb_nocur, 320, 240, true);

        // Verify Z-buffer intersection:
        // At (100, 125): Triangle A is nearer (Z ~ 19k) than Triangle B (Z ~ 39k) -> TriA wins (greenish-red, NOT cyan)
        // At (220, 125): Triangle B is nearer (Z ~ 19k) than Triangle A (Z ~ 39k) -> TriB wins (yellow-magenta, NOT blue)
        uint8_t ra, ga, ba, rb, gb, bb;
        fb_nocur.get(100, 125, ra, ga, ba);
        fb_nocur.get(220, 125, rb, gb, bb);
        check(ra > 80 && ga > 80 && ba < 120, "3D Z-buffer left side of intersection shows nearer Triangle A");
        check(rb > 180 && gb > 80 && bb > 80, "3D Z-buffer right side of intersection shows nearer Triangle B");
        // Verify smooth Gouraud shading across Triangle A (left-top redder than left-bottom greener)
        uint8_t rt, gt, bt, rbot, gbot, bbot;
        fb_nocur.get(64, 72, rt, gt, bt);
        fb_nocur.get(64, 180, rbot, gbot, bbot);
        check(rt > gt && gbot > rbot, "3D Gouraud S8.15 R/G/B smooth vertex gradient verified");

        // Now enable TVP3026 XGA cursor (0x02) centered right over the 3D Z-intersection seam!
        // Cursor top-left at (128, 92) -> CUR_X = 128 + 64 = 192, CUR_Y = 92 + 64 = 156
        dac_w(0x0C, 192 & 0xFF); dac_w(0x0D, (192 >> 8) & 0x0F);
        dac_w(0x0E, 156 & 0xFF); dac_w(0x0F, (156 >> 8) & 0x0F);
        dac_xw(0x06, 0x02); // XGA mode

        FrameBuf fb_cur;
        capture_frame(fb_cur, 320, 240, true);
        fb_cur.save_ppm("/tmp/pentium_shots/p1e_storm_3d_zbuf_cursor.ppm");

        // Verify XGA Cursor pixels:
        // 1) Col0 black outline at top-left (128, 92) -> cx=0, cy=0
        uint8_t cr, cg, cb;
        fb_cur.get(128, 92, cr, cg, cb);
        check(cr == 0 && cg == 0 && cb == 0, "TVP3026 XGA cursor Col0 black outline exact");
        // 2) Col1 white interior at (128+2, 92+5) -> cx=2, cy=5
        fb_cur.get(130, 97, cr, cg, cb);
        check(cr == 255 && cg == 255 && cb == 255, "TVP3026 XGA cursor Col1 white interior exact");
        // 3) Transparent pixel at (128+55, 92+5) -> unchanged from fb_nocur
        uint8_t nr, ng, nb;
        fb_nocur.get(183, 97, nr, ng, nb);
        fb_cur.get(183, 97, cr, cg, cb);
        check(cr == nr && cg == ng && cb == nb, "TVP3026 XGA cursor transparent pixel untouched");
        // 4) 1's-complement XOR crosshair center at (128+32, 92+32) = (160, 124) -> exact (~nr, ~ng, ~nb)!
        fb_nocur.get(160, 124, nr, ng, nb);
        fb_cur.get(160, 124, cr, cg, cb);
        check(cr == static_cast<uint8_t>(~nr) &&
              cg == static_cast<uint8_t>(~ng) &&
              cb == static_cast<uint8_t>(~nb),
              "TVP3026 XGA cursor 1's-complement XOR pixel exact");

        check(scan_burst_cnt > 0, "Dual-line DDR3 burst scanout emitted burstcnt>=8 bursts");
    }

    // -------------------------------------------------------------------------
    // Test 9: VGA Mode-X 1-Pixel Smooth Scroll (AR13 + start_addr[0]),
    //         Line Compare + AR10[5] PPM Split-Screen, CR09/CR08 Multi-Scan &
    //         Preset Row Scan, 16-Bit MA[15:0] Wraparound, Planar & 9-Dot Text Pan
    // -------------------------------------------------------------------------
    void test_vga_scroll_split_preset_wrap() {
        printf("--- Test 9: VGA Mode-X 1px Scroll, Line Compare/PPM, CR08/CR09 & 16b MA Wrap ---\n");
        std::fill(wram.begin(), wram.begin() + 65536, 0);

        // 8-bit identity R=idx, G=255-idx, B=(idx*5)&0xFF DAC LUT
        vga_ext_w(0x00, 0x00);
        vga_ext_w(0x01, 0x00);
        vga_ext_w(0x02, 0x00);
        vga_ext_w(0x03, 0x00); // Legacy VGA mode
        dac_xw(0x06, 0x00);    // HW cursor off
        dac_xw(0x1E, 0x08);    // 8-bit DAC
        dac_w(0x02, 0xFF);
        dac_w(0x00, 0);
        for (int i = 0; i < 256; ++i) {
            dac_w(0x01, static_cast<uint8_t>(i));
            dac_w(0x01, static_cast<uint8_t>(255 - i));
            dac_w(0x01, static_cast<uint8_t>((i * 5) & 0xFF));
        }

        // 108 MHz pixel clock for fast Verilator frame capture
        isa_out8(0x3C2, 0x6B);
        dac_xw(0x2C, 0x00); dac_xw(0x2D, 55); dac_xw(0x2D, 46); dac_xw(0x2D, 1);
        for (int i = 0; i < 40; ++i) step_cpu();

        // ---------------------------------------------------------------------
        // A) 320x24 Mode-X (h_disp=640 with double_horiz=1, virtual width 704 = 176 dwords/row)
        //    1-pixel smooth scrolling across 10 consecutive steps (page-flipping +88 dwords!)
        // ---------------------------------------------------------------------
        vga_seq_w(0x01, 0x01); // 8-dot, screen ON
        vga_seq_w(0x04, 0x06); // Unchained Mode-X
        vga_gc_w(0x05, 0x40);
        vga_gc_w(0x06, 0x05);  // Graphics, A0000 64 KB
        vga_gc_w(0x08, 0xFF);
        vga_attr_w(0x10, 0x41);// 256-color graphics, PPM=0
        vga_attr_w(0x13, 0x00);// AR13 = 0
        vga_attr_w(0x14, 0x00);

        vga_crtc_w(0x11, 0x00);
        vga_crtc_w(0x00, 83);  // HTotal = 88*8 = 704 dot clocks
        vga_crtc_w(0x01, 79);  // HDisp  = 80*8 = 640 dot clocks (320 Mode-X logical pixels, double_horiz=1)
        vga_crtc_w(0x04, 81);
        vga_crtc_w(0x05, 84 & 0x1F);
        vga_crtc_w(0x06, 34 - 2); // VTotal = 34
        vga_crtc_w(0x07, 0x10);   // LC[8] = 1 -> Line Compare = 0x1FF (disabled)
        vga_crtc_w(0x08, 0x00);   // Preset Row Scan = 0, Byte Pan = 0
        vga_crtc_w(0x09, 0x00);   // 1 scanline/row
        vga_crtc_w(0x0C, 0x00);
        vga_crtc_w(0x0D, 0x00);
        vga_crtc_w(0x10, 26);     // VSync start = 26
        vga_crtc_w(0x11, 28 & 0x0F); // VSync end = 28
        vga_crtc_w(0x12, 23);     // VDisp = 24
        vga_crtc_w(0x13, 88);     // Pitch = 88 words = 176 planar bytes = 704 Mode-X pixels!
        vga_crtc_w(0x14, 0x00);   // DWord off
        vga_crtc_w(0x17, 0xE3);   // Byte mode on
        vga_crtc_w(0x18, 0xFF);

        auto modex_pixel_fn = [](int vx, int vy) -> uint8_t {
            return static_cast<uint8_t>(((vx * 3 + vy * 17 + 0x29) & 0xFE) | 1);
        };
        auto put_modex_px = [&](uint32_t base_ma, int pitch_ma, int vx, int vy, uint8_t col) {
            uint32_t pln = (base_ma + static_cast<uint32_t>(vy * pitch_ma + (vx >> 2))) & 0xFFFFu;
            int plane = vx & 3;
            uint64_t& qw = wram[pln >> 1];
            int sh = ((pln & 1u) ? 32 : 0) + plane * 8;
            qw = (qw & ~(0xFFull << sh)) | (static_cast<uint64_t>(col) << sh);
        };

        // Populate both dual-page halves (page 0 at +0, page 1 at +88 dwords = +352 px) for rows 2..25
        for (int vy = 0; vy < 24; ++vy) {
            for (int vx = 0; vx < 352; ++vx) {
                uint8_t c = modex_pixel_fn(vx, vy);
                put_modex_px(2 * 176,     176, vx, vy, c);
                put_modex_px(2 * 176 + 88, 176, vx, vy, c);
            }
        }
        // Populate split-screen stationary HUD at MA = 0x0000 (rows 0..1)
        for (int vy = 0; vy < 8; ++vy) {
            for (int vx = 0; vx < 352; ++vx) {
                uint8_t hud = static_cast<uint8_t>((0x80 + ((vx * 7 + vy * 13) & 0x7E)) & 0xFF);
                if (vy < 2 || vy >= 2) {
                    // Only rows 0..1 are unused by top window (top starts at row 2 = MA 352)
                    if (vy < 2) put_modex_px(0, 176, vx, vy, hud);
                }
            }
        }

        FrameBuf fb;
        bool all_scroll_ok = true;
        for (int scrl = 0; scrl < 10; ++scrl) {
            int page = scrl & 1;
            uint16_t start_ma = static_cast<uint16_t>(2 * 176 + (scrl >> 2) + page * 88);
            uint8_t  ar13_val = static_cast<uint8_t>((scrl & 3) * 2);
            vga_crtc_w(0x0D, static_cast<uint8_t>(start_ma & 0xFF));
            vga_crtc_w(0x0C, static_cast<uint8_t>((start_ma >> 8) & 0xFF));
            vga_attr_w(0x13, ar13_val);

            capture_frame(fb, 640, 24, false); // MISC=0x6B: VSync polarity bit7=0 -> active-high vs
            // Check left edge (lx=0), middle (lx=157), and rightmost panned edge (lx=319 -> +1 extra qword!)
            const int test_lx[4] = {0, 1, 157, 319};
            for (int lx : test_lx) {
                uint8_t r0, g0, b0, r1, g1, b1;
                fb.get(lx * 2,     5, r0, g0, b0);
                fb.get(lx * 2 + 1, 5, r1, g1, b1);
                uint8_t exp = modex_pixel_fn(lx + scrl, 5);
                if (r0 != exp || r1 != exp || g0 != static_cast<uint8_t>(255 - exp)) {
                    all_scroll_ok = false;
                }
            }
        }
        check(all_scroll_ok, "Mode-X 1-pixel smooth scroll (AR13=0,2,4,6 + start_addr[0] + extra qword) exact across 0..9 px");

        // ---------------------------------------------------------------------
        // B) Line Compare Split-Screen + AR10[5] PPM=1 vs PPM=0 + CR08[6:5] Byte Panning
        // ---------------------------------------------------------------------
        // Top window starts at row 2 + scrl=7 (start_addr[0]=1, AR13=6) + CR08 byte_pan=1 (+4 px) -> total +11 px pan!
        // Split at scanline 15 (scanlines 0..15 = top scrolled +11 px; scanlines 16..23 = MA 0x0000!)
        for (int vy = 0; vy < 8; ++vy) {
            for (int vx = 0; vx < 352; ++vx) {
                uint8_t hud = static_cast<uint8_t>(0x80 | ((vx * 5 + vy * 11) & 0x7F));
                put_modex_px(0, 176, vx, vy, hud);
            }
        }
        for (int vy = 0; vy < 24; ++vy) {
            for (int vx = 0; vx < 352; ++vx) {
                put_modex_px(10 * 176, 176, vx, vy, modex_pixel_fn(vx, vy));
            }
        }
        uint16_t split_top_ma = static_cast<uint16_t>(10 * 176 + 1); // start_addr[0] = 1 (+4 px)
        vga_crtc_w(0x0C, static_cast<uint8_t>(split_top_ma >> 8));
        vga_crtc_w(0x0D, static_cast<uint8_t>(split_top_ma & 0xFF));
        vga_crtc_w(0x08, 0x20); // CR08[6:5] = 1 (+1 MA byte pan = +4 px), PRS = 0
        vga_attr_w(0x13, 0x06); // AR13 = 6 (+3 px) -> total top pan = 4 + 4 + 3 = 11 px!
        vga_crtc_w(0x07, 0x00); // LC[8] = 0
        vga_crtc_w(0x18, 15);   // Line Compare = 15 (scanlines 0..15 top, 16..23 split!)
        vga_attr_w(0x10, 0x61); // AR10[5] PPM = 1 (suppress byte pan & pel pan after Line Compare!)

        capture_frame(fb, 640, 24, false);
        uint8_t tr, tg, tb, sr0, sg0, sb0, sr1, sg1, sb1;
        fb.get(10 * 2, 15, tr, tg, tb); // Last line before split (y=15): pan = +11 px
        uint8_t exp_top = modex_pixel_fn(10 + 11, 15);
        check(tr == exp_top, "Line Compare scanline 15 (top window) panned +11 px (start_addr[0] + CR08 byte_pan + AR13)");

        fb.get(0,       16, sr0, sg0, sb0); // First line after split (y=16): MA=0, pan=0 (PPM=1)
        fb.get(319 * 2, 23, sr1, sg1, sb1); // Bottom-right of split (y=23, lx=319)
        uint8_t exp_s0 = static_cast<uint8_t>(0x80 | ((0 * 5 + 0 * 11) & 0x7F));
        uint8_t exp_s1 = static_cast<uint8_t>(0x80 | ((319 * 5 + 7 * 11) & 0x7F));
        check(sr0 == exp_s0 && sr1 == exp_s1,
              "Line Compare + AR10[5] PPM=1 split-screen resets MA=0 and forces zero byte/pel pan");

        // Now test PPM = 0 (AR10 = 0x41): start_addr resets to 0, while CR08 byte_pan (+4 px) & AR13 (+3 px) = +7 px remain
        vga_attr_w(0x10, 0x41);
        capture_frame(fb, 640, 24, false);
        fb.get(0, 16, sr0, sg0, sb0);
        uint8_t exp_ppm0 = static_cast<uint8_t>(0x80 | ((7 * 5 + 0 * 11) & 0x7F));
        check(sr0 == exp_ppm0, "Line Compare with AR10[5] PPM=0 resets start_addr=0 while retaining CR08+AR13 (+7 px)");

        // ---------------------------------------------------------------------
        // C) CR09[4:0] Graphics Multi-Scan Repeat (MSL=3 -> 4x) + CR08[4:0] Preset Row Scan (=2)
        // ---------------------------------------------------------------------
        vga_crtc_w(0x0C, static_cast<uint8_t>((10 * 176) >> 8));
        vga_crtc_w(0x0D, static_cast<uint8_t>((10 * 176) & 0xFF));
        vga_crtc_w(0x08, 0x02); // Preset Row Scan = 2 (first logical row repeats 4-2 = 2 scanlines: y=0,1!)
        vga_crtc_w(0x09, 0x03); // Maximum Scan Line = 3 (4 scanlines per logical row in graphics mode!)
        vga_crtc_w(0x07, 0x10);
        vga_crtc_w(0x18, 0xFF); // Disable split
        vga_attr_w(0x13, 0x00);

        capture_frame(fb, 640, 24, false);
        bool prs_msl_ok = true;
        for (int sy = 0; sy < 14; ++sy) {
            int exp_ly = (sy < 2) ? 0 : (1 + (sy - 2) / 4);
            uint8_t pr, pg, pb;
            fb.get(24 * 2, sy, pr, pg, pb);
            if (pr != modex_pixel_fn(24, exp_ly)) prs_msl_ok = false;
        }
        check(prs_msl_ok, "VGA Graphics CR09[4:0]=3 (4x scan repeat) + CR08[4:0]=2 (Preset Row Scan) exact");

        // ---------------------------------------------------------------------
        // D) 16-Bit VGA CRTC MA[15:0] (256 KB Planar / 32,768 Qword) Wraparound
        //    Dirty sentinel garbage placed at wram[0x8000..0x80FF] (>= 256 KB) must NEVER be read!
        // ---------------------------------------------------------------------
        for (uint32_t q = 0x8000u; q < 0x8100u; ++q) {
            wram[q] = 0xDEADDEADDEADDEADull;
        }
        for (int i = 0; i < 640; ++i) {
            uint32_t ma = (0xFFF5u + static_cast<uint32_t>(i)) & 0xFFFFu;
            uint8_t c0 = static_cast<uint8_t>((0x10 + (i & 0x7F)) & 0xFF);
            uint64_t& qw = wram[ma >> 1];
            uint64_t dw = uint64_t(c0) | (uint64_t(c0 + 1) << 8) |
                          (uint64_t(c0 + 2) << 16) | (uint64_t(c0 + 3) << 24);
            if (ma & 1u) qw = (qw & 0x00000000FFFFFFFFull) | (dw << 32);
            else         qw = (qw & 0xFFFFFFFF00000000ull) | dw;
        }
        vga_crtc_w(0x08, 0x00);
        vga_crtc_w(0x09, 0x00);
        vga_crtc_w(0x0C, 0xFF);
        vga_crtc_w(0x0D, 0xF5); // Odd MA = 0xFFF5 -> wraps across 0xFFFF -> 0x0000 mid-scanline on row 0!
        vga_attr_w(0x13, 0x02); // +1 px pan across the 0xFFFF -> 0x0000 seam!

        capture_frame(fb, 640, 24, false);
        bool wrap_ok = true;
        for (int lx = 0; lx < 120; ++lx) {
            int tot_px = lx + 1; // +1 px from AR13=2
            int ma_idx = tot_px >> 2;
            int plane  = tot_px & 3;
            uint8_t exp_c = static_cast<uint8_t>(((0x10 + (ma_idx & 0x7F)) & 0xFF) + plane);
            uint8_t wr, wg, wb;
            fb.get(lx * 2, 0, wr, wg, wb);
            if (wr != exp_c || wr == 0xAD || wr == 0xDE) wrap_ok = false;
        }
        // Also verify row 1 (starts at (0xFFF5 + 176) & 0xFFFF = 0x00A5, wrapped cleanly into low VRAM)
        uint8_t r_row1, g_row1, b_row1;
        fb.get(4 * 2, 1, r_row1, g_row1, b_row1);
        uint8_t exp_row1 = static_cast<uint8_t>(((0x10 + ((176 + 1) & 0x7F)) & 0xFF) + 1);
        check(wrap_ok && (r_row1 == exp_row1),
              "16-bit VGA CRTC MA[15:0] wraps cleanly across 0xFFFF->0x0000 mid-scanline & inter-row (0 WRAM>=256KB noise)");

        // ---------------------------------------------------------------------
        // E) 16-Color Planar (SCAN_VGA_PLANAR) 1-Pixel Pan (start_addr[0]=1 + AR13=5 -> +13 px)
        //    & 9-Dot Text Mode (SR01[0]=0) AR13=8 (0 px) vs AR13=0 (+1 px)
        // ---------------------------------------------------------------------
        std::fill(wram.begin(), wram.begin() + 4096, 0);
        for (int i = 0; i < 16; ++i) vga_attr_w(static_cast<uint8_t>(i), static_cast<uint8_t>(i));
        vga_attr_w(0x10, 0x01); // 16-color planar graphics
        vga_crtc_w(0x13, 45);   // 90 bytes/row = 720 planar pixels virtual width
        auto pln16_col = [](int x) -> uint8_t { return static_cast<uint8_t>((x * 3 + 5) & 0x0F); };
        for (int x = 0; x < 720; ++x) {
            uint8_t c = pln16_col(x);
            uint32_t byte_off = static_cast<uint32_t>(x >> 3);
            uint8_t bit = static_cast<uint8_t>(1u << (7 - (x & 7)));
            uint64_t& qw = wram[byte_off >> 1];
            int base_sh = (byte_off & 1u) ? 32 : 0;
            for (int p = 0; p < 4; ++p) {
                if (c & (1u << p)) qw |= (static_cast<uint64_t>(bit) << (base_sh + p * 8));
            }
        }
        vga_crtc_w(0x0C, 0x00);
        vga_crtc_w(0x0D, 0x01); // start_addr = 1 (+8 planar pixels)
        vga_attr_w(0x13, 0x05); // AR13 = 5 (+5 planar pixels) -> total +13 pixels!
        capture_frame(fb, 640, 24, false);
        bool pln_pan_ok = true;
        const int pln_xs[4] = {0, 7, 311, 639};
        for (int px : pln_xs) {
            uint8_t pr, pg, pb;
            fb.get(px, 0, pr, pg, pb);
            if (pr != pln16_col(px + 13)) pln_pan_ok = false;
        }
        check(pln_pan_ok, "16-color Planar (SCAN_VGA_PLANAR) start_addr[0]=1 + AR13=5 (+13 px) exact to x=639");

        // 9-dot VGA Text Mode (720 px = 80x9): AR13=8 -> 0 px pan, AR13=0 -> +1 px pan!
        std::fill(wram.begin(), wram.begin() + 4096, 0);
        vga_seq_w(0x02, 0x04);
        vga_seq_w(0x04, 0x06);
        vga_gc_w(0x05, 0x00);
        vga_gc_w(0x06, 0x04);
        // Glyph 0x01: vertical 1-pixel bar at column 1 (0x40 -> bit 6: x=1 is FG=15, x=0,2..8 are BG=0)
        for (int r = 0; r < 16; r += 4) isa_mem_w(0xA0000u + 1u * 32u + r, 0x40404040u, 0xF);
        vga_seq_w(0x01, 0x00); // 9-dot mode (SR01[0]=0)!
        vga_seq_w(0x02, 0x03);
        vga_seq_w(0x04, 0x02);
        vga_gc_w(0x05, 0x10);
        vga_gc_w(0x06, 0x0E);
        vga_attr_w(0x10, 0x04); // Text mode, line_gfx=1
        vga_crtc_w(0x09, 0x0F);
        vga_crtc_w(0x0C, 0x00);
        vga_crtc_w(0x0D, 0x00);
        vga_crtc_w(0x13, 40);
        for (int c = 0; c < 82; c += 2) isa_mem_w(0xB8000u + c * 2, 0x0F010F01u, 0xF);

        vga_attr_w(0x13, 0x08); // IBM VGA 9-dot text default: AR13=8 -> 0 px pan (bar sits at x=1)
        capture_frame(fb, 720, 24, false);
        uint8_t tx0_r, tx0_g, tx0_b, tx1_r, tx1_g, tx1_b;
        fb.get(0, 2, tx0_r, tx0_g, tx0_b);
        fb.get(1, 2, tx1_r, tx1_g, tx1_b);
        check(tx0_r == 0 && tx1_r == 0x0F, "9-dot VGA Text AR13=8 produces 0-pixel pan (BIOS Mode 03h compatible)");

        vga_attr_w(0x13, 0x00); // IBM VGA 9-dot text: AR13=0 -> +1 px pan (bar shifts left to x=0!)
        capture_frame(fb, 720, 24, false);
        fb.get(0, 2, tx0_r, tx0_g, tx0_b);
        fb.get(1, 2, tx1_r, tx1_g, tx1_b);
        check(tx0_r == 0x0F && tx1_r == 0, "9-dot VGA Text AR13=0 shifts left by +1 pixel");
    }
};

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    MatroxHarness tb;

    tb.test_pci_rom_hstreg();
    tb.test_tvp3026_edid();
    tb.test_vga_planar_alu();
    tb.test_vga_text_mode();
    tb.test_vga_mode13h_and_modex();
    tb.test_mga_pw8_pw16_misc();
    tb.test_storm_2d_pw24();
    tb.test_storm_3d_zbuf_cursor();
    tb.test_vga_scroll_split_preset_wrap();

    printf("\n=== Track P1E Verification Summary ===\n");
    printf("Checks PASSED: %d, FAILED: %d\n", tb.tests_pass, tb.tests_fail);
    printf("Stats: cpu_cycles=%llu, BLK_8beat_bursts=%llu, scan_8plus_bursts=%llu\n",
           static_cast<unsigned long long>(tb.cpu_cycles),
           static_cast<unsigned long long>(tb.blk_burst8_cnt),
           static_cast<unsigned long long>(tb.scan_burst_cnt));

    return (tb.tests_fail == 0) ? 0 : 1;
}
