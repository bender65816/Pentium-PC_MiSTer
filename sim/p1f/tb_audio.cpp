// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Self-checking Verilator testbench for Track P1F Dual-Audio Subsystem:
//   - Behavioral 16-bit SDR SDRAM model (CL=2, BL=1, 4 banks, 128 MB map)
//   - ISA PnP (CTL0044), ioctl_rom boot2.rom download + ROM write protection
//   - SB16 DSP v4.05 (16-bit stereo auto-init DMA5 + 4-bit ADPCM + 0xE0/E1/E2)
//   - YMF262 OPL3 (4-op FM chord + AdLib timer)
//   - EMU8000 (Chip ID 0x000C, SMALW/SMALR, 4-tap FIR, resonant LPF, EG2, Reverb tail)
//   - ICS GF1 (16-bit DMA7/PIO upload, ping-pong loop, vol ramp IRQ, 0x8F queue)
//   - Simultaneous AUD_BOTH mix + WAV output + RMS/FFT/reverb verification.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "Vaudio_subsys.h"
#include "verilated.h"

static constexpr double PI = 3.14159265358979323846;

// ----------------------------------------------------------------------------
// Behavioral 16-bit JEDEC SDR SDRAM Model (CL=2, BL=1, 4 banks x 8192 rows)
// ----------------------------------------------------------------------------
struct SdramModel {
    // 36 MB backing store (18M x 16-bit words covers ROM + 28 MB EMU RAM + FX + 1 MB GF1)
    static constexpr uint32_t MAX_WORDS = 0x1200000;
    std::vector<uint16_t> mem;
    uint16_t open_row[4];
    bool     row_open[4];
    uint16_t cl_pipe[2];
    bool     cl_valid[2];

    bool saw_pre_all   = false;
    int  ref_count     = 0;
    bool saw_mrs_cl2   = false;
    int  write_count   = 0;
    int  read_count    = 0;

    SdramModel() : mem(MAX_WORDS, 0) {
        // Pre-fill EMU8000 16K-word FX delay tank (0x1000000..0x1003FFF) with
        // non-zero garbage to model uninitialized power-on external SDRAM.
        for (uint32_t i = 0; i < 0x4000; ++i) {
            mem[0x1000000u + i] = (i & 1u) ? 0x7FFFu : 0xDEADu;
        }
        for (int b = 0; b < 4; ++b) { open_row[b] = 0; row_open[b] = false; }
        cl_pipe[0] = cl_pipe[1] = 0;
        cl_valid[0] = cl_valid[1] = false;
    }

    uint16_t tick(bool cke, bool ncs, bool nras, bool ncas, bool nwe,
                  uint8_t ba, uint16_t a, uint16_t dq_o, bool dq_oe,
                  bool dqml, bool dqmh) {
        // Advance 2-cycle JEDEC CL=2 pipeline (after edge N+1, drive DQ for edge N+2)
        cl_pipe[1]  = cl_pipe[0];
        cl_valid[1] = cl_valid[0];
        cl_pipe[0]  = 0;
        cl_valid[0] = false;

        if (cke && !ncs) {
            uint8_t cmd = ((nras ? 1 : 0) << 2) | ((ncas ? 1 : 0) << 1) | (nwe ? 1 : 0);
            switch (cmd) {
                case 0: // MRS
                    if (((a >> 4) & 7) == 2) saw_mrs_cl2 = true;
                    break;
                case 1: // AUTO REFRESH
                    ref_count++;
                    break;
                case 2: // PRECHARGE
                    if (a & 0x400) {
                        saw_pre_all = true;
                        for (int b = 0; b < 4; ++b) row_open[b] = false;
                    } else {
                        row_open[ba & 3] = false;
                    }
                    break;
                case 3: // ACTIVATE
                    open_row[ba & 3] = a & 0x1FFF;
                    row_open[ba & 3] = true;
                    break;
                case 4: // WRITE
                    if (row_open[ba & 3] && dq_oe) {
                        uint32_t col   = (a & 0x3FF) | (((a >> 11) & 1) << 25);
                        uint32_t waddr = ((uint32_t)(ba & 3) << 23) |
                                         ((uint32_t)open_row[ba & 3] << 10) |
                                         (col & 0x3FF);
                        if (waddr < MAX_WORDS) {
                            uint16_t cur = mem[waddr];
                            if (!dqml) cur = (cur & 0xFF00) | (dq_o & 0x00FF);
                            if (!dqmh) cur = (cur & 0x00FF) | (dq_o & 0xFF00);
                            mem[waddr] = cur;
                        }
                        write_count++;
                        if (a & 0x400) row_open[ba & 3] = false;
                    }
                    break;
                case 5: // READ
                    if (row_open[ba & 3]) {
                        uint32_t waddr = ((uint32_t)(ba & 3) << 23) |
                                         ((uint32_t)open_row[ba & 3] << 10) |
                                         (a & 0x3FF);
                        cl_pipe[0]  = (waddr < MAX_WORDS) ? mem[waddr] : 0;
                        cl_valid[0] = true;
                        read_count++;
                        if (a & 0x400) row_open[ba & 3] = false;
                    }
                    break;
                default:
                    break;
            }
        }
        return cl_valid[1] ? cl_pipe[1] : 0;
    }
};

// ----------------------------------------------------------------------------
// Packed Struct Helpers (matching isa_pkg.sv & aud_sdram_pkg.sv bit layouts)
// ----------------------------------------------------------------------------
// isa_req_t: {ior(1), iow(1), memr(1), memw(1), aen(1), addr(24), wdata(32), be(4), dack(8), tc(1)} = 74 bits
// In Verilator VlWide<3>:
//   bit 0: tc, [8:1]: dack, [12:9]: be, [44:13]: wdata, [68:45]: addr,
//   bit 69: aen, 70: memw, 71: memr, 72: iow, 73: ior
static void set_isa_req(VlWide<3>& r, bool ior, bool iow, bool aen,
                        uint32_t addr, uint32_t wdata, uint8_t be,
                        uint8_t dack = 0, bool tc = false) {
    uint64_t lo = (tc ? 1ULL : 0ULL) |
                  ((uint64_t)dack << 1) |
                  ((uint64_t)(be & 0xF) << 9) |
                  ((uint64_t)wdata << 13) |
                  ((uint64_t)(addr & 0x7FFFFULL) << 45);
    uint32_t hi = ((addr >> 19) & 0x1F) |
                  ((aen ? 1U : 0U) << 5) |
                  ((iow ? 1U : 0U) << 8) |
                  ((ior ? 1U : 0U) << 9);
    r[0] = (uint32_t)(lo & 0xFFFFFFFFULL);
    r[1] = (uint32_t)(lo >> 32);
    r[2] = hi;
}

// isa_rsp_t: {claim(1), iochrdy(1), iochk_n(1), rdata(32), irq(16), drq(8)} = 59 bits
//   [7:0]: drq, [23:8]: irq, [55:24]: rdata, 56: iochk_n, 57: iochrdy, 58: claim
struct IsaRsp {
    bool     claim;
    bool     iochrdy;
    bool     iochk_n;
    uint32_t rdata;
    uint16_t irq;
    uint8_t  drq;
};

static IsaRsp get_isa_rsp(uint64_t v) {
    IsaRsp s;
    s.drq     = (uint8_t)(v & 0xFF);
    s.irq     = (uint16_t)((v >> 8) & 0xFFFF);
    s.rdata   = (uint32_t)((v >> 24) & 0xFFFFFFFFULL);
    s.iochk_n = (v >> 56) & 1;
    s.iochrdy = (v >> 57) & 1;
    s.claim   = (v >> 58) & 1;
    return s;
}

// aud_ioctl_rom_t: {download(1), wr(1), byte_addr(20), wdata(16), wide_16(1)} = 39 bits
static uint64_t pack_ioctl_rom(bool dl, bool wr, uint32_t baddr, uint16_t wdata, bool wide16) {
    return (wide16 ? 1ULL : 0ULL) |
           ((uint64_t)wdata << 1) |
           ((uint64_t)(baddr & 0xFFFFF) << 17) |
           ((wr ? 1ULL : 0ULL) << 37) |
           ((dl ? 1ULL : 0ULL) << 38);
}

// aud_pcm_t: {valid_44k1(1), left(24), right(24)} = 49 bits
struct PcmFrame {
    bool    valid;
    int32_t left;
    int32_t right;
};

static PcmFrame get_pcm(uint64_t v) {
    PcmFrame p;
    int32_t r = (int32_t)(v & 0xFFFFFF);
    int32_t l = (int32_t)((v >> 24) & 0xFFFFFF);
    if (r & 0x800000) r |= ~0xFFFFFF;
    if (l & 0x800000) l |= ~0xFFFFFF;
    p.right = r;
    p.left  = l;
    p.valid = (v >> 48) & 1;
    return p;
}

// ----------------------------------------------------------------------------
// Simulation Harness
// ----------------------------------------------------------------------------
struct AudioHarness {
    Vaudio_subsys* dut;
    SdramModel     sdram;
    uint64_t       sdr_ticks = 0;

    // Captured 44.1 kHz stereo PCM buffer
    std::vector<int32_t> cap_l, cap_r;
    bool capturing = false;

    // Optional active DMA feeders
    std::vector<uint8_t>  dma1_buf;
    size_t                dma1_pos = 0;
    bool                  dma1_auto = false;
    bool                  dma1_enable = false;
    uint8_t               dma1_last_rd = 0;
    bool                  dma1_saw_rd = false;

    std::vector<uint8_t>  dma3_buf;
    size_t                dma3_pos = 0;
    bool                  dma3_enable = false;

    std::vector<uint16_t> dma5_buf;
    size_t                dma5_pos = 0;
    bool                  dma5_auto = false;
    bool                  dma5_enable = false;

    std::vector<uint16_t> dma7_buf;
    size_t                dma7_pos = 0;
    bool                  dma7_enable = false;

    // Optional Red Book CD-DA clk_cpu stream feeder
    bool     cdda_feed_en    = false;
    bool     cdda_playing    = false;
    bool     cdda_flush_req  = false;
    uint8_t  cdda_vol_l      = 0xFF;
    uint8_t  cdda_vol_r      = 0xFF;
    uint64_t cdda_sample_idx = 0;
    double   cdda_freq_l     = 1000.0;
    double   cdda_freq_r     = 2000.0;

    AudioHarness() {
        dut = new Vaudio_subsys();
        dut->clk_cpu   = 0;
        dut->pci_ce    = 1;
        dut->clk_aud   = 0;
        dut->clk_sdram = 0;
        dut->rst       = 1;
        dut->soft_rst  = 0;
        dut->aud_mode  = 2; // AUD_BOTH
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
        dut->ioctl_rom = 0;
        dut->cdda_in   = 0;
        dut->sdram_dq_i = 0;
        dut->eval();
    }

    ~AudioHarness() { delete dut; }

    // Advance by 1 clk_sdram cycle (90.3168 MHz); clk_aud = 1/2 (45.1584 MHz);
    // clk_cpu = ~80 MHz (ratio ~8/9 of clk_sdram, pci_ce every 2nd clk_cpu)
    uint64_t cpu_acc = 0;
    uint32_t cpu_cyc = 0;

    void step_sdram(bool service_dma = true) {
        bool aud_edge = ((sdr_ticks & 1) == 0);
        cpu_acc += 8;
        bool cpu_edge = (cpu_acc >= 9);
        if (cpu_edge) cpu_acc -= 9;

        // Rising edge(s)
        if (cpu_edge) {
            bool push_now = cdda_feed_en && (dut->cdda_need_data != 0) && !cdda_flush_req;
            int16_t sl = 0, sr = 0;
            if (push_now) {
                sl = static_cast<int16_t>(std::lrint(24000.0 * std::sin(2.0 * PI * cdda_freq_l * double(cdda_sample_idx) / 44100.0)));
                sr = static_cast<int16_t>(std::lrint(24000.0 * std::sin(2.0 * PI * cdda_freq_r * double(cdda_sample_idx) / 44100.0)));
                cdda_sample_idx++;
            }
            dut->cdda_in = (uint64_t(cdda_flush_req ? 1 : 0) << 50) |
                           (uint64_t(cdda_playing   ? 1 : 0) << 49) |
                           (uint64_t(push_now       ? 1 : 0) << 48) |
                           (uint64_t(uint16_t(sl))           << 32) |
                           (uint64_t(uint16_t(sr))           << 16) |
                           (uint64_t(cdda_vol_l)             <<  8) |
                           uint64_t(cdda_vol_r);
            cdda_flush_req = false;
        }
        dut->clk_sdram = 1;
        if (aud_edge) dut->clk_aud = 1;
        if (cpu_edge) {
            dut->clk_cpu = 1;
            dut->pci_ce  = ((cpu_cyc & 1) == 0) ? 1 : 0;
            cpu_cyc++;
        }

        // Behavioral SDRAM samples signals on posedge clk_sdram
        uint16_t dq_next = sdram.tick(
            dut->sdram_cke, dut->sdram_ncs, dut->sdram_nras,
            dut->sdram_ncas, dut->sdram_nwe,
            dut->sdram_ba, dut->sdram_a, dut->sdram_dq_o, dut->sdram_dq_oe,
            dut->sdram_dqml, dut->sdram_dqmh
        );

        dut->eval();
        dut->sdram_dq_i = dq_next;

        if (aud_edge && capturing) {
            PcmFrame p = get_pcm(dut->pcm_out);
            if (p.valid) {
                cap_l.push_back(p.left);
                cap_r.push_back(p.right);
            }
        }

        // Falling edge(s)
        dut->clk_sdram = 0;
        if (aud_edge) dut->clk_aud = 0;
        if (cpu_edge) dut->clk_cpu = 0;
        dut->eval();

        sdr_ticks++;

        // Service 8237A DMA requests on idle bus when requested
        if (service_dma && cpu_edge && ((cpu_cyc & 1) == 0)) {
            IsaRsp rsp = get_isa_rsp(dut->isa_rsp);
            if (dma1_enable && (rsp.drq & (1 << 1))) {
                if (!dma1_buf.empty() && dma1_pos < dma1_buf.size()) {
                    uint8_t b = dma1_buf[dma1_pos++];
                    if (dma1_auto && dma1_pos >= dma1_buf.size()) dma1_pos = 0;
                    dma_transfer_write(1, b, false);
                } else {
                    // DMA1 read (0xE2 challenge)
                    dma1_last_rd = (uint8_t)(dma_transfer_read(1) & 0xFF);
                    dma1_saw_rd  = true;
                    dma1_enable  = false;
                }
            } else if (dma3_enable && (rsp.drq & (1 << 3))) {
                if (dma3_pos < dma3_buf.size()) {
                    uint8_t b = dma3_buf[dma3_pos++];
                    bool tc = (dma3_pos == dma3_buf.size());
                    dma_transfer_write(3, b, tc);
                    if (tc) dma3_enable = false;
                }
            } else if (dma5_enable && (rsp.drq & (1 << 5))) {
                if (!dma5_buf.empty() && dma5_pos < dma5_buf.size()) {
                    uint16_t w = dma5_buf[dma5_pos++];
                    bool tc = (!dma5_auto && dma5_pos == dma5_buf.size());
                    if (dma5_auto && dma5_pos >= dma5_buf.size()) dma5_pos = 0;
                    dma_transfer_write(5, w, tc);
                }
            } else if (dma7_enable && (rsp.drq & (1 << 7))) {
                if (dma7_pos < dma7_buf.size()) {
                    uint16_t w = dma7_buf[dma7_pos++];
                    bool tc = (dma7_pos == dma7_buf.size());
                    dma_transfer_write(7, w, tc);
                    if (tc) dma7_enable = false;
                }
            }
        }
    }

    // Step until right BEFORE the next rising clk_cpu edge with pci_ce == 1,
    // sample isa_rsp (combinational setup before posedge), then execute that edge.
    IsaRsp step_pci_bus_cycle() {
        while (true) {
            bool aud_edge = ((sdr_ticks & 1) == 0);
            uint64_t next_cpu_acc = cpu_acc + 8;
            bool cpu_edge = (next_cpu_acc >= 9);
            if (cpu_edge && ((cpu_cyc & 1) == 0)) {
                dut->pci_ce = 1;
                dut->eval();
                IsaRsp rsp = get_isa_rsp(dut->isa_rsp);
                step_sdram(false);
                return rsp;
            }
            step_sdram(false);
        }
    }

    void step_cpu_pci() {
        (void)step_pci_bus_cycle();
    }

    void dma_transfer_write(int ch, uint16_t val, bool tc) {
        set_isa_req(dut->isa_req, false, true, true, 0, val, (ch >= 4) ? 0x3 : 0x1,
                    (uint8_t)(1U << ch), tc);
        step_pci_bus_cycle();
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
    }

    uint16_t dma_transfer_read(int ch) {
        set_isa_req(dut->isa_req, true, false, true, 0, 0, (ch >= 4) ? 0x3 : 0x1,
                    (uint8_t)(1U << ch), false);
        IsaRsp rsp = step_pci_bus_cycle();
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
        return (uint16_t)(rsp.rdata & 0xFFFF);
    }

    void reset_and_init() {
        dut->rst = 1;
        for (int i = 0; i < 40; ++i) step_sdram(false);
        dut->rst = 0;
        // Wait for SDRAM 100 us power-up init + M10K reset sweeps (~10,000 clk_sdram cycles)
        for (int i = 0; i < 11000; ++i) step_sdram(false);
    }

    void io_write8(uint16_t port, uint8_t val) {
        uint8_t lane = port & 3;
        uint32_t wd  = (uint32_t)val << (lane * 8);
        uint8_t  be  = (uint8_t)(1U << lane);
        set_isa_req(dut->isa_req, false, true, false, port, wd, be);
        int guard = 0;
        IsaRsp rsp;
        do {
            rsp = step_pci_bus_cycle();
            if (++guard > 2000) {
                std::fprintf(stderr, "TIMEOUT io_write8(0x%04X, 0x%02X)\n", port, val);
                std::exit(1);
            }
        } while (!rsp.iochrdy);
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
        step_pci_bus_cycle();
    }

    uint8_t io_read8(uint16_t port, bool* claimed = nullptr) {
        uint8_t lane = port & 3;
        uint8_t be   = (uint8_t)(1U << lane);
        set_isa_req(dut->isa_req, true, false, false, port, 0, be);
        int guard = 0;
        IsaRsp rsp;
        do {
            rsp = step_pci_bus_cycle();
            if (++guard > 2000) {
                std::fprintf(stderr, "TIMEOUT io_read8(0x%04X)\n", port);
                std::exit(1);
            }
        } while (!rsp.iochrdy);
        if (claimed) *claimed = rsp.claim;
        uint8_t res = (uint8_t)((rsp.rdata >> (lane * 8)) & 0xFF);
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
        step_pci_bus_cycle();
        return res;
    }

    void io_write16(uint16_t port, uint16_t val) {
        uint8_t lane = port & 3;
        uint32_t wd  = (uint32_t)val << (lane * 8);
        uint8_t  be  = (uint8_t)(0x3U << lane);
        set_isa_req(dut->isa_req, false, true, false, port, wd, be);
        int guard = 0;
        IsaRsp rsp;
        do {
            rsp = step_pci_bus_cycle();
            if (++guard > 4000) {
                std::fprintf(stderr, "TIMEOUT io_write16(0x%04X, 0x%04X)\n", port, val);
                std::exit(1);
            }
        } while (!rsp.iochrdy);
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
        step_pci_bus_cycle();
    }

    uint16_t io_read16(uint16_t port, bool* claimed = nullptr) {
        bool hi = (port & 2) != 0;
        uint8_t be = hi ? 0xC : 0x3;
        set_isa_req(dut->isa_req, true, false, false, port, 0, be);
        int guard = 0;
        IsaRsp rsp;
        do {
            rsp = step_pci_bus_cycle();
            if (++guard > 4000) {
                std::fprintf(stderr, "TIMEOUT io_read16(0x%04X)\n", port);
                std::exit(1);
            }
        } while (!rsp.iochrdy);
        if (claimed) *claimed = rsp.claim;
        uint16_t res = hi ? (uint16_t)(rsp.rdata >> 16) : (uint16_t)(rsp.rdata & 0xFFFF);
        set_isa_req(dut->isa_req, false, false, false, 0, 0, 0);
        step_pci_bus_cycle();
        return res;
    }

    void run_frames(int n_frames) {
        size_t target = cap_l.size() + (size_t)n_frames;
        bool was_cap = capturing;
        capturing = true;
        int guard = 0;
        while (cap_l.size() < target) {
            step_sdram(true);
            if (++guard > n_frames * 2600 + 20000) {
                std::fprintf(stderr, "TIMEOUT run_frames(%d)\n", n_frames);
                std::exit(1);
            }
        }
        capturing = was_cap;
    }

    void clear_cap() { cap_l.clear(); cap_r.clear(); }

    // EMU8000 register helpers
    void emu_ptr(uint8_t reg, uint8_t ch) { io_write16(0xE22, ((uint16_t)reg << 5) | (ch & 0x1F)); }
    void emu_w32_d0(uint8_t reg, uint8_t ch, uint32_t v) {
        emu_ptr(reg, ch);
        io_write16(0x620, (uint16_t)(v & 0xFFFF));
        io_write16(0x622, (uint16_t)(v >> 16));
    }
    void emu_w32_d12(uint8_t reg, uint8_t ch, uint32_t v) {
        emu_ptr(reg, ch);
        io_write16(0xA20, (uint16_t)(v & 0xFFFF));
        io_write16(0xA22, (uint16_t)(v >> 16));
    }
    void emu_w16_d1(uint8_t reg, uint8_t ch, uint16_t v) { emu_ptr(reg, ch); io_write16(0xA20, v); }
    void emu_w16_d2(uint8_t reg, uint8_t ch, uint16_t v) { emu_ptr(reg, ch); io_write16(0xA22, v); }
    void emu_w16_d3(uint8_t reg, uint8_t ch, uint16_t v) { emu_ptr(reg, ch); io_write16(0xE20, v); }
    uint16_t emu_r16_d1(uint8_t reg, uint8_t ch) { emu_ptr(reg, ch); return io_read16(0xA20); }
    uint16_t emu_r16_d2(uint8_t reg, uint8_t ch) { emu_ptr(reg, ch); return io_read16(0xA22); }
    uint16_t emu_r16_d3(uint8_t reg, uint8_t ch) { emu_ptr(reg, ch); return io_read16(0xE20); }

    // OPL3 helper
    void opl_w(bool bank1, uint8_t reg, uint8_t val) {
        io_write8(bank1 ? 0x38A : 0x388, reg);
        io_write8(bank1 ? 0x38B : 0x389, val);
    }

    // GF1 helpers
    void gf1_w8(uint8_t reg, uint8_t val) {
        io_write8(0x343, reg);
        io_write8(0x345, val);
    }
    uint8_t gf1_r8(uint8_t reg) {
        io_write8(0x343, reg);
        return io_read8(0x345);
    }
    void gf1_w16(uint8_t reg, uint16_t val) {
        io_write8(0x343, reg);
        io_write16(0x344, val);
    }
};

// ----------------------------------------------------------------------------
// Signal Analysis & WAV Writer Utilities
// ----------------------------------------------------------------------------
static void write_wav(const std::string& path,
                      const std::vector<int32_t>& l,
                      const std::vector<int32_t>& r,
                      uint32_t sr = 44100) {
    size_t n = std::min(l.size(), r.size());
    uint32_t data_bytes = (uint32_t)(n * 4);
    uint32_t riff_size  = 36 + data_bytes;
    std::ofstream f(path, std::ios::binary);
    if (!f) return;
    auto w16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    auto w32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
    f.write("RIFF", 4); w32(riff_size); f.write("WAVE", 4);
    f.write("fmt ", 4); w32(16); w16(1); w16(2); w32(sr); w32(sr * 4); w16(4); w16(16);
    f.write("data", 4); w32(data_bytes);
    for (size_t i = 0; i < n; ++i) {
        int16_t sl = (int16_t)(l[i] >> 8);
        int16_t sr_v = (int16_t)(r[i] >> 8);
        w16((uint16_t)sl);
        w16((uint16_t)sr_v);
    }
}

static double calc_rms(const std::vector<int32_t>& x, size_t start = 0, size_t len = 0) {
    if (start >= x.size()) return 0.0;
    size_t end = (len == 0) ? x.size() : std::min(x.size(), start + len);
    double sum = 0.0;
    for (size_t i = start; i < end; ++i) {
        double v = (double)x[i] / 8388608.0;
        sum += v * v;
    }
    return std::sqrt(sum / (double)(end - start));
}

// Compute peak frequency (Hz) via Hann-windowed DFT over [f_min, f_max]
static double find_peak_freq(const std::vector<int32_t>& x, size_t start, size_t n,
                             double fs = 44100.0, double f_min = 80.0, double f_max = 6000.0,
                             double* peak_mag_out = nullptr) {
    if (start + n > x.size()) n = x.size() - start;
    size_t k_lo = (size_t)std::max(1.0, std::floor(f_min * n / fs));
    size_t k_hi = (size_t)std::min((double)(n / 2 - 1), std::ceil(f_max * n / fs));
    double best_mag = -1.0;
    size_t best_k   = k_lo;
    for (size_t k = k_lo; k <= k_hi; ++k) {
        double re = 0.0, im = 0.0;
        double w0 = 2.0 * PI * (double)k / (double)n;
        for (size_t i = 0; i < n; ++i) {
            double win = 0.5 * (1.0 - std::cos(2.0 * PI * (double)i / (double)(n - 1)));
            double s   = ((double)x[start + i] / 8388608.0) * win;
            re += s * std::cos(w0 * (double)i);
            im -= s * std::sin(w0 * (double)i);
        }
        double mag = std::sqrt(re * re + im * im) / (double)n;
        if (mag > best_mag) { best_mag = mag; best_k = k; }
    }
    if (peak_mag_out) *peak_mag_out = best_mag;
    return (double)best_k * fs / (double)n;
}

static double dft_mag_at(const std::vector<int32_t>& x, size_t start, size_t n,
                         double target_hz, double fs = 44100.0) {
    if (start + n > x.size()) n = x.size() - start;
    double re = 0.0, im = 0.0;
    double w0 = 2.0 * PI * target_hz / fs;
    for (size_t i = 0; i < n; ++i) {
        double win = 0.5 * (1.0 - std::cos(2.0 * PI * (double)i / (double)(n - 1)));
        double s   = ((double)x[start + i] / 8388608.0) * win;
        re += s * std::cos(w0 * (double)i);
        im -= s * std::sin(w0 * (double)i);
    }
    return std::sqrt(re * re + im * im) / (double)n;
}

#define CHECK(cond, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: ", __FILE__, __LINE__); \
        std::fprintf(stderr, __VA_ARGS__); \
        std::fprintf(stderr, "\n"); \
        return 1; \
    } \
} while (0)

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    AudioHarness tb;
    tb.reset_and_init();

    // ------------------------------------------------------------------------
    // TEST 0: SDRAM Power-Up Init + ISA PnP (CTL0044) + OSD Gating
    // ------------------------------------------------------------------------
    std::printf("[TEST 0] SDRAM Init + ISA PnP CTL0044 + OSD aud_mode gating...\n");
    CHECK(tb.sdram.saw_pre_all, "SDRAM missing PRECHARGE ALL");
    CHECK(tb.sdram.ref_count >= 8, "SDRAM init refresh count %d < 8", tb.sdram.ref_count);
    CHECK(tb.sdram.saw_mrs_cl2, "SDRAM missing MRS CL=2");

    // Verify AUD_OFF suppresses claims
    tb.dut->aud_mode = 3; // AUD_OFF
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    bool claimed = true;
    tb.io_read8(0x22C, &claimed);
    CHECK(!claimed, "AUD_OFF must not claim SB16 port 0x22C");
    tb.io_read8(0x246, &claimed);
    CHECK(!claimed, "AUD_OFF must not claim GF1 port 0x246");

    // Switch to AUD_BOTH for simultaneous full-suite verification
    tb.dut->aud_mode = 2; // AUD_BOTH
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);

    // Send 32-byte ISA PnP LFSR initiation key to 0x279
    tb.io_write8(0x279, 0x00);
    tb.io_write8(0x279, 0x00);
    uint8_t lfsr = 0x6A;
    for (int i = 0; i < 32; ++i) {
        tb.io_write8(0x279, lfsr);
        uint8_t b7 = (lfsr ^ (lfsr >> 1)) & 1;
        lfsr = (uint8_t)((lfsr >> 1) | (b7 << 7));
    }
    // Set RD_DATA port = 0x20B (0x82 << 2 | 3) and Wake CSN 0
    tb.io_write8(0x279, 0x00); tb.io_write8(0xA79, 0x82);
    tb.io_write8(0x279, 0x03); tb.io_write8(0xA79, 0x00);
    tb.io_write8(0x279, 0x01); // Serial Isolation
    uint64_t serial_lo = 0;
    uint8_t  serial_csum = 0;
    uint8_t  exp_csum = 0x6A;
    for (int bit = 0; bit < 72; ++bit) {
        bool c0 = false, c1 = false;
        uint8_t b0 = tb.io_read8(0x20B, &c0);
        uint8_t b1 = tb.io_read8(0x20B, &c1);
        uint8_t bit_val = (b0 == 0x55 && b1 == 0xAA) ? 1 : 0;
        if (bit_val) {
            CHECK(c0 && c1, "PnP 1-bit must claim ISA bus during isolation");
        } else {
            CHECK(!c0 && !c1, "PnP 0-bit must float open-bus (claim=0) during isolation");
        }
        if (bit < 64) {
            if (bit_val) serial_lo |= (1ULL << bit);
            exp_csum = (uint8_t)(((((exp_csum ^ (exp_csum >> 1)) & 1) ^ bit_val) << 7) | (exp_csum >> 1));
        } else {
            if (bit_val) serial_csum |= (uint8_t)(1U << (bit - 64));
        }
    }
    uint32_t vendor_prod = (uint32_t)(serial_lo & 0xFFFFFFFFULL);
    CHECK(vendor_prod == 0x44008C0E, "ISA PnP Serial ID mismatch: 0x%08X", vendor_prod);
    CHECK(serial_csum == exp_csum, "ISA PnP Serial LFSR checksum mismatch: got 0x%02X expected 0x%02X",
          serial_csum, exp_csum);

    // Assign CSN 1; Resource Data (0x04) must immediately start at PnP Version tag (0x0A 0x10 0x10)
    tb.io_write8(0x279, 0x06); tb.io_write8(0xA79, 0x01);
    tb.io_write8(0x279, 0x04);
    uint8_t ver_tag = tb.io_read8(0x20B);
    uint8_t ver_bcd = tb.io_read8(0x20B);
    CHECK(ver_tag == 0x0A && ver_bcd == 0x10,
          "PnP Resource Data after Set CSN must start at tag 0x0A 0x10, got %02X %02X", ver_tag, ver_bcd);

    // Wake[0] must put CSN 1 to sleep (no response on 0x01), then Wake[1] resets Resource Data to tag 0x0A
    tb.io_write8(0x279, 0x03); tb.io_write8(0xA79, 0x00);
    tb.io_write8(0x279, 0x01);
    bool c_sleep = true;
    tb.io_read8(0x20B, &c_sleep);
    CHECK(!c_sleep, "Assigned CSN 1 card must sleep on Wake[0]");

    tb.io_write8(0x279, 0x03); tb.io_write8(0xA79, 0x01);
    tb.io_write8(0x279, 0x04);
    uint8_t wake_hdr[9] = {};
    for (int i = 0; i < 9; ++i) wake_hdr[i] = tb.io_read8(0x20B);
    CHECK(wake_hdr[0] == 0x0E && wake_hdr[1] == 0x8C && wake_hdr[2] == 0x00 &&
          wake_hdr[3] == 0x44 && wake_hdr[8] == 0x2C,
          "PnP Wake[1] must rewind Resource Data to 9-byte Serial ID header (got %02X %02X %02X %02X .. %02X)",
          wake_hdr[0], wake_hdr[1], wake_hdr[2], wake_hdr[3], wake_hdr[8]);
    std::vector<uint8_t> res_bytes;
    uint8_t res_sum = 0;
    while (res_bytes.size() < 128) {
        uint8_t b = tb.io_read8(0x20B);
        res_bytes.push_back(b);
        res_sum = (uint8_t)(res_sum + b);
        if (b == 0x79) {
            uint8_t csum_b = tb.io_read8(0x20B);
            res_bytes.push_back(csum_b);
            res_sum = (uint8_t)(res_sum + csum_b);
            break;
        }
    }
    CHECK(res_bytes.size() == 117 && res_bytes[0] == 0x0A && res_bytes[115] == 0x79 && res_bytes[116] == 0xC8,
          "PnP Resource Data stream length/end-tag mismatch (len=%zu)", res_bytes.size());
    CHECK(res_sum == 0x00, "PnP Resource Data End-Tag checksum sum != 0x00 (got 0x%02X)", res_sum);
    CHECK(res_bytes[19] == 0x0E && res_bytes[20] == 0x8C && res_bytes[21] == 0x00 && res_bytes[22] == 0x01,
          "PnP LDN 0 Logical Device ID must be CTL0001 (got %02X %02X %02X %02X)",
          res_bytes[19], res_bytes[20], res_bytes[21], res_bytes[22]);
    CHECK(res_bytes[34] == 0x00 && res_bytes[38] == 0x30,
          "PnP LDN 0 MPU-401 descriptor must allow 0x0300..0x0330 align 0x30 (got min_lo=0x%02X align=0x%02X)",
          res_bytes[34], res_bytes[38]);
    CHECK(res_bytes[65] == 0x0B,
          "PnP LDN 0 DF1 8-bit DMA mask expected 0x0B ({0,1,3}), got 0x%02X", res_bytes[65]);
    CHECK(res_bytes[77] == 0x47 && res_bytes[78] == 0x01 && res_bytes[79] == 0x00 && res_bytes[80] == 0x02 &&
          res_bytes[81] == 0x00 && res_bytes[82] == 0x02 && res_bytes[83] == 0x01 && res_bytes[84] == 0x08,
          "PnP LDN 1 CTL7001 Gameport 0x0200..0x0207 descriptor mismatch");
    CHECK(tb.dut->mpu_io_en == 1 && tb.dut->mpu_io_base == 0x198,
          "PnP default MPU-401 decode expected en=1 base=0x198 (0x330)");
    CHECK(tb.dut->game_io_en == 1 && tb.dut->game_io_base == 0x40 && tb.dut->sb_claims_irq9 == 0,
          "PnP default Gameport/IRQ9 export expected game_en=1 base=0x40 sb_claims_irq9=0");

    // Verify LDN 1 (CTL7001 Gameport) resets active at 0x0200, relocates, and gates game_io_en
    tb.io_write8(0x279, 0x07); tb.io_write8(0xA79, 0x01);
    tb.io_write8(0x279, 0x30);
    CHECK(tb.io_read8(0x20B) == 0x01, "LDN 1 must reset active (0x30 == 0x01)");
    tb.io_write8(0x279, 0x60);
    CHECK(tb.io_read8(0x20B) == 0x02, "LDN 1 0x60 expected 0x02");
    tb.io_write8(0x279, 0x61);
    CHECK(tb.io_read8(0x20B) == 0x00, "LDN 1 0x61 expected 0x00");
    for (uint8_t r = 0x62; r <= 0x65; ++r) {
        tb.io_write8(0x279, r);
        CHECK(tb.io_read8(0x20B) == 0x00, "LDN 1 reg 0x%02X leaked non-zero value", r);
    }
    tb.io_write8(0x279, 0x61); tb.io_write8(0xA79, 0x08); // Relocate to 0x0208
    CHECK(tb.dut->game_io_base == 0x41, "LDN 1 game_io_base expected 0x41 (0x0208)");
    tb.io_write8(0x279, 0x30); tb.io_write8(0xA79, 0x00); // Deactivate LDN 1
    CHECK(tb.dut->game_io_en == 0, "LDN 1 deactivate must clear game_io_en");
    tb.io_write8(0x279, 0x61); tb.io_write8(0xA79, 0x00); // Restore 0x0200
    tb.io_write8(0x279, 0x30); tb.io_write8(0xA79, 0x01); // Re-activate LDN 1
    CHECK(tb.dut->game_io_en == 1 && tb.dut->game_io_base == 0x40, "LDN 1 restore failed");
    tb.io_write8(0x279, 0x07); tb.io_write8(0xA79, 0x00);
    tb.io_write8(0x279, 0x71);
    CHECK(tb.io_read8(0x20B) == 0x02, "LDN 0 IRQ Type (0x71) expected 0x02 (+Edge)");

    tb.io_write8(0x279, 0x02); tb.io_write8(0xA79, 0x02); // Return to Wait-for-Key

    // Verify authentic EMU8000 power-on HWCF1/HWCF2/HWCF3 reset values & dirty-SDRAM idle silence
    uint16_t por_id    = tb.emu_r16_d3(7, 0);
    uint16_t por_hwcf1 = tb.emu_r16_d1(1, 29);
    uint16_t por_hwcf2 = tb.emu_r16_d1(1, 30);
    uint16_t por_hwcf3 = tb.emu_r16_d1(1, 31);
    CHECK((por_id & 0x000F) == 0x000C, "EMU8000 POR Chip ID mismatch: 0x%04X", por_id);
    CHECK((por_hwcf1 & 0x0058) == 0x0058, "EMU8000 POR HWCF1 mismatch: 0x%04X", por_hwcf1);
    CHECK((por_hwcf2 & 0x0003) == 0x0003, "EMU8000 POR HWCF2 must have bits[1:0]==3 for AWE_Detect, got 0x%04X", por_hwcf2);
    CHECK(por_hwcf3 == 0x0000, "EMU8000 POR HWCF3 must reset muted (0x0000), got 0x%04X", por_hwcf3);
    tb.emu_w16_d1(1, 31, 0x0004); // Unmute early against dirty SDRAM FX tank
    tb.clear_cap();
    tb.run_frames(32);
    for (size_t i = 0; i < tb.cap_l.size(); ++i) {
        CHECK(tb.cap_l[i] == 0 && tb.cap_r[i] == 0,
              "Dirty-SDRAM idle FX DC leak at frame %zu: L=%d R=%d", i, tb.cap_l[i], tb.cap_r[i]);
    }
    tb.emu_w16_d1(1, 30, 0x0020); // Standard driver init writes HWCF2=0x0020
    tb.emu_w16_d1(1, 31, 0x0000); // Re-mute until TEST 4

    std::printf("  PASS: SDRAM init (PRE/REF=%d/MRS CL=2), PnP CTL0044, EMU8000 POR/dirty-SDRAM silence, AUD_OFF/AUD_BOTH\n",
                tb.sdram.ref_count);

    // ------------------------------------------------------------------------
    // TEST 1: ioctl_rom boot2.rom Download + Read-Only Protection
    // ------------------------------------------------------------------------
    std::printf("[TEST 1] ioctl_rom boot2.rom download + ROM read-only protection...\n");
    const int ROM_WORDS = 128;
    int wait_seen = 0;
    for (int i = 0; i < ROM_WORDS; ++i) {
        uint16_t w = (uint16_t)(0xA500 ^ (i * 0x135));
        tb.dut->ioctl_rom = pack_ioctl_rom(true, true, (uint32_t)(i * 2), w, true);
        tb.step_cpu_pci();
        tb.dut->ioctl_rom = pack_ioctl_rom(true, false, (uint32_t)(i * 2), w, true);
        int g = 0;
        while (tb.dut->ioctl_wait) {
            wait_seen++;
            tb.step_sdram(false);
            CHECK(++g < 4000, "ioctl_wait timeout at word %d", i);
        }
    }
    tb.dut->ioctl_rom = 0;
    CHECK(wait_seen > 0, "ioctl_wait was never asserted during boot2.rom upload");

    // Attempt guest write via EMU8000 SMALW/SMLD into ROM (must be blocked!)
    tb.emu_w32_d12(1, 22, 0x00000000); // SMALW = 0 (ROM)
    for (int i = 0; i < 8; ++i) tb.emu_w16_d1(1, 26, 0xDEAD);

    // Read back ROM via SMALR/SMLD (1-word prefetch)
    tb.emu_w32_d12(1, 20, 0x00000000); // SMALR = 0
    for (int i = 0; i < ROM_WORDS; ++i) {
        uint16_t expected = (uint16_t)(0xA500 ^ (i * 0x135));
        uint16_t got      = tb.emu_r16_d1(1, 26); // SMLD
        CHECK(got == expected, "ROM mismatch at word %d: got 0x%04X expected 0x%04X", i, got, expected);
    }
    std::printf("  PASS: 128 ROM words verified bit-exact (wait_cycles=%d), guest writes blocked\n", wait_seen);

    // ------------------------------------------------------------------------
    // TEST 2: SB16 DSP v4.05 (16-bit Stereo Auto-Init DMA5 + 4-bit ADPCM)
    // ------------------------------------------------------------------------
    std::printf("[TEST 2] SB16 DSP v4.05 (reset/ver/E0/E2, 16b stereo DMA5, 4-bit ADPCM)...\n");
    tb.io_write8(0x226, 1);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x226, 0);
    CHECK((tb.io_read8(0x22E) & 0x80) != 0, "SB16 read status not ready after reset");
    CHECK(tb.io_read8(0x22A) == 0xAA, "SB16 reset did not return 0xAA");

    // 0xE1 DSP Version -> 4.05
    tb.io_write8(0x22C, 0xE1);
    uint8_t vmaj = tb.io_read8(0x22A);
    uint8_t vmin = tb.io_read8(0x22A);
    CHECK(vmaj == 0x04 && vmin == 0x05, "SB16 version expected 4.05 got %u.%02u", vmaj, vmin);

    // 0xE0 Invert
    tb.io_write8(0x22C, 0xE0);
    tb.io_write8(0x22C, 0x5A);
    CHECK(tb.io_read8(0x22A) == 0xA5, "SB16 0xE0 invert failed");

    // 0xE2 DMA ID challenge via DMA1
    tb.dma1_buf.clear();
    tb.dma1_saw_rd = false;
    tb.dma1_enable = true;
    tb.io_write8(0x22C, 0xE2);
    tb.io_write8(0x22C, 0x01); // 0xAA + 0x01 = 0xAB
    for (int i = 0; i < 2000 && !tb.dma1_saw_rd; ++i) tb.step_sdram(true);
    CHECK(tb.dma1_saw_rd && tb.dma1_last_rd == 0xAB, "SB16 0xE2 DMA ID failed: saw=%d val=0x%02X",
          tb.dma1_saw_rd, tb.dma1_last_rd);

    // CT1745 Mixer awe_mfben control (reg 0x84 bit 0)
    tb.io_write8(0x224, 0x84); tb.io_write8(0x225, 0x01);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    CHECK(tb.dut->awe_mfben == 1, "awe_mfben failed to assert");
    tb.io_write8(0x224, 0x84); tb.io_write8(0x225, 0x00);

    // 2A: 16-bit Signed Stereo Auto-Init DMA5 (500 Hz Left, 1000 Hz Right @ 22050 Hz)
    tb.dma5_buf.clear();
    const int SB_N_PAIRS = 512;
    for (int i = 0; i < SB_N_PAIRS; ++i) {
        int16_t sl = (int16_t)(24000.0 * std::sin(2.0 * PI * 500.0  * i / 22050.0));
        int16_t sr = (int16_t)(24000.0 * std::sin(2.0 * PI * 1000.0 * i / 22050.0));
        tb.dma5_buf.push_back((uint16_t)sl);
        tb.dma5_buf.push_back((uint16_t)sr);
    }
    tb.dma5_pos    = 0;
    tb.dma5_auto   = true;
    tb.dma5_enable = true;

    tb.io_write8(0x22C, 0x41); tb.io_write8(0x22C, 0x56); tb.io_write8(0x22C, 0x22); // 22050 Hz
    tb.io_write8(0x22C, 0xB6); // 16-bit auto-init FIFO output
    tb.io_write8(0x22C, 0x30); // Stereo (0x20) + Signed (0x10)
    uint16_t sb_len = (uint16_t)(SB_N_PAIRS * 2 - 1);
    tb.io_write8(0x22C, (uint8_t)(sb_len & 0xFF));
    tb.io_write8(0x22C, (uint8_t)(sb_len >> 8));

    tb.clear_cap();
    tb.run_frames(2200);
    bool sb_irq5 = (get_isa_rsp(tb.dut->isa_rsp).irq & (1 << 5)) != 0;
    CHECK(sb_irq5, "SB16 16-bit auto-init DMA5 did not assert IRQ5");
    tb.io_read8(0x22F); // Ack 16-bit IRQ
    tb.io_write8(0x22C, 0xD5); // Halt 16-bit DMA
    tb.dma5_enable = false;

    double sb_rms_l = calc_rms(tb.cap_l, 128, 1900);
    double sb_rms_r = calc_rms(tb.cap_r, 128, 1900);
    double sb_pk_l  = find_peak_freq(tb.cap_l, 128, 1900);
    double sb_pk_r  = find_peak_freq(tb.cap_r, 128, 1900);
    write_wav("build/sb16_stereo.wav", tb.cap_l, tb.cap_r);
    CHECK(sb_rms_l > 0.05 && sb_rms_r > 0.05, "SB16 stereo RMS too low: L=%.4f R=%.4f", sb_rms_l, sb_rms_r);
    CHECK(std::fabs(sb_pk_l - 500.0) < 35.0, "SB16 Left peak %.1f Hz != 500 Hz", sb_pk_l);
    CHECK(std::fabs(sb_pk_r - 1000.0) < 35.0, "SB16 Right peak %.1f Hz != 1000 Hz", sb_pk_r);

    // 2B: 4-bit Creative ADPCM with Reference Byte (0x75) at ~11025 Hz -> ~440 Hz tone
    tb.dma1_buf.clear();
    tb.dma1_buf.push_back(0x80); // Reference byte
    int ref_v = 0x80, step_v = 0;
    auto enc4 = [&](int target) -> uint8_t {
        int diff = target - ref_v;
        uint8_t sign = (diff < 0) ? 8 : 0;
        int adiff = std::abs(diff);
        int mag = adiff >> step_v;
        if (mag > 7) mag = 7;
        int delta = mag << step_v;
        ref_v = std::max(0, std::min(255, sign ? (ref_v - delta) : (ref_v + delta)));
        if (mag >= 5 && step_v < 3) step_v++;
        else if (mag == 0 && step_v > 0) step_v--;
        return (uint8_t)(sign | mag);
    };
    for (int i = 0; i < 300; ++i) {
        int s0 = 128 + (int)(90.0 * std::sin(2.0 * PI * 440.0 * (2 * i)     / 11025.0));
        int s1 = 128 + (int)(90.0 * std::sin(2.0 * PI * 440.0 * (2 * i + 1) / 11025.0));
        uint8_t n0 = enc4(s0), n1 = enc4(s1);
        tb.dma1_buf.push_back((uint8_t)((n0 << 4) | n1));
    }
    tb.dma1_pos = 0; tb.dma1_auto = false; tb.dma1_enable = true;
    tb.io_write8(0x22C, 0x41); tb.io_write8(0x22C, 0x2B); tb.io_write8(0x22C, 0x11); // 11025 Hz
    tb.io_write8(0x22C, 0x75); // 4-bit ADPCM w/ ref byte
    uint16_t alen = (uint16_t)(tb.dma1_buf.size() - 1);
    tb.io_write8(0x22C, (uint8_t)(alen & 0xFF));
    tb.io_write8(0x22C, (uint8_t)(alen >> 8));

    tb.clear_cap();
    tb.run_frames(2200);
    double adpcm_rms = calc_rms(tb.cap_l, 100, 1800);
    double adpcm_pk  = find_peak_freq(tb.cap_l, 100, 1800);
    write_wav("build/sb16_adpcm4.wav", tb.cap_l, tb.cap_r);
    tb.io_read8(0x22E); // Ack 8-bit IRQ
    tb.io_write8(0x22C, 0xD0); // Halt 8-bit DMA
    tb.io_write8(0x22C, 0x10); tb.io_write8(0x22C, 0x80); // Silence DAC
    tb.dma1_enable = false;
    CHECK(adpcm_rms > 0.04, "SB16 ADPCM4 RMS too low: %.4f", adpcm_rms);
    CHECK(std::fabs(adpcm_pk - 440.0) < 40.0, "SB16 ADPCM4 peak %.1f Hz != 440 Hz", adpcm_pk);
    std::printf("  PASS: SB16 Stereo RMS=(%.3f,%.3f) peaks=(%.1f,%.1f Hz); ADPCM4 RMS=%.3f peak=%.1f Hz\n",
                sb_rms_l, sb_rms_r, sb_pk_l, sb_pk_r, adpcm_rms, adpcm_pk);

    // ------------------------------------------------------------------------
    // TEST 3: YMF262 OPL3 4-Op FM Chord Synthesis + AdLib Timer
    // ------------------------------------------------------------------------
    std::printf("[TEST 3] YMF262 OPL3 4-op FM chord synthesis + AdLib timer...\n");
    // Test AdLib Timer 1 (80 us)
    tb.opl_w(false, 0x02, 0xFE); // 2 ticks = 160 us
    tb.opl_w(false, 0x04, 0x80); // Reset flags
    tb.opl_w(false, 0x04, 0x21); // Mask T2, Start T1
    tb.run_frames(12);           // ~272 us
    uint8_t opl_st = tb.io_read8(0x388);
    CHECK((opl_st & 0xC0) == 0xC0, "OPL3 Timer 1 did not expire: status=0x%02X", opl_st);
    tb.opl_w(false, 0x04, 0x80);

    // Enable OPL3 NEW=1 & 4-op mode on pairs 0+3 (bit 0) and 1+4 (bit 1)
    tb.opl_w(true, 0x05, 0x01);
    tb.opl_w(true, 0x04, 0x03);

    // Program 4-op pair 0+3 (ops 0,3,6,9 => offsets 0x00,0x03,0x08,0x0B): A4 = 440 Hz
    // At 49716 Hz, Block 4: fnum = 440 * 2^16 / 49716 = 580 (0x244)
    auto prog_4op = [&](uint8_t ch, uint8_t off0, uint8_t off1, uint8_t off2, uint8_t off3,
                        uint16_t fnum, uint8_t blk, uint8_t pan) {
        uint8_t offs[4] = {off0, off1, off2, off3};
        for (int k = 0; k < 4; ++k) {
            tb.opl_w(false, 0x20 + offs[k], 0x21); // EGT=1, MULT=1
            tb.opl_w(false, 0x40 + offs[k], (k == 3) ? 0x04 : 0x28); // Carrier loud, mods subtle
            tb.opl_w(false, 0x60 + offs[k], 0xF2); // Fast attack
            tb.opl_w(false, 0x80 + offs[k], 0x15); // High sustain
            tb.opl_w(false, 0xE0 + offs[k], 0x00); // Sine wave
        }
        tb.opl_w(false, 0xC0 + ch,     (uint8_t)(pan | 0x00)); // FM-FM
        tb.opl_w(false, 0xC0 + ch + 3, (uint8_t)(pan | 0x00));
        tb.opl_w(false, 0xA0 + ch,     (uint8_t)(fnum & 0xFF));
        tb.opl_w(false, 0xB0 + ch,     (uint8_t)(0x20 | ((blk & 7) << 2) | ((fnum >> 8) & 3)));
    };
    prog_4op(0, 0x00, 0x03, 0x08, 0x0B, 580, 4, 0x30); // A4 = 440 Hz (L+R)
    prog_4op(1, 0x01, 0x04, 0x09, 0x0C, 731, 4, 0x30); // C#5 = 554.4 Hz (L+R)

    tb.clear_cap();
    tb.run_frames(2200);
    double opl_rms_l = calc_rms(tb.cap_l, 200, 1900);
    double opl_rms_r = calc_rms(tb.cap_r, 200, 1900);
    double opl_m440  = dft_mag_at(tb.cap_l, 200, 1900, 440.0);
    double opl_m554  = dft_mag_at(tb.cap_l, 200, 1900, 554.4);
    write_wav("build/opl3_4op.wav", tb.cap_l, tb.cap_r);
    CHECK(opl_rms_l > 0.03 && opl_rms_r > 0.03, "OPL3 4-op RMS too low: L=%.4f R=%.4f", opl_rms_l, opl_rms_r);
    CHECK(opl_m440 > 0.01 && opl_m554 > 0.01, "OPL3 4-op chord missing 440/554 Hz peaks: %.4f / %.4f",
          opl_m440, opl_m554);
    // Silence OPL3 channels cleanly (fast release + mute carriers)
    tb.opl_w(false, 0x4B, 0x3F);
    tb.opl_w(false, 0x4C, 0x3F);
    tb.opl_w(false, 0x8B, 0xFF);
    tb.opl_w(false, 0x8C, 0xFF);
    tb.opl_w(false, 0xB0, (4 << 2) | ((580 >> 8) & 3));
    tb.opl_w(false, 0xB1, (4 << 2) | ((731 >> 8) & 3));
    tb.run_frames(200);
    std::printf("  PASS: OPL3 4-op chord RMS=(%.3f,%.3f), DFT(440Hz)=%.4f, DFT(554Hz)=%.4f\n",
                opl_rms_l, opl_rms_r, opl_m440, opl_m554);

    // ------------------------------------------------------------------------
    // TEST 4: EMU8000 (Chip ID 0x000C, SMALW/SMLD, 4-tap FIR, Resonant LPF, EG2, Hall Reverb)
    // ------------------------------------------------------------------------
    std::printf("[TEST 4] EMU8000 Chip ID + RAM upload + FIR + Resonant LPF + EG2 + Hall Reverb...\n");
    uint16_t chip_id = tb.emu_r16_d3(7, 0);
    CHECK(chip_id == 0x000C, "EMU8000 Chip ID expected 0x000C got 0x%04X", chip_id);

    // Verify Pointer bit 12 (0x1000) frame-sync toggle & WC 44.1 kHz counter
    uint16_t p0 = tb.io_read16(0xE22);
    uint16_t wc0 = tb.emu_r16_d2(1, 27);
    tb.run_frames(3);
    uint16_t p1 = tb.io_read16(0xE22);
    uint16_t wc1 = tb.emu_r16_d2(1, 27);
    CHECK(((p0 ^ p1) & 0x1000) != 0, "EMU8000 Pointer bit 12 did not toggle across 3 frames");
    CHECK((uint16_t)(wc1 - wc0) >= 2, "EMU8000 WC did not advance: %u -> %u", wc0, wc1);

    // Upload 64-sample harmonically rich sawtooth wave into 28 MB RAM at 0x20_0000 via SMALW/SMLD
    // (64 samples @ 44.1 kHz unity = 689.06 Hz fundamental + strong 2nd/3rd/4th harmonics for LPF test!)
    const uint32_t EMU_BASE = 0x200000;
    const int EMU_LEN = 64;
    tb.emu_w32_d12(1, 22, EMU_BASE); // SMALW = 0x200000
    for (int i = 0; i < EMU_LEN; ++i) {
        double phase = (double)i / (double)EMU_LEN;
        int16_t s = (int16_t)(20000.0 * (2.0 * phase - 1.0));
        tb.emu_w16_d1(1, 26, (uint16_t)s);
    }
    // Verify readback via SMALR/SMLD
    tb.emu_w32_d12(1, 20, EMU_BASE);
    for (int i = 0; i < 16; ++i) {
        double phase = (double)i / (double)EMU_LEN;
        uint16_t exp_w = (uint16_t)(int16_t)(20000.0 * (2.0 * phase - 1.0));
        uint16_t got_w = tb.emu_r16_d1(1, 26);
        CHECK(got_w == exp_w, "EMU RAM readback mismatch at %d: got 0x%04X exp 0x%04X", i, got_w, exp_w);
    }

    // Load Hall Reverb tuning into INIT4 ch 0..3 & unmute HWCF3[2]
    tb.emu_w16_d2(3, 0, 25000); // Reverb feedback ~0.76
    tb.emu_w16_d2(3, 1, 16000); // Reverb HF damping
    tb.emu_w16_d2(3, 2, 24000); // Reverb wet gain
    tb.emu_w16_d2(3, 3, 8000);  // Chorus wet gain
    tb.emu_w16_d1(1, 31, 0x0004); // HWCF3 bit 2 = audio output enable

    // Configure Voice 0 with EG2 envelope + 4-tap FIR unity pitch (IP = 0xE000 -> 689 Hz)
    // Phase 1: bright cutoff (IFATN = 0xF000 -> CF high, Att=0 dB), Reverb Send = 0xFF
    tb.emu_w32_d0(6, 0, (0x80U << 24) | EMU_BASE);            // PSST: center pan, loop start
    tb.emu_w32_d0(7, 0, (0x40U << 24) | (EMU_BASE + EMU_LEN));// CSL: chorus send, loop end
    tb.emu_w32_d12(0, 0, (0x0U << 28) | EMU_BASE);            // CCCA: Q=0, addr=EMU_BASE
    tb.emu_w32_d0(0, 0, 0x40000000);                          // CPF: unity pitch
    tb.emu_w32_d0(1, 0, 0x4000FF00);                          // PTRX: PT=0x4000, Reverb Send = 0xFF
    tb.emu_w32_d0(2, 0, 0x0000F000);                          // CVCF: CV=0 (ramps via EG2), CF=0xF000
    tb.emu_w32_d0(3, 0, 0x0000F000);                          // VTFT: VT=0, FT=0xF000
    tb.emu_w16_d3(0, 0, 0xE000);                              // IP = 0xE000 (unity -> 689.1 Hz)
    tb.emu_w16_d3(1, 0, 0xF000);                              // IFATN: CF=0xF0 (bright), Att=0x00 (0 dB)
    tb.emu_w16_d1(4, 0, 0x8000);                              // ENVVOL = 0 delay
    tb.emu_w16_d2(4, 0, 0x7F7F);                              // ATKHLDV: fast attack, full hold
    tb.emu_w16_d1(5, 0, 0x7F7F);                              // DCYSUSV: EG2 active, full sustain!

    tb.clear_cap();
    tb.run_frames(2200); // ~50 ms bright phase (EG2 ramps to full & fills SDRAM reverb tank)
    double emu_bright_rms = calc_rms(tb.cap_l, 400, 1700);
    double emu_pk         = find_peak_freq(tb.cap_l, 400, 1700);
    double emu_hi_bright  = dft_mag_at(tb.cap_l, 400, 1700, 2067.2); // 3rd harmonic

    // Phase 2: Release voice 0 (mute dry) and capture Hall Reverb wet tail from SDRAM FX tank!
    tb.emu_w16_d1(5, 0, 0x0080);     // DCYSUSV = EnvOff
    tb.emu_w32_d0(3, 0, 0x0000F000); // VT = 0
    tb.emu_w32_d0(2, 0, 0x0000F000); // CV = 0 (dry immediately silent!)
    tb.run_frames(4500);             // ~102 ms wet tail capture

    double tail_early_rms = calc_rms(tb.cap_l, 2400, 1800);
    double tail_late_rms  = calc_rms(tb.cap_l, 4600, 1800);

    // Phase 3: Sweep resonant LPF cutoff down (CF = 0x10, Q = 10, Reverb Send = 0) -> verify 3rd harmonic cut
    tb.emu_w32_d0(1, 0, 0x40000000);               // Reverb Send = 0
    tb.emu_w32_d12(0, 0, (0xAU << 28) | EMU_BASE); // Q = 10
    tb.emu_w32_d0(2, 0, 0xF0001000);               // CV = full, CF = 0x1000 (low-pass)
    tb.emu_w32_d0(3, 0, 0xF0001000);               // VT = full, FT = 0x1000
    tb.run_frames(2200);
    double emu_hi_dark = dft_mag_at(tb.cap_l, 7000, 1700, 2067.2);
    tb.emu_w32_d0(2, 0, 0x00001000);
    tb.emu_w32_d0(3, 0, 0x00001000);

    write_wav("build/emu8000_reverb.wav", tb.cap_l, tb.cap_r);
    CHECK(emu_bright_rms > 0.04, "EMU8000 bright RMS too low: %.4f", emu_bright_rms);
    CHECK(std::fabs(emu_pk - 689.1) < 40.0, "EMU8000 fundamental %.1f Hz != 689.1 Hz", emu_pk);
    CHECK(emu_hi_dark < emu_hi_bright * 0.50,
          "EMU8000 LPF cutoff sweep did not attenuate 3rd harmonic: bright=%.4f dark=%.4f",
          emu_hi_bright, emu_hi_dark);
    CHECK(tail_early_rms > 0.010, "EMU8000 Hall Reverb wet tail missing: early_rms=%.5f", tail_early_rms);
    CHECK(tail_late_rms > 0.002 && tail_late_rms < tail_early_rms,
          "EMU8000 Reverb tail did not decay cleanly: early=%.5f late=%.5f",
          tail_early_rms, tail_late_rms);
    std::printf("  PASS: EMU8000 RMS=%.3f peak=%.1f Hz, LPF 3rd harm %.4f->%.4f, Reverb tail %.4f->%.4f\n",
                emu_bright_rms, emu_pk, emu_hi_bright, emu_hi_dark, tail_early_rms, tail_late_rms);

    // Let reverb tank decay down before GF1 solo test
    tb.emu_w16_d1(1, 31, 0x0000); // Mute EMU8000 output briefly for clean GF1 measurement

    // ------------------------------------------------------------------------
    // TEST 5: ICS GF1 (16-bit DMA7/PIO Upload + Ping-Pong Loop + Vol Ramp IRQ + 0x8F Queue)
    // ------------------------------------------------------------------------
    std::printf("[TEST 5] ICS GF1 16-bit DMA7 upload + ping-pong loop + vol ramp + 0x8F IRQ queue...\n");
    tb.gf1_w8(0x4C, 0x00); // Reset
    tb.gf1_w8(0x4C, 0x07); // Run + DAC Enable + Master IRQ Enable
    tb.io_write8(0x240, 0x09); // Line-out enabled, latches enabled, DMA mux
    tb.io_write8(0x24B, 0x05); // DMA7
    tb.io_write8(0x240, 0x49); // IRQ mux
    tb.io_write8(0x24B, 0x05); // IRQ11
    tb.gf1_w8(0x0E, 0xCD);     // 14 active voices (exact 44.1 kHz sample rate)

    // Upload 128-sample 16-bit signed half-cosine wave into GF1 DRAM at word 0 (byte 0) via 16-bit DMA7!
    // In bidirectional ping-pong loop over 128 samples (period = 256 samples @ 44.1 kHz -> 172.3 Hz;
    // at fc = 0x0C00 [3.0x] -> 516.8 Hz fundamental!)
    const int GF1_LEN = 128;
    tb.dma7_buf.clear();
    for (int i = 0; i < GF1_LEN; ++i) {
        int16_t s = (int16_t)(26000.0 * std::cos(PI * (double)i / (double)(GF1_LEN - 1)));
        tb.dma7_buf.push_back((uint16_t)s);
    }
    tb.dma7_pos    = 0;
    tb.dma7_enable = true;
    tb.gf1_w16(0x42, 0x0000); // DMA start addr = 0
    tb.gf1_w8(0x41, 0x25);    // DMA enable (0x01) + 16-bit (0x04) + IRQ en (0x20)
    int dma_g = 0;
    while (tb.dma7_enable) {
        tb.step_sdram(true);
        CHECK(++dma_g < 400000, "GF1 DMA7 upload timeout");
    }
    tb.run_frames(5);
    uint8_t dma_st = tb.gf1_r8(0x41);
    CHECK((dma_st & 0x40) != 0, "GF1 DMA7 TC IRQ status not set: 0x%02X", dma_st);

    // Verify 1st sample via direct PIO read (0x43/0x44/0x347)
    tb.gf1_w16(0x43, 0x0000); tb.gf1_w8(0x44, 0x00);
    uint8_t p_lo = tb.io_read8(0x347);
    tb.gf1_w16(0x43, 0x0001);
    uint8_t p_hi = tb.io_read8(0x347);
    int16_t pio_s0 = (int16_t)((uint16_t)p_lo | ((uint16_t)p_hi << 8));
    CHECK(pio_s0 == 26000, "GF1 PIO readback mismatch: got %d expected 26000", pio_s0);

    // Program GF1 Voice 0: 16-bit, Ping-Pong Loop + Wave IRQ + Volume Ramp Up + Vol IRQ
    tb.io_write8(0x342, 0);          // Voice 0
    tb.gf1_w16(0x01, 0x0C00);        // fc = 3.0x (516.8 Hz ping-pong sine!)
    tb.gf1_w16(0x02, 0x0000); tb.gf1_w16(0x03, 0x0000); // Start = 0
    tb.gf1_w16(0x0A, 0x0000); tb.gf1_w16(0x0B, 0x0000); // Current = 0
    // End = 127 words: {hi[12:0], lo[15:9]} = 127 -> hi = 0, lo = 127 << 9 = 0xFE00
    tb.gf1_w16(0x04, 0x0000); tb.gf1_w16(0x05, 0xFE00);
    tb.gf1_w8(0x0C, 0x07);           // Center pan
    tb.gf1_w8(0x06, 0x3F);           // Vol ramp rate: 1x prescaler, fast step
    tb.gf1_w8(0x07, 0x80);           // Vol start = 0x8000
    tb.gf1_w8(0x08, 0xF8);           // Vol end   = 0xF800
    tb.gf1_w16(0x09, 0x8000);        // Current vol = 0x8000
    tb.gf1_w8(0x0D, 0x20);           // Vol ramp run up + Vol IRQ enable
    tb.gf1_w8(0x00, 0x3C);           // Wave run: 16b(0x04) + Loop(0x08) + PingPong(0x10) + WaveIRQ(0x20)

    tb.clear_cap();
    tb.run_frames(2200);

    // Verify IRQ11, 0x246 status, and 0x8F IRQ queue
    IsaRsp gf_rsp = get_isa_rsp(tb.dut->isa_rsp);
    CHECK((gf_rsp.irq & (1 << 11)) != 0, "GF1 did not assert IRQ11");
    uint8_t irq246 = tb.io_read8(0x246);
    CHECK((irq246 & 0x60) == 0x60, "GF1 0x246 expected wave+vol IRQ (0x60), got 0x%02X", irq246);
    uint8_t q0 = tb.gf1_r8(0x8F);
    CHECK((q0 & 0x1F) == 0 && (q0 & 0xC0) == 0x00, "GF1 0x8F expected voice 0 wave+vol IRQ (0x20), got 0x%02X", q0);
    uint8_t q1 = tb.gf1_r8(0x8F);
    CHECK(q1 == 0xE0, "GF1 0x8F expected empty queue 0xE0, got 0x%02X", q1);

    // Confirm bidirectional ping-pong waveform spectral peak at ~516.8 Hz
    double gf1_rms = calc_rms(tb.cap_l, 200, 1900);
    double gf1_pk  = find_peak_freq(tb.cap_l, 200, 1900);
    write_wav("build/gus_gf1.wav", tb.cap_l, tb.cap_r);
    CHECK(gf1_rms > 0.05, "GF1 RMS too low: %.4f", gf1_rms);
    CHECK(std::fabs(gf1_pk - 516.8) < 35.0, "GF1 ping-pong peak %.1f Hz != 516.8 Hz", gf1_pk);
    std::printf("  PASS: GF1 RMS=%.3f peak=%.1f Hz, IRQ11/0x246=0x%02X, 0x8F queue 0x%02X->0x%02X\n",
                gf1_rms, gf1_pk, irq246, q0, q1);

    // ------------------------------------------------------------------------
    // TEST 6: Simultaneous AUD_BOTH Mix (SB16 + OPL3 + EMU8000 + GF1 Active Together!)
    // ------------------------------------------------------------------------
    std::printf("[TEST 6] Simultaneous AUD_BOTH mix (SB16 + OPL3 + EMU8000 + GF1)...\n");
    // Re-enable SB16 16-bit stereo auto-init DMA5 (500 Hz L / 1000 Hz R @ 22050 Hz)
    tb.dma5_pos = 0; tb.dma5_auto = true; tb.dma5_enable = true;
    tb.io_write8(0x22C, 0x41); tb.io_write8(0x22C, 0x56); tb.io_write8(0x22C, 0x22);
    tb.io_write8(0x22C, 0xB6); tb.io_write8(0x22C, 0x30);
    tb.io_write8(0x22C, (uint8_t)(sb_len & 0xFF));
    tb.io_write8(0x22C, (uint8_t)(sb_len >> 8));
    // Re-enable OPL3 A4 (440 Hz)
    tb.opl_w(false, 0x4B, 0x04);
    tb.opl_w(false, 0x8B, 0x15);
    tb.opl_w(false, 0xB0, 0x20 | (4 << 2) | ((580 >> 8) & 3));
    // Re-enable EMU8000 voice 0 (689 Hz)
    tb.emu_w16_d1(1, 31, 0x0004);
    tb.emu_w32_d12(0, 0, (0x0U << 28) | EMU_BASE);
    tb.emu_w16_d3(1, 0, 0xF000);
    tb.emu_w32_d0(2, 0, 0x8000F000);
    tb.emu_w32_d0(3, 0, 0x8000F000);
    // GF1 voice 0 is already running ping-pong at 516.8 Hz!

    tb.clear_cap();
    tb.run_frames(2200);
    double mix_rms_l = calc_rms(tb.cap_l, 200, 1900);
    double mix_rms_r = calc_rms(tb.cap_r, 200, 1900);
    double m_opl = dft_mag_at(tb.cap_l, 200, 1900, 440.0);
    double m_sb  = dft_mag_at(tb.cap_r, 200, 1900, 1000.0);
    double m_gf1 = dft_mag_at(tb.cap_l, 200, 1900, 516.8);
    double m_emu = dft_mag_at(tb.cap_l, 200, 1900, 689.1);
    write_wav("build/aud_both_mix.wav", tb.cap_l, tb.cap_r);
    CHECK(mix_rms_l > 0.10 && mix_rms_r > 0.10, "AUD_BOTH mix RMS too low: L=%.4f R=%.4f", mix_rms_l, mix_rms_r);
    CHECK(m_opl > 0.005 && m_sb > 0.01 && m_gf1 > 0.01 && m_emu > 0.01,
          "AUD_BOTH mix missing engine peak: OPL=%.4f SB=%.4f GF1=%.4f EMU=%.4f",
          m_opl, m_sb, m_gf1, m_emu);
    std::printf("  PASS: AUD_BOTH RMS=(%.3f,%.3f), peaks OPL=%.3f SB=%.3f GF1=%.3f EMU=%.3f\n",
                mix_rms_l, mix_rms_r, m_opl, m_sb, m_gf1, m_emu);

    // ------------------------------------------------------------------------
    // TEST 7: Round-15 Regressions (DCYSUSV Bit-15 Release, Sticky HWCF1/2,
    //         0x24A/0x24F GUS Probe, Non-AWE32 0x0E22 WC Tick, & soft_rst)
    // ------------------------------------------------------------------------
    std::printf("[TEST 7] Round-15 regressions (DCYSUSV 0x807F release, HWCF1/2, GF1 0x24A, 0x0E22 stub, soft_rst)...\n");

    // 7A: GF1 0x248->0x24A readback probe & 0x24F bank guard on 0x24B
    tb.io_write8(0x248, 0xAA);
    CHECK(tb.io_read8(0x24A) == 0xAA, "GF1 0x24A readback expected 0xAA");
    tb.io_write8(0x248, 0x55);
    CHECK(tb.io_read8(0x24A) == 0x55, "GF1 0x24A readback expected 0x55");
    tb.io_write8(0x24F, 0x05);
    tb.io_write8(0x240, 0x49);
    tb.io_write8(0x24B, 0x00); // Bank 5 status clear must NOT clobber IRQ11 latch!
    tb.io_write8(0x24F, 0x00);

    // 7B: Sticky HWCF1 (0x0058) & HWCF2 (0x0003) readback after teardown writes 0x0020/0x0000
    tb.emu_w16_d1(1, 29, 0x0020);
    tb.emu_w16_d1(1, 30, 0x0000);
    uint16_t hwcf1_rb = tb.emu_r16_d1(1, 29);
    uint16_t hwcf2_rb = tb.emu_r16_d1(1, 30);
    CHECK((hwcf1_rb & 0x0058) == 0x0058, "HWCF1 expected sticky 0x0058, got 0x%04X", hwcf1_rb);
    CHECK((hwcf2_rb & 0x0003) == 0x0003, "HWCF2 expected sticky 0x0003, got 0x%04X", hwcf2_rb);
    tb.emu_w16_d1(1, 29, 0x0059);
    tb.emu_w16_d1(1, 30, 0x0020);

    // 7C: DCYSUSV bit-15 Note-Off release (0x807F -> fast release to 0, zero stuck tone!)
    tb.dma5_enable = false;
    tb.io_write8(0x22C, 0xD5); // Pause SB16 DMA16
    tb.io_write8(0x22C, 0x10); tb.io_write8(0x22C, 0x80); // Zero SB16 DAC hold register
    tb.opl_w(false, 0x4B, 0x3F);
    tb.opl_w(false, 0x8B, 0xFF);
    tb.opl_w(false, 0xB0, 0x00); // Silence OPL3
    tb.gf1_w8(0x4C, 0x00);       // Mute GF1
    tb.emu_w16_d2(3, 0, 1);      // Damp TEST 4/6 SDRAM reverb tank feedback
    tb.emu_w16_d2(3, 2, 1);      // Damp TEST 4/6 SDRAM reverb wet gain
    tb.emu_w16_d2(3, 3, 1);      // Damp TEST 4/6 SDRAM chorus wet gain
    tb.emu_w32_d0(1, 0, 0x40000000); // Reverb send = 0
    tb.emu_w32_d0(7, 0, (0x00U << 24) | (EMU_BASE + EMU_LEN)); // Chorus send = 0
    tb.emu_w16_d1(4, 0, 0x8000); // ENVVOL = 0 delay
    tb.emu_w16_d2(4, 0, 0x7F7F); // ATKHLDV: fast attack
    tb.emu_w16_d1(5, 0, 0x7F7F); // DCYSUSV: Note-On (bit15=0, bit7=0), full sustain
    tb.run_frames(600);
    tb.clear_cap();
    tb.run_frames(400);
    double rel_on_rms = calc_rms(tb.cap_l, 50, 300);
    double rel_on_689 = dft_mag_at(tb.cap_l, 50, 300, 689.1);
    CHECK(rel_on_rms > 0.04 && rel_on_689 > 0.01,
          "EMU8000 Note-On RMS/689Hz before 0x807F release too low: rms=%.4f m689=%.4f",
          rel_on_rms, rel_on_689);
    tb.emu_w16_d1(5, 0, 0x807F); // Note-Off: bit 15 = PHASE_RELEASE, bit 7 = 0, fast release 0x7F!
    tb.clear_cap();
    tb.run_frames(2200);
    double rel_off_689 = dft_mag_at(tb.cap_l, 1500, 600, 689.1);
    double rel_off_rms = calc_rms(tb.cap_l, 1500, 600);
    CHECK(rel_off_689 < 0.0005 && rel_off_rms < 0.01,
          "EMU8000 stuck tone after DCYSUSV=0x807F release! m689=%.6f rms=%.6f",
          rel_off_689, rel_off_rms);

    // 7D: Non-AWE32 mode (AUD_GUS = 1): 0x0E20 unclaimed, 0x0E22 claims & toggles bit 12!
    tb.dut->aud_mode = 1; // AUD_GUS (en_emu_cpu == 0 -> ldn2_active == 0)
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    set_isa_req(tb.dut->isa_req, true, false, false, 0x0E20, 0, 0x3);
    IsaRsp e20_rsp = tb.step_pci_bus_cycle();
    set_isa_req(tb.dut->isa_req, false, false, false, 0, 0, 0);
    tb.step_pci_bus_cycle();
    CHECK(!e20_rsp.claim, "0x0E20 must remain unclaimed when EMU8000 is inactive");
    bool e22_claimed = false;
    uint16_t e22_first = tb.io_read16(0x0E22, &e22_claimed);
    CHECK(e22_claimed, "0x0E22 stub must claim IOR when EMU8000 is inactive");
    bool saw_e22_toggle = false;
    for (int poll = 0; poll < 2500; ++poll) {
        uint16_t v = tb.io_read16(0x0E22);
        if ((v ^ e22_first) & 0x1000) { saw_e22_toggle = true; break; }
    }
    CHECK(saw_e22_toggle, "0x0E22 bit 12 did not toggle when EMU8000 is inactive");
    tb.dut->aud_mode = 2; // Restore AUD_BOTH
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);

    // 7E: soft_rst silences active voices while preserving boot2.rom in external SDRAM!
    uint16_t rom_before_0 = tb.sdram.mem[0];
    uint16_t rom_before_1 = tb.sdram.mem[1];
    CHECK(rom_before_0 != 0 || rom_before_1 != 0, "Expected non-zero ROM words in SDRAM before soft_rst");
    tb.emu_w16_d1(5, 0, 0x7F7F);
    tb.run_frames(300);
    tb.dut->soft_rst = 1;
    for (int i = 0; i < 64; ++i) tb.step_sdram(false);
    tb.dut->soft_rst = 0;
    tb.run_frames(600); // Allow EMU8000/GF1 M10K reset sweep to complete
    tb.clear_cap();
    tb.run_frames(300);
    double post_srst_rms = calc_rms(tb.cap_l, 50, 200);
    CHECK(post_srst_rms == 0.0, "Audio not silent after soft_rst: RMS=%.6f", post_srst_rms);
    CHECK(tb.sdram.mem[0] == rom_before_0 && tb.sdram.mem[1] == rom_before_1,
          "soft_rst corrupted boot2.rom in external SDRAM!");
    std::printf("  PASS: Round-15 regressions (DCYSUSV release RMS %.4f->%.6f, HWCF=0x%04X/0x%04X, 0x24A, 0x0E22, soft_rst)\n",
                rel_on_rms, rel_off_rms, hwcf1_rb, hwcf2_rb);

    // ------------------------------------------------------------------------
    // TEST 8: Win95 SB16 PnP/Mixer Mirror + 0xE3 45B + IRQ9/Folded-DMA +
    //         16-Bit ISA Writes + YMF262 OPL3 Fidelity & Mute Regressions
    // ------------------------------------------------------------------------
    std::printf("[TEST 8] Win95 SB16 PnP/Mixer mirror + 0xE3 45B + 16-bit ISA writes + YMF262 OPL3 fidelity...\n");

    // 8A: SB16 0xE3 45-byte copyright string & DSP reset clearing held 0x10 DAC DC offset
    tb.io_write8(0x226, 0x01);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x226, 0x00);
    CHECK(tb.io_read8(0x22A) == 0xAA, "TEST 8A: SB16 reset 0xAA missing");
    tb.io_write8(0x22C, 0xE3);
    std::string e3_str;
    bool e3_saw_nul = false;
    for (int i = 0; i < 48; ++i) {
        int rg = 0;
        while ((tb.io_read8(0x22E) & 0x80) == 0) {
            tb.step_cpu_pci();
            CHECK(++rg < 400, "TEST 8A: 0xE3 read timeout at byte %d", i);
        }
        uint8_t ch = tb.io_read8(0x22A);
        if (ch == 0x00) { e3_saw_nul = true; break; }
        e3_str.push_back((char)ch);
    }
    CHECK(e3_saw_nul && e3_str == "COPYRIGHT (C) CREATIVE TECHNOLOGY LTD, 1992.",
          "TEST 8A: 0xE3 copyright mismatch (len=%zu): '%s'", e3_str.size(), e3_str.c_str());

    // Drive max positive 0x10 Direct DAC sample, confirm non-zero DC, then verify 0x226 DSP reset clears pcm_l/r
    tb.io_write8(0x22C, 0x10);
    tb.io_write8(0x22C, 0xFF);
    tb.clear_cap();
    tb.run_frames(8);
    CHECK(tb.cap_l.back() > 100000 && tb.cap_r.back() > 100000,
          "TEST 8A: 0x10 Direct DAC did not drive positive DC offset (L=%d)", tb.cap_l.back());
    tb.io_write8(0x226, 0x01);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x226, 0x00);
    CHECK(tb.io_read8(0x22A) == 0xAA, "TEST 8A: SB16 second reset 0xAA missing");
    tb.clear_cap();
    tb.run_frames(8);
    CHECK(tb.cap_l.back() == 0 && tb.cap_r.back() == 0,
          "TEST 8A: SB16 DSP reset failed to clear held DAC DC offset (L=%d R=%d)",
          tb.cap_l.back(), tb.cap_r.back());

    // 8B: PnP -> CT1745 Mixer 0x80/0x81 mirror + IRQ 9 + folded 16-bit PCM over 8-bit DMA3 + IRQ=0/DMA=4 disable
    auto send_pnp_key = [&]() {
        tb.io_write8(0x279, 0x00);
        tb.io_write8(0x279, 0x00);
        uint8_t k = 0x6A;
        for (int i = 0; i < 32; ++i) {
            tb.io_write8(0x279, k);
            k = (uint8_t)((k >> 1) | (((k ^ (k >> 1)) & 1) << 7));
        }
    };
    send_pnp_key();
    tb.io_write8(0x279, 0x00); tb.io_write8(0xA79, 0x82); // RD_DATA = 0x20B
    tb.io_write8(0x279, 0x03); tb.io_write8(0xA79, 0x00);
    tb.io_write8(0x279, 0x01);
    for (int bit = 0; bit < 72; ++bit) { (void)tb.io_read8(0x20B); (void)tb.io_read8(0x20B); }
    tb.io_write8(0x279, 0x06); tb.io_write8(0xA79, 0x01); // CSN = 1
    tb.io_write8(0x279, 0x07); tb.io_write8(0xA79, 0x00); // LDN 0
    tb.io_write8(0x279, 0x70); tb.io_write8(0xA79, 0x09); // IRQ = 9
    tb.io_write8(0x279, 0x74); tb.io_write8(0xA79, 0x03); // DMA8 = 3
    tb.io_write8(0x279, 0x75); tb.io_write8(0xA79, 0x04); // DMA16 = 4 (disabled -> fold 16-bit onto DMA3!)
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);

    CHECK(tb.dut->sb_claims_irq9 == 1, "TEST 8B: sb_claims_irq9 must assert when PnP selects IRQ 9");
    tb.io_write8(0x224, 0x80);
    uint8_t mix80_irq9 = tb.io_read8(0x225);
    tb.io_write8(0x224, 0x81);
    uint8_t mix81_dma3 = tb.io_read8(0x225);
    CHECK(mix80_irq9 == 0x01 && mix81_dma3 == 0x08,
          "TEST 8B: PnP->Mixer mirror mismatch for IRQ9/DMA3/no-DMA16: 0x80=0x%02X 0x81=0x%02X",
          mix80_irq9, mix81_dma3);

    // Run 16-bit single-cycle mono PCM (8 samples = 16 bytes) folded over 8-bit DMA3 & firing IRQ 9!
    tb.dma3_buf.clear();
    for (int i = 0; i < 8; ++i) {
        int16_t s = (int16_t)(4000 * ((i & 1) ? -1 : 1));
        tb.dma3_buf.push_back((uint8_t)(s & 0xFF));
        tb.dma3_buf.push_back((uint8_t)((uint16_t)s >> 8));
    }
    tb.dma3_pos    = 0;
    tb.dma3_enable = true;
    tb.io_write8(0x22C, 0x41); tb.io_write8(0x22C, 0xAC); tb.io_write8(0x22C, 0x44); // 44.1 kHz
    tb.io_write8(0x22C, 0xB0); tb.io_write8(0x22C, 0x10); // 16-bit single-cycle mono signed
    tb.io_write8(0x22C, 0x07); tb.io_write8(0x22C, 0x00); // 8 samples
    tb.run_frames(24);
    IsaRsp fold_rsp = get_isa_rsp(tb.dut->isa_rsp);
    CHECK(!tb.dma3_enable && tb.dma3_pos == 16,
          "TEST 8B: Folded 16-bit PCM did not drain 16 bytes via 8-bit DMA3 (pos=%zu)", tb.dma3_pos);
    CHECK((fold_rsp.irq & (1 << 9)) != 0,
          "TEST 8B: Folded 16-bit PCM on PnP IRQ 9 did not assert ISA IRQ 9 (irq=0x%04X)", fold_rsp.irq);
    (void)tb.io_read8(0x22F); // Acknowledge 16-bit IRQ
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    CHECK((get_isa_rsp(tb.dut->isa_rsp).irq & (1 << 9)) == 0, "TEST 8B: 0x22F ack did not clear IRQ 9");

    // Disable IRQ=0 and DMA8=4, DMA16=4 via PnP -> verify Mixer 0x80==0, 0x81==0, sb_claims_irq9==0, 0xF2 silent
    tb.io_write8(0x279, 0x70); tb.io_write8(0xA79, 0x00);
    tb.io_write8(0x279, 0x74); tb.io_write8(0xA79, 0x04);
    tb.io_write8(0x279, 0x75); tb.io_write8(0xA79, 0x04);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x224, 0x80); uint8_t mix80_dis = tb.io_read8(0x225);
    tb.io_write8(0x224, 0x81); uint8_t mix81_dis = tb.io_read8(0x225);
    CHECK(tb.dut->sb_claims_irq9 == 0 && mix80_dis == 0x00 && mix81_dis == 0x00,
          "TEST 8B: PnP IRQ=0/DMA=4 disable mismatch: claim9=%d 0x80=0x%02X 0x81=0x%02X",
          tb.dut->sb_claims_irq9, mix80_dis, mix81_dis);
    tb.io_write8(0x22C, 0xF2);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    CHECK(get_isa_rsp(tb.dut->isa_rsp).irq == 0,
          "TEST 8B: Disabled IRQ=0 leaked ISA IRQ mask 0x%04X", get_isa_rsp(tb.dut->isa_rsp).irq);
    (void)tb.io_read8(0x22E);

    // PnP Config Reset (0x02 = 0x01) restores IRQ5 / DMA1 / DMA5 in Mixer, and legacy Mixer 0x80 write still drives IRQ!
    tb.io_write8(0x279, 0x02); tb.io_write8(0xA79, 0x03); // Reset config + Wait-for-Key
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x224, 0x80); uint8_t mix80_rst = tb.io_read8(0x225);
    tb.io_write8(0x224, 0x81); uint8_t mix81_rst = tb.io_read8(0x225);
    CHECK(mix80_rst == 0x02 && mix81_rst == 0x22,
          "TEST 8B: PnP 0x02 reset did not restore Mixer 0x80=0x02 / 0x81=0x22 (got %02X / %02X)",
          mix80_rst, mix81_rst);
    tb.io_write8(0x224, 0x80); tb.io_write8(0x225, 0x08); // Legacy DOS Mixer selects IRQ 10
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x22C, 0xF2);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    CHECK((get_isa_rsp(tb.dut->isa_rsp).irq & (1 << 10)) != 0,
          "TEST 8B: Legacy Mixer 0x80=0x08 did not route 0xF2 to IRQ 10");
    (void)tb.io_read8(0x22E);

    // 8C: 16-bit atomic ISA word writes (OUT DX, AX across be=0x3, 0xC, and odd 0x6!)
    tb.io_write16(0x224, 0x0280); // Mixer 0x80 <- 0x02 (IRQ 5) in single 16-bit OUT 0x224, AX (be=0x3)
    CHECK(tb.io_read8(0x225) == 0x02, "TEST 8C: 16-bit OUT 0x224, 0x0280 failed");
    tb.io_write16(0x388, 0xFF02); // Timer 1 = 0xFF via 16-bit OUT 0x388, AX (be=0x3)
    tb.io_write16(0x388, 0x2104); // Start Timer 1 via 16-bit OUT 0x388, AX
    tb.run_frames(8);
    CHECK((tb.io_read8(0x388) & 0xC0) == 0xC0, "TEST 8C: 16-bit OUT 0x388, AX did not start OPL3 Timer 1");
    // Odd-lane be=0x6 (port 0x221: writes 0x221 <- 0x80 reset IRQ, then 0x222 <- 0x05 Bank 1 addr!)
    tb.io_write8(0x220, 0x04);
    tb.io_write16(0x221, 0x0580);
    CHECK((tb.io_read8(0x388) & 0xC0) == 0x00, "TEST 8C: Odd-lane 16-bit OUT 0x221 (be=0x6) low byte failed");
    tb.io_write8(0x223, 0x01); // Complete Bank 1 reg 0x05 <- 0x01 latched by high byte of 0x221 write!
    // Also verify 16-bit Bank 1 OUT 0x38A, AX (be=0xC)
    tb.io_write16(0x38A, 0x0005); // NEW <- 0 via 16-bit OUT 0x38A, 0x0005

    // Reset SB16 DSP output to silence so OPL3 tests measure pure FM output
    tb.io_write8(0x226, 0x01);
    for (int i = 0; i < 40; ++i) tb.step_sdram(false);
    tb.io_write8(0x226, 0x00);
    (void)tb.io_read8(0x22A);

    // 8D-1: OPL2 WSE (0x01[5]) gating when NEW=0
    tb.opl_w(true,  0x05, 0x00); // NEW = 0 (OPL2 compatibility)
    tb.opl_w(false, 0x01, 0x00); // WSE = 0 -> wave select forced to pure sine (ws=0)
    tb.opl_w(false, 0x20, 0x21); tb.opl_w(false, 0x40, 0x3F); // Mute modulator
    tb.opl_w(false, 0x23, 0x21); tb.opl_w(false, 0x43, 0x00); // Full carrier, MULT=1, EGT=1
    tb.opl_w(false, 0x63, 0xF0); tb.opl_w(false, 0x83, 0x0F);
    tb.opl_w(false, 0xE3, 0x01); // Half-sine requested (rich 2nd harmonic at 880 Hz ONLY when WSE=1!)
    tb.opl_w(false, 0xC0, 0x01); // Additive (CNT=1); NEW=0 forces CHA=CHB=1 at write time!
    tb.opl_w(false, 0xA0, 580 & 0xFF);
    tb.opl_w(false, 0xB0, 0x20 | (4 << 2) | ((580 >> 8) & 3)); // 440 Hz
    tb.clear_cap();
    tb.run_frames(1200);
    double wse0_f1 = dft_mag_at(tb.cap_l, 150, 900, 440.0);
    double wse0_f2 = dft_mag_at(tb.cap_l, 150, 900, 880.0);
    tb.opl_w(false, 0x01, 0x20); // Enable WSE = 1 -> half-sine ws=1 activates immediately!
    tb.clear_cap();
    tb.run_frames(1200);
    double wse1_f1 = dft_mag_at(tb.cap_l, 150, 900, 440.0);
    double wse1_f2 = dft_mag_at(tb.cap_l, 150, 900, 880.0);
    CHECK(wse0_f1 > 0.02 && wse0_f2 < wse0_f1 * 0.03 && wse1_f2 > wse1_f1 * 0.30,
          "TEST 8D-1: OPL2 WSE (0x01[5]) gating failed: wse0(440=%.4f,880=%.4f) wse1(440=%.4f,880=%.4f)",
          wse0_f1, wse0_f2, wse1_f1, wse1_f2);
    tb.opl_w(false, 0xE3, 0x00);

    // 8D-2: NEW 1 -> 0 mute preservation (clearing 0x105=0 on game exit must NOT un-mute CHA=CHB=0 channels!)
    tb.opl_w(true,  0x05, 0x01); // NEW = 1
    // Also exercise unified address latch (address on 0x38A, data on 0x389!)
    tb.opl_w(true,  0x20, 0x21); tb.opl_w(true, 0x40, 0x3F);
    tb.opl_w(true,  0x23, 0x21); tb.opl_w(true, 0x43, 0x00);
    tb.opl_w(true,  0x63, 0xF0); tb.opl_w(true, 0x83, 0x0F);
    tb.opl_w(true,  0xC0, 0x31); // Bank 1 Ch 9 L+R
    tb.opl_w(true,  0xA0, 580 & 0xFF);
    tb.io_write8(0x38A, 0xB0);
    tb.io_write8(0x389, (uint8_t)(0x20 | (4 << 2) | ((580 >> 8) & 3))); // Unified latch writes Bank 1 0x1B0!
    tb.opl_w(false, 0xC0, 0x01); // Mute Bank 0 Ch 0 (CHA=CHB=0 while KON=1)
    tb.clear_cap();
    tb.run_frames(120);
    CHECK(calc_rms(tb.cap_l, 20, 80) > 0.02, "TEST 8D-2: Unified Bank 1 latch 0x38A->0x389 did not key-on Ch 9");
    tb.opl_w(true,  0xC0, 0x01); // Mute Bank 1 Ch 9 (CHA=CHB=0 while KON=1!)
    tb.run_frames(20);
    tb.clear_cap();
    tb.run_frames(80);
    for (size_t i = 0; i < tb.cap_l.size(); ++i) {
        CHECK(tb.cap_l[i] == 0 && tb.cap_r[i] == 0,
              "TEST 8D-2: Muted CHA=CHB=0 channel leaked audio in NEW=1 at frame %zu", i);
    }
    // Exit OPL3 mode: write 0x105 = 0x00 WITHOUT touching 0xC0/0x1C0 or KON!
    tb.opl_w(true, 0x05, 0x00);
    tb.clear_cap();
    tb.run_frames(160);
    for (size_t i = 0; i < tb.cap_l.size(); ++i) {
        CHECK(tb.cap_l[i] == 0 && tb.cap_r[i] == 0,
              "TEST 8D-2: Clearing 0x105=0 un-muted previously muted channel at frame %zu (L=%d R=%d)!",
              i, tb.cap_l[i], tb.cap_r[i]);
    }
    // Clean up Ch 0 & Ch 9
    tb.opl_w(true,  0x05, 0x01);
    tb.opl_w(false, 0xB0, 0x00);
    tb.opl_w(true,  0xB0, 0x00);
    tb.run_frames(80);

    // 8D-3: 4-Op master channel panning (Op 4 on Slave Ch 3 uses Master Ch 0 CHA/CHB even when 0xC3 has CHA=CHB=0)
    tb.opl_w(true, 0x05, 0x01);
    tb.opl_w(true, 0x04, 0x01); // 4-op pair Ch 0+3
    const uint8_t op4_offs[4] = {0x00, 0x03, 0x08, 0x0B};
    for (int k = 0; k < 4; ++k) {
        tb.opl_w(false, 0x20 + op4_offs[k], 0x21);
        tb.opl_w(false, 0x40 + op4_offs[k], (k == 3) ? 0x02 : 0x3F);
        tb.opl_w(false, 0x60 + op4_offs[k], 0xF0);
        tb.opl_w(false, 0x80 + op4_offs[k], 0x0F);
        tb.opl_w(false, 0xE0 + op4_offs[k], 0x00);
    }
    tb.opl_w(false, 0xC0, 0x10); // Master Ch 0: Left ONLY (CHA=1, CHB=0), CNT0=0
    tb.opl_w(false, 0xC3, 0x00); // Slave  Ch 3: CHA=0, CHB=0, CNT1=0 (FM-FM, Op 4 is sole carrier!)
    tb.opl_w(false, 0xA0, 580 & 0xFF);
    tb.opl_w(false, 0xB0, 0x20 | (4 << 2) | ((580 >> 8) & 3));
    tb.clear_cap();
    tb.run_frames(400);
    double pan4_l = calc_rms(tb.cap_l, 50, 300);
    double pan4_r = calc_rms(tb.cap_r, 50, 300);
    CHECK(pan4_l > 0.02 && pan4_r == 0.0,
          "TEST 8D-3: 4-Op master panning failed (expected L>0.02, R==0.0; got L=%.5f R=%.5f)",
          pan4_l, pan4_r);
    tb.opl_w(false, 0xB0, 0x00);
    tb.opl_w(true,  0x04, 0x00);
    tb.run_frames(120);

    // 8E-1: Non-sustaining EGT=0, AR=15, DR=0, SL=0, RR=13 auto-decay + 0x1FF mute clamp (no 0 dB hang!)
    tb.opl_w(false, 0x20, 0x01); tb.opl_w(false, 0x40, 0x3F);
    tb.opl_w(false, 0x23, 0x01); // EGT=0, MULT=1
    tb.opl_w(false, 0x43, 0x00);
    tb.opl_w(false, 0x63, 0xF0); // AR=15, DR=0!
    tb.opl_w(false, 0x83, 0x0D); // SL=0,  RR=13!
    tb.opl_w(false, 0xC0, 0x31);
    tb.opl_w(false, 0xA0, 580 & 0xFF);
    tb.opl_w(false, 0xB0, 0x00);
    tb.run_frames(20);
    tb.clear_cap();
    tb.opl_w(false, 0xB0, 0x20 | (4 << 2) | ((580 >> 8) & 3));
    tb.run_frames(800);
    int32_t egt0_early_pk = 0, egt0_tail_pk = 0;
    for (size_t i = 0; i < 120 && i < tb.cap_l.size(); ++i)
        egt0_early_pk = std::max(egt0_early_pk, std::abs(tb.cap_l[i]));
    for (size_t i = 650; i < tb.cap_l.size(); ++i)
        egt0_tail_pk = std::max(egt0_tail_pk, std::abs(tb.cap_l[i]));
    CHECK(egt0_early_pk > 100000 && egt0_tail_pk == 0,
          "TEST 8E-1: EGT=0 DR=0 SL=0 voice hung or failed 0x1FF clamp (early_pk=%d tail_pk=%d)",
          egt0_early_pk, egt0_tail_pk);
    tb.opl_w(false, 0xB0, 0x00);
    tb.run_frames(40);

    // 8E-2: SL 3.0 dB/step (SL=4 -> -12 dB = 0.25x amplitude vs SL=0) & KSL 1.5/3.0/6.0 dB/oct ordering
    auto measure_carrier_rms = [&](uint8_t ksl_tl, uint8_t sl_rr, uint8_t blk, uint16_t fnum) -> double {
        tb.opl_w(false, 0xB0, 0x00);
        tb.run_frames(40);
        tb.opl_w(false, 0x23, 0x21); // EGT=1
        tb.opl_w(false, 0x43, ksl_tl);
        tb.opl_w(false, 0x63, 0xFF); // AR=15, DR=15
        tb.opl_w(false, 0x83, sl_rr);
        tb.opl_w(false, 0xA0, (uint8_t)(fnum & 0xFF));
        tb.opl_w(false, 0xB0, (uint8_t)(0x20 | ((blk & 7) << 2) | ((fnum >> 8) & 3)));
        tb.run_frames(60);
        tb.clear_cap();
        tb.run_frames(400);
        return calc_rms(tb.cap_l, 20, 350);
    };
    double rms_sl0 = measure_carrier_rms(0x00, 0x0F, 4, 580);
    double rms_sl4 = measure_carrier_rms(0x00, 0x4F, 4, 580);
    double sl_ratio = (rms_sl0 > 0.0) ? (rms_sl4 / rms_sl0) : 0.0;
    CHECK(sl_ratio > 0.20 && sl_ratio < 0.30,
          "TEST 8E-2: SL=4/SL=0 ratio expected ~0.25 (-12 dB @ 3 dB/step), got %.4f", sl_ratio);

    double rms_ksl0   = measure_carrier_rms(0x00, 0x0F, 6, 0x380); // 0 dB/oct
    double rms_ksl1p5 = measure_carrier_rms(0x40, 0x0F, 6, 0x380); // 1.5 dB/oct (-8.8 dB @ 5.875 oct)
    double rms_ksl3p0 = measure_carrier_rms(0x80, 0x0F, 6, 0x380); // 3.0 dB/oct (-17.6 dB @ 5.875 oct)
    double rms_ksl6p0 = measure_carrier_rms(0xC0, 0x0F, 6, 0x380); // 6.0 dB/oct (-35.3 dB @ 5.875 oct)
    CHECK(rms_ksl0 > rms_ksl1p5 && rms_ksl1p5 > rms_ksl3p0 && rms_ksl3p0 > rms_ksl6p0 && rms_ksl6p0 > 0.0005,
          "TEST 8E-2: KSL ordering expected 0(%.4f) > 1.5(%.4f) > 3.0(%.4f) > 6.0(%.4f)",
          rms_ksl0, rms_ksl1p5, rms_ksl3p0, rms_ksl6p0);

    // Verify 8*pi FM modulation sideband energy (880 Hz / 1320 Hz sidebands on 440 Hz FM pair)
    tb.opl_w(false, 0xB0, 0x00);
    tb.run_frames(40);
    tb.opl_w(false, 0x20, 0x21); tb.opl_w(false, 0x40, 0x10); // Active modulator (-12 dB -> beta ~ pi)
    tb.opl_w(false, 0x60, 0xF0); tb.opl_w(false, 0x80, 0x0F);
    tb.opl_w(false, 0x23, 0xE1); tb.opl_w(false, 0x43, 0x00); // Carrier w/ AM=1, VIB=1, EGT=1, MULT=1
    tb.opl_w(false, 0x63, 0xF0); tb.opl_w(false, 0x83, 0x0F);
    tb.opl_w(false, 0xC0, 0x30); // 2-op FM (CNT=0)
    tb.opl_w(false, 0xBD, 0xC0); // Deep AM (4.8 dB) + Deep VIB (14 cents)
    tb.opl_w(false, 0xA0, 580 & 0xFF);
    tb.opl_w(false, 0xB0, 0x20 | (4 << 2) | ((580 >> 8) & 3));
    tb.clear_cap();
    tb.run_frames(1200);
    double fm8pi_sb2 = dft_mag_at(tb.cap_l, 100, 1000, 880.0);
    double fm8pi_sb3 = dft_mag_at(tb.cap_l, 100, 1000, 1320.0);
    CHECK(fm8pi_sb2 > 0.004 || fm8pi_sb3 > 0.004,
          "TEST 8E-2: 8*pi FM modulation sidebands too weak (sb2=%.5f sb3=%.5f)", fm8pi_sb2, fm8pi_sb3);
    tb.opl_w(false, 0xBD, 0x00);
    tb.opl_w(false, 0xB0, 0x00);
    tb.run_frames(60);

    // 8E-3: Authentic YMF262 Rhythm Mode (forced EGT=0 auto-decay + deterministic Top Cymbal rm_xor)
    const uint8_t rhy_offs[6] = {0x10, 0x13, 0x11, 0x14, 0x12, 0x15};
    for (uint8_t ro : rhy_offs) {
        tb.opl_w(false, 0x20 + ro, 0x21); // EGT=1 deliberately set -> hardware must force EGT=0 in Rhythm Mode!
        tb.opl_w(false, 0x40 + ro, 0x04);
        tb.opl_w(false, 0x60 + ro, 0xF0); // AR=15, DR=0
        tb.opl_w(false, 0x80 + ro, 0x0D); // SL=0,  RR=13
        tb.opl_w(false, 0xE0 + ro, 0x00);
    }
    for (uint8_t ch = 6; ch <= 8; ++ch) {
        tb.opl_w(false, 0xC0 + ch, 0x30);
        tb.opl_w(false, 0xA0 + ch, 0x40 + ch * 0x35);
        tb.opl_w(false, 0xB0 + ch, 0x0D); // KON=0 in 0xB6..0xB8, Block=3
    }
    tb.opl_w(false, 0xBD, 0x20);
    tb.run_frames(20);
    tb.clear_cap();
    tb.opl_w(false, 0xBD, 0x3F); // Trigger all 5 rhythm drums simultaneously via 0xBD[4:0]!
    tb.run_frames(800);
    int32_t rhy_early_pk = 0, rhy_tail_pk = 0;
    for (size_t i = 0; i < 150 && i < tb.cap_l.size(); ++i)
        rhy_early_pk = std::max(rhy_early_pk, std::abs(tb.cap_l[i]));
    for (size_t i = 650; i < tb.cap_l.size(); ++i)
        rhy_tail_pk = std::max(rhy_tail_pk, std::abs(tb.cap_l[i]));
    CHECK(rhy_early_pk > 200000 && rhy_tail_pk == 0,
          "TEST 8E-3: Rhythm Mode drums failed forced EGT=0 auto-decay (early=%d tail=%d)",
          rhy_early_pk, rhy_tail_pk);

    // Top Cymbal (Op 17, 0x15) uses pure rm_xor (ZERO LFSR random flips when FNUM=0 on Ch 7 & Ch 8!)
    tb.opl_w(false, 0xBD, 0x20);
    for (uint8_t ro : rhy_offs) tb.opl_w(false, 0x40 + ro, 0x3F); // Mute other drums
    tb.opl_w(false, 0x40 + 0x15, 0x00); // Unmute Top Cymbal (Op 17)
    tb.opl_w(false, 0x60 + 0x15, 0xF0);
    tb.opl_w(false, 0x80 + 0x15, 0x00); // RR=0 -> hold constant envelope level after attack
    tb.opl_w(false, 0xA7, 0x00); tb.opl_w(false, 0xB7, 0x00); // HH FNUM=0
    tb.opl_w(false, 0xA8, 0x00); tb.opl_w(false, 0xB8, 0x00); // TC FNUM=0
    tb.run_frames(20);
    tb.opl_w(false, 0xBD, 0x22); // Key-on Top Cymbal only
    tb.run_frames(30);           // Settle AR=15 attack
    tb.clear_cap();
    tb.run_frames(120);
    bool tc_stationary = !tb.cap_l.empty() && (std::abs(tb.cap_l[0]) > 50000);
    for (size_t i = 1; i < tb.cap_l.size(); ++i) {
        if (tb.cap_l[i] != tb.cap_l[0]) tc_stationary = false;
    }
    CHECK(tc_stationary,
          "TEST 8E-3: Top Cymbal at FNUM=0 had random LFSR noise flips instead of pure rm_xor (s0=%d)",
          tb.cap_l.empty() ? 0 : tb.cap_l[0]);
    tb.opl_w(false, 0xBD, 0x00);
    tb.opl_w(false, 0x80 + 0x15, 0x0F);
    tb.run_frames(60);

    std::printf("  PASS: Win95 SB16 PnP CTL0001/Mixer mirror/IRQ9/folded-DMA3, 0xE3 45B, 16-bit ISA writes, & YMF262 OPL3 fidelity!\n");

    // ------------------------------------------------------------------------
    // TEST 9: Red Book CD-DA Dual-Clock M10K FIFO + ATAPI/CT1745 CD Mixer
    // ------------------------------------------------------------------------
    std::printf("[TEST 9] Red Book CD-DA 256x32 Dual-Clock FIFO + ATAPI/CT1745 CD Mixer...\n");
    {
        auto sb_mix_w = [&](uint8_t idx, uint8_t val) {
            tb.io_write8(0x224, idx);
            tb.io_write8(0x225, val);
        };
        auto sb_mix_r = [&](uint8_t idx) -> uint8_t {
            tb.io_write8(0x224, idx);
            return tb.io_read8(0x225);
        };

        // Verify CT1745 CD mixer defaults after soft_rst (0x36=0xC0, 0x37=0xC0, 0x28=0xCC, 0x3C=0x1F)
        uint8_t def_36 = sb_mix_r(0x36);
        uint8_t def_37 = sb_mix_r(0x37);
        uint8_t def_28 = sb_mix_r(0x28);
        uint8_t def_3c = sb_mix_r(0x3C);
        CHECK(def_36 == 0xC0 && def_37 == 0xC0 && def_28 == 0xCC && def_3c == 0x1F,
              "Unexpected CT1745 CD mixer reset defaults: 36=%02X 37=%02X 28=%02X 3C=%02X",
              def_36, def_37, def_28, def_3c);

        // Stream 1000 Hz on Left and 2000 Hz on Right through the async clk_cpu -> clk_aud M10K FIFO
        tb.cdda_vol_l      = 0xFF;
        tb.cdda_vol_r      = 0xFF;
        tb.cdda_freq_l     = 1000.0;
        tb.cdda_freq_r     = 2000.0;
        tb.cdda_sample_idx = 0;
        tb.cdda_flush_req  = true;
        tb.cdda_playing    = true;
        tb.cdda_feed_en    = true;
        tb.run_frames(80);
        tb.clear_cap();
        tb.run_frames(1024);

        double mag_l_full = 0.0, mag_r_full = 0.0;
        double pk_l = find_peak_freq(tb.cap_l, 0, 1024, 44100.0, 200.0, 5000.0, &mag_l_full);
        double pk_r = find_peak_freq(tb.cap_r, 0, 1024, 44100.0, 200.0, 5000.0, &mag_r_full);
        double xtalk_l = dft_mag_at(tb.cap_l, 0, 1024, 2000.0);
        double xtalk_r = dft_mag_at(tb.cap_r, 0, 1024, 1000.0);
        CHECK(std::fabs(pk_l - 1000.0) < 50.0 && std::fabs(pk_r - 2000.0) < 50.0 &&
              mag_l_full > 0.045 && mag_r_full > 0.045 && xtalk_l < 0.005 && xtalk_r < 0.005,
              "CD-DA stereo tone mismatch: L=%.1fHz(%.4f) R=%.1fHz(%.4f)",
              pk_l, mag_l_full, pk_r, mag_r_full);

        // Halve ATAPI Left volume (0x80 -> 16/32 = 0.5x) & cut CT1745 Right CD volume to 1/3 (0x37=0x40 -> 8/24)
        tb.cdda_vol_l = 0x80;
        sb_mix_w(0x37, 0x40);
        CHECK(sb_mix_r(0x37) == 0x40 && (sb_mix_r(0x28) & 0x0F) == 0x04,
              "CT1745 0x37/0x28 readback mismatch after CD.R update");
        tb.run_frames(64);
        tb.clear_cap();
        tb.run_frames(1024);
        double mag_l_half  = dft_mag_at(tb.cap_l, 0, 1024, 1000.0);
        double mag_r_third = dft_mag_at(tb.cap_r, 0, 1024, 2000.0);
        double ratio_l = mag_l_half / mag_l_full;
        double ratio_r = mag_r_third / mag_r_full;
        CHECK(ratio_l > 0.45 && ratio_l < 0.55 && ratio_r > 0.28 && ratio_r < 0.38,
              "CD-DA volume scaling ratio out of bounds: ratio_l=%.3f ratio_r=%.3f", ratio_l, ratio_r);

        // Mute CD.L/CD.R via CT1745 Output Mixer Switches (0x3C bits [2:1] = 0)
        sb_mix_w(0x3C, 0x19);
        tb.run_frames(32);
        tb.clear_cap();
        tb.run_frames(256);
        double mute_rms_l = calc_rms(tb.cap_l, 16, 200);
        double mute_rms_r = calc_rms(tb.cap_r, 16, 200);
        CHECK(mute_rms_l == 0.0 && mute_rms_r == 0.0,
              "CT1745 0x3C CD switch mute leaked signal: L=%.6f R=%.6f", mute_rms_l, mute_rms_r);

        // Flush FIFO & stop feeding -> verify cdda_fifo_empty asserts cleanly
        tb.cdda_feed_en   = false;
        tb.cdda_playing   = false;
        tb.cdda_flush_req = true;
        tb.run_frames(16);
        CHECK(tb.dut->cdda_fifo_empty == 1, "cdda_fifo_empty did not assert after FIFO flush");
        std::printf("  PASS: Red Book CD-DA async FIFO & mixer (L=%.1fHz mag=%.3f->%.3f, R=%.1fHz mag=%.3f->%.3f, 0x3C mute=0.0)\n",
                    pk_l, mag_l_full, mag_l_half, pk_r, mag_r_full, mag_r_third);
    }

    std::printf("  SDRAM stats: reads=%d writes=%d refreshes=%d\n",
                tb.sdram.read_count, tb.sdram.write_count, tb.sdram.ref_count);
    std::printf("ALL P1F AUDIO TESTS PASSED (100%%)!\n");
    return 0;
}
