// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Coupled PIIX4 8259A/8254/8237A + audio_subsys (SB16 DSP v4.05 + OPL3)
// stress testbench verifying:
//   - Async 45.1584 MHz clk_aud <-> 80.000 MHz clk_cpu CDC (IRQ + 8237A DMA)
//   - 200+ blocks of 0xC6 8-bit stereo Auto-Init DMA (Ch 1) & 11025 Hz 512B blocks
//   - 200+ blocks of 0xB6 16-bit stereo Auto-Init DMA (Ch 5)
//   - CT1745 Mixer 0x82 IRQ status check + Award BIOS INT 0x0D IMR[5] mask trap
//   - Concurrent 8254 PIT IRQ0 + external IRQ1 / Slave IRQ12 / IRQ14 collisions
//   - DSP 0xD9 / 0xDA width-specific exit auto-init & orphaned DMA ack rejection
//   - Exact sample-by-sample PCM integrity for both USE_MLAB=0 and USE_MLAB=1.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "Vtb_pic_sb16_doom_wrap.h"
#include "verilated.h"

static constexpr uint32_t DDR3_DRAM_BASE = 0x06000000u;

struct DoomSb16Env {
    Vtb_pic_sb16_doom_wrap dut;
    uint64_t cpu_cycle = 0;
    uint64_t aud_acc   = 0; // Fractional accumulator: 45.1584 MHz / 80.000 MHz = 882 / 15625

    std::unordered_map<uint32_t, uint64_t> ddr3;
    std::deque<uint64_t> ddr_rd_q;
    int ddr_rd_delay = 0;

    std::vector<std::pair<int32_t, int32_t>> cap_pcm;
    bool capture_pcm = false;

    // External concurrent IRQ generators: 0=IRQ1, 1=IRQ12, 2=IRQ14
    const int ext_bits[3] = {1, 12, 14};
    bool      ext_line[3] = {false, false, false};
    uint64_t  ext_acked[3]= {0, 0, 0};
    uint64_t  pit_acked   = 0;
    uint32_t  rng         = 0x9E3779B9u;

    // Award BIOS INT 0x0D telltale & spurious counters
    uint8_t   bda_046b            = 0x00u;
    uint64_t  spurious_sb16_irqs  = 0;
    uint64_t  vec_isr_mismatches  = 0;
    uint64_t  sb16_blocks_acked   = 0;

    DoomSb16Env() {
        dut.clk_cpu           = 0;
        dut.pci_ce            = 0;
        dut.clk_aud           = 0;
        dut.rst               = 1;
        dut.por_rst           = 1;
        dut.aud_mode          = 0; // AUD_AWE32 -> SB16 + OPL3 + CTL0028 PnP active
        dut.ext_isa_irq       = 0;
        dut.orphan_dack1_iow  = 0;
        dut.orphan_dack1_data = 0;
        dut.h_valid           = 0;
        dut.h_is_io           = 0;
        dut.h_is_special      = 0;
        dut.h_special_cyc     = 0;
        dut.h_we              = 0;
        dut.h_addr            = 0;
        dut.h_wdata           = 0;
        dut.h_be              = 0;
        dut.ddr_ready         = 1;
        dut.ddr_rvalid        = 0;
        dut.ddr_rdata         = 0;
        dut.eval();
    }

    uint32_t next_rng() {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    }

    void sync_ext_irqs() {
        uint16_t m = 0;
        for (int k = 0; k < 3; ++k) {
            if (ext_line[k]) m |= static_cast<uint16_t>(1u << ext_bits[k]);
        }
        dut.ext_isa_irq = m;
    }

    uint64_t ddr_peek64(uint32_t word_addr) const {
        auto it = ddr3.find(word_addr);
        return (it == ddr3.end()) ? 0ULL : it->second;
    }

    void dram_poke8(uint32_t byte_addr, uint8_t val) {
        uint32_t w    = DDR3_DRAM_BASE + (byte_addr >> 3);
        uint32_t sh   = (byte_addr & 7u) * 8u;
        uint64_t cur  = ddr_peek64(w);
        ddr3[w]       = (cur & ~(0xFFULL << sh)) | (uint64_t(val) << sh);
    }

    void dram_poke16(uint32_t byte_addr, uint16_t val) {
        dram_poke8(byte_addr,     static_cast<uint8_t>(val & 0xFFu));
        dram_poke8(byte_addr + 1, static_cast<uint8_t>((val >> 8) & 0xFFu));
    }

    static int32_t sext24(uint32_t v) {
        v &= 0xFFFFFFu;
        return (v & 0x800000u) ? static_cast<int32_t>(v | 0xFF000000u) : static_cast<int32_t>(v);
    }

    void tick() {
        dut.pci_ce    = ((cpu_cycle & 1ULL) == 0ULL) ? 1 : 0;
        dut.ddr_ready = 1;

        aud_acc += 8820ULL;
        bool do_aud = (aud_acc >= 15625ULL);
        if (do_aud) aud_acc -= 15625ULL;

        dut.clk_cpu = 0;
        if (do_aud) dut.clk_aud = 0;
        dut.eval();

        bool     ddr_v_lat  = dut.ddr_valid && dut.ddr_ready;
        bool     ddr_we_lat = dut.ddr_we;
        uint32_t ddr_a_lat  = dut.ddr_addr;
        uint64_t ddr_w_lat  = dut.ddr_wdata;
        uint8_t  ddr_be_lat = dut.ddr_be;
        uint8_t  ddr_bc_lat = dut.ddr_burstcnt;
        bool     ddr_pop    = (dut.ddr_rvalid != 0);

        dut.clk_cpu = 1;
        if (do_aud) dut.clk_aud = 1;
        dut.eval();
        cpu_cycle++;

        if (do_aud && capture_pcm && dut.pcm_valid) {
            cap_pcm.emplace_back(sext24(dut.pcm_l), sext24(dut.pcm_r));
        }

        if (ddr_pop && !ddr_rd_q.empty()) ddr_rd_q.pop_front();
        if (ddr_rd_delay > 0) ddr_rd_delay--;

        if (ddr_v_lat) {
            if (ddr_we_lat) {
                uint64_t cur  = ddr_peek64(ddr_a_lat);
                uint64_t mask = 0;
                for (int b = 0; b < 8; ++b) {
                    if (ddr_be_lat & (1u << b)) mask |= (0xFFULL << (b * 8));
                }
                ddr3[ddr_a_lat] = (cur & ~mask) | (ddr_w_lat & mask);
            } else {
                int cnt = (ddr_bc_lat == 0) ? 1 : int(ddr_bc_lat);
                for (int i = 0; i < cnt; ++i) {
                    ddr_rd_q.push_back(ddr_peek64(ddr_a_lat + uint32_t(i)));
                }
                ddr_rd_delay = 1;
            }
        }

        if (!ddr_rd_q.empty() && ddr_rd_delay == 0) {
            dut.ddr_rvalid = 1;
            dut.ddr_rdata  = ddr_rd_q.front();
        } else {
            dut.ddr_rvalid = 0;
            dut.ddr_rdata  = 0;
        }
        dut.eval();
    }

    void host_idle() {
        dut.h_valid       = 0;
        dut.h_is_io       = 0;
        dut.h_is_special  = 0;
        dut.h_special_cyc = 0;
        dut.h_we          = 0;
        dut.h_addr        = 0;
        dut.h_wdata       = 0;
        dut.h_be          = 0;
    }

    void wait_host_ready() {
        int g = 0;
        while (!dut.h_ready && g++ < 10000) tick();
        if (g >= 10000) {
            std::fprintf(stderr, "FATAL: host_rsp.ready timeout\n");
            std::exit(1);
        }
    }

    void io_outb(uint16_t port, uint8_t val) {
        wait_host_ready();
        uint8_t lane = port & 7u;
        dut.h_valid  = 1;
        dut.h_is_io  = 1;
        dut.h_we     = 1;
        dut.h_addr   = port;
        dut.h_wdata  = uint64_t(val) << (lane * 8u);
        dut.h_be     = uint8_t(1u << lane);
        tick();
        host_idle();
        wait_host_ready();
    }

    uint8_t io_inb(uint16_t port) {
        wait_host_ready();
        uint8_t lane = port & 7u;
        dut.h_valid  = 1;
        dut.h_is_io  = 1;
        dut.h_we     = 0;
        dut.h_addr   = port;
        dut.h_be     = uint8_t(1u << lane);
        tick();
        host_idle();
        int g = 0;
        while (!dut.h_rvalid && g++ < 10000) tick();
        if (g >= 10000) {
            std::fprintf(stderr, "FATAL: io_inb(0x%04X) timeout\n", port);
            std::exit(1);
        }
        uint8_t r = static_cast<uint8_t>((dut.h_rdata >> (lane * 8u)) & 0xFFu);
        tick();
        return r;
    }

    uint8_t host_inta() {
        wait_host_ready();
        dut.h_valid       = 1;
        dut.h_is_special  = 1;
        dut.h_special_cyc = 1; // HOST_SPEC_INTA
        tick();
        host_idle();
        int g = 0;
        while (!dut.h_rvalid && g++ < 500) tick();
        uint8_t vec = static_cast<uint8_t>(dut.h_rdata & 0xFFu);
        tick();
        return vec;
    }

    void reset() {
        dut.rst     = 1;
        dut.por_rst = 1;
        for (int i = 0; i < 32; ++i) tick();
        dut.rst     = 0;
        dut.por_rst = 0;
        for (int i = 0; i < 1150; ++i) tick();
    }
};

#define CHECK(cond, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: ", __FILE__, __LINE__); \
        std::fprintf(stderr, __VA_ARGS__); \
        std::fprintf(stderr, "\n"); \
        return 1; \
    } \
} while (0)

static uint8_t gen_u8_l(uint32_t blk, uint32_t idx) {
    uint8_t v = static_cast<uint8_t>(((blk * 29u + idx * 17u + 0x15u) & 0xFEu) | 0x01u);
    return (v == 0x80u) ? 0x81u : v; // Non-zero signed PCM after ^ 0x80
}

static uint8_t gen_u8_r(uint32_t blk, uint32_t idx) {
    uint8_t v = static_cast<uint8_t>(((blk * 43u + idx * 23u + 0x63u) & 0xFEu) | 0x01u);
    return (v == 0x80u) ? 0x83u : v;
}

static int16_t gen_s16_l(uint32_t blk, uint32_t idx) {
    int32_t v = static_cast<int32_t>(((blk * 1973u + idx * 613u + 0x1234u) & 0x7FFEu)) - 16384;
    return (v == 0) ? int16_t(321) : static_cast<int16_t>(v);
}

static int16_t gen_s16_r(uint32_t blk, uint32_t idx) {
    int32_t v = static_cast<int32_t>(((blk * 2749u + idx * 911u + 0x4321u) & 0x7FFEu)) - 16384;
    return (v == 0) ? int16_t(-457) : static_cast<int16_t>(v);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    DoomSb16Env env;
    env.reset();

    // -------------------------------------------------------------------------
    // 1. Initialize 8259A PICs (DOS 0x08 / 0x70), 8254 PIT Ch0, & SB16 DSP v4.05
    // -------------------------------------------------------------------------
    env.io_outb(0x04D0, 0x00u);
    env.io_outb(0x04D1, 0x00u);
    env.io_outb(0x0020, 0x11u); env.io_outb(0x0021, 0x08u); env.io_outb(0x0021, 0x04u); env.io_outb(0x0021, 0x01u);
    env.io_outb(0x00A0, 0x11u); env.io_outb(0x00A1, 0x70u); env.io_outb(0x00A1, 0x02u); env.io_outb(0x00A1, 0x01u);
    // Unmask IRQ 0, 1, 2, 5 on Master (0xD8); IRQ 12, 14 on Slave (0xAF)
    env.io_outb(0x0021, 0xD8u);
    env.io_outb(0x00A1, 0xAFu);
    env.io_outb(0x0020, 0x0Bu); // Master OCW3 read ISR
    env.io_outb(0x00A0, 0x0Bu); // Slave  OCW3 read ISR

    // Reset SB16 DSP & check 0xAA + DSP version 4.05
    env.io_outb(0x0226, 0x01u);
    for (int i = 0; i < 120; ++i) env.tick();
    env.io_outb(0x0226, 0x00u);
    CHECK((env.io_inb(0x022E) & 0x80u) != 0u, "SB16 0x22E not ready after reset");
    CHECK(env.io_inb(0x022A) == 0xAAu, "SB16 reset signature != 0xAA");
    env.io_outb(0x022C, 0xE1u);
    uint8_t vmaj = env.io_inb(0x022A);
    uint8_t vmin = env.io_inb(0x022A);
    CHECK(vmaj == 0x04u && vmin == 0x05u, "SB16 DSP version %u.%02u != 4.05", vmaj, vmin);

    // 1a. Verify SB16 DSP 0xE3 45-byte copyright string (M10K under USE_MLAB=0, LUT ROM under USE_MLAB=1)
    env.io_outb(0x022C, 0xE3u);
    std::string copy_str;
    for (int i = 0; i < 48; ++i) {
        int rg = 0;
        while ((env.io_inb(0x022E) & 0x80u) == 0u && rg++ < 200) env.tick();
        CHECK(rg < 200, "SB16 0xE3 read timeout at byte %d", i);
        uint8_t ch = env.io_inb(0x022A);
        if (ch == 0x00u) break;
        copy_str.push_back(static_cast<char>(ch));
    }
    CHECK(copy_str == "COPYRIGHT (C) CREATIVE TECHNOLOGY LTD, 1992.",
          "SB16 0xE3 copyright mismatch: '%s'", copy_str.c_str());

    // 1b. Verify CTL0028 ISA PnP v1.0a serial isolation & resource ROM (LUT ROM under USE_MLAB=1)
    env.io_outb(0x0279, 0x00u);
    env.io_outb(0x0279, 0x00u);
    uint8_t pnp_lfsr = 0x6Au;
    for (int i = 0; i < 32; ++i) {
        env.io_outb(0x0279, pnp_lfsr);
        uint8_t b7 = (pnp_lfsr ^ (pnp_lfsr >> 1)) & 1u;
        pnp_lfsr = static_cast<uint8_t>((pnp_lfsr >> 1) | (b7 << 7));
    }
    env.io_outb(0x0279, 0x00u); env.io_outb(0x0A79, 0x82u); // RD_DATA = 0x20B
    env.io_outb(0x0279, 0x03u); env.io_outb(0x0A79, 0x00u); // Wake CSN 0
    env.io_outb(0x0279, 0x01u); // Serial Isolation
    uint64_t pnp_ser_lo = 0;
    uint8_t  pnp_ser_csum = 0, pnp_exp_csum = 0x6Au;
    for (int bit = 0; bit < 72; ++bit) {
        uint8_t b0 = env.io_inb(0x020B);
        uint8_t b1 = env.io_inb(0x020B);
        uint8_t bv = (b0 == 0x55u && b1 == 0xAAu) ? 1u : 0u;
        if (bit < 64) {
            if (bv) pnp_ser_lo |= (1ULL << bit);
            pnp_exp_csum = static_cast<uint8_t>(((((pnp_exp_csum ^ (pnp_exp_csum >> 1)) & 1u) ^ bv) << 7) | (pnp_exp_csum >> 1));
        } else if (bv) {
            pnp_ser_csum |= static_cast<uint8_t>(1u << (bit - 64));
        }
    }
    CHECK(static_cast<uint32_t>(pnp_ser_lo & 0xFFFFFFFFULL) == 0x28008C0Eu &&
          pnp_ser_csum == 0xE6u && pnp_ser_csum == pnp_exp_csum,
          "CTL0028 PnP Serial ID mismatch: id=0x%08X csum=0x%02X exp=0x%02X",
          static_cast<uint32_t>(pnp_ser_lo & 0xFFFFFFFFULL), pnp_ser_csum, pnp_exp_csum);
    env.io_outb(0x0279, 0x06u); env.io_outb(0x0A79, 0x01u); // Assign CSN 1
    env.io_outb(0x0279, 0x03u); env.io_outb(0x0A79, 0x01u); // Wake[1] rewinds to 9-byte header
    env.io_outb(0x0279, 0x04u);
    uint8_t pnp_hdr[9] = {};
    for (int i = 0; i < 9; ++i) pnp_hdr[i] = env.io_inb(0x020B);
    CHECK(pnp_hdr[0] == 0x0Eu && pnp_hdr[1] == 0x8Cu && pnp_hdr[2] == 0x00u &&
          pnp_hdr[3] == 0x28u && pnp_hdr[8] == 0xE6u,
          "CTL0028 PnP Wake[1] header mismatch: %02X %02X %02X %02X .. %02X",
          pnp_hdr[0], pnp_hdr[1], pnp_hdr[2], pnp_hdr[3], pnp_hdr[8]);
    std::vector<uint8_t> pnp_res;
    uint8_t pnp_rsum = 0;
    while (pnp_res.size() < 128) {
        uint8_t b = env.io_inb(0x020B);
        pnp_res.push_back(b);
        pnp_rsum = static_cast<uint8_t>(pnp_rsum + b);
        if (b == 0x79u) {
            uint8_t cb = env.io_inb(0x020B);
            pnp_res.push_back(cb);
            pnp_rsum = static_cast<uint8_t>(pnp_rsum + cb);
            break;
        }
    }
    CHECK(pnp_res.size() == 87u && pnp_res[0] == 0x0Au && pnp_res[85] == 0x79u &&
          pnp_res[86] == 0x73u && pnp_rsum == 0x00u,
          "CTL0028 PnP resource ROM mismatch: len=%zu sum=0x%02X", pnp_res.size(), pnp_rsum);
    CHECK(pnp_res[19] == 0x0Eu && pnp_res[20] == 0x8Cu && pnp_res[21] == 0x00u && pnp_res[22] == 0x01u &&
          pnp_res[34] == 0x00u && pnp_res[38] == 0x30u && pnp_res[65] == 0x0Bu &&
          pnp_res[77] == 0x47u && pnp_res[79] == 0x00u && pnp_res[80] == 0x02u && pnp_res[84] == 0x08u,
          "CTL0028 PnP descriptors (CTL0001 / MPU align 0x30 / DF1 DMA 0x0B / Gameport 0x200..0x207) mismatch");
    env.io_outb(0x0279, 0x02u); env.io_outb(0x0A79, 0x02u); // Return to Wait-for-Key

    // 1c. Verify DOS_ULTIMATE=1 dual-read MLAB pit_ram (Ch2 count/latch/readback)
    env.io_outb(0x0043, 0xB4u); // Ch2 Mode 2 LSB/MSB
    env.io_outb(0x0042, 0x34u);
    env.io_outb(0x0042, 0x12u); // Reload = 0x1234
    for (int i = 0; i < 200; ++i) env.tick();
    env.io_outb(0x0043, 0x80u); // Latch Ch2 count
    uint16_t pit_c2 = static_cast<uint16_t>(env.io_inb(0x0042)) |
                      (static_cast<uint16_t>(env.io_inb(0x0042)) << 8);
    CHECK(pit_c2 > 0x1200u && pit_c2 <= 0x1234u, "DOS_ULTIMATE MLAB pit_ram Ch2 latch mismatch: 0x%04X", pit_c2);
    std::printf("  PASS: SB16 0xE3 45B copyright ROM, CTL0028/CTL0001 ISA PnP (87B resource ROM), & DOS_ULTIMATE MLAB pit_ram\n");

    // Silence OPL3 so 44.1 kHz pcm_out carries pure SB16 voice output (scale = 24 * 4 = 96)
    env.io_outb(0x038A, 0x05u); env.io_outb(0x038B, 0x01u);

    // Arm high-rate 8254 PIT Ch0 Mode 2 (count = 5 -> frequent IRQ0 vs IRQ5 collisions)
    env.io_outb(0x0043, 0x34u);
    env.io_outb(0x0040, 0x05u);
    env.io_outb(0x0040, 0x00u);

    // Generic interrupt dispatcher matching FastDoom SB_ServiceInterrupt + Award BIOS F000:EF6F
    auto service_pending_irq = [&](bool expect_16bit, auto&& on_sb16_block) {
        if (!env.dut.sb_intr) return;
        // Inject occasional T-1 -> T concurrent IRQ1 / IRQ12 / IRQ14 edges while sb_intr is high
        uint32_t r = env.next_rng();
        if ((r & 3u) == 0u) {
            int ch = int((r >> 2) % 3u);
            if (!env.ext_line[ch]) {
                env.ext_line[ch] = true;
                env.sync_ext_irqs();
                if (r & 0x20u) env.tick();
                if (r & 0x40u) env.tick();
            }
        }

        uint8_t vec   = env.host_inta();
        uint8_t m_isr = env.io_inb(0x0020);

        if (vec == 0x08u) {
            if ((m_isr & 0x01u) == 0u) env.vec_isr_mismatches++;
            env.pit_acked++;
            // Exercise concurrent OPL3 register writes inside PIT timer ISR (silent reg 0x08)
            if ((env.pit_acked & 15ULL) == 0ULL) {
                env.io_outb(0x0388, 0x08u);
                env.io_outb(0x0389, 0x00u);
            }
            env.io_outb(0x0020, 0x20u);
        } else if (vec == 0x09u) {
            if ((m_isr & 0x02u) == 0u) env.vec_isr_mismatches++;
            env.ext_line[0] = false;
            env.sync_ext_irqs();
            env.ext_acked[0]++;
            env.io_outb(0x0020, 0x20u);
        } else if (vec == 0x0Du) {
            if ((m_isr & 0x20u) == 0u) env.vec_isr_mismatches++;
            // Exact SB_ServiceInterrupt sequence: out 0x224, 0x82; in 0x225
            env.io_outb(0x0224, 0x82u);
            uint8_t st = env.io_inb(0x0225);
            if ((st & 0x03u) == 0u) {
                // Chain to Award BIOS F000:EF6F default INT 0x0D: masks IMR[5]=1
                env.spurious_sb16_irqs++;
                uint8_t imr = env.io_inb(0x0021);
                env.io_outb(0x0021, static_cast<uint8_t>((imr | 0x20u) & 0xFBu));
                env.bda_046b = 0x20u;
                env.io_outb(0x0020, 0x20u);
            } else {
                if (expect_16bit) {
                    if ((st & 0x03u) != 0x02u) env.spurious_sb16_irqs++;
                } else {
                    if ((st & 0x03u) != 0x01u) env.spurious_sb16_irqs++;
                }
                if (st & 0x02u) (void)env.io_inb(0x022F);
                if (st & 0x01u) (void)env.io_inb(0x022E);
                uint32_t done_blk = static_cast<uint32_t>(env.sb16_blocks_acked++);
                on_sb16_block(done_blk);
                env.io_outb(0x0020, 0x20u);
            }
        } else if (vec == 0x74u || vec == 0x76u) {
            uint8_t s_bit = vec - 0x70u;
            uint8_t s_isr = env.io_inb(0x00A0);
            if ((m_isr & 0x04u) == 0u || (s_isr & (1u << s_bit)) == 0u) env.vec_isr_mismatches++;
            int ch = (vec == 0x74u) ? 1 : 2;
            env.ext_line[ch] = false;
            env.sync_ext_irqs();
            env.ext_acked[ch]++;
            env.io_outb(0x00A0, 0x20u);
            env.io_outb(0x0020, 0x20u);
        } else {
            env.vec_isr_mismatches++;
        }
    };

    // -------------------------------------------------------------------------
    // 2. 200 Blocks of 0xC6 8-Bit Unsigned Stereo Auto-Init DMA (8237A Ch 1)
    // -------------------------------------------------------------------------
    std::printf("[P1F-DOOM 1] 200 blocks of 0xC6 8-bit stereo Auto-Init DMA + IRQ collisions...\n");
    constexpr uint32_t RING8_BASE   = 0x00010000u;
    constexpr uint32_t SLICES8      = 8u;
    constexpr uint32_t FRAMES_BLK8  = 16u;
    constexpr uint32_t BYTES_BLK8   = FRAMES_BLK8 * 2u; // 32 bytes/block
    constexpr uint32_t RING8_BYTES  = SLICES8 * BYTES_BLK8; // 256-byte circular ring
    constexpr uint32_t TOTAL_BLKS8  = 200u;

    auto fill_slice8 = [&](uint32_t slice_idx, uint32_t blk_id) {
        uint32_t base = RING8_BASE + slice_idx * BYTES_BLK8;
        for (uint32_t f = 0; f < FRAMES_BLK8; ++f) {
            env.dram_poke8(base + 2u * f,     gen_u8_l(blk_id, f));
            env.dram_poke8(base + 2u * f + 1, gen_u8_r(blk_id, f));
        }
    };
    for (uint32_t s = 0; s < SLICES8; ++s) fill_slice8(s, s);

    // Program 8237A Ch 1 Auto-Init Read (0x59)
    env.io_outb(0x000A, 0x05u); // Mask Ch 1
    env.io_outb(0x000C, 0x00u); // Clear byte pointer FF
    env.io_outb(0x000B, 0x59u); // Single, Inc, Auto-Init, Read-from-Mem, Ch 1
    env.io_outb(0x0002, static_cast<uint8_t>(RING8_BASE & 0xFFu));
    env.io_outb(0x0002, static_cast<uint8_t>((RING8_BASE >> 8) & 0xFFu));
    env.io_outb(0x0083, static_cast<uint8_t>((RING8_BASE >> 16) & 0xFFu));
    uint16_t cnt8 = static_cast<uint16_t>(RING8_BYTES - 1u);
    env.io_outb(0x0003, static_cast<uint8_t>(cnt8 & 0xFFu));
    env.io_outb(0x0003, static_cast<uint8_t>((cnt8 >> 8) & 0xFFu));
    env.io_outb(0x000A, 0x01u); // Unmask Ch 1

    env.cap_pcm.clear();
    env.capture_pcm       = true;
    env.sb16_blocks_acked = 0;
    bool sent_d9_noop     = false;
    bool sent_da_exit     = false;

    // SB16 44100 Hz (exact 1:1 with 1024-cycle clk_aud frame), Speaker On, 0xC6 Auto-Init
    env.io_outb(0x022C, 0x41u); env.io_outb(0x022C, 0xACu); env.io_outb(0x022C, 0x44u);
    env.io_outb(0x022C, 0xD1u);
    env.io_outb(0x022C, 0xC6u);
    env.io_outb(0x022C, 0x20u); // 8-bit unsigned stereo
    env.io_outb(0x022C, static_cast<uint8_t>((BYTES_BLK8 - 1u) & 0xFFu));
    env.io_outb(0x022C, static_cast<uint8_t>(((BYTES_BLK8 - 1u) >> 8) & 0xFFu));

    uint64_t guard_cyc = 0;
    while (env.sb16_blocks_acked < TOTAL_BLKS8 && guard_cyc++ < 15000000ULL) {
        if ((env.next_rng() & 0x1FFu) == 0u) {
            int ch = int(env.next_rng() % 3u);
            env.ext_line[ch] = true;
            env.sync_ext_irqs();
        }
        env.tick();
        if (env.dut.sb_intr) {
            service_pending_irq(/*expect_16bit=*/false, [&](uint32_t done_blk) {
                // Refill consumed slice for upcoming ring wrap (MV_ServiceVoc behavior)
                uint32_t next_blk = done_blk + SLICES8;
                if (next_blk < TOTAL_BLKS8) {
                    fill_slice8(done_blk % SLICES8, next_blk);
                }
                if (done_blk == 49u && !sent_d9_noop) {
                    // 0xD9 (16-bit exit auto-init) is ignored during 8-bit DMA
                    env.io_outb(0x022C, 0xD9u);
                    sent_d9_noop = true;
                }
                if (done_blk == (TOTAL_BLKS8 - 2u) && !sent_da_exit) {
                    // 0xDA (8-bit exit auto-init) cleanly halts after block TOTAL_BLKS8 - 1
                    env.io_outb(0x022C, 0xDAu);
                    sent_da_exit = true;
                }
            });
        }
    }
    // Run ~40 extra 44.1 kHz frames to confirm 0xDA stopped playback (no block 201 IRQ)
    for (int i = 0; i < 80000; ++i) {
        env.tick();
        if (env.dut.sb_intr) {
            service_pending_irq(/*expect_16bit=*/false, [&](uint32_t) {});
        }
    }
    env.capture_pcm = false;

    env.io_outb(0x0224, 0x82u);
    uint8_t diag_mix82 = env.io_inb(0x0225);
    CHECK(env.sb16_blocks_acked == TOTAL_BLKS8,
          "0xC6 expected %u blocks, got %llu (IMR=0x%02X M_ISR=0x%02X S_ISR=0x%02X MIX82=0x%02X BDA=0x%02X spurious=%llu mis=%llu pit=%llu)",
          TOTAL_BLKS8, (unsigned long long)env.sb16_blocks_acked,
          env.io_inb(0x0021), env.io_inb(0x0020), env.io_inb(0x00A0), diag_mix82, env.bda_046b,
          (unsigned long long)env.spurious_sb16_irqs, (unsigned long long)env.vec_isr_mismatches,
          (unsigned long long)env.pit_acked);
    CHECK(env.spurious_sb16_irqs == 0ULL && env.bda_046b == 0x00u && (env.io_inb(0x0021) & 0x20u) == 0u,
          "0xC6 saw spurious SB16 IRQ (count=%llu, BDA=0x%02X, IMR=0x%02X)",
          (unsigned long long)env.spurious_sb16_irqs, env.bda_046b, env.io_inb(0x0021));
    CHECK(env.vec_isr_mismatches == 0ULL, "0xC6 vector-vs-ISR mismatches=%llu",
          (unsigned long long)env.vec_isr_mismatches);

    // Verify exact stereo sample sequence across all 200 * 16 = 3,200 frames
    size_t start8 = 0;
    while (start8 < env.cap_pcm.size() && env.cap_pcm[start8].first == 0 && env.cap_pcm[start8].second == 0) {
        start8++;
    }
    const size_t exp_frames8 = size_t(TOTAL_BLKS8) * FRAMES_BLK8;
    CHECK(start8 + exp_frames8 <= env.cap_pcm.size(),
          "0xC6 captured too few PCM frames: start=%zu total=%zu need=%zu",
          start8, env.cap_pcm.size(), exp_frames8);
    uint64_t sample_err8 = 0;
    for (uint32_t b = 0; b < TOTAL_BLKS8; ++b) {
        for (uint32_t f = 0; f < FRAMES_BLK8; ++f) {
            int16_t s_l = static_cast<int16_t>(uint16_t(gen_u8_l(b, f) ^ 0x80u) << 8);
            int16_t s_r = static_cast<int16_t>(uint16_t(gen_u8_r(b, f) ^ 0x80u) << 8);
            int32_t e_l = int32_t(s_l) * 96;
            int32_t e_r = int32_t(s_r) * 96;
            auto got = env.cap_pcm[start8 + size_t(b) * FRAMES_BLK8 + f];
            if (got.first != e_l || got.second != e_r) sample_err8++;
        }
    }
    CHECK(sample_err8 == 0ULL, "0xC6 stereo sample integrity mismatches=%llu", (unsigned long long)sample_err8);
    std::printf("  PASS: 200 x 0xC6 blocks (3,200 stereo frames exact), 0 spurious IRQs, 0xD9 ignored / 0xDA exited\n");

    // -------------------------------------------------------------------------
    // 3. Exact FastDoom 11025 Hz, 512B/IRQ, 4096B Ch 1 Ring (16 blocks = 2 wraps)
    // -------------------------------------------------------------------------
    std::printf("[P1F-DOOM 2] Exact 11025 Hz 512B/block 4096B ring 0xC6 Auto-Init (16 blocks)...\n");
    constexpr uint32_t DOOM_RING_BASE  = 0x00014000u;
    constexpr uint32_t DOOM_SLICES     = 8u;
    constexpr uint32_t DOOM_FRAMES_BLK = 256u;
    constexpr uint32_t DOOM_BYTES_BLK  = 512u;
    constexpr uint32_t DOOM_RING_BYTES = 4096u;
    constexpr uint32_t DOOM_BLKS       = 16u;

    auto fill_doom_slice = [&](uint32_t slice_idx, uint32_t blk_id) {
        uint32_t base = DOOM_RING_BASE + slice_idx * DOOM_BYTES_BLK;
        for (uint32_t f = 0; f < DOOM_FRAMES_BLK; ++f) {
            env.dram_poke8(base + 2u * f,     gen_u8_l(blk_id + 500u, f));
            env.dram_poke8(base + 2u * f + 1, gen_u8_r(blk_id + 500u, f));
        }
    };
    for (uint32_t s = 0; s < DOOM_SLICES; ++s) fill_doom_slice(s, s);

    env.io_outb(0x000A, 0x05u);
    env.io_outb(0x000C, 0x00u);
    env.io_outb(0x000B, 0x59u);
    env.io_outb(0x0002, static_cast<uint8_t>(DOOM_RING_BASE & 0xFFu));
    env.io_outb(0x0002, static_cast<uint8_t>((DOOM_RING_BASE >> 8) & 0xFFu));
    env.io_outb(0x0083, static_cast<uint8_t>((DOOM_RING_BASE >> 16) & 0xFFu));
    env.io_outb(0x0003, 0xFFu);
    env.io_outb(0x0003, 0x0Fu); // 0x0FFF = 4096 bytes
    env.io_outb(0x000A, 0x01u);

    // Silence DAC hold to 0 before capture so start alignment is unambiguous
    env.io_outb(0x022C, 0x10u); env.io_outb(0x022C, 0x80u);
    for (int i = 0; i < 4000; ++i) env.tick();

    env.cap_pcm.clear();
    env.capture_pcm       = true;
    env.sb16_blocks_acked = 0;
    bool doom_sent_da     = false;

    env.io_outb(0x022C, 0x41u); env.io_outb(0x022C, 0x2Bu); env.io_outb(0x022C, 0x11u); // 11025 Hz
    env.io_outb(0x022C, 0x42u); env.io_outb(0x022C, 0x2Bu); env.io_outb(0x022C, 0x11u);
    env.io_outb(0x022C, 0xC6u); env.io_outb(0x022C, 0x20u); env.io_outb(0x022C, 0xFFu); env.io_outb(0x022C, 0x01u);

    guard_cyc = 0;
    while (env.sb16_blocks_acked < DOOM_BLKS && guard_cyc++ < 40000000ULL) {
        if ((env.next_rng() & 0x1FFu) == 0u) {
            int ch = int(env.next_rng() % 3u);
            env.ext_line[ch] = true;
            env.sync_ext_irqs();
        }
        env.tick();
        if (env.dut.sb_intr) {
            service_pending_irq(/*expect_16bit=*/false, [&](uint32_t done_blk) {
                uint32_t next_blk = done_blk + DOOM_SLICES;
                if (next_blk < DOOM_BLKS) fill_doom_slice(done_blk % DOOM_SLICES, next_blk);
                if (done_blk == (DOOM_BLKS - 2u) && !doom_sent_da) {
                    env.io_outb(0x022C, 0xDAu);
                    doom_sent_da = true;
                }
            });
        }
    }
    for (int i = 0; i < 20000; ++i) {
        env.tick();
        if (env.dut.sb_intr) service_pending_irq(/*expect_16bit=*/false, [&](uint32_t) {});
    }
    env.capture_pcm = false;

    CHECK(env.sb16_blocks_acked == DOOM_BLKS && env.spurious_sb16_irqs == 0ULL &&
          env.vec_isr_mismatches == 0ULL && (env.io_inb(0x0021) & 0x20u) == 0u,
          "11025 Hz 512B/block failed: blocks=%llu spurious=%llu mismatches=%llu IMR=0x%02X",
          (unsigned long long)env.sb16_blocks_acked, (unsigned long long)env.spurious_sb16_irqs,
          (unsigned long long)env.vec_isr_mismatches, env.io_inb(0x0021));

    // At 11025 Hz, each stereo sample is held for exactly 4 x 44100 Hz output frames
    size_t start_d = 0;
    while (start_d < env.cap_pcm.size() && env.cap_pcm[start_d].first == 0 && env.cap_pcm[start_d].second == 0) {
        start_d++;
    }
    uint64_t doom_sample_err = 0;
    const size_t exp_doom_44k = size_t(DOOM_BLKS) * DOOM_FRAMES_BLK * 4u;
    CHECK(start_d + exp_doom_44k <= env.cap_pcm.size(),
          "11025 Hz captured too few frames: start=%zu total=%zu need=%zu",
          start_d, env.cap_pcm.size(), exp_doom_44k);
    for (uint32_t b = 0; b < DOOM_BLKS; ++b) {
        for (uint32_t f = 0; f < DOOM_FRAMES_BLK; ++f) {
            int32_t e_l = int32_t(static_cast<int16_t>(uint16_t(gen_u8_l(b + 500u, f) ^ 0x80u) << 8)) * 96;
            int32_t e_r = int32_t(static_cast<int16_t>(uint16_t(gen_u8_r(b + 500u, f) ^ 0x80u) << 8)) * 96;
            for (uint32_t rep = 0; rep < 4u; ++rep) {
                auto got = env.cap_pcm[start_d + (size_t(b) * DOOM_FRAMES_BLK + f) * 4u + rep];
                if (got.first != e_l || got.second != e_r) doom_sample_err++;
            }
        }
    }
    CHECK(doom_sample_err == 0ULL, "11025 Hz 4096B ring sample mismatches=%llu", (unsigned long long)doom_sample_err);
    std::printf("  PASS: 16 x 512B 11025 Hz blocks (16,384 44.1 kHz frames exact across 2 ring wraps)\n");

    // -------------------------------------------------------------------------
    // 4. 200 Blocks of 0xB6 16-Bit Signed Stereo Auto-Init DMA (8237A Ch 5)
    // -------------------------------------------------------------------------
    std::printf("[P1F-DOOM 3] 200 blocks of 0xB6 16-bit stereo Auto-Init DMA + IRQ collisions...\n");
    constexpr uint32_t RING16_BASE  = 0x00020000u; // 128 KB boundary (16-bit DMA page 0x02, word 0x0000)
    constexpr uint32_t SLICES16     = 8u;
    constexpr uint32_t FRAMES_BLK16 = 16u;
    constexpr uint32_t WORDS_BLK16  = FRAMES_BLK16 * 2u; // 32 words = 64 bytes/block
    constexpr uint32_t RING16_WORDS = SLICES16 * WORDS_BLK16; // 256 words = 512 bytes
    constexpr uint32_t TOTAL_BLKS16 = 200u;

    auto fill_slice16 = [&](uint32_t slice_idx, uint32_t blk_id) {
        uint32_t base = RING16_BASE + slice_idx * WORDS_BLK16 * 2u;
        for (uint32_t f = 0; f < FRAMES_BLK16; ++f) {
            env.dram_poke16(base + 4u * f,     static_cast<uint16_t>(gen_s16_l(blk_id, f)));
            env.dram_poke16(base + 4u * f + 2, static_cast<uint16_t>(gen_s16_r(blk_id, f)));
        }
    };
    for (uint32_t s = 0; s < SLICES16; ++s) fill_slice16(s, s);

    // Program 8237A Ch 5 Auto-Init Read (0x59 to 0xD6)
    env.io_outb(0x00D4, 0x05u); // Mask Ch 5
    env.io_outb(0x00D8, 0x00u); // Clear byte pointer FF
    env.io_outb(0x00D6, 0x59u); // Single, Inc, Auto-Init, Read-from-Mem, Ch 5
    uint16_t waddr16 = static_cast<uint16_t>((RING16_BASE >> 1) & 0xFFFFu);
    env.io_outb(0x00C4, static_cast<uint8_t>(waddr16 & 0xFFu));
    env.io_outb(0x00C4, static_cast<uint8_t>((waddr16 >> 8) & 0xFFu));
    env.io_outb(0x008B, static_cast<uint8_t>((RING16_BASE >> 16) & 0xFEu));
    uint16_t cnt16 = static_cast<uint16_t>(RING16_WORDS - 1u);
    env.io_outb(0x00C6, static_cast<uint8_t>(cnt16 & 0xFFu));
    env.io_outb(0x00C6, static_cast<uint8_t>((cnt16 >> 8) & 0xFFu));
    env.io_outb(0x00D4, 0x01u); // Unmask Ch 5

    env.io_outb(0x022C, 0x10u); env.io_outb(0x022C, 0x80u);
    for (int i = 0; i < 4000; ++i) env.tick();

    env.cap_pcm.clear();
    env.capture_pcm       = true;
    env.sb16_blocks_acked = 0;
    bool sent_da_noop     = false;
    bool sent_d9_exit     = false;

    env.io_outb(0x022C, 0x41u); env.io_outb(0x022C, 0xACu); env.io_outb(0x022C, 0x44u); // 44100 Hz
    env.io_outb(0x022C, 0xB6u);
    env.io_outb(0x022C, 0x30u); // 16-bit signed stereo
    env.io_outb(0x022C, static_cast<uint8_t>((WORDS_BLK16 - 1u) & 0xFFu));
    env.io_outb(0x022C, static_cast<uint8_t>(((WORDS_BLK16 - 1u) >> 8) & 0xFFu));

    guard_cyc = 0;
    while (env.sb16_blocks_acked < TOTAL_BLKS16 && guard_cyc++ < 15000000ULL) {
        if ((env.next_rng() & 0x1FFu) == 0u) {
            int ch = int(env.next_rng() % 3u);
            env.ext_line[ch] = true;
            env.sync_ext_irqs();
        }
        env.tick();
        if (env.dut.sb_intr) {
            service_pending_irq(/*expect_16bit=*/true, [&](uint32_t done_blk) {
                uint32_t next_blk = done_blk + SLICES16;
                if (next_blk < TOTAL_BLKS16) {
                    fill_slice16(done_blk % SLICES16, next_blk);
                }
                if (done_blk == 49u && !sent_da_noop) {
                    // 0xDA (8-bit exit auto-init) is ignored during 16-bit DMA
                    env.io_outb(0x022C, 0xDAu);
                    sent_da_noop = true;
                }
                if (done_blk == (TOTAL_BLKS16 - 2u) && !sent_d9_exit) {
                    // 0xD9 (16-bit exit auto-init) cleanly halts after block TOTAL_BLKS16 - 1
                    env.io_outb(0x022C, 0xD9u);
                    sent_d9_exit = true;
                }
            });
        }
    }
    for (int i = 0; i < 80000; ++i) {
        env.tick();
        if (env.dut.sb_intr) {
            service_pending_irq(/*expect_16bit=*/true, [&](uint32_t) {});
        }
    }
    env.capture_pcm = false;

    CHECK(env.sb16_blocks_acked == TOTAL_BLKS16,
          "0xB6 expected %u blocks, got %llu (IMR=0x%02X BDA_046B=0x%02X)",
          TOTAL_BLKS16, (unsigned long long)env.sb16_blocks_acked, env.io_inb(0x0021), env.bda_046b);
    CHECK(env.spurious_sb16_irqs == 0ULL && env.bda_046b == 0x00u && (env.io_inb(0x0021) & 0x20u) == 0u,
          "0xB6 saw spurious SB16 IRQ (count=%llu, BDA=0x%02X, IMR=0x%02X)",
          (unsigned long long)env.spurious_sb16_irqs, env.bda_046b, env.io_inb(0x0021));
    CHECK(env.vec_isr_mismatches == 0ULL, "0xB6 vector-vs-ISR mismatches=%llu",
          (unsigned long long)env.vec_isr_mismatches);

    size_t start16 = 0;
    while (start16 < env.cap_pcm.size() && env.cap_pcm[start16].first == 0 && env.cap_pcm[start16].second == 0) {
        start16++;
    }
    const size_t exp_frames16 = size_t(TOTAL_BLKS16) * FRAMES_BLK16;
    CHECK(start16 + exp_frames16 <= env.cap_pcm.size(),
          "0xB6 captured too few PCM frames: start=%zu total=%zu need=%zu",
          start16, env.cap_pcm.size(), exp_frames16);
    uint64_t sample_err16 = 0;
    for (uint32_t b = 0; b < TOTAL_BLKS16; ++b) {
        for (uint32_t f = 0; f < FRAMES_BLK16; ++f) {
            int32_t e_l = int32_t(gen_s16_l(b, f)) * 96;
            int32_t e_r = int32_t(gen_s16_r(b, f)) * 96;
            auto got = env.cap_pcm[start16 + size_t(b) * FRAMES_BLK16 + f];
            if (got.first != e_l || got.second != e_r) sample_err16++;
        }
    }
    CHECK(sample_err16 == 0ULL, "0xB6 16-bit stereo sample integrity mismatches=%llu", (unsigned long long)sample_err16);
    std::printf("  PASS: 200 x 0xB6 blocks (3,200 16-bit stereo frames exact), 0 spurious IRQs, 0xDA ignored / 0xD9 exited\n");

    // -------------------------------------------------------------------------
    // 5. Orphaned DMA Ack Hygiene Check (dma_run_q==0 before 0x14 single-cycle)
    // -------------------------------------------------------------------------
    std::printf("[P1F-DOOM 4] Orphaned DMA ack rejection when dma_run_q == 0...\n");
    env.io_outb(0x0043, 0x30u); // Stop PIT Ch0 for deterministic single-cycle check
    env.ext_line[0] = env.ext_line[1] = env.ext_line[2] = false;
    env.sync_ext_irqs();
    for (int i = 0; i < 64; ++i) {
        env.tick();
        if (env.dut.sb_intr) service_pending_irq(/*expect_16bit=*/true, [&](uint32_t) {});
    }

    // Reset DSP, silence hold to 0x80, then inject an orphaned DMA1 write with sentinel 0x37 while dma_run_q==0
    env.io_outb(0x0226, 0x01u);
    for (int i = 0; i < 80; ++i) env.tick();
    env.io_outb(0x0226, 0x00u);
    (void)env.io_inb(0x022A);
    env.io_outb(0x022C, 0x10u); env.io_outb(0x022C, 0x80u);
    for (int i = 0; i < 3000; ++i) env.tick();

    env.dut.orphan_dack1_data = 0x37u;
    env.dut.orphan_dack1_iow  = 1;
    env.tick();
    env.tick(); // Ensures pci_ce==1 edge captures orphan DACK1 into audio_subsys CDC bridge
    env.dut.orphan_dack1_iow  = 0;
    for (int i = 0; i < 64; ++i) env.tick(); // Let toggle cross into clk_aud while dma_run_q==0

    // Start 0x14 single-cycle 8-bit mono DMA (no dfifo_clr_c) with 8 bytes 0xA0..0xA7
    constexpr uint32_t SC_BASE = 0x00018000u;
    for (uint32_t i = 0; i < 8u; ++i) env.dram_poke8(SC_BASE + i, static_cast<uint8_t>(0xA0u + i));
    env.io_outb(0x0224, 0x0Eu); env.io_outb(0x0225, 0x00u); // Mono for 0x14
    env.io_outb(0x000A, 0x05u);
    env.io_outb(0x000C, 0x00u);
    env.io_outb(0x000B, 0x49u); // Single, Inc, Read-from-Mem, Ch 1
    env.io_outb(0x0002, static_cast<uint8_t>(SC_BASE & 0xFFu));
    env.io_outb(0x0002, static_cast<uint8_t>((SC_BASE >> 8) & 0xFFu));
    env.io_outb(0x0083, static_cast<uint8_t>((SC_BASE >> 16) & 0xFFu));
    env.io_outb(0x0003, 0x07u);
    env.io_outb(0x0003, 0x00u);
    env.io_outb(0x000A, 0x01u);

    env.cap_pcm.clear();
    env.capture_pcm = true;
    env.io_outb(0x022C, 0x41u); env.io_outb(0x022C, 0xACu); env.io_outb(0x022C, 0x44u); // 44100 Hz
    env.io_outb(0x022C, 0x14u); env.io_outb(0x022C, 0x07u); env.io_outb(0x022C, 0x00u); // 8 samples
    for (int i = 0; i < 30000; ++i) env.tick();
    env.capture_pcm = false;

    size_t start_sc = 0;
    while (start_sc < env.cap_pcm.size() && env.cap_pcm[start_sc].first == 0) start_sc++;
    CHECK(start_sc + 8u <= env.cap_pcm.size(), "0x14 single-cycle did not produce 8 samples");
    int32_t exp_sc0 = int32_t(static_cast<int16_t>(uint16_t(0xA0u ^ 0x80u) << 8)) * 96;
    CHECK(env.cap_pcm[start_sc].first == exp_sc0,
          "Orphaned DMA byte leaked into 0x14 dfifo: got %d expected %d",
          env.cap_pcm[start_sc].first, exp_sc0);
    std::printf("  PASS: Orphaned DMA ack while dma_run_q==0 cleanly ignored before 0x14 transfer\n");

    std::printf("  Concurrent IRQ totals: PIT0=%llu IRQ1=%llu IRQ12=%llu IRQ14=%llu\n",
                (unsigned long long)env.pit_acked,
                (unsigned long long)env.ext_acked[0],
                (unsigned long long)env.ext_acked[1],
                (unsigned long long)env.ext_acked[2]);
    std::printf("ALL P1F COUPLED PIC+SB16 AUTO-INIT TESTS PASSED (100%%)!\n");
    return 0;
}
