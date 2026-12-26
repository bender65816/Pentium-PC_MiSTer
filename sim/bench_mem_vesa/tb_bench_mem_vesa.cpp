// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Full-SoC Verilator microbenchmark harness around tb_pentium_full_wrap:
//   - Pass 1: Calibrated Cyclone V f2h_sdram DDR3 timing (per-command write/RMW
//             queue overhead + 14-cycle read latency + active Priority-0 640x480x8 scanout)
//   - Pass 2: Fast zero-wait DDR3 timing (isolates pure RTL bus/cache/PCI state cycles)
// Verifies byte-exact WRAM framebuffer contents across all 4 LFB write modes & RAW torture.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include "Vtb_pentium_full_wrap.h"
#include "verilated.h"

static constexpr uint32_t DDR3_ENET_BASE  = 0x03FE0000u;
static constexpr uint32_t DDR3_ENET_WORDS = 0x00002000u;
static constexpr uint32_t DDR3_ASCAL_LO   = 0x04000000u;
static constexpr uint32_t DDR3_ASCAL_HI   = 0x040FFFFFu;
static constexpr uint32_t DDR3_WRAM_BASE  = 0x04800000u;
static constexpr uint32_t DDR3_WRAM_WORDS = 0x00100000u;
static constexpr uint32_t DDR3_BIOS_BASE  = 0x04900000u;
static constexpr uint32_t DDR3_BIOS_WORDS = 0x00008000u;
static constexpr uint32_t DDR3_VBE_BASE   = 0x04908000u;
static constexpr uint32_t DDR3_VBE_WORDS  = 0x00002000u;
static constexpr uint32_t DDR3_DRAM_BASE  = 0x06000000u;
static constexpr uint32_t DDR3_DRAM_WORDS = 0x00400000u; // 32 MB flat array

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

struct CalibratedDdr3 {
    std::vector<uint64_t> enet;
    std::vector<uint64_t> wram;
    std::vector<uint64_t> bios;
    std::vector<uint64_t> vbe;
    std::vector<uint64_t> dram;

    struct RdJob { uint32_t addr; int rem; int lat; };
    std::deque<RdJob> rd_q;

    bool     wr_active       = false;
    uint32_t wr_addr         = 0;
    int      wr_rem          = 0;
    int      cmd_cooldown    = 0;

    uint64_t wr_cmds         = 0;
    uint64_t wr_multi_cmds   = 0;
    uint64_t wr_beats        = 0;
    uint64_t rd_cmds         = 0;
    uint64_t rd_beats        = 0;
    uint64_t forbidden_hits  = 0;

    CalibratedDdr3()
        : enet(DDR3_ENET_WORDS, 0),
          wram(DDR3_WRAM_WORDS, 0),
          bios(DDR3_BIOS_WORDS, 0xFFFFFFFFFFFFFFFFULL),
          vbe(DDR3_VBE_WORDS, 0xFFFFFFFFFFFFFFFFULL),
          dram(DDR3_DRAM_WORDS, 0) {}

    void reset_mem() {
        std::fill(enet.begin(), enet.end(), 0ULL);
        std::fill(wram.begin(), wram.end(), 0ULL);
        std::fill(bios.begin(), bios.end(), 0xFFFFFFFFFFFFFFFFULL);
        std::fill(vbe.begin(), vbe.end(), 0xFFFFFFFFFFFFFFFFULL);
        std::fill(dram.begin(), dram.end(), 0ULL);
        rd_q.clear();
        wr_active      = false;
        wr_addr        = 0;
        wr_rem         = 0;
        cmd_cooldown   = 0;
        wr_cmds        = 0;
        wr_multi_cmds  = 0;
        wr_beats       = 0;
        rd_cmds        = 0;
        rd_beats       = 0;
        forbidden_hits = 0;
    }

    uint64_t peek64(uint32_t wa) const {
        if (wa >= DDR3_DRAM_BASE && wa < DDR3_DRAM_BASE + DDR3_DRAM_WORDS) return dram[wa - DDR3_DRAM_BASE];
        if (wa >= DDR3_WRAM_BASE && wa < DDR3_WRAM_BASE + DDR3_WRAM_WORDS) return wram[wa - DDR3_WRAM_BASE];
        if (wa >= DDR3_BIOS_BASE && wa < DDR3_BIOS_BASE + DDR3_BIOS_WORDS) return bios[wa - DDR3_BIOS_BASE];
        if (wa >= DDR3_VBE_BASE  && wa < DDR3_VBE_BASE  + DDR3_VBE_WORDS)  return vbe[wa - DDR3_VBE_BASE];
        if (wa >= DDR3_ENET_BASE && wa < DDR3_ENET_BASE + DDR3_ENET_WORDS) return enet[wa - DDR3_ENET_BASE];
        return 0ULL;
    }

    void poke64(uint32_t wa, uint64_t val, uint8_t be) {
        uint64_t* slot = nullptr;
        if (wa >= DDR3_DRAM_BASE && wa < DDR3_DRAM_BASE + DDR3_DRAM_WORDS)      slot = &dram[wa - DDR3_DRAM_BASE];
        else if (wa >= DDR3_WRAM_BASE && wa < DDR3_WRAM_BASE + DDR3_WRAM_WORDS) slot = &wram[wa - DDR3_WRAM_BASE];
        else if (wa >= DDR3_BIOS_BASE && wa < DDR3_BIOS_BASE + DDR3_BIOS_WORDS) slot = &bios[wa - DDR3_BIOS_BASE];
        else if (wa >= DDR3_VBE_BASE  && wa < DDR3_VBE_BASE  + DDR3_VBE_WORDS)  slot = &vbe[wa - DDR3_VBE_BASE];
        else if (wa >= DDR3_ENET_BASE && wa < DDR3_ENET_BASE + DDR3_ENET_WORDS) slot = &enet[wa - DDR3_ENET_BASE];
        if (!slot) return;
        if (be == 0xFFu) { *slot = val; return; }
        uint64_t mask = 0;
        for (int b = 0; b < 8; ++b)
            if (be & (1u << b)) mask |= (0xFFULL << (b * 8));
        *slot = (*slot & ~mask) | (val & mask);
    }

    uint32_t wram_peek32(uint32_t byte_off) const {
        uint64_t q = peek64(DDR3_WRAM_BASE + (byte_off >> 3));
        return (byte_off & 4u) ? uint32_t(q >> 32) : uint32_t(q);
    }

    uint32_t dram_peek32(uint32_t byte_off) const {
        uint64_t q = peek64(DDR3_DRAM_BASE + (byte_off >> 3));
        return (byte_off & 4u) ? uint32_t(q >> 32) : uint32_t(q);
    }

    void dram_load_bytes(uint32_t base_addr, const std::vector<uint8_t>& img) {
        for (size_t i = 0; i < img.size(); ++i) {
            uint32_t a = base_addr + uint32_t(i);
            uint32_t wa = DDR3_DRAM_BASE + (a >> 3);
            uint8_t lane = a & 7u;
            poke64(wa, uint64_t(img[i]) << (lane * 8), uint8_t(1u << lane));
        }
    }
};

static bool load_bin(const char* path, std::vector<uint8_t>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return !out.empty();
}

static double mbs_at_mhz(uint32_t bytes, uint64_t cycles, double mhz) {
    if (cycles == 0) return 0.0;
    return (double(bytes) * (mhz * 1.0e6) / double(cycles)) / (1024.0 * 1024.0);
}

static double mbs_80mhz(uint32_t bytes, uint64_t cycles) {
    return mbs_at_mhz(bytes, cycles, 80.0);
}

static int run_bench_pass(const char* label, bool realistic_ddr,
                          const std::vector<uint8_t>& rom_stub,
                          const std::vector<uint8_t>& kernel_bin) {
    Vtb_pentium_full_wrap* dut = new Vtb_pentium_full_wrap;
    CalibratedDdr3 ddr;
    ddr.reset_mem();

    dut->clk_cpu = 0; dut->clk_aud = 0; dut->clk_audio = 0; dut->clk_sdram = 0; dut->clk_vga = 0;
    dut->rst = 1; dut->pc_rst = 1; dut->por_rst = 1;
#ifdef PENTIUM_VIDEO_ET6000
    dut->cfg_cpu_freq = 2; // 90 MHz default (3:1 PCI)
    dut->cfg_pci_div3 = 1;
#else
    dut->cfg_cpu_freq = 0; // 80 MHz CPU / 40 MHz PCI (2:1 default)
    dut->cfg_pci_div3 = 0;
#endif
    dut->cfg_id_440fx = 0; // 430TX
    dut->cfg_ram_sz   = 3; // 32 MB
    dut->aud_mode     = 3; // Audio off for clean measurement
    dut->dbg_vram_baddr = 0;
    dut->hps_rtc[0] = 0; dut->hps_rtc[1] = 0; dut->hps_rtc[2] = 0;
    dut->ddr3_ready = 1; dut->ddr3_rvalid = 0; dut->ddr3_rdata = 0;
    dut->fdd0_mounted = 0; dut->fdd0_readonly = 0; dut->fdd0_size = 0;
    dut->fdd0_sd_ack = 0; dut->fdd0_sd_buff_addr = 0; dut->fdd0_sd_buff_dout = 0; dut->fdd0_sd_buff_wr = 0;
    dut->ide_mounted = 0; dut->ide_readonly = 0; dut->ide0_size = 0; dut->ide2_size = 0;
    dut->ide_sd_ack = 0;
    dut->ide0_sd_buff_addr = 0; dut->ide0_sd_buff_dout = 0; dut->ide0_sd_buff_wr = 0;
    dut->ide2_sd_buff_addr = 0; dut->ide2_sd_buff_dout = 0; dut->ide2_sd_buff_wr = 0;
    dut->rom_download = 0; dut->rom_index = 0; dut->rom_wr = 0; dut->rom_addr = 0; dut->rom_dout = 0;
    dut->aud_rom_download = 0; dut->aud_rom_wr = 0; dut->aud_rom_baddr = 0; dut->aud_rom_wdata = 0; dut->aud_rom_wide16 = 1;
    dut->ps2_key = 0; dut->ps2_mouse = 0; dut->ps2_mouse_ext = 0;
    dut->uart_speed = 4000000; dut->uart_rxd = 1; dut->sdram_dq_i = 0;
    dut->eval();

    uint64_t cyc = 0;
    uint64_t vga_acc = 0;
    uint64_t vram_acc = 0;

    auto step_cycle = [&](bool force_fast_ddr) {
        bool use_real = realistic_ddr && !force_fast_ddr;

        if (ddr.cmd_cooldown > 0) ddr.cmd_cooldown--;

        // Determine DDR3 ready: during multi-beat write burst, Avalon-MM accepts 1 beat/cycle;
        // on new command start, calibrated f2h_sdram enforces command queue cooldown.
        bool next_ready = true;
        if (use_real) {
            next_ready = (ddr.wr_active || ddr.cmd_cooldown == 0) && (ddr.rd_q.size() < 8);
        } else {
            next_ready = ((cyc & 0xFu) != 0xFu) && (ddr.rd_q.size() < 12);
        }
        dut->ddr3_ready = next_ready ? 1 : 0;
        dut->eval();

        bool     req_v   = (dut->ddr3_valid != 0);
        bool     req_we  = (dut->ddr3_we != 0);
        uint32_t req_a   = dut->ddr3_addr;
        uint64_t req_wd  = dut->ddr3_wdata;
        uint8_t  req_be  = dut->ddr3_be;
        int      req_bc  = (dut->ddr3_burstcnt == 0) ? 1 : int(dut->ddr3_burstcnt);
        bool     acc_now = req_v && next_ready;

        if (req_v && req_a >= DDR3_ASCAL_LO && req_a <= DDR3_ASCAL_HI) {
            ddr.forbidden_hits++;
        }

        bool step_vga = false;
#ifdef PENTIUM_VIDEO_ET6000
        vga_acc += 108;
        if (vga_acc >= 90) {
            vga_acc -= 90;
            step_vga = true;
        }
        bool step_sdram = true;
        bool extra_sdram = false;
        vram_acc += 30;
        if (vram_acc >= 90) {
            vram_acc -= 90;
            extra_sdram = true;
        }
#else
        vga_acc += 27;
        if (vga_acc >= 20) {
            vga_acc -= 20;
            step_vga = true;
        }
        bool step_sdram = (dut->rst != 0) || (dut->pc_rst != 0);
        bool extra_sdram = false;
        (void)vram_acc;
#endif
        bool step_other = (dut->rst != 0) || (dut->pc_rst != 0);

        dut->clk_cpu = 1;
        if (step_vga || step_other) dut->clk_vga = 1;
        if (step_sdram) dut->clk_sdram = 1;
        if (step_other) { dut->clk_aud = 1; dut->clk_audio = 1; }
        dut->eval();

        dut->clk_cpu = 0;
        if (step_vga || step_other) dut->clk_vga = 0;
        if (step_sdram) dut->clk_sdram = 0;
        if (step_other) { dut->clk_aud = 0; dut->clk_audio = 0; }
        dut->eval();

        if (extra_sdram) {
            dut->clk_sdram = 1;
            dut->eval();
            dut->clk_sdram = 0;
            dut->eval();
        }

        if (acc_now) {
            if (req_we) {
                if (!ddr.wr_active) {
                    ddr.wr_addr   = req_a;
                    ddr.wr_rem    = req_bc;
                    ddr.wr_active = true;
                    ddr.wr_cmds++;
                    if (req_bc > 1) ddr.wr_multi_cmds++;
                    if (use_real) {
                        // Cyclone V f2h_sdram -> HPS DDR3 write command overhead (~22 cyc + 4 cyc partial-BE RMW -> 11.3 MB/s hardware SpeedSys baseline)
                        ddr.cmd_cooldown = 22 + ((req_be != 0xFFu) ? 4 : 0);
                    }
                }
                ddr.poke64(ddr.wr_addr, req_wd, req_be);
                ddr.wr_addr++;
                ddr.wr_rem--;
                ddr.wr_beats++;
                if (ddr.wr_rem <= 0) ddr.wr_active = false;
            } else {
                ddr.rd_cmds++;
                int rlat = use_real ? 14 : 2;
                ddr.rd_q.push_back({req_a, req_bc, rlat});
            }
        }

        dut->ddr3_rvalid = 0;
        dut->ddr3_rdata  = 0;
        if (!ddr.rd_q.empty()) {
            auto& j = ddr.rd_q.front();
            if (j.lat > 0) {
                j.lat--;
            } else {
                dut->ddr3_rvalid = 1;
                dut->ddr3_rdata  = ddr.peek64(j.addr);
                j.addr++;
                j.rem--;
                ddr.rd_beats++;
                if (j.rem <= 0) ddr.rd_q.pop_front();
            }
        }
        cyc++;
    };

    for (int i = 0; i < 24; ++i) step_cycle(true);
    dut->rst = 0;
    dut->por_rst = 0;
    // Wait for chipset 1024-cycle PCI config M10K sweep
    for (int i = 0; i < 1200; ++i) step_cycle(true);

    // Download 4 KB top-boot ROM stub into Flash offset 0x3F000..0x3FFFF (index 0x00)
    dut->rom_download = 1;
    dut->rom_index    = 0x00;
    for (size_t off = 0; off + 1 < rom_stub.size(); off += 2) {
        uint32_t flash_baddr = 0x3F000u + uint32_t(off);
        uint16_t w = uint16_t(rom_stub[off]) | (uint16_t(rom_stub[off + 1]) << 8);
        dut->rom_addr = flash_baddr;
        dut->rom_dout = w;
        dut->rom_wr   = 1;
        step_cycle(true);
        dut->rom_wr   = 0;
        int guard = 0;
        while (dut->ioctl_wait && guard++ < 64) step_cycle(true);
    }
    dut->rom_download = 0;
    for (int i = 0; i < 32; ++i) step_cycle(true);

    // Preload 32-bit C benchmark kernel directly into Main RAM @ 0x0001_0000
    ddr.dram_load_bytes(0x00010000u, kernel_bin);

    // Reset DDR3 stats right before releasing CPU
    ddr.wr_cmds = 0; ddr.wr_multi_cmds = 0; ddr.wr_beats = 0;
    ddr.rd_cmds = 0; ddr.rd_beats = 0;

    dut->pc_rst = 0;
    dut->cfg_vga_a0000_wc = 0;

    const uint64_t MAX_CYC = 2500000ULL;
    uint64_t start_cyc = cyc;
    uint8_t last_post = 0xFF;
    while ((cyc - start_cyc) < MAX_CYC) {
        step_cycle(false);
        if (dut->port80_post != last_post) {
            last_post = dut->port80_post;
            if (last_post == 0x20u) dut->cfg_vga_a0000_wc = 0;
            if (last_post == 0x21u) dut->cfg_vga_a0000_wc = 1;
        }
        if (dut->port80_post == 0xFEu && dut->dbg_halted) break;
    }

    // Drain trailing DDR3/SDRAM WC writes before reading framebuffer backing store
    for (int i = 0; i < 256; ++i) step_cycle(false);

    // Read BenchTelem struct from Main RAM @ 0x0000_8000 (memcpy avoids strict-aliasing UB)
    BenchTelem t{};
    uint32_t raw_words[sizeof(BenchTelem) / 4] = {};
    for (size_t i = 0; i < sizeof(BenchTelem) / 4; ++i) {
        raw_words[i] = ddr.dram_peek32(0x00008000u + uint32_t(i * 4));
    }
    std::memcpy(&t, raw_words, sizeof(BenchTelem));

    auto vram_peek32 = [&](uint32_t byte_off) -> uint32_t {
#ifdef PENTIUM_VIDEO_ET6000
        dut->dbg_vram_baddr = byte_off;
        dut->eval();
        return dut->dbg_vram_rdata;
#else
        return ddr.wram_peek32(byte_off);
#endif
    };

    // Verify framebuffer regions byte-for-byte!
    uint32_t wram_errs = 0;
    for (uint32_t i = 0; i < t.lfb_bytes / 4u; ++i) {
        if (vram_peek32(0x0000u + i * 4u) != 0x12345678u) wram_errs++;
        uint32_t exp_movsd = 0xA5000000u ^ (i * 0x01010101u) ^ i;
        if (vram_peek32(0x2000u + i * 4u) != exp_movsd) wram_errs++;
        if (vram_peek32(0x4000u + i * 4u) != 0xCAFEBABEu) wram_errs++;
        uint32_t exp_movq = (i & 1u) ? 0x01234567u : 0x89ABCDEFu;
        if (vram_peek32(0x6000u + i * 4u) != exp_movq) wram_errs++;
        if (vram_peek32(0xA000u + i * 4u) != 0x13572468u) wram_errs++;
        if (vram_peek32(0xC000u + i * 4u) != 0x55AA33CCu) wram_errs++;
        uint32_t exp_vga_movq = (i & 1u) ? 0xA1B2C3D4u : 0xE5F60718u;
        if (vram_peek32(0xE000u + i * 4u) != exp_vga_movq) wram_errs++;
    }

    std::printf("\n==============================================================================\n");
    std::printf("  Full-SoC Memory & VESA LFB Benchmark — %s\n", label);
    std::printf("==============================================================================\n");
    std::printf("  Sim Cycles: %llu | POST=0x%02X | Magic=0x%08X | RAW_errs=%u | WRAM_errs=%u | AscalGuard=%llu\n",
                (unsigned long long)(cyc - start_cyc), dut->port80_post, t.magic,
                t.raw_err_cnt, wram_errs, (unsigned long long)ddr.forbidden_hits);
    std::printf("  DDR3 Traffic: WR_cmds=%llu (multi-beat=%llu, WR_beats=%llu) | RD_cmds=%llu (RD_beats=%llu)\n",
                (unsigned long long)ddr.wr_cmds, (unsigned long long)ddr.wr_multi_cmds,
                (unsigned long long)ddr.wr_beats, (unsigned long long)ddr.rd_cmds,
                (unsigned long long)ddr.rd_beats);
    std::printf("------------------------------------------------------------------------------\n");
    std::printf("  VESA LFB REP STOSD (%u B) : %7llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                t.lfb_bytes, (unsigned long long)t.cyc_lfb_stosd,
                double(t.cyc_lfb_stosd) / double(t.lfb_bytes / 4u),
                mbs_80mhz(t.lfb_bytes, t.cyc_lfb_stosd));
    std::printf("  VESA LFB REP MOVSD (%u B) : %7llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                t.lfb_bytes, (unsigned long long)t.cyc_lfb_movsd,
                double(t.cyc_lfb_movsd) / double(t.lfb_bytes / 4u),
                mbs_80mhz(t.lfb_bytes, t.cyc_lfb_movsd));
    std::printf("  VESA LFB Unrolled MOV32 (%u B): %5llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                t.lfb_bytes, (unsigned long long)t.cyc_lfb_mov32,
                double(t.cyc_lfb_mov32) / double(t.lfb_bytes / 4u),
                mbs_80mhz(t.lfb_bytes, t.cyc_lfb_mov32));
    std::printf("  VESA LFB Unrolled MOVQ  (%u B): %5llu cyc (%5.2f cyc/qword) -> %7.2f MB/s @ 80 MHz\n",
                t.lfb_bytes, (unsigned long long)t.cyc_lfb_movq,
                double(t.cyc_lfb_movq) / double(t.lfb_bytes / 8u),
                mbs_80mhz(t.lfb_bytes, t.cyc_lfb_movq));
    std::printf("  VESA LFB Burst Read32   (%u B): %5llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                t.lfb_bytes, (unsigned long long)t.cyc_lfb_read32,
                double(t.cyc_lfb_read32) / double(t.lfb_bytes / 4u),
                mbs_80mhz(t.lfb_bytes, t.cyc_lfb_read32));
#ifdef PENTIUM_VIDEO_ET6000
    std::printf("  [ET6000 @ 90 / 95 / 100 MHz] STOSD=%6.1f/%6.1f/%6.1f | MOVSD=%6.1f/%6.1f/%6.1f | MOV32=%6.1f/%6.1f/%6.1f | MOVQ=%6.1f/%6.1f/%6.1f | RD32=%6.1f/%6.1f/%6.1f MB/s\n",
                mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_stosd,  90.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_stosd,  95.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_stosd,  100.0),
                mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_movsd,  90.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_movsd,  95.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_movsd,  100.0),
                mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_mov32,  90.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_mov32,  95.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_mov32,  100.0),
                mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_movq,   90.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_movq,   95.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_movq,   100.0),
                mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_read32, 90.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_read32, 95.0), mbs_at_mhz(t.lfb_bytes, t.cyc_lfb_read32, 100.0));
#endif
    std::printf("------------------------------------------------------------------------------\n");
    std::printf("  Mode-13h A0000 MOV32 (WC=Off): %7llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_a0000_off_mov32,
                double(t.cyc_a0000_off_mov32) / double(t.lfb_bytes / 4u),
                mbs_80mhz(t.lfb_bytes, t.cyc_a0000_off_mov32));
    std::printf("  Mode-13h A0000 MOV32 (WC=On) : %7llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_a0000_wc_mov32,
                double(t.cyc_a0000_wc_mov32) / double(t.lfb_bytes / 4u),
                mbs_80mhz(t.lfb_bytes, t.cyc_a0000_wc_mov32));
    std::printf("  Mode-13h A0000 MOVQ  (WC=On) : %7llu cyc (%5.2f cyc/qword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_a0000_wc_movq,
                double(t.cyc_a0000_wc_movq) / double(t.lfb_bytes / 8u),
                mbs_80mhz(t.lfb_bytes, t.cyc_a0000_wc_movq));
    std::printf("------------------------------------------------------------------------------\n");
    std::printf("  VGA 0x3DA Status Poll     : %7llu cyc / %u polls = %5.2f cyc/poll\n",
                (unsigned long long)t.cyc_poll_3da, t.poll_3da_iters,
                double(t.cyc_poll_3da) / double(t.poll_3da_iters));
    std::printf("  L1D Miss -> L2 Hit Chase  : %7llu cyc / %u loads = %5.2f cyc/load\n",
                (unsigned long long)t.cyc_l1d_to_l2_hit, t.l2_chase_loads,
                double(t.cyc_l1d_to_l2_hit) / double(t.l2_chase_loads));
    std::printf("  L1I Miss -> L2 Hit Sled   : %7llu cyc / %u lines = %5.2f cyc/32B-line\n",
                (unsigned long long)t.cyc_l1i_to_l2_hit, t.l1i_sled_lines,
                double(t.cyc_l1i_to_l2_hit) / double(t.l1i_sled_lines));
    std::printf("  L2 Dirty Miss -> DDR3 Fill: %7llu cyc / %u loads = %5.2f cyc/miss\n",
                (unsigned long long)t.cyc_l2_dirty_miss, t.ddr_dirty_loads,
                double(t.cyc_l2_dirty_miss) / double(t.ddr_dirty_loads));
    std::printf("------------------------------------------------------------------------------\n");
    std::printf("  Main RAM L1D REP STOSD    : %7llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_ram_l1_stosd,
                double(t.cyc_ram_l1_stosd) / double(t.ram_l1_bytes / 4u),
                mbs_80mhz(t.ram_l1_bytes, t.cyc_ram_l1_stosd));
    std::printf("  Main RAM L1D Unrolled MOV32: %6llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_ram_l1_mov32,
                double(t.cyc_ram_l1_mov32) / double(t.ram_l1_bytes / 4u),
                mbs_80mhz(t.ram_l1_bytes, t.cyc_ram_l1_mov32));
    std::printf("  Main RAM L1D MMX MOVQ     : %7llu cyc (%5.2f cyc/qword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_ram_l1_movq,
                double(t.cyc_ram_l1_movq) / double(t.ram_l1_bytes / 8u),
                mbs_80mhz(t.ram_l1_bytes, t.cyc_ram_l1_movq));
    std::printf("  Main RAM L2  REP MOVSD    : %7llu cyc (%5.2f cyc/dword) -> %7.2f MB/s @ 80 MHz\n",
                (unsigned long long)t.cyc_ram_l2_movsd,
                double(t.cyc_ram_l2_movsd) / double(t.ram_l2_bytes / 4u),
                mbs_80mhz(t.ram_l2_bytes, t.cyc_ram_l2_movsd));
    std::printf("==============================================================================\n");

    bool ok = (dut->port80_post == 0xFEu) && (t.magic == 0xBEEF2064u) &&
              (t.raw_err_cnt == 0) && (wram_errs == 0) && (ddr.forbidden_hits == 0);
    delete dut;
    if (!ok) {
        std::fprintf(stderr, "[BENCH FAIL] %s failed verification!\n", label);
        return 1;
    }
    return 0;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* stub_path   = (argc > 1) ? argv[1] : "rom_boot.bin";
    const char* kernel_path = (argc > 2) ? argv[2] : "bench_kernel.bin";

    std::vector<uint8_t> rom_stub, kernel_bin;
    if (!load_bin(stub_path, rom_stub) || !load_bin(kernel_path, kernel_bin)) {
        std::fprintf(stderr, "ERROR: Failed to load %s or %s\n", stub_path, kernel_path);
        return 2;
    }

    int rc = 0;
    rc |= run_bench_pass("Calibrated Cyclone V HPS DDR3 + Active 640x480x8 Scanout", true, rom_stub, kernel_bin);
    rc |= run_bench_pass("Fast Zero-Wait DDR3 (Pure RTL Pipeline Ceiling)", false, rom_stub, kernel_bin);
    if (rc == 0) std::printf("\n[BENCH PASS] All WRAM & RAW coherency checks passed.\n");
    return rc;
}
