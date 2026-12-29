// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P2B Full-Motherboard Integrated Verilator SoC Testbench:
//   - Instantiates pentium_pc_top (430TX + PIIX4 + W83977TF + MGA-2064W/TVP3026 +
//     AWE32/GUS Audio + RTL8029AS + 4-port burst-locked DDR3 arbiter) + audio_out_resampler
//   - Behavioral 64-bit Avalon-MM DDR3 (enforcing ascal forbidden range guard)
//   - Behavioral 16-bit JEDEC CL=2 GPIO SDR SDRAM
//   - Verifies ROM ioctl downloads (boot0/1/2), full PCI Bus 0 scan + BAR setup,
//     concurrent Matrox STORM BLK+3D Gouraud + TVP3026 640x480 PNG scanout +
//     PIIX4 multi-PRD ATA .vhd & ATAPI .iso Bus-Master DMA, W83977TF 82077AA FDC DMA2 +
//     8042 ImPS/2 4-byte wheel mouse IRQ12 -> 8259A INTA, simultaneous AUD_BOTH (AWE32+GUS),
//     and RTL8029AS TX/RX + 0x1FF0_0000 "PPCETH01" mailbox + INTB# -> PIRQB# -> 8259A.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "Vtb_motherboard_wrap.h"
#include "verilated.h"

static constexpr double PI = 3.14159265358979323846;

// DDR3 64-bit word map (rtl/pkg/ddr3_map_pkg.sv)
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

static constexpr uint64_t ENET_MAGIC      = 0x3130485445435050ULL; // "PPCETH01" LE

// -----------------------------------------------------------------------------
// Minimal Self-Contained Uncompressed PNG Writer (valid CRC32 + zlib Adler32)
// -----------------------------------------------------------------------------
static uint32_t png_crc32(const uint8_t* data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        c ^= data[i];
        for (int b = 0; b < 8; ++b)
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
    }
    return c ^ 0xFFFFFFFFu;
}

static void put_be32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(uint8_t(v >> 24));
    out.push_back(uint8_t(v >> 16));
    out.push_back(uint8_t(v >> 8));
    out.push_back(uint8_t(v));
}

static void png_append_chunk(std::vector<uint8_t>& out, const char tag[4], const std::vector<uint8_t>& payload) {
    put_be32(out, uint32_t(payload.size()));
    size_t start = out.size();
    for (int i = 0; i < 4; ++i) out.push_back(uint8_t(tag[i]));
    out.insert(out.end(), payload.begin(), payload.end());
    uint32_t crc = png_crc32(out.data() + start, out.size() - start);
    put_be32(out, crc);
}

static bool write_png_rgb24(const std::string& path, int w, int h, const std::vector<uint8_t>& rgb) {
    std::vector<uint8_t> raw;
    raw.reserve(size_t(h) * (1 + size_t(w) * 3));
    for (int y = 0; y < h; ++y) {
        raw.push_back(0); // filter type 0 (None)
        const uint8_t* row = rgb.data() + size_t(y) * size_t(w) * 3;
        raw.insert(raw.end(), row, row + size_t(w) * 3);
    }

    // Wrap raw scanlines in zlib stored blocks (RFC 1950 / 1951)
    std::vector<uint8_t> zbuf;
    zbuf.push_back(0x78); // CMF: deflate, 32K window
    zbuf.push_back(0x01); // FLG: no dict, check bits valid
    size_t pos = 0;
    while (pos < raw.size()) {
        size_t chunk = std::min<size_t>(65535u, raw.size() - pos);
        bool final_blk = (pos + chunk == raw.size());
        zbuf.push_back(final_blk ? 0x01 : 0x00);
        uint16_t len = uint16_t(chunk);
        uint16_t nlen = uint16_t(~len);
        zbuf.push_back(uint8_t(len & 0xFF));
        zbuf.push_back(uint8_t(len >> 8));
        zbuf.push_back(uint8_t(nlen & 0xFF));
        zbuf.push_back(uint8_t(nlen >> 8));
        zbuf.insert(zbuf.end(), raw.begin() + pos, raw.begin() + pos + chunk);
        pos += chunk;
    }
    uint32_t s1 = 1, s2 = 0;
    for (uint8_t b : raw) {
        s1 = (s1 + b) % 65521u;
        s2 = (s2 + s1) % 65521u;
    }
    put_be32(zbuf, (s2 << 16) | s1);

    std::vector<uint8_t> png = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    std::vector<uint8_t> ihdr;
    put_be32(ihdr, uint32_t(w));
    put_be32(ihdr, uint32_t(h));
    ihdr.push_back(8); // bit depth
    ihdr.push_back(2); // color type: RGB
    ihdr.push_back(0); // compression
    ihdr.push_back(0); // filter
    ihdr.push_back(0); // interlace
    png_append_chunk(png, "IHDR", ihdr);
    png_append_chunk(png, "IDAT", zbuf);
    png_append_chunk(png, "IEND", {});

    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    bool ok = (std::fwrite(png.data(), 1, png.size(), f) == png.size());
    std::fclose(f);
    return ok;
}

// -----------------------------------------------------------------------------
// Behavioral 16-bit JEDEC CL=2 SDR SDRAM Model (Audio Subsystem)
// -----------------------------------------------------------------------------
struct SdramModel {
    static constexpr uint32_t MAX_WORDS = 0x1200000u; // 36 MB active window
    std::vector<uint16_t> mem;
    uint16_t open_row[4] = {};
    bool     row_open[4] = {};
    uint16_t cl_pipe[2]  = {};
    bool     cl_valid[2] = {};
    int      ref_count   = 0;
    bool     saw_mrs_cl2 = false;

    SdramModel() : mem(MAX_WORDS, 0) {}

    uint16_t tick(bool cke, bool ncs, bool nras, bool ncas, bool nwe,
                  uint8_t ba, uint16_t a, uint16_t dq_o, bool dq_oe,
                  bool dqml, bool dqmh) {
        cl_pipe[1]  = cl_pipe[0];
        cl_valid[1] = cl_valid[0];
        cl_pipe[0]  = 0;
        cl_valid[0] = false;

        if (cke && !ncs) {
            uint8_t cmd = uint8_t(((nras ? 1 : 0) << 2) | ((ncas ? 1 : 0) << 1) | (nwe ? 1 : 0));
            switch (cmd) {
                case 0: // MRS
                    if (((a >> 4) & 7) == 2) saw_mrs_cl2 = true;
                    break;
                case 1: // AUTO REFRESH
                    ref_count++;
                    break;
                case 2: // PRECHARGE
                    if (a & 0x400) {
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
                        uint32_t waddr = (uint32_t(ba & 3) << 23) |
                                         (uint32_t(open_row[ba & 3]) << 10) |
                                         uint32_t(a & 0x3FF);
                        if (waddr < MAX_WORDS) {
                            uint16_t cur = mem[waddr];
                            if (!dqml) cur = uint16_t((cur & 0xFF00u) | (dq_o & 0x00FFu));
                            if (!dqmh) cur = uint16_t((cur & 0x00FFu) | (dq_o & 0xFF00u));
                            mem[waddr] = cur;
                        }
                        if (a & 0x400) row_open[ba & 3] = false;
                    }
                    break;
                case 5: // READ
                    if (row_open[ba & 3]) {
                        uint32_t waddr = (uint32_t(ba & 3) << 23) |
                                         (uint32_t(open_row[ba & 3]) << 10) |
                                         uint32_t(a & 0x3FF);
                        cl_pipe[0]  = (waddr < MAX_WORDS) ? mem[waddr] : 0;
                        cl_valid[0] = true;
                        if (a & 0x400) row_open[ba & 3] = false;
                    }
                    break;
                default: break;
            }
        }
        return cl_valid[1] ? cl_pipe[1] : 0;
    }
};

// -----------------------------------------------------------------------------
// Behavioral 64-bit Pipelined Avalon-MM DDR3 Model + ascal Forbidden Guard
// -----------------------------------------------------------------------------
struct Ddr3Model {
    std::vector<uint64_t> enet;
    std::vector<uint64_t> wram;
    std::vector<uint64_t> bios;
    std::vector<uint64_t> vbe;
    std::unordered_map<uint32_t, uint64_t> dram;

    struct RdJob { uint32_t addr; int rem; int lat; };
    std::deque<RdJob> rd_q;

    bool     wr_active = false;
    uint32_t wr_addr   = 0;
    int      wr_rem    = 0;

    uint64_t forbidden_hits   = 0;
    uint64_t wr_beats         = 0;
    uint64_t rd_beats         = 0;
    uint64_t multi_wr_bursts  = 0;
    uint64_t multi_rd_bursts  = 0;
    uint64_t waitreq_cycles   = 0;

    Ddr3Model()
        : enet(DDR3_ENET_WORDS, 0),
          wram(DDR3_WRAM_WORDS, 0),
          bios(DDR3_BIOS_WORDS, 0),
          vbe(DDR3_VBE_WORDS, 0) {}

    uint64_t peek64(uint32_t waddr) const {
        if (waddr >= DDR3_ENET_BASE && waddr < DDR3_ENET_BASE + DDR3_ENET_WORDS)
            return enet[waddr - DDR3_ENET_BASE];
        if (waddr >= DDR3_WRAM_BASE && waddr < DDR3_WRAM_BASE + DDR3_WRAM_WORDS)
            return wram[waddr - DDR3_WRAM_BASE];
        if (waddr >= DDR3_BIOS_BASE && waddr < DDR3_BIOS_BASE + DDR3_BIOS_WORDS)
            return bios[waddr - DDR3_BIOS_BASE];
        if (waddr >= DDR3_VBE_BASE && waddr < DDR3_VBE_BASE + DDR3_VBE_WORDS)
            return vbe[waddr - DDR3_VBE_BASE];
        auto it = dram.find(waddr);
        return (it == dram.end()) ? 0ULL : it->second;
    }

    void poke64(uint32_t waddr, uint64_t val, uint8_t be = 0xFF) {
        uint64_t cur = peek64(waddr);
        uint64_t mask = 0;
        for (int b = 0; b < 8; ++b)
            if (be & (1u << b)) mask |= (0xFFULL << (b * 8));
        uint64_t nv = (cur & ~mask) | (val & mask);

        if (waddr >= DDR3_ENET_BASE && waddr < DDR3_ENET_BASE + DDR3_ENET_WORDS)
            enet[waddr - DDR3_ENET_BASE] = nv;
        else if (waddr >= DDR3_WRAM_BASE && waddr < DDR3_WRAM_BASE + DDR3_WRAM_WORDS)
            wram[waddr - DDR3_WRAM_BASE] = nv;
        else if (waddr >= DDR3_BIOS_BASE && waddr < DDR3_BIOS_BASE + DDR3_BIOS_WORDS)
            bios[waddr - DDR3_BIOS_BASE] = nv;
        else if (waddr >= DDR3_VBE_BASE && waddr < DDR3_VBE_BASE + DDR3_VBE_WORDS)
            vbe[waddr - DDR3_VBE_BASE] = nv;
        else
            dram[waddr] = nv;
    }

    void dram_poke32(uint32_t byte_addr, uint32_t v) {
        uint32_t wa = DDR3_DRAM_BASE + (byte_addr >> 3);
        bool hi = (byte_addr & 4u) != 0;
        poke64(wa, hi ? (uint64_t(v) << 32) : uint64_t(v), hi ? 0xF0 : 0x0F);
    }

    uint8_t dram_peek8(uint32_t byte_addr) const {
        uint64_t q = peek64(DDR3_DRAM_BASE + (byte_addr >> 3));
        return uint8_t((q >> ((byte_addr & 7u) * 8u)) & 0xFFu);
    }
};

// -----------------------------------------------------------------------------
// Framebuffer Capture Helper
// -----------------------------------------------------------------------------
struct FrameBuf {
    int width  = 0;
    int height = 0;
    std::vector<uint8_t> rgb;

    void clear(int w, int h) {
        width = w; height = h;
        rgb.assign(size_t(w) * size_t(h) * 3, 0);
    }
    void set(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
        if (x < 0 || x >= width || y < 0 || y >= height) return;
        size_t idx = (size_t(y) * size_t(width) + size_t(x)) * 3;
        rgb[idx + 0] = r; rgb[idx + 1] = g; rgb[idx + 2] = b;
    }
    void get(int x, int y, uint8_t& r, uint8_t& g, uint8_t& b) const {
        if (x < 0 || x >= width || y < 0 || y >= height) { r = g = b = 0; return; }
        size_t idx = (size_t(y) * size_t(width) + size_t(x)) * 3;
        r = rgb[idx + 0]; g = rgb[idx + 1]; b = rgb[idx + 2];
    }
};

// IEEE 802.3 CRC-32 multicast hash matching DP8390D (top 6 bits)
static uint8_t dp8390_mcast_hash(const uint8_t mac[6]) {
    uint32_t crc = 0xFFFFFFFFu;
    for (int i = 0; i < 6; ++i) {
        uint8_t b = mac[i];
        for (int bit = 0; bit < 8; ++bit) {
            bool carry = (((crc >> 31) ^ ((b >> bit) & 1u)) & 1u) != 0;
            crc = (crc << 1) ^ (carry ? 0x04C11DB7u : 0u);
        }
    }
    return uint8_t(crc >> 26);
}

// -----------------------------------------------------------------------------
// Full Motherboard SoC Test Environment
// -----------------------------------------------------------------------------
struct SocEnv {
    Vtb_motherboard_wrap dut;
    Ddr3Model  ddr;
    SdramModel sdram;

    std::vector<uint8_t> fdd0;
    std::vector<uint8_t> hdd0;
    std::vector<uint8_t> iso2;

    // HPS virtual block-device service FSMs
    struct BlkSvc {
        bool     active = false;
        bool     is_wr  = false;
        uint32_t lba    = 0;
        int      cnt    = 0;
        int      word   = 0;
    } fdd_svc, ide0_svc, ide2_svc;

    // Multi-clock phase accumulators (reference tick = clk_cpu 80.000 MHz)
    uint64_t cpu_cyc     = 0;
    uint64_t vga_acc     = 0; // 108.000 MHz (ratio 108/80 = 27/20)
    uint64_t sdr_acc     = 0; // 90.3168 MHz (ratio ~9032/8000)
    uint64_t aud_ticks   = 0; // clk_aud = clk_sdram / 2
    uint64_t audio_acc   = 0; // 24.576 MHz (ratio ~2458/8000)

    uint64_t arb_scan_seen = 0;
    uint64_t arb_chip_seen = 0;
    uint64_t arb_draw_seen = 0;
    uint64_t arb_nic_seen  = 0;

    // Audio captures
    bool cap_audio = false;
    std::vector<int32_t> pcm44_l, pcm44_r;
    std::vector<int16_t> aud48_l, aud48_r;

    // Video frame capture hook (runs on every clk_vga posedge when armed)
    FrameBuf* cap_fb       = nullptr;
    bool      cap_seen_vs  = false;
    bool      cap_in_frame = false;
    bool      cap_done     = false;
    bool      cap_prev_vs  = false;
    bool      cap_prev_de  = false;
    int       cap_x        = 0;
    int       cap_y        = 0;

    uint8_t ps2_key_tog   = 0;
    uint8_t ps2_mouse_tog = 0;

    int pass_cnt = 0;
    int fail_cnt = 0;

    SocEnv() : fdd0(1474560, 0), hdd0(65536, 0), iso2(65536, 0) {
        for (size_t i = 0; i < fdd0.size(); ++i) fdd0[i] = uint8_t((i * 7 + (i >> 8) * 19 + 0x21) & 0xFF);
        for (size_t i = 0; i < hdd0.size(); ++i) hdd0[i] = uint8_t((i * 13 + (i >> 9) * 37 + 0x5A) & 0xFF);
        for (size_t i = 0; i < iso2.size(); ++i) iso2[i] = uint8_t((i * 29 + (i >> 11) * 53 + 0xC3) & 0xFF);

        dut.clk_cpu = 0; dut.clk_aud = 0; dut.clk_sdram = 0; dut.clk_vga = 0; dut.clk_audio = 0;
        dut.rst = 1;
        dut.cfg_pci_div3 = 0;
        dut.cfg_id_440fx = 0;
        dut.cfg_ram_sz   = 3; // 32 MB
        dut.cfg_isa_ne2k = 0;
#ifdef PENTIUM_VIDEO_ET6000
        dut.aud_mode     = 0; // SB16 + OPL3 + CTL0028 PnP
#else
        dut.aud_mode     = 2; // AUD_BOTH
#endif
        dut.hps_rtc[0]   = 0x23143542u;
        dut.hps_rtc[1]   = 0x00009711u;
        dut.hps_rtc[2]   = 0u;
        host_idle();
        dut.ddr3_ready   = 1;
        dut.ddr3_rvalid  = 0;
        dut.ddr3_rdata   = 0;
        dut.fdd0_mounted = 0; dut.fdd0_readonly = 0; dut.fdd0_size = 0;
        dut.fdd0_sd_ack  = 0; dut.fdd0_sd_buff_addr = 0; dut.fdd0_sd_buff_dout = 0; dut.fdd0_sd_buff_wr = 0;
        dut.ide_mounted  = 0; dut.ide_readonly = 0; dut.ide0_size = 0; dut.ide2_size = 0;
        dut.ide_sd_ack   = 0;
        dut.ide0_sd_buff_addr = 0; dut.ide0_sd_buff_dout = 0; dut.ide0_sd_buff_wr = 0;
        dut.ide2_sd_buff_addr = 0; dut.ide2_sd_buff_dout = 0; dut.ide2_sd_buff_wr = 0;
        dut.rom_download = 0; dut.rom_index = 0; dut.rom_wr = 0; dut.rom_addr = 0; dut.rom_dout = 0;
        dut.aud_rom_download = 0; dut.aud_rom_wr = 0; dut.aud_rom_baddr = 0; dut.aud_rom_wdata = 0; dut.aud_rom_wide16 = 1;
        dut.ps2_key = 0; dut.ps2_mouse = 0; dut.ps2_mouse_ext = 0;
        dut.uart_speed = 115200; dut.uart_rxd = 1;
        dut.sdram_dq_i = 0;
        dut.eval();
    }

    void check(bool cond, const char* msg) {
        if (cond) {
            pass_cnt++;
        } else {
            fail_cnt++;
            std::fprintf(stderr, "  [FAIL] %s\n", msg);
        }
    }

    void host_idle() {
        dut.h_valid       = 0;
        dut.h_is_io       = 0;
        dut.h_is_code     = 0;
        dut.h_is_special  = 0;
        dut.h_special_cyc = 0;
        dut.h_smiact_n    = 1;
        dut.h_we          = 0;
        dut.h_lock        = 0;
        dut.h_burst4      = 0;
        dut.h_addr        = 0;
        dut.h_wdata       = 0;
        dut.h_be          = 0;
    }

    void reset(int cycles = 24) {
        dut.rst = 1;
        for (int i = 0; i < cycles; ++i) tick();
        dut.rst = 0;
        // Allow chipset 1024-cycle M10K config sweep + 100 us JEDEC SDRAM init +
        // ET6000 32 KB VBE Option ROM unpack + L2 tag init + NIC mailbox init
        for (int i = 0; i < 8800; ++i) tick();
        for (int g = 0; !dut.h_ready && g < 2000000; ++g) tick();
    }

    void step_vga_edge() {
        dut.clk_vga = 1;
        dut.eval();
        if (cap_fb && !cap_done) {
            bool vs_act = (dut.vga_vs == 0); // active-low VSync
            if (!cap_seen_vs) {
                if (vs_act && !cap_prev_vs) {
                    cap_seen_vs  = true;
                    cap_in_frame = true;
                    cap_x = 0; cap_y = 0;
                }
                cap_prev_vs = vs_act;
            } else if (cap_in_frame) {
                if (dut.ce_pixel) {
                    if (dut.vga_de) {
                        cap_fb->set(cap_x, cap_y, dut.vga_r, dut.vga_g, dut.vga_b);
                        cap_x++;
                        cap_prev_de = true;
                    } else if (cap_prev_de) {
                        cap_x = 0;
                        cap_y++;
                        cap_prev_de = false;
                    }
                    if (vs_act && !cap_prev_vs && cap_y >= cap_fb->height - 2) {
                        cap_done = true;
                    }
                    cap_prev_vs = vs_act;
                }
            }
        }
        dut.clk_vga = 0;
        dut.eval();
    }

    void step_sdram_edge() {
        bool aud_edge = ((aud_ticks & 1ULL) == 0);
        aud_ticks++;

        dut.clk_sdram = 1;
        if (aud_edge) dut.clk_aud = 1;
        dut.eval();

        uint16_t dq_next = sdram.tick(
            dut.sdram_cke, dut.sdram_ncs, dut.sdram_nras,
            dut.sdram_ncas, dut.sdram_nwe,
            dut.sdram_ba, dut.sdram_a, dut.sdram_dq_o, dut.sdram_dq_oe,
            dut.sdram_dqml, dut.sdram_dqmh);

        if (aud_edge && cap_audio && dut.pcm_valid_44k1) {
            int32_t l = int32_t(dut.pcm_l_44k1);
            int32_t r = int32_t(dut.pcm_r_44k1);
            if (l & 0x800000) l |= ~0xFFFFFF;
            if (r & 0x800000) r |= ~0xFFFFFF;
            pcm44_l.push_back(l);
            pcm44_r.push_back(r);
        }

        dut.clk_sdram = 0;
        if (aud_edge) dut.clk_aud = 0;
        dut.sdram_dq_i = dq_next;
        dut.eval();
    }

    void step_audio_edge() {
        dut.clk_audio = 1;
        dut.eval();
        if (cap_audio && ((cpu_cyc & 0x3FFu) == 0)) {
            aud48_l.push_back(int16_t(dut.audio_l_48k));
            aud48_r.push_back(int16_t(dut.audio_r_48k));
        }
        dut.clk_audio = 0;
        dut.eval();
    }

    void service_blk_channel(BlkSvc& svc, const std::vector<uint8_t>& img, bool readonly,
                             uint8_t req_rd, uint8_t req_wr, uint32_t req_lba, uint8_t req_cnt,
                             uint16_t din, uint8_t& ack_bit, uint16_t& buff_addr,
                             uint16_t& buff_dout, uint8_t& buff_wr, std::vector<uint8_t>* img_mut) {
        buff_wr = 0;
        if (!svc.active) {
            ack_bit = 0;
            if (req_rd || req_wr) {
                svc.active = true;
                svc.is_wr  = (req_wr != 0);
                svc.lba    = req_lba;
                svc.cnt    = int(req_cnt) + 1;
                svc.word   = 0;
                ack_bit    = 1;
            }
            return;
        }
        ack_bit = 1;
        if (!svc.is_wr) {
            if (svc.word < 256) {
                size_t off = size_t(svc.lba) * 512u + size_t(svc.word) * 2u;
                uint16_t w = 0;
                if (off + 1 < img.size()) w = uint16_t(img[off]) | (uint16_t(img[off + 1]) << 8);
                buff_addr = uint16_t(svc.word);
                buff_dout = w;
                buff_wr   = 1;
                svc.word++;
            } else {
                ack_bit    = 0;
                svc.active = false;
            }
        } else {
            if (svc.word < 256) {
                buff_addr = uint16_t(svc.word);
                if (!readonly && img_mut && svc.word > 0) {
                    size_t off = size_t(svc.lba) * 512u + size_t(svc.word - 1) * 2u;
                    if (off + 1 < img_mut->size()) {
                        (*img_mut)[off]     = uint8_t(din & 0xFFu);
                        (*img_mut)[off + 1] = uint8_t(din >> 8);
                    }
                }
                svc.word++;
            } else {
                ack_bit    = 0;
                svc.active = false;
            }
        }
    }

    void tick() {
        // Track arbiter port activity before rising edge
        if (dut.arb_scan_req_v) arb_scan_seen++;
        if (dut.arb_chip_req_v) arb_chip_seen++;
        if (dut.arb_draw_req_v) arb_draw_seen++;
        if (dut.arb_nic_req_v)  arb_nic_seen++;

        // Occasional realistic Avalon-MM waitrequest backpressure (1 out of 16 cycles)
        bool next_ready = ((cpu_cyc & 0xFu) != 0xFu) && (ddr.rd_q.size() < 12);
        if (!next_ready) ddr.waitreq_cycles++;

        // Sample DDR3 request on clk_cpu rising edge
        dut.eval();
        bool     req_v   = (dut.ddr3_valid != 0);
        bool     req_we  = (dut.ddr3_we != 0);
        uint32_t req_a   = dut.ddr3_addr;
        uint64_t req_wd  = dut.ddr3_wdata;
        uint8_t  req_be  = dut.ddr3_be;
        int      req_bc  = (dut.ddr3_burstcnt == 0) ? 1 : int(dut.ddr3_burstcnt);
        bool     acc_now = req_v && (dut.ddr3_ready != 0);

        if (req_v && req_a >= DDR3_ASCAL_LO && req_a <= DDR3_ASCAL_HI) {
            ddr.forbidden_hits++;
        }

        // Advance clk_cpu
        dut.clk_cpu = 1;
        dut.eval();
        dut.clk_cpu = 0;

        // Commit accepted DDR3 beat
        if (acc_now) {
            if (req_we) {
                if (!ddr.wr_active) {
                    ddr.wr_addr = req_a;
                    ddr.wr_rem  = req_bc;
                    if (req_bc > 1) ddr.multi_wr_bursts++;
                    ddr.wr_active = true;
                }
                ddr.poke64(ddr.wr_addr, req_wd, req_be);
                ddr.wr_addr++;
                ddr.wr_rem--;
                ddr.wr_beats++;
                if (ddr.wr_rem <= 0) ddr.wr_active = false;
            } else {
                if (req_bc > 1) ddr.multi_rd_bursts++;
                ddr.rd_q.push_back({req_a, req_bc, 2});
            }
        }

        // Drive next-cycle DDR3 read return
        dut.ddr3_rvalid = 0;
        dut.ddr3_rdata  = 0;
        if (!ddr.rd_q.empty()) {
            auto& j = ddr.rd_q.front();
            if (j.lat > 0) {
                j.lat--;
            } else {
                dut.ddr3_rvalid = 1;
                dut.ddr3_rdata  = ddr.peek64(j.addr);
                j.addr++;
                j.rem--;
                ddr.rd_beats++;
                if (j.rem <= 0) ddr.rd_q.pop_front();
            }
        }
        dut.ddr3_ready = next_ready ? 1 : 0;

        // Service virtual block devices (Floppy A:, IDE0-M HDD, IDE1-M ATAPI)
        uint8_t fdd_ack = 0, fdd_wr = 0;
        uint16_t fdd_ba = 0, fdd_bd = 0;
        service_blk_channel(fdd_svc, fdd0, false,
                            dut.fdd0_sd_rd, dut.fdd0_sd_wr, dut.fdd0_sd_lba, dut.fdd0_sd_blk_cnt,
                            dut.fdd0_sd_buff_din, fdd_ack, fdd_ba, fdd_bd, fdd_wr, &fdd0);
        dut.fdd0_sd_ack       = fdd_ack;
        dut.fdd0_sd_buff_addr = fdd_ba;
        dut.fdd0_sd_buff_dout = fdd_bd;
        dut.fdd0_sd_buff_wr   = fdd_wr;

        uint8_t ide0_ack = 0, ide0_wr = 0, ide2_ack = 0, ide2_wr = 0;
        uint16_t ide0_ba = 0, ide0_bd = 0, ide2_ba = 0, ide2_bd = 0;
        service_blk_channel(ide0_svc, hdd0, false,
                            dut.ide0_sd_rd, dut.ide0_sd_wr, dut.ide0_sd_lba, dut.ide0_sd_blk_cnt,
                            dut.ide0_sd_buff_din, ide0_ack, ide0_ba, ide0_bd, ide0_wr, &hdd0);
        service_blk_channel(ide2_svc, iso2, true,
                            dut.ide2_sd_rd, dut.ide2_sd_wr, dut.ide2_sd_lba, dut.ide2_sd_blk_cnt,
                            dut.ide2_sd_buff_din, ide2_ack, ide2_ba, ide2_bd, ide2_wr, nullptr);
        dut.ide_sd_ack        = uint8_t((ide0_ack ? 1u : 0u) | (ide2_ack ? 4u : 0u));
        dut.ide0_sd_buff_addr = ide0_ba; dut.ide0_sd_buff_dout = ide0_bd; dut.ide0_sd_buff_wr = ide0_wr;
        dut.ide2_sd_buff_addr = ide2_ba; dut.ide2_sd_buff_dout = ide2_bd; dut.ide2_sd_buff_wr = ide2_wr;
        dut.eval();

        // Advance clk_vga (108 MHz = 27/20 of 80 MHz)
        vga_acc += 27;
        while (vga_acc >= 20) {
            vga_acc -= 20;
            step_vga_edge();
        }

        // Advance clk_sdram (90.3168 MHz) & clk_aud (45.1584 MHz)
        sdr_acc += 9032;
        while (sdr_acc >= 8000) {
            sdr_acc -= 8000;
            step_sdram_edge();
        }

        // Advance clk_audio (24.576 MHz)
        audio_acc += 2458;
        while (audio_acc >= 8000) {
            audio_acc -= 8000;
            step_audio_edge();
        }

        cpu_cyc++;
    }

    // -------------------------------------------------------------------------
    // Host Bus BFM Transactions
    // -------------------------------------------------------------------------
    void wait_host_ready() {
        int g = 0;
        while (!dut.h_ready && g++ < 20000) tick();
        if (g >= 20000) check(false, "host_ready timeout");
    }

    void mem_write64(uint32_t addr, uint64_t val, uint8_t be) {
        wait_host_ready();
        dut.h_valid = 1;
        dut.h_is_io = 0;
        dut.h_we    = 1;
        dut.h_addr  = addr;
        dut.h_wdata = val;
        dut.h_be    = be;
        tick();
        host_idle();
        wait_host_ready();
    }

    void mem_write32(uint32_t addr, uint32_t val) {
        bool hi = (addr & 4u) != 0;
        mem_write64(addr & ~7u, hi ? (uint64_t(val) << 32) : uint64_t(val), hi ? 0xF0 : 0x0F);
    }

    uint64_t mem_read64(uint32_t addr, uint8_t be = 0xFF) {
        wait_host_ready();
        dut.h_valid = 1;
        dut.h_is_io = 0;
        dut.h_we    = 0;
        dut.h_addr  = addr;
        dut.h_be    = be;
        tick();
        host_idle();
        int g = 0;
        while (!dut.h_rvalid && g++ < 20000) tick();
        uint64_t r = dut.h_rdata;
        if (g >= 20000) check(false, "mem_read64 rvalid timeout");
        tick();
        return r;
    }

    void mem_read_burst4(uint32_t addr32, uint64_t out[4]) {
        wait_host_ready();
        dut.h_valid  = 1;
        dut.h_is_io  = 0;
        dut.h_we     = 0;
        dut.h_burst4 = 1;
        dut.h_addr   = addr32 & ~31u;
        dut.h_be     = 0xFF;
        tick();
        host_idle();
        int beats = 0, g = 0;
        while (beats < 4 && g++ < 20000) {
            if (dut.h_rvalid) out[beats++] = dut.h_rdata;
            tick();
        }
        if (beats != 4) check(false, "mem_read_burst4 rvalid timeout");
    }

    uint32_t mem_read32(uint32_t addr) {
        bool hi = (addr & 4u) != 0;
        uint64_t q = mem_read64(addr & ~7u, hi ? 0xF0 : 0x0F);
        return hi ? uint32_t(q >> 32) : uint32_t(q);
    }

    uint8_t mem_read8(uint32_t addr) {
        uint8_t lane = addr & 7u;
        uint64_t q = mem_read64(addr & ~7u, uint8_t(1u << lane));
        return uint8_t((q >> (lane * 8u)) & 0xFFu);
    }

    void io_write(uint16_t port, uint32_t val, int bytes) {
        wait_host_ready();
        uint8_t lane = port & 7u;
        uint8_t be = 0;
        for (int i = 0; i < bytes; ++i) be |= uint8_t(1u << (lane + i));
        dut.h_valid = 1;
        dut.h_is_io = 1;
        dut.h_we    = 1;
        dut.h_addr  = port;
        dut.h_wdata = uint64_t(val) << (lane * 8u);
        dut.h_be    = be;
        tick();
        host_idle();
        wait_host_ready();
    }

    uint32_t io_read(uint16_t port, int bytes) {
        wait_host_ready();
        uint8_t lane = port & 7u;
        uint8_t be = 0;
        for (int i = 0; i < bytes; ++i) be |= uint8_t(1u << (lane + i));
        dut.h_valid = 1;
        dut.h_is_io = 1;
        dut.h_we    = 0;
        dut.h_addr  = port;
        dut.h_be    = be;
        tick();
        host_idle();
        int g = 0;
        while (!dut.h_rvalid && g++ < 20000) tick();
        uint64_t r = dut.h_rdata;
        if (g >= 20000) check(false, "io_read rvalid timeout");
        tick();
        uint64_t mask = (bytes == 4) ? 0xFFFFFFFFULL : ((1ULL << (bytes * 8)) - 1ULL);
        return uint32_t((r >> (lane * 8u)) & mask);
    }

    void     io_outb(uint16_t p, uint8_t v)  { io_write(p, v, 1); }
    void     io_outw(uint16_t p, uint16_t v) { io_write(p, v, 2); }
    void     io_outl(uint16_t p, uint32_t v) { io_write(p, v, 4); }
    uint8_t  io_inb(uint16_t p)  { return uint8_t(io_read(p, 1)); }
    uint16_t io_inw(uint16_t p)  { return uint16_t(io_read(p, 2)); }
    uint32_t io_inl(uint16_t p)  { return io_read(p, 4); }

    uint8_t host_inta() {
        wait_host_ready();
        dut.h_valid       = 1;
        dut.h_is_special  = 1;
        dut.h_special_cyc = 1; // HOST_SPEC_INTA
        tick();
        host_idle();
        int g = 0;
        while (!dut.h_rvalid && g++ < 5000) tick();
        uint8_t vec = uint8_t(dut.h_rdata & 0xFFu);
        tick();
        return vec;
    }

    uint32_t pci_cfg_rd32(uint8_t dev, uint8_t fn, uint8_t off) {
        io_outl(0x0CF8, 0x80000000u | (uint32_t(dev) << 11) | (uint32_t(fn) << 8) | (off & 0xFCu));
        return io_inl(0x0CFC);
    }

    void pci_cfg_wr32(uint8_t dev, uint8_t fn, uint8_t off, uint32_t val) {
        io_outl(0x0CF8, 0x80000000u | (uint32_t(dev) << 11) | (uint32_t(fn) << 8) | (off & 0xFCu));
        io_outl(0x0CFC, val);
    }

    void pci_cfg_wr8(uint8_t dev, uint8_t fn, uint8_t off, uint8_t val) {
        io_outl(0x0CF8, 0x80000000u | (uint32_t(dev) << 11) | (uint32_t(fn) << 8) | (off & 0xFCu));
        io_outb(uint16_t(0x0CFCu + (off & 3u)), val);
    }

    // -------------------------------------------------------------------------
    // Matrox MGA-2064W + TVP3026 Helpers (MGABASE1 = 0xE000_0000)
    // -------------------------------------------------------------------------
    static constexpr uint32_t MGAB1 = 0xE0000000u;
    void     mga_w(uint32_t off, uint32_t v) { mem_write32(MGAB1 + off, v); }
    uint32_t mga_r(uint32_t off)             { return mem_read32(MGAB1 + off); }

    void vga_seq_w(uint8_t idx, uint8_t v)  { io_outb(0x3C4, idx); io_outb(0x3C5, v); }
    void vga_crtc_w(uint8_t idx, uint8_t v) { io_outb(0x3D4, idx); io_outb(0x3D5, v); }
    void vga_ext_w(uint8_t idx, uint8_t v)  { io_outb(0x3DE, idx); io_outb(0x3DF, v); }

    void dac_w(uint8_t reg, uint8_t v) {
        uint32_t off = 0x3C00u + uint32_t(reg & 0xFu);
        uint32_t a   = MGAB1 + (off & ~7u);
        uint8_t  ln  = off & 7u;
        mem_write64(a, uint64_t(v) << (ln * 8u), uint8_t(1u << ln));
    }
    void dac_xw(uint8_t idx, uint8_t v) { dac_w(0x00, idx); dac_w(0x0A, v); }

    void wait_storm_idle() {
        for (int i = 0; i < 400000; ++i) {
            if ((mga_r(0x1E14) & (1u << 16)) == 0) return;
        }
        std::fprintf(stderr, "  [DBG] STORM status=0x%08x\n", mga_r(0x1E14));
        check(false, "Matrox STORM idle timeout");
    }

    void set_mga_640x480_16bpp() {
        const int w = 640, h = 480;
        const int hchars = w / 8, htot_c = hchars + 8, vtot_l = h + 10;
        const int offset_u16 = (w * 2) / 16;

        vga_crtc_w(0x11, 0x00);
        vga_crtc_w(0x00, uint8_t((htot_c - 5) & 0xFF));
        vga_crtc_w(0x01, uint8_t((hchars - 1) & 0xFF));
        vga_crtc_w(0x04, uint8_t(hchars + 1));
        vga_crtc_w(0x05, uint8_t((hchars + 4) & 0x1F));
        vga_crtc_w(0x06, uint8_t((vtot_l - 2) & 0xFF));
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
        vga_crtc_w(0x10, uint8_t((h + 2) & 0xFF));
        vga_crtc_w(0x11, uint8_t((h + 4) & 0x0F));
        vga_crtc_w(0x12, uint8_t((h - 1) & 0xFF));
        vga_crtc_w(0x13, uint8_t(offset_u16 & 0xFF));

        vga_ext_w(0x00, uint8_t(((offset_u16 >> 8) & 0x03) << 4));
        vga_ext_w(0x01, uint8_t(((htot_c - 5) >> 8) & 0x01));
        uint8_t ext2 = 0;
        ext2 |= uint8_t(((vtot_l - 2) >> 10) & 0x03);
        ext2 |= uint8_t((((h - 1) >> 10) & 0x01) << 2);
        ext2 |= uint8_t((((h + 2) >> 10) & 0x03) << 5);
        vga_ext_w(0x02, ext2);
        vga_ext_w(0x03, 0x80); // mgamode = 1
        vga_ext_w(0x04, 0x00);

        // TVP3026 pixel PLL -> 108 MHz (ce_pixel = 1)
        dac_xw(0x2C, 0x00);
        dac_xw(0x2D, 55); dac_xw(0x2D, 46); dac_xw(0x2D, 1);
        for (int i = 0; i < 40; ++i) tick();

        dac_xw(0x1D, 0x03); // Active-low HSync/VSync
        dac_xw(0x1E, 0x08); // 8-bit DAC
        dac_w(0x02, 0xFF);
        dac_xw(0x18, 0x45); // True-color bypass, 16bpp RGB565
        dac_xw(0x19, 0x54);
        mga_w(0x1C04, 0x00000001u); // PW16 RGB565
        mga_w(0x1C8C, uint32_t(w)); // PITCH
        mga_w(0x1C94, 0x00000000u); // YDSTORG
        mga_w(0x1C0C, 0x00100000u); // ZORG = 1 MB offset in WRAM
        mga_w(0x1C1C, 0xFFFFFFFFu); // PLNWT
        mga_w(0x1C80, uint32_t((w - 1) << 16)); // CXBNDRY
        mga_w(0x1C98, 0x00000000u); // YTOP
        mga_w(0x1C9C, uint32_t(w * h)); // YBOT
        vga_seq_w(0x01, 0x01);      // Screen ON
    }

    static uint32_t rgb565_rep(uint8_t r, uint8_t g, uint8_t b) {
        uint16_t p = uint16_t(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
        return uint32_t(p) | (uint32_t(p) << 16);
    }

    void storm_fill_rect(int x0, int y0, int x1, int y1, uint32_t col, bool wait = true) {
        // DWGCTL: opcode=TRAP(4), atype=BLK(4<<4), solid(1<<11), arzero(1<<12), sgnzero(1<<13)
        mga_w(0x1C00, 0x00003844u);
        mga_w(0x1C24, col);
        mga_w(0x1C84, uint32_t(((x1 & 0xFFFF) << 16) | (x0 & 0xFFFF)));
        mga_w(0x1D88, uint32_t(((y0 & 0xFFFF) << 16) | ((y1 - y0) & 0xFFFF)));
        if (wait) wait_storm_idle();
    }

    struct Vertex3D { double x, y, z, r, g, b; };

    void storm_draw_trap_zi(int y0, int y1, double xl0, double xl1, double xr0, double xr1,
                            double z_ref, double dzdx, double dzdy,
                            double r_ref, double drdx, double drdy,
                            double g_ref, double dgdx, double dgdy,
                            double b_ref, double dbdx, double dbdy,
                            double x_ref, double y_ref) {
        int dy = y1 - y0;
        if (dy <= 0) return;
        int xl_i0 = int(std::round(xl0)), xl_i1 = int(std::round(xl1));
        int xr_i0 = int(std::round(xr0)), xr_i1 = int(std::round(xr1));
        int dxl = xl_i1 - xl_i0, dxr = xr_i1 - xr_i0;
        uint32_t sgn = ((dxl < 0) ? (1u << 4) : 0u) | ((dxr < 0) ? (1u << 3) : 0u);
        int adxl = std::abs(dxl), adxr = std::abs(dxr);

        double z_s = z_ref + (xl_i0 - x_ref) * dzdx + (y0 - y_ref) * dzdy;
        double r_s = r_ref + (xl_i0 - x_ref) * drdx + (y0 - y_ref) * drdy;
        double g_s = g_ref + (xl_i0 - x_ref) * dgdx + (y0 - y_ref) * dgdy;
        double b_s = b_ref + (xl_i0 - x_ref) * dbdx + (y0 - y_ref) * dbdy;

        auto s16_15 = [](double v) { return uint32_t(int32_t(std::round(v * 32768.0))); };
        auto s8_15  = [](double v) { return uint32_t(int32_t(std::round(v * 32768.0))) & 0x00FFFFFFu; };

        // DWGCTL: opcode=TRAP(4), atype=ZI(2<<4), zmode=ZLT(4<<8), solid=1<<11
        mga_w(0x1C00, 4u | (2u << 4) | (4u << 8) | (1u << 11));
        mga_w(0x1C58, sgn);
        mga_w(0x1C78, uint32_t(dy));
        mga_w(0x1C74, uint32_t(-adxl) & 0x3FFFFu);
        mga_w(0x1C70, uint32_t(dy / 2));
        mga_w(0x1C60, uint32_t(dy));
        mga_w(0x1C68, uint32_t(-adxr) & 0x3FFFFu);
        mga_w(0x1C64, uint32_t(dy / 2));

        mga_w(0x1CC0, s16_15(z_s)); mga_w(0x1CC8, s16_15(dzdx)); mga_w(0x1CCC, s16_15(dzdy));
        mga_w(0x1CD0, s8_15(r_s));  mga_w(0x1CD8, s8_15(drdx));  mga_w(0x1CDC, s8_15(drdy));
        mga_w(0x1CE0, s8_15(g_s));  mga_w(0x1CE8, s8_15(dgdx));  mga_w(0x1CEC, s8_15(dgdy));
        mga_w(0x1CF0, s8_15(b_s));  mga_w(0x1CF8, s8_15(dbdx));  mga_w(0x1CFC, s8_15(dbdy));

        mga_w(0x1C84, uint32_t(((xr_i0 & 0xFFFF) << 16) | (xl_i0 & 0xFFFF)));
        mga_w(0x1D88, uint32_t(((y0 & 0xFFFF) << 16) | (dy & 0xFFFF)));
        wait_storm_idle();
    }

    void storm_draw_tri(Vertex3D v0, Vertex3D v1, Vertex3D v2) {
        if (v1.y < v0.y) std::swap(v0, v1);
        if (v2.y < v0.y) std::swap(v0, v2);
        if (v2.y < v1.y) std::swap(v1, v2);
        double denom = (v1.x - v0.x) * (v2.y - v0.y) - (v2.x - v0.x) * (v1.y - v0.y);
        if (std::fabs(denom) < 1e-6) return;

        auto pdx = [&](double a0, double a1, double a2) {
            return ((a1 - a0) * (v2.y - v0.y) - (a2 - a0) * (v1.y - v0.y)) / denom;
        };
        auto pdy = [&](double a0, double a1, double a2) {
            return ((v1.x - v0.x) * (a2 - a0) - (v2.x - v0.x) * (a1 - a0)) / denom;
        };
        double dzdx = pdx(v0.z, v1.z, v2.z), dzdy = pdy(v0.z, v1.z, v2.z);
        double drdx = pdx(v0.r, v1.r, v2.r), drdy = pdy(v0.r, v1.r, v2.r);
        double dgdx = pdx(v0.g, v1.g, v2.g), dgdy = pdy(v0.g, v1.g, v2.g);
        double dbdx = pdx(v0.b, v1.b, v2.b), dbdy = pdy(v0.b, v1.b, v2.b);

        double t = (v2.y > v0.y) ? ((v1.y - v0.y) / (v2.y - v0.y)) : 0.0;
        double xm = v0.x + t * (v2.x - v0.x);
        double xl_m = std::min(v1.x, xm), xr_m = std::max(v1.x, xm);

        if (int(v1.y) > int(v0.y)) {
            storm_draw_trap_zi(int(v0.y), int(v1.y), v0.x, xl_m, v0.x, xr_m,
                               v0.z, dzdx, dzdy, v0.r, drdx, drdy, v0.g, dgdx, dgdy, v0.b, dbdx, dbdy, v0.x, v0.y);
        }
        if (int(v2.y) > int(v1.y)) {
            storm_draw_trap_zi(int(v1.y), int(v2.y), xl_m, v2.x, xr_m, v2.x,
                               v0.z, dzdx, dzdy, v0.r, drdx, drdy, v0.g, dgdx, dgdy, v0.b, dbdx, dbdy, v0.x, v0.y);
        }
    }

    // -------------------------------------------------------------------------
    // Audio Helpers (OPL3 / EMU8000 / GF1)
    // -------------------------------------------------------------------------
    void opl_w(uint8_t reg, uint8_t val) { io_outb(0x388, reg); io_outb(0x389, val); }
    void emu_ptr(uint8_t reg, uint8_t ch) { io_outw(0xE22, uint16_t(((reg & 7u) << 5) | (ch & 31u))); }
    void emu_w16_d1(uint8_t reg, uint8_t ch, uint16_t v) { emu_ptr(reg, ch); io_outw(0xA20, v); }
    void emu_w16_d2(uint8_t reg, uint8_t ch, uint16_t v) { emu_ptr(reg, ch); io_outw(0xA22, v); }
    void emu_w16_d3(uint8_t reg, uint8_t ch, uint16_t v) { emu_ptr(reg, ch); io_outw(0xE20, v); }
    void emu_w32_d0(uint8_t reg, uint8_t ch, uint32_t v) {
        emu_ptr(reg, ch); io_outw(0x620, uint16_t(v)); io_outw(0x622, uint16_t(v >> 16));
    }
    void emu_w32_d12(uint8_t reg, uint8_t ch, uint32_t v) {
        emu_ptr(reg, ch); io_outw(0xA20, uint16_t(v)); io_outw(0xA22, uint16_t(v >> 16));
    }
    void gf1_w8(uint8_t reg, uint8_t v)   { io_outb(0x343, reg); io_outb(0x345, v); }
    void gf1_w16(uint8_t reg, uint16_t v) { io_outb(0x343, reg); io_outw(0x344, v); }

    // -------------------------------------------------------------------------
    // RTL8029AS Helpers (BAR0 I/O = 0xE400)
    // -------------------------------------------------------------------------
    static constexpr uint16_t NIC_IO = 0xE400u;
    void     nic_w8(uint8_t off, uint8_t v)   { io_outb(uint16_t(NIC_IO + off), v); }
    uint8_t  nic_r8(uint8_t off)              { return io_inb(uint16_t(NIC_IO + off)); }
    void     nic_w16(uint8_t off, uint16_t v) { io_outw(uint16_t(NIC_IO + off), v); }
    uint16_t nic_r16(uint8_t off)             { return io_inw(uint16_t(NIC_IO + off)); }
    void     nic_w32(uint8_t off, uint32_t v) { io_outl(uint16_t(NIC_IO + off), v); }
    uint32_t nic_r32(uint8_t off)             { return io_inl(uint16_t(NIC_IO + off)); }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    SocEnv env;
    env.reset();

    // =========================================================================
    // TEST 1: boot0.rom (BIOS), boot1.rom (Matrox VBE), boot2.rom (AWE32 Wave)
    // =========================================================================
    std::printf("[T1] ROM ioctl downloads: boot0.rom (BIOS), boot1.rom (VBE), boot2.rom (AWE32 Wave)...\n");

    // 1a) boot0.rom (BIOS, index 0x00): write reset vector signature at 0x3FFF0 (word 0x1FFF8) & base 0x00000
    env.dut.rom_download = 1;
    env.dut.rom_index    = 0x00;
    for (uint32_t w = 0; w < 16; ++w) {
        uint32_t baddr = 0x3FFE0u + w * 2u;
        uint16_t val   = uint16_t(0xB000u ^ (w * 0x111u));
        env.dut.rom_addr = baddr;
        env.dut.rom_dout = val;
        env.dut.rom_wr   = 1;
        env.tick();
        env.dut.rom_wr   = 0;
        int g = 0;
        while (env.dut.ioctl_wait && g++ < 200) env.tick();
        env.tick();
    }
    env.dut.rom_download = 0;
    for (int i = 0; i < 32; ++i) env.tick();
    for (int g = 0; !env.dut.h_ready && g < 20000; ++g) env.tick();

    uint32_t bios_rv = env.mem_read32(0xFFFFFFF0u);
    uint32_t bios_exp = uint32_t(0xB000u ^ (8u * 0x111u)) | (uint32_t(0xB000u ^ (9u * 0x111u)) << 16);
    env.check(bios_rv == bios_exp, "T1a: boot0.rom BIOS readback at 0xFFFF_FFF0 matches downloaded image");

#ifndef PENTIUM_VIDEO_ET6000
    // 1b) boot1.rom (Matrox VBE, index 0x40): download 0xAA55 PCI ROM header + payload
    env.dut.rom_download = 1;
    env.dut.rom_index    = 0x40;
    const uint16_t vbe_words[8] = {0xAA55, 0x4B80, 0x102B, 0x0519, 0x3026, 0x2064, 0x5642, 0x4532};
    for (uint32_t w = 0; w < 8; ++w) {
        env.dut.rom_addr = w * 2u;
        env.dut.rom_dout = vbe_words[w];
        env.dut.rom_wr   = 1;
        env.tick();
        env.dut.rom_wr   = 0;
        int g = 0;
        while (env.dut.ioctl_wait && g++ < 500) env.tick();
        env.tick();
    }
    env.dut.rom_download = 0;
    for (int i = 0; i < 32; ++i) env.tick();
    for (int g = 0; !env.dut.h_ready && g < 20000; ++g) env.tick();
    uint64_t vbe_ddr0 = env.ddr.peek64(DDR3_VBE_BASE);
    env.check((vbe_ddr0 & 0xFFFFu) == 0xAA55u && ((vbe_ddr0 >> 32) & 0xFFFFu) == 0x102Bu,
              "T1b: boot1.rom Matrox VBE ROM landed in DDR3_VBE_BASE with 0xAA55 signature");

    // 1c) boot2.rom (AWE32 Wave ROM, index 0x80): download 64 words into GPIO SDRAM
    env.dut.aud_rom_download = 1;
    env.dut.aud_rom_wide16   = 1;
    for (uint32_t w = 0; w < 64; ++w) {
        env.dut.aud_rom_baddr = w * 2u;
        env.dut.aud_rom_wdata = uint16_t(0xC000u ^ (w * 0x123u));
        env.dut.aud_rom_wr    = 1;
        env.tick();
        env.dut.aud_rom_wr    = 0;
        int g = 0;
        while (env.dut.ioctl_wait && g++ < 4000) env.tick();
        env.tick();
    }
    env.dut.aud_rom_download = 0;
    env.tick();
    bool wave_ok = true;
    for (uint32_t w = 0; w < 64; ++w) {
        if (env.sdram.mem[w] != uint16_t(0xC000u ^ (w * 0x123u))) wave_ok = false;
    }
    env.check(wave_ok && env.sdram.saw_mrs_cl2, "T1c: boot2.rom AWE32 Wave ROM landed in CL=2 GPIO SDRAM");
#endif

    // =========================================================================
    // TEST 2: Full PCI Bus 0 Type-1 Scan (0xCF8/0xCFC) & BAR Programming
    // =========================================================================
    std::printf("[T2] Full PCI Bus 0 Type-1 scan (0xCF8/0xCFC) & BAR programming...\n");
    int pci_found = 0;
    for (uint8_t dev = 0; dev < 32; ++dev) {
        uint32_t id0 = env.pci_cfg_rd32(dev, 0, 0x00);
        if (id0 == 0xFFFFFFFFu) continue;
        uint32_t hdr = env.pci_cfg_rd32(dev, 0, 0x0C);
        int max_fn = ((hdr >> 16) & 0x80u) ? 8 : 1;
        for (int fn = 0; fn < max_fn; ++fn) {
            uint32_t id = env.pci_cfg_rd32(dev, uint8_t(fn), 0x00);
            if (id != 0xFFFFFFFFu) pci_found++;
        }
    }
    env.check(pci_found == 7, "T2: Bus 0 scan discovered exactly 7 PCI functions");
    env.check(env.pci_cfg_rd32(0, 0, 0x00) == 0x71008086u, "T2: 00:00.0 = 8086:7100 (430TX)");
    env.check(env.pci_cfg_rd32(1, 0, 0x00) == 0x71108086u, "T2: 00:01.0 = 8086:7110 (PIIX4 ISA)");
    env.check(env.pci_cfg_rd32(1, 1, 0x00) == 0x71118086u, "T2: 00:01.1 = 8086:7111 (PIIX4 IDE)");
    env.check(env.pci_cfg_rd32(1, 2, 0x00) == 0x71128086u, "T2: 00:01.2 = 8086:7112 (PIIX4 USB)");
    env.check(env.pci_cfg_rd32(1, 3, 0x00) == 0x71138086u, "T2: 00:01.3 = 8086:7113 (PIIX4 ACPI)");
#ifdef PENTIUM_VIDEO_ET6000
    env.check(env.pci_cfg_rd32(9, 0, 0x00) == 0x3208100Cu, "T2: 00:09.0 = 100C:3208 (Tseng Labs ET6000)");
#else
    env.check(env.pci_cfg_rd32(9, 0, 0x00) == 0x0519102Bu, "T2: 00:09.0 = 102B:0519 (MGA-2064W)");
#endif
    env.check(env.pci_cfg_rd32(11, 0, 0x00) == 0x802910ECu, "T2: 00:0B.0 = 10EC:8029 (RTL8029AS)");
    env.check((env.pci_cfg_rd32(11, 0, 0x08) >> 8) == 0x020000u, "T2: RTL8029AS Class = 0x020000, Rev = 0x00");
    env.check(((env.pci_cfg_rd32(11, 0, 0x3C) >> 8) & 0xFFu) == 0x02u, "T2: RTL8029AS INTERRUPT_PIN = 0x02 (INTB#)");

    // Program PIIX4 Fn1 BAR4 (0xF000), Video BAR0/BAR1/ROMBASE, RTL8029AS BAR0
    env.pci_cfg_wr32(1, 1, 0x20, 0x0000F001u);
    env.pci_cfg_wr8(1, 1, 0x04, 0x05u); // IOSE + BME

#ifdef PENTIUM_VIDEO_ET6000
    env.pci_cfg_wr32(9, 0, 0x10, 0xE0000000u); // ET6000 LFB
    env.pci_cfg_wr32(9, 0, 0x14, 0x0000E101u); // ET6000 IOBase
    env.pci_cfg_wr32(9, 0, 0x30, 0xE2000001u); // ROMBASE enabled
    env.pci_cfg_wr32(9, 0, 0x04, 0x00000003u); // IO_EN | MEM_EN
    uint32_t vbe_pci0 = env.mem_read32(0xE2000000u);
    env.check((vbe_pci0 & 0xFFFFu) == 0xAA55u, "T2: Baked ET6000 VBE 2.0 Option ROM readable via PCI ROMBASE 0xE200_0000");
#else
    env.pci_cfg_wr32(9, 0, 0x10, 0xE0000000u); // MGABASE1
    env.pci_cfg_wr32(9, 0, 0x14, 0xE1000000u); // MGABASE2
    env.pci_cfg_wr32(9, 0, 0x30, 0xE2000001u); // ROMBASE enabled
    env.pci_cfg_wr32(9, 0, 0x04, 0x00000002u); // MEM_EN

    // Verify Matrox VBE ROM readback via PCI ROMBASE (0xE200_0000)
    uint32_t vbe_pci0 = env.mem_read32(0xE2000000u);
    env.check((vbe_pci0 & 0xFFFFu) == 0xAA55u, "T2: Matrox VBE Option ROM readable via PCI ROMBASE 0xE200_0000");
#endif

    // RTL8029AS BAR0 size probe & unimplemented BAR1 check (real RTL8029AS has only I/O BAR0)
    env.pci_cfg_wr32(11, 0, 0x10, 0xFFFFFFFFu);
    env.check(env.pci_cfg_rd32(11, 0, 0x10) == 0xFFFFFFE1u, "T2: RTL8029AS BAR0 32-byte I/O mask = 0xFFFF_FFE1");
    env.pci_cfg_wr32(11, 0, 0x14, 0xFFFFFFFFu);
    env.check(env.pci_cfg_rd32(11, 0, 0x14) == 0x00000000u, "T2: RTL8029AS BAR1 unimplemented = 0x0000_0000");
    env.pci_cfg_wr32(11, 0, 0x10, 0x0000E401u); // BAR0 = 0xE400 I/O
    env.pci_cfg_wr32(11, 0, 0x04, 0x00000001u); // IO_EN

    // Verify RTL8029AS Page 0/2/3 ID & registers
    env.nic_w8(0x00, 0x21); // Page 0, STOP
    env.check(env.nic_r8(0x0A) == 0x50u && env.nic_r8(0x0B) == 0x43u, "T2: RTL8029AS Page 0 8029ID0=0x50 ('P'), 8029ID1=0x43 ('C')");
    env.nic_w8(0x00, 0xE1); // Page 3, STOP
    env.check(env.nic_r8(0x0E) == 0x29u && env.nic_r8(0x0F) == 0x08u, "T2: RTL8029AS Page 3 8029ASID0=0x29, 8029ASID1=0x08");
    env.nic_w8(0x01, 0xC0); // 9346CR
    env.check(env.nic_r8(0x01) == 0xC0u && env.nic_r8(0x04) == 0x80u, "T2: RTL8029AS Page 3 9346CR & CONFIG1 readback");

    // =========================================================================
    // TEST 3: Concurrent Multi-Master DDR3 Burst Stress
    //   Matrox STORM BLK + 3D Gouraud + TVP3026 640x480 Scanout +
    //   PIIX4 Multi-PRD ATA .vhd & ATAPI .iso Bus-Master DMA
    // =========================================================================
    std::printf("[T3] Concurrent DDR3 burst stress: Matrox STORM + 640x480 scanout + PIIX4 ATA/ATAPI BM-DMA...\n");

    // Mount HDD0 (64 KB) & ATAPI CD-ROM2 (64 KB)
    env.dut.ide0_size   = env.hdd0.size();
    env.dut.ide2_size   = env.iso2.size();
    env.dut.ide_mounted = (1u << 0) | (1u << 2);
    env.tick();
    env.dut.ide_mounted = 0;
    env.tick();

#ifndef PENTIUM_VIDEO_ET6000
    // Configure Matrox 640x480 16bpp mode (TVP3026 P0 scanout immediately runs!)
    env.set_mga_640x480_16bpp();

    // Clear framebuffer (deep blue) and Z-buffer (0xFFFF) via STORM BLK fills
    env.storm_fill_rect(0, 0, 640, 480, env.rgb565_rep(16, 28, 56));
    env.mga_w(0x1C94, 0x00080000u); // YDSTORG = 0x80000 pixels = 1 MB byte offset (ZORG)
    env.mga_w(0x1C9C, 0x00080000u + 640u * 480u); // YBOT covers Z-buffer
    env.storm_fill_rect(0, 0, 640, 480, 0xFFFFFFFFu);
    env.mga_w(0x1C94, 0x00000000u); // Restore YDSTORG = 0
    env.mga_w(0x1C9C, 640u * 480u); // Restore YBOT
#endif

    // Prepare 3-PRD ATA READ DMA (1024B from LBA 5) & 2-PRD ATAPI READ(10) DMA (2048B from LBA 3)
    const uint32_t prdt_pri = 0x00100000u;
    env.ddr.dram_poke32(prdt_pri + 0,  0x00200000u); env.ddr.dram_poke32(prdt_pri + 4,  300u);
    env.ddr.dram_poke32(prdt_pri + 8,  0x00210000u); env.ddr.dram_poke32(prdt_pri + 12, 500u);
    env.ddr.dram_poke32(prdt_pri + 16, 0x00220000u); env.ddr.dram_poke32(prdt_pri + 20, 0x80000000u | 224u);

    const uint32_t prdt_sec = 0x00101000u;
    env.ddr.dram_poke32(prdt_sec + 0, 0x00300000u); env.ddr.dram_poke32(prdt_sec + 4, 1200u);
    env.ddr.dram_poke32(prdt_sec + 8, 0x00310000u); env.ddr.dram_poke32(prdt_sec + 12, 0x80000000u | 848u);

    // Kick off ATA READ DMA (Primary Master) AND ATAPI READ(10) DMA (Secondary Master)
    env.io_outb(0xF000, 0x00u);
    env.io_outb(0xF002, 0x06u);
    env.io_outl(0xF004, prdt_pri);
    env.io_outb(0x01F2, 2u);
    env.io_outb(0x01F3, 5u);
    env.io_outb(0x01F4, 0u);
    env.io_outb(0x01F5, 0u);
    env.io_outb(0x01F6, 0xE0u);
    env.io_outb(0x01F7, 0xC8u); // ATA READ DMA
    env.io_outb(0xF000, 0x09u); // Start BM Pri

    env.io_outb(0xF008, 0x00u);
    env.io_outb(0xF00A, 0x06u);
    env.io_outl(0xF00C, prdt_sec);
    env.io_outb(0x0171, 0x01u); // Features = DMA
    env.io_outb(0x0174, 0x00u); env.io_outb(0x0175, 0x08u);
    env.io_outb(0x0176, 0xA0u);
    env.io_outb(0x0177, 0xA0u); // ATAPI PACKET
    {
        int g = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0x08u && g++ < 500) env.tick();
        const uint8_t cdb[12] = {0x28, 0, 0,0,0,3, 0, 0,1, 0,0,0}; // LBA=3, 1 x 2048B block
        for (int i = 0; i < 6; ++i)
            env.io_outw(0x0170, uint16_t(cdb[i * 2]) | (uint16_t(cdb[i * 2 + 1]) << 8));
    }
    env.io_outb(0xF008, 0x09u); // Start BM Sec

#ifndef PENTIUM_VIDEO_ET6000
    // Concurrently draw STORM BLK color bars & two intersecting 3D Gouraud Z-buffered triangles!
    env.storm_fill_rect(20, 20, 620, 64, env.rgb565_rep(28, 80, 148));
    env.storm_fill_rect(20, 416, 170, 460, env.rgb565_rep(220, 56, 48));
    env.storm_fill_rect(170, 416, 320, 460, env.rgb565_rep(48, 200, 84));
    env.storm_fill_rect(320, 416, 470, 460, env.rgb565_rep(56, 128, 240));
    env.storm_fill_rect(470, 416, 620, 460, env.rgb565_rep(240, 200, 48));

    // Triangle A: Red/Green/Blue Gouraud sloping in Z
    env.storm_draw_tri(
        {320.0,  86.0,  8000.0, 250.0,  20.0,  20.0},
        {110.0, 390.0, 32000.0,  20.0, 250.0,  30.0},
        {530.0, 390.0, 32000.0,  30.0,  40.0, 250.0});
    // Triangle B: Cyan/Yellow/Magenta intersecting Triangle A in Z!
    env.storm_draw_tri(
        {140.0, 140.0, 28000.0,  20.0, 245.0, 245.0},
        {500.0, 140.0, 12000.0, 250.0, 235.0,  20.0},
        {320.0, 370.0, 16000.0, 245.0,  30.0, 245.0});
#else
    // Under DIRECT_L2_DDR3=1, hammer concurrent L2/Host single + burst4 DRAM reads & writes while ATA+ATAPI BM-DMA & NIC poll run
    bool conc_dram_ok = true;
    for (uint32_t k = 0; k < 64; ++k) {
        uint32_t a = 0x00400000u + k * 64u;
        uint64_t q0 = 0xA5C3F00D00000000ULL ^ (uint64_t(k) * 0x010101030507090BULL);
        uint64_t q1 = q0 ^ 0x1111222233334444ULL;
        uint64_t q2 = q0 ^ 0x5555666677778888ULL;
        uint64_t q3 = q0 ^ 0x9999AAAABBBBCCCCULL;
        env.mem_write64(a +  0u, q0, 0xFFu);
        env.mem_write64(a +  8u, q1, 0xFFu);
        env.mem_write64(a + 16u, q2, 0xFFu);
        env.mem_write64(a + 24u, q3, 0xFFu);
        uint64_t br[4] = {0, 0, 0, 0};
        env.mem_read_burst4(a, br);
        if (br[0] != q0 || br[1] != q1 || br[2] != q2 || br[3] != q3) conc_dram_ok = false;
    }
    env.check(conc_dram_ok, "T3: Concurrent Host/L2 burst4 DRAM traffic coherent during ATA+ATAPI BM-DMA & NIC DDR3 polling");
#endif

    // Wait for both concurrent Bus-Master IDE DMA channels to finish
    {
        int g = 0;
        while ((((env.io_inb(0xF002) & 0x05u) != 0x04u) || ((env.io_inb(0xF00A) & 0x05u) != 0x04u)) && g++ < 50000)
            env.tick();
        env.io_outb(0xF000, 0x00u);
        env.io_outb(0xF008, 0x00u);
    }

    bool ata_ok = true;
    for (int i = 0; i < 300; ++i) if (env.ddr.dram_peek8(0x00200000u + i) != env.hdd0[5 * 512 + i]) ata_ok = false;
    for (int i = 0; i < 500; ++i) if (env.ddr.dram_peek8(0x00210000u + i) != env.hdd0[5 * 512 + 300 + i]) ata_ok = false;
    for (int i = 0; i < 224; ++i) if (env.ddr.dram_peek8(0x00220000u + i) != env.hdd0[5 * 512 + 800 + i]) ata_ok = false;
    env.check(ata_ok, "T3a: Concurrent 3-PRD ATA .vhd READ DMA (1024B) exact byte match");

    bool atapi_ok = true;
    for (int i = 0; i < 1200; ++i) if (env.ddr.dram_peek8(0x00300000u + i) != env.iso2[3 * 2048 + i]) atapi_ok = false;
    for (int i = 0; i < 848;  ++i) if (env.ddr.dram_peek8(0x00310000u + i) != env.iso2[3 * 2048 + 1200 + i]) atapi_ok = false;
    env.check(atapi_ok, "T3b: Concurrent 2-PRD ATAPI .iso READ(10) DMA (2048B) exact byte match");

#ifndef PENTIUM_VIDEO_ET6000
    // Capture full 640x480 frame via TVP3026 scanout -> PNG export
    FrameBuf fb;
    fb.clear(640, 480);
    env.cap_fb       = &fb;
    env.cap_seen_vs  = false;
    env.cap_in_frame = false;
    env.cap_done     = false;
    env.cap_prev_vs  = false;
    env.cap_prev_de  = false;
    for (int i = 0; i < 1200000 && !env.cap_done; ++i) env.tick();
    env.cap_fb = nullptr;
    env.check(env.cap_done, "T3c: TVP3026 640x480 frame captured via vga_r/g/b/hs/vs/de");

    uint8_t pr, pg, pb;
    fb.get(95, 438, pr, pg, pb);
    env.check(pr > 180 && pg < 90 && pb < 90, "T3c: Red BLK bar verified in 640x480 scanout");
    fb.get(320, 240, pr, pg, pb);
    env.check((int(pr) + int(pg) + int(pb)) > 150, "T3c: 3D Gouraud triangle center pixel non-background");

    bool png1 = write_png_rgb24("/tmp/pentium_shots/p2b_motherboard_scanout.png", 640, 480, fb.rgb);
    bool png2 = write_png_rgb24("/tmp/pentium_shots/latest.png", 640, 480, fb.rgb);
    env.check(png1 && png2, "T3d: Exported /tmp/pentium_shots/p2b_motherboard_scanout.png & latest.png");
#endif

    // =========================================================================
    // TEST 4: W83977TF 82077AA Floppy DMA2 Read + 8042 ImPS/2 Mouse IRQ12 -> 8259A
    // =========================================================================
    std::printf("[T4] W83977TF 82077AA Floppy DMA2 read + 8042 ImPS/2 wheel mouse IRQ12 -> 8259A INTA...\n");

    // Initialize Master (0x20, base 0x20) & Slave (0xA0, base 0x28) 8259A PICs
    env.io_outb(0x20, 0x11); env.io_outb(0x21, 0x20); env.io_outb(0x21, 0x04); env.io_outb(0x21, 0x01);
    env.io_outb(0xA0, 0x11); env.io_outb(0xA1, 0x28); env.io_outb(0xA1, 0x02); env.io_outb(0xA1, 0x01);
    env.io_outb(0x21, uint8_t(~((1u << 2) | (1u << 6))));             // Unmask IRQ2 (cascade) & IRQ6 (FDC)
    env.io_outb(0xA1, uint8_t(~((1u << 2) | (1u << 4))));             // Unmask IRQ10 (PIRQB#) & IRQ12 (Mouse)

    // Mount 1.44 MB floppy A:
    env.dut.fdd0_size    = env.fdd0.size();
    env.dut.fdd0_mounted = 1;
    env.tick();
    env.dut.fdd0_mounted = 0;
    env.tick();

    // Reset FDC (DOR: motor A on, DMA/IRQ enable, not reset -> 0x1C)
    env.io_outb(0x3F2, 0x00);
    for (int i = 0; i < 16; ++i) env.tick();
    env.io_outb(0x3F2, 0x1C);
    // Wait for FDC reset IRQ6 & clear via Sense Interrupt Status (0x08)
    for (int i = 0; i < 400 && !env.dut.sb_intr; ++i) env.tick();
    if (env.dut.sb_intr) {
        (void)env.host_inta();
        env.io_outb(0x20, 0x20); // EOI
    }
    auto fdc_wait_rqm = [&](bool dio) -> bool {
        for (int i = 0; i < 5000; ++i) {
            uint8_t msr = env.io_inb(0x3F4);
            if ((msr & 0x80u) && (bool(msr & 0x40u) == dio)) return true;
            env.tick();
        }
        return false;
    };
    for (int k = 0; k < 4; ++k) {
        if (fdc_wait_rqm(false)) env.io_outb(0x3F5, 0x08); // Sense Interrupt
        if (fdc_wait_rqm(true))  (void)env.io_inb(0x3F5);
        if (fdc_wait_rqm(true))  (void)env.io_inb(0x3F5);
    }

    // Program 8237A DMA Channel 2: write to DRAM 0x0008_0000, count = 511 (512 bytes)
    env.io_outb(0x0A, 0x06); // Mask Ch2
    env.io_outb(0x0C, 0x00); // Clear flip-flop
    env.io_outb(0x0B, 0x46); // Single mode, addr inc, Write-to-mem (01), Ch2
    env.io_outb(0x04, 0x00); // Addr low
    env.io_outb(0x04, 0x00); // Addr high
    env.io_outb(0x81, 0x08); // Page = 0x08 -> 0x0008_0000
    env.io_outb(0x05, 0xFF); // Count low = 511
    env.io_outb(0x05, 0x01); // Count high = 511
    env.io_outb(0x0A, 0x02); // Unmask Ch2

    // Issue FDC READ DATA (0x66) for Drive 0, C=0, H=0, R=1, N=2 (512B), EOT=18, GPL=0x1B, DTL=0xFF
    const uint8_t fdc_rd_cmd[9] = {0x66, 0x00, 0x00, 0x00, 0x01, 0x02, 18, 0x1B, 0xFF};
    for (uint8_t b : fdc_rd_cmd) {
        env.check(fdc_wait_rqm(false), "T4a: FDC RQM ready for READ DATA command byte");
        env.io_outb(0x3F5, b);
    }

    // Wait for FDC IRQ6 after 512-byte DMA2 transfer completes
    {
        int g = 0;
        while (!env.dut.sb_intr && g++ < 60000) env.tick();
    }
    env.check(env.dut.sb_intr != 0, "T4a: FDC IRQ6 asserted after DMA2 sector read");
    uint8_t fdc_vec = env.host_inta();
    env.check(fdc_vec == 0x26u, "T4a: 8259A INTA returned vector 0x26 (IRQ6)");
    env.io_outb(0x20, 0x20); // Master EOI

    uint8_t fdc_res[7] = {};
    for (int i = 0; i < 7; ++i) {
        if (fdc_wait_rqm(true)) fdc_res[i] = env.io_inb(0x3F5);
    }
    bool fdc_dma_ok = true;
    for (int i = 0; i < 512; ++i) {
        if (env.ddr.dram_peek8(0x00080000u + uint32_t(i)) != env.fdd0[i]) fdc_dma_ok = false;
    }
    env.check(fdc_dma_ok && ((fdc_res[0] & 0xC0u) == 0u),
              "T4a: 82077AA FDC + 8237A DMA2 transferred 512B sector 0 into DRAM with exact match");

    // 4b) 8042 ImPS/2 4-Byte Wheel Mouse -> IRQ12 -> PIIX4 8259A INTA
    env.io_outb(0x64, 0xA8); // Enable AUX port
    env.io_outb(0x64, 0x60); env.io_outb(0x60, 0x43); // CCB: translate + IRQ1 + IRQ12 enabled

    auto kbc_aux_cmd = [&](uint8_t b) {
        env.io_outb(0x64, 0xD4);
        env.io_outb(0x60, b);
        for (int i = 0; i < 400; ++i) {
            if (env.io_inb(0x64) & 0x01u) { (void)env.io_inb(0x60); break; }
            env.tick();
        }
        if (env.dut.sb_intr) {
            (void)env.host_inta();
            env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20);
        }
    };
    // IntelliMouse magic rate sequence: 200, 100, 80
    kbc_aux_cmd(0xF3); kbc_aux_cmd(200);
    kbc_aux_cmd(0xF3); kbc_aux_cmd(100);
    kbc_aux_cmd(0xF3); kbc_aux_cmd(80);
    auto kbc_read_obf = [&]() -> uint8_t {
        for (int i = 0; i < 4000; ++i) {
            if (env.io_inb(0x64) & 0x01u) return env.io_inb(0x60);
            for (int t = 0; t < 20; ++t) env.tick();
        }
        return 0;
    };
    // Get Device ID (0xF2) -> expect ACK 0xFA then ID 0x03 (OBF inter-byte holdoff = 24000 pci_ce)
    env.io_outb(0x64, 0xD4); env.io_outb(0x60, 0xF2);
    uint8_t m_ack = kbc_read_obf();
    uint8_t m_id  = kbc_read_obf();
    if (env.dut.sb_intr) { (void)env.host_inta(); env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20); }
    env.check(m_ack == 0xFAu && m_id == 0x03u, "T4b: 8042 ImPS/2 IntelliMouse magic knock returns Device ID 0x03");

    kbc_aux_cmd(0xF4); // Enable mouse data reporting
    // Drain any lingering IRQ before packet injection
    for (int i = 0; i < 50; ++i) env.tick();
    while (env.io_inb(0x64) & 1u) (void)env.io_inb(0x60);
    if (env.dut.sb_intr) { (void)env.host_inta(); env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20); }

    // Inject PS/2 mouse packet: left button=1, dx=+12, dy=-5 (sign bit Y in flags), wheel dz=+3
    env.ps2_mouse_tog ^= 1;
    uint8_t m_flags = 0x29u; // bit0=Lbtn, bit3=1, bit5=Ysign(-)
    env.dut.ps2_mouse     = (uint32_t(env.ps2_mouse_tog) << 24) | (uint32_t(uint8_t(-5)) << 16) | (uint32_t(12u) << 8) | m_flags;
    env.dut.ps2_mouse_ext = 0x0003u; // dz = +3
    for (int i = 0; i < 60000 && !env.dut.sb_intr; ++i) env.tick();

    env.check(env.dut.sb_intr != 0, "T4b: ImPS/2 mouse packet asserted IRQ12");
    uint8_t mouse_vec = env.host_inta();
    env.check(mouse_vec == 0x2Cu, "T4b: 8259A INTA returned vector 0x2C (Slave IRQ12)");
    env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20);

    uint8_t pkt[4] = {};
    for (int b = 0; b < 4; ++b) {
        pkt[b] = kbc_read_obf();
        if (env.dut.sb_intr) { (void)env.host_inta(); env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20); }
    }
    env.check((pkt[0] & 0x09u) == 0x09u && pkt[1] == 12u && int8_t(pkt[2]) == -5 && pkt[3] == 3u,
              "T4b: 8042 delivered all 4 ImPS/2 wheel bytes (btn/dx/dy/dz=+3)");

    // =========================================================================
    // TEST 5: Simultaneous AUD_BOTH (AWE32 + GUS) Synthesis + 48 kHz Resampler
    // =========================================================================
    std::printf("[T5] Simultaneous AUD_BOTH (AWE32 OPL3+EMU8000 + GUS GF1) synthesis & resampler...\n");

    // Start OPL3 2-op sine tone at ~440 Hz on channel 0
    env.opl_w(0x01, 0x20); // Wave select enable
    env.opl_w(0x20, 0x21); env.opl_w(0x23, 0x21); // EGT = 1 (sustaining), Mult = 1
    env.opl_w(0x40, 0x10); env.opl_w(0x43, 0x00); // Carrier max vol
    env.opl_w(0x60, 0xF0); env.opl_w(0x63, 0xF0); // Fast attack
    env.opl_w(0x80, 0x0F); env.opl_w(0x83, 0x0F); // Full sustain
    env.opl_w(0xC0, 0x30);                        // Both L+R enabled
    env.opl_w(0xA0, 0x44); env.opl_w(0xB0, 0x32); // Key-on ~440 Hz

#ifndef PENTIUM_VIDEO_ET6000
    // Start EMU8000 Voice 0 playing sawtooth wave uploaded to EMU RAM (0x200000)
    const uint32_t EMU_BASE = 0x200000u;
    env.emu_w32_d12(1, 22, EMU_BASE); // SMALW
    for (int i = 0; i < 32; ++i) {
        int16_t s = int16_t(18000.0 * (2.0 * double(i) / 32.0 - 1.0));
        env.emu_w16_d1(1, 26, uint16_t(s));
    }
    env.emu_w16_d1(1, 31, 0x0004); // HWCF3 audio output enable
    env.emu_w32_d0(6, 0, (0x80u << 24) | EMU_BASE);
    env.emu_w32_d0(7, 0, (0x00u << 24) | (EMU_BASE + 32u));
    env.emu_w32_d12(0, 0, EMU_BASE);
    env.emu_w32_d0(0, 0, 0x40000000u);
    env.emu_w32_d0(1, 0, 0x40000000u);
    env.emu_w32_d0(2, 0, 0xF000F000u);
    env.emu_w32_d0(3, 0, 0xF000F000u);
    env.emu_w16_d3(0, 0, 0xE000u);
    env.emu_w16_d3(1, 0, 0xF000u);

    // Start GUS GF1 Voice 0 playing 16-bit sine wave uploaded via PIO to GF1 DRAM
    env.gf1_w8(0x4C, 0x00);
    env.gf1_w8(0x4C, 0x07); // Run + DAC enable
    env.io_outb(0x240, 0x09); // Line-out enabled
    env.gf1_w8(0x0E, 0xCD);   // 14 active voices
    for (int i = 0; i < 32; ++i) {
        int16_t s = int16_t(20000.0 * std::sin(2.0 * PI * double(i) / 32.0));
        uint16_t w = uint16_t(s);
        env.gf1_w16(0x43, uint16_t(i * 2));     env.gf1_w8(0x44, 0); env.io_outb(0x347, uint8_t(w & 0xFF));
        env.gf1_w16(0x43, uint16_t(i * 2 + 1)); env.gf1_w8(0x44, 0); env.io_outb(0x347, uint8_t(w >> 8));
    }
    env.io_outb(0x342, 0); // Voice 0
    env.gf1_w16(0x01, 0x0400); // fc = 1.0x
    env.gf1_w16(0x02, 0x0000); env.gf1_w16(0x03, 0x0000);
    env.gf1_w16(0x0A, 0x0000); env.gf1_w16(0x0B, 0x0000);
    env.gf1_w16(0x04, 0x0000); env.gf1_w16(0x05, uint16_t(31u << 9));
    env.gf1_w8(0x0C, 0x07);
    env.gf1_w16(0x09, 0xF000); // Volume
    env.gf1_w8(0x0D, 0x03);    // Vol ramp stopped
    env.gf1_w8(0x00, 0x0C);    // Run 16-bit looped
#else
    // Under PENTIUM_VIDEO_ET6000 (USE_MLAB=1, DOS_ULTIMATE=1), verify SB16 0xE3 LUT ROM,
    // CTL0028 ISA PnP v1.0a LUT ROM, and Intelligent-Mode MPU-401 trk_ram MLAB!
    env.io_outb(0x0226, 0x01u);
    for (int i = 0; i < 80; ++i) env.tick();
    env.io_outb(0x0226, 0x00u);
    (void)env.io_inb(0x022A);
    env.io_outb(0x022C, 0xE3u);
    std::string sb_copy;
    for (int i = 0; i < 48; ++i) {
        int rg = 0;
        while ((env.io_inb(0x022E) & 0x80u) == 0u && rg++ < 300) env.tick();
        uint8_t c = env.io_inb(0x022A);
        if (c == 0u) break;
        sb_copy.push_back(char(c));
    }
    env.check(sb_copy == "COPYRIGHT (C) CREATIVE TECHNOLOGY LTD, 1992.",
              "T5-ET6K: USE_MLAB=1 SB16 DSP 0xE3 LUT ROM returned exact 45B copyright string");

    // CTL0028 ISA PnP isolation & 79-byte resource ROM readback
    env.io_outb(0x0279, 0x00u); env.io_outb(0x0279, 0x00u);
    uint8_t lfsr = 0x6Au;
    for (int i = 0; i < 32; ++i) {
        env.io_outb(0x0279, lfsr);
        lfsr = uint8_t((lfsr >> 1) | (((lfsr ^ (lfsr >> 1)) & 1u) << 7));
    }
    env.io_outb(0x0279, 0x00u); env.io_outb(0x0A79, 0x82u); // RD_DATA = 0x20B
    env.io_outb(0x0279, 0x03u); env.io_outb(0x0A79, 0x00u);
    env.io_outb(0x0279, 0x01u);
    uint64_t pnp_id64 = 0;
    uint8_t  pnp_csum = 0;
    for (int bit = 0; bit < 72; ++bit) {
        uint8_t b0 = env.io_inb(0x020B);
        uint8_t b1 = env.io_inb(0x020B);
        uint8_t bv = (b0 == 0x55u && b1 == 0xAAu) ? 1u : 0u;
        if (bit < 64) { if (bv) pnp_id64 |= (1ULL << bit); }
        else          { if (bv) pnp_csum |= uint8_t(1u << (bit - 64)); }
    }
    env.io_outb(0x0279, 0x06u); env.io_outb(0x0A79, 0x01u);
    env.io_outb(0x0279, 0x04u);
    uint8_t rsum = 0;
    size_t  rlen = 0;
    while (rlen < 128) {
        uint8_t b = env.io_inb(0x020B);
        rsum = uint8_t(rsum + b);
        rlen++;
        if (b == 0x79u) {
            uint8_t cb = env.io_inb(0x020B);
            rsum = uint8_t(rsum + cb);
            rlen++;
            break;
        }
    }
    env.io_outb(0x0279, 0x02u); env.io_outb(0x0A79, 0x02u);
    env.check(uint32_t(pnp_id64 & 0xFFFFFFFFULL) == 0x28008C0Eu && pnp_csum == 0xE6u &&
              rlen == 87u && rsum == 0x00u,
              "T5-ET6K: USE_MLAB=1 CTL0028 ISA PnP isolated (0x28008C0E/0xE6) & verified 87B resource ROM");

    // Intelligent-Mode MPU-401 (0x330) trk_ram MLAB play-track + tempo tick
    {
        auto mpu_poll = [&](int max_cyc = 250000) -> uint8_t {
            for (int i = 0; i < max_cyc; ++i) {
                if ((env.io_inb(0x0331) & 0x80u) == 0u) return env.io_inb(0x0330);
                env.tick();
            }
            return 0xFFu;
        };
        env.io_outb(0x0331, 0xFFu); (void)mpu_poll();
        env.io_outb(0x0331, 0xC8u); (void)mpu_poll(); // 192 PPQN
        env.io_outb(0x0331, 0xE0u); (void)mpu_poll(); env.io_outb(0x0330, 250u); // 250 BPM
        env.io_outb(0x0331, 0xECu); (void)mpu_poll(); env.io_outb(0x0330, 0x01u); // Track 0 active
        env.io_outb(0x0331, 0x0Au); // Start Play
        uint8_t mpu_ack = mpu_poll();
        uint8_t mpu_f0a = mpu_poll();
        env.io_outb(0x0330, 0x01u); // 1 tick delay stored in trk_ram MLAB
        env.io_outb(0x0330, 0x90u); env.io_outb(0x0330, 0x3Cu); env.io_outb(0x0330, 0x7Fu);
        uint8_t mpu_f0b = mpu_poll(300000);
        env.io_outb(0x0330, 0x00u); env.io_outb(0x0330, 0xFCu);
        uint8_t mpu_end = mpu_poll();
        env.check(mpu_ack == 0xFEu && mpu_f0a == 0xF0u && mpu_f0b == 0xF0u && mpu_end == 0xFCu,
                  "T5-ET6K: Intelligent-Mode MPU-401 (0x330) trk_ram MLAB sequenced Track 0 across tempo ticks");
    }
#endif

    // Capture ~100 audio frames (~180k CPU cycles)
    env.cap_audio = true;
    for (int i = 0; i < 180000; ++i) env.tick();
    env.cap_audio = false;

    int32_t peak44_l = 0, peak44_r = 0;
    for (size_t i = 0; i < env.pcm44_l.size(); ++i) {
        peak44_l = std::max(peak44_l, std::abs(env.pcm44_l[i]));
        peak44_r = std::max(peak44_r, std::abs(env.pcm44_r[i]));
    }
    int32_t peak48_l = 0, peak48_r = 0;
    for (size_t i = 0; i < env.aud48_l.size(); ++i) {
        peak48_l = std::max(peak48_l, std::abs(int32_t(env.aud48_l[i])));
        peak48_r = std::max(peak48_r, std::abs(int32_t(env.aud48_r[i])));
    }
    env.check(env.pcm44_l.size() >= 60 && peak44_l > 50000 && peak44_r > 50000,
              "T5a: Simultaneous AUD_BOTH (AWE32+GUS) produced non-zero 44.1 kHz stereo pcm_out");
    env.check(peak48_l > 200 && peak48_r > 200,
              "T5b: audio_out_resampler crossed 44.1 kHz -> 24.576 MHz 48 kHz AUDIO_L/R cleanly");

    // =========================================================================
    // TEST 6: RTL8029AS TX/RX + 0x1FF0_0000 "PPCETH01" Mailbox + INTB# -> PIRQB#
    // =========================================================================
    std::printf("[T6] RTL8029AS TX/RX + 0x1FF0_0000 PPCETH01 mailbox + INTB#->PIRQB#->8259A...\n");

    // 6a) Verify DDR3 mailbox header initialization at 0x1FF0_0000 (DDR3_ENET_BASE)
    env.check(env.ddr.peek64(DDR3_ENET_BASE + 0) == ENET_MAGIC,
              "T6a: 0x1FF0_0000 word 0 == PPCETH01 magic (0x3130485445435050)");
    env.check(env.ddr.peek64(DDR3_ENET_BASE + 1) >= 1ULL,
              "T6a: 0x1FF0_0008 word 1 GEN >= 1");
    env.check(env.ddr.peek64(DDR3_ENET_BASE + 2) == 0ULL && env.ddr.peek64(DDR3_ENET_BASE + 5) == 0ULL,
              "T6a: TX_WPTR & RX_RPTR initialized to 0");
    env.check((env.ddr.peek64(DDR3_ENET_BASE + 6) >> 63) == 0ULL,
              "T6a: GUEST_MAC valid bit stays 0 before HOST_PMAC / hps_rtc arrives");

    // 6b) Populate HOST_PMAC (word 7) from simulated ARM HPS and verify NIC polls, adopts MAC, & syncs GUEST_MAC
    const uint8_t host_mac[6] = {0x02, 0x50, 0x35, 0x43, 0xAA, 0xBB};
    uint64_t pmac_word = (1ULL << 63) | (1ULL << 62);
    for (int i = 0; i < 6; ++i) pmac_word |= (uint64_t(host_mac[i]) << (i * 8));
    env.ddr.poke64(DDR3_ENET_BASE + 7, pmac_word);
    for (int i = 0; i < 600; ++i) env.tick(); // allow periodic poll + MB_WR_GMAC

    env.nic_w8(0x00, 0x61); // Page 1, STOP
    bool par_ok = true;
    for (int i = 0; i < 6; ++i) {
        if (env.nic_r8(uint8_t(1 + i)) != host_mac[i]) par_ok = false;
    }
    env.check(par_ok, "T6b: RTL8029AS polled HOST_PMAC & updated PAR0..5");
    {
        uint64_t gmac_w = env.ddr.peek64(DDR3_ENET_BASE + 6);
        bool gmac_ok = ((gmac_w >> 63) == 1ULL);
        for (int i = 0; i < 6; ++i) {
            if (uint8_t((gmac_w >> (i * 8)) & 0xFFu) != host_mac[i]) gmac_ok = false;
        }
        env.check(gmac_ok, "T6b-gmac: MB_POLL_PMAC automatically published valid GUEST_MAC to 0x1FF0_0030");
    }

    // Verify RTL8029AS Chip IDs (Page 0 'P','C' + Page 3 0x29,0x08) and 93C46 serial EEPROM bit-bang
    {
        env.nic_w8(0x00, 0x21); // Page 0
        bool id0_ok = (env.nic_r8(0x0A) == 0x50u && env.nic_r8(0x0B) == 0x43u);
        env.nic_w8(0x00, 0xE1); // Page 3
        bool id3_ok = (env.nic_r8(0x0E) == 0x29u && env.nic_r8(0x0F) == 0x08u);
        auto ee_read16 = [&](uint8_t word_addr) -> uint16_t {
            env.nic_w8(0x01, 0x80u); // EEM=10, CS=0
            env.nic_w8(0x01, 0x88u); // EEM=10, CS=1, SK=0
            uint16_t cmd = uint16_t((0x6u << 6) | (word_addr & 0x3Fu)); // SB=1, OP=10, A5..A0
            for (int b = 8; b >= 0; --b) {
                uint8_t di = ((cmd >> b) & 1u) ? 0x02u : 0x00u;
                env.nic_w8(0x01, uint8_t(0x88u | di));
                env.nic_w8(0x01, uint8_t(0x8Cu | di)); // rising SK
                env.nic_w8(0x01, uint8_t(0x88u | di));
            }
            uint16_t val = 0;
            for (int b = 15; b >= 0; --b) {
                env.nic_w8(0x01, 0x8Cu); // rising SK shifts D[b] onto EEDO
                if (env.nic_r8(0x01) & 0x01u) val |= uint16_t(1u << b);
                env.nic_w8(0x01, 0x88u);
            }
            env.nic_w8(0x01, 0x00u); // EEM=00
            return val;
        };
        uint16_t ee1 = ee_read16(1), ee2 = ee_read16(2), ee3 = ee_read16(3);
        uint16_t ee4 = ee_read16(4), ee5 = ee_read16(5);
        bool ee_ok = (ee1 == (uint16_t(host_mac[0]) | (uint16_t(host_mac[1]) << 8))) &&
                     (ee2 == (uint16_t(host_mac[2]) | (uint16_t(host_mac[3]) << 8))) &&
                     (ee3 == (uint16_t(host_mac[4]) | (uint16_t(host_mac[5]) << 8))) &&
                     (ee4 == 0x10ECu) && (ee5 == 0x8029u);
        env.nic_w8(0x00, 0x21); // Back to Page 0
        env.check(id0_ok && id3_ok && ee_ok,
                  "T6b-9346: RTL8029AS ID0/1 ('P','C'), ASID (0x29,0x08), & 93C46 EEPROM MAC/VID:DID verified");
    }

    // Verify stopped-NIC DDR3 poll backoff (~1.6 ms = 65,535 pci_ce cycles once pmac_ready_q==1 && cr_stp_q==1)
    {
        for (int i = 0; i < 800; ++i) env.tick(); // allow 1 stopped poll cycle to arm 65535 backoff
        uint64_t nic_beats_before = env.arb_nic_seen;
        for (int i = 0; i < 8000; ++i) env.tick(); // 8,000 CPU cycles = 4,000 pci_ce cycles
        uint64_t nic_beats_stopped = env.arb_nic_seen - nic_beats_before;
        env.check(nic_beats_stopped == 0ULL,
                  "T6b-backoff: Stopped NIC after HOST_PMAC sync issued 0 DDR3 poll reads over 8,000 idle CPU cycles");
    }

    // Verify NE2000 PROM RDMA read (0x0000..0x001F) reflects host_mac + 0x57 signature
    env.nic_w8(0x00, 0x21); // Page 0, STOP
    env.nic_w8(0x0E, 0x49); // DCR: WTS=1 (16-bit), LS=1
    env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x00); // RSAR = 0x0000
    env.nic_w8(0x0A, 32);   env.nic_w8(0x0B, 0);    // RBCR = 32
    env.nic_w8(0x00, 0x0A); // Start + Remote Read
    uint8_t prom_buf[32];
    for (int i = 0; i < 16; ++i) {
        uint16_t w = env.nic_r16(0x10);
        prom_buf[i * 2] = uint8_t(w & 0xFF); prom_buf[i * 2 + 1] = uint8_t(w >> 8);
    }
    env.check(prom_buf[0] == host_mac[0] && prom_buf[1] == host_mac[0] &&
              prom_buf[10] == host_mac[5] && prom_buf[28] == 0x57u && prom_buf[30] == 0x57u,
              "T6b: NE2000 PROM 16-bit RDMA read returns doubled HOST_PMAC + 0x57 signature");

    // Verify DP8390/RTL8029AS DCR.WTS=1 8-bit PIO RDMA steps RSAR/RBCR by 2 (16 x IN AL -> 6 MAC bytes + RDC)
    env.nic_w8(0x00, 0x21); // Page 0, STOP
    env.nic_w8(0x07, 0x7F); // Clear ISR
    env.nic_w8(0x0E, 0x49); // DCR: WTS=1 (16-bit), LS=1
    env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x00); // RSAR = 0x0000
    env.nic_w8(0x0A, 32);   env.nic_w8(0x0B, 0);    // RBCR = 32
    env.nic_w8(0x00, 0x0A); // Start + Remote Read
    uint8_t prom8[16];
    for (int i = 0; i < 16; ++i) prom8[i] = env.nic_r8(0x10);
    env.check(prom8[0] == host_mac[0] && prom8[1] == host_mac[1] && prom8[2] == host_mac[2] &&
              prom8[3] == host_mac[3] && prom8[4] == host_mac[4] && prom8[5] == host_mac[5] &&
              prom8[14] == 0x57u && prom8[15] == 0x57u && ((env.nic_r8(0x07) & 0x40u) != 0),
              "T6b: NE2000 PROM 8-bit RDMA w/ DCR.WTS=1 steps by 2 (undoubled MAC + 0x5757 + ISR.RDC)");

    // Verify unmapped SRAM ranges (0x0400 and 0x8000) return 0xFFFFFFFF instead of aliasing 0x4000..0x7FFF
    {
        env.nic_w8(0x00, 0x21);
        env.nic_w8(0x0E, 0x49);
        env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x40); // RSAR = 0x4000
        env.nic_w8(0x0A, 4);    env.nic_w8(0x0B, 0);
        env.nic_w8(0x00, 0x12); // Remote Write 0x00FF55AA to 0x4000
        env.nic_w32(0x10, 0x00FF55AAu);
        env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x80); // RSAR = 0x8000 (unmapped above 16 KB!)
        env.nic_w8(0x0A, 4);    env.nic_w8(0x0B, 0);
        env.nic_w8(0x00, 0x12); // Ignored write to 0x8000
        env.nic_w32(0x10, 0x00FF55AAu);
        env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x40);
        env.nic_w8(0x0A, 4);    env.nic_w8(0x0B, 0);
        env.nic_w8(0x00, 0x0A);
        uint32_t r4000 = env.nic_r32(0x10);
        env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x80);
        env.nic_w8(0x0A, 4);    env.nic_w8(0x0B, 0);
        env.nic_w8(0x00, 0x0A);
        uint32_t r8000 = env.nic_r32(0x10);
        env.nic_w8(0x07, 0x7Fu);
        env.check(r4000 == 0x00FF55AAu && r8000 == 0xFFFFFFFFu,
                  "T6b-ramtest: 16 KB SRAM maps strictly at 0x4000..0x7FFF (0x8000 returns 0xFFFFFFFF for Win95 RTL8029.SYS)");
    }

    // 6c) Route PIIX4 PIRQD# (00:01.0 reg 0x63) -> IRQ10 (level-triggered in ELCR2 0x4D1 bit 2)
    env.pci_cfg_wr8(1, 0, 0x63, 0x0Au); // PIRQD# -> IRQ10
    env.io_outb(0x4D1, 0x04u);          // IRQ10 level-triggered

    // Configure RTL8029AS ring (PSTART=0x46, PSTOP=0x80, BNRY=0x46, CURR=0x47), IMR=PRX|PTX
    env.nic_w8(0x00, 0x21); // Page 0, STOP
    env.nic_w8(0x0E, 0x49); // DCR: WTS=1, LS=1
    env.nic_w8(0x0A, 0x00); env.nic_w8(0x0B, 0x00);
    env.nic_w8(0x0C, 0x0C); // RCR: AB | AM (accept unicast + broadcast + hashed multicast)
    env.nic_w8(0x0D, 0x00); // TCR: Normal TX
    env.nic_w8(0x01, 0x46); // PSTART
    env.nic_w8(0x02, 0x80); // PSTOP
    env.nic_w8(0x03, 0x46); // BNRY
    env.nic_w8(0x07, 0x7F); // Clear ISR
    env.nic_w8(0x0F, 0x03); // IMR: PRX | PTX
    env.nic_w8(0x00, 0x61); // Page 1
    env.nic_w8(0x07, 0x47); // CURR = 0x47
    // Program MAR bit for test multicast MAC 01:00:5E:00:00:FB
    const uint8_t mc_ok[6]  = {0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB};
    const uint8_t mc_bad[6] = {0x01, 0x00, 0x5E, 0x11, 0x22, 0x33};
    uint8_t h_ok = dp8390_mcast_hash(mc_ok);
    for (int i = 0; i < 8; ++i) env.nic_w8(uint8_t(8 + i), 0x00);
    env.nic_w8(uint8_t(8 + (h_ok >> 3)), uint8_t(1u << (h_ok & 7)));
    env.nic_w8(0x00, 0x22); // Page 0, START

    // 6d) TX Packet (64 bytes) via 32-bit Remote DMA write -> TPSR=0x40 -> DDR3 TX slot 0
    uint8_t tx_frame[64];
    for (int i = 0; i < 6; ++i) tx_frame[i] = 0xFF;
    for (int i = 0; i < 6; ++i) tx_frame[6 + i] = host_mac[i];
    tx_frame[12] = 0x08; tx_frame[13] = 0x06; // ARP
    for (int i = 14; i < 64; ++i) tx_frame[i] = uint8_t(0xA0 + i);

    env.nic_w8(0x07, 0x40); // Clear RDC
    env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x40); // RSAR = 0x4000
    env.nic_w8(0x0A, 64);   env.nic_w8(0x0B, 0);    // RBCR = 64
    env.nic_w8(0x00, 0x12); // Remote Write + STA
    for (int i = 0; i < 64; i += 4) {
        uint32_t dw = uint32_t(tx_frame[i]) | (uint32_t(tx_frame[i + 1]) << 8) |
                      (uint32_t(tx_frame[i + 2]) << 16) | (uint32_t(tx_frame[i + 3]) << 24);
        env.nic_w32(0x10, dw);
    }
    env.check((env.nic_r8(0x07) & 0x40u) != 0, "T6c: Remote DMA Write set ISR.RDC");
    env.nic_w8(0x07, 0x40);

    env.nic_w8(0x04, 0x40); // TPSR = 0x40
    env.nic_w8(0x05, 64);   env.nic_w8(0x06, 0); // TBCR = 64
    env.nic_w8(0x00, 0x26); // CR: STA | TXP

    for (int i = 0; i < 4000 && !env.dut.sb_intr; ++i) env.tick();
    env.check(env.dut.sb_intr != 0, "T6c: RTL8029AS TX asserted INTB# -> PIRQB# -> 8259A IRQ10");
    uint8_t nic_tx_vec = env.host_inta();
    env.check(nic_tx_vec == 0x2Au, "T6c: 8259A INTA returned vector 0x2A (IRQ10) on NIC TX");
    uint8_t isr_tx = env.nic_r8(0x07);
    env.check((isr_tx & 0x02u) != 0, "T6c: RTL8029AS ISR.PTX set after TX");
    env.nic_w8(0x07, 0x02); // Clear PTX
    env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20);

    // Inspect DDR3 TX slot 0 at DDR3_ENET_BASE + 0x200 (+0x1000 bytes)
    env.check(env.ddr.peek64(DDR3_ENET_BASE + 2) == 1ULL, "T6c: DDR3 TX_WPTR advanced to 1");
    env.check(env.ddr.peek64(DDR3_ENET_BASE + 0x200) == 64ULL, "T6c: DDR3 TX slot 0 length == 64");
    bool tx_bytes_ok = true;
    for (int i = 0; i < 64; ++i) {
        uint64_t w = env.ddr.peek64(DDR3_ENET_BASE + 0x201 + uint32_t(i >> 3));
        uint8_t  b = uint8_t((w >> ((i & 7) * 8)) & 0xFFu);
        if (b != tx_frame[i]) tx_bytes_ok = false;
    }
    env.check(tx_bytes_ok, "T6c: DDR3 TX slot 0 payload matches all 64 transmitted bytes");

    // 6e) C++ Simulated ARM RX Slot Injection -> RTL8029AS Ring Deposit + INTB# -> PIRQB# -> 8259A
    uint8_t rx_frame[72];
    for (int i = 0; i < 6; ++i) rx_frame[i] = host_mac[i]; // Unicast to guest MAC
    for (int i = 0; i < 6; ++i) rx_frame[6 + i] = uint8_t(0x10 + i);
    rx_frame[12] = 0x08; rx_frame[13] = 0x00; // IPv4
    for (int i = 14; i < 72; ++i) rx_frame[i] = uint8_t(0x55 ^ i);

    const uint32_t rx_slot0 = DDR3_ENET_BASE + 0x0A00u; // +0x5000 bytes
    env.ddr.poke64(rx_slot0, 72ULL);
    for (int w = 0; w < 9; ++w) {
        uint64_t q = 0;
        for (int b = 0; b < 8; ++b) q |= (uint64_t(rx_frame[w * 8 + b]) << (b * 8));
        env.ddr.poke64(rx_slot0 + 1u + uint32_t(w), q);
    }
    env.ddr.poke64(DDR3_ENET_BASE + 4, 1ULL); // ARM advances RX_WPTR = 1

    for (int i = 0; i < 6000 && !env.dut.sb_intr; ++i) env.tick();
    env.check(env.dut.sb_intr != 0, "T6d: ARM RX slot injection fired RTL8029AS INTB# -> PIRQB# -> 8259A IRQ10");
    uint8_t nic_rx_vec = env.host_inta();
    env.check(nic_rx_vec == 0x2Au, "T6d: 8259A INTA returned vector 0x2A (IRQ10) on NIC RX");
    env.check((env.nic_r8(0x07) & 0x01u) != 0, "T6d: RTL8029AS ISR.PRX set on RX");
    env.nic_w8(0x07, 0x01); // Clear PRX
    env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20);

    env.check(env.ddr.peek64(DDR3_ENET_BASE + 5) == 1ULL, "T6d: FPGA updated DDR3 RX_RPTR = 1");
    env.nic_w8(0x00, 0x62); // Page 1
    env.check(env.nic_r8(0x07) == 0x48u, "T6d: DP8390 CURR advanced 0x47 -> 0x48");
    env.nic_w8(0x00, 0x22); // Page 0

    // Remote-DMA read 4-byte DP8390 header + 72-byte frame from page 0x47 (0x4700)
    env.nic_w8(0x08, 0x00); env.nic_w8(0x09, 0x47);
    env.nic_w8(0x0A, 76);   env.nic_w8(0x0B, 0);
    env.nic_w8(0x00, 0x0A); // Remote Read + STA
    uint8_t rx_rd[76];
    for (int i = 0; i < 76; i += 4) {
        uint32_t dw = env.nic_r32(0x10);
        rx_rd[i + 0] = uint8_t(dw);       rx_rd[i + 1] = uint8_t(dw >> 8);
        rx_rd[i + 2] = uint8_t(dw >> 16); rx_rd[i + 3] = uint8_t(dw >> 24);
    }
    bool rx_hdr_ok = (rx_rd[0] == 0x01u && rx_rd[1] == 0x48u && rx_rd[2] == 72u && rx_rd[3] == 0u);
    bool rx_pay_ok = true;
    for (int i = 0; i < 72; ++i) if (rx_rd[4 + i] != rx_frame[i]) rx_pay_ok = false;
    env.check(rx_hdr_ok && rx_pay_ok,
              "T6d: DP8390 ring header {RSR=0x01, next=0x48, len=72} & all 72 RX bytes match");
    env.nic_w8(0x03, 0x47); // Advance BNRY

    // 6f) Multicast CRC-32 MAR0..7 Filter Test (slot 1 = matching MC, slot 2 = non-matching MC)
    auto inject_rx_slot = [&](int slot, const uint8_t dst[6], uint8_t tag) {
        uint32_t base = DDR3_ENET_BASE + 0x0A00u + uint32_t(slot) * 256u;
        uint8_t frm[64] = {};
        for (int i = 0; i < 6; ++i) frm[i] = dst[i];
        for (int i = 6; i < 64; ++i) frm[i] = uint8_t(tag + i);
        env.ddr.poke64(base, 64ULL);
        for (int w = 0; w < 8; ++w) {
            uint64_t q = 0;
            for (int b = 0; b < 8; ++b) q |= (uint64_t(frm[w * 8 + b]) << (b * 8));
            env.ddr.poke64(base + 1u + uint32_t(w), q);
        }
    };
    inject_rx_slot(1, mc_ok,  0x30);
    inject_rx_slot(2, mc_bad, 0x70);
    env.ddr.poke64(DDR3_ENET_BASE + 4, 3ULL); // RX_WPTR = 3
    for (int i = 0; i < 8000 && env.ddr.peek64(DDR3_ENET_BASE + 5) < 3ULL; ++i) env.tick();

    env.check(env.ddr.peek64(DDR3_ENET_BASE + 5) == 3ULL, "T6e: NIC consumed both multicast RX slots");
    env.nic_w8(0x00, 0x62);
    uint8_t curr_after_mc = env.nic_r8(0x07);
    env.nic_w8(0x00, 0x22);
    env.check(curr_after_mc == 0x49u, "T6e: IEEE 802.3 CRC-32 MAR filter accepted mc_ok & dropped mc_bad (CURR=0x49)");
    if (env.dut.sb_intr) {
        (void)env.host_inta();
        env.nic_w8(0x07, 0x7F);
        env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20);
    }

    // 6f-mtu) Full-MTU 1514-byte frame + 4-byte FCS = 1518-byte DDR3 RX slot test (6 pages: 0x49 -> 0x4F)
    {
        uint32_t mtu_slot = DDR3_ENET_BASE + 0x0A00u + 3u * 256u;
        uint8_t mtu_frm[1520] = {};
        for (int i = 0; i < 6; ++i) mtu_frm[i] = host_mac[i];
        for (int i = 6; i < 1518; ++i) mtu_frm[i] = uint8_t((i * 7 + 0x29) & 0xFF);
        env.ddr.poke64(mtu_slot, 1518ULL);
        for (int w = 0; w < 190; ++w) {
            uint64_t q = 0;
            for (int b = 0; b < 8; ++b) q |= (uint64_t(mtu_frm[w * 8 + b]) << (b * 8));
            env.ddr.poke64(mtu_slot + 1u + uint32_t(w), q);
        }
        env.ddr.poke64(DDR3_ENET_BASE + 4, 4ULL); // RX_WPTR = 4
        for (int i = 0; i < 20000 && !env.dut.sb_intr; ++i) env.tick();
        if (env.dut.sb_intr) {
            (void)env.host_inta();
            env.nic_w8(0x07, 0x7Fu);
            env.io_outb(0xA0, 0x20u); env.io_outb(0x20, 0x20u);
        }
        env.nic_w8(0x08, 0x00u); env.nic_w8(0x09, 0x49u); // Page 0x49
        env.nic_w8(0x0A, uint8_t(1522u & 0xFFu)); env.nic_w8(0x0B, uint8_t(1522u >> 8));
        env.nic_w8(0x00, 0x0Au);
        uint8_t mtu_rd[1524] = {};
        for (int i = 0; i < 1524; i += 4) {
            uint32_t dw = env.nic_r32(0x10);
            mtu_rd[i + 0] = uint8_t(dw);       mtu_rd[i + 1] = uint8_t(dw >> 8);
            mtu_rd[i + 2] = uint8_t(dw >> 16); mtu_rd[i + 3] = uint8_t(dw >> 24);
        }
        uint16_t mtu_hdr_len = uint16_t(mtu_rd[2]) | (uint16_t(mtu_rd[3]) << 8);
        bool mtu_ok = (mtu_rd[0] == 0x01u && mtu_rd[1] == 0x4Fu && mtu_hdr_len == 1518u);
        for (int i = 0; i < 1518; ++i) if (mtu_rd[4 + i] != mtu_frm[i]) mtu_ok = false;
        env.nic_w8(0x03, 0x4Eu); // Advance BNRY
        env.check(mtu_ok,
                  "T6e-mtu: Full-MTU 1514B+4B FCS RX wrote DP8390 count=1518 (1518-4=1514<=1514), next=0x4F, & intact payload");
    }

    // 6g) Internal NIC Loopback Test (TCR[2:1] = 01)
    env.nic_w8(0x0D, 0x02); // TCR: internal loopback
    env.nic_w8(0x04, 0x40); // TPSR = 0x40 (broadcast ARP frame still in pkt_ram)
    env.nic_w8(0x05, 64); env.nic_w8(0x06, 0);
    env.nic_w8(0x07, 0x7F);
    env.nic_w8(0x00, 0x26); // STA | TXP
    for (int i = 0; i < 4000 && ((env.nic_r8(0x07) & 0x03u) != 0x03u); ++i) env.tick();
    env.check((env.nic_r8(0x07) & 0x03u) == 0x03u, "T6f: RTL8029AS TCR internal loopback sets both PTX & PRX");
    env.nic_w8(0x07, 0x7Fu);
    if (env.dut.sb_intr) { (void)env.host_inta(); env.io_outb(0xA0, 0x20); env.io_outb(0x20, 0x20); }

    // 6h) Award TX97-X PIRQRC table (PIRQA#=0x80, PIRQC#=0x0B -> IRQ11, PIRQD#=0x0A -> IRQ10) live NIC IRQ test
    {
        uint8_t old_a1 = env.io_inb(0xA1);
        env.pci_cfg_wr8(1, 0, 0x60, 0x80u); // PIRQA# disabled (triggers tx97_pirq_swizzle with PIRQC# enabled)
        env.pci_cfg_wr8(1, 0, 0x61, 0x80u);
        env.pci_cfg_wr8(1, 0, 0x62, 0x0Bu); // PIRQC# -> IRQ11 for 00:0B.0 INTB#
        env.pci_cfg_wr8(1, 0, 0x63, 0x0Au); // PIRQD# -> IRQ10 for 00:09.0 INTA#
        env.io_outb(0x4D1, 0x0Cu);          // IRQ10 & IRQ11 level-triggered
        env.io_outb(0xA1, uint8_t(old_a1 & ~(1u << 3))); // Unmask Slave IRQ11

        env.nic_w8(0x04, 0x40);
        env.nic_w8(0x05, 64); env.nic_w8(0x06, 0);
        env.nic_w8(0x07, 0x7Fu);
        env.nic_w8(0x00, 0x26); // STA | TXP (internal loopback still active)
        for (int i = 0; i < 4000 && !env.dut.sb_intr; ++i) env.tick();
        uint8_t award_vec = env.dut.sb_intr ? env.host_inta() : 0u;
        env.nic_w8(0x07, 0x7Fu);
        env.io_outb(0xA0, 0x20u); env.io_outb(0x20, 0x20u);
        env.pci_cfg_wr8(1, 0, 0x62, 0x80u);
        env.io_outb(0x4D1, 0x04u);
        env.io_outb(0xA1, old_a1);
        env.check(award_vec == 0x2Bu,
                  "T6g: Award TX97-X PIRQRC (PIRQC#=0x0B) routed live RTL8029AS INTB# to 8259A IRQ 11 (0x2B)");
    }

    // =========================================================================
    // TEST 7: OSD-Selectable Legacy ISA 0x300 NE2000 Alias (cfg_isa_ne2k)
    // =========================================================================
    std::printf("[T7] OSD-selectable legacy ISA 0x300 NE2000 alias (8/16-bit even/odd lanes, TX/RX, IRQ 10/9/3)...\n");

    // 7a) When cfg_isa_ne2k == 0 (Off), 0x300..0x31F must return 0xFF open-bus
    env.check(env.io_inb(0x0300) == 0xFFu && env.io_inb(0x030A) == 0xFFu,
              "T7a: cfg_isa_ne2k=0 leaves ISA 0x300..0x31F unclaimed (0xFF)");

    // Disable PCI BAR0 IO_EN & PIIX4 PIRQD# routing so ONLY ISA 0x300 + ISA IRQ lines can respond
    env.pci_cfg_wr32(11, 0, 0x04, 0x00000000u); // Disable PCI IO_EN
    env.pci_cfg_wr8(1, 0, 0x63, 0x80u);         // Disable PIRQD#
    env.io_outb(0x04D0, 0x00u);
    env.io_outb(0x04D1, 0x00u);                 // Edge-triggered ISA IRQs
    env.dut.cfg_isa_ne2k = 1;                   // Enable ISA 0x300 on IRQ 10
    for (int i = 0; i < 12; ++i) env.tick();

    env.check(env.nic_r8(0x0A) == 0xFFu, "T7a: PCI BAR0 disabled (IO_EN=0 -> 0xFF)");
    env.io_outb(0x0300, 0x21u); // Page 0, STOP via ISA 0x300
    env.check(env.io_inb(0x030A) == 0x50u && env.io_inb(0x030B) == 0x43u,
              "T7a: ISA 0x300..0x30F responds with RTL8029AS/NE2000 registers ('P','C')");

    // 7b) ISA NE2000 Reset port (0x318..0x31F) & PROM 0x57 signature across even/odd/upper 8-bit & 16-bit lanes
    uint8_t isa_rst_v = env.io_inb(0x031F);
    env.io_outb(0x0318, isa_rst_v);
    env.check((env.io_inb(0x0307) & 0x80u) != 0u, "T7b: ISA 0x31F/0x318 reset pulse sets ISR.RST");
    env.io_outb(0x0307, 0xFFu);

    // Wait for HOST_PMAC re-adoption after soft reset, then read 32-byte PROM via mixed even/odd/upper 16-bit lanes!
    for (int i = 0; i < 600; ++i) env.tick();
    env.io_outb(0x030E, 0x49u); // DCR: WTS=1 (16-bit), LS=1
    env.io_outb(0x0308, 0x00u); env.io_outb(0x0309, 0x00u); // RSAR = 0x0000
    env.io_outb(0x030A, 32u);   env.io_outb(0x030B, 0x00u); // RBCR = 32
    env.io_outb(0x0300, 0x0Au); // STA | Remote Read
    uint8_t isa_prom[32];
    for (int i = 0; i < 16; ++i) {
        // Rotate across 0x310 (be=0011), 0x311 (be=0110 odd!), 0x312 (be=1100 upper!), 0x314 (be=0011 hi)
        static const uint16_t rdma_ports[4] = {0x0310u, 0x0311u, 0x0312u, 0x0314u};
        uint16_t w = env.io_inw(rdma_ports[i & 3]);
        isa_prom[i * 2]     = uint8_t(w & 0xFFu);
        isa_prom[i * 2 + 1] = uint8_t(w >> 8);
    }
    env.check(isa_prom[0] == host_mac[0] && isa_prom[1] == host_mac[0] &&
              isa_prom[2] == host_mac[1] && isa_prom[10] == host_mac[5] &&
              isa_prom[28] == 0x57u && isa_prom[30] == 0x57u,
              "T7b: ISA 16-bit PIO RDMA across 0x310/0x311(odd)/0x312(upper)/0x314 returns PROM MAC + 0x57");

    // Also verify 8-bit ISA PIO RDMA across all 4 byte lanes 0x310..0x313 in both WTS=0 and WTS=1 modes
    env.io_outb(0x0300, 0x21u);
    env.io_outb(0x030E, 0x48u); // DCR: WTS=0 (8-bit, steps RSAR by 1 across 32B doubled PROM), LS=1
    env.io_outb(0x0308, 0x00u); env.io_outb(0x0309, 0x00u);
    env.io_outb(0x030A, 32u);   env.io_outb(0x030B, 0x00u);
    env.io_outb(0x0300, 0x0Au);
    uint8_t isa_prom8_w0[32];
    for (int i = 0; i < 32; ++i) isa_prom8_w0[i] = env.io_inb(uint16_t(0x0310u + (i & 3)));
    env.io_outb(0x0300, 0x21u);
    env.io_outb(0x0307, 0x7Fu);
    env.io_outb(0x030E, 0x49u); // DCR: WTS=1 (16-bit, 8-bit PIO steps RSAR by 2 -> undoubled MAC), LS=1
    env.io_outb(0x0308, 0x00u); env.io_outb(0x0309, 0x00u);
    env.io_outb(0x030A, 32u);   env.io_outb(0x030B, 0x00u);
    env.io_outb(0x0300, 0x0Au);
    uint8_t isa_prom8_w1[16];
    for (int i = 0; i < 16; ++i) isa_prom8_w1[i] = env.io_inb(uint16_t(0x0310u + (i & 3)));
    env.check(isa_prom8_w0[0] == host_mac[0] && isa_prom8_w0[1] == host_mac[0] &&
              isa_prom8_w0[10] == host_mac[5] && isa_prom8_w0[28] == 0x57u && isa_prom8_w0[31] == 0x57u &&
              isa_prom8_w1[0] == host_mac[0] && isa_prom8_w1[5] == host_mac[5] &&
              isa_prom8_w1[14] == 0x57u && isa_prom8_w1[15] == 0x57u && ((env.io_inb(0x0307) & 0x40u) != 0u),
              "T7b: ISA 8-bit PIO RDMA (WTS=0 & WTS=1) across 0x310..0x313 returns exact PROM bytes + 0x5757");

    // 7c) Configure ISA NE2000 ring, upload 64B TX frame via mixed even/odd/upper 16-bit PIO writes, & verify ISA IRQ 10
    env.io_outb(0x0300, 0x21u);
    env.io_outb(0x030E, 0x49u); // WTS=1, LS=1
    env.io_outb(0x030C, 0x0Cu); // RCR: AB | AM
    env.io_outb(0x030D, 0x00u); // TCR: Normal
    env.io_outb(0x0301, 0x46u); // PSTART
    env.io_outb(0x0302, 0x80u); // PSTOP
    env.io_outb(0x0303, 0x46u); // BNRY
    env.io_outb(0x0307, 0x7Fu); // Clear ISR
    env.io_outb(0x030F, 0x03u); // IMR: PRX | PTX
    env.io_outb(0x0300, 0x61u); // Page 1
    env.io_outb(0x0307, 0x47u); // CURR = 0x47
    env.io_outb(0x0300, 0x22u); // Page 0, STA

    uint8_t isa_tx[64];
    for (int i = 0; i < 6; ++i) isa_tx[i] = 0xFFu;
    for (int i = 0; i < 6; ++i) isa_tx[6 + i] = host_mac[i];
    isa_tx[12] = 0x08u; isa_tx[13] = 0x00u;
    for (int i = 14; i < 64; ++i) isa_tx[i] = uint8_t(0xC0u ^ i);

    uint64_t prev_tx_wptr = env.ddr.peek64(DDR3_ENET_BASE + 2);
    env.io_outb(0x0308, 0x00u); env.io_outb(0x0309, 0x40u); // RSAR = 0x4000
    env.io_outb(0x030A, 64u);   env.io_outb(0x030B, 0x00u); // RBCR = 64
    env.io_outb(0x0300, 0x12u); // Remote Write + STA
    for (int i = 0; i < 64; i += 2) {
        static const uint16_t wr_ports[3] = {0x0310u, 0x0311u, 0x0312u};
        uint16_t w = uint16_t(isa_tx[i]) | (uint16_t(isa_tx[i + 1]) << 8);
        env.io_outw(wr_ports[(i >> 1) % 3], w);
    }
    env.io_outb(0x0307, 0x40u); // Clear RDC
    env.io_outb(0x0304, 0x40u); // TPSR = 0x40
    env.io_outb(0x0305, 64u);   env.io_outb(0x0306, 0x00u);
    env.io_outb(0x0300, 0x26u); // STA | TXP

    for (int i = 0; i < 4000 && !env.dut.sb_intr; ++i) env.tick();
    env.check(env.dut.sb_intr != 0, "T7c: ISA NE2000 TX asserted ISA IRQ 10 (with PCI INTB#/PIRQD# disabled)");
    uint8_t isa_tx_vec = env.host_inta();
    env.check(isa_tx_vec == 0x2Au && (env.io_inb(0x0307) & 0x02u) != 0u,
              "T7c: 8259A INTA returned vector 0x2A (IRQ 10) & ISR.PTX=1 on ISA NE2000 TX");
    env.io_outb(0x0307, 0x02u);
    env.io_outb(0xA0, 0x20u); env.io_outb(0x20, 0x20u);

    uint32_t isa_tx_slot = DDR3_ENET_BASE + 0x0200u + uint32_t(prev_tx_wptr & 7ULL) * 256u;
    bool isa_tx_match = (env.ddr.peek64(DDR3_ENET_BASE + 2) == prev_tx_wptr + 1ULL) &&
                        (env.ddr.peek64(isa_tx_slot) == 64ULL);
    for (int i = 0; i < 64; ++i) {
        uint64_t q = env.ddr.peek64(isa_tx_slot + 1u + uint32_t(i >> 3));
        if (uint8_t((q >> ((i & 7) * 8)) & 0xFFu) != isa_tx[i]) isa_tx_match = false;
    }
    env.check(isa_tx_match, "T7c: ISA NE2000 TX frame delivered intact to DDR3 mailbox slot");

    // 7d) ARM RX slot injection -> ISA IRQ 10 + 16-bit ISA Remote-DMA readback
    uint64_t cur_rx_wptr = env.ddr.peek64(DDR3_ENET_BASE + 4);
    uint32_t isa_rx_slot = DDR3_ENET_BASE + 0x0A00u + uint32_t(cur_rx_wptr & 7ULL) * 256u;
    uint8_t isa_rx_frm[64];
    for (int i = 0; i < 6; ++i) isa_rx_frm[i] = host_mac[i];
    for (int i = 6; i < 64; ++i) isa_rx_frm[i] = uint8_t(0x3Cu + i);
    env.ddr.poke64(isa_rx_slot, 64ULL);
    for (int w = 0; w < 8; ++w) {
        uint64_t q = 0;
        for (int b = 0; b < 8; ++b) q |= (uint64_t(isa_rx_frm[w * 8 + b]) << (b * 8));
        env.ddr.poke64(isa_rx_slot + 1u + uint32_t(w), q);
    }
    env.ddr.poke64(DDR3_ENET_BASE + 4, cur_rx_wptr + 1ULL);

    for (int i = 0; i < 6000 && !env.dut.sb_intr; ++i) env.tick();
    env.check(env.dut.sb_intr != 0, "T7d: ARM RX frame fired ISA NE2000 IRQ 10");
    uint8_t isa_rx_vec = env.host_inta();
    env.check(isa_rx_vec == 0x2Au && (env.io_inb(0x0307) & 0x01u) != 0u,
              "T7d: 8259A INTA returned vector 0x2A (IRQ 10) & ISR.PRX=1 on ISA NE2000 RX");
    env.io_outb(0x0307, 0x01u);
    env.io_outb(0xA0, 0x20u); env.io_outb(0x20, 0x20u);

    env.io_outb(0x0308, 0x00u); env.io_outb(0x0309, 0x47u);
    env.io_outb(0x030A, 68u);   env.io_outb(0x030B, 0x00u);
    env.io_outb(0x0300, 0x0Au);
    uint8_t isa_rx_rd[68];
    for (int i = 0; i < 68; i += 2) {
        uint16_t w = env.io_inw((i & 2) ? 0x0311u : 0x0310u);
        isa_rx_rd[i]     = uint8_t(w & 0xFFu);
        isa_rx_rd[i + 1] = uint8_t(w >> 8);
    }
    bool isa_rx_ok = (isa_rx_rd[0] == 0x01u && isa_rx_rd[1] == 0x48u && isa_rx_rd[2] == 64u && isa_rx_rd[3] == 0u);
    for (int i = 0; i < 64; ++i) if (isa_rx_rd[4 + i] != isa_rx_frm[i]) isa_rx_ok = false;
    env.check(isa_rx_ok, "T7d: ISA NE2000 16-bit PIO RDMA readback matched 4B header (len=64) + 64B RX payload");

    // 7e) Verify OSD IRQ 9 (cfg_isa_ne2k=2 -> vector 0x29) & IRQ 3 (cfg_isa_ne2k=3 -> vector 0x23)
    env.io_outb(0x21, uint8_t(~((1u << 2) | (1u << 3)))); // Unmask IRQ2 (cascade) & IRQ3
    env.io_outb(0xA1, uint8_t(~(1u << 1)));               // Unmask IRQ9 (Slave bit 1)
    env.io_outb(0x030F, 0x40u);                           // IMR: RDCE enabled

    env.dut.cfg_isa_ne2k = 2; // IRQ 9
    for (int i = 0; i < 12; ++i) env.tick();
    env.io_outb(0x0307, 0x7Fu);
    env.io_outb(0x030A, 2u); env.io_outb(0x030B, 0u);
    env.io_outb(0x0300, 0x0Au);
    (void)env.io_inw(0x0310); // Triggers ISR.RDC -> IRQ 9
    for (int i = 0; i < 32 && !env.dut.sb_intr; ++i) env.tick();
    uint8_t vec_irq9 = env.dut.sb_intr ? env.host_inta() : 0u;
    env.io_outb(0x0307, 0x7Fu);
    env.io_outb(0xA0, 0x20u); env.io_outb(0x20, 0x20u);

    env.dut.cfg_isa_ne2k = 3; // IRQ 3
    for (int i = 0; i < 12; ++i) env.tick();
    env.io_outb(0x030A, 2u); env.io_outb(0x030B, 0u);
    env.io_outb(0x0300, 0x0Au);
    (void)env.io_inw(0x0310); // Triggers ISR.RDC -> IRQ 3
    for (int i = 0; i < 32 && !env.dut.sb_intr; ++i) env.tick();
    uint8_t vec_irq3 = env.dut.sb_intr ? env.host_inta() : 0u;
    env.io_outb(0x0307, 0x7Fu);
    env.io_outb(0x20, 0x20u);
    env.check(vec_irq9 == 0x29u && vec_irq3 == 0x23u,
              "T7e: OSD cfg_isa_ne2k=2 (IRQ 9 -> 0x29) & cfg_isa_ne2k=3 (IRQ 3 -> 0x23) verified");
    env.dut.cfg_isa_ne2k = 0;

    // 7f) Verify hps_rtc semi-random MAC seeding overrides static 00:E0:4C:50:35:43 fallback & syncs GUEST_MAC
    {
        env.dut.cfg_isa_ne2k = 1;
        for (int i = 0; i < 37; ++i) env.tick(); // advance free-running LFSR before first hps_rtc arrival
        env.dut.hps_rtc[0] = 0x28153045u;
        env.dut.hps_rtc[1] = 0x00261228u;
        env.dut.hps_rtc[2] = 1u;
        uint64_t fb_pmac = (1ULL << 63) | (1ULL << 62) | 0x4335504CE000ULL; // fallback 00:E0:4C:50:35:43
        env.ddr.poke64(DDR3_ENET_BASE + 7, fb_pmac);
        (void)env.io_inb(0x031F); // NIC soft reset -> re-polls HOST_PMAC
        for (int i = 0; i < 800; ++i) env.tick();
        env.io_outb(0x0300, 0x61u); // Page 1
        uint8_t rmac[6];
        for (int i = 0; i < 6; ++i) rmac[i] = env.io_inb(uint16_t(0x0301 + i));
        uint64_t gmac_rtc = env.ddr.peek64(DDR3_ENET_BASE + 6);
        bool rtc_mac_ok = (rmac[0] == 0x00u && rmac[1] == 0xE0u && rmac[2] == 0x4Cu) &&
                          !(rmac[3] == 0x50u && rmac[4] == 0x35u && rmac[5] == 0x43u) &&
                          !(rmac[3] == 0x00u && rmac[4] == 0x00u && rmac[5] == 0x00u) &&
                          ((gmac_rtc >> 63) == 1ULL) &&
                          ((gmac_rtc & 0xFFFFFFFFFFFFULL) ==
                           (uint64_t(rmac[0]) | (uint64_t(rmac[1]) << 8) | (uint64_t(rmac[2]) << 16) |
                            (uint64_t(rmac[3]) << 24) | (uint64_t(rmac[4]) << 32) | (uint64_t(rmac[5]) << 40)));
        env.check(rtc_mac_ok,
                  "T7f: hps_rtc + LFSR seeded unique semi-random 00:E0:4C:xx:xx:xx MAC & synced GUEST_MAC");
        env.dut.cfg_isa_ne2k = 0;
    }

    // 7f) Full-SoC SB16 PnP IRQ 9 vs MPU-401 0x331 Reset Non-Collision & Gameport 0x200..0x207 Decode
    {
        // Route SB16 to IRQ 9 via CT1745 Mixer 0x80 = 0x01 (using atomic 16-bit OUT 0x224, AX!)
        env.io_outw(0x0224, 0x0180u);
        for (int i = 0; i < 64; ++i) env.tick();

        // Reset MPU-401 (0x331 <- 0xFF) so 0xFE ACK sits in rx_fifo; MPU IRQ 9 must be suppressed!
        env.io_outb(0x0331, 0xFFu);
        for (int i = 0; i < 400; ++i) env.tick();
        bool no_mpu_collision = (env.dut.sb_intr == 0) && ((env.io_inb(0x0331) & 0x80u) == 0u);
        uint8_t mpu_ack_b = env.io_inb(0x0330);

        // Trigger SB16 8-bit IRQ via 0xF2 -> must cleanly fire Slave PIC IRQ 9 (vector 0x29)!
        env.io_outb(0x022C, 0xF2u);
        for (int i = 0; i < 120 && !env.dut.sb_intr; ++i) env.tick();
        uint8_t sb_irq9_vec = env.dut.sb_intr ? env.host_inta() : 0u;
        (void)env.io_inb(0x022E);
        env.io_outb(0xA0, 0x20u); env.io_outb(0x20, 0x20u);
        env.io_outw(0x0224, 0x0280u); // Restore SB16 IRQ 5

        // Verify Gameport responds across full 8-port PnP range 0x200..0x207 (buttons unpressed -> upper nibble 0xF0)
        bool gp_soc_ok = ((env.io_inb(0x0200) & 0xF0u) == 0xF0u) &&
                         ((env.io_inb(0x0201) & 0xF0u) == 0xF0u) &&
                         ((env.io_inb(0x0207) & 0xF0u) == 0xF0u);
        env.check(no_mpu_collision && mpu_ack_b == 0xFEu && sb_irq9_vec == 0x29u && gp_soc_ok,
                  "T7f: Full-SoC SB16 IRQ 9 suppresses MPU-401 IRQ 9 collision, fires 0x29 cleanly, & decodes Gameport 0x200..0x207");
    }

    // =========================================================================
    // Global DDR3 Arbiter & Safety Assertions
    // =========================================================================
    env.check(env.ddr.forbidden_hits == 0, "GLOBAL: Zero ascal forbidden DDR3 range (0x2000_0000..0x207F_FFFF) accesses");
#ifdef PENTIUM_VIDEO_ET6000
    env.check(env.arb_scan_seen == 0 && env.arb_draw_seen == 0 && env.arb_chip_seen > 0 && env.arb_nic_seen > 0,
              "GLOBAL: DIRECT_L2_DDR3=1 bypassed u_ddr3_arb & routed NIC mailbox via u_chipset");
    env.check(env.ddr.multi_rd_bursts > 0 && env.ddr.wr_beats > 0,
              "GLOBAL: Multi-beat DDR3 read bursts & DDR3 writes completed cleanly under waitrequest");
#else
    env.check(env.arb_scan_seen > 0 && env.arb_chip_seen > 0 && env.arb_draw_seen > 0 && env.arb_nic_seen > 0,
              "GLOBAL: All 4 DDR3 arbiter ports (scan, chipset, draw, nic) active");
    env.check(env.ddr.multi_rd_bursts > 0 && env.ddr.multi_wr_bursts > 0,
              "GLOBAL: Multi-beat DDR3 read & write bursts completed cleanly under waitrequest");
#endif

    std::printf("\n=== Track P2B Motherboard SoC Summary ===\n");
    std::printf("  Checks: %d PASSED, %d FAILED (%llu CPU cycles)\n",
                env.pass_cnt, env.fail_cnt, (unsigned long long)env.cpu_cyc);
    std::printf("  DDR3:   %llu rd_beats (%llu multi-rd), %llu wr_beats (%llu multi-wr), %llu waitreq, %llu forbidden\n",
                (unsigned long long)env.ddr.rd_beats, (unsigned long long)env.ddr.multi_rd_bursts,
                (unsigned long long)env.ddr.wr_beats, (unsigned long long)env.ddr.multi_wr_bursts,
                (unsigned long long)env.ddr.waitreq_cycles, (unsigned long long)env.ddr.forbidden_hits);
    std::printf("  Arb:    scan=%llu chip=%llu draw=%llu nic=%llu\n",
                (unsigned long long)env.arb_scan_seen, (unsigned long long)env.arb_chip_seen,
                (unsigned long long)env.arb_draw_seen, (unsigned long long)env.arb_nic_seen);
    std::printf("  Audio:  44.1k peak=(%d,%d) [%zu frames], 48k peak=(%d,%d)\n",
                peak44_l, peak44_r, env.pcm44_l.size(), peak48_l, peak48_r);

    return (env.fail_cnt == 0) ? 0 : 1;
}
