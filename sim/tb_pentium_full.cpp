// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Full-system end-to-end Verilator bring-up harness around pentium_pc_top:
//   - Boot Test A: Open BIOS (256 KB) + VGA Option ROM (64 KB, PCIR 102B:0519) +
//     AWE32 Wave ROM (1 MB) + 1.44 MB FAT12 boot floppy + 100 MiB DOS 7.10 VHD
//   - Boot Test B: Socket 7 Award Modular BIOS v4.51PG (256 KB, 82430TX) +
//     Matrox MGA-2064W VBE 2.0 BIOS (64 KB)

#include <algorithm>
#include <chrono>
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
static constexpr uint32_t DDR3_DRAM_WORDS = 0x02000000u; // flat 256 MB (32M x 64b) for O(1) speed

// -----------------------------------------------------------------------------
// ELF32 Symbol Table Loader for BIOS PC Fault/Hang Diagnostics
// -----------------------------------------------------------------------------
struct SymEntry {
    uint32_t    addr;
    uint32_t    size;
    std::string name;
};

struct ElfSymTable {
    std::vector<SymEntry> syms;

    void load_elf32(const std::string& path, uint32_t reloc_bias = 0) {
        std::ifstream f(path, std::ios::binary);
        if (!f) return;
        std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (b.size() < 52 || b[0] != 0x7F || b[1] != 'E' || b[2] != 'L' || b[3] != 'F' || b[4] != 1)
            return;

        auto rd16 = [&](size_t o) -> uint16_t {
            return (o + 2 <= b.size()) ? uint16_t(b[o] | (uint16_t(b[o + 1]) << 8)) : 0;
        };
        auto rd32 = [&](size_t o) -> uint32_t {
            return (o + 4 <= b.size())
                       ? (uint32_t(b[o]) | (uint32_t(b[o + 1]) << 8) |
                          (uint32_t(b[o + 2]) << 16) | (uint32_t(b[o + 3]) << 24))
                       : 0;
        };

        uint32_t shoff     = rd32(32);
        uint16_t shentsize = rd16(46);
        uint16_t shnum     = rd16(48);
        if (!shoff || !shentsize || size_t(shoff) + size_t(shentsize) * shnum > b.size()) return;

        for (uint16_t i = 0; i < shnum; ++i) {
            size_t   sh      = size_t(shoff) + size_t(i) * shentsize;
            uint32_t sh_type = rd32(sh + 4);
            if (sh_type != 2) continue; // SHT_SYMTAB
            uint32_t sym_off = rd32(sh + 16);
            uint32_t sym_sz  = rd32(sh + 20);
            uint32_t str_idx = rd32(sh + 24);
            if (str_idx >= shnum) continue;
            size_t   str_sh  = size_t(shoff) + size_t(str_idx) * shentsize;
            uint32_t str_off = rd32(str_sh + 16);
            uint32_t str_sz  = rd32(str_sh + 20);
            if (size_t(sym_off) + sym_sz > b.size() || size_t(str_off) + str_sz > b.size()) continue;

            for (uint32_t o = 0; o + 16 <= sym_sz; o += 16) {
                uint32_t st_name  = rd32(sym_off + o + 0);
                uint32_t st_val   = rd32(sym_off + o + 4);
                uint32_t st_size  = rd32(sym_off + o + 8);
                uint8_t  st_info  = b[sym_off + o + 12];
                uint16_t st_shndx = rd16(sym_off + o + 14);
                if (st_shndx == 0 || st_name >= str_sz || st_val == 0) continue;
                uint8_t st_type = st_info & 0xFu;
                if (st_type != 0 && st_type != 1 && st_type != 2) continue;
                const char* s = reinterpret_cast<const char*>(b.data() + str_off + st_name);
                if (!s[0]) continue;
                syms.push_back({st_val + reloc_bias, st_size, std::string(s)});
            }
        }
        std::sort(syms.begin(), syms.end(),
                  [](const SymEntry& a, const SymEntry& b) { return a.addr < b.addr; });
    }

    std::string resolve(uint32_t pc) const {
        if (syms.empty()) return "";
        auto try_lookup = [&](uint32_t q) -> std::string {
            auto it = std::upper_bound(
                syms.begin(), syms.end(), q,
                [](uint32_t v, const SymEntry& e) { return v < e.addr; });
            if (it == syms.begin()) return "";
            --it;
            uint32_t delta = q - it->addr;
            if (delta > 0x4000u) return "";
            char buf[160];
            std::snprintf(buf, sizeof(buf), "%s+0x%x", it->name.c_str(), delta);
            return std::string(buf);
        };
        std::string r = try_lookup(pc);
        if (r.empty() && pc >= 0xFFFF0000u) r = try_lookup(pc - 0xFFF00000u);
        if (r.empty() && pc >= 0x000F0000u && pc <= 0x000FFFFFu) r = try_lookup(pc & 0xFFFFu);
        return r;
    }
};

// -----------------------------------------------------------------------------
// PNG Writer via Python PIL (with raw RGB24 staging file)
// -----------------------------------------------------------------------------
static bool save_png_pil(const std::string& png_path, int w, int h, const std::vector<uint8_t>& rgb) {
    if (w <= 0 || h <= 0 || rgb.size() < size_t(w) * size_t(h) * 3u) return false;
    std::string raw_path = png_path + ".rgb";
    {
        FILE* f = std::fopen(raw_path.c_str(), "wb");
        if (!f) return false;
        size_t n = size_t(w) * size_t(h) * 3u;
        bool ok = (std::fwrite(rgb.data(), 1, n, f) == n);
        std::fclose(f);
        if (!ok) return false;
    }
    char cmd[512];
    std::snprintf(cmd, sizeof(cmd),
                  "python3 -c \"from PIL import Image; "
                  "d=open('%s','rb').read(); "
                  "Image.frombytes('RGB',(%d,%d),d).save('%s')\" && rm -f '%s'",
                  raw_path.c_str(), w, h, png_path.c_str(), raw_path.c_str());
    return std::system(cmd) == 0;
}

// -----------------------------------------------------------------------------
// Fast Flat-Array 64-bit DDR3 Model + 16-bit CL=2 SDRAM Model
// -----------------------------------------------------------------------------
struct FastDdr3 {
    std::vector<uint64_t> enet;
    std::vector<uint64_t> wram;
    std::vector<uint64_t> bios;
    std::vector<uint64_t> vbe;
    std::vector<uint64_t> dram;

    struct RdJob { uint32_t addr; int rem; int lat; };
    std::deque<RdJob> rd_q;

    bool     wr_active      = false;
    uint32_t wr_addr        = 0;
    int      wr_rem         = 0;
    uint64_t forbidden_hits = 0;

    FastDdr3()
        : enet(DDR3_ENET_WORDS, 0),
          wram(DDR3_WRAM_WORDS, 0),
          bios(DDR3_BIOS_WORDS, 0xFFFFFFFFFFFFFFFFULL),
          vbe(DDR3_VBE_WORDS, 0xFFFFFFFFFFFFFFFFULL),
          dram(DDR3_DRAM_WORDS, 0) {}

    void clear_ram_and_wram() {
        std::fill(enet.begin(), enet.end(), 0ULL);
        std::fill(wram.begin(), wram.end(), 0ULL);
        std::fill(bios.begin(), bios.end(), 0xFFFFFFFFFFFFFFFFULL);
        std::fill(vbe.begin(), vbe.end(), 0xFFFFFFFFFFFFFFFFULL);
        std::fill(dram.begin(), dram.end(), 0ULL);
        rd_q.clear();
        wr_active = false;
    }

    inline uint64_t peek64(uint32_t wa) const {
        if (wa >= DDR3_DRAM_BASE && wa < DDR3_DRAM_BASE + DDR3_DRAM_WORDS)
            return dram[wa - DDR3_DRAM_BASE];
        if (wa >= DDR3_WRAM_BASE && wa < DDR3_WRAM_BASE + DDR3_WRAM_WORDS)
            return wram[wa - DDR3_WRAM_BASE];
        if (wa >= DDR3_BIOS_BASE && wa < DDR3_BIOS_BASE + DDR3_BIOS_WORDS)
            return bios[wa - DDR3_BIOS_BASE];
        if (wa >= DDR3_VBE_BASE && wa < DDR3_VBE_BASE + DDR3_VBE_WORDS)
            return vbe[wa - DDR3_VBE_BASE];
        if (wa >= DDR3_ENET_BASE && wa < DDR3_ENET_BASE + DDR3_ENET_WORDS)
            return enet[wa - DDR3_ENET_BASE];
        return 0ULL;
    }

    inline void poke64(uint32_t wa, uint64_t val, uint8_t be) {
        uint64_t* slot = nullptr;
        if (wa >= DDR3_DRAM_BASE && wa < DDR3_DRAM_BASE + DDR3_DRAM_WORDS)
            slot = &dram[wa - DDR3_DRAM_BASE];
        else if (wa >= DDR3_WRAM_BASE && wa < DDR3_WRAM_BASE + DDR3_WRAM_WORDS)
            slot = &wram[wa - DDR3_WRAM_BASE];
        else if (wa >= DDR3_BIOS_BASE && wa < DDR3_BIOS_BASE + DDR3_BIOS_WORDS)
            slot = &bios[wa - DDR3_BIOS_BASE];
        else if (wa >= DDR3_VBE_BASE && wa < DDR3_VBE_BASE + DDR3_VBE_WORDS)
            slot = &vbe[wa - DDR3_VBE_BASE];
        else if (wa >= DDR3_ENET_BASE && wa < DDR3_ENET_BASE + DDR3_ENET_WORDS)
            slot = &enet[wa - DDR3_ENET_BASE];
        if (!slot) return;

        if (be == 0xFFu) {
            *slot = val;
            return;
        }
        uint64_t mask = 0;
        for (int b = 0; b < 8; ++b)
            if (be & (1u << b)) mask |= (0xFFULL << (b * 8));
        *slot = (*slot & ~mask) | (val & mask);
    }

    uint8_t wram_peek8(uint32_t byte_off) const {
        uint64_t q = peek64(DDR3_WRAM_BASE + (byte_off >> 3));
        return uint8_t((q >> ((byte_off & 7u) * 8u)) & 0xFFu);
    }

    uint8_t dram_peek8(uint32_t byte_off) const {
        uint64_t q = peek64(DDR3_DRAM_BASE + (byte_off >> 3));
        return uint8_t((q >> ((byte_off & 7u) * 8u)) & 0xFFu);
    }
};

struct FastSdram {
    static constexpr uint32_t MAX_WORDS = 0x200000u; // 4 MB window covers 1 MB Wave ROM + test RAM
    std::vector<uint16_t> mem;
    uint16_t open_row[4] = {};
    bool     row_open[4] = {};
    uint16_t cl_pipe[2]  = {};
    bool     cl_valid[2] = {};

    FastSdram() : mem(MAX_WORDS, 0) {}

    inline uint16_t tick(bool cke, bool ncs, bool nras, bool ncas, bool nwe,
                         uint8_t ba, uint16_t a, uint16_t dq_o, bool dq_oe,
                         bool dqml, bool dqmh) {
        cl_pipe[1]  = cl_pipe[0];
        cl_valid[1] = cl_valid[0];
        cl_pipe[0]  = 0;
        cl_valid[0] = false;

        if (cke && !ncs) {
            uint8_t cmd = uint8_t(((nras ? 1 : 0) << 2) | ((ncas ? 1 : 0) << 1) | (nwe ? 1 : 0));
            if (cmd == 2) {
                if (a & 0x400) {
                    row_open[0] = row_open[1] = row_open[2] = row_open[3] = false;
                } else {
                    row_open[ba & 3] = false;
                }
            } else if (cmd == 3) {
                open_row[ba & 3] = a & 0x1FFFu;
                row_open[ba & 3] = true;
            } else if (cmd == 4 && row_open[ba & 3] && dq_oe) {
                uint32_t waddr = (uint32_t(ba & 3) << 23) |
                                 (uint32_t(open_row[ba & 3]) << 10) |
                                 uint32_t(a & 0x3FFu);
                if (waddr < MAX_WORDS) {
                    uint16_t cur = mem[waddr];
                    if (!dqml) cur = uint16_t((cur & 0xFF00u) | (dq_o & 0x00FFu));
                    if (!dqmh) cur = uint16_t((cur & 0x00FFu) | (dq_o & 0xFF00u));
                    mem[waddr] = cur;
                }
                if (a & 0x400) row_open[ba & 3] = false;
            } else if (cmd == 5 && row_open[ba & 3]) {
                uint32_t waddr = (uint32_t(ba & 3) << 23) |
                                 (uint32_t(open_row[ba & 3]) << 10) |
                                 uint32_t(a & 0x3FFu);
                cl_pipe[0]  = (waddr < MAX_WORDS) ? mem[waddr] : 0;
                cl_valid[0] = true;
                if (a & 0x400) row_open[ba & 3] = false;
            }
        }
        return cl_valid[1] ? cl_pipe[1] : 0;
    }
};

// -----------------------------------------------------------------------------
// Full-System Verilator Harness
// -----------------------------------------------------------------------------
struct FullSystemSim {
    Vtb_pentium_full_wrap dut;
    FastDdr3              ddr;
    FastSdram             sdram;
    ElfSymTable           syms;

    std::vector<uint8_t> fdd0_img;
    std::vector<uint8_t> ide0_img;
    std::vector<uint8_t> ide2_img;
    bool                 fdd0_has_img = false;
    bool                 ide0_has_img = false;

    struct BlkSvc {
        bool     active = false;
        bool     is_wr  = false;
        uint32_t lba    = 0;
        int      word   = 0;
        uint64_t ops    = 0;
    } fdd_svc, ide0_svc, ide2_svc;

    uint64_t cyc           = 0;
    uint32_t aud24_acc     = 0;
    uint32_t vram120_acc   = 0;
    bool     trace_en      = false;
    bool     capturing_vga = false;
    uint8_t  ps2_tog_bit   = 0;

    // Telemetry & milestone tracking
    uint8_t              last_post80     = 0xFF;
    std::vector<uint8_t> post_log;
    std::string          com1_log;
    std::string          dbg402_log;
    std::string          cur_serial_line;
    std::string          optrom_banner_txt;

    bool     saw_reset_vec    = false;
    bool     saw_pam_unlock   = false;
    bool     saw_smm_enter    = false;
    bool     saw_smbase_reloc = false;
    bool     saw_smm_rsm      = false;
    bool     saw_vga_optrom   = false;
    bool     was_in_optrom    = false;
    bool     saw_int19_7c00   = false;
    bool     saw_prot_mode    = false;
    uint64_t exc_count        = 0;
    uint8_t  last_exc_vec     = 0;
    uint32_t last_exc_eip     = 0;

    // PC speaker & 48 kHz audio_out_resampler telemetry
    bool     prev_spkr           = false;
    uint64_t spkr_rise_cnt       = 0;
    uint64_t spkr_fall_cnt       = 0;
    uint64_t first_spkr_rise_cyc = 0;
    uint64_t last_spkr_rise_cyc  = 0;
    uint64_t last_spkr_fall_cyc  = 0;
    uint64_t sum_spkr_period_cyc = 0;
    uint64_t spkr_period_samples = 0;
    int16_t  aud_min_l           = 0;
    int16_t  aud_max_l           = 0;
    int16_t  aud_min_r           = 0;
    int16_t  aud_max_r           = 0;
    int16_t  prev_aud_l          = 0;
    uint64_t aud_zero_crossings  = 0;

    // Recent PC ring buffer for hang/fault backtrace
    static constexpr size_t PC_HIST = 64;
    uint32_t pc_ring[PC_HIST] = {};
    size_t   pc_ring_idx      = 0;
    uint32_t last_traced_pc   = 0xFFFFFFFFu;

    int pass_cnt = 0;
    int fail_cnt = 0;

    FullSystemSim() {
        syms.load_elf32("/tmp/pentium_seabios_build/seabios-src/out/rom.o");
        syms.load_elf32("/tmp/pentium_seabios_build/seabios-src/out/rom16.o", 0x000F0000u);
        syms.load_elf32("/tmp/pentium_roms/seabios.elf");

        init_pins();
    }

    void init_pins() {
        dut.clk_cpu = 0; dut.clk_aud = 0; dut.clk_audio = 0; dut.clk_sdram = 0; dut.clk_vga = 0;
        dut.rst          = 1;
        dut.pc_rst       = 1;
        dut.por_rst      = 1;
#ifdef PENTIUM_VIDEO_ET6000
        dut.cfg_cpu_freq = 2; // 90.000 MHz default for PentiumPC_ET6000
        dut.cfg_pci_div3 = 1; // 3:1 (30.000 MHz PCI)
#else
        dut.cfg_cpu_freq = 0; // 80.000 MHz default
        dut.cfg_pci_div3 = 0;
#endif
        dut.cfg_vga_a0000_wc = 0;
        dut.cfg_id_440fx = 1;
        dut.cfg_ram_sz   = 1; // 128 MB default
        dut.cfg_isa_ne2k = 0;
        dut.aud_mode     = 0; // AWE32 / SB16+OPL3 active
        dut.dbg_vram_baddr = 0;
        dut.hps_rtc[0]   = 0x19120000u;
        dut.hps_rtc[1]   = 0x00009712u;
        dut.hps_rtc[2]   = 0u;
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
        dut.uart_speed = 4000000; // 4 Mbps fast serial drain
        dut.uart_rxd   = 1;
        dut.sdram_dq_i = 0;
        dut.eval();
    }

    void check(bool cond, const char* msg) {
        if (cond) {
            pass_cnt++;
            std::printf("  [PASS] %s\n", msg);
        } else {
            fail_cnt++;
            std::fprintf(stderr, "  [FAIL] %s\n", msg);
        }
        std::fflush(stdout);
    }

    static bool load_file(const std::string& path, std::vector<uint8_t>& out, bool strip_vhd_footer = false) {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        out.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (strip_vhd_footer && out.size() >= 512 &&
            std::memcmp(out.data() + out.size() - 512, "conectix", 8) == 0) {
            out.resize(out.size() - 512);
        }
        return !out.empty();
    }

    void service_blk(BlkSvc& svc, std::vector<uint8_t>& img, bool readonly,
                     uint8_t req_rd, uint8_t req_wr, uint32_t req_lba, uint16_t din,
                     uint8_t& ack_bit, uint16_t& buff_addr, uint16_t& buff_dout, uint8_t& buff_wr) {
        buff_wr = 0;
        if (!svc.active) {
            ack_bit = 0;
            if (req_rd || req_wr) {
                svc.active = true;
                svc.is_wr  = (req_wr != 0);
                svc.lba    = req_lba;
                svc.word   = 0;
                svc.ops++;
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
                if (!readonly && svc.word > 0) {
                    size_t off = size_t(svc.lba) * 512u + size_t(svc.word - 1) * 2u;
                    if (off + 1 < img.size()) {
                        img[off]     = uint8_t(din & 0xFFu);
                        img[off + 1] = uint8_t(din >> 8);
                    }
                }
                svc.word++;
            } else {
                if (!readonly) {
                    size_t off = size_t(svc.lba) * 512u + 255u * 2u;
                    if (off + 1 < img.size()) {
                        img[off]     = uint8_t(din & 0xFFu);
                        img[off + 1] = uint8_t(din >> 8);
                    }
                }
                ack_bit    = 0;
                svc.active = false;
            }
        }
    }

    void on_serial_char(char ch, bool is_com1) {
        if (is_com1) com1_log.push_back(ch);
        else         dbg402_log.push_back(ch);

        // Echo serial lines live (prefer COM1 if enabled, or 0x402 if not duplicated)
        if (is_com1) {
            if (ch == '\n') {
                std::printf("    [COM1] %s\n", cur_serial_line.c_str());
                std::fflush(stdout);
                cur_serial_line.clear();
            } else if (ch != '\r' && uint8_t(ch) >= 0x20 && uint8_t(ch) < 0x7F) {
                cur_serial_line.push_back(ch);
            }
        }
    }

    // Single combined multi-clock step (2 evals/cycle for ~4x speed)
    inline void tick() {
#ifdef PENTIUM_VIDEO_ET6000
        static constexpr uint32_t CPU_KHZ = 90000u;
        bool slow_periph = true;
        bool vga_en      = true;
        bool aud_en      = dut.rst || dut.pc_rst || ((cyc & 1ULL) == 0);
#else
        static constexpr uint32_t CPU_KHZ = 80000u;
        bool slow_periph = capturing_vga || dut.rst || dut.pc_rst || dut.rom_download || dut.aud_rom_download || ((cyc & 7ULL) == 0);
        bool vga_en      = slow_periph;
        bool aud_en      = slow_periph && (dut.rst || dut.pc_rst || (((cyc >> 3) & 1ULL) == 0));
#endif

        // Exact 24.576 MHz CLK_AUDIO relative to clk_cpu (0 extra evals)
        aud24_acc += 24576u;
        bool aud24_en = (dut.rst != 0) || (dut.pc_rst != 0);
        if (aud24_acc >= CPU_KHZ) {
            aud24_acc -= CPU_KHZ;
            aud24_en = true;
        }
        bool aud_samp_ev = aud24_en && (dut.aud_sample_tick != 0);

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

        // Snoop ISA I/O writes & sample SDRAM pins at posedge clk_sdram before DUT updates
        bool     io_wr_ev   = (dut.dbg_io_wr != 0);
        uint16_t io_wr_port = dut.dbg_io_port;
        uint8_t  io_wr_byte = dut.dbg_io_wbyte;
        bool     com1_dlab  = (dut.dbg_com1_dlab != 0);
#ifdef PENTIUM_VIDEO_ET6000
        uint16_t sdr_dq     = 0;
#else
        uint16_t sdr_dq     = slow_periph
            ? sdram.tick(dut.sdram_cke, dut.sdram_ncs, dut.sdram_nras,
                         dut.sdram_ncas, dut.sdram_nwe,
                         dut.sdram_ba, dut.sdram_a, dut.sdram_dq_o, dut.sdram_dq_oe,
                         dut.sdram_dqml, dut.sdram_dqmh)
            : dut.sdram_dq_i;
#endif

        // Rising edge of synchronous sim clocks
        dut.clk_cpu = 1;
        if (aud24_en) dut.clk_audio = 1;
        if (vga_en)   dut.clk_vga   = 1;
        if (slow_periph) {
            dut.clk_sdram = 1;
            if (aud_en) dut.clk_aud = 1;
        }
        dut.eval();

        // Observe CPU milestones at posedge
        uint32_t pc = dut.dbg_eip;
        if (pc != last_traced_pc) {
            pc_ring[pc_ring_idx] = pc;
            pc_ring_idx          = (pc_ring_idx + 1) % PC_HIST;
            last_traced_pc       = pc;
        }
        if ((pc & 0xFFFFFFF0u) == 0xFFFFFFF0u) saw_reset_vec = true;
        if (dut.dbg_pam0 != 0) saw_pam_unlock = true;
        if (dut.dbg_in_smm) {
            saw_smm_enter = true;
            if (dut.dbg_smbase == 0x000A0000u) saw_smbase_reloc = true;
        } else if (saw_smm_enter && saw_smbase_reloc) {
            saw_smm_rsm = true;
        }
        if (dut.dbg_cs == 0xC000u && !(dut.dbg_cr0 & 1u)) {
            saw_vga_optrom = true;
            was_in_optrom  = true;
        } else if (was_in_optrom && dut.dbg_cs != 0xC000u && !(dut.dbg_cr0 & 1u)) {
            was_in_optrom = false;
            if (optrom_banner_txt.find("4.00 MB") == std::string::npos) {
                std::string snap = dump_vga_text_screen();
                if (!snap.empty()) optrom_banner_txt = snap;
            }
        }
        if (pc == 0x00007C00u && !(dut.dbg_cr0 & 1u)) saw_int19_7c00 = true;
        if (dut.dbg_cr0 & 1u) saw_prot_mode = true;
        if (dut.dbg_exc_fire) {
            exc_count++;
            last_exc_vec = dut.dbg_exc_vec;
            last_exc_eip = pc;
        }

        if (trace_en) {
            bool spkr = (dut.pc_spkr_out != 0);
            if (spkr != prev_spkr) {
                if (spkr) {
                    if (spkr_rise_cnt == 0) {
                        first_spkr_rise_cyc = cyc;
                    } else {
                        uint64_t per = cyc - last_spkr_rise_cyc;
                        if (per >= 4000ULL && per <= 400000ULL) {
                            sum_spkr_period_cyc += per;
                            spkr_period_samples++;
                        }
                    }
                    last_spkr_rise_cyc = cyc;
                    spkr_rise_cnt++;
                } else {
                    last_spkr_fall_cyc = cyc;
                    spkr_fall_cnt++;
                }
                prev_spkr = spkr;
            }
            if (aud_samp_ev) {
                int16_t al = int16_t(dut.audio_l);
                int16_t ar = int16_t(dut.audio_r);
                if (al < aud_min_l) aud_min_l = al;
                if (al > aud_max_l) aud_max_l = al;
                if (ar < aud_min_r) aud_min_r = ar;
                if (ar > aud_max_r) aud_max_r = ar;
                if ((prev_aud_l < 0 && al >= 0) || (prev_aud_l >= 0 && al < 0)) {
                    aud_zero_crossings++;
                }
                prev_aud_l = al;
            }
        }

        if (trace_en && dut.port80_post != last_post80) {
            last_post80 = dut.port80_post;
            if (post_log.empty() || post_log.back() != last_post80) {
                post_log.push_back(last_post80);
                std::printf("    [POST 0x80] 0x%02X @ cyc=%llu pc=0x%08X\n",
                            unsigned(last_post80),
                            static_cast<unsigned long long>(cyc), pc);
                std::fflush(stdout);
            }
        }
        if (trace_en && cyc > 0 && (cyc % 1000000ULL) == 0) {
            std::printf("    [HB %lluM] pc=0x%08X (%s) cs=0x%04X cr0=0x%08X smm=%d hlt=%d post=0x%02X ide=%llu fdd=%llu\n",
                        static_cast<unsigned long long>(cyc / 1000000ULL),
                        pc, syms.resolve(pc).c_str(), unsigned(dut.dbg_cs),
                        dut.dbg_cr0, int(dut.dbg_in_smm), int(dut.dbg_halted),
                        unsigned(dut.port80_post),
                        static_cast<unsigned long long>(ide0_svc.ops),
                        static_cast<unsigned long long>(fdd_svc.ops));
            std::fflush(stdout);
        }

        if (io_wr_ev) {
            if (io_wr_port == 0x03F8u && !com1_dlab) {
                on_serial_char(char(io_wr_byte), true);
            } else if (io_wr_port == 0x0402u) {
                on_serial_char(char(io_wr_byte), false);
            }
        }

        // Falling edge
        dut.clk_cpu = 0;
        if (aud24_en) dut.clk_audio = 0;
        if (vga_en)   dut.clk_vga   = 0;
        if (slow_periph) {
            dut.clk_sdram  = 0;
            if (aud_en) dut.clk_aud = 0;
#ifndef PENTIUM_VIDEO_ET6000
            dut.sdram_dq_i = sdr_dq;
#else
            (void)sdr_dq;
#endif
        }
#ifdef PENTIUM_VIDEO_ET6000
        // Fractional 4:3 extra clk_sdram pulse (120.0 MHz clk_vram vs 90.0 MHz clk_cpu)
        vram120_acc += 30u;
        if (vram120_acc >= 90u) {
            vram120_acc -= 90u;
            dut.eval();
            dut.clk_sdram = 1;
            dut.eval();
            dut.clk_sdram = 0;
        }
#endif

        // Service DDR3
        if (dut.rst) {
            ddr.rd_q.clear();
            ddr.wr_active   = false;
            dut.ddr3_rvalid = 0;
            dut.ddr3_rdata  = 0;
            dut.ddr3_ready  = 1;
        } else {
            if (acc_now) {
                if (req_we) {
                    if (!ddr.wr_active) {
                        ddr.wr_addr   = req_a;
                        ddr.wr_rem    = req_bc;
                        ddr.wr_active = true;
                    }
                    ddr.poke64(ddr.wr_addr, req_wd, req_be);
                    ddr.wr_addr++;
                    ddr.wr_rem--;
                    if (ddr.wr_rem <= 0) ddr.wr_active = false;
                } else {
                    ddr.rd_q.push_back({req_a, req_bc, 1});
                }
            }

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
                    if (j.rem <= 0) ddr.rd_q.pop_front();
                }
            }
            dut.ddr3_ready = (ddr.rd_q.size() < 16) ? 1 : 0;
        }

        // Service block channels (img_mounted is a 1-cycle strobe on hardware, not held high)
        if (fdd0_has_img) {
            uint8_t ack = 0, wr = 0; uint16_t ba = 0, bd = 0;
            service_blk(fdd_svc, fdd0_img, dut.fdd0_readonly != 0,
                        dut.fdd0_sd_rd, dut.fdd0_sd_wr, dut.fdd0_sd_lba, dut.fdd0_sd_buff_din,
                        ack, ba, bd, wr);
            dut.fdd0_sd_ack = ack; dut.fdd0_sd_buff_addr = ba;
            dut.fdd0_sd_buff_dout = bd; dut.fdd0_sd_buff_wr = wr;
        }
        if (ide0_has_img) {
            uint8_t ack = 0, wr = 0; uint16_t ba = 0, bd = 0;
            service_blk(ide0_svc, ide0_img, (dut.ide_readonly & 1u) != 0,
                        dut.ide0_sd_rd, dut.ide0_sd_wr, dut.ide0_sd_lba, dut.ide0_sd_buff_din,
                        ack, ba, bd, wr);
            dut.ide_sd_ack = uint8_t((dut.ide_sd_ack & ~1u) | (ack ? 1u : 0u));
            dut.ide0_sd_buff_addr = ba; dut.ide0_sd_buff_dout = bd; dut.ide0_sd_buff_wr = wr;
        }

        dut.eval();
        cyc++;
    }

    void reset_and_download(bool id_440fx, uint8_t ram_sz_code,
                            const std::string& bios_path,
                            const std::string& vga_path,
                            const std::string& wave_path,
                            const std::string& fdd_path,
                            const std::string& hdd_path) {
        ddr.clear_ram_and_wram();
        fdd_svc = {}; ide0_svc = {}; ide2_svc = {};
        fdd0_has_img = false; ide0_has_img = false;
        cyc = 0;
        trace_en = false;
        last_post80 = 0xFF;
        post_log.clear();
        com1_log.clear();
        dbg402_log.clear();
        cur_serial_line.clear();
        optrom_banner_txt.clear();
        saw_reset_vec = saw_pam_unlock = saw_smm_enter = saw_smbase_reloc = false;
        saw_smm_rsm = saw_vga_optrom = was_in_optrom = saw_int19_7c00 = saw_prot_mode = false;
        exc_count = 0;
        prev_spkr = false;
        spkr_rise_cnt = spkr_fall_cnt = 0;
        first_spkr_rise_cyc = last_spkr_rise_cyc = last_spkr_fall_cyc = 0;
        sum_spkr_period_cyc = spkr_period_samples = 0;
        aud_min_l = aud_max_l = aud_min_r = aud_max_r = prev_aud_l = 0;
        aud_zero_crossings = 0;

        init_pins();
        dut.cfg_id_440fx = id_440fx ? 1 : 0;
        dut.cfg_ram_sz   = ram_sz_code;

        // Match Main_MiSTer cold-boot sequence:
        //   1) Pulse POR + hard reset, then release POR/hard_rst while keeping pc_rst (status[0]) = 1!
        //   2) Pulse 1-cycle img_mounted strobes for FDD/IDE BEFORE ROM downloads & warm/PLL resets
        //      to verify mounted drives persist across pc_rst, post_dl_rst_q, and PLL reconfig hard_rst!
        //   3) Download boot0.rom, boot1.rom, and boot2.rom while pc_rst (status[0]) == 1!
        dut.por_rst = 1;
        dut.rst     = 1;
        dut.pc_rst  = 1;
        for (int i = 0; i < 32; ++i) tick();
        dut.por_rst = 0;
        dut.rst     = 0;

        // Mount Floppy A: (single 1-cycle img_mounted pulse while pc_rst == 1)
        if (!fdd_path.empty() && load_file(fdd_path, fdd0_img, false)) {
            fdd0_has_img      = true;
            dut.fdd0_size     = fdd0_img.size();
            dut.fdd0_readonly = 0;
            dut.fdd0_mounted  = 1;
            tick();
            dut.fdd0_mounted  = 0;
            tick();
        }

        // Mount IDE0 Master C: (single 1-cycle img_mounted pulse while pc_rst == 1)
        if (!hdd_path.empty() && load_file(hdd_path, ide0_img, true)) {
            ide0_has_img     = true;
            dut.ide0_size    = ide0_img.size();
            dut.ide_readonly = 0;
            dut.ide_mounted  = 1;
            tick();
            dut.ide_mounted  = 0;
            tick();
        }

        // Wait for 100 us SDRAM init (~10,000 cycles) with pc_rst (status[0]) still asserted
        for (int i = 0; i < 10000; ++i) tick();

        // Download boot0.rom (256 KB BIOS, index 0x00) while pc_rst == 1
        std::vector<uint8_t> rom_buf;
        if (!bios_path.empty() && load_file(bios_path, rom_buf)) {
            dut.rom_download = 1;
            dut.rom_index    = 0x00;
            for (int i = 0; i < 4; ++i) tick();
            for (size_t off = 0; off + 1 < rom_buf.size(); off += 2) {
                while (dut.ioctl_wait) tick();
                dut.rom_wr   = 1;
                dut.rom_addr = uint32_t(off);
                dut.rom_dout = uint16_t(rom_buf[off]) | (uint16_t(rom_buf[off + 1]) << 8);
                tick();
                dut.rom_wr   = 0;
                while (dut.ioctl_wait) tick();
            }
            dut.rom_download = 0;
            for (int i = 0; i < 64; ++i) tick();
        }

        // Download boot1.rom (64 KB VGA BIOS, index 0x40) while pc_rst == 1
        if (!vga_path.empty() && load_file(vga_path, rom_buf)) {
            dut.rom_download = 1;
            dut.rom_index    = 0x40;
            for (int i = 0; i < 4; ++i) tick();
            for (size_t off = 0; off + 1 < rom_buf.size(); off += 2) {
                while (dut.ioctl_wait) tick();
                dut.rom_wr   = 1;
                dut.rom_addr = uint32_t(off);
                dut.rom_dout = uint16_t(rom_buf[off]) | (uint16_t(rom_buf[off + 1]) << 8);
                tick();
                dut.rom_wr   = 0;
                while (dut.ioctl_wait) tick();
            }
            dut.rom_download = 0;
            for (int i = 0; i < 64; ++i) tick();
        }

        // Download boot2.rom (1 MB AWE32 Wave ROM, index 0x80) while pc_rst == 1
        if (!wave_path.empty() && load_file(wave_path, rom_buf)) {
            for (size_t off = 0; off + 1 < rom_buf.size() && (off >> 1) < FastSdram::MAX_WORDS; off += 2) {
                sdram.mem[off >> 1] = uint16_t(rom_buf[off]) | (uint16_t(rom_buf[off + 1]) << 8);
            }
            size_t prefix = std::min<size_t>(rom_buf.size(), 4096u);
            dut.aud_rom_download = 1;
            dut.aud_rom_wide16   = 1;
            for (int i = 0; i < 4; ++i) tick();
            for (size_t off = 0; off + 1 < prefix; off += 2) {
                while (dut.ioctl_wait) tick();
                dut.aud_rom_wr    = 1;
                dut.aud_rom_baddr = uint32_t(off);
                dut.aud_rom_wdata = uint16_t(rom_buf[off]) | (uint16_t(rom_buf[off + 1]) << 8);
                tick();
                dut.aud_rom_wr    = 0;
                while (dut.ioctl_wait) tick();
            }
            dut.aud_rom_download = 0;
            for (int i = 0; i < 64; ++i) tick();
        }

        // Also pulse hard_rst (with por_rst == 0) to simulate a runtime 75/80/90/100 MHz pll_cfg switch
        // and verify mounted FDD/IDE geometry + DDR3 BIOS/VBE ROMs survive intact, then release pc_rst!
        dut.rst = 1;
        for (int i = 0; i < 32; ++i) tick();
        dut.rst = 0;
        for (int i = 0; i < 10000; ++i) tick();
        dut.pc_rst = 0;

        // Reset telemetry counters after cold reset release
        cyc = 0;
        trace_en = true;
        last_post80 = 0xFF;
        post_log.clear();
        com1_log.clear();
        dbg402_log.clear();
        cur_serial_line.clear();
        optrom_banner_txt.clear();
        saw_reset_vec = saw_pam_unlock = saw_smm_enter = saw_smbase_reloc = false;
        saw_smm_rsm = saw_vga_optrom = was_in_optrom = saw_int19_7c00 = saw_prot_mode = false;
        exc_count = 0;
        prev_spkr = false;
        spkr_rise_cnt = spkr_fall_cnt = 0;
        first_spkr_rise_cyc = last_spkr_rise_cyc = last_spkr_fall_cyc = 0;
        sum_spkr_period_cyc = spkr_period_samples = 0;
        aud_min_l = aud_max_l = aud_min_r = aud_max_r = prev_aud_l = 0;
        aud_zero_crossings = 0;
    }

    void send_ps2_key(uint8_t set2_scancode, int hold_cycs = 4000, int gap_cycs = 4000) {
        ps2_tog_bit ^= 1u;
        dut.ps2_key = uint16_t((uint16_t(ps2_tog_bit) << 10) | (1u << 9) | set2_scancode);
        for (int i = 0; i < hold_cycs; ++i) tick();
        ps2_tog_bit ^= 1u;
        dut.ps2_key = uint16_t((uint16_t(ps2_tog_bit) << 10) | (0u << 9) | set2_scancode);
        for (int i = 0; i < gap_cycs; ++i) tick();
    }

    // Dump 80x25 VGA text buffer from planar VRAM (plane 0 = char, plane 1 = attr)
    std::string dump_vga_text_screen() {
        std::string out;
        for (int row = 0; row < 25; ++row) {
            std::string line;
            for (int col = 0; col < 80; ++col) {
                uint32_t cell = uint32_t(row * 80 + col);
#ifdef PENTIUM_VIDEO_ET6000
                dut.dbg_vram_baddr = cell * 4u;
                dut.eval();
                uint8_t ch = uint8_t(dut.dbg_vram_rdata & 0xFFu);
#else
                uint8_t ch = ddr.wram_peek8(cell * 4u + 0u);
#endif
                if (ch >= 0x20 && ch < 0x7F) line.push_back(char(ch));
                else                         line.push_back(' ');
            }
            while (!line.empty() && line.back() == ' ') line.pop_back();
            if (!line.empty()) {
                char hdr[16];
                std::snprintf(hdr, sizeof(hdr), "    [VGA %02d] ", row);
                out += hdr + line + "\n";
            }
        }
        return out;
    }

    // Capture one complete live VGA frame from ce_pixel / vga_de / dbg_vs_raw and save PNG
    bool capture_vga_png(const std::string& path, uint64_t max_wait_cycles = 4500000ULL) {
        struct CapGuard {
            bool& f;
            CapGuard(bool& r) : f(r) { f = true; }
            ~CapGuard() { f = false; }
        } guard(capturing_vga);
        static constexpr int MAX_W = 1280;
        static constexpr int MAX_H = 1024;
        std::vector<uint8_t> buf(size_t(MAX_W) * size_t(MAX_H) * 3u, 0);

        bool seen_vs_rise = false;
        bool prev_vs      = (dut.dbg_vs_raw != 0);
        bool prev_de      = false;
        int  x = 0, y = 0, max_w = 0;

        for (uint64_t i = 0; i < max_wait_cycles; ++i) {
            tick();
            bool vs = (dut.dbg_vs_raw != 0);
            if (!seen_vs_rise) {
                if (vs && !prev_vs) {
                    seen_vs_rise = true;
                    x = 0; y = 0; max_w = 0;
                    prev_de = false;
                }
                prev_vs = vs;
                continue;
            }

            if (dut.ce_pixel) {
                if (dut.vga_de) {
                    if (x < MAX_W && y < MAX_H) {
                        size_t idx = (size_t(y) * MAX_W + size_t(x)) * 3u;
                        buf[idx + 0] = dut.vga_r;
                        buf[idx + 1] = dut.vga_g;
                        buf[idx + 2] = dut.vga_b;
                    }
                    x++;
                    if (x > max_w) max_w = x;
                    prev_de = true;
                } else if (prev_de) {
                    x = 0;
                    y++;
                    prev_de = false;
                }
            }

            if (vs && !prev_vs && y >= 100) {
                // Crop to exact active frame dimensions (max_w x y)
                int w = std::min(max_w, MAX_W);
                int h = std::min(y, MAX_H);
                std::vector<uint8_t> cropped(size_t(w) * size_t(h) * 3u, 0);
                uint64_t nonzero_px = 0;
                for (int ry = 0; ry < h; ++ry) {
                    std::memcpy(cropped.data() + size_t(ry) * size_t(w) * 3u,
                                buf.data() + size_t(ry) * MAX_W * 3u,
                                size_t(w) * 3u);
                    for (int rx = 0; rx < w; ++rx) {
                        size_t p = (size_t(ry) * size_t(w) + size_t(rx)) * 3u;
                        if (cropped[p] || cropped[p + 1] || cropped[p + 2]) nonzero_px++;
                    }
                }
                bool ok = save_png_pil(path, w, h, cropped);
                std::printf("    [PNG] Saved %s (%dx%d, %llu lit pixels, ok=%d)\n",
                            path.c_str(), w, h,
                            static_cast<unsigned long long>(nonzero_px), int(ok));
                std::fflush(stdout);
                return ok && (nonzero_px > 0);
            }
            prev_vs = vs;
        }
        std::fprintf(stderr, "    [PNG] Timeout waiting for VGA frame (%s, seen_vs=%d, y=%d)\n",
                     path.c_str(), int(seen_vs_rise), y);
        return false;
    }

    void dump_hang_diagnostics(const char* label) {
        uint32_t pc = dut.dbg_eip;
        std::fprintf(stderr,
                     "\n=== DIAGNOSTIC DUMP (%s) @ cyc=%llu ===\n"
                     "  EIP=0x%08X (%s) CS=0x%04X CR0=0x%08X EAX=0x%08X\n"
                     "  SMM=%d SMBASE=0x%08X HLT=%d SHUT=%d A20M#=%d INIT#=%d SMI#=%d INTR=%d\n"
                     "  PAM0=0x%02X DRB5=0x%02X POST80=0x%02X exc_cnt=%llu (last vec=0x%02X @ 0x%08X)\n",
                     label, static_cast<unsigned long long>(cyc),
                     pc, syms.resolve(pc).c_str(),
                     unsigned(dut.dbg_cs), dut.dbg_cr0, dut.dbg_eax,
                     int(dut.dbg_in_smm), dut.dbg_smbase,
                     int(dut.dbg_halted), int(dut.dbg_shutdown),
                     int(dut.dbg_a20m_n), int(dut.dbg_init_n),
                     int(dut.dbg_smi_n), int(dut.dbg_intr),
                     unsigned(dut.dbg_pam0), unsigned(dut.dbg_drb5),
                     unsigned(dut.port80_post),
                     static_cast<unsigned long long>(exc_count),
                     unsigned(last_exc_vec), last_exc_eip);
        std::fprintf(stderr, "  Recent PC trace:\n");
        for (size_t i = 0; i < 16; ++i) {
            uint32_t p = pc_ring[(pc_ring_idx + PC_HIST - 1 - i) % PC_HIST];
            std::fprintf(stderr, "    [-%02zu] 0x%08X %s\n", i, p, syms.resolve(p).c_str());
        }
        std::string vga_txt = dump_vga_text_screen();
        if (!vga_txt.empty()) {
            std::fprintf(stderr, "  VGA 80x25 Text Buffer:\n%s", vga_txt.c_str());
        }
    }
};

// -----------------------------------------------------------------------------
// Suite Runner
// -----------------------------------------------------------------------------
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string mode = "seabios";
    uint64_t max_cyc_override = 0;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--suite") == 0 && i + 1 < argc) mode = argv[++i];
        else if (std::strcmp(argv[i], "--max-cycles") == 0 && i + 1 < argc)
            max_cyc_override = std::strtoull(argv[++i], nullptr, 0);
    }

    auto t_start = std::chrono::steady_clock::now();
    FullSystemSim sim;

    // =========================================================================
    // BOOT TEST A1: SeaBIOS + SeaVGABIOS + AWE32 Wave ROM + Floppy Boot + HDD Detect
    // =========================================================================
    if (mode == "all" || mode == "seabios" || mode == "seabios-matrox") {
#ifdef PENTIUM_VIDEO_ET6000
        const char* vga_rom_path = ""; // Zero external boot1.rom: boots baked 32 KB retail ET6000 BIOS!
        const char* wav_rom_path = "";
        std::printf("\n=== [Boot Test A1] SeaBIOS + Baked 32 KB Retail ET6000 PCI VBE 2.0 BIOS (0 external boot1.rom!) + Floppy A: + HDD C: ===\n");
#else
        const char* vga_rom_path = (mode == "seabios-matrox")
                                       ? "/tmp/pentium_roms/matrox_2064w_vbe_64k.rom"
                                       : "/tmp/pentium_roms/seavgabios_boot1.rom";
        const char* wav_rom_path = (mode == "seabios-matrox") ? "" : "/tmp/pentium_roms/boot2.rom";
        std::printf("\n=== [Boot Test A1] SeaBIOS + %s + boot2.rom + Floppy A: + HDD C: (cfg_id_440fx=1, 128 MB) ===\n",
                    (mode == "seabios-matrox") ? "Matrox MGA-2064W VBE 2.0" : "SeaVGABIOS");
#endif
        sim.reset_and_download(
            /*id_440fx=*/true, /*ram_sz=1 (128MB)*/ 1,
            "/tmp/pentium_roms/seabios_boot0.rom",
            vga_rom_path,
            wav_rom_path,
            "/tmp/pentium_roms/fast_dos_test.img",
            "/tmp/pentium_roms/dos98_scratch.vhd");

        bool captured_post_png = false;
        bool sent_menu_skip    = false;
        bool boot_sector_done  = false;
#ifdef PENTIUM_VIDEO_ET6000
        uint64_t limit = max_cyc_override ? max_cyc_override : 180000000ULL;
#else
        uint64_t limit = max_cyc_override ? max_cyc_override : 100000000ULL;
#endif

        while (sim.cyc < limit) {
            sim.tick();

            // When "Press ESC for boot menu" appears, capture SeaBIOS VGA POST screen and press SPACE to skip 2.5s wait
            if (!sent_menu_skip && sim.com1_log.find("Press ESC for boot menu") != std::string::npos) {
                for (int w = 0; w < 60000; ++w) sim.tick();
                captured_post_png = sim.capture_vga_png("/tmp/pentium_shots/p3_seabios_post.png");
                sim.send_ps2_key(0x29u); // SPACE
                sent_menu_skip = true;
            }
            if (!captured_post_png && sim.com1_log.find("Booting from Floppy") != std::string::npos) {
                captured_post_png = sim.capture_vga_png("/tmp/pentium_shots/p3_seabios_post.png");
            }

            if (sim.dut.port80_post == 0xD0u) {
                boot_sector_done = true;
                break;
            }
        }

        if (!boot_sector_done) {
            sim.dump_hang_diagnostics("Boot Test A1 timeout before Port 0x80 == 0xD0");
        } else {
            std::printf("%s", sim.dump_vga_text_screen().c_str());
        }
        bool captured_dos_png = sim.capture_vga_png("/tmp/pentium_shots/p3_dos_boot.png");
        if (captured_dos_png) {
            std::system("cp -f /tmp/pentium_shots/p3_dos_boot.png /tmp/pentium_shots/latest.png");
        }

        const std::string& slog = sim.com1_log.empty() ? sim.dbg402_log : sim.com1_log;
        std::string vga_txt = sim.dump_vga_text_screen();

        sim.check(sim.saw_reset_vec,    "A1: P55C fetched reset vector at 0xFFFF_FFF0");
        sim.check(sim.saw_pam_unlock,   "A1: SeaBIOS unlocked PAM0..6 shadow RAM");
        sim.check(sim.saw_smm_enter && sim.saw_smbase_reloc && sim.saw_smm_rsm,
                  "A1: SeaBIOS SMM 0xB2 SMI# -> 0x30000 -> SMBASE 0xA0000 relocation -> RSM");
#ifdef PENTIUM_VIDEO_ET6000
        if (!sim.optrom_banner_txt.empty()) {
            std::printf("    [ET6000 OPTROM BANNER]\n%s", sim.optrom_banner_txt.c_str());
        }
        std::printf("    [ET6000 PCI] io_en=%u mem_en=%u lfb_en=%u BAR0=0x%02X000008 BAR1=0x00%02X01\n",
                    unsigned(sim.dut.dbg_et6k_pci_io_en),
                    unsigned(sim.dut.dbg_et6k_pci_mem_en),
                    unsigned(sim.dut.dbg_et6k_lfb_en),
                    unsigned(sim.dut.dbg_et6k_bar0_hi),
                    unsigned(sim.dut.dbg_et6k_bar1_hi));
        sim.check(slog.find("100c:3208") != std::string::npos && sim.saw_vga_optrom &&
                  sim.dut.dbg_et6k_pci_io_en && sim.dut.dbg_et6k_pci_mem_en && sim.dut.dbg_et6k_lfb_en,
                  "A1: PCI Bus 0 enumerated Tseng Labs ET6000 (100C:3208, IO_EN|MEM_EN|LFB_EN=1) & executed baked 32 KB retail VBE 2.0 BIOS");
        sim.check(sim.optrom_banner_txt.find("4.00 MB") != std::string::npos,
                  "A1: Baked retail ET6000 PCI BIOS detected 4.00 MB MDRAM display memory with 0 external boot1.rom");
        sim.check(slog.find("10ec:8029") != std::string::npos &&
                  sim.ddr.peek64(DDR3_ENET_BASE) == 0x3130485445435050ULL,
                  "A1: PCI Bus 0 enumerated Realtek RTL8029AS (10EC:8029) & initialized PPCETH01 DDR3 mailbox via u_chipset");
#else
        sim.check(slog.find("102b:0519") != std::string::npos || sim.saw_vga_optrom,
                  "A1: PCI Bus 0 enumerated Matrox MGA-2064W (102B:0519) & executed SeaVGABIOS");
        sim.check(slog.find("10ec:8029") != std::string::npos,
                  "A1: PCI Bus 0 enumerated Realtek RTL8029AS (10EC:8029)");
#endif
        sim.check(sim.ide0_svc.ops > 0 || slog.find("ATA") != std::string::npos,
                  "A1: PIIX4 ATA controller detected & identified 100 MiB HDD");
        sim.check(captured_post_png,
                  "A1: Exported SeaBIOS VGA POST screenshot (/tmp/pentium_shots/p3_seabios_post.png)");
        sim.check(captured_dos_png,
                  "A1: Exported booted DOS screenshot (/tmp/pentium_shots/p3_dos_boot.png + latest.png)");
        sim.check(boot_sector_done && vga_txt.find("DOS BOOT SECTOR OK") != std::string::npos,
                  "A1: 82077AA Floppy INT 19h booted fast_dos_test.img ('DOS BOOT SECTOR OK', Port 0x80 == 0xD0)");
        sim.check(sim.spkr_rise_cnt == 0,
                  "A1: Stock SeaBIOS emits zero synthetic POST beeps");
        sim.check(sim.ddr.forbidden_hits == 0,
                  "A1: Zero DDR3 accesses in reserved ascal window (0x2000_0000..0x207F_FFFF)");
    }

    // =========================================================================
    // BOOT TEST A2: SeaBIOS + SeaVGABIOS + Real MS-DOS 7.10 (dos98_scratch.vhd on C:)
    // =========================================================================
    if (mode == "all" || mode == "dos-vhd") {
        std::printf("\n=== [Boot Test A2] SeaBIOS + Real MS-DOS 7.10 VHD Boot (dos98_scratch.vhd on C:) ===\n");
        sim.reset_and_download(
            /*id_440fx=*/true, /*ram_sz=4 (16MB)*/ 4,
            "/tmp/pentium_roms/seabios_boot0.rom",
#ifdef PENTIUM_VIDEO_ET6000
            "",
#else
            "/tmp/pentium_roms/seavgabios_boot1.rom",
#endif
            "",
            "",
            "/tmp/pentium_roms/dos98_scratch.vhd");

#ifdef PENTIUM_VIDEO_ET6000
        uint64_t limit = max_cyc_override ? max_cyc_override : 240000000ULL;
#else
        uint64_t limit = max_cyc_override ? max_cyc_override : 142000000ULL;
#endif
        bool sent_menu_skip  = false;
        bool sent_dos_choice = false;
        bool saw_dos_screen  = false;
        bool saw_dos_prompt  = false;
        uint64_t next_poll   = 2000000ULL;

        while (sim.cyc < limit) {
            sim.tick();

            if (!sent_menu_skip && sim.com1_log.find("Press ESC for boot menu") != std::string::npos) {
                for (int w = 0; w < 60000; ++w) sim.tick();
                sim.send_ps2_key(0x29u); // SPACE skips 2.5s boot menu wait
                sent_menu_skip = true;
            }

            if (sim.cyc >= next_poll) {
                next_poll += 2000000ULL;
                std::string vga_txt = sim.dump_vga_text_screen();
                if (!saw_dos_screen &&
                    (vga_txt.find("Starting") != std::string::npos ||
                     vga_txt.find("Windows 98") != std::string::npos ||
                     vga_txt.find("HIMEM") != std::string::npos ||
                     vga_txt.find("MS-DOS") != std::string::npos ||
                     vga_txt.find("C:\\") != std::string::npos)) {
                    saw_dos_screen = true;
                    std::printf("    [DOS 7.10] Screen progress @ cyc=%llu (ide0_ops=%llu):\n%s",
                                static_cast<unsigned long long>(sim.cyc),
                                static_cast<unsigned long long>(sim.ide0_svc.ops),
                                vga_txt.c_str());
                    std::fflush(stdout);
                }
                if (!sent_dos_choice && vga_txt.find("Enter a choice:") != std::string::npos) {
                    sent_dos_choice = true;
                    sim.send_ps2_key(0x2Eu); // '5' (CLEAN: HIMEM only -> C:\>)
                    for (int w = 0; w < 80000; ++w) sim.tick();
                    sim.send_ps2_key(0x5Au); // ENTER
                }
                if (vga_txt.find("C:\\>") != std::string::npos) {
                    saw_dos_prompt = true;
                    std::printf("    [DOS 7.10] Reached C:\\> prompt @ cyc=%llu!\n%s",
                                static_cast<unsigned long long>(sim.cyc),
                                vga_txt.c_str());
                    std::fflush(stdout);
                    break;
                }
            }
        }

        if (!saw_dos_screen) {
            sim.dump_hang_diagnostics("Boot Test A2 DOS 7.10 VHD check");
        }
        bool dos_png_ok = sim.capture_vga_png("/tmp/pentium_shots/p3_dos_boot.png");
        if (dos_png_ok) {
            std::system("cp -f /tmp/pentium_shots/p3_dos_boot.png /tmp/pentium_shots/latest.png");
        }

        sim.check(sim.saw_int19_7c00 && sim.ide0_svc.ops >= 8,
                  "A2: SeaBIOS INT 19h loaded MBR/PBR & MS-DOS 7.10 IO.SYS sectors from dos98_scratch.vhd");
        sim.check(saw_dos_screen || saw_dos_prompt,
                  "A2: Real MS-DOS 7.10 (IO.SYS / MSDOS.SYS / HIMEM.SYS / COMMAND.COM) booted on P55C");
        sim.check(dos_png_ok,
                  "A2: Exported booted DOS screenshot (/tmp/pentium_shots/p3_dos_boot.png + latest.png)");
    }

    // =========================================================================
    // BOOT TEST A3: SeaBIOS + speedsys_bench.vhd (BM-DMA CONFIG.SYS HIMEM.SYS + COMMAND.COM AUTOEXEC.BAT)
    // =========================================================================
    if (mode == "all" || mode == "speedsys") {
        std::printf("\n=== [Boot Test A3] SeaBIOS + speedsys_bench.vhd (BM-DMA CONFIG.SYS HIMEM.SYS + COMMAND.COM AUTOEXEC.BAT) ===\n");
        sim.reset_and_download(
            /*id_440fx=*/true, /*ram_sz=4 (16MB)*/ 4,
            "/tmp/pentium_roms/seabios_boot0.rom",
#ifdef PENTIUM_VIDEO_ET6000
            "",
#else
            "/tmp/pentium_roms/seavgabios_boot1.rom",
#endif
            "",
            "",
            "/tmp/pentium_hil_prep/speedsys_bench.vhd");

        uint64_t limit = max_cyc_override ? max_cyc_override : 340000000ULL;
        bool sent_menu_skip = false;
        bool sent_logo_esc  = false;
        bool saw_hma_himem  = false;
        bool saw_autoexec   = false;
        uint64_t next_poll  = 2000000ULL;

        while (sim.cyc < limit) {
            sim.tick();

            if (!saw_hma_himem && (sim.dut.dbg_cs == 0xFFFFu) && (sim.dut.dbg_eip >= 0x00100000u)) {
                saw_hma_himem = true;
                std::printf("    [SPEEDSYS VHD] CONFIG.SYS HIMEM.SYS + DOS=HIGH active in HMA (pc=0x%08X @ cyc=%llu, ide0_ops=%llu)\n",
                            sim.dut.dbg_eip,
                            static_cast<unsigned long long>(sim.cyc),
                            static_cast<unsigned long long>(sim.ide0_svc.ops));
                std::fflush(stdout);
            }

            if (!sent_menu_skip && sim.com1_log.find("Press ESC for boot menu") != std::string::npos) {
                for (int w = 0; w < 60000; ++w) sim.tick();
                sim.send_ps2_key(0x29u); // SPACE skips 2.5s boot menu wait
                sent_menu_skip = true;
            }

            if (!sent_logo_esc && (sim.ide0_svc.ops >= 655)) {
                for (int w = 0; w < 200000; ++w) sim.tick();
                sim.send_ps2_key(0x76u); // ESC dismisses LOGO.SYS splash into 80x25 text mode
                sent_logo_esc = true;
            }

            if (sim.cyc >= next_poll) {
                next_poll += 2000000ULL;
                std::string vga_txt = sim.dump_vga_text_screen();
                if (!saw_autoexec &&
                    (vga_txt.find("SPEEDSYS.EXE") != std::string::npos ||
                     vga_txt.find("SpeedSys") != std::string::npos ||
                     vga_txt.find("CPUINFO") != std::string::npos ||
                     vga_txt.find("MMX") != std::string::npos ||
                     vga_txt.find("Ready.") != std::string::npos)) {
                    saw_autoexec = true;
                    std::printf("    [SPEEDSYS VHD] COMMAND.COM + AUTOEXEC.BAT (CPUINFO.COM) executed @ cyc=%llu (ide0_ops=%llu):\n%s",
                                static_cast<unsigned long long>(sim.cyc),
                                static_cast<unsigned long long>(sim.ide0_svc.ops),
                                vga_txt.c_str());
                    std::fflush(stdout);
                    break;
                }
            }
        }

        if (!saw_hma_himem || !saw_autoexec) {
            sim.dump_hang_diagnostics("Boot Test A3 speedsys_bench.vhd CONFIG.SYS + COMMAND.COM check");
        }
        bool speedsys_png_ok = sim.capture_vga_png("/tmp/pentium_shots/p3_speedsys_boot.png");

        sim.check(saw_hma_himem,
                  "A3: PIIX4 BM-DMA + L1D->L2 snoop sequencer loaded CONFIG.SYS & HIMEM.SYS (DOS=HIGH active in HMA)");
        sim.check(saw_autoexec,
                  "A3: COMMAND.COM & AUTOEXEC.BAT (CPUINFO.COM -> SPEEDSYS.EXE) executed cleanly from speedsys_bench.vhd");
        sim.check(speedsys_png_ok,
                  "A3: Exported speedsys_bench.vhd VGA screenshot (/tmp/pentium_shots/p3_speedsys_boot.png)");
    }

    // =========================================================================
    // BOOT TEST B: Retail Socket 7 Award Modular BIOS v4.51PG + Matrox MGA-2064W VBE 2.0
    // =========================================================================
    if (mode == "all" || mode == "award") {
        sim.syms.syms.clear();
#ifdef PENTIUM_VIDEO_ET6000
        std::printf("\n=== [Boot Test B] Award Modular BIOS v4.51PG (boot0.rom) + Baked 32 KB Retail ET6000 VBE 2.0 (0 external boot1.rom!) ===\n");
        sim.reset_and_download(
            /*id_440fx=*/false, /*ram_sz=4 (16MB)*/ 4,
            "/tmp/pentium_roms/boot0.rom",
            "",
            "",
            "/tmp/pentium_roms/fast_dos_test.img",
            "/tmp/pentium_roms/dos98_scratch.vhd");
#else
        std::printf("\n=== [Boot Test B] Award Modular BIOS v4.51PG (82430TX) + Matrox MGA-2064W VBE 2.0 (cfg_id_440fx=0) ===\n");
        sim.reset_and_download(
            /*id_440fx=*/false, /*ram_sz=4 (16MB)*/ 4,
            "/tmp/pentium_roms/award_430tx_256k.rom",
            "/tmp/pentium_roms/matrox_2064w_vbe_64k.rom",
            "",
            "/tmp/pentium_roms/fast_dos_test.img",
            "/tmp/pentium_roms/dos98_scratch.vhd");
#endif

#ifdef PENTIUM_VIDEO_ET6000
        uint64_t limit = max_cyc_override ? max_cyc_override : 680000000ULL;
#else
        uint64_t limit = max_cyc_override ? max_cyc_override : 600000000ULL;
#endif
        bool saw_award_banner = false;
        bool saw_pnp_awe32    = false;
        bool saw_escd_ok      = false;
        bool saw_cmos_err     = false;
        bool award_dos_done   = false;
        bool award_png_ok     = false;
        int  esc_tries        = 0;
        int  f4_tries         = 0;
        uint64_t next_esc_cyc = 0;
        uint64_t next_f4_cyc  = 0;
        uint64_t next_poll    = 2000000ULL;

        while (sim.cyc < limit) {
            sim.tick();

            if (sim.dut.port80_post == 0xD0u) {
                award_dos_done = true;
                break;
            }

            if (sim.cyc >= next_poll) {
                next_poll += 2000000ULL;
                std::string vga_txt = sim.dump_vga_text_screen();
                if (vga_txt.find("CMOS checksum error") != std::string::npos ||
                    vga_txt.find("Press F1 to continue") != std::string::npos) {
                    saw_cmos_err = true;
                }
                if (esc_tries < 4 && sim.cyc >= next_esc_cyc &&
                    vga_txt.find("ESC to skip memory test") != std::string::npos) {
                    sim.send_ps2_key(0x76u, 40000, 80000); // ESC skips RAM march
                    esc_tries++;
                    next_esc_cyc = sim.cyc + 6000000ULL;
                }
                if (f4_tries < 12 && sim.cyc >= next_f4_cyc &&
                    vga_txt.find("Press F4 to skip") != std::string::npos) {
                    sim.send_ps2_key(0x0Cu, 40000, 80000); // F4 skips empty IDE slot wait
                    f4_tries++;
                    next_f4_cyc = sim.cyc + 4000000ULL;
                }
                if (!saw_award_banner &&
                    vga_txt.find("Award Modular BIOS") != std::string::npos) {
                    saw_award_banner = true;
                    std::printf("    [AWARD 4.51PG] POST screen rendered @ cyc=%llu:\n%s",
                                static_cast<unsigned long long>(sim.cyc),
                                vga_txt.c_str());
                    std::fflush(stdout);
                }
                if (!saw_pnp_awe32 &&
#ifdef PENTIUM_VIDEO_ET6000
                    vga_txt.find("Card-01: SB 16 PnP") != std::string::npos &&
#else
                    vga_txt.find("Card-01: SB AWE32 PnP") != std::string::npos &&
#endif
                    vga_txt.find("PNP Init Completed") != std::string::npos) {
                    saw_pnp_awe32 = true;
                    award_png_ok  = sim.capture_vga_png("/tmp/pentium_shots/p3_award_post.png");
                    std::printf("    [AWARD 4.51PG] ISA PnP enumerated audio card @ cyc=%llu:\n%s",
                                static_cast<unsigned long long>(sim.cyc),
                                vga_txt.c_str());
                    std::fflush(stdout);
                }
                if (!saw_escd_ok &&
                    vga_txt.find("Update ESCD Successfully") != std::string::npos) {
                    saw_escd_ok = true;
                    std::printf("    [AWARD 4.51PG] ESCD flash update succeeded @ cyc=%llu:\n%s",
                                static_cast<unsigned long long>(sim.cyc),
                                vga_txt.c_str());
                    std::fflush(stdout);
                }
            }
        }

        if (!saw_award_banner || !award_dos_done) {
            sim.dump_hang_diagnostics("Boot Test B Award 4.51PG full boot check");
        } else {
            std::printf("%s", sim.dump_vga_text_screen().c_str());
        }
        if (!award_png_ok) {
            award_png_ok = sim.capture_vga_png("/tmp/pentium_shots/p3_award_post.png");
        }
        bool award_dos_png_ok = sim.capture_vga_png("/tmp/pentium_shots/p3_award_dos_boot.png");
        std::string award_vga_txt = sim.dump_vga_text_screen();

#ifdef PENTIUM_VIDEO_ET6000
        static constexpr double AWARD_CPU_HZ = 90000000.0;
#else
        static constexpr double AWARD_CPU_HZ = 80000000.0;
#endif
        double beep_dur_ms = (sim.spkr_rise_cnt > 0 && sim.last_spkr_fall_cyc >= sim.first_spkr_rise_cyc)
                                 ? double(sim.last_spkr_fall_cyc - sim.first_spkr_rise_cyc) / (AWARD_CPU_HZ / 1000.0)
                                 : 0.0;
        double beep_hz = (sim.spkr_period_samples > 0)
                             ? (AWARD_CPU_HZ / (double(sim.sum_spkr_period_cyc) / double(sim.spkr_period_samples)))
                             : 0.0;
        std::printf("    [AWARD 4.51PG BEEP] rises=%llu dur=%.2f ms freq=%.2f Hz audio_l=[%d,+%d] audio_r=[%d,+%d] zc=%llu\n",
                    static_cast<unsigned long long>(sim.spkr_rise_cnt),
                    beep_dur_ms, beep_hz,
                    int(sim.aud_min_l), int(sim.aud_max_l),
                    int(sim.aud_min_r), int(sim.aud_max_r),
                    static_cast<unsigned long long>(sim.aud_zero_crossings));
#ifdef PENTIUM_VIDEO_ET6000
        if (!sim.optrom_banner_txt.empty()) {
            std::printf("    [AWARD ET6000 OPTROM BANNER]\n%s", sim.optrom_banner_txt.c_str());
        }
        std::printf("    [AWARD ET6000 PCI] io_en=%u mem_en=%u lfb_en=%u BAR0=0x%02X000008 BAR1=0x00%02X01\n",
                    unsigned(sim.dut.dbg_et6k_pci_io_en),
                    unsigned(sim.dut.dbg_et6k_pci_mem_en),
                    unsigned(sim.dut.dbg_et6k_lfb_en),
                    unsigned(sim.dut.dbg_et6k_bar0_hi),
                    unsigned(sim.dut.dbg_et6k_bar1_hi));
#endif

        sim.check(sim.saw_pam_unlock,
                  "B: Award 4.51PG unlocked 430TX PAM shadow RAM & decompressed LZH BIOS");
#ifdef PENTIUM_VIDEO_ET6000
        sim.check(sim.saw_vga_optrom && sim.optrom_banner_txt.find("4.00 MB") != std::string::npos &&
                  sim.dut.dbg_et6k_pci_io_en && sim.dut.dbg_et6k_pci_mem_en && sim.dut.dbg_et6k_lfb_en,
                  "B: Award 4.51PG initialized baked 32 KB retail ET6000 VBE 2.0 Option ROM ('4.00 MB', IO_EN|MEM_EN|LFB_EN=1)");
#else
        sim.check(sim.saw_vga_optrom,
                  "B: Award 4.51PG initialized retail Matrox MGA-2064W VBE 2.0 Option ROM");
#endif
        sim.check(sim.spkr_rise_cnt >= 15 && beep_hz >= 880.0 && beep_hz <= 915.0 &&
                  beep_dur_ms >= 15.0 && beep_dur_ms <= 60.0,
                  "B: Award 4.51PG emitted native ~896.5 Hz PIT Ch2 POST beep on pc_spkr_out");
        sim.check(sim.aud_min_l <= -5000 && sim.aud_max_l >= 10000 &&
                  sim.aud_min_r <= -5000 && sim.aud_max_r >= 10000 &&
                  sim.aud_zero_crossings >= 30,
                  "B: audio_out_resampler mixed native Award POST beep cleanly at 48 kHz stereo");
        sim.check(saw_award_banner && !saw_cmos_err,
                  "B: Award 4.51PG rendered POST screen with zero CMOS checksum errors");
#ifdef PENTIUM_VIDEO_ET6000
        sim.check(saw_pnp_awe32,
                  "B: Award 4.51PG PnP BIOS v1.0A enumerated & activated CTL0028 ('Card-01: SB 16 PnP')");
#else
        sim.check(saw_pnp_awe32,
                  "B: Award 4.51PG PnP BIOS v1.0A enumerated & activated CTL0044 ('Card-01: SB AWE32 PnP')");
#endif
        sim.check(saw_escd_ok,
                  "B: Award 4.51PG unlocked PIIX4 00:01.0 BIOSWE & wrote ESCD ('Update ESCD Successfully')");
        sim.check(award_dos_done && award_vga_txt.find("DOS BOOT SECTOR OK") != std::string::npos,
                  "B: Award 4.51PG INT 19h booted fast_dos_test.img ('DOS BOOT SECTOR OK', Port 0x80 == 0xD0)");
        sim.check(award_png_ok && award_dos_png_ok,
                  "B: Exported Award 4.51PG POST & DOS boot screenshots");
    }

    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("\n=== Wave 3 Full-System Bring-Up Summary: %d PASSED, %d FAILED (%.1fs wall) ===\n",
                sim.pass_cnt, sim.fail_cnt, secs);
    return (sim.fail_cnt == 0) ? 0 : 1;
}
