// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Self-checking Verilator testbench for Track P1C (Intel 430TX + PIIX4).
// Reference: Intel 82439TX (290559-001), Intel PIIX4 (290562-001),
//            SFF-8038i Rev 1.0, ATA/ATAPI-4 (NCITS 317-1998).

#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <vector>
#include <unordered_map>
#include <deque>
#include "Vtb_chipset_wrap.h"
#include "verilated.h"

static constexpr uint32_t DDR3_ASCAL_LO = 0x04000000u;
static constexpr uint32_t DDR3_ASCAL_HI = 0x040FFFFFu;
static constexpr uint32_t DDR3_BIOS_BASE = 0x04900000u;
static constexpr uint32_t DDR3_DRAM_BASE = 0x06000000u;

struct DdrBeat {
    uint64_t data;
};

struct ChipsetEnv {
    Vtb_chipset_wrap dut;
    uint64_t cycle = 0;
    int pass_cnt = 0;
    int fail_cnt = 0;

    // Sparse 64-bit DDR3 backing store
    std::unordered_map<uint32_t, uint64_t> ddr3;
    std::deque<DdrBeat> ddr_rd_q;
    int ddr_rd_delay = 0;
    uint64_t ddr_req_cnt = 0;
    uint32_t last_ddr_addr = 0;
    bool last_ddr_we = false;

    // Virtual disk images: HDD 0 (.vhd 512B sectors) & CD-ROM 2 (.iso 2048B blocks = 4x512B)
    std::vector<uint8_t> hdd0;
    std::vector<uint8_t> iso2;
    std::vector<uint8_t> toc2;
    uint32_t             cdda2_base_lba = 0;
    std::vector<uint8_t> cdda2;
    std::vector<std::pair<int16_t, int16_t>> cdda_pushed;
    uint32_t             cdda_flush_cnt = 0;

    // HPS block transfer state machines for channels 0 and 2
    struct HpsCh {
        int active = 0; // 0=idle, 1=rd, 2=wr
        uint32_t lba = 0;
        int word_idx = 0;
        int phase = 0;
    } hps_ch[4];

    // External PCI mock target (00:09.0 Matrox MGA-2064W) & Legacy VGA memory
    uint32_t mga_cfg[64] = {};
    uint32_t mga_mmio_reg = 0x12345678u;
    uint32_t vga_mem[16] = {};

    // External ISA mock device for 8237A DMA test
    std::vector<uint8_t> isa_dma_src;
    std::vector<uint8_t> isa_dma_dst;
    size_t isa_dma_rd_pos = 0;
    bool isa_dma_tc_seen = false;
    bool isa_drive_drq1 = false;
    bool isa_drive_drq5 = false;

    // Snoop monitor & dirty-hit injector
    uint64_t snoop_count = 0;
    uint64_t snoop_inv_count = 0;
    bool inject_dirty_snoop = false;
    uint32_t dirty_snoop_line = 0;
    bool dirty_wb_pending = false;
    int dirty_wb_countdown = 0;

    ChipsetEnv() {
        dut.clk_cpu = 0; dut.pci_ce = 0; dut.rst = 0; dut.por_rst = 0; dut.fdd0_present = 1;
        dut.cfg_id_440fx = 0; dut.cfg_ram_sz = 0; dut.cfg_sharefs_en = 1;
        dut.hps_rtc[0] = 0; dut.hps_rtc[1] = 0; dut.hps_rtc[2] = 0;
        dut.bio_download = 0; dut.bio_index = 0; dut.bio_wr = 0; dut.bio_addr = 0; dut.bio_dout = 0;
        dut.ide_img_mounted = 0; dut.ide_img_readonly = 0;
        dut.ide_img_size_0 = 0; dut.ide_img_size_2 = 0;
        dut.ide_sd_ack = 0;
        dut.ide_sd_buff_addr_0 = 0; dut.ide_sd_buff_dout_0 = 0; dut.ide_sd_buff_wr_0 = 0;
        dut.ide_sd_buff_addr_2 = 0; dut.ide_sd_buff_dout_2 = 0; dut.ide_sd_buff_wr_2 = 0;
        dut.h_valid = 0; dut.h_is_io = 0; dut.h_is_code = 0; dut.h_is_special = 0;
        dut.h_special_cyc = 0; dut.h_smiact_n = 1; dut.h_we = 0; dut.h_lock = 0;
        dut.h_burst4 = 0; dut.h_addr = 0; dut.h_wdata = 0; dut.h_be = 0;
        dut.sn_ready = 1; dut.sn_hit_dirty = 0; dut.sn_wb_done = 0;
        dut.pt_devsel = 0; dut.pt_ready = 0; dut.pt_rdata = 0xFFFFFFFFu;
        dut.pbm_valid = 0; dut.pbm_we = 0; dut.pbm_addr = 0; dut.pbm_wdata = 0; dut.pbm_be = 0;
        dut.pirq_n = 0xF;
        dut.isa_claim = 0; dut.isa_iochrdy = 1; dut.isa_iochk_n = 1;
        dut.isa_rdata = 0xFFFFFFFFu; dut.isa_irq = 0; dut.isa_drq = 0;
        dut.ddr_ready = 1; dut.ddr_rvalid = 0; dut.ddr_rdata = 0;
        dut.nic_ddr_valid = 0; dut.nic_ddr_we = 0; dut.nic_ddr_addr = 0;
        dut.nic_ddr_wdata = 0; dut.nic_ddr_be = 0;
        dut.cdda_need_data = 1; dut.cdda_fifo_empty = 1;

        // Populate mock Matrox 00:09.0 PCI config
        mga_cfg[0] = 0x0519102Bu; // VID=102B, DID=0519
        mga_cfg[2] = 0x03000001u; // VGA controller
        mga_cfg[4] = 0xE0000000u; // BAR0 MMIO

        // Create 64 KB HDD0 image (128 sectors) with deterministic pattern
        hdd0.resize(128 * 512);
        for (size_t i = 0; i < hdd0.size(); i++) {
            hdd0[i] = static_cast<uint8_t>((i * 37u + (i >> 9) * 13u + 0xA5u) & 0xFFu);
        }

        // Create 64 KB ISO2 image (32 x 2048B CD-ROM blocks = 128 x 512B sectors)
        iso2.resize(32 * 2048);
        for (size_t i = 0; i < iso2.size(); i++) {
            iso2[i] = static_cast<uint8_t>(((i >> 11) * 53u + (i & 0x7FFu) * 7u + 0x5Au) & 0xFFu);
        }
    }

    void check(bool cond, const char* name) {
        if (cond) {
            pass_cnt++;
        } else {
            fail_cnt++;
            std::printf("FAIL [cycle %llu]: %s\n", (unsigned long long)cycle, name);
        }
    }

    uint64_t ddr_peek64(uint32_t word_addr) {
        auto it = ddr3.find(word_addr);
        return (it == ddr3.end()) ? 0ULL : it->second;
    }

    void ddr_poke64(uint32_t word_addr, uint64_t val) {
        ddr3[word_addr] = val;
    }

    uint32_t dram_peek32(uint32_t byte_addr) {
        uint64_t q = ddr_peek64(DDR3_DRAM_BASE + (byte_addr >> 3));
        return (byte_addr & 4u) ? static_cast<uint32_t>(q >> 32) : static_cast<uint32_t>(q);
    }

    void dram_poke32(uint32_t byte_addr, uint32_t val) {
        uint32_t w = DDR3_DRAM_BASE + (byte_addr >> 3);
        uint64_t q = ddr_peek64(w);
        if (byte_addr & 4u) q = (q & 0x00000000FFFFFFFFULL) | (uint64_t(val) << 32);
        else                q = (q & 0xFFFFFFFF00000000ULL) | uint64_t(val);
        ddr3[w] = q;
    }

    uint8_t dram_peek8(uint32_t byte_addr) {
        uint64_t q = ddr_peek64(DDR3_DRAM_BASE + (byte_addr >> 3));
        return static_cast<uint8_t>((q >> ((byte_addr & 7u) * 8u)) & 0xFFu);
    }

    void step_hps_ch(int ch, std::vector<uint8_t>& img,
                     uint8_t sd_rd, uint8_t sd_wr, uint32_t sd_lba, uint16_t sd_din,
                     uint8_t& sd_ack_bit, uint16_t& buff_addr, uint16_t& buff_dout, uint8_t& buff_wr) {
        HpsCh& st = hps_ch[ch];
        buff_wr = 0;

        if (st.active == 0) {
            sd_ack_bit = 0;
            if (sd_rd) {
                st.active = 1;
                st.lba = sd_lba;
                st.word_idx = 0;
                st.phase = 0;
                sd_ack_bit = 1;
            } else if (sd_wr) {
                st.active = 2;
                st.lba = sd_lba;
                st.word_idx = 0;
                st.phase = 0;
                sd_ack_bit = 1;
                buff_addr = 0;
            }
        } else if (st.active == 1) {
            // HPS -> FPGA read sector (256 x 16-bit words)
            sd_ack_bit = 1;
            if (st.word_idx < 256) {
                uint16_t w = 0;
                if (ch == 2 && st.lba >= 0xC0000000u) {
                    if (!toc2.empty() && toc2[3] == 1u) {
                        uint8_t win[1024] = {};
                        auto put_addr = [&](uint8_t* d, bool msf, uint32_t lba, uint32_t msf_off = 150u) {
                            if (msf) {
                                uint32_t a = lba + msf_off;
                                d[0] = 0u;
                                d[1] = static_cast<uint8_t>(a / 4500u);
                                d[2] = static_cast<uint8_t>((a / 75u) % 60u);
                                d[3] = static_cast<uint8_t>(a % 75u);
                            } else {
                                d[0] = static_cast<uint8_t>((lba >> 24) & 0xFFu);
                                d[1] = static_cast<uint8_t>((lba >> 16) & 0xFFu);
                                d[2] = static_cast<uint8_t>((lba >> 8) & 0xFFu);
                                d[3] = static_cast<uint8_t>(lba & 0xFFu);
                            }
                        };
                        auto get_trk = [&](int idx, uint8_t& ctl, uint32_t& tlba) {
                            const uint8_t* e = &toc2[8 + idx * 8];
                            ctl  = e[0];
                            tlba = (uint32_t(e[5]) << 16) | (uint32_t(e[6]) << 8) | uint32_t(e[7]);
                        };
                        int n = int(toc2[1]);
                        uint32_t op = (st.lba >> 28) & 0xFu;
                        size_t byte_off = size_t(st.word_idx) * 2u;
                        if (op == 0xCu) {
                            int sub       = int(st.lba & 1u);
                            int start_trk = int((st.lba >> 1) & 0xFFu);
                            int tfmt      = int((st.lba >> 9) & 0x03u);
                            bool msf      = (((st.lba >> 11) & 1u) != 0u);
                            uint16_t words = 0;
                            if (tfmt == 1) {
                                uint8_t ctl = 0x14; uint32_t tlba = 0;
                                get_trk(0, ctl, tlba);
                                win[0] = 0; win[1] = 10; win[2] = 1; win[3] = 1;
                                win[5] = ctl; win[6] = 1;
                                put_addr(win + 8, msf, tlba);
                                words = 6;
                            } else if (start_trk != 0xAA && start_trk > n) {
                                words = 0xFFFFu;
                            } else {
                                int sidx = (start_trk == 0xAA) ? n : ((start_trk <= 1) ? 0 : (start_trk - 1));
                                int cnt = 0;
                                for (int i = sidx; i <= n; ++i, ++cnt) {
                                    uint8_t ctl = 0x14; uint32_t tlba = 0;
                                    get_trk(i, ctl, tlba);
                                    uint8_t* d = win + 4 + cnt * 8;
                                    d[1] = ctl;
                                    d[2] = static_cast<uint8_t>((i == n) ? 0xAA : (i + 1));
                                    put_addr(d + 4, msf, tlba);
                                }
                                uint16_t dlen = static_cast<uint16_t>(2 + cnt * 8);
                                win[0] = static_cast<uint8_t>(dlen >> 8);
                                win[1] = static_cast<uint8_t>(dlen & 0xFFu);
                                win[2] = 1;
                                win[3] = static_cast<uint8_t>(n);
                                words  = static_cast<uint16_t>((4 + cnt * 8) / 2);
                            }
                            win[1020] = static_cast<uint8_t>(words & 0xFFu);
                            win[1021] = static_cast<uint8_t>(words >> 8);
                            win[1022] = 0x5Au; win[1023] = 0xA5u;
                            byte_off += size_t(sub) * 512u;
                        } else if (op == 0xDu) {
                            uint32_t dlba = st.lba & 0xFFFFFFu;
                            bool fmt01    = (((st.lba >> 24) & 1u) != 0u);
                            bool msf      = (((st.lba >> 25) & 1u) != 0u);
                            bool subq_en  = (((st.lba >> 26) & 1u) != 0u);
                            uint8_t cur_ctl = 0x14, cur_trk = 1;
                            uint32_t t_st = 0;
                            for (int i = 0; i < n; ++i) {
                                uint8_t ctl = 0; uint32_t tlba = 0;
                                get_trk(i, ctl, tlba);
                                if (dlba >= tlba) { cur_ctl = ctl; cur_trk = static_cast<uint8_t>(i + 1); t_st = tlba; }
                            }
                            uint16_t words = 2;
                            if (subq_en) {
                                win[3] = fmt01 ? 0x0Cu : 0x14u;
                                if (fmt01) {
                                    win[4] = 0x01u; win[5] = cur_ctl; win[6] = cur_trk; win[7] = 0x01u;
                                    put_addr(win + 8, msf, dlba, 150u);
                                    put_addr(win + 12, msf, (dlba >= t_st) ? (dlba - t_st) : 0u, 0u);
                                    words = 8;
                                } else {
                                    words = 12;
                                }
                            }
                            win[508] = static_cast<uint8_t>(words & 0xFFu);
                            win[509] = static_cast<uint8_t>(words >> 8);
                            win[510] = 0x5Au; win[511] = 0xA5u;
                        } else if (op == 0xEu) {
                            int end_trk   = int(st.lba & 0xFFu);
                            int start_trk = int((st.lba >> 8) & 0xFFu);
                            uint32_t st_lba = 0, end_lba = 0;
                            if (start_trk >= 1 && start_trk <= n) {
                                uint8_t ctl = 0;
                                get_trk(start_trk - 1, ctl, st_lba);
                                int eidx = (end_trk <= 0 || end_trk > n) ? n : end_trk;
                                get_trk(eidx, ctl, end_lba);
                            }
                            win[0] = static_cast<uint8_t>(st_lba & 0xFFu);
                            win[1] = static_cast<uint8_t>((st_lba >> 8) & 0xFFu);
                            win[2] = static_cast<uint8_t>((st_lba >> 16) & 0xFFu);
                            win[4] = static_cast<uint8_t>(end_lba & 0xFFu);
                            win[5] = static_cast<uint8_t>((end_lba >> 8) & 0xFFu);
                            win[6] = static_cast<uint8_t>((end_lba >> 16) & 0xFFu);
                            win[510] = 0x5Au; win[511] = 0xA5u;
                        }
                        if (byte_off + 1 < sizeof(win)) {
                            w = uint16_t(win[byte_off]) | (uint16_t(win[byte_off + 1]) << 8);
                        }
                    }
                } else if (ch == 2 && st.lba >= 0x80000000u) {
                    uint64_t aoff  = uint64_t(st.lba - 0x80000000u) * 512ULL + uint64_t(st.word_idx) * 2ULL;
                    uint32_t frame = static_cast<uint32_t>(aoff / 2560ULL);
                    uint32_t foff  = static_cast<uint32_t>(aoff % 2560ULL);
                    if (foff >= 2352u) {
                        w = 0xBEEFu; // Sentinel in 208B sub-block padding (must never be pushed)
                    } else if (frame >= cdda2_base_lba) {
                        size_t idx = size_t(frame - cdda2_base_lba) * 2352u + foff;
                        if (idx + 1 < cdda2.size()) {
                            w = uint16_t(cdda2[idx]) | (uint16_t(cdda2[idx + 1]) << 8);
                        }
                    }
                } else {
                    size_t off = size_t(st.lba) * 512u + size_t(st.word_idx) * 2u;
                    if (off + 1 < img.size()) {
                        w = uint16_t(img[off]) | (uint16_t(img[off + 1]) << 8);
                    }
                }
                buff_addr = static_cast<uint16_t>(st.word_idx);
                buff_dout = w;
                buff_wr   = 1;
                st.word_idx++;
            } else {
                sd_ack_bit = 0;
                st.active  = 0;
            }
        } else if (st.active == 2) {
            // FPGA -> HPS write sector (256 x 16-bit words, 2-cycle read latency per word)
            sd_ack_bit = 1;
            if (st.word_idx < 256) {
                buff_addr = static_cast<uint16_t>(st.word_idx);
                if (st.phase == 0) {
                    st.phase = 1;
                } else {
                    size_t off = size_t(st.lba) * 512u + size_t(st.word_idx) * 2u;
                    if (off + 1 < img.size()) {
                        img[off]     = static_cast<uint8_t>(sd_din & 0xFFu);
                        img[off + 1] = static_cast<uint8_t>((sd_din >> 8) & 0xFFu);
                    }
                    st.phase = 0;
                    st.word_idx++;
                    if (st.word_idx < 256) buff_addr = static_cast<uint16_t>(st.word_idx);
                }
            } else {
                sd_ack_bit = 0;
                st.active  = 0;
            }
        }
    }

    void tick() {
        // 80 MHz clk_cpu with 2:1 40 MHz pci_ce
        dut.pci_ce = ((cycle & 1ULL) == 0) ? 1 : 0;

        // Combinational pre-edge device responses
        // 1. External PCI target mock (00:09.0 Matrox + VGA A0000..BFFFF + BAR0 0xE0000000)
        dut.pt_devsel = 0;
        dut.pt_ready  = 0;
        dut.pt_rdata  = 0xFFFFFFFFu;
        if (dut.pm_valid) {
            if (dut.pm_space == 0 && dut.pm_bdf == 0x0048u) {
                dut.pt_devsel = 1;
                dut.pt_ready  = 1;
                dut.pt_rdata  = mga_cfg[(dut.pm_addr >> 2) & 0x3Fu];
            } else if (dut.pm_space == 1 && (dut.pm_addr & 0xFFFF0000u) == 0xE0000000u) {
                dut.pt_devsel = 1;
                dut.pt_ready  = 1;
                dut.pt_rdata  = mga_mmio_reg;
            } else if (dut.pm_space == 1 && dut.pm_addr >= 0x000A0000u && dut.pm_addr < 0x000B0000u) {
                dut.pt_devsel = 1;
                dut.pt_ready  = 1;
                dut.pt_rdata  = vga_mem[(dut.pm_addr >> 2) & 0xFu];
            }
        }

        // 2. ISA slave DMA mock (Ch1 8-bit & Ch5 16-bit)
        dut.isa_drq = (isa_drive_drq1 ? (1u << 1) : 0u) | (isa_drive_drq5 ? (1u << 5) : 0u);
        dut.isa_claim = 0;
        dut.isa_rdata = 0xFFFFFFFFu;
        if (dut.isa_aen && ((dut.isa_dack & (1u << 1)) || (dut.isa_dack & (1u << 5))) && dut.isa_ior) {
            uint32_t d = 0;
            if (dut.isa_dack & (1u << 1)) {
                d = (isa_dma_rd_pos < isa_dma_src.size()) ? isa_dma_src[isa_dma_rd_pos] : 0u;
            } else {
                uint8_t lo = (isa_dma_rd_pos < isa_dma_src.size()) ? isa_dma_src[isa_dma_rd_pos] : 0u;
                uint8_t hi = (isa_dma_rd_pos + 1 < isa_dma_src.size()) ? isa_dma_src[isa_dma_rd_pos + 1] : 0u;
                d = uint32_t(lo) | (uint32_t(hi) << 8);
            }
            dut.isa_claim = 1;
            dut.isa_rdata = d;
        }

        // 3. Snoop response
        dut.sn_ready     = 1;
        dut.sn_hit_dirty = 0;
        dut.sn_wb_done   = 0;
        if (dut.sn_valid && inject_dirty_snoop && (dut.sn_addr == dirty_snoop_line)) {
            dut.sn_hit_dirty = 1;
            dirty_wb_pending = true;
            dirty_wb_countdown = 4;
            inject_dirty_snoop = false;
        }
        if (dirty_wb_pending) {
            if (dirty_wb_countdown > 0) {
                dirty_wb_countdown--;
            } else {
                dut.sn_wb_done = 1;
                dirty_wb_pending = false;
            }
        }

        // 4. DDR3 ready (rvalid/rdata updated synchronously after posedge)
        dut.ddr_ready = 1;

        dut.clk_cpu = 0;
        dut.eval();

        // Sample outputs on rising edge
        bool pci_wr_mga_cfg = dut.pci_ce && dut.pm_valid && dut.pm_we && dut.pm_space == 0 && dut.pm_bdf == 0x0048u;
        bool pci_wr_mga_mem = dut.pci_ce && dut.pm_valid && dut.pm_we && dut.pm_space == 1 && (dut.pm_addr & 0xFFFF0000u) == 0xE0000000u;
        bool pci_wr_vga     = dut.pci_ce && dut.pm_valid && dut.pm_we && dut.pm_space == 1 && dut.pm_addr >= 0x000A0000u && dut.pm_addr < 0x000B0000u;
        uint32_t pm_addr_lat = dut.pm_addr, pm_wdata_lat = dut.pm_wdata;
        uint8_t  pm_be_lat   = dut.pm_be;

        bool isa_dma_ior_lat = dut.pci_ce && dut.isa_aen && dut.isa_ior && (dut.isa_dack != 0);
        bool isa_dma_iow_lat = dut.pci_ce && dut.isa_aen && dut.isa_iow && (dut.isa_dack != 0);
        uint8_t  isa_dack_lat = dut.isa_dack;
        uint32_t isa_wdata_lat = dut.isa_wdata;
        bool     isa_tc_lat = dut.isa_tc;

        bool sn_v_lat = dut.sn_valid;
        bool sn_i_lat = dut.sn_inv;

        bool ddr_v_lat = dut.ddr_valid && dut.ddr_ready;
        bool ddr_we_lat = dut.ddr_we;
        uint32_t ddr_a_lat = dut.ddr_addr;
        uint64_t ddr_w_lat = dut.ddr_wdata;
        uint8_t  ddr_be_lat = dut.ddr_be;
        uint8_t  ddr_bc_lat = dut.ddr_burstcnt;
        bool ddr_pop = (dut.ddr_rvalid != 0);
        bool cdda_push_lat = (dut.cdda_push != 0);
        bool cdda_fl_lat   = (dut.cdda_flush != 0);
        int16_t cdda_l_lat = static_cast<int16_t>(dut.cdda_left);
        int16_t cdda_r_lat = static_cast<int16_t>(dut.cdda_right);

        dut.clk_cpu = 1;
        dut.eval();
        cycle++;

        // Post-edge updates
        if (cdda_fl_lat) cdda_flush_cnt++;
        if (cdda_push_lat) cdda_pushed.emplace_back(cdda_l_lat, cdda_r_lat);
        if (sn_v_lat) {
            snoop_count++;
            if (sn_i_lat) snoop_inv_count++;
        }

        if (pci_wr_mga_cfg) {
            uint32_t idx = (pm_addr_lat >> 2) & 0x3Fu;
            if (idx >= 4) {
                uint32_t mask = 0;
                for (int b = 0; b < 4; b++) if (pm_be_lat & (1u << b)) mask |= (0xFFu << (b * 8));
                mga_cfg[idx] = (mga_cfg[idx] & ~mask) | (pm_wdata_lat & mask);
            }
        }
        if (pci_wr_mga_mem) {
            uint32_t mask = 0;
            for (int b = 0; b < 4; b++) if (pm_be_lat & (1u << b)) mask |= (0xFFu << (b * 8));
            mga_mmio_reg = (mga_mmio_reg & ~mask) | (pm_wdata_lat & mask);
        }
        if (pci_wr_vga) {
            uint32_t idx = (pm_addr_lat >> 2) & 0xFu;
            uint32_t mask = 0;
            for (int b = 0; b < 4; b++) if (pm_be_lat & (1u << b)) mask |= (0xFFu << (b * 8));
            vga_mem[idx] = (vga_mem[idx] & ~mask) | (pm_wdata_lat & mask);
        }

        if (isa_dma_ior_lat) {
            if (isa_dack_lat & (1u << 1)) isa_dma_rd_pos += 1;
            if (isa_dack_lat & (1u << 5)) isa_dma_rd_pos += 2;
            if (isa_tc_lat) {
                isa_dma_tc_seen = true;
                isa_drive_drq1 = false;
                isa_drive_drq5 = false;
            }
        }
        if (isa_dma_iow_lat) {
            if (isa_dack_lat & (1u << 1)) {
                isa_dma_dst.push_back(static_cast<uint8_t>(isa_wdata_lat & 0xFFu));
            }
            if (isa_dack_lat & (1u << 5)) {
                isa_dma_dst.push_back(static_cast<uint8_t>(isa_wdata_lat & 0xFFu));
                isa_dma_dst.push_back(static_cast<uint8_t>((isa_wdata_lat >> 8) & 0xFFu));
            }
            if (isa_tc_lat) {
                isa_dma_tc_seen = true;
                isa_drive_drq1 = false;
                isa_drive_drq5 = false;
            }
        }

        if (ddr_pop) ddr_rd_q.pop_front();
        if (ddr_rd_delay > 0) ddr_rd_delay--;

        if (ddr_v_lat) {
            ddr_req_cnt++;
            last_ddr_addr = ddr_a_lat;
            last_ddr_we   = ddr_we_lat;
            // Hard invariant: never touch ascal forbidden DDR3 range
            if (ddr_a_lat >= DDR3_ASCAL_LO && ddr_a_lat <= DDR3_ASCAL_HI) {
                check(false, "DDR3 accessed forbidden ascal framebuffer range!");
            }
            if (ddr_we_lat) {
                uint64_t cur = ddr_peek64(ddr_a_lat);
                uint64_t mask = 0;
                for (int b = 0; b < 8; b++) if (ddr_be_lat & (1u << b)) mask |= (0xFFULL << (b * 8));
                ddr3[ddr_a_lat] = (cur & ~mask) | (ddr_w_lat & mask);
            } else {
                int cnt = (ddr_bc_lat == 0) ? 1 : int(ddr_bc_lat);
                for (int i = 0; i < cnt; i++) {
                    ddr_rd_q.push_back({ddr_peek64(ddr_a_lat + uint32_t(i))});
                }
                ddr_rd_delay = 1;
            }
        }

        // Synchronous registered DDR3 read response outputs (valid after posedge)
        if (!ddr_rd_q.empty() && ddr_rd_delay == 0) {
            dut.ddr_rvalid = 1;
            dut.ddr_rdata  = ddr_rd_q.front().data;
        } else {
            dut.ddr_rvalid = 0;
            dut.ddr_rdata  = 0;
        }
        dut.eval();

        // Advance HPS virtual block channels 0 & 2
        uint8_t ack0 = (dut.ide_sd_ack >> 0) & 1u;
        uint8_t ack2 = (dut.ide_sd_ack >> 2) & 1u;
        uint16_t a0 = dut.ide_sd_buff_addr_0, d0 = dut.ide_sd_buff_dout_0; uint8_t w0 = 0;
        uint16_t a2 = dut.ide_sd_buff_addr_2, d2 = dut.ide_sd_buff_dout_2; uint8_t w2 = 0;
        step_hps_ch(0, hdd0, dut.ide_sd_rd_0, dut.ide_sd_wr_0, dut.ide_sd_lba_0, dut.ide_sd_buff_din_0, ack0, a0, d0, w0);
        step_hps_ch(2, iso2, dut.ide_sd_rd_2, dut.ide_sd_wr_2, dut.ide_sd_lba_2, dut.ide_sd_buff_din_2, ack2, a2, d2, w2);
        dut.ide_sd_ack         = (ack0 << 0) | (ack2 << 2);
        dut.ide_sd_buff_addr_0 = a0; dut.ide_sd_buff_dout_0 = d0; dut.ide_sd_buff_wr_0 = w0;
        dut.ide_sd_buff_addr_2 = a2; dut.ide_sd_buff_dout_2 = d2; dut.ide_sd_buff_wr_2 = w2;
    }

    void reset(uint8_t ram_sz = 3, uint8_t id_440fx = 0, uint64_t rtc_lo = 0, bool is_por = true, bool fdd0 = true) {
        dut.rst          = 1;
        dut.por_rst      = is_por ? 1 : 0;
        dut.fdd0_present = fdd0 ? 1 : 0;
        dut.cfg_ram_sz   = ram_sz;
        dut.cfg_id_440fx = id_440fx;
        dut.hps_rtc[0]   = static_cast<uint32_t>(rtc_lo & 0xFFFFFFFFULL);
        dut.hps_rtc[1]   = static_cast<uint32_t>((rtc_lo >> 32) & 0xFFFFFFFFULL);
        dut.hps_rtc[2]   = 0;
        for (int i = 0; i < 8; i++) tick();
        dut.rst     = 0;
        dut.por_rst = 0;
        // Let 1024-cycle PCI cfg & 768-cycle CMOS/SPD hardware sweeps finish
        for (int i = 0; i < 1050; i++) tick();
    }

    // Host bus helpers
    void host_idle() {
        dut.h_valid = 0; dut.h_is_io = 0; dut.h_is_code = 0;
        dut.h_is_special = 0; dut.h_special_cyc = 0;
        dut.h_we = 0; dut.h_burst4 = 0; dut.h_addr = 0; dut.h_wdata = 0; dut.h_be = 0;
    }

    void wait_host_ready() {
        int guard = 0;
        while (!dut.h_ready && guard++ < 5000) tick();
        if (guard >= 5000) check(false, "host_rsp.ready timeout");
    }

    void mem_write64(uint32_t addr, uint64_t data, uint8_t be = 0xFF, bool smi = false) {
        wait_host_ready();
        dut.h_valid    = 1;
        dut.h_is_io    = 0;
        dut.h_is_code  = 0;
        dut.h_smiact_n = smi ? 0 : 1;
        dut.h_we       = 1;
        dut.h_burst4   = 0;
        dut.h_addr     = addr;
        dut.h_wdata    = data;
        dut.h_be       = be;
        tick();
        host_idle();
        wait_host_ready();
        dut.h_smiact_n = 1;
    }

    void mem_write8(uint32_t addr, uint8_t val, bool smi = false) {
        uint8_t lane = addr & 7u;
        mem_write64(addr & ~7u, uint64_t(val) << (lane * 8u), uint8_t(1u << lane), smi);
    }

    void mem_write32(uint32_t addr, uint32_t val, bool smi = false) {
        bool hi = (addr & 4u) != 0;
        mem_write64(addr & ~7u, hi ? (uint64_t(val) << 32) : uint64_t(val), hi ? 0xF0 : 0x0F, smi);
    }

    uint64_t mem_read64(uint32_t addr, uint8_t be = 0xFF, bool smi = false, bool is_code = false, bool* out_ken_n = nullptr) {
        wait_host_ready();
        dut.h_valid    = 1;
        dut.h_is_io    = 0;
        dut.h_is_code  = is_code ? 1 : 0;
        dut.h_smiact_n = smi ? 0 : 1;
        dut.h_we       = 0;
        dut.h_burst4   = 0;
        dut.h_addr     = addr;
        dut.h_be       = be;
        tick();
        host_idle();
        int guard = 0;
        while (!dut.h_rvalid && guard++ < 5000) tick();
        uint64_t r = dut.h_rdata;
        if (out_ken_n) *out_ken_n = (dut.h_ken_n != 0);
        if (guard >= 5000) check(false, "mem_read64 rvalid timeout");
        tick();
        dut.h_smiact_n = 1;
        return r;
    }

    uint32_t mem_read32(uint32_t addr, bool smi = false, bool is_code = false, bool* out_ken_n = nullptr) {
        bool hi = (addr & 4u) != 0;
        uint64_t q = mem_read64(addr & ~7u, hi ? 0xF0 : 0x0F, smi, is_code, out_ken_n);
        return hi ? static_cast<uint32_t>(q >> 32) : static_cast<uint32_t>(q);
    }

    uint8_t mem_read8(uint32_t addr, bool smi = false, bool is_code = false) {
        uint8_t lane = addr & 7u;
        uint64_t q = mem_read64(addr & ~7u, uint8_t(1u << lane), smi, is_code);
        return static_cast<uint8_t>((q >> (lane * 8u)) & 0xFFu);
    }

    void io_write(uint16_t port, uint32_t val, int bytes) {
        wait_host_ready();
        uint8_t lane = port & 7u;
        uint8_t be = 0;
        for (int i = 0; i < bytes; i++) be |= uint8_t(1u << (lane + i));
        dut.h_valid  = 1;
        dut.h_is_io  = 1;
        dut.h_we     = 1;
        dut.h_addr   = port;
        dut.h_wdata  = uint64_t(val) << (lane * 8u);
        dut.h_be     = be;
        tick();
        host_idle();
        wait_host_ready();
    }

    uint32_t io_read(uint16_t port, int bytes) {
        wait_host_ready();
        uint8_t lane = port & 7u;
        uint8_t be = 0;
        for (int i = 0; i < bytes; i++) be |= uint8_t(1u << (lane + i));
        dut.h_valid  = 1;
        dut.h_is_io  = 1;
        dut.h_we     = 0;
        dut.h_addr   = port;
        dut.h_be     = be;
        tick();
        host_idle();
        int guard = 0;
        while (!dut.h_rvalid && guard++ < 5000) tick();
        uint64_t r = dut.h_rdata;
        if (guard >= 5000) check(false, "io_read rvalid timeout");
        tick();
        uint64_t mask = (bytes == 4) ? 0xFFFFFFFFULL : ((1ULL << (bytes * 8)) - 1ULL);
        return static_cast<uint32_t>((r >> (lane * 8u)) & mask);
    }

    void io_outb(uint16_t p, uint8_t v)  { io_write(p, v, 1); }
    void io_outw(uint16_t p, uint16_t v) { io_write(p, v, 2); }
    void io_outl(uint16_t p, uint32_t v) { io_write(p, v, 4); }
    uint8_t  io_inb(uint16_t p) { return static_cast<uint8_t>(io_read(p, 1)); }
    uint16_t io_inw(uint16_t p) { return static_cast<uint16_t>(io_read(p, 2)); }
    uint32_t io_inl(uint16_t p) { return io_read(p, 4); }

    uint8_t host_inta() {
        wait_host_ready();
        dut.h_valid       = 1;
        dut.h_is_special  = 1;
        dut.h_special_cyc = 1; // HOST_SPEC_INTA
        tick();
        host_idle();
        int guard = 0;
        while (!dut.h_rvalid && guard++ < 500) tick();
        uint8_t vec = static_cast<uint8_t>(dut.h_rdata & 0xFFu);
        tick();
        return vec;
    }

    void host_smiack() {
        wait_host_ready();
        dut.h_valid       = 1;
        dut.h_is_special  = 1;
        dut.h_special_cyc = 4; // HOST_SPEC_SMIACK
        tick();
        host_idle();
        wait_host_ready();
    }

    uint32_t pci_cfg_rd32(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off) {
        uint32_t addr = 0x80000000u | (uint32_t(bus) << 16) | (uint32_t(dev) << 11) |
                        (uint32_t(fn) << 8) | (off & 0xFCu);
        io_outl(0x0CF8, addr);
        return io_inl(0x0CFC);
    }

    void pci_cfg_wr32(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off, uint32_t val) {
        uint32_t addr = 0x80000000u | (uint32_t(bus) << 16) | (uint32_t(dev) << 11) |
                        (uint32_t(fn) << 8) | (off & 0xFCu);
        io_outl(0x0CF8, addr);
        io_outl(0x0CFC, val);
    }

    void pci_cfg_wr8(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off, uint8_t val) {
        uint32_t addr = 0x80000000u | (uint32_t(bus) << 16) | (uint32_t(dev) << 11) |
                        (uint32_t(fn) << 8) | (off & 0xFCu);
        io_outl(0x0CF8, addr);
        io_outb(uint16_t(0x0CFCu + (off & 3u)), val);
    }

    uint8_t pci_cfg_rd8(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off) {
        uint32_t addr = 0x80000000u | (uint32_t(bus) << 16) | (uint32_t(dev) << 11) |
                        (uint32_t(fn) << 8) | (off & 0xFCu);
        io_outl(0x0CF8, addr);
        return io_inb(uint16_t(0x0CFCu + (off & 3u)));
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    ChipsetEnv env;

    // Seed hps_rtc with 1997-11-23 14:35:42 (BCD)
    uint64_t seed_rtc = 0x0000971123143542ULL;
    env.reset(/*ram_sz=3 (32MB)*/ 3, /*id_440fx=*/ 0, seed_rtc);

    // =========================================================================
    // TEST 1: bios_ioctl 256 KB download + 0xFFFF_FFF0 reset fetch + burst4
    // =========================================================================
    std::printf("[T1] BIOS ioctl download & 0xFFFF_FFF0 reset fetch\n");
    env.dut.bio_download = 1;
    env.dut.bio_index    = 0x00;
    // Write a few key words in lower BIOS (0x00000 -> 0xFFFC_0000) and top 16 KB (0x3FFF0 -> 0xFFFF_FFF0)
    auto bio_put16 = [&](uint32_t off, uint16_t val) {
        while (env.dut.bios_wait) env.tick();
        env.dut.bio_wr   = 1;
        env.dut.bio_addr = off;
        env.dut.bio_dout = val;
        env.tick();
        env.dut.bio_wr   = 0;
        while (env.dut.bios_wait) env.tick();
    };
    bio_put16(0x00000, 0x1122);
    bio_put16(0x00002, 0x3344);
    bio_put16(0x00004, 0x5566);
    bio_put16(0x00006, 0x7788);
    // Reset vector at 0xFFFF_FFF0 (offset 0x3FFF0): EA 5B E0 00 F0 ...
    bio_put16(0x3FFF0, 0x5BEA);
    bio_put16(0x3FFF2, 0x00E0);
    bio_put16(0x3FFF4, 0x90F0);
    bio_put16(0x3FFF6, 0x9090);
    // Top-boot shadow mirror word at 0x000F_E000 (offset 0x3E000)
    bio_put16(0x3E000, 0xBEEF);
    bio_put16(0x3E002, 0xCAFE);
    bio_put16(0x3E004, 0x1234);
    bio_put16(0x3E006, 0x5678);
    // Extended BIOS 0xE0000 (offset 0x20000)
    bio_put16(0x20000, 0xABCD);
    bio_put16(0x20002, 0xEF01);
    env.dut.bio_download = 0;

    uint64_t reset_vec = env.mem_read64(0xFFFFFFF0u);
    env.check(reset_vec == 0x909090F000E05BEAULL, "T1: 0xFFFF_FFF0 reset vector fetch from 16KB M10K cache");
    uint64_t low_bios = env.mem_read64(0xFFFC0000u);
    env.check(low_bios == 0x7788556633441122ULL, "T1: 0xFFFC_0000 lower BIOS fetch from DDR3_BIOS_BASE");

    // Verify 4-beat burst fetch from top 16 KB M10K cache
    env.wait_host_ready();
    env.dut.h_valid  = 1; env.dut.h_is_io = 0; env.dut.h_we = 0;
    env.dut.h_burst4 = 1; env.dut.h_addr  = 0xFFFFFFE0u; env.dut.h_be = 0xFF;
    env.tick();
    env.host_idle();
    uint64_t b4[4] = {};
    int bidx = 0;
    for (int i = 0; i < 30 && bidx < 4; i++) {
        if (env.dut.h_rvalid) b4[bidx++] = env.dut.h_rdata;
        env.tick();
    }
    env.check(bidx == 4 && b4[2] == 0x909090F000E05BEAULL, "T1: 4-beat burst4 fetch from BIOS M10K cache");

    // =========================================================================
    // TEST 2: PCI Type-1 Config scan (00:00.0, 00:01.0..3, external 00:09.0)
    // =========================================================================
    std::printf("[T2] PCI Type-1 Config scan & external pci_m2t forwarding\n");
    env.check(env.pci_cfg_rd32(0, 0, 0, 0x00) == 0x71008086u, "T2: 430TX 00:00.0 VID:DID = 8086:7100");
    env.check(env.pci_cfg_rd32(0, 1, 0, 0x00) == 0x71108086u, "T2: PIIX4 Fn0 00:01.0 VID:DID = 8086:7110");
    env.check(env.pci_cfg_rd8(0, 1, 0, 0x0E)  == 0x80u,       "T2: PIIX4 Fn0 multi-function header = 0x80");
    env.check(env.pci_cfg_rd32(0, 1, 1, 0x00) == 0x71118086u, "T2: PIIX4 Fn1 IDE VID:DID = 8086:7111");
    env.check(env.pci_cfg_rd32(0, 1, 2, 0x00) == 0x71128086u, "T2: PIIX4 Fn2 USB VID:DID = 8086:7112");
    env.check(env.pci_cfg_rd32(0, 1, 3, 0x00) == 0x71138086u, "T2: PIIX4 Fn3 PM  VID:DID = 8086:7113");
    env.check(env.pci_cfg_rd32(0, 9, 0, 0x00) == 0x0519102Bu, "T2: External pci_m2t 00:09.0 Matrox 102B:0519");
    env.check(env.pci_cfg_rd32(0, 15, 0, 0x00) == 0xFFFFFFFFu,"T2: Unclaimed PCI slot master-abort = 0xFFFFFFFF");

    // Test 440FX + PIIX3 ID strap (8086:1237, 7000, 7010, 7020 for Win95 inbox INFs)
    env.dut.cfg_id_440fx = 1;
    env.check(env.pci_cfg_rd32(0, 0, 0, 0x00) == 0x12378086u &&
              env.pci_cfg_rd32(0, 1, 0, 0x00) == 0x70008086u &&
              env.pci_cfg_rd32(0, 1, 1, 0x00) == 0x70108086u &&
              env.pci_cfg_rd32(0, 1, 2, 0x00) == 0x70208086u &&
              env.pci_cfg_rd32(0, 1, 3, 0x00) == 0x71138086u,
              "T2: cfg_id_440fx=1 switches 00:00.0 to 1237 and 00:01.0..2 to PIIX3 7000/7010/7020");
    env.dut.cfg_id_440fx = 0;

    // External PCI MMIO write/read to Matrox BAR0 (0xE000_0000)
    env.mem_write32(0xE0000000u, 0xDEADBEEFu);
    env.check(env.mem_read32(0xE0000000u) == 0xDEADBEEFu, "T2: External PCI MMIO write/read forwarding");

    // Verify unimplemented Type-0 BARs (BAR0..BAR3, BAR5, ROM BAR, and BAR4 on Fn0/3 & Host Bridge)
    // remain strictly 0x0000_0000 under 0xFFFF_FFFF PCI.VXD size probes while Fn1/Fn2 BAR4 size properly.
    {
        bool ro_bars_ok = true;
        const uint8_t devs[5][2] = {{0, 0}, {1, 0}, {1, 1}, {1, 2}, {1, 3}};
        const uint8_t bar_offs[7] = {0x10, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x30};
        for (int d = 0; d < 5; ++d) {
            uint8_t dev = devs[d][0], fn = devs[d][1];
            for (int b = 0; b < 7; ++b) {
                uint8_t off = bar_offs[b];
                uint32_t orig = env.pci_cfg_rd32(0, dev, fn, off);
                env.pci_cfg_wr32(0, dev, fn, off, 0xFFFFFFFFu);
                uint32_t rd = env.pci_cfg_rd32(0, dev, fn, off);
                env.pci_cfg_wr32(0, dev, fn, off, orig);
                uint32_t exp = (dev == 1 && fn == 1 && off == 0x20) ? 0xFFFFFFF1u :
                               (dev == 1 && fn == 2 && off == 0x20) ? 0xFFFFFFE1u : 0x00000000u;
                if (rd != exp) ro_bars_ok = false;
            }
        }
        env.check(ro_bars_ok, "T2: Unimplemented Type-0 BAR0..5 & ROM BAR read back 0x0000_0000 across 00:00.0..00:01.3");
    }

#if !defined(DOS_ULTIMATE) || !DOS_ULTIMATE
    // Test Fn2 UHCI BAR4 sizing & empty 2-port I/O stub
    env.pci_cfg_wr32(0, 1, 2, 0x20, 0xFFFFFFFFu);
    env.check(env.pci_cfg_rd32(0, 1, 2, 0x20) == 0xFFFFFFE1u, "T2: PIIX4 Fn2 UHCI BAR4 32-byte I/O size probe");
    env.pci_cfg_wr32(0, 1, 2, 0x20, 0x0000D001u);
    env.pci_cfg_wr8(0, 1, 2, 0x04, 0x01u); // IOSE
    env.check(env.io_inw(0xD010) == 0x0080u && env.io_inw(0xD012) == 0x0080u, "T2: UHCI PORTSC1/2 empty = 0x0080");
#endif

    // =========================================================================
    // TEST 3: DRB0..5 sizing, DRB3/DRB4 cascade writes, float above cfg_ram_sz
    // =========================================================================
    std::printf("[T3] 430TX DRB0..5 cascade writes & float above 32 MB\n");
    env.pci_cfg_wr8(0, 0, 0, 0x63, 0x10u); // Write DRB3 = 16 (64 MB) -> must cascade to DRB4 & DRB5
    env.check(env.pci_cfg_rd8(0, 0, 0, 0x64) == 0x10u && env.pci_cfg_rd8(0, 0, 0, 0x65) == 0x10u,
              "T3: DRB3 write cascades to DRB4 and DRB5");
    env.pci_cfg_wr8(0, 0, 0, 0x64, 0x0Cu); // Write DRB4 = 12 (48 MB) -> must cascade to DRB5 only
    env.check(env.pci_cfg_rd8(0, 0, 0, 0x63) == 0x10u && env.pci_cfg_rd8(0, 0, 0, 0x65) == 0x0Cu,
              "T3: DRB4 write cascades to DRB5 without altering DRB3");

    // cfg_ram_sz = 3 (32 MB): 16 MB should read/write DRAM, 36 MB (< DRB5=48MB, >= 32MB) must float all-1s!
    env.mem_write64(0x01000000u, 0x1122334455667788ULL);
    env.check(env.mem_read64(0x01000000u) == 0x1122334455667788ULL, "T3: Populated DRAM (16 MB < 32 MB) R/W");
    env.mem_write64(0x02400000u, 0x0123456789ABCDEFULL);
    env.check(env.mem_read64(0x02400000u) == 0xFFFFFFFFFFFFFFFFULL, "T3: Unpopulated DRAM (36 MB >= 32 MB) floats 0xFFFF_FFFF_FFFF_FFFF");
    // Program final sized DRB5 = 8 (32 MB)
    env.pci_cfg_wr8(0, 0, 0, 0x63, 0x08u);

    // =========================================================================
    // TEST 4: PAM0..PAM6 4-state shadow copy (RE=0,WE=1 -> RE=1,WE=0, ken_n=~CE)
    // =========================================================================
    std::printf("[T4] 430TX PAM0..PAM6 shadow copy & read-only lock\n");
    // Initially PAM0[7:4] = 0: reads from 0x000F_E000 come from BIOS Flash!
    uint64_t bios_fe000 = env.mem_read64(0x000FE000u);
    env.check(bios_fe000 == 0x56781234CAFEBEEFULL, "T4: PAM0=0 reads 0x000F_E000 from BIOS Flash");

    // Set PAM0[7:4] = 0x2 (RE=0, WE=1, CE=0): read Flash, write DRAM shadow!
    env.pci_cfg_wr8(0, 0, 0, 0x59, 0x20u);
    uint64_t shadow_src = env.mem_read64(0x000FE000u);
    env.mem_write64(0x000FE000u, shadow_src ^ 0x00000000000000FFULL); // Copy modified data into DRAM shadow

    // Lock PAM0[7:4] = 0x5 (CE=1, WE=0, RE=1): read cached DRAM (ken_n=0), writes go to Flash (not DRAM!)
    env.pci_cfg_wr8(0, 0, 0, 0x59, 0x50u);
    bool ken_n = true;
    uint64_t shadow_rd = env.mem_read64(0x000FE000u, 0xFF, false, false, &ken_n);
    env.check(shadow_rd == (shadow_src ^ 0xFFULL) && !ken_n, "T4: PAM0 RE=1,CE=1 reads shadowed DRAM with ken_n=0");

    // Attempt write while WE=0: must NOT alter shadowed DRAM!
    env.mem_write64(0x000FE000u, 0x0000000000000000ULL);
    uint64_t shadow_rd2 = env.mem_read64(0x000FE000u);
    env.check(shadow_rd2 == shadow_rd, "T4: PAM0 WE=0 protects shadowed DRAM from overwrite");

    // Verify XBCS[6]=1 enables 0xE0000..0xEFFFF BIOS Flash when PAM5 RE=0
    env.pci_cfg_wr8(0, 1, 0, 0x4E, 0x43u); // EBIOS=1
    env.check(env.mem_read32(0x000E0000u) == 0xEF01ABCDu, "T4: XBCS[6]=1 routes 0x000E_0000 to BIOS Flash");

    // =========================================================================
    // TEST 5: SMRAM (D_OPEN, D_CLS, sticky D_LCK, ESMRAMC) + APMC 0xB2 -> SMI# + EOS
    // =========================================================================
    std::printf("[T5] SMRAM, ESMRAMC TSEG/H_SMRAME, APMC 0xB2 -> SMI# & EOS re-arm\n");
    // Legacy VGA forwarding when SMRAM closed
    env.mem_write32(0x000A0000u, 0x55AA1234u);
    env.check(env.vga_mem[0] == 0x55AA1234u && env.mem_read32(0x000A0000u) == 0x55AA1234u,
              "T5: 0xA0000 forwards to legacy VGA when SMRAM closed");

    // Open SMRAM: G_SMRAME=1 (bit 3) | D_OPEN=1 (bit 6) -> 0x4A
    env.pci_cfg_wr8(0, 0, 0, 0x72, 0x4Au);
    env.mem_write32(0x000A0000u, 0xC0DEFACEu);
    env.check(env.mem_read32(0x000A0000u) == 0xC0DEFACEu && env.vga_mem[0] == 0x55AA1234u,
              "T5: SMRAM D_OPEN routes 0xA0000 to DRAM without touching VGA");

    // Enable ESMRAMC: H_SMRAME (bit 7) + TSEG 128KB (T_EN bit 0) -> 0x81
    env.pci_cfg_wr8(0, 0, 0, 0x71, 0x81u);
    // Lock SMRAM with D_CLS=1, D_LCK=1, G_SMRAME=1 (0x3A): D_OPEN must auto-clear & lock!
    env.pci_cfg_wr8(0, 0, 0, 0x72, 0x3Au);
    env.check(env.pci_cfg_rd8(0, 0, 0, 0x72) == 0x3Au, "T5: SMRAM D_LCK clears D_OPEN and sets sticky lock");
    env.pci_cfg_wr8(0, 0, 0, 0x72, 0x4Au); // Attempt unlock -> must be ignored!
    env.check(env.pci_cfg_rd8(0, 0, 0, 0x72) == 0x3Au, "T5: SMRAM sticky D_LCK ignores subsequent writes");

    // Non-SMM sees VGA; SMM code fetch sees SMRAM DRAM; SMM data read with D_CLS=1 sees VGA!
    env.check(env.mem_read32(0x000A0000u, false, false) == 0x55AA1234u, "T5: Non-SMM sees VGA at 0xA0000");
    env.check(env.mem_read32(0x000A0000u, true,  true)  == 0xC0DEFACEu, "T5: SMM code fetch sees SMRAM DRAM");
    env.check(env.mem_read32(0x000A0000u, true,  false) == 0x55AA1234u, "T5: D_CLS=1 redirects SMM data access to VGA");
    // H_SMRAME at 0xFEDA_0000 accessible in SMM
    env.check(env.mem_read32(0xFEDA0000u, true, true) == 0xC0DEFACEu, "T5: ESMRAMC H_SMRAME maps 0xFEDA_0000 in SMM");
    // TSEG top 128 KB of 32 MB = 0x01FE_0000..0x01FF_FFFF
    env.mem_write32(0x01FE0000u, 0x75E6BEEFu, true);
    env.check(env.mem_read32(0x01FE0000u, true,  false) == 0x75E6BEEFu, "T5: TSEG accessible in SMM");
    env.check(env.mem_read32(0x01FE0000u, false, false) == 0xFFFFFFFFu, "T5: TSEG floats 0xFFFFFFFF outside SMM");

    // Configure PIIX4 Fn3 PMBA=0x4000, PMIOSE=1, DEVACTB.APMC_EN=1, GLBCTL.SMI_EN=1
    env.pci_cfg_wr32(0, 1, 3, 0x40, 0x00004001u); // PMBA = 0x4000
    env.pci_cfg_wr8(0, 1, 3, 0x80, 0x01u);        // PMIOSE = 1
    env.pci_cfg_wr32(0, 1, 3, 0x58, 1u << 25);    // DEVACTB.APMC_EN = 1
    env.io_outl(0x4028, 0x00000001u);             // GLBCTL.SMI_EN = 1

    env.check(env.dut.sb_smi_n == 1, "T5: smi_n idle high before APMC write");
    env.io_outb(0x00B2, 0xA5u);                   // APMC trigger
    env.check(env.dut.sb_smi_n == 0, "T5: APMC 0xB2 write asserts sideband.smi_n=0");
    env.host_smiack();
    env.check(env.dut.sb_smi_n == 1, "T5: HOST_SPEC_SMIACK deasserts active smi_n pulse");
    env.io_outb(0x00B2, 0xA6u);                   // Disarmed until EOS=1
    env.check(env.dut.sb_smi_n == 1, "T5: Second APMC write masked until GLBCTL.EOS=1");
    env.io_outl(0x4028, 0x00010001u);             // GLBCTL.EOS=1 | SMI_EN=1
    env.io_outb(0x00B2, 0xA7u);                   // Now re-armed -> must fire SMI# again!
    env.check(env.dut.sb_smi_n == 0, "T5: GLBCTL.EOS=1 re-arms SMI# for subsequent APMC write");
    env.io_outl(0x4028, 0x00010001u);             // Clear/re-arm

    // =========================================================================
    // TEST 6: JEDEC 29EE020 Flash Software ID (0x5555/0x2AAA) & ESCD Page-Program
    // =========================================================================
    std::printf("[T6] JEDEC 29EE020 Flash ID & ESCD page-program\n");
    env.pci_cfg_wr8(0, 1, 0, 0x4E, 0x47u); // XBCS: BIOSWE=1, EBIOS=1
    // Enter Software Product ID: 5555<-AA, 2AAA<-55, 5555<-90
    env.mem_write8(0xFFFF5555u, 0xAAu);
    env.mem_write8(0xFFFF2AAAu, 0x55u);
    env.mem_write8(0xFFFF5555u, 0x90u);
    uint8_t mfr = env.mem_read8(0xFFFC0000u);
    uint8_t dev = env.mem_read8(0xFFFC0001u);
    env.check(mfr == 0xBFu && dev == 0x10u, "T6: JEDEC 29EE020 Software ID = 0xBF/0x10");
    // Exit ID mode: 5555<-AA, 2AAA<-55, 5555<-F0
    env.mem_write8(0xFFFF5555u, 0xAAu);
    env.mem_write8(0xFFFF2AAAu, 0x55u);
    env.mem_write8(0xFFFF5555u, 0xF0u);

    // ESCD Page-Program in top 16 KB (0xFFFF_D000): 5555<-AA, 2AAA<-55, 5555<-A0
    env.mem_write8(0xFFFF5555u, 0xAAu);
    env.mem_write8(0xFFFF2AAAu, 0x55u);
    env.mem_write8(0xFFFF5555u, 0xA0u);
    env.mem_write8(0xFFFFD000u, 0x41u); // 'A'
    env.mem_write8(0xFFFFD001u, 0x43u); // 'C'
    env.mem_write8(0xFFFFD002u, 0x46u); // 'F'
    env.mem_write8(0xFFFFD003u, 0x47u); // 'G' ("ACFG" ESCD signature!)
    uint32_t escd = env.mem_read32(0xFFFFD000u);
    uint64_t escd_ddr = env.ddr_peek64(DDR3_BIOS_BASE + (0x3D000u >> 3));
    env.check(escd == 0x47464341u && (escd_ddr & 0xFFFFFFFFULL) == 0x47464341ULL,
              "T6: JEDEC 29EE020 ESCD page-program commits coherently to DDR3_BIOS_BASE");

    // =========================================================================
    // TEST 7: 8254 PIT -> 8259A PIC INTA vector + ELCR PIRQ sharing + Port 61/80/92
    // =========================================================================
    std::printf("[T7] 8254 PIT -> 8259A PIC INTA, ELCR PIRQ sharing, Port 61/80/92\n");
    // Initialize Master PIC (base 0x20) & Slave PIC (base 0x28)
    env.io_outb(0x0020, 0x11); env.io_outb(0x0021, 0x20); env.io_outb(0x0021, 0x04); env.io_outb(0x0021, 0x01);
    env.io_outb(0x00A0, 0x11); env.io_outb(0x00A1, 0x28); env.io_outb(0x00A1, 0x02); env.io_outb(0x00A1, 0x01);
    env.io_outb(0x0021, 0x00); env.io_outb(0x00A1, 0x00);

    // Program PIT Ch0 Mode 0 count=4 -> triggers IRQ0 (vector 0x20)
    env.io_outb(0x0043, 0x30); // Ch0 LSB/MSB Mode 0
    env.io_outb(0x0040, 0x04);
    env.io_outb(0x0040, 0x00);
    int guard = 0;
    while (!env.dut.sb_intr && guard++ < 2000) env.tick();
    env.check(env.dut.sb_intr == 1, "T7: 8254 PIT Ch0 fires Master 8259A IRQ0");
    uint8_t vec0 = env.host_inta();
    env.check(vec0 == 0x20u, "T7: HOST_SPEC_INTA returns Master PIC vector 0x20 for IRQ0");
    env.io_outb(0x0020, 0x20); // EOI

    // Verify Port 0x61 refresh toggle (15.085 us = 18 PIT ticks ~ 1207 cpu cycles) & Ch2 speaker
    uint8_t p61_a = env.io_inb(0x0061) & 0x10u;
    bool ref_toggled = false;
    for (int i = 0; i < 2000; i++) {
        env.tick();
        if (((env.io_inb(0x0061) & 0x10u) != p61_a)) { ref_toggled = true; break; }
    }
    env.check(ref_toggled, "T7: Port 0x61 bit 4 refresh toggles from 1.193182 MHz PIT Ch1");

    // Speaker gate + PIT Ch2 Mode 3 square wave
    env.io_outb(0x0043, 0xB6); // Ch2 Mode 3
    env.io_outb(0x0042, 0x04); env.io_outb(0x0042, 0x00);
    env.io_outb(0x0061, 0x03); // TMR2_GATE=1, SPKR_EN=1
    bool spkr_hi = false, spkr_lo = false;
    for (int i = 0; i < 600; i++) {
        env.tick();
        if (env.dut.pc_spkr_out) spkr_hi = true; else spkr_lo = true;
    }
    env.check(spkr_hi && spkr_lo, "T7: PIT Ch2 + Port 0x61 drives pc_spkr_out waveform");
    env.io_outb(0x0061, 0x00);

    // ELCR2 level-triggered PIRQ sharing: route PIRQA# -> IRQ11, set ELCR2 bit 3 (IRQ11) = 1
    env.pci_cfg_wr8(0, 1, 0, 0x60, 11u);  // PIRQA# -> IRQ11 (enabled, bit 7=0)
    env.io_outb(0x04D1, 1u << 3);         // ELCR2 IRQ11 = level-triggered
    env.dut.pirq_n = 0xEu;                // Assert PIRQA# low
    for (int i = 0; i < 5; i++) env.tick();
    env.check(env.dut.sb_intr == 1, "T7: PIRQA# routed to Slave IRQ11 asserts INTR");
    uint8_t vec11 = env.host_inta();
    env.check(vec11 == 0x2Bu, "T7: Cascade INTA returns Slave PIC vector 0x2B (IRQ11)");
    // Send EOI to both PICs while PIRQA# STILL asserted low -> level-triggered IRQ11 must re-assert!
    env.io_outb(0x00A0, 0x20); env.io_outb(0x0020, 0x20);
    for (int i = 0; i < 5; i++) env.tick();
    env.check(env.dut.sb_intr == 1, "T7: ELCR level-triggered PIRQ stays asserted after EOI while pirq_n=0");
    env.dut.pirq_n = 0xFu; // Release PIRQA#
    for (int i = 0; i < 5; i++) env.tick();
    env.check(env.dut.sb_intr == 0, "T7: Level-triggered PIRQ clears when pirq_n returns high");

    // Port 0x80 POST latch, Port 0x92 A20/INIT, IOCHK# -> NMI
    env.io_outb(0x0080, 0xC1u);
    env.check(env.dut.port80_post == 0xC1u, "T7: Port 0x80 POST latch outputs 0xC1");
    env.io_outb(0x0092, 0x00u);
    env.check(env.dut.sb_a20m_n == 0, "T7: Port 0x92 bit 1=0 masks A20M#");
    env.io_outb(0x0092, 0x02u);
    env.check(env.dut.sb_a20m_n == 1, "T7: Port 0x92 bit 1=1 enables A20M#");
    env.io_outb(0x0070, 0x00u); // Unmask NMI (bit 7 = 0)
    env.dut.isa_iochk_n = 0; env.tick(); env.dut.isa_iochk_n = 1; env.tick();
    env.check(env.dut.sb_nmi == 1 && (env.io_inb(0x0061) & 0x40u) != 0, "T7: isa_rsp.iochk_n latches Port 0x61[6] & sideband.nmi");
    env.io_outb(0x0061, 0x08u); // Clear IOCHK latch
    env.check(env.dut.sb_nmi == 0, "T7: Port 0x61 bit 3 clears IOCHK NMI");

    // =========================================================================
    // TEST 8: 8237A ISA DMA (8-bit ch1 I/O->Mem with high-page & 16-bit ch5 Mem->I/O)
    // =========================================================================
    std::printf("[T8] Dual 8237A ISA DMA (ch1 I/O->Mem + ch5 Mem->I/O + coherent snoop)\n");
    // Ch1 I/O -> DRAM at 0x0012_3400 (page 0x12, addr 0x3400, count 3 -> 4 bytes)
    env.isa_dma_src = {0xDE, 0xAD, 0xBE, 0xEF};
    env.isa_dma_rd_pos = 0;
    env.isa_dma_tc_seen = false;
    uint64_t sn_before = env.snoop_inv_count;
    env.io_outb(0x000A, 0x05); // Mask ch1
    env.io_outb(0x000C, 0x00); // Clear FF
    env.io_outb(0x000B, 0x45); // Single, inc, write-to-mem (01), ch1
    env.io_outb(0x0002, 0x00); env.io_outb(0x0002, 0x34); // Base addr 0x3400
    env.io_outb(0x0003, 0x03); env.io_outb(0x0003, 0x00); // Count 3 (4 bytes)
    env.io_outb(0x0083, 0x12); // Low page 0x12 (also clears high page)
    env.io_outb(0x0483, 0x01); // High page 0x01 -> physical 0x0112_3400 (17 MB, within 32 MB!)
    env.io_outb(0x000A, 0x01); // Unmask ch1
    env.isa_drive_drq1 = true;
    guard = 0;
    while (!env.isa_dma_tc_seen && guard++ < 500) env.tick();
    for (int i = 0; i < 20; i++) env.tick();
    env.check(env.isa_dma_tc_seen && env.dram_peek32(0x01123400u) == 0xEFBEADDEu,
              "T8: 8237A Ch1 32-bit high-page DMA I/O->DRAM transfer & TC");
    env.check(env.snoop_inv_count >= sn_before + 4,
              "T8: 8237A DMA writes issued coherent L2/L1 snoop invalidations");

    // Ch5 16-bit Mem -> I/O at 0x0004_0000 (page 0x04, word addr 0x0000, count 1 -> 2 words = 4 bytes)
    env.dram_poke32(0x00040000u, 0xCAFEBABEu);
    env.isa_dma_dst.clear();
    env.isa_dma_tc_seen = false;
    env.io_outb(0x00D4, 0x05); // Mask ch5
    env.io_outb(0x00D8, 0x00); // Clear FF
    env.io_outb(0x00D6, 0x49); // Single, inc, read-from-mem (10), ch5 (1)
    env.io_outb(0x00C4, 0x00); env.io_outb(0x00C4, 0x00); // Word addr 0
    env.io_outb(0x00C6, 0x01); env.io_outb(0x00C6, 0x00); // Count 1 (2 words)
    env.io_outb(0x008B, 0x04); // Page 0x04
    env.io_outb(0x00D4, 0x01); // Unmask ch5
    env.isa_drive_drq5 = true;
    guard = 0;
    while (!env.isa_dma_tc_seen && guard++ < 500) env.tick();
    for (int i = 0; i < 20; i++) env.tick();
    env.check(env.isa_dma_dst.size() == 4 &&
              env.isa_dma_dst[0] == 0xBE && env.isa_dma_dst[1] == 0xBA &&
              env.isa_dma_dst[2] == 0xFE && env.isa_dma_dst[3] == 0xCA,
              "T8: 8237A Ch5 16-bit DMA DRAM->I/O transfer & TC");

    // =========================================================================
    // TEST 9: MC146818A RTC/CMOS (hps_rtc seed, auto-checksum 0x2E/2F, upper bank)
    // =========================================================================
    std::printf("[T9] MC146818A 256B RTC/CMOS, hps_rtc seeding & checksum\n");
    auto cmos_rd = [&](uint8_t idx) -> uint8_t {
        env.io_outb(0x0070, idx);
        return env.io_inb(0x0071);
    };
    env.check(cmos_rd(0x00) == 0x42u && cmos_rd(0x02) == 0x35u && cmos_rd(0x04) == 0x14u &&
              cmos_rd(0x07) == 0x23u && cmos_rd(0x08) == 0x11u && cmos_rd(0x09) == 0x97u,
              "T9: RTC time seeded from hps_rtc (1997-11-23 14:35:42 BCD)");
    // Verify extended memory (32 MB = 31744 KB = 0x7C00) & exact CMOS checksum 0x10..0x2D
    uint16_t cmos_sum = 0;
    for (uint8_t a = 0x10; a <= 0x2D; a++) cmos_sum += cmos_rd(a);
    uint16_t stored_sum = (uint16_t(cmos_rd(0x2E)) << 8) | cmos_rd(0x2F);
    uint16_t hi_sum = 0;
    for (uint8_t a = 0x48; a <= 0x79; a++) hi_sum += cmos_rd(a);
    uint16_t stored_hi = (uint16_t(cmos_rd(0x7A)) << 8) | cmos_rd(0x7B);
    env.check(cmos_rd(0x10) == 0x40u && cmos_rd(0x17) == 0x00u && cmos_rd(0x18) == 0x7Cu &&
              cmos_sum == stored_sum && hi_sum == stored_hi && stored_hi == 0x03E8u,
              "T9: Cold-reset CMOS 0x10..0x7B populated with exact 0x2E/0x2F & 0x7A/0x7B checksums");
    // Upper 128B CMOS bank via 0x72/0x73
    env.io_outb(0x0072, 0x15u); env.io_outb(0x0073, 0x9Au);
    env.io_outb(0x0072, 0x15u);
    env.check(env.io_inb(0x0073) == 0x9Au, "T9: Upper 128B CMOS NVRAM (0x72/0x73) R/W");

    // =========================================================================
    // TEST 10: ACPI 1.0 PMTMR (3.579545 MHz), PMCNTRL S5 soft-off & SMBus SPD ROM
    // =========================================================================
    std::printf("[T10] ACPI 1.0 PMTMR, S5 acpi_soft_off & SMBus JEDEC SPD ROM\n");
    uint32_t tmr0 = env.io_inl(0x4008);
    for (int i = 0; i < 250; i++) env.tick();
    uint32_t tmr1 = env.io_inl(0x4008);
    // 250 cycles at 80 MHz -> ~11 ticks at 3.579545 MHz
    env.check(tmr1 > tmr0 && (tmr1 - tmr0) >= 9 && (tmr1 - tmr0) <= 14 && (tmr1 >> 24) == 0,
              "T10: ACPI 24-bit 3.579545 MHz PMTMR increments at exact NCO rate");

#if !defined(DOS_ULTIMATE) || !DOS_ULTIMATE
    // Enable SMBus at 0x5000
    env.pci_cfg_wr32(0, 1, 3, 0x90, 0x00005001u); // SMBBA = 0x5000
    env.pci_cfg_wr8(0, 1, 3, 0xD2, 0x01u);        // SMB_HST_EN = 1
    auto smb_read_byte = [&](uint8_t slave7, uint8_t cmd, uint8_t* out_sts = nullptr) -> uint8_t {
        env.io_outb(0x5000, 0x1Eu); // Clear status W1C
        env.io_outb(0x5004, uint8_t((slave7 << 1) | 1u));
        env.io_outb(0x5003, cmd);
        env.io_outb(0x5002, 0x48u); // START | Byte Data (010)
        int g = 0;
        uint8_t st = 0;
        do { env.tick(); st = env.io_inb(0x5000); } while ((st & 0x01u) && g++ < 100);
        if (out_sts) *out_sts = st;
        return env.io_inb(0x5005);
    };
    uint8_t spd_type = smb_read_byte(0x50, 2);
    uint8_t spd_dens = smb_read_byte(0x50, 31); // 32 MB = 2x16 MB -> 0x04
    uint8_t spd_sum = 0;
    for (uint8_t i = 0; i <= 62; i++) spd_sum += smb_read_byte(0x50, i);
    uint8_t spd_chk = smb_read_byte(0x50, 63);
    env.check(spd_type == 0x04u && spd_dens == 0x04u && spd_sum == spd_chk,
              "T10: SMBus SPD ROM 0x50 returns SDRAM density matching cfg_ram_sz & exact checksum");
    uint8_t nack_st = 0;
    (void)smb_read_byte(0x52, 0, &nack_st);
    env.check((nack_st & 0x04u) != 0, "T10: SMBus returns DEV_ERR on unpopulated slave 0x52");
#endif

    // ACPI S5 soft-off via PMCNTRL (SUS_EN=bit13, SUS_TYP=000 -> 0x2000)
    env.check(env.dut.acpi_soft_off == 0, "T10: acpi_soft_off idle 0");
    env.io_outw(0x4004, 0x2000u);
    env.check(env.dut.acpi_soft_off == 1, "T10: ACPI PMCNTRL S5 SUS_EN asserts acpi_soft_off");

    // =========================================================================
    // TEST 11: PIIX4 Fn1 SFF-8038i Multi-PRD Bus-Master DMA on ATA HDD & ATAPI CD-ROM
    // =========================================================================
    std::printf("[T11] SFF-8038i Multi-PRD Bus-Master DMA on ATA HDD & ATAPI CD-ROM\n");
    // Mount HDD0 (64 KB) & ATAPI CD-ROM2 (64 KB .iso)
    env.dut.ide_img_size_0 = env.hdd0.size();
    env.dut.ide_img_size_2 = env.iso2.size();
    env.dut.ide_img_mounted = (1u << 0) | (1u << 2);
    env.tick();
    env.dut.ide_img_mounted = 0;
    env.tick();

    // Configure PIIX4 Fn1 BAR4 = 0xF000, Command = IOSE | BME (0x05)
    env.pci_cfg_wr32(0, 1, 1, 0x20, 0xFFFFFFFFu);
    env.check(env.pci_cfg_rd32(0, 1, 1, 0x20) == 0xFFFFFFF1u, "T11: PIIX4 Fn1 BAR4 16-byte I/O size probe");
    env.pci_cfg_wr32(0, 1, 1, 0x20, 0x0000F001u);
    env.pci_cfg_wr8(0, 1, 1, 0x04, 0x05u); // IOSE + BME

    // 11a: ATA-4 IDENTIFY DEVICE (0xEC) via 32-bit PIO
    env.io_outb(0x01F6, 0xE0u); // Master, LBA
    env.io_outb(0x01F7, 0xECu);
    guard = 0;
    while ((env.io_inb(0x01F7) & 0x88u) != 0x08u && guard++ < 1000) env.tick();
    uint32_t id_dw0 = env.io_inl(0x01F0);
    for (int i = 1; i < 128; i++) (void)env.io_inl(0x01F0);
    env.check((id_dw0 & 0xFFFFu) == 0x0040u, "T11a: ATA-4 IDENTIFY DEVICE word 0 = 0x0040 via 32-bit PIO");

    // 11b: ATA-4 Multi-PRD Scatter-Gather READ DMA (0xC8): 2 sectors (1024B) from LBA 5
    // Split 1024 bytes across 3 non-contiguous PRDs:
    //   PRD0: 0x0020_0000, 300 bytes
    //   PRD1: 0x0021_0000, 500 bytes (crosses 512B sector boundary!)
    //   PRD2: 0x0022_0000, 224 bytes, EOT=1
    const uint32_t prdt_pri = 0x00100000u;
    env.dram_poke32(prdt_pri + 0,  0x00200000u); env.dram_poke32(prdt_pri + 4,  300u);
    env.dram_poke32(prdt_pri + 8,  0x00210000u); env.dram_poke32(prdt_pri + 12, 500u);
    env.dram_poke32(prdt_pri + 16, 0x00220000u); env.dram_poke32(prdt_pri + 20, 0x80000000u | 224u);

    env.io_outb(0xF000, 0x00u);        // Stop BM
    env.io_outb(0xF002, 0x06u);        // Clear INT/ERR
    env.io_outl(0xF004, prdt_pri);     // PRDT base
    env.io_outb(0x01F2, 2u);           // Sector count = 2
    env.io_outb(0x01F3, 5u);           // LBA = 5
    env.io_outb(0x01F4, 0u);
    env.io_outb(0x01F5, 0u);
    env.io_outb(0x01F6, 0xE0u);        // Master, LBA
    env.io_outb(0x01F7, 0xC8u);        // READ DMA
    env.io_outb(0xF000, 0x09u);        // RWCON=1 (Disk->Mem) | SSBM=1

    guard = 0;
    while (((env.io_inb(0xF002) & 0x05u) != 0x04u) && guard++ < 15000) env.tick();
    env.io_outb(0xF000, 0x00u);

    bool ata_rd_ok = true;
    for (int i = 0; i < 300; i++) if (env.dram_peek8(0x00200000u + i) != env.hdd0[5 * 512 + i]) ata_rd_ok = false;
    for (int i = 0; i < 500; i++) if (env.dram_peek8(0x00210000u + i) != env.hdd0[5 * 512 + 300 + i]) ata_rd_ok = false;
    for (int i = 0; i < 224; i++) if (env.dram_peek8(0x00220000u + i) != env.hdd0[5 * 512 + 800 + i]) ata_rd_ok = false;
    env.check(ata_rd_ok, "T11b: SFF-8038i 3-PRD scatter-gather ATA READ DMA (1024B) exact byte match");

    // 11c: ATA-4 Multi-PRD WRITE DMA (0xCA): write 512B from 2 PRDs to LBA 10
    for (int i = 0; i < 256; i++) {
        uint8_t b0 = static_cast<uint8_t>(0x30u + (i & 0x7Fu));
        uint8_t b1 = static_cast<uint8_t>(0xB0u ^ (i & 0x7Fu));
        uint32_t a0 = 0x00230000u + uint32_t(i);
        uint32_t a1 = 0x00240000u + uint32_t(i);
        uint64_t q0 = env.ddr_peek64(DDR3_DRAM_BASE + (a0 >> 3));
        q0 = (q0 & ~(0xFFULL << ((a0 & 7u) * 8u))) | (uint64_t(b0) << ((a0 & 7u) * 8u));
        env.ddr_poke64(DDR3_DRAM_BASE + (a0 >> 3), q0);
        uint64_t q1 = env.ddr_peek64(DDR3_DRAM_BASE + (a1 >> 3));
        q1 = (q1 & ~(0xFFULL << ((a1 & 7u) * 8u))) | (uint64_t(b1) << ((a1 & 7u) * 8u));
        env.ddr_poke64(DDR3_DRAM_BASE + (a1 >> 3), q1);
    }
    env.dram_poke32(prdt_pri + 0, 0x00230000u); env.dram_poke32(prdt_pri + 4, 256u);
    env.dram_poke32(prdt_pri + 8, 0x00240000u); env.dram_poke32(prdt_pri + 12, 0x80000000u | 256u);
    env.io_outb(0xF002, 0x06u);
    env.io_outl(0xF004, prdt_pri);
    env.io_outb(0x01F2, 1u); env.io_outb(0x01F3, 10u); env.io_outb(0x01F4, 0u); env.io_outb(0x01F5, 0u);
    env.io_outb(0x01F6, 0xE0u);
    env.io_outb(0x01F7, 0xCAu); // WRITE DMA
    env.io_outb(0xF000, 0x01u); // RWCON=0 (Mem->Disk) | SSBM=1
    guard = 0;
    while (((env.io_inb(0xF002) & 0x05u) != 0x04u) && guard++ < 15000) env.tick();
    env.io_outb(0xF000, 0x00u);
    bool ata_wr_ok = true;
    for (int i = 0; i < 256; i++) {
        if (env.hdd0[10 * 512 + i]       != static_cast<uint8_t>(0x30u + (i & 0x7Fu))) ata_wr_ok = false;
        if (env.hdd0[10 * 512 + 256 + i] != static_cast<uint8_t>(0xB0u ^ (i & 0x7Fu))) ata_wr_ok = false;
    }
    env.check(ata_wr_ok, "T11c: SFF-8038i 2-PRD gather ATA WRITE DMA (512B) committed to HDD image");

    // 11d: ATAPI-4 CD-ROM (Secondary Master 0x170): DEVICE RESET, IDENTIFY PACKET, READ CAPACITY, READ TOC (MSF)
    env.io_outb(0x0176, 0xA0u);
    env.io_outb(0x0177, 0x08u); // DEVICE RESET
    env.check(env.io_inb(0x0174) == 0x14u && env.io_inb(0x0175) == 0xEBu, "T11d: ATAPI DEVICE RESET signature 0x14/0xEB");

    env.io_outb(0x0177, 0xA1u); // IDENTIFY PACKET DEVICE
    guard = 0;
    while ((env.io_inb(0x0177) & 0x88u) != 0x08u && guard++ < 1000) env.tick();
    uint16_t atapi_id0 = env.io_inw(0x0170);
    for (int i = 1; i < 256; i++) (void)env.io_inw(0x0170);
    env.check(atapi_id0 == 0x8580u, "T11d: ATAPI IDENTIFY PACKET DEVICE word 0 = 0x8580");

    auto send_atapi_cdb = [&](const uint8_t cdb[12], uint8_t feat) {
        env.io_outb(0x0171, feat);
        env.io_outb(0x0174, 0x00); env.io_outb(0x0175, 0x08); // Byte count limit = 2048
        env.io_outb(0x0176, 0xA0);
        env.io_outb(0x0177, 0xA0); // PACKET
        int g = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0x08u && g++ < 500) env.tick();
        for (int i = 0; i < 6; i++) {
            uint16_t w = uint16_t(cdb[i * 2]) | (uint16_t(cdb[i * 2 + 1]) << 8);
            env.io_outw(0x0170, w);
        }
    };

    // READ CAPACITY (0x25)
    uint8_t cdb_cap[12] = {0x25, 0,0,0,0,0,0,0,0,0,0,0};
    send_atapi_cdb(cdb_cap, 0x00);
    guard = 0;
    while ((env.io_inb(0x0177) & 0x88u) != 0x08u && guard++ < 500) env.tick();
    uint8_t cap_buf[8];
    for (int i = 0; i < 4; i++) {
        uint16_t w = env.io_inw(0x0170);
        cap_buf[i * 2] = w & 0xFFu; cap_buf[i * 2 + 1] = w >> 8;
    }
    uint32_t cap_last = (uint32_t(cap_buf[0]) << 24) | (uint32_t(cap_buf[1]) << 16) | (uint32_t(cap_buf[2]) << 8) | cap_buf[3];
    uint32_t cap_blksz = (uint32_t(cap_buf[4]) << 24) | (uint32_t(cap_buf[5]) << 16) | (uint32_t(cap_buf[6]) << 8) | cap_buf[7];
    env.check(cap_last == 31u && cap_blksz == 2048u, "T11d: ATAPI READ CAPACITY = 31 last LBA, 2048B block");

    // READ TOC MSF (0x43, MSF=1)
    uint8_t cdb_toc[12] = {0x43, 0x02, 0,0,0,0, 0, 0, 20, 0,0,0};
    send_atapi_cdb(cdb_toc, 0x00);
    guard = 0;
    while ((env.io_inb(0x0177) & 0x88u) != 0x08u && guard++ < 1000) env.tick();
    uint8_t toc_buf[20];
    for (int i = 0; i < 10; i++) {
        uint16_t w = env.io_inw(0x0170);
        toc_buf[i * 2] = w & 0xFFu; toc_buf[i * 2 + 1] = w >> 8;
    }
    // Track 1 MSF = 00:02:00; Lead-out 32+150=182 frames = 00:02:32
    env.check(toc_buf[10] == 2u && toc_buf[14] == 0xAAu && toc_buf[18] == 2u && toc_buf[19] == 32u,
              "T11d: ATAPI READ TOC MSF (Track 1 = 00:02:00, Lead-out 0xAA = 00:02:32)");

    // 11e: ATAPI-4 Multi-PRD Scatter-Gather Bus-Master DMA READ(10): 2 x 2048B blocks (4096B) from CD LBA 3
    // Split 4096 bytes across 3 non-contiguous PRDs:
    //   PRD0: 0x0030_0000, 1500 bytes
    //   PRD1: 0x0031_0000, 1500 bytes (crosses 2048B CD-ROM block boundary!)
    //   PRD2: 0x0032_0000, 1096 bytes, EOT=1
    const uint32_t prdt_sec = 0x00101000u;
    env.dram_poke32(prdt_sec + 0,  0x00300000u); env.dram_poke32(prdt_sec + 4,  1500u);
    env.dram_poke32(prdt_sec + 8,  0x00310000u); env.dram_poke32(prdt_sec + 12, 1500u);
    env.dram_poke32(prdt_sec + 16, 0x00320000u); env.dram_poke32(prdt_sec + 20, 0x80000000u | 1096u);

    env.io_outb(0xF008, 0x00u);
    env.io_outb(0xF00A, 0x06u);
    env.io_outl(0xF00C, prdt_sec);

    uint8_t cdb_rd10[12] = {0x28, 0, 0,0,0,3, 0, 0,2, 0,0,0}; // LBA=3, 2 blocks = 4096B
    send_atapi_cdb(cdb_rd10, 0x01u); // Features bit 0 = DMA!
    env.io_outb(0xF008, 0x09u);      // RWCON=1 (CD->Mem) | SSBM=1

    guard = 0;
    while (((env.io_inb(0xF00A) & 0x05u) != 0x04u) && guard++ < 50000) env.tick();
    env.io_outb(0xF008, 0x00u);

    bool atapi_dma_ok = true;
    for (int i = 0; i < 1500; i++) if (env.dram_peek8(0x00300000u + i) != env.iso2[3 * 2048 + i]) atapi_dma_ok = false;
    for (int i = 0; i < 1500; i++) if (env.dram_peek8(0x00310000u + i) != env.iso2[3 * 2048 + 1500 + i]) atapi_dma_ok = false;
    for (int i = 0; i < 1096; i++) if (env.dram_peek8(0x00320000u + i) != env.iso2[3 * 2048 + 3000 + i]) atapi_dma_ok = false;
    env.check(atapi_dma_ok, "T11e: SFF-8038i 3-PRD scatter-gather ATAPI READ(10) DMA (2x2048B) exact match");

    // 11f: ATAPI CD-ROM live OSD hot-swap without reset (Eject -> 02h/3Ah, Remount -> 06h/28h -> GOOD)
    {
        uint8_t cdb_tur[12] = {0x00, 0,0,0,0,0,0,0,0,0,0,0};
        uint8_t cdb_rs[12]  = {0x03, 0,0,0,18,0,0,0,0,0,0,0};
        // Eject disc (img_size = 0): drive stays attached (0xA1 still present) and TUR reports 02h/3Ah
        env.dut.ide_img_size_2  = 0;
        env.dut.ide_img_mounted = (1u << 2);
        env.tick();
        env.dut.ide_img_mounted = 0;
        env.tick();
        send_atapi_cdb(cdb_tur, 0x00);
        int g = 0;
        while ((env.io_inb(0x0177) & 0x80u) != 0 && g++ < 500) env.tick();
        bool ej_chk = ((env.io_inb(0x0177) & 0x01u) != 0) && (env.io_inb(0x0171) == 0x20u);
        send_atapi_cdb(cdb_rs, 0x00);
        g = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0x08u && g++ < 500) env.tick();
        uint8_t rs_ej[18];
        for (int i = 0; i < 9; i++) {
            uint16_t w = env.io_inw(0x0170);
            rs_ej[i * 2] = w & 0xFFu; rs_ej[i * 2 + 1] = w >> 8;
        }
        // Remount disc: first TUR reports Unit Attention 06h/28h, second TUR succeeds cleanly!
        env.dut.ide_img_size_2  = env.iso2.size();
        env.dut.ide_img_mounted = (1u << 2);
        env.tick();
        env.dut.ide_img_mounted = 0;
        env.tick();
        send_atapi_cdb(cdb_tur, 0x00);
        g = 0;
        while ((env.io_inb(0x0177) & 0x80u) != 0 && g++ < 500) env.tick();
        bool ua_chk = ((env.io_inb(0x0177) & 0x01u) != 0) && (env.io_inb(0x0171) == 0x60u);
        send_atapi_cdb(cdb_rs, 0x00);
        g = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0x08u && g++ < 500) env.tick();
        uint8_t rs_ua[18];
        for (int i = 0; i < 9; i++) {
            uint16_t w = env.io_inw(0x0170);
            rs_ua[i * 2] = w & 0xFFu; rs_ua[i * 2 + 1] = w >> 8;
        }
        send_atapi_cdb(cdb_tur, 0x00);
        g = 0;
        while ((env.io_inb(0x0177) & 0x80u) != 0 && g++ < 500) env.tick();
        bool rdy_ok = ((env.io_inb(0x0177) & 0x89u) == 0x00u);
        env.check(ej_chk && (rs_ej[2] & 0x0Fu) == 0x02u && rs_ej[12] == 0x3Au &&
                  ua_chk && (rs_ua[2] & 0x0Fu) == 0x06u && rs_ua[12] == 0x28u && rdy_ok,
                  "T11f: ATAPI live OSD eject (02h/3Ah) & hot-swap Unit Attention (06h/28h -> GOOD)");
    }

    // =========================================================================
    // TEST 12: External pci_bm_req coherent DMA with dirty L2 snoop write-back
    // =========================================================================
    std::printf("[T12] External pci_bm_req coherent DMA + dirty L2 snoop WB\n");
    env.dram_poke32(0x00400040u, 0x13572468u);
    env.inject_dirty_snoop = true;
    env.dirty_snoop_line   = (0x00400040u >> 5);

    // Issue external pci_bm_req read to 0x0040_0040
    env.dut.pbm_valid = 1;
    env.dut.pbm_we    = 0;
    env.dut.pbm_addr  = 0x00400040u;
    env.dut.pbm_be    = 0xFu;

    // While DMA waits on dirty_wb_countdown, issue a CPU DRAM write-back to prove zero deadlock!
    bool pbm_got_rvalid = false;
    uint32_t pbm_val = 0;
    for (int i = 0; i < 40; i++) {
        env.tick();
        if (env.dut.pbm_ready) env.dut.pbm_valid = 0;
        if (env.dut.pbm_rvalid) { pbm_got_rvalid = true; pbm_val = env.dut.pbm_rdata; break; }
    }
    env.check(pbm_got_rvalid && pbm_val == 0x13572468u,
              "T12: External pci_bm_req coherent read completes after dirty snoop wb_done");

    // =========================================================================
    // TEST 13: ATA-4 absent-Slave probe, broadcast 0x90 diagnostic, and SRST from Slave
    // =========================================================================
    std::printf("[T13] ATA-4 absent-Slave probe + 0x90 diagnostic + SRST Device-0 recovery\n");
    // Probe absent Primary Slave (0x1F6 = 0xB0) with IDENTIFY (0xEC): must not pollute Master ERR bit
    env.io_outb(0x01F6, 0xB0u);
    env.io_outb(0x01F7, 0xECu);
    uint8_t slv_sts = env.io_inb(0x01F7);
    env.io_outb(0x01F6, 0xA0u);
    uint8_t mst_sts = env.io_inb(0x01F7);
    uint8_t mst_ast = env.io_inb(0x03F6);
    env.check(slv_sts == 0x00u && mst_sts == 0x50u && mst_ast == 0x50u,
              "T13a: Absent-Slave 0xEC probe returns 0x00 and preserves Master Status 0x50 (ERR=0)");

    // Broadcast EXECUTE DEVICE DIAGNOSTIC (0x90) while Slave selected, then check Device 0 signature
    env.io_outb(0x01F6, 0xB0u);
    env.io_outb(0x01F7, 0x90u);
    env.io_outb(0x01F6, 0xA0u);
    env.check(env.io_inb(0x01F1) == 0x01u && env.io_inb(0x01F2) == 0x01u &&
              env.io_inb(0x01F3) == 0x01u && env.io_inb(0x01F4) == 0x00u &&
              env.io_inb(0x01F5) == 0x00u && env.io_inb(0x01F7) == 0x50u,
              "T13b: Broadcast 0x90 diagnostic from Slave sets ATA-4 Device 0 signature cleanly");

    // Pulse SRST (0x3F6 bit 2) while Slave (0xB0) is selected: SRST must restore Device 0 (0xA0, 0x50)
    env.io_outb(0x01F6, 0xB0u);
    env.io_outb(0x03F6, 0x04u);
    for (int i = 0; i < 4; ++i) env.tick();
    env.io_outb(0x03F6, 0x00u);
    for (int i = 0; i < 4; ++i) env.tick();
    env.check(env.io_inb(0x01F6) == 0xA0u && env.io_inb(0x01F7) == 0x50u && env.io_inb(0x01F1) == 0x01u,
              "T13c: ATA-4 SRST from Slave selection restores Device 0 selection (0xA0) and Status 0x50");

    // =========================================================================
    // TEST 14: 0xCF9 RCPU self-clear & warm-reset CMOS NVRAM persistence + strap sync
    // =========================================================================
    std::printf("[T14] Port 0xCF9 RCPU self-clear & warm-reset CMOS NVRAM persistence\n");
    env.io_outb(0x0CF9, 0x06u); // SYS_RST=1, RCPU=1
    bool saw_cpurst = (env.dut.sb_cpurst != 0);
    for (int i = 0; i < 20; ++i) {
        if (env.dut.sb_cpurst) saw_cpurst = true;
        env.tick();
    }
    env.check(saw_cpurst && env.dut.sb_cpurst == 0 && (env.io_inb(0x0CF9) & 0x04u) == 0,
              "T14a: Port 0xCF9 RCPU pulses sideband.cpurst and self-clears bit 2");

    env.io_outb(0x0070, 0x1Fu); env.io_outb(0x0071, 0xA7u);
    env.io_outb(0x0072, 0x15u); env.io_outb(0x0073, 0x9Au);
    // Warm reset (por_rst=0) with fdd0_present=0 and ram_sz=4 (16 MB):
    // must preserve user CMOS bytes while syncing 0x10/0x14/0x17..0x18/0x2E..0x2F!
    env.reset(/*ram_sz=4 (16MB)*/ 4, /*id_440fx=*/ 0, seed_rtc, /*is_por=*/ false, /*fdd0=*/ false);
    uint16_t warm_sum = 0;
    for (uint8_t a = 0x10; a <= 0x2D; a++) warm_sum += cmos_rd(a);
    uint16_t warm_stored = (uint16_t(cmos_rd(0x2E)) << 8) | cmos_rd(0x2F);
    env.io_outb(0x0072, 0x15u);
    uint8_t warm_hi15 = env.io_inb(0x0073);
    env.check(cmos_rd(0x1Fu) == 0xA7u && warm_hi15 == 0x9Au &&
              cmos_rd(0x10) == 0x00u && cmos_rd(0x14) == 0x0Cu &&
              cmos_rd(0x18) == 0x3Cu && warm_sum == warm_stored,
              "T14b: Warm reset preserves user CMOS NVRAM while syncing fdd0_present/cfg_ram_sz & 0x2E/0x2F");

    // =========================================================================
    // TEST 15: 8259A HOST_SPEC_INTA 1-cycle skew, simultaneous rising-edge
    //          preservation, & 55,000+ concurrent IRQ collision stress test
    // =========================================================================
    std::printf("[T15] 8259A HOST_SPEC_INTA 1-cycle skew, rising-edge preservation & 55k+ IRQ collisions\n");
    // Program standard DOS PIC vector bases: Master 0x08 (0x08..0x0F), Slave 0x70 (0x70..0x77)
    env.dut.isa_irq = 0;
    env.dut.pirq_n  = 0xFu;
    env.io_outb(0x04D0, 0x00u); // ELCR1 = all edge-triggered
    env.io_outb(0x04D1, 0x00u); // ELCR2 = all edge-triggered
    env.io_outb(0x0043, 0x30u); // Disarm PIT Ch0 (OUT0=0) during deterministic cycle tests
    env.io_outb(0x0020, 0x11u); env.io_outb(0x0021, 0x08u); env.io_outb(0x0021, 0x04u); env.io_outb(0x0021, 0x01u);
    env.io_outb(0x00A0, 0x11u); env.io_outb(0x00A1, 0x70u); env.io_outb(0x00A1, 0x02u); env.io_outb(0x00A1, 0x01u);
    env.io_outb(0x0021, 0x00u); env.io_outb(0x00A1, 0x00u);
    env.io_outb(0x0020, 0x0Bu); // Default Master OCW3 read = ISR
    env.io_outb(0x00A0, 0x0Bu); // Default Slave  OCW3 read = ISR
    for (int i = 0; i < 8; ++i) env.tick();

    // 15a-1: Master IRQ1 arriving on T-1 -> T while HOST_SPEC_INTA samples IRQ5 (0x0D) on cycle T
    env.wait_host_ready();
    env.dut.isa_irq = (1u << 5);
    env.tick(); // Edge E0: m_irr_q[5] <= 1
    env.dut.isa_irq = (1u << 5) | (1u << 1);
    env.tick(); // Edge E1 (T-1 -> T): inta_vec_q <= 0x0D, m_irr_q[1] <= 1
    uint8_t v15_a1 = env.host_inta(); // Cycle T: latches 0x0D, pulses inta_req on T+1
    uint8_t m_isr_a1 = env.io_inb(0x0020);
    env.io_outb(0x0020, 0x0Au);
    uint8_t m_irr_a1 = env.io_inb(0x0020);
    env.io_outb(0x0020, 0x0Bu);
    env.check(v15_a1 == 0x0Du && m_isr_a1 == 0x20u && (m_irr_a1 & 0x22u) == 0x02u,
              "T15a-1: IRQ1 on T-1->T preserves IRQ5 INTA ack (ISR=0x20, IRR[5]=0, IRR[1]=1)");
    // Clear IRQ5, send Master EOI, verify next INTA is IRQ1 (0x09) and NOT spurious INT 0x0D
    env.dut.isa_irq = (1u << 1);
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    uint8_t v15_a1_next = env.dut.sb_intr ? env.host_inta() : 0xFFu;
    env.dut.isa_irq = 0;
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    env.check(v15_a1_next == 0x09u && env.dut.sb_intr == 0,
              "T15a-1: Follow-up INTA delivers pending IRQ1 (0x09) with zero spurious INT 0x0D");

    // 15a-2: Slave cascade IRQ12 arriving so s_int_q asserts on T-1 -> T while INTA samples IRQ5 (0x0D)
    env.wait_host_ready();
    env.dut.isa_irq = (1u << 5) | (1u << 12);
    env.tick(); // Edge E0: m_irr_q[5] <= 1, s_irr_q[4] <= 1 (s_int_q still 0 during T-1)
    env.tick(); // Edge E1 (T-1 -> T): inta_vec_q <= 0x0D, s_int_q <= 1, s_hi_cand_q <= 4
    uint8_t v15_a2 = env.host_inta();
    uint8_t m_isr_a2 = env.io_inb(0x0020);
    uint8_t s_isr_a2 = env.io_inb(0x00A0);
    env.check(v15_a2 == 0x0Du && m_isr_a2 == 0x20u && s_isr_a2 == 0x00u,
              "T15a-2: Cascade IRQ12 on T-1->T does not corrupt Master/Slave ISR during IRQ5 INTA");
    env.dut.isa_irq = (1u << 12);
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    uint8_t v15_a2_next = env.dut.sb_intr ? env.host_inta() : 0xFFu;
    uint8_t m_isr_a2_n  = env.io_inb(0x0020);
    uint8_t s_isr_a2_n  = env.io_inb(0x00A0);
    env.dut.isa_irq = 0;
    env.io_outb(0x00A0, 0x20u);
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    env.check(v15_a2_next == 0x74u && m_isr_a2_n == 0x04u && s_isr_a2_n == 0x10u && env.dut.sb_intr == 0,
              "T15a-2: Follow-up INTA cleanly acknowledges Slave IRQ12 (0x74)");

    // 15a-3: Swept phase collision of real 8254 PIT Ch0 IRQ0 edge vs IRQ5 HOST_SPEC_INTA
    bool pit_skew_ok = true;
    int  pit_0d_08_collisions = 0;
    for (int delay = 0; delay < 90; ++delay) {
        env.io_outb(0x0043, 0x30u); // Mode 0, OUT0=0
        env.io_outb(0x0040, 0x01u);
        env.io_outb(0x0040, 0x00u); // Fires OUT0 0->1 after 1 PIT tick (~67 clk_cpu cycles)
        for (int d = 0; d < delay; ++d) env.tick();
        env.wait_host_ready();
        env.dut.isa_irq = (1u << 5);
        env.tick();
        env.tick();
        uint8_t va = env.host_inta();
        uint8_t isra = env.io_inb(0x0020);
        if (va == 0x0Du) {
            if (isra != 0x20u) pit_skew_ok = false;
            env.dut.isa_irq = 0;
            env.io_outb(0x0020, 0x20u);
            // Wait for PIT IRQ0 to finish firing and acknowledge it
            int g = 0;
            while (!env.dut.sb_intr && g++ < 250) env.tick();
            if (!env.dut.sb_intr) { pit_skew_ok = false; }
            else {
                uint8_t vb = env.host_inta();
                uint8_t isrb = env.io_inb(0x0020);
                if (vb != 0x08u || isrb != 0x01u) pit_skew_ok = false;
                else pit_0d_08_collisions++;
                env.io_outb(0x0020, 0x20u);
            }
        } else if (va == 0x08u) {
            if (isra != 0x01u) pit_skew_ok = false;
            env.io_outb(0x0020, 0x20u);
            for (int k = 0; k < 4; ++k) env.tick();
            if (!env.dut.sb_intr) { pit_skew_ok = false; }
            else {
                uint8_t vb = env.host_inta();
                uint8_t isrb = env.io_inb(0x0020);
                if (vb != 0x0Du || isrb != 0x20u) pit_skew_ok = false;
                env.dut.isa_irq = 0;
                env.io_outb(0x0020, 0x20u);
            }
        } else {
            pit_skew_ok = false;
        }
        env.io_outb(0x0043, 0x30u);
        for (int k = 0; k < 4; ++k) env.tick();
        if (env.dut.sb_intr) pit_skew_ok = false;
    }
    env.check(pit_skew_ok && pit_0d_08_collisions > 0,
              "T15a-3: 90-phase sweep of 8254 PIT IRQ0 vs IRQ5 HOST_SPEC_INTA has 0 skew/spurious errors");

    // 15b-1: Simultaneous 0->1 rising edge on Master IRQ5 during inta_req cycle (T+1 -> T+2)
    env.wait_host_ready();
    env.dut.isa_irq = (1u << 5);
    env.tick();
    env.dut.isa_irq = 0;
    env.tick(); // IRQ5 latched in m_irr_q[5], m_prev_q[5]==0, sb_intr==1
    env.dut.h_valid       = 1;
    env.dut.h_is_special  = 1;
    env.dut.h_special_cyc = 1; // HOST_SPEC_INTA on cycle T
    env.tick();                // Edge T -> T+1: inta_req == 1 during T+1
    env.host_idle();
    env.dut.isa_irq = (1u << 5); // Simultaneous new 0->1 rising edge on cycle T+1
    uint8_t v15_b1 = static_cast<uint8_t>(env.dut.h_rdata & 0xFFu);
    env.tick();                // Edge T+1 -> T+2: acks 1st IRQ5 and preserves 2nd rising edge
    uint8_t m_isr_b1 = env.io_inb(0x0020);
    env.io_outb(0x0020, 0x0Au);
    uint8_t m_irr_b1 = env.io_inb(0x0020);
    env.io_outb(0x0020, 0x0Bu);
    env.io_outb(0x0020, 0x20u); // EOI for 1st IRQ5 while 2nd IRQ5 remains pending
    for (int i = 0; i < 4; ++i) env.tick();
    uint8_t v15_b1_second = env.dut.sb_intr ? env.host_inta() : 0xFFu;
    env.dut.isa_irq = 0;
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    env.check(v15_b1 == 0x0Du && m_isr_b1 == 0x20u && (m_irr_b1 & 0x20u) == 0x20u &&
              v15_b1_second == 0x0Du && env.dut.sb_intr == 0,
              "T15b-1: Simultaneous Master IRQ5 rising edge on inta_req cycle is preserved (0 lost edges)");

    // 15b-2: Simultaneous 0->1 rising edge on Slave IRQ12 during inta_req cycle (T+1 -> T+2)
    env.wait_host_ready();
    env.dut.isa_irq = (1u << 12);
    env.tick();
    env.dut.isa_irq = 0;
    env.tick();
    env.tick(); // s_irr_q[4]==1, s_prev_q[4]==0, s_int_q==1, sb_intr==1
    env.dut.h_valid       = 1;
    env.dut.h_is_special  = 1;
    env.dut.h_special_cyc = 1; // HOST_SPEC_INTA on cycle T
    env.tick();                // Edge T -> T+1: inta_req == 1 during T+1
    env.host_idle();
    env.dut.isa_irq = (1u << 12); // Simultaneous new 0->1 rising edge on Slave IRQ12 during T+1
    uint8_t v15_b2 = static_cast<uint8_t>(env.dut.h_rdata & 0xFFu);
    env.tick();                // Edge T+1 -> T+2
    uint8_t s_isr_b2 = env.io_inb(0x00A0);
    env.io_outb(0x00A0, 0x0Au);
    uint8_t s_irr_b2 = env.io_inb(0x00A0);
    env.io_outb(0x00A0, 0x0Bu);
    env.io_outb(0x00A0, 0x20u);
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    uint8_t v15_b2_second = env.dut.sb_intr ? env.host_inta() : 0xFFu;
    env.dut.isa_irq = 0;
    env.io_outb(0x00A0, 0x20u);
    env.io_outb(0x0020, 0x20u);
    for (int i = 0; i < 4; ++i) env.tick();
    env.check(v15_b2 == 0x74u && s_isr_b2 == 0x10u && (s_irr_b2 & 0x10u) == 0x10u &&
              v15_b2_second == 0x74u && env.dut.sb_intr == 0,
              "T15b-2: Simultaneous Slave IRQ12 rising edge on inta_req cycle is preserved (0 lost edges)");

    // 15c: 55,000+ concurrent randomized & phase-swept IRQ collisions (IRQ0, IRQ1, IRQ5, IRQ12, IRQ14)
    env.io_outb(0x0043, 0x34u); // PIT Ch0 Mode 2 rate generator
    env.io_outb(0x0040, 0x04u);
    env.io_outb(0x0040, 0x00u); // Continuous IRQ0 pulses (~300 kHz in sim time)

    uint32_t rng = 0xC0DE1234u;
    auto next_rng = [&]() -> uint32_t {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    };

    // Device channels: 0=IRQ1 (0x09), 1=IRQ5 (SB16 INT 0x0D), 2=IRQ12 (0x74), 3=IRQ14 (0x76)
    const int     dev_irq_bit[4] = {1, 5, 12, 14};
    const uint8_t dev_vec[4]     = {0x09u, 0x0Du, 0x74u, 0x76u};
    bool     dev_line[4]      = {false, false, false, false};
    int      dev_pend_cnt[4]  = {0, 0, 0, 0};
    uint64_t dev_set_cycle[4] = {0, 0, 0, 0};
    uint64_t dev_sent[4]      = {0, 0, 0, 0};
    uint64_t dev_acked[4]     = {0, 0, 0, 0};
    uint64_t pit_acked        = 0;
    uint64_t t1_reedges       = 0;

    auto sync_isa_lines = [&]() {
        uint16_t mask = 0;
        for (int k = 0; k < 4; ++k) {
            if (dev_line[k]) mask |= static_cast<uint16_t>(1u << dev_irq_bit[k]);
        }
        env.dut.isa_irq = mask;
    };

    auto trigger_dev = [&](int k) {
        if (dev_pend_cnt[k] == 0 && !dev_line[k]) {
            dev_line[k]      = true;
            dev_set_cycle[k] = env.cycle;
            dev_pend_cnt[k]  = 1;
            dev_sent[k]++;
            sync_isa_lines();
        }
    };

    uint64_t total_intas        = 0;
    uint64_t vec_isr_mismatches = 0;
    uint64_t drain_timeouts     = 0;
    uint64_t spurious_int0d     = 0;
    uint64_t spurious_other     = 0;
    const uint64_t TARGET_INTAS = 55000;
    bool draining = false;
    int  idle_drain_ticks = 0;

    while (true) {
        if (!draining && total_intas >= TARGET_INTAS) {
            draining = true;
            env.io_outb(0x0043, 0x30u); // Stop PIT Ch0 so pending IRQs drain cleanly
        }
        if (!draining) {
            uint32_t r = next_rng();
            trigger_dev(r & 3u);
            if (r & 0x10u) trigger_dev((r >> 2) & 3u);
        }

        // Wait for sb_intr while injecting random background edges
        int wait_guard = 0;
        while (!env.dut.sb_intr) {
            if (!draining) {
                uint32_t r = next_rng();
                if ((r & 3u) == 0u) trigger_dev((r >> 2) & 3u);
            } else {
                bool any_pending = false;
                for (int k = 0; k < 4; ++k) if (dev_pend_cnt[k] > 0) any_pending = true;
                if (!any_pending && ++idle_drain_ticks > 20) break;
            }
            env.tick();
            if (++wait_guard > 5000) {
                drain_timeouts++;
                break;
            }
        }
        if (draining && !env.dut.sb_intr) {
            bool any_pending = false;
            for (int k = 0; k < 4; ++k) if (dev_pend_cnt[k] > 0) any_pending = true;
            if (!any_pending) break;
        }
        if (wait_guard > 5000) break;

        // Deliberately inject T-2 / T-1 / T collision edges right before HOST_SPEC_INTA
        env.wait_host_ready();
        if (!draining) {
            uint32_t r = next_rng();
            int mode = int(total_intas & 7ULL);
            if (mode == 0 && dev_pend_cnt[1] == 1 && dev_pend_cnt[0] == 0) {
                // Force exact T-1 -> T Master IRQ1 vs SB16 IRQ5 collision
                trigger_dev(0);
                env.tick();
            } else if (mode == 1 && dev_pend_cnt[1] == 1 && dev_pend_cnt[2] == 0) {
                // Force exact T-1 -> T Slave IRQ12 vs SB16 IRQ5 collision
                trigger_dev(2);
                env.tick();
                env.tick();
            } else if (mode == 2) {
                trigger_dev(r & 3u);
                if (r & 0x10u) env.tick();
            } else if (mode == 3) {
                for (unsigned s = 0; s < ((r >> 4) & 3u); ++s) env.tick();
            }
        }

        // Issue HOST_SPEC_INTA on cycle T
        env.wait_host_ready();
        // Prepare pulsed re-trigger on T+1 inta_req cycle when candidate is already latched in IRR
        int pulse_ch = -1;
        if (!draining && ((total_intas % 3ULL) == 0ULL)) {
            int cand = int((total_intas / 3ULL) & 3ULL);
            if (dev_line[cand] && dev_pend_cnt[cand] == 1 && (env.cycle >= dev_set_cycle[cand] + 2ULL)) {
                dev_line[cand] = false;
                sync_isa_lines();
                pulse_ch = cand;
            }
        }

        env.dut.h_valid       = 1;
        env.dut.h_is_special  = 1;
        env.dut.h_special_cyc = 1; // HOST_SPEC_INTA
        env.tick();                // Edge T -> T+1 (prev_q samples 0 for pulse_ch; inta_req == 1 on T+1)
        env.host_idle();

        uint8_t vec_t1 = static_cast<uint8_t>(env.dut.h_rdata & 0xFFu);
        if (pulse_ch >= 0 && env.dut.h_rvalid && vec_t1 == dev_vec[pulse_ch]) {
            // Drive fresh 0->1 rising edge on the exact channel being acknowledged during inta_req==1
            dev_line[pulse_ch]      = true;
            dev_set_cycle[pulse_ch] = env.cycle;
            dev_pend_cnt[pulse_ch]  = 2;
            dev_sent[pulse_ch]++;
            t1_reedges++;
            sync_isa_lines();
        } else if (!draining && ((next_rng() & 3u) == 0u)) {
            trigger_dev(next_rng() & 3u);
        }

        int rguard = 0;
        while (!env.dut.h_rvalid && rguard++ < 100) env.tick();
        uint8_t vec = static_cast<uint8_t>(env.dut.h_rdata & 0xFFu);
        env.tick(); // Edge T+1 -> T+2 (executes inta_req acknowledge)
        total_intas++;

        // Verify ISR bit in 8259A matches returned vector 100% of the time
        uint8_t m_isr = env.io_inb(0x0020);
        if (vec >= 0x08u && vec <= 0x0Fu) {
            uint8_t m_bit = vec - 0x08u;
            if (m_bit == 2u || (m_isr & (1u << m_bit)) == 0u) {
                vec_isr_mismatches++;
            }
            if (m_bit == 0u) {
                pit_acked++;
            } else if (m_bit == 1u || m_bit == 5u) {
                int ch = (m_bit == 1u) ? 0 : 1;
                if (dev_pend_cnt[ch] == 0) {
                    if (ch == 1) spurious_int0d++;
                    else         spurious_other++;
                } else {
                    dev_pend_cnt[ch]--;
                    dev_acked[ch]++;
                    if (dev_pend_cnt[ch] == 0) {
                        dev_line[ch] = false;
                        sync_isa_lines();
                    }
                }
            } else {
                vec_isr_mismatches++;
            }
            env.io_outb(0x0020, 0x20u); // Master EOI
        } else if (vec >= 0x70u && vec <= 0x77u) {
            uint8_t s_bit = vec - 0x70u;
            uint8_t s_isr = env.io_inb(0x00A0);
            if ((m_isr & 0x04u) == 0u || (s_isr & (1u << s_bit)) == 0u) {
                vec_isr_mismatches++;
            }
            if (s_bit == 4u || s_bit == 6u) {
                int ch = (s_bit == 4u) ? 2 : 3;
                if (dev_pend_cnt[ch] == 0) {
                    spurious_other++;
                } else {
                    dev_pend_cnt[ch]--;
                    dev_acked[ch]++;
                    if (dev_pend_cnt[ch] == 0) {
                        dev_line[ch] = false;
                        sync_isa_lines();
                    }
                }
            } else {
                vec_isr_mismatches++;
            }
            env.io_outb(0x00A0, 0x20u); // Slave EOI
            env.io_outb(0x0020, 0x20u); // Master EOI
        } else {
            vec_isr_mismatches++;
        }
    }

    // Drain any final in-flight PIT IRQ0 latched right as PIT was disarmed
    for (int d = 0; d < 4; ++d) {
        for (int k = 0; k < 4; ++k) env.tick();
        if (env.dut.sb_intr) {
            uint8_t v = env.host_inta();
            if (v == 0x08u) { pit_acked++; env.io_outb(0x0020, 0x20u); }
        }
    }

    uint64_t lost_edges = 0;
    for (int k = 0; k < 4; ++k) {
        if (dev_sent[k] != dev_acked[k]) {
            lost_edges += (dev_sent[k] > dev_acked[k]) ? (dev_sent[k] - dev_acked[k]) : (dev_acked[k] - dev_sent[k]);
        }
    }
    std::printf("  [T15c stats] INTAs=%llu (PIT0=%llu, IRQ1=%llu/%llu, IRQ5=%llu/%llu, IRQ12=%llu/%llu, IRQ14=%llu/%llu, T1_reedges=%llu) "
                "mismatches=%llu spurious_0D=%llu spurious_other=%llu lost_edges=%llu timeouts=%llu\n",
                (unsigned long long)total_intas, (unsigned long long)pit_acked,
                (unsigned long long)dev_acked[0], (unsigned long long)dev_sent[0],
                (unsigned long long)dev_acked[1], (unsigned long long)dev_sent[1],
                (unsigned long long)dev_acked[2], (unsigned long long)dev_sent[2],
                (unsigned long long)dev_acked[3], (unsigned long long)dev_sent[3],
                (unsigned long long)t1_reedges,
                (unsigned long long)vec_isr_mismatches,
                (unsigned long long)spurious_int0d,
                (unsigned long long)spurious_other,
                (unsigned long long)lost_edges,
                (unsigned long long)drain_timeouts);
    env.check(total_intas >= 50000ULL && pit_acked > 1000ULL &&
              dev_sent[0] > 1000ULL && dev_sent[1] > 1000ULL &&
              dev_sent[2] > 1000ULL && dev_sent[3] > 1000ULL &&
              t1_reedges > 500ULL && drain_timeouts == 0ULL &&
              vec_isr_mismatches == 0ULL && spurious_int0d == 0ULL &&
              spurious_other == 0ULL && lost_edges == 0ULL,
              "T15c: 55,000+ concurrent IRQ0/1/5/12/14 HOST_SPEC_INTA collisions (0 mismatches, 0 spurious, 0 lost edges)");

    // 15d: Award TX97-X vs SeaBIOS automatic PCI PIRQ routing (tx97_pirq_swizzle)
    {
        uint8_t saved_imr_m = env.io_inb(0x0021);
        uint8_t saved_imr_s = env.io_inb(0x00A1);
        uint8_t saved_elcr2 = env.io_inb(0x04D1);

        env.dut.pirq_n = 0xFu;
        env.io_outb(0x0021, static_cast<uint8_t>(~(1u << 2)));                  // Unmask Master IRQ2 cascade
        env.io_outb(0x00A1, static_cast<uint8_t>(~((1u << 2) | (1u << 3))));    // Unmask Slave IRQ10 & IRQ11
        env.io_outb(0x04D1, 0x0Cu);                                             // IRQ10 & IRQ11 level-triggered

        // Case 1: Award TX97-X table: PIRQA#=0x80 (disabled), PIRQB#=0x80, PIRQC#=0x0B (NIC), PIRQD#=0x0A (VGA)
        env.pci_cfg_wr8(0, 1, 0, 0x60, 0x80u);
        env.pci_cfg_wr8(0, 1, 0, 0x61, 0x80u);
        env.pci_cfg_wr8(0, 1, 0, 0x62, 0x0Bu);
        env.pci_cfg_wr8(0, 1, 0, 0x63, 0x0Au);

        // Assert pirq_n[3]=0 (00:0B.0 INTB# NIC) -> swizzled to PIRQC# -> Slave IRQ11 (vector 0x73)
        env.dut.pirq_n = 0x7u;
        for (int i = 0; i < 16 && !env.dut.sb_intr; ++i) env.tick();
        uint8_t award_nic_vec = env.dut.sb_intr ? env.host_inta() : 0xFFu;
        env.dut.pirq_n = 0xFu;
        env.io_outb(0x00A0, 0x20u);
        env.io_outb(0x0020, 0x20u);
        for (int i = 0; i < 8; ++i) env.tick();
        bool award_nic_clr = (env.dut.sb_intr == 0);

        // Assert pirq_n[0]=0 (00:09.0 INTA# VGA) -> swizzled to PIRQD# -> Slave IRQ10 (vector 0x72)
        env.dut.pirq_n = 0xEu;
        for (int i = 0; i < 16 && !env.dut.sb_intr; ++i) env.tick();
        uint8_t award_vga_vec = env.dut.sb_intr ? env.host_inta() : 0xFFu;
        env.dut.pirq_n = 0xFu;
        env.io_outb(0x00A0, 0x20u);
        env.io_outb(0x0020, 0x20u);
        for (int i = 0; i < 8; ++i) env.tick();
        bool award_vga_clr = (env.dut.sb_intr == 0);

        // Case 2: SeaBIOS table: PIRQA#=0x0A (VGA), PIRQB#=0x80, PIRQC#=0x80 (disabled), PIRQD#=0x0B (NIC)
        env.pci_cfg_wr8(0, 1, 0, 0x60, 0x0Au);
        env.pci_cfg_wr8(0, 1, 0, 0x61, 0x80u);
        env.pci_cfg_wr8(0, 1, 0, 0x62, 0x80u);
        env.pci_cfg_wr8(0, 1, 0, 0x63, 0x0Bu);

        env.dut.pirq_n = 0xEu; // pirq_n[0]=0 -> PIRQA# -> IRQ10 (0x72)
        for (int i = 0; i < 16 && !env.dut.sb_intr; ++i) env.tick();
        uint8_t sea_vga_vec = env.dut.sb_intr ? env.host_inta() : 0xFFu;
        env.dut.pirq_n = 0xFu;
        env.io_outb(0x00A0, 0x20u);
        env.io_outb(0x0020, 0x20u);
        for (int i = 0; i < 8; ++i) env.tick();

        env.dut.pirq_n = 0x7u; // pirq_n[3]=0 -> PIRQD# -> IRQ11 (0x73)
        for (int i = 0; i < 16 && !env.dut.sb_intr; ++i) env.tick();
        uint8_t sea_nic_vec = env.dut.sb_intr ? env.host_inta() : 0xFFu;
        env.dut.pirq_n = 0xFu;
        env.io_outb(0x00A0, 0x20u);
        env.io_outb(0x0020, 0x20u);
        for (int i = 0; i < 8; ++i) env.tick();

        env.pci_cfg_wr8(0, 1, 0, 0x60, 0x80u);
        env.pci_cfg_wr8(0, 1, 0, 0x63, 0x80u);
        env.io_outb(0x04D1, saved_elcr2);
        env.io_outb(0x00A1, saved_imr_s);
        env.io_outb(0x0021, saved_imr_m);

        env.check(award_nic_vec == 0x73u && award_nic_clr &&
                  award_vga_vec == 0x72u && award_vga_clr &&
                  sea_vga_vec == 0x72u && sea_nic_vec == 0x73u,
                  "T15d: Award TX97-X tx97_pirq_swizzle (PIRQC#/D#) & SeaBIOS (PIRQA#/D#) route VGA/NIC IRQs cleanly");
    }

#if defined(DOS_ULTIMATE) && DOS_ULTIMATE
    // =========================================================================
    // TEST 16: DOS_ULTIMATE=1 Zero-Latency NIC DDR3 Mailbox Port (2'd3)
    //   - Verify 0 added cycles on grant_host_ddr / host_rsp under same-cycle
    //     contention with nic_ddr_req
    //   - Verify concurrent Host DRAM + PIIX4 ATA BM-DMA + NIC DDR3 traffic
    //   - Verify safe drain of in-flight 2'd3 read across NIC soft-reset drop
    // =========================================================================
    std::printf("[T16] DOS_ULTIMATE=1 NIC DDR3 mailbox port (0 added host cycles + soft-reset drain)\n");
    static constexpr uint32_t ENET_BASE = 0x03FE0000u;

    // 16a) Baseline host DRAM read latency with nic_ddr_req idle
    env.ddr_poke64(DDR3_DRAM_BASE + 0x2000u, 0xCAFEBABE11223344ULL);
    env.ddr_poke64(ENET_BASE + 0x10u,        0x3130485445435050ULL);
    env.host_idle();
    env.dut.nic_ddr_valid = 0;
    while (!env.dut.h_ready) env.tick();

    uint64_t t0_base = env.cycle;
    env.dut.h_valid = 1;
    env.dut.h_is_io = 0;
    env.dut.h_we    = 0;
    env.dut.h_addr  = 0x002000u * 8u;
    env.dut.h_be    = 0xFFu;
    env.tick();
    env.host_idle();
    while (!env.dut.h_rvalid) env.tick();
    uint64_t lat_base = env.cycle - t0_base;
    uint64_t h_rd0    = env.dut.h_rdata;
    env.tick();

    // 16b) Exact same-cycle contention: assert host DRAM read AND nic_ddr_req read together
    while (!env.dut.h_ready) env.tick();
    uint64_t t0_cont = env.cycle;
    env.dut.h_valid          = 1;
    env.dut.h_is_io          = 0;
    env.dut.h_we             = 0;
    env.dut.h_addr           = 0x002000u * 8u;
    env.dut.h_be             = 0xFFu;
    env.dut.nic_ddr_valid    = 1;
    env.dut.nic_ddr_we       = 0;
    env.dut.nic_ddr_addr     = ENET_BASE + 0x10u;
    env.dut.nic_ddr_be       = 0xFFu;
    env.tick(); // Host latches into H_DRAM_REQ; NIC wins idle cycle or waits behind H_DRAM_REQ
    env.host_idle();

    // Drive a second back-to-back NIC request across H_DRAM_REQ so NIC contends directly with H_DRAM_REQ
    bool nic_acc1 = (env.dut.nic_ddr_ready != 0);
    if (nic_acc1) {
        env.dut.nic_ddr_addr = ENET_BASE + 0x11u;
        env.ddr_poke64(ENET_BASE + 0x11u, 0xA5A55A5AF00DFACEULL);
    }
    bool     saw_nic_rv = false;
    uint64_t nic_rd_val = 0;
    uint64_t lat_cont   = 0;
    uint64_t h_rd1      = 0;
    for (int g = 0; g < 32; ++g) {
        env.dut.eval();
        bool rdy = (env.dut.nic_ddr_valid != 0) && (env.dut.nic_ddr_ready != 0);
        if (env.dut.nic_ddr_rvalid) {
            saw_nic_rv = true;
            nic_rd_val = env.dut.nic_ddr_rdata;
        }
        if (lat_cont == 0 && env.dut.h_rvalid) {
            lat_cont = env.cycle - t0_cont;
            h_rd1    = env.dut.h_rdata;
        }
        if (lat_cont != 0 && saw_nic_rv && !env.dut.nic_ddr_valid) break;
        env.tick();
        if (rdy) env.dut.nic_ddr_valid = 0;
    }
    env.tick();

    // Also measure direct H_DRAM_REQ vs nic_ddr_req contention on the exact grant cycle:
    // Start host read on T -> T+1 (H_MEM_DEC) -> T+2 (H_DRAM_REQ), assert nic_ddr_req on T+2!
    while (!env.dut.h_ready) env.tick();
    uint64_t t0_exact = env.cycle;
    env.dut.h_valid = 1;
    env.dut.h_is_io = 0;
    env.dut.h_we    = 0;
    env.dut.h_addr  = 0x002000u * 8u;
    env.dut.h_be    = 0xFFu;
    env.tick(); // H_IDLE -> H_MEM_DEC
    env.host_idle();
    env.tick(); // H_MEM_DEC -> H_DRAM_REQ
    env.dut.nic_ddr_valid    = 1;
    env.dut.nic_ddr_we       = 0;
    env.dut.nic_ddr_addr     = ENET_BASE + 0x10u;
    env.dut.nic_ddr_be       = 0xFFu;
    env.dut.eval();
    bool nic_blocked_by_host = (env.dut.nic_ddr_ready == 0);
    uint64_t lat_exact = 0;
    bool     nic_done_after = false;
    uint64_t nic_after_val  = 0;
    for (int g = 0; g < 32; ++g) {
        env.dut.eval();
        bool rdy = (env.dut.nic_ddr_valid != 0) && (env.dut.nic_ddr_ready != 0);
        if (lat_exact == 0 && env.dut.h_rvalid) lat_exact = env.cycle - t0_exact;
        if (env.dut.nic_ddr_rvalid) { nic_done_after = true; nic_after_val = env.dut.nic_ddr_rdata; }
        if (lat_exact != 0 && nic_done_after && !env.dut.nic_ddr_valid) break;
        env.tick();
        if (rdy) env.dut.nic_ddr_valid = 0;
    }
    env.tick();
    env.check(h_rd0 == 0xCAFEBABE11223344ULL && h_rd1 == h_rd0 &&
              nic_blocked_by_host && lat_exact == lat_base &&
              nic_done_after && nic_after_val == 0x3130485445435050ULL,
              "T16a: Exact H_DRAM_REQ vs nic_ddr_req contention adds 0 cycles to host_rsp & serves NIC read cleanly");

    // 16c) Concurrent Host DRAM R/W + PIIX4 ATA BM-DMA + 64 NIC DDR3 mailbox R/W beats
    // Re-enable PIIX4 Fn1 BAR4 (0xF000) + HDD0 mount after T14b warm reset
    env.dut.ide_img_size_0  = env.hdd0.size();
    env.dut.ide_img_mounted = 1u;
    env.tick();
    env.dut.ide_img_mounted = 0u;
    env.tick();
    env.pci_cfg_wr32(0, 1, 1, 0x20, 0x0000F001u);
    env.pci_cfg_wr8(0, 1, 1, 0x04, 0x05u);

    const uint32_t prdt16 = 0x00120000u;
    env.dram_poke32(prdt16 + 0, 0x00240000u);
    env.dram_poke32(prdt16 + 4, 0x80000000u | 512u);
    env.io_outb(0xF000, 0x00u);
    env.io_outb(0xF002, 0x06u);
    env.io_outl(0xF004, prdt16);
    env.io_outb(0x01F2, 1u);
    env.io_outb(0x01F3, 7u);
    env.io_outb(0x01F4, 0u);
    env.io_outb(0x01F5, 0u);
    env.io_outb(0x01F6, 0xE0u);
    env.io_outb(0x01F7, 0xC8u); // ATA READ DMA LBA 7
    env.io_outb(0xF000, 0x09u);

    bool nic_stress_ok = true;
    for (uint32_t k = 0; k < 32; ++k) {
        uint64_t pat = 0x3130485400000000ULL ^ (uint64_t(k) * 0x0102030405060709ULL);
        // NIC write beat
        env.dut.nic_ddr_valid    = 1;
        env.dut.nic_ddr_we       = 1;
        env.dut.nic_ddr_addr     = ENET_BASE + 0x40u + k;
        env.dut.nic_ddr_wdata    = pat;
        env.dut.nic_ddr_be       = 0xFFu;
        int wg = 0;
        while (wg++ < 200) {
            env.dut.eval();
            bool rdy = (env.dut.nic_ddr_ready != 0);
            env.tick();
            if (rdy) break;
        }
        env.dut.nic_ddr_valid = 0;
        env.dut.nic_ddr_we    = 0;

        // Concurrent host DRAM write + read
        env.mem_write32(0x00340000u + k * 4u, 0xA0000000u ^ k);
        if (env.mem_read32(0x00340000u + k * 4u) != (0xA0000000u ^ k)) nic_stress_ok = false;

        // NIC readback beat
        env.dut.nic_ddr_valid    = 1;
        env.dut.nic_ddr_we       = 0;
        env.dut.nic_ddr_addr     = ENET_BASE + 0x40u + k;
        env.dut.nic_ddr_be       = 0xFFu;
        bool got_rv = false;
        uint64_t got_q = 0;
        int rg = 0;
        while (!got_rv && rg++ < 200) {
            env.dut.eval();
            bool rdy = (env.dut.nic_ddr_ready != 0);
            env.tick();
            if (rdy) env.dut.nic_ddr_valid = 0;
            if (env.dut.nic_ddr_rvalid) { got_rv = true; got_q = env.dut.nic_ddr_rdata; }
        }
        env.dut.nic_ddr_valid = 0;
        if (!got_rv || got_q != pat) nic_stress_ok = false;
    }
    int bmg = 0;
    while (((env.io_inb(0xF002) & 0x05u) != 0x04u) && bmg++ < 20000) env.tick();
    env.io_outb(0xF000, 0x00u);
    for (int i = 0; i < 512; ++i) {
        if (env.dram_peek8(0x00240000u + uint32_t(i)) != env.hdd0[7 * 512 + i]) nic_stress_ok = false;
    }
    env.check(nic_stress_ok, "T16b: Concurrent Host DRAM + PIIX4 ATA BM-DMA + 64 NIC DDR3 beats 100% coherent");

    // 16d) Mid-read NIC soft-reset drop safety: issue NIC read with multi-cycle DDR latency, drop valid immediately
    env.ddr_poke64(ENET_BASE + 0x99u, 0xDEAD10EC8029CAFEULL);
    env.dut.nic_ddr_valid    = 1;
    env.dut.nic_ddr_we       = 0;
    env.dut.nic_ddr_addr     = ENET_BASE + 0x99u;
    env.dut.nic_ddr_be       = 0xFFu;
    while (true) {
        env.dut.eval();
        bool rdy = (env.dut.nic_ddr_ready != 0);
        env.tick();
        if (rdy) break;
    }
    env.ddr_rd_delay      = 5; // Hold in-flight 2'd3 read open for 5 cycles
    env.dut.nic_ddr_valid = 0; // Simulate u_rtl8029 soft reset dropping request mid-flight
    bool leaked_to_host   = false;
    for (int i = 0; i < 10; ++i) {
        if (env.dut.h_rvalid) leaked_to_host = true;
        env.tick();
    }
    env.check(!leaked_to_host && env.mem_read64(0x002000u * 8u) == 0xCAFEBABE11223344ULL,
              "T16c: In-flight 2'd3 NIC read drains safely across NIC soft reset without leaking to host_rsp");
#endif

    // =========================================================================
    // TEST 17: Multi-Track Mixed-Mode ATAPI TOC, Sub-Channel Q & Red Book CD-DA
    // =========================================================================
    std::printf("[T17] Multi-Track Mixed-Mode ATAPI TOC, Sub-Channel Q & Red Book CD-DA\n");
    {
        auto put_toc_entry = [&](int idx, uint8_t ctl, uint8_t trk, uint32_t lba) {
            uint8_t* e = &env.toc2[8 + idx * 8];
            uint32_t a = lba + 150u;
            e[0] = ctl;
            e[1] = trk;
            e[2] = static_cast<uint8_t>(a / 4500u);
            e[3] = static_cast<uint8_t>((a / 75u) % 60u);
            e[4] = static_cast<uint8_t>(a % 75u);
            e[5] = static_cast<uint8_t>((lba >> 16) & 0xFFu);
            e[6] = static_cast<uint8_t>((lba >> 8) & 0xFFu);
            e[7] = static_cast<uint8_t>(lba & 0xFFu);
        };

        // 3-track mixed-mode disc:
        //   Track 1 (Data  0x14): LBA 0   (00:02:00)
        //   Track 2 (Audio 0x10): LBA 300 (00:06:00)
        //   Track 3 (Audio 0x10): LBA 450 (00:08:00), Lead-out 0xAA: LBA 452 (00:08:02)
        env.toc2.assign(1024, 0);
        env.toc2[0] = 1; // First track = 1
        env.toc2[1] = 3; // Last track  = 3
        env.toc2[2] = 4; // Descriptor count incl. lead-out
        env.toc2[3] = 1; // Valid = 1
        put_toc_entry(0, 0x14, 0x01, 0u);
        put_toc_entry(1, 0x10, 0x02, 300u);
        put_toc_entry(2, 0x10, 0x03, 450u);
        put_toc_entry(3, 0x10, 0xAA, 452u);

        // Populate deterministic Red Book PCM sectors at LBA 300..451 (152 sectors x 588 stereo samples)
        env.cdda2_base_lba = 300u;
        env.cdda2.resize(152u * 2352u);
        for (uint32_t f = 0; f < 152u; ++f) {
            for (uint32_t s = 0; s < 588u; ++s) {
                int16_t sl = static_cast<int16_t>(0x1000 + int((f * 17u + s) & 0x0FFFu));
                int16_t sr = static_cast<int16_t>(-0x1000 - int((f * 29u + s) & 0x0FFFu));
                size_t off = size_t(f) * 2352u + size_t(s) * 4u;
                env.cdda2[off + 0] = static_cast<uint8_t>(uint16_t(sl) & 0xFFu);
                env.cdda2[off + 1] = static_cast<uint8_t>(uint16_t(sl) >> 8);
                env.cdda2[off + 2] = static_cast<uint8_t>(uint16_t(sr) & 0xFFu);
                env.cdda2[off + 3] = static_cast<uint8_t>(uint16_t(sr) >> 8);
            }
        }

        // Mount Slot 4 (ide_blk[2]) and IMMEDIATELY issue READ TOC (AllocLen=4 header probe)
        // to stress concurrent TOC auto-load (0xC0000000..0xC0000001) + waiting ATAPI CDB!
        env.dut.ide_img_size_2  = 452ULL * 2048ULL;
        env.dut.ide_img_mounted = (1u << 2);
        env.tick();
        env.dut.ide_img_mounted = 0u;
        env.tick();

        auto run_cdb_pio = [&](const uint8_t cdb[12], std::vector<uint8_t>& out, bool* err_out = nullptr) {
            out.clear();
            env.io_outb(0x0171, 0x00);
            env.io_outb(0x0174, 0x00); env.io_outb(0x0175, 0x08);
            env.io_outb(0x0176, 0xA0);
            env.io_outb(0x0177, 0xA0);
            int g = 0;
            while ((env.io_inb(0x0177) & 0x88u) != 0x08u && g++ < 2000) env.tick();
            for (int i = 0; i < 6; ++i) {
                uint16_t w = uint16_t(cdb[i * 2]) | (uint16_t(cdb[i * 2 + 1]) << 8);
                env.io_outw(0x0170, w);
            }
            g = 0;
            while ((env.io_inb(0x0177) & 0x80u) != 0u && g++ < 4000) env.tick();
            uint8_t st = env.io_inb(0x0177);
            if (err_out) *err_out = ((st & 0x01u) != 0u);
            if (st & 0x08u) {
                uint16_t bc = uint16_t(env.io_inb(0x0174)) | (uint16_t(env.io_inb(0x0175)) << 8);
                int words = (bc + 1) / 2;
                for (int i = 0; i < words; ++i) {
                    uint16_t w = env.io_inw(0x0170);
                    out.push_back(static_cast<uint8_t>(w & 0xFFu));
                    out.push_back(static_cast<uint8_t>(w >> 8));
                }
                g = 0;
                while ((env.io_inb(0x0177) & 0x88u) != 0u && g++ < 500) env.tick();
            }
        };

        // 17a) First-command MODE SENSE (10) Page 0x2A probe (dyn_alloc_w_q == 0 at boot!) +
        //      READ TOC Format 00b, AllocLen = 4 header probe immediately after mount
        std::vector<uint8_t> buf;
        bool err = false;
        uint8_t cdb_boot_ms2a[12] = {0x5A, 0, 0x2A, 0,0,0,0, 0x00, 28, 0,0,0};
        run_cdb_pio(cdb_boot_ms2a, buf, &err);
        env.check(!err && buf.size() == 24u && (buf[8] & 0x3Fu) == 0x2Au && (buf[12] & 0x01u) == 0x01u,
                  "T17a0: Boot-time MODE SENSE (10) Page 0x2A prior to READ TOC returns full 24B capabilities");
        uint8_t cdb_ms6_0e[12] = {0x1A, 0, 0x0E, 0, 20, 0,0,0,0,0,0,0};
        run_cdb_pio(cdb_ms6_0e, buf, &err);
        env.check(!err && buf.size() == 20u && buf[0] == 0x13u && buf[4] == 0x0Eu && buf[5] == 0x0Eu &&
                  buf[12] == 0x01u && buf[13] == 0xFFu && buf[14] == 0x02u && buf[15] == 0xFFu,
                  "T17a0: MODE SENSE (6) Page 0x0E returns exact 20B Audio Control Page");

        uint8_t cdb_toc_hdr[12] = {0x43, 0x02, 0x00, 0,0,0, 0x00, 0x00, 0x04, 0,0,0};
        run_cdb_pio(cdb_toc_hdr, buf, &err);
        env.check(!err && buf.size() == 4u &&
                  buf[0] == 0x00u && buf[1] == 34u && buf[2] == 1u && buf[3] == 3u,
                  "T17a: READ TOC AllocLen=4 header probe returns Len=34, First=1, Last=3 after live TOC auto-load");

        // 17b) READ TOC Format 00b MSF from StartTrack=2 (Tracks 2, 3, 0xAA = 4+24 = 28 bytes)
        uint8_t cdb_toc_msf[12] = {0x43, 0x02, 0x00, 0,0,0, 0x02, 0x00, 64, 0,0,0};
        run_cdb_pio(cdb_toc_msf, buf, &err);
        env.check(!err && buf.size() == 28u &&
                  buf[0] == 0x00u && buf[1] == 26u && buf[2] == 1u && buf[3] == 3u &&
                  buf[5] == 0x10u && buf[6] == 0x02u && buf[9]  == 0u && buf[10] == 6u && buf[11] == 0u &&
                  buf[13]== 0x10u && buf[14]== 0x03u && buf[17] == 0u && buf[18] == 8u && buf[19] == 0u &&
                  buf[21]== 0x10u && buf[22]== 0xAAu && buf[25] == 0u && buf[26] == 8u && buf[27] == 2u,
                  "T17b: READ TOC MSF StartTrack=2 returns exact Audio CTL=0x10 & MSF for Tracks 2, 3, and 0xAA");

        // 17c) READ TOC Format 00b LBA from StartTrack=1 (Tracks 1, 2, 3, 0xAA = 36 bytes) + Format 01b Multi-session
        uint8_t cdb_toc_lba[12] = {0x43, 0x00, 0x00, 0,0,0, 0x01, 0x00, 64, 0,0,0};
        run_cdb_pio(cdb_toc_lba, buf, &err);
        auto rd_be32 = [&](const std::vector<uint8_t>& v, size_t o) -> uint32_t {
            return (uint32_t(v[o]) << 24) | (uint32_t(v[o + 1]) << 16) |
                   (uint32_t(v[o + 2]) << 8) | uint32_t(v[o + 3]);
        };
        env.check(!err && buf.size() == 36u &&
                  buf[5] == 0x14u && buf[6] == 1u && rd_be32(buf, 8)  == 0u &&
                  buf[13]== 0x10u && buf[14]== 2u && rd_be32(buf, 16) == 300u &&
                  buf[21]== 0x10u && buf[22]== 3u && rd_be32(buf, 24) == 450u &&
                  buf[29]== 0x10u && buf[30]== 0xAAu && rd_be32(buf, 32) == 452u,
                  "T17c: READ TOC LBA returns Data CTL=0x14 Track 1 & Audio CTL=0x10 Tracks 2..3 + Lead-out");

        uint8_t cdb_toc_ses[12] = {0x43, 0x02, 0x01, 0,0,0, 0x00, 0x00, 12, 0x40, 0,0};
        run_cdb_pio(cdb_toc_ses, buf, &err);
        env.check(!err && buf.size() == 12u && buf[1] == 10u && buf[2] == 1u && buf[3] == 1u &&
                  buf[6] == 1u && buf[10] == 2u && buf[11] == 0u,
                  "T17c: READ TOC Format 01b Multi-session returns Session 1..1 Track 1 at 00:02:00");

        // Invalid StartTrack = 9 -> SK=5 / ASC=0x24
        uint8_t cdb_toc_bad[12] = {0x43, 0x02, 0x00, 0,0,0, 0x09, 0x00, 20, 0,0,0};
        run_cdb_pio(cdb_toc_bad, buf, &err);
        uint8_t cdb_sense[12] = {0x03, 0,0,0, 18, 0,0,0,0,0,0,0};
        std::vector<uint8_t> sbuf;
        bool serr = false;
        run_cdb_pio(cdb_sense, sbuf, &serr);
        env.check(err && !serr && sbuf.size() >= 14u && (sbuf[2] & 0x0Fu) == 5u && sbuf[12] == 0x24u,
                  "T17c: READ TOC out-of-range StartTrack=9 reports ILLEGAL REQUEST (SK=5, ASC=0x24)");

        // 17d) MODE SENSE (10) Page 0x2A (AudioPlay=1) & Page 0x0E + MODE SELECT (10) volume update
        uint8_t cdb_ms2a[12] = {0x5A, 0, 0x2A, 0,0,0,0, 0x00, 28, 0,0,0};
        run_cdb_pio(cdb_ms2a, buf, &err);
        env.check(!err && buf.size() >= 16u && (buf[8] & 0x3Fu) == 0x2Au && (buf[12] & 0x01u) == 0x01u,
                  "T17d: MODE SENSE (10) Page 0x2A advertises AudioPlay=1 for SFF-8020i CD-DA drivers");

        uint8_t cdb_ms0e_cur[12] = {0x5A, 0, 0x0E, 0,0,0,0, 0x00, 24, 0,0,0};
        uint8_t cdb_ms0e_chg[12] = {0x5A, 0, 0x4E, 0,0,0,0, 0x00, 24, 0,0,0};
        std::vector<uint8_t> chg_buf;
        run_cdb_pio(cdb_ms0e_cur, buf, &err);
        run_cdb_pio(cdb_ms0e_chg, chg_buf, &serr);
        env.check(!err && !serr && buf.size() == 24u && chg_buf.size() == 24u &&
                  buf[8] == 0x0Eu && buf[9] == 0x0Eu &&
                  buf[16] == 0x01u && buf[17] == 0xFFu && buf[18] == 0x02u && buf[19] == 0xFFu &&
                  chg_buf[16] == 0x0Fu && chg_buf[17] == 0xFFu && chg_buf[18] == 0x0Fu && chg_buf[19] == 0xFFu,
                  "T17d: MODE SENSE (10) Page 0x0E returns default 0xFF stereo & PC=01b changeable mask");

        // MODE SELECT (10) (0x55): 8-byte header + 16-byte Page 0x0E setting Vol0=0x80, Vol1=0x40
        uint8_t msel_payload[24] = {
            0x00, 0x16, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x0E, 0x0E, 0x04, 0x00, 0x00, 0x00, 0x00, 0x4B,
            0x01, 0x80, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00
        };
        uint8_t cdb_msel10[12] = {0x55, 0x10, 0,0,0,0,0, 0x00, 24, 0,0,0};
        env.io_outb(0x0171, 0x00);
        env.io_outb(0x0174, 0x00); env.io_outb(0x0175, 0x08);
        env.io_outb(0x0176, 0xA0);
        env.io_outb(0x0177, 0xA0);
        guard = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0x08u && guard++ < 1000) env.tick();
        for (int i = 0; i < 6; ++i) {
            env.io_outw(0x0170, uint16_t(cdb_msel10[i * 2]) | (uint16_t(cdb_msel10[i * 2 + 1]) << 8));
        }
        guard = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0x08u && guard++ < 1000) env.tick();
        for (int i = 0; i < 12; ++i) {
            env.io_outw(0x0170, uint16_t(msel_payload[i * 2]) | (uint16_t(msel_payload[i * 2 + 1]) << 8));
        }
        guard = 0;
        while ((env.io_inb(0x0177) & 0x88u) != 0u && guard++ < 1000) env.tick();
        run_cdb_pio(cdb_ms0e_cur, buf, &err);
        env.check(!err && env.dut.cdda_vol_l == 0x80u && env.dut.cdda_vol_r == 0x40u &&
                  buf[17] == 0x80u && buf[19] == 0x40u,
                  "T17d: MODE SELECT (10) Page 0x0E updates live CD-DA volume (0x80 / 0x40) & readback");

        // 17e) READ SUB-CHANNEL idle (0x15), PLAY AUDIO MSF (0x47), PAUSE/RESUME (0x4B),
        //      588-sample frame exactness, and 0x11 -> 0x12 -> 0x11 -> 0x13 -> 0x15 lifecycle
        uint8_t cdb_subq[12] = {0x42, 0x02, 0x40, 0x01, 0,0, 0, 0x00, 16, 0,0,0};
        run_cdb_pio(cdb_subq, buf, &err);
        env.check(!err && buf.size() == 16u && buf[1] == 0x15u,
                  "T17e: READ SUB-CHANNEL reports 0x15 (Idle) prior to audio playback");

        env.cdda_pushed.clear();
        env.dut.cdda_need_data  = 1;
        env.dut.cdda_fifo_empty = 0; // Simulate audio FIFO holding samples during playback

        // Play 1 sector of Track 2: MSF 00:06:00 (LBA 300) -> 00:06:01 (LBA 301) = 588 stereo samples
        uint8_t cdb_play_msf[12] = {0x47, 0, 0, 0, 6, 0, 0, 6, 1, 0,0,0};
        run_cdb_pio(cdb_play_msf, buf, &err);
        env.check(!err && env.dut.cdda_playing == 1u, "T17e: PLAY AUDIO MSF enters active CDDA_PLAY state");

        // Pause before FIFO drains, verify Sub-Channel Q reports 0x12 (Paused), Track 2, CTL 0x10
        uint8_t cdb_pause[12]  = {0x4B, 0,0,0,0,0,0,0, 0x00, 0,0,0};
        uint8_t cdb_resume[12] = {0x4B, 0,0,0,0,0,0,0, 0x01, 0,0,0};
        run_cdb_pio(cdb_pause, buf, &err);
        run_cdb_pio(cdb_subq, buf, &serr);
        bool pause_ok = !err && !serr && env.dut.cdda_playing == 0u &&
                        buf[1] == 0x12u && buf[5] == 0x10u && buf[6] == 0x02u && buf[7] == 0x01u;

        // Resume, let all 5 sub-blocks (588 samples) stream in, verify 0x11 while FIFO non-empty
        run_cdb_pio(cdb_resume, buf, &err);
        guard = 0;
        while (env.cdda_pushed.size() < 588u && guard++ < 10000) env.tick();
        for (int i = 0; i < 64; ++i) env.tick(); // Confirm zero extra samples beyond 588
        run_cdb_pio(cdb_subq, buf, &serr);
        bool play_subq_ok = !err && !serr && env.dut.cdda_playing == 1u &&
                            buf[1] == 0x11u && buf[6] == 0x02u &&
                            buf[9] == 0u && buf[10] == 6u && buf[11] == 1u &&
                            buf[13] == 0u && buf[14] == 0u && buf[15] == 1u;

        bool pcm_exact = (env.cdda_pushed.size() == 588u);
        for (uint32_t s = 0; pcm_exact && s < 588u; ++s) {
            int16_t exp_l = static_cast<int16_t>(0x1000 + int(s & 0x0FFFu));
            int16_t exp_r = static_cast<int16_t>(-0x1000 - int(s & 0x0FFFu));
            if (env.cdda_pushed[s].first != exp_l || env.cdda_pushed[s].second != exp_r) pcm_exact = false;
        }
        env.check(pause_ok && play_subq_ok && pcm_exact,
                  "T17e: PLAY AUDIO MSF + PAUSE/RESUME + SubQ (0x12/0x11, Track 2, MSF 00:06:01) & exact 588 stereo samples");

        // Now mark audio FIFO drained -> CDDA_DONE: first SubQ reports 0x13, second reports 0x15!
        env.dut.cdda_fifo_empty = 1;
        for (int i = 0; i < 16; ++i) env.tick();
        std::vector<uint8_t> subq_done1, subq_done2;
        run_cdb_pio(cdb_subq, subq_done1, &err);
        run_cdb_pio(cdb_subq, subq_done2, &serr);
        env.check(!err && !serr && env.dut.cdda_playing == 0u &&
                  subq_done1[1] == 0x13u && subq_done2[1] == 0x15u,
                  "T17e: Natural end-of-play transitions Sub-Channel Q 0x11 -> 0x13 (once) -> 0x15");

        // 17f) PLAY AUDIO TRACK/INDEX (0x48) on Track 3 (LBA 450..452 = 2 sectors = 1176 samples) + STOP (0x4E)
        env.cdda_pushed.clear();
        env.dut.cdda_fifo_empty = 0;
        uint8_t cdb_play_trk[12] = {0x48, 0,0,0, 0x03, 0x01, 0, 0x03, 0x01, 0,0,0};
        run_cdb_pio(cdb_play_trk, buf, &err);
        guard = 0;
        while (env.cdda_pushed.size() < 1176u && guard++ < 20000) env.tick();
        for (int i = 0; i < 64; ++i) env.tick();
        int16_t t3_s0_l = static_cast<int16_t>(0x1000 + int((150u * 17u + 0u) & 0x0FFFu));
        int16_t t3_s0_r = static_cast<int16_t>(-0x1000 - int((150u * 29u + 0u) & 0x0FFFu));
        uint8_t cdb_stop[12] = {0x4E, 0,0,0,0,0,0,0,0,0,0,0};
        run_cdb_pio(cdb_stop, buf, &serr);
        env.check(!err && !serr && env.cdda_pushed.size() == 1176u &&
                  env.cdda_pushed[0].first == t3_s0_l && env.cdda_pushed[0].second == t3_s0_r &&
                  env.dut.cdda_playing == 0u,
                  "T17f: PLAY AUDIO TRACK/INDEX Track 3 streams exact 1176 stereo samples & STOP halts cleanly");

        // 17g) PLAY AUDIO (10) (0x45) LBA 300 len=1 + len=0 no-op + PLAY AUDIO MSF (0x47) start=FF:FF:FF -> 00:06:02
        env.cdda_pushed.clear();
        uint8_t cdb_play10[12] = {0x45, 0, 0x00, 0x00, 0x01, 0x2C, 0, 0x00, 0x01, 0,0,0};
        uint8_t cdb_play10_nop[12] = {0x45, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0x00, 0x00, 0,0,0};
        run_cdb_pio(cdb_play10, buf, &err);
        run_cdb_pio(cdb_play10_nop, buf, &serr);
        guard = 0;
        while (env.cdda_pushed.size() < 588u && guard++ < 10000) env.tick();
        bool play10_ok = !err && !serr && env.dut.cdda_playing == 1u && env.cdda_pushed.size() == 588u;
        uint8_t cdb_play_cur_msf[12] = {0x47, 0, 0, 0xFF, 0xFF, 0xFF, 0, 6, 2, 0,0,0};
        bool merr = false;
        run_cdb_pio(cdb_play_cur_msf, buf, &merr);
        guard = 0;
        while (env.cdda_pushed.size() < 1176u && guard++ < 10000) env.tick();
        int16_t s301_l = static_cast<int16_t>(0x1000 + int((1u * 17u + 0u) & 0x0FFFu));
        int16_t s301_r = static_cast<int16_t>(-0x1000 - int((1u * 29u + 0u) & 0x0FFFu));
        run_cdb_pio(cdb_stop, buf, &serr);
        env.check(play10_ok && !merr && !serr && env.cdda_pushed.size() == 1176u &&
                  env.cdda_pushed[588].first == s301_l && env.cdda_pushed[588].second == s301_r,
                  "T17g: PLAY AUDIO (10) (len=1 & len=0 no-op) + PLAY AUDIO MSF start=FF:FF:FF continue seamlessly");
    }

    // =========================================================================
    // TEST 18: Baked-in 64 KB Socket 7 SeaBIOS fallback & 128 KB / 256 KB boot0.rom override
    // =========================================================================
    std::printf("[T18] Baked-in 64 KB SeaBIOS POR unpack & 128 KB / 256 KB external boot0.rom override\n");
    {
        env.dut.bio_download = 0;
        env.dut.bio_wr       = 0;
        env.ddr3.clear();
        env.reset(/*ram_sz=3*/ 3, /*id_440fx=*/ 0, seed_rtc, /*is_por=*/ true);

        int up_guard = 0;
        while (env.ddr_peek64(DDR3_BIOS_BASE + 0x7FFFu) == 0ULL && up_guard++ < 1000000) {
            env.tick();
        }
        for (int i = 0; i < 32; ++i) env.tick();

        uint32_t fnv32 = 0x811C9DC5u;
        uint64_t fnv64 = 0xCBF29CE484222325ULL;
        uint32_t crc32 = 0xFFFFFFFFu;
        bool     lo192k_zero = true;
        bool     e000_zero   = true;
        std::vector<uint8_t> unpacked(262144u, 0);

        for (uint32_t qw = 0; qw < 0x8000u; ++qw) {
            uint64_t w = env.ddr_peek64(DDR3_BIOS_BASE + qw);
            if (qw < 0x6000u && w != 0ULL) lo192k_zero = false;
            if (qw >= 0x4000u && qw < 0x6000u && w != 0ULL) e000_zero = false;
            for (int b = 0; b < 8; ++b) {
                uint8_t byte_v = static_cast<uint8_t>((w >> (b * 8)) & 0xFFu);
                unpacked[qw * 8u + uint32_t(b)] = byte_v;
                fnv32 = (fnv32 ^ byte_v) * 0x01000193u;
                fnv64 = (fnv64 ^ byte_v) * 0x00000100000001B3ULL;
                crc32 ^= byte_v;
                for (int bit = 0; bit < 8; ++bit) {
                    crc32 = (crc32 & 1u) ? ((crc32 >> 1) ^ 0xEDB88320u) : (crc32 >> 1);
                }
            }
        }
        crc32 ^= 0xFFFFFFFFu;

        // If fw/roms/boot0.rom is present locally, compare all 262,144 bytes directly
        bool file_match_ok = true;
        {
            std::ifstream bf("../fw/roms/boot0.rom", std::ios::binary);
            if (!bf.is_open()) bf.open("fw/roms/boot0.rom", std::ios::binary);
            if (bf.is_open()) {
                std::vector<uint8_t> ref_rom((std::istreambuf_iterator<char>(bf)),
                                             std::istreambuf_iterator<char>());
                file_match_ok = (ref_rom.size() == 262144u) && (ref_rom == unpacked);
            }
        }

        uint64_t sb_e000 = env.mem_read64(0xFFFE0000u);
        uint64_t sb_efff = env.mem_read64(0xFFFEFFF8u);
        uint64_t sb_act0 = env.ddr_peek64(DDR3_BIOS_BASE + (0x30780u >> 3));
        uint64_t sb_rst0 = env.mem_read64(0xFFFFFFF0u);
        uint64_t sb_rst1 = env.mem_read64(0xFFFFFFF8u);
        env.check(up_guard < 1000000 && lo192k_zero && e000_zero &&
                  sb_e000 == 0ULL && sb_efff == 0ULL && file_match_ok &&
                  fnv32 == 0x3ECADB32u && fnv64 == 0xD1F549C4E4EDBE72ULL && crc32 == 0xDA7A94B4u &&
                  sb_act0 == 0x000000C80000008EULL &&
                  sb_rst0 == 0x2F3630F000E05BEAULL && sb_rst1 == 0x00FC0039392F3332ULL,
                  "T18a: Cold boot unpacks exact 64 KB Socket 7 SeaBIOS (0x30780..0x3FFFF) with 0x00000..0x2FFFF (C000-EFFF) 100% zero");

        // Warm reset (por_rst=0) must preserve unpacked SeaBIOS without re-unpacking
        env.reset(/*ram_sz=3*/ 3, /*id_440fx=*/ 0, seed_rtc, /*is_por=*/ false);
        env.check(env.mem_read64(0xFFFFFFF0u) == 0x2F3630F000E05BEAULL &&
                  env.mem_read64(0xFFFEFFF8u) == 0ULL,
                  "T18b: Warm reset preserves unpacked 64 KB SeaBIOS & zeroed E000-EFFF window in DDR3_BIOS_BASE");

        // 128 KB (29EE010) external boot0.rom download must write 0x00000..0x1FFFF AND mirror
        // every word to 0x20000..0x3FFFF, overriding baked-in SeaBIOS across 0x20000..0x3FFFF & 0x3FFF0!
        auto rom128_word = [](uint32_t byte_off) -> uint16_t {
            switch (byte_off) {
                case 0x1FFF0u: return 0xE0EAu;
                case 0x1FFF2u: return 0x00F0u;
                case 0x1FFF4u: return 0x31F0u;
                case 0x1FFF6u: return 0x2F32u;
                default:       return static_cast<uint16_t>(((byte_off >> 1) * 0x6B45u + 0xA55Au) & 0xFFFFu);
            }
        };
        env.dut.bio_download = 1;
        env.dut.bio_index    = 0x00;
        for (uint32_t off = 0; off < 0x20000u; off += 2u) {
            bio_put16(off, rom128_word(off));
        }
        env.dut.bio_download = 0;
        for (int i = 0; i < 16; ++i) env.tick();

        bool mir_lo_ok = true;
        bool mir_hi_ok = true;
        for (uint32_t qw = 0; qw < 0x4000u; ++qw) {
            uint64_t exp_qw = 0ULL;
            for (int w = 0; w < 4; ++w) {
                exp_qw |= uint64_t(rom128_word(qw * 8u + uint32_t(w * 2))) << (w * 16);
            }
            if (env.ddr_peek64(DDR3_BIOS_BASE + qw) != exp_qw) mir_lo_ok = false;
            if (env.ddr_peek64(DDR3_BIOS_BASE + 0x4000u + qw) != exp_qw) mir_hi_ok = false;
        }
        uint64_t aw128_cold = env.mem_read64(0xFFFFFFF0u);
        uint64_t aw128_e000 = env.mem_read64(0xFFFE0000u);
        uint64_t aw128_c000 = env.mem_read64(0xFFFC0000u);
        env.reset(/*ram_sz=3*/ 3, /*id_440fx=*/ 0, seed_rtc, /*is_por=*/ false);
        uint64_t aw128_warm = env.mem_read64(0xFFFFFFF0u);
        env.check(mir_lo_ok && mir_hi_ok && aw128_e000 == aw128_c000 &&
                  aw128_cold == 0x2F3231F000F0E0EAULL && aw128_warm == 0x2F3231F000F0E0EAULL,
                  "T18c: 128 KB external boot0.rom mirrors cleanly to 0x20000..0x3FFFF, overriding baked-in SeaBIOS at 0x3FFF0");

        // 256 KB (29EE020) external boot0.rom download during cold POR must abort SeaBIOS unpack and
        // preserve exact distinct lower 128 KB (0x00000..0x1FFFF) and upper 128 KB (0x20000..0x3FFFF)!
        auto rom256_word = [](uint32_t byte_off) -> uint16_t {
            if (byte_off < 0x20000u) {
                return static_cast<uint16_t>(((byte_off >> 1) * 0x1357u + 0x1234u) & 0xFFFFu);
            }
            switch (byte_off) {
                case 0x3FFF0u: return 0x70EAu;
                case 0x3FFF2u: return 0x00E0u;
                case 0x3FFF4u: return 0x37F0u;
                case 0x3FFF6u: return 0x2F39u;
                default:       return static_cast<uint16_t>(((byte_off >> 1) * 0x9E37u + 0xBEEFu) & 0xFFFFu);
            }
        };
        env.ddr3.clear();
        env.reset(/*ram_sz=3*/ 3, /*id_440fx=*/ 0, seed_rtc, /*is_por=*/ true);
        env.dut.bio_download = 1;
        env.dut.bio_index    = 0x00;
        for (uint32_t off = 0; off < 0x40000u; off += 2u) {
            bio_put16(off, rom256_word(off));
        }
        env.dut.bio_download = 0;
        for (int i = 0; i < 16; ++i) env.tick();

        bool full256_lo_ok = true;
        bool full256_hi_ok = true;
        bool full256_distinct = false;
        for (uint32_t qw = 0; qw < 0x4000u; ++qw) {
            uint64_t exp_lo = 0ULL;
            uint64_t exp_hi = 0ULL;
            for (int w = 0; w < 4; ++w) {
                exp_lo |= uint64_t(rom256_word(qw * 8u + uint32_t(w * 2))) << (w * 16);
                exp_hi |= uint64_t(rom256_word(0x20000u + qw * 8u + uint32_t(w * 2))) << (w * 16);
            }
            uint64_t got_lo = env.ddr_peek64(DDR3_BIOS_BASE + qw);
            uint64_t got_hi = env.ddr_peek64(DDR3_BIOS_BASE + 0x4000u + qw);
            if (got_lo != exp_lo) full256_lo_ok = false;
            if (got_hi != exp_hi) full256_hi_ok = false;
            if (got_lo != got_hi) full256_distinct = true;
        }
        uint64_t full256_rst = env.mem_read64(0xFFFFFFF0u);
        env.check(full256_lo_ok && full256_hi_ok && full256_distinct &&
                  env.mem_read64(0xFFFC0000u) != env.mem_read64(0xFFFE0000u) &&
                  full256_rst == 0x2F3937F000E070EAULL,
                  "T18d: 256 KB external boot0.rom preserves exact distinct lower 128 KB (0x00000..0x1FFFF) & upper 128 KB (0x20000..0x3FFFF)");
    }

    // TEST 19: Shared-folder 8 KB UMA mailbox (0x000CE000..0x000CFFFF -> DDR3 0x300CE000..0x300CFFFF)
    std::printf("[T19] Shared-folder 8 KB UMA mailbox (0x000CE000..0x000CFFFF -> DDR3 0x300CE000..0x300CFFFF)\n");
    {
        auto burst4_read = [&](uint32_t addr, uint64_t out_beats[4], bool* out_all_ken_n) -> int {
            env.wait_host_ready();
            env.dut.h_valid    = 1;
            env.dut.h_is_io    = 0;
            env.dut.h_is_code  = 0;
            env.dut.h_smiact_n = 1;
            env.dut.h_we       = 0;
            env.dut.h_burst4   = 1;
            env.dut.h_addr     = addr;
            env.dut.h_be       = 0xFF;
            env.tick();
            env.host_idle();
            int got = 0;
            bool all_ken = true;
            for (int i = 0; i < 60 && got < 4; ++i) {
                if (env.dut.h_rvalid) {
                    out_beats[got++] = env.dut.h_rdata;
                    if (!env.dut.h_ken_n) all_ken = false;
                }
                env.tick();
            }
            if (out_all_ken_n) *out_all_ken_n = all_ken;
            return got;
        };

        // DDR3 64-bit word addresses corresponding to physical byte 0x300CC000..0x300D0000
        constexpr uint32_t W_300CC000 = 0x300CC000u >> 3; // 0x06019800 (DDR3_DRAM_BASE + 0x19800)
        constexpr uint32_t W_300CDFF8 = 0x300CDFF8u >> 3; // 0x06019BFF
        constexpr uint32_t W_300CE000 = 0x300CE000u >> 3; // 0x06019C00 (SHMEM_ADDR = 0x300CE000)
        constexpr uint32_t W_300CFFF8 = 0x300CFFF8u >> 3; // 0x06019FFF (SHMEM_ADDR + 0x1FF8)
        constexpr uint32_t W_300D0000 = 0x300D0000u >> 3; // 0x0601A000

        env.dut.cfg_sharefs_en = 1;
        env.pci_cfg_wr8(0, 0, 0, 0x5B, 0x00u); // PAM2 = 8'h00
        env.pci_cfg_wr8(0, 0, 0, 0x5C, 0x00u); // PAM3 = 8'h00
        env.check(env.pci_cfg_rd8(0, 0, 0, 0x5B) == 0x00u, "T19a: PAM2 defaults/resets to 8'h00");

        // Seed HPS DDR3 directly (as ARM Main_MiSTer x86_share writes SHMEM_ADDR 0x300CE000..0x300CFFFF)
        env.ddr_poke64(W_300CC000,     0x1111222233334444ULL);
        env.ddr_poke64(W_300CDFF8,     0x5555666677778888ULL);
        env.ddr_poke64(W_300CE000 + 0, 0xA1A2A3A4A5A6A7A8ULL);
        env.ddr_poke64(W_300CE000 + 1, 0xB1B2B3B4B5B6B7B8ULL);
        env.ddr_poke64(W_300CE000 + 2, 0xC1C2C3C4C5C6C7C8ULL);
        env.ddr_poke64(W_300CE000 + 3, 0xD1D2D3D4D5D6D7D8ULL);
        env.ddr_poke64(W_300CFFF8,     0xE1E2E3E4E5E6E7E8ULL);
        env.ddr_poke64(W_300D0000,     0x9999AAAABBBBCCCCULL);

        // (a) cfg_sharefs_en == 1, PAM2 == 8'h00: reads & writes in 0x000CE000..0x000CFFFF hit DDR3 0x300CE000..0x300CFFFF with ken_n == 1
        bool ken_lo = false, ken_hi = false;
        uint64_t rd_ce000 = env.mem_read64(0x000CE000u, 0xFF, false, false, &ken_lo);
        uint32_t addr_lo  = env.last_ddr_addr;
        uint64_t rd_cfff8 = env.mem_read64(0x000CFFF8u, 0xFF, false, false, &ken_hi);
        uint32_t addr_hi  = env.last_ddr_addr;
        env.check(rd_ce000 == 0xA1A2A3A4A5A6A7A8ULL && addr_lo == W_300CE000 && ken_lo &&
                  rd_cfff8 == 0xE1E2E3E4E5E6E7E8ULL && addr_hi == W_300CFFF8 && ken_hi,
                  "T19a-1: cfg_sharefs_en=1, PAM2=0x00 reads 0x000CE000..0x000CFFF8 from DDR3 0x300CE000..0x300CFFF8 with ken_n=1");

        uint64_t b4_ce[4] = {};
        bool b4_ken = false;
        int b4_cnt = burst4_read(0x000CE000u, b4_ce, &b4_ken);
        env.check(b4_cnt == 4 && b4_ken &&
                  b4_ce[0] == 0xA1A2A3A4A5A6A7A8ULL && b4_ce[1] == 0xB1B2B3B4B5B6B7B8ULL &&
                  b4_ce[2] == 0xC1C2C3C4C5C6C7C8ULL && b4_ce[3] == 0xD1D2D3D4D5D6D7D8ULL,
                  "T19a-2: cfg_sharefs_en=1, PAM2=0x00 burst4 linefill read at 0x000CE000 forces ken_n=1 on all beats");

        env.mem_write32(0x000CE000u, 0x6271734Du);
        bool wr0_ok = (env.last_ddr_we && env.last_ddr_addr == W_300CE000);
        env.mem_write8(0x000CFFFFu, 0x5Au);
        bool wr1_ok = (env.last_ddr_we && env.last_ddr_addr == W_300CFFF8);
        bool ken_rb = false;
        uint32_t rb_ce000 = env.mem_read32(0x000CE000u, false, false, &ken_rb);
        env.check(wr0_ok && wr1_ok && rb_ce000 == 0x6271734Du && ken_rb &&
                  (env.ddr_peek64(W_300CE000) & 0xFFFFFFFFULL) == 0x6271734DULL &&
                  ((env.ddr_peek64(W_300CFFF8) >> 56) & 0xFFULL) == 0x5AULL,
                  "T19a-3: cfg_sharefs_en=1, PAM2=0x00 writes 0x000CE000..0x000CFFFF directly to DDR3 0x300CE000..0x300CFFFF");

        // Adjacent 0x000CC000..0x000CDFFF (and 0x000D0000) must still obey PAM2=0x00 / PAM3=0x00 (PCI/ISA, no DDR3 access)
        uint64_t reqs_before = env.ddr_req_cnt;
        env.mem_write64(0x000CC000u, 0xDEADBEEFCAFEBABEULL);
        env.mem_write64(0x000CDFF8u, 0x0123456789ABCDEFULL);
        bool ken_cc = false, ken_cd = false, ken_d0 = false;
        uint64_t rd_cc000 = env.mem_read64(0x000CC000u, 0xFF, false, false, &ken_cc);
        uint64_t rd_cdff8 = env.mem_read64(0x000CDFF8u, 0xFF, false, false, &ken_cd);
        uint64_t rd_d0000 = env.mem_read64(0x000D0000u, 0xFF, false, false, &ken_d0);
        env.check(env.ddr_req_cnt == reqs_before &&
                  rd_cc000 == 0xFFFFFFFFFFFFFFFFULL && rd_cdff8 == 0xFFFFFFFFFFFFFFFFULL &&
                  rd_d0000 == 0xFFFFFFFFFFFFFFFFULL && ken_cc && ken_cd && ken_d0 &&
                  env.ddr_peek64(W_300CC000) == 0x1111222233334444ULL &&
                  env.ddr_peek64(W_300CDFF8) == 0x5555666677778888ULL,
                  "T19a-4: 0x000CC000..0x000CDFFF & 0x000D0000 still obey PAM2/PAM3=0x00 without touching DDR3");

        // (b) cfg_sharefs_en == 1, PAM2 == 8'h77 (cacheable R/W UMB) & PAM2 == 8'h55 (cacheable RO UMB)
        env.pci_cfg_wr8(0, 0, 0, 0x5B, 0x77u);
        env.check(env.pci_cfg_rd8(0, 0, 0, 0x5B) == 0x77u, "T19b-0: PAM2 programmed to 8'h77 (RE=1,WE=1,CE=1)");

        // 0x000CC000..0x000CDFFF must obey PAM2=0x77 (DRAM R/W with ken_n == 0)
        env.mem_write64(0x000CC000u, 0xCAFE0000CC001234ULL);
        env.mem_write64(0x000CDFF8u, 0xCAFE0000CDFF5678ULL);
        bool ken_cc77 = true, ken_cd77 = true;
        uint64_t rd_cc77 = env.mem_read64(0x000CC000u, 0xFF, false, false, &ken_cc77);
        uint64_t rd_cd77 = env.mem_read64(0x000CDFF8u, 0xFF, false, false, &ken_cd77);
        env.check(rd_cc77 == 0xCAFE0000CC001234ULL && !ken_cc77 &&
                  rd_cd77 == 0xCAFE0000CDFF5678ULL && !ken_cd77 &&
                  env.ddr_peek64(W_300CC000) == 0xCAFE0000CC001234ULL &&
                  env.ddr_peek64(W_300CDFF8) == 0xCAFE0000CDFF5678ULL,
                  "T19b-1: With PAM2=0x77, 0x000CC000..0x000CDFFF accesses DDR3 0x300CC000..0x300CDFFF as cacheable UMB (ken_n=0)");

        // 0x000CE000..0x000CFFFF must STILL force TGT_DRAM + ken_n == 1 despite PAM2=0x77
        env.mem_write64(0x000CE000u, 0xF00DFACE12345678ULL);
        env.mem_write64(0x000CFFF8u, 0x87654321BAADF00DULL);
        bool ken_ce77 = false, ken_cf77 = false, b4_ken77 = false;
        uint64_t rd_ce77 = env.mem_read64(0x000CE000u, 0xFF, false, false, &ken_ce77);
        uint64_t rd_cf77 = env.mem_read64(0x000CFFF8u, 0xFF, false, false, &ken_cf77);
        uint64_t b4_ce77[4] = {};
        int b4_cnt77 = burst4_read(0x000CE008u, b4_ce77, &b4_ken77);
        env.check(rd_ce77 == 0xF00DFACE12345678ULL && ken_ce77 &&
                  rd_cf77 == 0x87654321BAADF00DULL && ken_cf77 &&
                  b4_cnt77 == 4 && b4_ken77 && b4_ce77[1] == 0xF00DFACE12345678ULL &&
                  env.ddr_peek64(W_300CE000) == 0xF00DFACE12345678ULL &&
                  env.ddr_peek64(W_300CFFF8) == 0x87654321BAADF00DULL,
                  "T19b-2: With PAM2=0x77, 0x000CE000..0x000CFFFF still hits DDR3 0x300CE000..0x300CFFFF with forced uncacheable ken_n=1");

        // Even with PAM2=0x55 (WE=0, RE=1, CE=1), 0x000CE000..0x000CFFFF remains R/W uncacheable while 0x000CC000 is write-protected
        env.pci_cfg_wr8(0, 0, 0, 0x5B, 0x55u);
        env.mem_write64(0x000CC000u, 0x0000000000000000ULL);
        env.mem_write64(0x000CE000u, 0x55AA55AA33CC33CCULL);
        bool ken_ce55 = false;
        uint64_t rd_ce55 = env.mem_read64(0x000CE000u, 0xFF, false, false, &ken_ce55);
        env.check(env.mem_read64(0x000CC000u) == 0xCAFE0000CC001234ULL &&
                  rd_ce55 == 0x55AA55AA33CC33CCULL && ken_ce55 &&
                  env.ddr_peek64(W_300CE000) == 0x55AA55AA33CC33CCULL,
                  "T19b-3: With PAM2=0x55 (WE=0), 0x000CE000 remains writable & uncacheable while 0x000CC000 is write-protected");

        // (c) cfg_sharefs_en == 0: 0x000CE000..0x000CFFFF reverts completely to normal PAM2 decode
        env.dut.cfg_sharefs_en = 0;
        env.pci_cfg_wr8(0, 0, 0, 0x5B, 0x77u);
        env.mem_write64(0x000CE000u, 0x13579BDF2468ACE0ULL);
        bool ken_off77 = true;
        uint64_t rd_off77 = env.mem_read64(0x000CE000u, 0xFF, false, false, &ken_off77);
        env.check(rd_off77 == 0x13579BDF2468ACE0ULL && !ken_off77 &&
                  env.ddr_peek64(W_300CE000) == 0x13579BDF2468ACE0ULL,
                  "T19c-1: cfg_sharefs_en=0 with PAM2=0x77 reverts 0x000CE000 to normal cacheable PAM2 UMB (ken_n=0)");

        env.pci_cfg_wr8(0, 0, 0, 0x5B, 0x00u);
        uint64_t reqs_off0 = env.ddr_req_cnt;
        env.mem_write64(0x000CE000u, 0xFFFFFFFF00000000ULL);
        env.mem_write64(0x000CFFF8u, 0x00000000FFFFFFFFULL);
        bool ken_off0_lo = false, ken_off0_hi = false;
        uint64_t rd_off0_lo = env.mem_read64(0x000CE000u, 0xFF, false, false, &ken_off0_lo);
        uint64_t rd_off0_hi = env.mem_read64(0x000CFFF8u, 0xFF, false, false, &ken_off0_hi);
        env.check(env.ddr_req_cnt == reqs_off0 &&
                  rd_off0_lo == 0xFFFFFFFFFFFFFFFFULL && ken_off0_lo &&
                  rd_off0_hi == 0xFFFFFFFFFFFFFFFFULL && ken_off0_hi &&
                  env.ddr_peek64(W_300CE000) == 0x13579BDF2468ACE0ULL &&
                  env.ddr_peek64(W_300CFFF8) == 0x87654321BAADF00DULL,
                  "T19c-2: cfg_sharefs_en=0 with PAM2=0x00 forwards 0x000CE000..0x000CFFFF to PCI/ISA without touching DDR3");

        env.dut.cfg_sharefs_en = 1;
    }

    std::printf("\n=== Track P1C Verilator Summary: %d PASSED, %d FAILED (%llu cycles) ===\n",
                env.pass_cnt, env.fail_cnt, (unsigned long long)env.cycle);
    return (env.fail_cnt == 0) ? 0 : 1;
}
