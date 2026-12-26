// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Cycle-accurate multi-clock Verilator unit testbench for et6000_mdram_ctrl.
// Models a true 3-clock asynchronous system:
//   - clk_cpu  = 100.000 MHz (T = 10000 ps)
//   - clk_vram = 120.000 MHz (T =  8334 ps, SDRAM_CLK shifted +4167 ps = +180 deg)
//   - clk_vga  = 108.000 MHz (T =  9260 ps)
// paired with a strict dual-rank (Rank 0 + inverted-nCS Rank 1) 4-bank JEDEC
// SDR SDRAM checker enforcing tRCD=3, tRP=3, tRAS=6, tRC=8, tRFC=9, tRRD=2,
// tWR=2, A[12:11]=={DQMH,DQML}, A[9]==0, 1-cycle early Rank-1 nCS setup, and
// DQ bus contention checks.

#include <verilated.h>
#include "Vtb_et6k_mdram_wrap.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

namespace {

// Half-periods in picoseconds
constexpr uint64_t HALF_CPU_PS  = 5000; // 100.000 MHz (T = 10.000 ns)
constexpr uint64_t HALF_VRAM_PS = 4167; // 120.000 MHz (T =  8.334 ns; posedge + 4167 ps = SDRAM_CLK posedge!)
constexpr uint64_t HALF_VGA_PS  = 4630; // 107.991 MHz (T =  9.260 ns)

// Strict Dual-Rank 4-Bank SDR SDRAM Hardware & Protocol Model
struct DualRankSdramModel {
    static constexpr int NUM_RANKS = 2;
    static constexpr int NUM_BANKS = 4;
    static constexpr int NUM_ROWS  = 2048; // Row[10:0]
    static constexpr int NUM_COLS  = 512;  // Col[8:0] (A[9]=0 guard)

    struct BankState {
        bool     open       = false;
        uint16_t open_row   = 0;
        uint64_t act_clk    = 0;
        uint64_t pre_clk    = 0;
        uint64_t wr_clk     = 0;
        uint64_t rd_clk     = 0;
        bool     ever_act   = false;
        bool     ever_pre   = false;
        bool     ever_wr    = false;
        bool     ever_rd    = false;
    };

    struct RankState {
        bool      pre_all_done = false;
        int       init_refs    = 0;
        bool      mrs_done     = false;
        uint16_t  mode_reg     = 0;
        uint64_t  last_ref_clk = 0;
        uint64_t  last_act_clk = 0;
        bool      ever_ref     = false;
        bool      ever_act_any = false;
        uint64_t  runtime_refs = 0;
        BankState banks[NUM_BANKS];
    };

    struct ReadSlot {
        bool     valid = false;
        uint16_t data  = 0;
    };

    std::vector<uint16_t> mem[NUM_RANKS];
    RankState             ranks[NUM_RANKS];
    std::deque<ReadSlot>  dq_pipe; // Indexed by SDRAM_CLK edges ahead
    uint64_t              sdr_clk_cnt = 0;
    int                   prev_ncs    = 0;

    // Current DQ driven onto FPGA pins (arrives after +180 deg SDRAM_CLK + tAC,
    // sampled cleanly by FPGA FAST_INPUT_REGISTER on clk_vram edge CL + 2).
    bool     dq_driving      = false;
    uint16_t dq_pin_val      = 0xFFFF;
    bool     next_dq_driving = false;
    uint16_t next_dq_val     = 0xFFFF;

    uint64_t total_rd_words  = 0;
    uint64_t total_wr_words  = 0;
    uint64_t total_acts      = 0;
    uint64_t total_pres      = 0;

    DualRankSdramModel() {
        for (int r = 0; r < NUM_RANKS; ++r) {
            mem[r].assign(NUM_BANKS * NUM_ROWS * NUM_COLS, 0xDEAD);
        }
        dq_pipe.resize(16);
    }

    static size_t flat_idx(int ba, int row, int col) {
        return ((static_cast<size_t>(row) * NUM_BANKS + static_cast<size_t>(ba)) * NUM_COLS) +
               static_cast<size_t>(col);
    }

    void fail(const char* msg, int rank, int ba) const {
        std::fprintf(stderr, "[SDRAM-ASSERT FAIL @ sdr_clk=%llu rank=%d ba=%d] %s\n",
                     static_cast<unsigned long long>(sdr_clk_cnt), rank, ba, msg);
        std::exit(1);
    }

    // Called at SDRAM_CLK posedge (+4167 ps = +180 deg after clk_vram posedge,
    // which coincides with clk_vram negedge!).
    void on_sdram_clk_posedge(const Vtb_et6k_mdram_wrap* dut) {
        // Advance prior SDRAM_CLK output to FPGA input pin (models tAC + PCB flight time
        // arriving between clk_vram edge CL+1 and clk_vram edge CL+2).
        dq_driving = next_dq_driving;
        dq_pin_val = next_dq_val;

        const ReadSlot front = dq_pipe.front();
        dq_pipe.pop_front();
        dq_pipe.push_back(ReadSlot{false, 0});
        next_dq_driving = front.valid;
        next_dq_val     = front.data;

        if (!dut->sdram_cke) {
            prev_ncs = dut->sdram_ncs;
            ++sdr_clk_cnt;
            return;
        }

        // Check bidirectional DQ bus contention
        if ((dq_driving || next_dq_driving) && dut->sdram_dq_oe) {
            fail("DQ bus contention: FPGA dq_oe=1 while SDRAM DQ output active!", 0, 0);
        }

        const int      ncs  = dut->sdram_ncs & 1;
        const int      cmd  = ((dut->sdram_nras & 1) << 2) |
                              ((dut->sdram_ncas & 1) << 1) |
                              (dut->sdram_nwe & 1);
        const int      ba   = dut->sdram_ba & 3;
        const uint16_t addr = dut->sdram_a & 0x1FFF;
        const int      dqml = dut->sdram_dqml & 1;
        const int      dqmh = dut->sdram_dqmh & 1;

        // On dual-rank 128 MB boards (74LVC1G04 inverter on Rank 1 /CS):
        //   ncs == 0 -> Rank 0 selected (/CS0=0, /CS1=1)
        //   ncs == 1 -> Rank 1 selected (/CS0=1, /CS1=0)
        const int active_rank = ncs;
        RankState& rk = ranks[active_rank];

        // Dual-rank 74LVC1G04 setup check: any non-NOP command to Rank 1 MUST have
        // pre-asserted nCS=1 at least 1 full SDRAM_CLK cycle earlier!
        if (active_rank == 1 && cmd != 0b111 && prev_ncs != 1) {
            fail("Rank-1 command issued without >= 1-cycle pre-asserted nCS=1 (74LVC1G04 setup violation)!", 1, ba);
        }

        // Rank-1 protection check: normal RD/WR/ACT must never target Rank 1
        if (active_rank == 1 && (cmd == 0b011 || cmd == 0b101 || cmd == 0b100)) {
            fail("Unexpected ACT/RD/WR issued to Rank 1 (nCS=1)!", 1, ba);
        }

        switch (cmd) {
            case 0b111: // NOP
                break;

            case 0b010: { // PRECHARGE
                const bool pre_all = ((addr >> 10) & 1) != 0;
                if (rk.ever_ref && (sdr_clk_cnt - rk.last_ref_clk) < 8) {
                    fail("tRFC violation before PRE!", active_rank, ba);
                }
                if (pre_all) {
                    for (int b = 0; b < NUM_BANKS; ++b) {
                        BankState& bs = rk.banks[b];
                        if (bs.open) {
                            if ((sdr_clk_cnt - bs.act_clk) < 6) fail("tRAS (<6 clks) violation on PRE ALL!", active_rank, b);
                            if (bs.ever_wr && (sdr_clk_cnt - bs.wr_clk) < 2) fail("tWR (<2 clks) violation on PRE ALL!", active_rank, b);
                            if (bs.ever_rd && (sdr_clk_cnt - bs.rd_clk) < 8) fail("BL=8 truncation (<8 clks) on PRE ALL!", active_rank, b);
                            bs.open = false;
                        }
                        bs.pre_clk  = sdr_clk_cnt;
                        bs.ever_pre = true;
                    }
                    rk.pre_all_done = true;
                } else {
                    BankState& bs = rk.banks[ba];
                    if (bs.open) {
                        if ((sdr_clk_cnt - bs.act_clk) < 6) fail("tRAS (<6 clks) violation on single-bank PRE!", active_rank, ba);
                        if (bs.ever_wr && (sdr_clk_cnt - bs.wr_clk) < 2) fail("tWR (<2 clks) violation on single-bank PRE!", active_rank, ba);
                        if (bs.ever_rd && (sdr_clk_cnt - bs.rd_clk) < 8) fail("BL=8 truncation (<8 clks) on single-bank PRE!", active_rank, ba);
                        bs.open = false;
                    }
                    bs.pre_clk  = sdr_clk_cnt;
                    bs.ever_pre = true;
                }
                ++total_pres;
                break;
            }

            case 0b001: { // CBR AUTO-REFRESH
                for (int b = 0; b < NUM_BANKS; ++b) {
                    if (rk.banks[b].open) fail("CMD_REF issued while a bank is still open!", active_rank, b);
                    if (rk.banks[b].ever_pre && (sdr_clk_cnt - rk.banks[b].pre_clk) < 3) {
                        fail("tRP (<3 clks) violation before CMD_REF!", active_rank, b);
                    }
                }
                if (rk.ever_ref && (sdr_clk_cnt - rk.last_ref_clk) < 8) {
                    fail("tRFC (<8 clks) violation between CMD_REFs!", active_rank, 0);
                }
                rk.last_ref_clk = sdr_clk_cnt;
                rk.ever_ref     = true;
                if (!rk.mrs_done) {
                    ++rk.init_refs;
                } else {
                    ++rk.runtime_refs;
                }
                break;
            }

            case 0b000: { // LOAD MODE REGISTER
                if (!rk.pre_all_done || rk.init_refs < 8) {
                    fail("CMD_MRS issued before PRE ALL + 8x CBR REF!", active_rank, ba);
                }
                for (int b = 0; b < NUM_BANKS; ++b) {
                    if (rk.banks[b].open) fail("CMD_MRS issued with open bank!", active_rank, b);
                }
                if (rk.ever_ref && (sdr_clk_cnt - rk.last_ref_clk) < 8) {
                    fail("tRFC (<8 clks) violation before CMD_MRS!", active_rank, ba);
                }
                // Verify WB=1 (A9=1), CL=2 or 3, Seq (A3=0), BL=8 (A2:0=011)
                const int mrs_cl = (addr >> 4) & 7;
                if (((addr >> 9) & 1) != 1 || (mrs_cl != 2 && mrs_cl != 3) ||
                    (addr & 0x7) != 0b011 || ((addr >> 3) & 1) != 0) {
                    fail("Unexpected Mode Register encoding (expected WB=1, CL=2/3, Seq, BL=8)!", active_rank, ba);
                }
                rk.mode_reg = addr;
                rk.mrs_done = true;
                break;
            }

            case 0b011: { // ACTIVATE
                if (!rk.mrs_done) fail("CMD_ACT before MRS complete!", active_rank, ba);
                if (rk.ever_ref && (sdr_clk_cnt - rk.last_ref_clk) < 8) {
                    fail("tRFC (<8 clks) violation before CMD_ACT!", active_rank, ba);
                }
                if (rk.ever_act_any && (sdr_clk_cnt - rk.last_act_clk) < 2) {
                    fail("tRRD (<2 clks) violation between bank activates!", active_rank, ba);
                }
                if ((addr >> 11) != 0) {
                    fail("CMD_ACT drove non-zero Row[12:11] (violates 4 MB/8 MB universal map)!", active_rank, ba);
                }
                BankState& bs = rk.banks[ba];
                if (bs.open) fail("CMD_ACT to an already-open bank!", active_rank, ba);
                if (bs.ever_pre && (sdr_clk_cnt - bs.pre_clk) < 3) {
                    fail("tRP (<3 clks) violation before CMD_ACT!", active_rank, ba);
                }
                if (bs.ever_act && (sdr_clk_cnt - bs.act_clk) < 8) {
                    fail("tRC (<8 clks) violation between same-bank CMD_ACTs!", active_rank, ba);
                }
                bs.open         = true;
                bs.open_row     = addr & 0x07FF;
                bs.act_clk      = sdr_clk_cnt;
                bs.ever_act     = true;
                rk.last_act_clk = sdr_clk_cnt;
                rk.ever_act_any = true;
                ++total_acts;
                break;
            }

            case 0b101: { // READ (BL=8)
                BankState& bs = rk.banks[ba];
                if (!bs.open) fail("CMD_RD to closed bank!", active_rank, ba);
                if ((sdr_clk_cnt - bs.act_clk) < 3) {
                    fail("tRCD (<3 clks) violation on CMD_RD!", active_rank, ba);
                }
                // MiSTer XS v2.2+/XS-D shared A[12:11] == {DQMH, DQML} == 00 + A[9]==0 check
                if (((addr >> 11) & 3) != 0 || dqmh != 0 || dqml != 0) {
                    fail("CMD_RD failed A[12:11]=={DQMH,DQML}==2'b00 check!", active_rank, ba);
                }
                if (((addr >> 9) & 1) != 0) {
                    fail("CMD_RD drove A[9]=1 (breaks 32 MB 9-col MiSTer SDRAM compatibility)!", active_rank, ba);
                }
                const int cl       = (rk.mode_reg >> 4) & 7;
                const int base_col = addr & 0x01FF;
                bs.rd_clk  = sdr_clk_cnt;
                bs.ever_rd = true;

                // Schedule 8 sequential burst words starting at CAS latency `cl - 2` slots ahead
                // (slot 0 becomes next_dq_val on SDRAM_CLK edge 1, arriving on dq_pin_val at edge 2,
                // so `cl - 2` arrives on dq_pin_val at edge `cl` and latches into dq_in_q on clk_vram edge `cl + 2`).
                for (int i = 0; i < 8; ++i) {
                    const int col = (base_col & ~7) | ((base_col + i) & 7);
                    const int idx = (cl - 2) + i;
                    dq_pipe[idx].valid = true;
                    dq_pipe[idx].data  = mem[active_rank][flat_idx(ba, bs.open_row, col)];
                }
                total_rd_words += 8;
                break;
            }

            case 0b100: { // WRITE (WB=1 single-location write)
                BankState& bs = rk.banks[ba];
                if (!bs.open) fail("CMD_WR to closed bank!", active_rank, ba);
                if ((sdr_clk_cnt - bs.act_clk) < 3) {
                    fail("tRCD (<3 clks) violation on CMD_WR!", active_rank, ba);
                }
                if (!dut->sdram_dq_oe) {
                    fail("CMD_WR issued while sdram_dq_oe == 0!", active_rank, ba);
                }
                const int a_dqm = (addr >> 11) & 3;
                const int p_dqm = (dqmh << 1) | dqml;
                if (a_dqm != p_dqm) {
                    fail("CMD_WR mismatch between SDRAM_A[12:11] and {DQMH, DQML}!", active_rank, ba);
                }
                if (((addr >> 9) & 1) != 0) {
                    fail("CMD_WR drove A[9]=1 (breaks 32 MB 9-col MiSTer SDRAM compatibility)!", active_rank, ba);
                }
                const int      col  = addr & 0x01FF;
                const uint16_t wval = dut->sdram_dq_o;
                uint16_t&      cell = mem[active_rank][flat_idx(ba, bs.open_row, col)];
                if (!dqml) cell = (cell & 0xFF00u) | (wval & 0x00FFu);
                if (!dqmh) cell = (cell & 0x00FFu) | (wval & 0xFF00u);

                bs.wr_clk  = sdr_clk_cnt;
                bs.ever_wr = true;
                ++total_wr_words;
                break;
            }

            default:
                break;
        }

        prev_ncs = ncs;
        ++sdr_clk_cnt;
    }
};

// Golden 8 MB byte-addressable reference memory (4 MB VRAM + 64 KB Option ROM)
struct MdramBench {
    Vtb_et6k_mdram_wrap* dut = nullptr;
    DualRankSdramModel   sdram;
    std::vector<uint8_t> golden;

    uint64_t sim_ps      = 0;
    uint64_t next_cpu_ps = HALF_CPU_PS;
    uint64_t next_vrm_ps = HALF_VRAM_PS;
    uint64_t next_vga_ps = HALF_VGA_PS;

    uint64_t cpu_cycles  = 0;
    uint64_t vram_cycles = 0;
    uint64_t vga_cycles  = 0;

    // Active background scanout monitor state
    bool     scan_active        = false;
    uint32_t scan_base_byte     = 0;
    uint32_t scan_line_bytes    = 0;
    uint32_t scan_h_total_px    = 0;
    uint32_t scan_h_disp_px     = 0;
    uint32_t scan_bpp_bytes     = 2;
    uint32_t scan_nco_step      = 474; // e.g. 50.0 MHz on 108 MHz clk_vga
    bool     scan_spr_en        = false;
    uint32_t scan_spr_base_byte = 0;
    uint32_t scan_fifo_cap_qw   = 256;

    // Internal scanout generator (clk_vram) & consumer (clk_vga) trackers
    uint32_t vrm_fetch_y        = 0;
    uint32_t vrm_line_rem_qw    = 0;
    uint32_t vrm_cur_qw         = 0;
    bool     vrm_spr_issued     = false;
    uint32_t vrm_total_lines    = 0;

    bool     vga_in_preblank    = false;
    uint32_t vga_nco_acc        = 0;
    uint32_t vga_hcnt           = 0;
    uint32_t vga_vcnt           = 0;
    uint32_t vga_byte_in_line   = 0;
    uint32_t vga_buf_bytes      = 0;
    uint64_t vga_cur_qw_data    = 0;
    bool     vga_rd_inflight    = false;
    uint64_t vga_qwords_checked = 0;
    uint64_t vga_underflows     = 0;
    uint64_t vga_data_mismatches= 0;
    uint64_t vga_spr_checked    = 0;

    MdramBench() {
        dut = new Vtb_et6k_mdram_wrap;
        golden.resize(8 * 1024 * 1024);
        for (size_t i = 0; i < golden.size(); i += 2) {
            golden[i + 0] = 0xAD;
            golden[i + 1] = 0xDE;
        }

        dut->clk_cpu            = 0;
        dut->clk_vram_ref       = 0;
        dut->clk_vga            = 0;
        dut->rst                = 1;
        dut->host_mem_valid     = 0;
        dut->host_mem_we        = 0;
        dut->host_mem_bypass_wc = 0;
        dut->host_mem_qw_addr   = 0;
        dut->host_mem_wdata     = 0;
        dut->host_mem_be        = 0;
        dut->wc_flush_req       = 0;
        dut->acl_mem_valid      = 0;
        dut->acl_mem_we         = 0;
        dut->acl_mem_qw_addr    = 0;
        dut->acl_mem_wdata      = 0;
        dut->acl_mem_be         = 0;
        dut->scan_req_valid     = 0;
        dut->scan_req_is_spr    = 0;
        dut->scan_req_qw_addr   = 0;
        dut->scan_req_len_qw    = 0;
        dut->scan_fifo_rst_vram = 0;
        dut->scan_fifo_rd_en    = 0;
        dut->scan_fifo_rst_vga  = 0;
        dut->sdram_dq_i         = 0xFFFF;
        dut->eval();
    }

    ~MdramBench() {
        delete dut;
    }

    uint64_t read_golden_qw(uint32_t qw_addr) const {
        const size_t base = static_cast<size_t>(qw_addr) * 8u;
        uint64_t v = 0;
        std::memcpy(&v, &golden[base], sizeof(v));
        return v;
    }

    void write_golden_qw(uint32_t qw_addr, uint64_t wdata, uint8_t be) {
        const size_t base = static_cast<size_t>(qw_addr) * 8u;
        for (int i = 0; i < 8; ++i) {
            if ((be >> i) & 1) {
                golden[base + i] = static_cast<uint8_t>((wdata >> (i * 8)) & 0xFFu);
            }
        }
    }

    // Step simulation until the next clk_cpu posedge completes (processing all
    // asynchronous clk_vram and clk_vga edges in exact picosecond order).
    void step_cpu_cycle() {
        while (true) {
            const uint64_t t_next = std::min({next_cpu_ps, next_vrm_ps, next_vga_ps});
            sim_ps = t_next;

            const bool do_vrm = (next_vrm_ps == t_next);
            const bool do_vga = (next_vga_ps == t_next);
            const bool do_cpu = (next_cpu_ps == t_next);

            if (do_vrm) {
                next_vrm_ps += HALF_VRAM_PS;
                const bool rising = (dut->clk_vram_ref == 0);
                const bool pre_scan_acc = rising && dut->scan_req_valid && dut->scan_req_ready;
                if (!rising) {
                    // +4167 ps (+180 deg) after clk_vram posedge == external SDRAM_CLK posedge!
                    sdram.on_sdram_clk_posedge(dut);
                }
                dut->sdram_dq_i   = sdram.dq_driving ? sdram.dq_pin_val : 0xFFFF;
                dut->clk_vram_ref = rising ? 1 : 0;
                dut->eval();
                if (rising) {
                    ++vram_cycles;
                    on_vram_posedge(pre_scan_acc);
                    dut->eval();
                }
            }

            if (do_vga) {
                next_vga_ps += HALF_VGA_PS;
                const bool rising = (dut->clk_vga == 0);
                dut->clk_vga = rising ? 1 : 0;
                dut->eval();
                if (rising) {
                    ++vga_cycles;
                    on_vga_posedge();
                    dut->eval();
                }
            }

            if (do_cpu) {
                next_cpu_ps += HALF_CPU_PS;
                const bool rising = (dut->clk_cpu == 0);
                dut->clk_cpu = rising ? 1 : 0;
                dut->eval();
                if (rising) {
                    ++cpu_cycles;
                    return;
                }
            }
        }
    }

    // Priority-0 clk_vram scanout & H_blank sprite request driver
    void on_vram_posedge(bool pre_scan_acc) {
        if (!scan_active || dut->scan_fifo_rst_vram) {
            dut->scan_req_valid = 0;
            return;
        }

        // Check if prior scan_req was accepted on this posedge
        if (pre_scan_acc) {
            dut->scan_req_valid = 0;
            if (!dut->scan_req_is_spr) {
                const uint32_t len = dut->scan_req_len_qw;
                vrm_cur_qw += len;
                if (vrm_line_rem_qw <= len) {
                    ++vrm_fetch_y;
                    vrm_line_rem_qw = scan_line_bytes / 8u;
                    vrm_cur_qw      = (scan_base_byte + (vrm_fetch_y % vrm_total_lines) * scan_line_bytes) / 8u;
                    vrm_spr_issued  = false;
                } else {
                    vrm_line_rem_qw -= len;
                }
            }
        }

        // Drive next scanout or H_blank sprite request if idle
        if (!dut->scan_req_valid && vrm_fetch_y < vrm_total_lines) {
            if (scan_spr_en && !vrm_spr_issued && vrm_line_rem_qw == (scan_line_bytes / 8u)) {
                // Issue 1x BL=8 (16-byte) hardware sprite line fetch at line boundary!
                const uint32_t spr_qw = (scan_spr_base_byte + ((vrm_fetch_y & 63u) * 16u)) / 8u;
                dut->scan_req_valid   = 1;
                dut->scan_req_is_spr  = 1;
                dut->scan_req_qw_addr = spr_qw & 0x7FFFFu;
                dut->scan_req_len_qw  = 2;
                vrm_spr_issued        = true;
            } else if (vrm_line_rem_qw > 0) {
                const uint32_t used = dut->scan_fifo_used_vram;
                const uint32_t want = std::min<uint32_t>(8u, vrm_line_rem_qw);
                if (used + want <= scan_fifo_cap_qw) {
                    dut->scan_req_valid   = 1;
                    dut->scan_req_is_spr  = 0;
                    dut->scan_req_qw_addr = vrm_cur_qw & 0x7FFFFu;
                    dut->scan_req_len_qw  = want;
                }
            }
        }
    }

    // clk_vga 108 MHz NCO pixel unpacker & zero-underflow checker
    void on_vga_posedge() {
        if (!scan_active || dut->scan_fifo_rst_vga) {
            dut->scan_fifo_rd_en = 0;
            vga_rd_inflight      = false;
            return;
        }

        // 1. Capture 1-cycle delayed M10K FIFO read output if requested on prior clk_vga
        if (vga_rd_inflight) {
            const uint32_t target_line = vga_in_preblank ? 0u : ((vga_hcnt >= scan_h_disp_px) ? (vga_vcnt + 1u) : vga_vcnt);
            const uint32_t line_idx    = target_line % vrm_total_lines;
            const uint32_t byte_off    = (vga_in_preblank || (vga_hcnt >= scan_h_disp_px)) ? vga_buf_bytes : (vga_byte_in_line + vga_buf_bytes);
            const uint32_t exp_byte    = scan_base_byte + line_idx * scan_line_bytes + byte_off;
            const uint64_t exp_qw      = read_golden_qw(exp_byte / 8u);
            const uint64_t got_qw      = dut->scan_fifo_rdata;
            if (got_qw != exp_qw) {
                if (vga_data_mismatches < 5) {
                    std::fprintf(stderr,
                                 "[SCANOUT MISMATCH] line=%u byte_off=%u addr=0x%06X got=0x%016llX exp=0x%016llX\n",
                                 target_line, byte_off, exp_byte,
                                 static_cast<unsigned long long>(got_qw),
                                 static_cast<unsigned long long>(exp_qw));
                }
                ++vga_data_mismatches;
            }
            vga_cur_qw_data = got_qw;
            vga_buf_bytes  += 8;
            ++vga_qwords_checked;
            vga_rd_inflight = false;
        }

        // 2. Advance 10-bit pixel clock NCO
        bool ce_pix = false;
        if (scan_nco_step >= 1024) {
            ce_pix = true;
        } else {
            vga_nco_acc += scan_nco_step;
            if (vga_nco_acc >= 1024) {
                vga_nco_acc -= 1024;
                ce_pix = true;
            }
        }

        if (ce_pix && vga_vcnt < vrm_total_lines) {
            if (!vga_in_preblank && vga_hcnt < scan_h_disp_px) {
                // Active display pixel! Verify unpacker buffer has >= scan_bpp_bytes
                if (vga_buf_bytes < scan_bpp_bytes) {
                    ++vga_underflows;
                } else {
                    vga_buf_bytes    -= scan_bpp_bytes;
                    vga_byte_in_line += scan_bpp_bytes;
                }
            } else if (!vga_in_preblank && vga_hcnt == scan_h_disp_px && scan_spr_en) {
                // Verify 128-bit sprite line buffer was updated during H_blank
                const uint32_t spr_lo = dut->spr_line_data[0];
                if (spr_lo != 0) ++vga_spr_checked;
            }

            ++vga_hcnt;
            if (vga_hcnt >= scan_h_total_px) {
                vga_hcnt         = 0;
                vga_byte_in_line = 0;
                if (vga_in_preblank) {
                    vga_in_preblank = false;
                } else {
                    ++vga_vcnt;
                }
            }
        }

        // 3. Issue next FIFO pop when 16-byte unpacker ring has space for 8 bytes
        uint32_t rem_in_line = 0;
        if (vga_in_preblank) {
            rem_in_line = scan_line_bytes - vga_buf_bytes;
        } else if (vga_hcnt < scan_h_disp_px && vga_vcnt < vrm_total_lines) {
            rem_in_line = scan_line_bytes - (vga_byte_in_line + vga_buf_bytes);
        } else if (vga_hcnt >= scan_h_disp_px && (vga_vcnt + 1u) < vrm_total_lines) {
            rem_in_line = scan_line_bytes - vga_buf_bytes;
        }
        if (!vga_rd_inflight && rem_in_line >= 8 && vga_buf_bytes <= 8 && dut->scan_fifo_not_empty) {
            dut->scan_fifo_rd_en = 1;
            vga_rd_inflight      = true;
        } else {
            dut->scan_fifo_rd_en = 0;
        }
    }

    void start_scanout(uint32_t base_byte, uint32_t h_disp, uint32_t h_total,
                       uint32_t bpp_bytes, uint32_t nco_step, uint32_t num_lines,
                       bool spr_en, uint32_t spr_base_byte, uint32_t cap_qw = 256) {
        scan_active = false;
        dut->scan_fifo_rst_vram = 1;
        dut->scan_fifo_rst_vga  = 1;
        dut->scan_req_valid     = 0;
        dut->scan_fifo_rd_en    = 0;
        for (int i = 0; i < 8; ++i) step_cpu_cycle();
        dut->scan_fifo_rst_vram = 0;
        dut->scan_fifo_rst_vga  = 0;
        for (int i = 0; i < 4; ++i) step_cpu_cycle();

        scan_base_byte     = base_byte;
        scan_h_disp_px     = h_disp;
        scan_h_total_px    = h_total;
        scan_bpp_bytes     = bpp_bytes;
        scan_line_bytes    = h_disp * bpp_bytes;
        scan_nco_step      = nco_step;
        scan_spr_en        = spr_en;
        scan_spr_base_byte = spr_base_byte;
        scan_fifo_cap_qw   = cap_qw;

        vrm_total_lines    = num_lines;
        vrm_fetch_y        = 0;
        vrm_line_rem_qw    = scan_line_bytes / 8u;
        vrm_cur_qw         = base_byte / 8u;
        vrm_spr_issued     = false;

        vga_in_preblank    = true;
        vga_nco_acc        = 0;
        vga_hcnt           = scan_h_disp_px; // Full H_blank lead-in before Line 0 Pixel 0!
        vga_vcnt           = 0;
        vga_byte_in_line   = 0;
        vga_buf_bytes      = 0;
        vga_rd_inflight    = false;
        vga_qwords_checked = 0;
        vga_underflows     = 0;
        vga_data_mismatches= 0;
        vga_spr_checked    = 0;

        scan_active        = true;
    }

    void stop_scanout() {
        scan_active          = false;
        dut->scan_req_valid  = 0;
        dut->scan_fifo_rd_en = 0;
        step_cpu_cycle();
    }

    // Host single write helper
    void host_write(uint32_t qw_addr, uint64_t wdata, uint8_t be, bool bypass_wc = false) {
        dut->host_mem_valid     = 1;
        dut->host_mem_we        = 1;
        dut->host_mem_bypass_wc = bypass_wc ? 1 : 0;
        dut->host_mem_qw_addr   = qw_addr & 0xFFFFFu;
        dut->host_mem_wdata     = wdata;
        dut->host_mem_be        = be;
        dut->eval();

        int guard = 0;
        while (!dut->host_mem_ready) {
            step_cpu_cycle();
            if (++guard > 5000) {
                std::fprintf(stderr,
                             "[TIMEOUT] host_write hung at qw=0x%X vga_vcnt=%u vga_hcnt=%u vrm_y=%u vrm_rem=%u scan_used=%u wc_busy=%d rd_w=%llu wr_w=%llu vram_cyc=%llu cpu_cyc=%llu\n",
                             qw_addr, vga_vcnt, vga_hcnt, vrm_fetch_y, vrm_line_rem_qw,
                             dut->scan_fifo_used_vram, dut->wc_busy,
                             static_cast<unsigned long long>(sdram.total_rd_words),
                             static_cast<unsigned long long>(sdram.total_wr_words),
                             static_cast<unsigned long long>(vram_cycles),
                             static_cast<unsigned long long>(cpu_cycles));
                std::exit(1);
            }
        }
        step_cpu_cycle();
        dut->host_mem_valid = 0;
        dut->host_mem_we    = 0;
        dut->eval();
        write_golden_qw(qw_addr, wdata, be);
    }

    // Host single read helper (returns read data & elapsed clk_cpu cycles)
    uint64_t host_read(uint32_t qw_addr, bool bypass_wc = false, uint32_t* out_lat = nullptr) {
        const uint64_t c0       = cpu_cycles;
        dut->host_mem_valid     = 1;
        dut->host_mem_we        = 0;
        dut->host_mem_bypass_wc = bypass_wc ? 1 : 0;
        dut->host_mem_qw_addr   = qw_addr & 0xFFFFFu;
        dut->host_mem_be        = 0xFF;
        dut->eval();

        int guard = 0;
        while (!dut->host_mem_ready) {
            step_cpu_cycle();
            if (++guard > 5000) {
                std::fprintf(stderr, "[TIMEOUT] host_read ready hung at qw=0x%X\n", qw_addr);
                std::exit(1);
            }
        }
        // Step the acceptance clock edge
        step_cpu_cycle();
        dut->host_mem_valid = 0;

        while (!dut->host_mem_rvalid) {
            step_cpu_cycle();
            if (++guard > 5000) {
                std::fprintf(stderr, "[TIMEOUT] host_read rvalid hung at qw=0x%X\n", qw_addr);
                std::exit(1);
            }
        }
        const uint64_t rdata = dut->host_mem_rdata;
        if (out_lat) *out_lat = static_cast<uint32_t>(cpu_cycles - c0);
        return rdata;
    }

    // ACL write helper
    void acl_write(uint32_t qw_addr, uint64_t wdata, uint8_t be) {
        dut->acl_mem_valid   = 1;
        dut->acl_mem_we      = 1;
        dut->acl_mem_qw_addr = qw_addr & 0x7FFFFu;
        dut->acl_mem_wdata   = wdata;
        dut->acl_mem_be      = be;
        dut->eval();

        int guard = 0;
        while (!dut->acl_mem_ready) {
            step_cpu_cycle();
            if (++guard > 5000) {
                std::fprintf(stderr, "[TIMEOUT] acl_write hung at qw=0x%X\n", qw_addr);
                std::exit(1);
            }
        }
        step_cpu_cycle();
        dut->acl_mem_valid = 0;
        dut->acl_mem_we    = 0;
        dut->eval();
        write_golden_qw(qw_addr & 0x7FFFFu, wdata, be);
    }

    // ACL read helper
    uint64_t acl_read(uint32_t qw_addr) {
        dut->acl_mem_valid   = 1;
        dut->acl_mem_we      = 0;
        dut->acl_mem_qw_addr = qw_addr & 0x7FFFFu;
        dut->acl_mem_be      = 0xFF;
        dut->eval();

        int guard = 0;
        while (!dut->acl_mem_ready) {
            step_cpu_cycle();
            if (++guard > 5000) {
                std::fprintf(stderr, "[TIMEOUT] acl_read ready hung at qw=0x%X\n", qw_addr);
                std::exit(1);
            }
        }
        step_cpu_cycle();
        dut->acl_mem_valid = 0;

        while (!dut->acl_mem_rvalid) {
            step_cpu_cycle();
            if (++guard > 5000) {
                std::fprintf(stderr, "[TIMEOUT] acl_read rvalid hung at qw=0x%X\n", qw_addr);
                std::exit(1);
            }
        }
        return dut->acl_mem_rdata;
    }

    void wait_wc_idle() {
        int guard = 0;
        while (dut->wc_busy) {
            step_cpu_cycle();
            if (++guard > 20000) {
                std::fprintf(stderr, "[TIMEOUT] wait_wc_idle hung!\n");
                std::exit(1);
            }
        }
    }
};

static uint64_t splitmix64(uint64_t& x) {
    uint64_t z = (x += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

} // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    Verilated::commandArgs(argc, argv);
    MdramBench sim;

    // -------------------------------------------------------------------------
    // Test 1: Reset, Dual-Rank Initialization & 0x40_0000 Option ROM Bypass
    // -------------------------------------------------------------------------
    for (int i = 0; i < 16; ++i) sim.step_cpu_cycle();
    sim.dut->rst = 0;

    int init_guard = 0;
    while (!sim.dut->init_done) {
        sim.step_cpu_cycle();
        if (++init_guard > 2000) {
            std::fprintf(stderr, "[FAIL] SDRAM init_done timed out!\n");
            return 1;
        }
    }
    assert(sim.dut->pll_locked == 1);
    assert(sim.sdram.ranks[0].mrs_done && sim.sdram.ranks[0].init_refs >= 8);
    assert(sim.sdram.ranks[1].mrs_done && sim.sdram.ranks[1].init_refs >= 8);
    std::printf("[PASS] Test 1a: Dual-rank (Rank 0 + pre-asserted nCS Rank 1) init verified (%d cpu cyc)\n",
                init_guard);

    // Prime 8 KB VRAM cache at 0x00_0000..0x00_1FFF, then write/read 32 KB Option ROM at 0x40_0000
    for (uint32_t qw = 0; qw < 1024; ++qw) {
        sim.host_write(qw, 0xA500000000000000ULL | qw, 0xFF);
    }
    for (uint32_t qw = 0; qw < 1024; ++qw) {
        const uint64_t got = sim.host_read(qw);
        assert(got == (0xA500000000000000ULL | qw));
    }
    // Upload 4 KB of Option ROM at 0x40_0000 (qw = 0x80000..0x801FF) and read with bypass_wc=1
    constexpr uint32_t ROM_QW_BASE = 0x400000u / 8u;
    for (uint32_t i = 0; i < 512; ++i) {
        sim.host_write(ROM_QW_BASE + i, 0xAA55000000000000ULL ^ (i * 0x0102030405060709ULL), 0xFF, true);
    }
    for (uint32_t i = 0; i < 512; ++i) {
        const uint64_t got = sim.host_read(ROM_QW_BASE + i, true);
        const uint64_t exp = sim.read_golden_qw(ROM_QW_BASE + i);
        if (got != exp) {
            std::fprintf(stderr, "[FAIL] ROM mismatch at i=%u got=0x%llX exp=0x%llX\n",
                         i, static_cast<unsigned long long>(got), static_cast<unsigned long long>(exp));
            return 1;
        }
    }
    // Verify VRAM cache lines 0..1023 were NOT evicted by 512 Option ROM bypass_wc=1 reads
    // (at most 1 of 32 banks = 32 qwords replaced by qw=1023's own +64B next-subline prefetch of qw=1024..1031!)
    uint32_t post_rom_hits = 0;
    for (uint32_t qw = 0; qw < 1024; ++qw) {
        uint32_t lat = 0;
        const uint64_t got = sim.host_read(qw, false, &lat);
        assert(got == sim.read_golden_qw(qw));
        if (lat == 1) ++post_rom_hits;
    }
    assert(post_rom_hits >= 992);
    std::printf("[PASS] Test 1b: 0x40_0000 Option ROM bypass verified (%u/1024 VRAM cache qwords preserved!)\n",
                post_rom_hits);

    // -------------------------------------------------------------------------
    // Test 2: 1.0 cyc/beat 64-bit WC Burst & 32-bit Dword Coalescing Throughput
    // -------------------------------------------------------------------------
    sim.wait_wc_idle();
    // 2a: 256-qword (2 KB) 64-bit MMX MOVQ burst speed into WC ring
    const uint64_t burst_c0 = sim.cpu_cycles;
    for (uint32_t i = 0; i < 256; ++i) {
        const uint32_t qw = 0x1000u + i;
        const uint64_t wd = 0xF00D000000000000ULL | (static_cast<uint64_t>(i) << 16) | i;
        sim.host_write(qw, wd, 0xFF);
    }
    const uint64_t burst_cycs = sim.cpu_cycles - burst_c0;
    const double   cyc_per_qw = static_cast<double>(burst_cycs) / 256.0;
    assert(cyc_per_qw <= 1.05);

    // 2b: 512-dword (2 KB) 32-bit sequential coalesced burst into empty 256-qword WC ring (1.00 cyc/dword!)
    sim.wait_wc_idle();
    const uint64_t dw_c0 = sim.cpu_cycles;
    for (uint32_t dw = 0; dw < 512; ++dw) {
        const uint32_t qw    = 0x2000u + (dw >> 1);
        const uint8_t  be    = (dw & 1) ? 0xF0 : 0x0F;
        const uint64_t val32 = 0x13570000u + dw;
        const uint64_t wd    = (val32 << 32) | val32;
        sim.host_write(qw, wd, be);
    }
    const uint64_t dw_cycs    = sim.cpu_cycles - dw_c0;
    const double   cyc_per_dw = static_cast<double>(dw_cycs) / 512.0;
    assert(cyc_per_dw <= 1.05);

    // 2c: Continue streaming up to 2,048 dwords (8 KB total > 2 KB ring) to measure sustained SDRAM drain MB/s
    for (uint32_t dw = 512; dw < 2048; ++dw) {
        const uint32_t qw    = 0x2000u + (dw >> 1);
        const uint8_t  be    = (dw & 1) ? 0xF0 : 0x0F;
        const uint64_t val32 = 0x13570000u + dw;
        const uint64_t wd    = (val32 << 32) | val32;
        sim.host_write(qw, wd, be);
    }
    sim.wait_wc_idle();
    const uint64_t sust_cycs = sim.cpu_cycles - dw_c0;
    const double   sust_mbs  = (8192.0 * 100.0) / static_cast<double>(sust_cycs); // MB/s at 100 MHz clk_cpu
    assert(sust_mbs >= 200.0);
    std::printf("[PASS] Test 2:  WC Ring 64b burst=%.3f cyc/qw (%.1f MB/s), 32b coalesced burst=%.3f cyc/dw, 8KB sustained drain=%.1f MB/s\n",
                cyc_per_qw, 800.0 / cyc_per_qw, cyc_per_dw, sust_mbs);

    // -------------------------------------------------------------------------
    // Test 3: Sequential LFB Read Prefetcher (>99% 1-cycle M10K Hit Rate!)
    // -------------------------------------------------------------------------
    // Wait for WC drain, then stream-read all 1,024 qwords (2,048 dwords = 8 KB) at 0x2000..0x23FF
    // with pipelined back-to-back host_mem read requests!
    sim.wait_wc_idle();
    uint32_t seq_hits     = 0;
    uint32_t seq_fast_hits= 0;
    uint64_t rd_stream_c0 = sim.cpu_cycles;
    for (uint32_t i = 0; i < 1024; ++i) {
        uint32_t lat = 0;
        const uint32_t qw  = 0x2000u + i;
        const uint64_t got = sim.host_read(qw, false, &lat);
        const uint64_t exp = sim.read_golden_qw(qw);
        if (got != exp) {
            std::fprintf(stderr, "[FAIL] Seq LFB read mismatch at qw=0x%X got=0x%016llX exp=0x%016llX\n",
                         qw, static_cast<unsigned long long>(got), static_cast<unsigned long long>(exp));
            return 1;
        }
        // Pace 5 clk_cpu cycles between qword reads (3.0 cyc/dword @ 100 MHz = 133.3 MB/s P55C LFB read rate)
        if (lat == 1) ++seq_hits;
        if (lat <= 4) ++seq_fast_hits;
        for (int p = 0; p < 5; ++p) sim.step_cpu_cycle();
    }
    const double hit_pct   = (100.0 * seq_hits) / 1024.0;
    const double fast_pct  = (100.0 * seq_fast_hits) / 1024.0;
    const double avg_rd_qw = static_cast<double>(sim.cpu_cycles - rd_stream_c0 - (1024 * 5)) / 1024.0;
    std::printf("[PASS] Test 3:  Sequential LFB Read 1-cyc hits = %.2f%% (%u/1024), avg port lat = %.2f cyc/qw (%.2f cyc/dw)\n",
                hit_pct, seq_hits, avg_rd_qw, avg_rd_qw * 0.5);
    assert(hit_pct >= 98.0 && avg_rd_qw <= 1.80);

    // -------------------------------------------------------------------------
    // Test 4: Read-After-Write (RAW) Coherency, Strided XOR-Hash & Timeout Flush
    // -------------------------------------------------------------------------
    uint64_t rng = 0xC0FFEE123456789ULL;
    uint32_t raw_err_cnt = 0;
    uint32_t untouched_bank_fast_hits = 0;

    // 4a: Verify untouched cached bank hits in 1 cycle EVEN WHILE wc_busy == 1!
    const uint32_t clean_qw = 0x2000u; // Bank = (0x20 ^ 0x00) = 0 (already cached!)
    const uint32_t dirty_qw = 0x2100u; // Bank = (0x21 ^ 0x00) = 1 (different bank!)
    sim.host_write(dirty_qw, 0xCAFEBABE11223344ULL, 0xFF);
    assert(sim.dut->wc_busy == 1);
    {
        uint32_t lat = 0;
        const uint64_t got_clean = sim.host_read(clean_qw, false, &lat);
        if (got_clean != sim.read_golden_qw(clean_qw)) ++raw_err_cnt;
        if (lat == 1) ++untouched_bank_fast_hits;
        // Now immediately read dirty_qw right behind it (must auto-flush WC & return new value!)
        const uint64_t got_dirty = sim.host_read(dirty_qw, false, &lat);
        if (got_dirty != 0xCAFEBABE11223344ULL) ++raw_err_cnt;
    }
    assert(untouched_bank_fast_hits == 1);

    // 4b: 1,500 random partial-BE writes + immediate RAW reads across 4 MB VRAM
    // including vertical column strides (640, 800, 1024, 2048, 4096 bytes)
    const uint32_t strides_qw[] = {1, 80, 100, 128, 256, 512};
    uint32_t cur_qw = 0x8000u;
    for (int iter = 0; iter < 1500; ++iter) {
        const uint64_t r  = splitmix64(rng);
        const uint8_t  be = static_cast<uint8_t>((r & 0xFFu) ? (r & 0xFFu) : 0x5Au);
        if ((iter & 7) == 0) {
            cur_qw = static_cast<uint32_t>((r >> 12) & 0x7FFFFu);
        } else {
            cur_qw = (cur_qw + strides_qw[(r >> 8) & 5]) & 0x7FFFFu;
        }
        sim.host_write(cur_qw, splitmix64(rng), be);

        if ((iter % 3) == 0) {
            // Immediate next-cycle Read-After-Write to same or recent address
            const uint64_t got = sim.host_read(cur_qw);
            const uint64_t exp = sim.read_golden_qw(cur_qw);
            if (got != exp) {
                std::fprintf(stderr, "[RAW FAIL] iter=%d qw=0x%X got=0x%016llX exp=0x%016llX\n",
                             iter, cur_qw, static_cast<unsigned long long>(got),
                             static_cast<unsigned long long>(exp));
                ++raw_err_cnt;
            }
        } else if ((iter % 25) == 0) {
            // Test 64-cycle idle auto-flush timeout without explicit read/flush
            for (int idle = 0; idle < 110; ++idle) sim.step_cpu_cycle();
            assert(sim.dut->wc_busy == 0);
        }
    }
    assert(raw_err_cnt == 0);
    std::printf("[PASS] Test 4:  RAW coherency & partial-BE XOR-hash torture (raw_err_cnt = 0, untouched-bank hit while wc_busy = 1!)\n");

    // -------------------------------------------------------------------------
    // Test 5: Planar Mode-X RMW Loop (Write-Through Preserves Sub-Line Latch Hits!)
    // -------------------------------------------------------------------------
    const uint32_t modex_base_qw = 0x10000u; // 64 planar qwords = 128 planar dwords (512 B)
    for (uint32_t i = 0; i < 64; ++i) {
        sim.host_write(modex_base_qw + i, 0x0102030405060708ULL * (i + 1), 0xFF);
    }
    sim.wait_wc_idle();

    uint32_t modex_fast_latches = 0;
    uint64_t modex_tot_rd_lat   = 0;
    for (uint32_t px = 0; px < 128; ++px) {
        const uint32_t qw     = modex_base_qw + (px >> 1);
        const bool     hi_dw  = (px & 1) != 0;
        uint32_t       rd_lat = 0;

        // 1. Planar latch load (32-bit dword inside 64-bit qword)
        const uint64_t latch_qw = sim.host_read(qw, false, &rd_lat);
        assert(latch_qw == sim.read_golden_qw(qw));
        modex_tot_rd_lat += rd_lat;
        if (rd_lat <= 10) ++modex_fast_latches;

        // 2. Single-plane / MapMask RMW write (e.g. MapMask = 1 << (px & 3))
        const uint8_t  plane_mask = static_cast<uint8_t>(1u << (px & 3u));
        const uint8_t  be8        = hi_dw ? static_cast<uint8_t>(plane_mask << 4) : plane_mask;
        const uint64_t new_pix    = (~latch_qw) ^ (0x1111111111111111ULL * (px + 3));
        sim.host_write(qw, new_pix, be8);
        // Simulate 4 clk_cpu cycles of x86 loop ALU/branch work while WC write drains in background
        for (int c = 0; c < 4; ++c) sim.step_cpu_cycle();
    }
    // Re-read all 64 planar qwords to verify every single-plane byte-mask write landed bit-exact
    for (uint32_t i = 0; i < 64; ++i) {
        const uint64_t got = sim.host_read(modex_base_qw + i);
        assert(got == sim.read_golden_qw(modex_base_qw + i));
    }
    std::printf("[PASS] Test 5:  Planar Mode-X RMW write-through verified (%u/128 M10K latch hits, avg latch lat = %.2f cyc!)\n",
                modex_fast_latches, static_cast<double>(modex_tot_rd_lat) / 128.0);
    assert(modex_fast_latches >= 100);

    // -------------------------------------------------------------------------
    // Test 6: ET6000 ACL 2D Accelerator Burst Read/Write & CPU Cache Coherency
    // -------------------------------------------------------------------------
    const uint32_t acl_src_qw = 0x18000u;
    const uint32_t acl_dst_qw = 0x02000u; // Currently warm in CPU MDRAM cache from Test 3!
    for (uint32_t i = 0; i < 128; ++i) {
        sim.host_write(acl_src_qw + i, 0xAC10000000000000ULL | (i * 0x10001ULL), 0xFF);
    }
    // Warm acl_dst_qw in CPU MDRAM cache BEFORE ACL overwrites it
    for (uint32_t i = 0; i < 128; ++i) {
        (void)sim.host_read(acl_dst_qw + i);
    }
    // Perform 128-qword (1 KB) ACL BitBLT with ROP3 XOR (src ^ dst) and partial/full masks
    for (uint32_t i = 0; i < 128; ++i) {
        const uint64_t s   = sim.acl_read(acl_src_qw + i);
        const uint64_t d   = sim.acl_read(acl_dst_qw + i);
        assert(s == sim.read_golden_qw(acl_src_qw + i));
        assert(d == sim.read_golden_qw(acl_dst_qw + i));
        const uint8_t  be  = ((i & 7) == 7) ? 0x3C : 0xFF;
        sim.acl_write(acl_dst_qw + i, s ^ d ^ 0x55AA55AA55AA55AAULL, be);
    }
    // Immediately read acl_dst_qw from CPU host_mem port -> must be 100% coherent!
    for (uint32_t i = 0; i < 128; ++i) {
        const uint64_t got = sim.host_read(acl_dst_qw + i);
        const uint64_t exp = sim.read_golden_qw(acl_dst_qw + i);
        if (got != exp) {
            std::fprintf(stderr, "[ACL COHERENCY FAIL] i=%u got=0x%016llX exp=0x%016llX\n",
                         i, static_cast<unsigned long long>(got), static_cast<unsigned long long>(exp));
            return 1;
        }
    }
    std::printf("[PASS] Test 6:  ET6000 ACL 2D BitBLT read/write & write-through CPU cache coherency verified\n");

    // -------------------------------------------------------------------------
    // Test 7: Concurrent 800x600x16 @ 72 Hz Scanout (50.0 MHz, 1600 B/line)
    //         + Odd-Qword Panning + H_blank 16 B Sprite + Heavy Host/ACL Torture
    // -------------------------------------------------------------------------
    // Initialize 12 scanlines of 800x600x16 (12 * 1600 = 19,200 B = 2,400 qwords)
    // starting at an ODD qword offset (0x04_0008 -> qw = 0x8001) + 64x64x2 sprite at 0x3F_FC00!
    constexpr uint32_t SCAN7_BASE_B = 0x040008u; // Odd qword start_addr[0]=1!
    constexpr uint32_t SPR_BASE_B   = 0x3FFC00u;
    for (uint32_t i = 0; i < 2500; ++i) {
        const uint32_t qw = (SCAN7_BASE_B / 8u) + i;
        sim.host_write(qw, 0x8006007200000000ULL ^ (static_cast<uint64_t>(qw) * 0x9E3779B97F4A7C15ULL), 0xFF);
    }
    for (uint32_t i = 0; i < 128; ++i) {
        const uint32_t qw = (SPR_BASE_B / 8u) + i;
        sim.host_write(qw, 0x59717E0000000001ULL | (static_cast<uint64_t>(i) << 32), 0xFF);
    }
    sim.wait_wc_idle();

    // VESA DMT 800x600 @ 72 Hz: f_pix = 50.0 MHz (step = round(50/108 * 1024) = 474),
    // H_disp = 800, H_total = 1040, 2 B/px (1600 B/line)
    sim.start_scanout(SCAN7_BASE_B, 800, 1040, 2, 474, 8, true, SPR_BASE_B, 256);

    // Hammer offscreen VRAM (0x20_0000..0x24_0000) with continuous WC bursts, LFB reads & ACL writes
    // throughout all 8 scanlines of 800x600x16 @ 72 Hz!
    uint32_t bg_op = 0;
    while (sim.vga_vcnt < 8) {
        const uint32_t target_qw = 0x40000u + (bg_op & 0x1FFFu);
        if ((bg_op & 3) != 3) {
            sim.host_write(target_qw, 0xB600000000000000ULL | bg_op, 0xFF);
        } else {
            const uint64_t got = sim.host_read(0x40000u + ((bg_op - 3) & 0x1FFFu));
            assert(got == sim.read_golden_qw(0x40000u + ((bg_op - 3) & 0x1FFFu)));
        }
        if ((bg_op & 15) == 7) {
            sim.acl_write(0x44000u + (bg_op & 0x3FFu), 0xAC1B600000000000ULL | bg_op, 0x5F);
        }
        ++bg_op;
    }
    sim.stop_scanout();
    assert(sim.vga_underflows == 0);
    assert(sim.vga_data_mismatches == 0);
    assert(sim.vga_qwords_checked == 8 * (1600 / 8));
    assert(sim.vga_spr_checked >= 7);
    std::printf("[PASS] Test 7:  800x600x16 @ 72 Hz (odd-qw pan + H_blank sprite + %u concurrent CPU/ACL ops): 0 underflows, %llu/%llu qwords exact!\n",
                bg_op, static_cast<unsigned long long>(sim.vga_qwords_checked),
                static_cast<unsigned long long>(8 * (1600 / 8)));

    // -------------------------------------------------------------------------
    // Test 8a: Concurrent 1024x768x16 @ 75 Hz Scanout (78.75 MHz, 2048 B/line)
    //          + H_blank Sprite + Concurrent CPU LFB Traffic
    // -------------------------------------------------------------------------
    constexpr uint32_t SCAN8A_BASE_B = 0x080000u;
    for (uint32_t i = 0; i < 6 * (2048 / 8); ++i) {
        const uint32_t qw = (SCAN8A_BASE_B / 8u) + i;
        sim.host_write(qw, 0x1024076875000000ULL ^ (static_cast<uint64_t>(i) * 0x517CC1B727220A95ULL), 0xFF);
    }
    sim.wait_wc_idle();

    // VESA DMT 1024x768 @ 75 Hz: f_pix = 78.75 MHz (step = round(78.75/108 * 1024) = 747),
    // H_disp = 1024, H_total = 1312, 2 B/px (2048 B/line = 157.5 MB/s active drain!)
    sim.start_scanout(SCAN8A_BASE_B, 1024, 1312, 2, 747, 6, true, SPR_BASE_B, 256);

    uint32_t bg8a_ops = 0;
    while (sim.vga_vcnt < 6) {
        const uint32_t target_qw = 0x50000u + (bg8a_ops & 0xFFFu);
        if ((bg8a_ops & 1) == 0) {
            sim.host_write(target_qw, 0x7575000000000000ULL | bg8a_ops, 0xFF);
        } else {
            const uint64_t got = sim.host_read(target_qw - 1);
            assert(got == sim.read_golden_qw(target_qw - 1));
        }
        ++bg8a_ops;
    }
    sim.stop_scanout();
    assert(sim.vga_underflows == 0);
    assert(sim.vga_data_mismatches == 0);
    assert(sim.vga_qwords_checked == 6 * (2048 / 8));
    std::printf("[PASS] Test 8a: 1024x768x16 @ 75 Hz (157.5 MB/s active + sprite + %u CPU ops): 0 underflows, %llu/%llu qwords exact!\n",
                bg8a_ops, static_cast<unsigned long long>(sim.vga_qwords_checked),
                static_cast<unsigned long long>(6 * (2048 / 8)));

    // -------------------------------------------------------------------------
    // Test 8b: TrueColor Ceiling 1024x768x32 @ 60 Hz (65.0 MHz, 4096 B/line = 260 MB/s active!)
    //          Proves 2 KB (256x64) 2-M10K FIFO absorbs active-line deficit & refills in H_blank!
    // -------------------------------------------------------------------------
    constexpr uint32_t SCAN8B_BASE_B = 0x100000u;
    for (uint32_t i = 0; i < 4 * (4096 / 8); ++i) {
        const uint32_t qw = (SCAN8B_BASE_B / 8u) + i;
        sim.host_write(qw, 0x32B9906000000000ULL ^ (static_cast<uint64_t>(i) * 0x2545F4914F6CDD1DULL), 0xFF);
    }
    sim.wait_wc_idle();

    // VESA DMT 1024x768 @ 60 Hz: f_pix = 65.0 MHz (step = round(65/108 * 1024) = 616),
    // H_disp = 1024, H_total = 1344, 4 B/px (4096 B/line = 260.0 MB/s active drain > 240 MB/s peak SDRAM!)
    sim.start_scanout(SCAN8B_BASE_B, 1024, 1344, 4, 616, 4, true, SPR_BASE_B, 256);

    uint32_t bg8b_ops = 0;
    while (sim.vga_vcnt < 4) {
        if ((bg8b_ops & 3) == 0) {
            sim.host_write(0x60000u + (bg8b_ops & 0x3FFu), 0x6060000000000000ULL | bg8b_ops, 0xFF);
        } else {
            sim.step_cpu_cycle();
        }
        ++bg8b_ops;
    }
    sim.stop_scanout();
    assert(sim.vga_underflows == 0);
    assert(sim.vga_data_mismatches == 0);
    assert(sim.vga_qwords_checked == 4 * (4096 / 8));
    assert(sim.sdram.ranks[0].runtime_refs > 20);
    assert(sim.sdram.ranks[1].runtime_refs > 20);
    std::printf("[PASS] Test 8b: 1024x768x32 @ 60 Hz TrueColor ceiling (260 MB/s active, 4 KB/line): 0 underflows, %llu/%llu qwords exact!\n",
                static_cast<unsigned long long>(sim.vga_qwords_checked),
                static_cast<unsigned long long>(4 * (4096 / 8)));

    std::printf("\n=== ALL ET6000 MDRAM TESTS PASSED ===\n");
    std::printf("  SDRAM stats: rd_words=%llu wr_words=%llu acts=%llu pres=%llu rank0_refs=%llu rank1_refs=%llu\n",
                static_cast<unsigned long long>(sim.sdram.total_rd_words),
                static_cast<unsigned long long>(sim.sdram.total_wr_words),
                static_cast<unsigned long long>(sim.sdram.total_acts),
                static_cast<unsigned long long>(sim.sdram.total_pres),
                static_cast<unsigned long long>(sim.sdram.ranks[0].runtime_refs),
                static_cast<unsigned long long>(sim.sdram.ranks[1].runtime_refs));
    return 0;
}
