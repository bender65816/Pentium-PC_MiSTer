// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// End-to-end Verilator testbench for Track P2A:
// Fused P55C integer core + 80-bit x87 FPU / 64-bit MMX + 256 KB M10K L2 cache.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <string>
#include <vector>
#include "Vtb_p2a_subsys.h"
#include "verilated.h"

static constexpr uint32_t RAM_SIZE = 16 * 1024 * 1024; // 16 MB backing RAM
static constexpr uint32_t ROM_SIZE = 64 * 1024;        // 64 KB BIOS ROM at 0xFFFF_0000

struct MemSys {
    std::vector<uint8_t> ram;
    std::vector<uint8_t> rom;
    uint32_t io_scratch = 0;
    uint32_t io_fifo_seq = 0;
    uint32_t dma_addr   = 0;
    uint32_t last_post  = 0;
    uint32_t smi_cnt    = 0;
    uint32_t smiack_cnt = 0;
    uint32_t smiact_low = 0;
    uint32_t inta_cnt   = 0;
    uint32_t halt_cnt   = 0;
    uint32_t wb_cnt     = 0;
    uint32_t flush_cnt  = 0;
    uint32_t lock_seen_during_ud_cx8 = 0;
    bool     watching_cx8_ud = false;
    bool     done = false;
    bool     failed = false;
    uint32_t fail_code = 0;
    std::set<uint32_t> passed_tests;

    // Granular subtest counters
    uint32_t sub_id = 0;
    uint32_t sub_exp = 0;
    uint32_t sub_act = 0;
    uint32_t sub_extra = 0;
    uint32_t sub_pass_cnt = 0;
    uint32_t sub_fail_cnt = 0;

    // Benchmark telemetry registers (ports 0xB4, 0xB8, 0xBC)
    uint32_t bench_cycles = 0;
    uint32_t bench_insns  = 0;
    uint32_t bench_runs   = 0;
    std::string uart_buf;

    // Sideband / snoop drivers
    int      smi_pulse = 0;
    int      nmi_pulse = 0;
    int      intr_delay = 0;
    bool     intr_assert = false;
    uint8_t  intr_vec = 0x20;
    bool     a20m_n = true;
    bool     ignne_n = true;
    bool     ferr_irq_en = false;

    bool     snoop_active = false;
    bool     snoop_inv = false;
    uint32_t snoop_line = 0;
    bool     snoop_saw_dirty = false;
    bool     snoop_saw_wb = false;
    uint32_t snoop_dma_write_val = 0;
    bool     snoop_do_dma_write = false;

    MemSys() : ram(RAM_SIZE, 0), rom(ROM_SIZE, 0x90) {}

    bool load_rom(const char* path) {
        FILE* f = fopen(path, "rb");
        if (!f) return false;
        size_t n = fread(rom.data(), 1, ROM_SIZE, f);
        fclose(f);
        printf("[P2A-TB] Loaded ROM %s (%zu bytes)\n", path, n);
        return n > 0;
    }

    bool load_ram_bin(const char* path, uint32_t base_addr) {
        FILE* f = fopen(path, "rb");
        if (!f) return false;
        if (base_addr >= RAM_SIZE) {
            fclose(f);
            return false;
        }
        size_t n = fread(ram.data() + base_addr, 1, RAM_SIZE - base_addr, f);
        fclose(f);
        printf("[P2A-TB] Preloaded RAM @ 0x%08X from %s (%zu bytes)\n", base_addr, path, n);
        return n > 0;
    }

    uint8_t read8(uint32_t addr) const {
        if (addr >= 0xFFFF0000u) return rom[addr - 0xFFFF0000u];
        if (addr < RAM_SIZE)     return ram[addr];
        return 0xFF;
    }

    void write8(uint32_t addr, uint8_t v) {
        if (addr < RAM_SIZE) ram[addr] = v;
    }

    uint64_t read64(uint32_t qaddr) const {
        uint64_t v = 0;
        for (int i = 0; i < 8; ++i) {
            v |= (uint64_t)read8(qaddr + i) << (i * 8);
        }
        return v;
    }

    void write64(uint32_t qaddr, uint64_t data, uint8_t be) {
        for (int i = 0; i < 8; ++i) {
            if (be & (1u << i)) write8(qaddr + i, (data >> (i * 8)) & 0xFF);
        }
    }
};

struct PendingRd {
    bool     active = false;
    bool     burst4 = false;
    bool     is_io  = false;
    bool     is_inta= false;
    uint32_t addr   = 0;
    int      beat   = 0;
    int      delay  = 0;
    uint64_t single_data = 0;
    bool     ken_n  = false;
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* rom_path = (argc > 1) ? argv[1] : "torture_x86.bin";

    MemSys sys;
    if (!sys.load_rom(rom_path)) {
        fprintf(stderr, "ERROR: Failed to load ROM %s\n", rom_path);
        return 2;
    }
    if (argc > 3) {
        uint32_t ram_base = static_cast<uint32_t>(strtoul(argv[2], nullptr, 0));
        if (!sys.load_ram_bin(argv[3], ram_base)) {
            fprintf(stderr, "ERROR: Failed to load RAM image %s\n", argv[3]);
            return 2;
        }
    }

    Vtb_p2a_subsys* top = new Vtb_p2a_subsys;
    top->clk_cpu         = 0;
    top->rst             = 1;
    top->mem_rsp_ready   = 0;
    top->mem_rsp_rvalid  = 0;
    top->mem_rsp_rdata   = 0;
    top->mem_rsp_ken_n   = 1;
    top->snoop_req_valid = 0;
    top->snoop_req_inv   = 0;
    top->snoop_req_addr  = 0;
    top->sb_intr         = 0;
    top->sb_nmi          = 0;
    top->sb_smi_n        = 1;
    top->sb_init_n       = 1;
    top->sb_a20m_n       = 1;
    top->sb_ignne_n      = 1;
    top->sb_stpclk_n     = 1;
    top->sb_cpurst       = 0;

    auto tick = [&]() {
        top->clk_cpu = 1;
        top->eval();
        top->clk_cpu = 0;
        top->eval();
    };

    for (int i = 0; i < 16; ++i) tick();
    top->rst = 0;

    PendingRd prd;
    const uint64_t MAX_CYCLES = 50000000ULL;
    uint64_t cyc = 0;
    uint32_t last_eip = 0;
    uint64_t stuck_cnt = 0;

    const bool trace = (getenv("TRACE") != nullptr);
    uint32_t eip_ring[64] = {};
    uint64_t cyc_ring[64] = {};
    int      ring_pos = 0;

    for (cyc = 0; cyc < MAX_CYCLES && !sys.done && !sys.failed; ++cyc) {
        if (sys.ferr_irq_en && !top->fpu_ferr_n && !sys.intr_assert) {
            sys.intr_vec    = 0x75; // Legacy PC IRQ13 vector
            sys.intr_assert = true;
            sys.ferr_irq_en = false;
        }

        top->sb_smi_n    = (sys.smi_pulse > 0) ? 0 : 1;
        top->sb_nmi      = (sys.nmi_pulse > 0) ? 1 : 0;
        top->sb_intr     = sys.intr_assert ? 1 : 0;
        top->sb_a20m_n   = sys.a20m_n ? 1 : 0;
        top->sb_ignne_n  = sys.ignne_n ? 1 : 0;
        if (sys.smi_pulse > 0) --sys.smi_pulse;
        if (sys.nmi_pulse > 0) --sys.nmi_pulse;
        if (sys.intr_delay > 0) {
            if (--sys.intr_delay == 0) sys.intr_assert = true;
        }

        top->snoop_req_valid = sys.snoop_active ? 1 : 0;
        top->snoop_req_inv   = sys.snoop_inv ? 1 : 0;
        top->snoop_req_addr  = sys.snoop_line;

        bool can_accept = !prd.active;
        top->mem_rsp_ready  = can_accept ? 1 : 0;
        top->mem_rsp_rvalid = 0;
        top->mem_rsp_rdata  = 0;
        top->mem_rsp_ken_n  = 1;

        if (prd.active) {
            if (prd.delay > 0) {
                --prd.delay;
            } else {
                top->mem_rsp_rvalid = 1;
                top->mem_rsp_ken_n  = prd.ken_n ? 1 : 0;
                if (prd.is_inta || prd.is_io || !prd.burst4) {
                    top->mem_rsp_rdata = prd.single_data;
                    prd.active = false;
                } else {
                    uint32_t start_qw = (prd.addr >> 3) & 3u;
                    uint32_t cur_qw   = start_qw ^ (uint32_t)prd.beat;
                    uint32_t qaddr    = (prd.addr & ~31u) | (cur_qw << 3);
                    top->mem_rsp_rdata = sys.read64(qaddr);
                    prd.beat++;
                    if (prd.beat == 4) prd.active = false;
                }
            }
        }

        top->eval();

        if (sys.watching_cx8_ud && top->cpu_req_lock) {
            sys.lock_seen_during_ud_cx8++;
        }

        if (top->mem_req_valid && can_accept) {
            if (!top->mem_req_smiact_n) sys.smiact_low++;

            if (top->mem_req_is_special) {
                uint32_t sc = top->mem_req_special_cyc;
                if (sc == 1) { // HOST_SPEC_INTA
                    sys.inta_cnt++;
                    sys.intr_assert = false;
                    prd.active      = true;
                    prd.is_inta     = true;
                    prd.burst4      = false;
                    prd.delay       = 1;
                    prd.single_data = sys.intr_vec;
                    prd.ken_n       = true;
                } else if (sc == 3) { // HOST_SPEC_HALT
                    sys.halt_cnt++;
                } else if (sc == 4) { // HOST_SPEC_SMIACK
                    sys.smiack_cnt++;
                } else if (sc == 5) { // HOST_SPEC_FLUSH
                    sys.flush_cnt++;
                } else if (sc == 6) { // HOST_SPEC_WB
                    sys.wb_cnt++;
                } else if (sc == 2) { // HOST_SPEC_SHUTDOWN
                    fprintf(stderr, "[P2A-TB] ERROR: Unexpected Triple-Fault SHUTDOWN at cyc=%llu eip=0x%08X\n",
                            (unsigned long long)cyc, top->dbg_eip);
                    sys.failed = true;
                    sys.fail_code = 0xDEADFFFF;
                }
            } else if (top->mem_req_is_io) {
                uint16_t port = top->mem_req_addr & 0xFFFFu;
                uint32_t wval = (uint32_t)(top->mem_req_wdata & 0xFFFFFFFFu);
                if (top->mem_req_we) {
                    if (port == 0x80) {
                        sys.last_post = wval & 0xFFu;
                    } else if (port == 0x84) {
                        if ((wval & 0xFFFF0000u) == 0xCAFE0000u) {
                            uint32_t tid = wval & 0xFFFFu;
                            sys.passed_tests.insert(tid);
                            printf("[P2A-TB] PASS Suite %2u (cyc=%llu)\n", tid, (unsigned long long)cyc);
                            if (tid == 0xFFFFu) sys.done = true;
                        } else if ((wval & 0xFFFF0000u) == 0xDEAD0000u) {
                            fprintf(stderr, "[P2A-TB] FAIL code 0x%08X (cyc=%llu, post=0x%02X, eip=0x%08X, f4=0x%08X)\n",
                                    wval, (unsigned long long)cyc, sys.last_post, top->dbg_eip, sys.io_scratch);
                            fprintf(stderr, "Last 16 EIPs:\n");
                            for (int k = 0; k < 16; ++k) {
                                int idx = (ring_pos - 16 + k) & 63;
                                fprintf(stderr, "  cyc=%llu eip=0x%08X\n",
                                        (unsigned long long)cyc_ring[idx], eip_ring[idx]);
                            }
                            sys.failed = true;
                            sys.fail_code = wval;
                        } else if (wval == 0x600D0001u) {
                            sys.watching_cx8_ud = true;
                        } else if (wval == 0x600D0000u) {
                            sys.watching_cx8_ud = false;
                        }
                    } else if (port == 0x90) {
                        sys.sub_id = wval;
                    } else if (port == 0x94) {
                        sys.sub_exp = wval;
                    } else if (port == 0x98) {
                        sys.sub_act = wval;
                    } else if (port == 0x9C) {
                        sys.sub_extra = wval;
                    } else if (port == 0xA0) {
                        if (wval == 1) {
                            sys.sub_pass_cnt++;
                        } else {
                            sys.sub_fail_cnt++;
                            fprintf(stderr, "[QA FAIL] subtest=0x%04X exp=0x%08X act=0x%08X extra=0x%08X eip=0x%08X cyc=%llu\n",
                                    sys.sub_id, sys.sub_exp, sys.sub_act, sys.sub_extra, top->dbg_eip, (unsigned long long)cyc);
                        }
                    } else if (port == 0xB2) {
                        sys.smi_cnt++;
                        sys.smi_pulse = 4;
                    } else if (port == 0xB4) {
                        sys.bench_cycles = wval;
                    } else if (port == 0xB8) {
                        sys.bench_insns = wval;
                    } else if (port == 0xBC) {
                        sys.bench_runs = wval;
                    } else if (port == 0xE0) {
                        sys.snoop_active       = true;
                        sys.snoop_inv          = (wval & 1u) != 0;
                        sys.snoop_do_dma_write = (wval & 2u) != 0;
                        sys.snoop_line         = (sys.dma_addr >> 5) & 0x07FFFFFFu;
                        sys.snoop_saw_dirty    = false;
                        sys.snoop_saw_wb       = false;
                    } else if (port == 0xE4) {
                        sys.dma_addr = wval;
                    } else if (port == 0xE6) {
                        sys.snoop_dma_write_val = wval;
                    } else if (port == 0xE8) {
                        sys.intr_vec   = wval & 0xFFu;
                        sys.intr_delay = 32;
                    } else if (port == 0xE9) {
                        sys.intr_vec   = wval & 0xFFu;
                        sys.intr_delay = (wval >> 8) & 0xFFFFu;
                        if (sys.intr_delay == 0) sys.intr_delay = 1;
                    } else if (port == 0xEC) {
                        sys.a20m_n = (wval & 1u) != 0;
                    } else if (port == 0xF0) {
                        sys.nmi_pulse = 3;
                    } else if (port == 0xF2) {
                        sys.ignne_n     = (wval & 1u) != 0;
                        sys.ferr_irq_en = (wval & 2u) != 0;
                    } else if (port == 0xF4) {
                        sys.io_scratch = wval;
                    } else if (port == 0xF8) {
                        sys.io_fifo_seq = wval;
                    } else if (port == 0x3F8) {
                        char ch = static_cast<char>(wval & 0xFFu);
                        if (ch == '\n') {
                            printf("[UART] %s\n", sys.uart_buf.c_str());
                            sys.uart_buf.clear();
                        } else if (ch != '\r') {
                            sys.uart_buf.push_back(ch);
                        }
                    }
                } else {
                    uint32_t rval = 0xFFFFFFFFu;
                    if (port == 0xE0) {
                        rval = (sys.snoop_saw_dirty ? 1u : 0u) | (sys.snoop_saw_wb ? 2u : 0u);
                    } else if (port == 0xE4) {
                        rval = (uint32_t)(sys.read64(sys.dma_addr & ~7u) >> ((sys.dma_addr & 4u) * 8));
                    } else if (port == 0xF2) {
                        rval = (top->fpu_ferr_n ? 0u : 1u) | (top->fpu_busy ? 2u : 0u);
                    } else if (port == 0xF4) {
                        rval = sys.io_scratch;
                    } else if (port == 0xF8) {
                        rval = sys.io_fifo_seq++;
                    } else if (port == 0x3FD) {
                        rval = 0x60u; // 16550A LSR THRE | TEMT
                    }
                    prd.active      = true;
                    prd.is_io       = true;
                    prd.is_inta     = false;
                    prd.burst4      = false;
                    prd.delay       = 1;
                    prd.single_data = rval;
                    prd.ken_n       = true;
                }
            } else {
                uint32_t addr = top->mem_req_addr;
                bool is_mmio  = (addr >= 0xE0000000u && addr < 0xFFFF0000u);
                if (top->mem_req_we) {
                    sys.write64(addr & ~7u, top->mem_req_wdata, top->mem_req_be);
                } else {
                    prd.active      = true;
                    prd.is_io       = false;
                    prd.is_inta     = false;
                    prd.burst4      = (top->mem_req_burst4 != 0);
                    prd.addr        = addr;
                    prd.beat        = 0;
                    prd.delay       = 1;
                    prd.ken_n       = is_mmio;
                    prd.single_data = is_mmio ? 0x123456789ABCDEF0ULL : sys.read64(addr & ~7u);
                }
            }
        }

        if (sys.snoop_active && top->snoop_rsp_ready) {
            if (top->snoop_rsp_hit_dirty) sys.snoop_saw_dirty = true;
            if (top->snoop_rsp_wb_done)   sys.snoop_saw_wb    = true;
            if (sys.snoop_do_dma_write) {
                uint32_t a = sys.dma_addr & ~3u;
                sys.write8(a + 0, (sys.snoop_dma_write_val >> 0)  & 0xFF);
                sys.write8(a + 1, (sys.snoop_dma_write_val >> 8)  & 0xFF);
                sys.write8(a + 2, (sys.snoop_dma_write_val >> 16) & 0xFF);
                sys.write8(a + 3, (sys.snoop_dma_write_val >> 24) & 0xFF);
            }
            sys.snoop_active = false;
        }

        tick();

        if (top->dbg_eip == last_eip) {
            stuck_cnt++;
            if (stuck_cnt == 500000) {
                fprintf(stderr, "[P2A-TB] TIMEOUT/STUCK at eip=0x%08X post=0x%02X cyc=%llu\n",
                        top->dbg_eip, sys.last_post, (unsigned long long)cyc);
                fprintf(stderr, "Last 16 EIPs:\n");
                for (int k = 0; k < 16; ++k) {
                    int idx = (ring_pos - 16 + k) & 63;
                    fprintf(stderr, "  cyc=%llu eip=0x%08X\n",
                            (unsigned long long)cyc_ring[idx], eip_ring[idx]);
                }
                sys.failed = true;
                break;
            }
        } else {
            eip_ring[ring_pos & 63] = top->dbg_eip;
            cyc_ring[ring_pos & 63] = cyc;
            ring_pos++;
            if (trace) {
                printf("  [TRACE] cyc=%llu eip=0x%08X\n", (unsigned long long)cyc, top->dbg_eip);
            }
            last_eip = top->dbg_eip;
            stuck_cnt = 0;
        }
    }

    if (!sys.uart_buf.empty()) {
        printf("[UART] %s\n", sys.uart_buf.c_str());
    }

    delete top;

    printf("\n=== P2A Fused P55C + x87/MMX + 256KB L2 Summary (%s) ===\n", rom_path);
    printf("Total Sim Cycles: %llu\n", (unsigned long long)cyc);
    printf("Suites Passed   : %zu\n",
           sys.passed_tests.size() > 0 ? sys.passed_tests.size() - (sys.passed_tests.count(0xFFFF) ? 1 : 0) : 0);
    if (sys.sub_pass_cnt > 0 || sys.sub_fail_cnt > 0) {
        printf("Subtests Passed : %u / %u\n", sys.sub_pass_cnt, sys.sub_pass_cnt + sys.sub_fail_cnt);
        printf("Subtests Failed : %u\n", sys.sub_fail_cnt);
    }
    if (sys.bench_cycles > 0 && sys.bench_insns > 0) {
        double cpi = static_cast<double>(sys.bench_cycles) / static_cast<double>(sys.bench_insns);
        double ipc = static_cast<double>(sys.bench_insns) / static_cast<double>(sys.bench_cycles);
        printf("Benchmark Cycles: %u\n", sys.bench_cycles);
        printf("Retired Insns   : %u\n", sys.bench_insns);
        printf("Measured CPI/IPC: %.4f CPI (%.4f IPC)\n", cpi, ipc);
        if (sys.bench_runs > 0) {
            // Dhrystone 2.1: 1 DMIPS = 1757 Dhrystones/sec -> DMIPS/MHz = (runs * 1e6 / cycles) / 1757.0
            double dhry_per_mhz = (static_cast<double>(sys.bench_runs) * 1000000.0) / static_cast<double>(sys.bench_cycles);
            double dmips_per_mhz = dhry_per_mhz / 1757.0;
            printf("Dhrystone Runs  : %u (%.1f Dhrystones/sec @ 1 MHz, %.1f Dhrystones/sec @ 80 MHz)\n",
                   sys.bench_runs, dhry_per_mhz, dhry_per_mhz * 80.0);
            printf("DMIPS / MHz     : %.4f DMIPS/MHz (%.2f DMIPS @ 80.0 MHz)\n",
                   dmips_per_mhz, dmips_per_mhz * 80.0);
        }
    }

    if (sys.failed || !sys.done || sys.sub_fail_cnt != 0) {
        fprintf(stderr, "RESULT: FAIL (done=%d failed=%d sub_fail=%u)\n",
                (int)sys.done, (int)sys.failed, sys.sub_fail_cnt);
        return 1;
    }

    printf("RESULT: PASS\n");
    return 0;
}
