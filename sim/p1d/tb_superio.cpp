// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Self-checking Verilator testbench for Track P1D (Winbond W83977TF Super I/O,
// 82077AA Dual FDC, IEEE-1284 LPT1 + Covox/DSS, Dual 16550A UARTs, 8042 KBC +
// ImPS/2 Wheel Mouse, Intelligent MPU-401 + MFBEN, Dual Gameport, LM78).

#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <array>

#include "verilated.h"
#include "Vtb_superio_wrap.h"

namespace {

int g_pass = 0;
int g_fail = 0;

void check_eq(const char* name, uint32_t got, uint32_t exp) {
    if (got == exp) {
        g_pass++;
    } else {
        g_fail++;
        std::printf("FAIL: %s: got=0x%X (%u) exp=0x%X (%u)\n", name, got, got, exp, exp);
    }
}

void check_true(const char* name, bool cond) {
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        std::printf("FAIL: %s\n", name);
    }
}

struct TestBench {
    Vtb_superio_wrap dut;
    uint64_t clk_cnt = 0;
    uint64_t pci_cnt = 0;
    bool pci_phase = false; // 2:1 clk_cpu (80 MHz) -> pci_ce (40 MHz)

    // Simulated 1.44 MB (Drive A) and 720 KB (Drive B) floppy images.
    std::vector<uint8_t> fdd_img[2];
    bool hps_busy[2] = {false, false};
    bool hps_is_wr[2] = {false, false};
    uint32_t hps_lba[2] = {0, 0};
    int hps_word_idx[2] = {0, 0};
    int hps_step[2] = {0, 0};

    // Captured 31,250-baud MIDI TX stream from midi_txd.
    std::vector<uint8_t> midi_rx_bytes;
    int midi_state = 0; // 0=idle, 1=start, 2=data, 3=stop
    int midi_ticks = 0;
    int midi_bit = 0;
    uint8_t midi_cur = 0;
    uint8_t midi_prev_line = 1;

    // Captured external COM1 uart_txd stream (4 Mbps = 10 pci_ce ticks/bit).
    bool com1_mon_en = false;
    int com1_bit_ticks = 10;
    std::vector<uint8_t> com1_rx_bytes;
    int com1_state = 0;
    int com1_ticks = 0;
    int com1_bit = 0;
    uint8_t com1_cur = 0;
    uint8_t com1_prev_line = 1;

    // Toggle states for MiSTer PS/2 events.
    uint8_t ps2_key_tog = 0;
    uint8_t ps2_mouse_tog = 0;

    TestBench() {
        fdd_img[0].resize(1474560, 0);
        fdd_img[1].resize(737280, 0);
        // Populate deterministic patterns across Drive A sectors.
        for (size_t s = 0; s < 2880; s++) {
            for (size_t b = 0; b < 512; b++) {
                fdd_img[0][s * 512 + b] = static_cast<uint8_t>((s * 37 + b * 13 + 0x5A) & 0xFF);
            }
        }
        // Zero all DUT inputs cleanly.
        dut.clk_cpu = 0;
        dut.pci_ce = 0;
        dut.rst = 1;
        dut.isa_ior = 0;
        dut.isa_iow = 0;
        dut.isa_memr = 0;
        dut.isa_memw = 0;
        dut.isa_aen = 0;
        dut.isa_addr = 0;
        dut.isa_wdata = 0;
        dut.isa_be = 0;
        dut.isa_dack = 0;
        dut.isa_tc = 0;
        dut.fdd_img_mounted = 0;
        dut.fdd_img_readonly = 0;
        dut.fdd_img_size_0 = 0;
        dut.fdd_img_size_1 = 0;
        dut.fdd_sd_ack = 0;
        dut.fdd_sd_buff_addr = 0;
        dut.fdd_sd_buff_dout = 0;
        dut.fdd_sd_buff_wr = 0;
        dut.awe_mfben = 0;
        dut.ps2_key = 0;
        dut.ps2_mouse = 0;
        dut.ps2_mouse_ext = 0;
        dut.uart_speed = 0;
        dut.uart_rxd = 1;
        dut.uart_cts = 0;
        dut.uart_dsr = 0;
        dut.midi_rxd = 1;
        dut.joy0 = 0;
        dut.joy1 = 0;
        dut.joy_a0 = 0;
        dut.joy_a1 = 0;
        dut.game_io_en     = 1;
        dut.game_io_base   = 0x40; // 0x200 >> 3
        dut.sb_claims_irq9 = 0;
    }

    void service_serial_monitors() {
        if (!dut.pci_ce) return;

        // 31,250-baud MIDI TX monitor (1280 pci_ce cycles per bit at 40 MHz).
        uint8_t mline = dut.midi_txd & 1;
        if (midi_state == 0) {
            if (midi_prev_line == 1 && mline == 0) {
                midi_state = 1;
                midi_ticks = 0;
            }
        } else if (midi_state == 1) {
            midi_ticks++;
            if (midi_ticks == 640) {
                midi_state = (mline == 0) ? 2 : 0;
                midi_ticks = 0;
                midi_bit = 0;
                midi_cur = 0;
            }
        } else if (midi_state == 2) {
            midi_ticks++;
            if (midi_ticks == 1280) {
                midi_ticks = 0;
                midi_cur |= static_cast<uint8_t>(mline << midi_bit);
                midi_bit++;
                if (midi_bit == 8) {
                    midi_state = 3;
                }
            }
        } else if (midi_state == 3) {
            midi_ticks++;
            if (midi_ticks == 1280) {
                if (mline == 1) {
                    midi_rx_bytes.push_back(midi_cur);
                }
                midi_state = 0;
            }
        }
        midi_prev_line = mline;

        // Optional external COM1 TX monitor (used for 4 Mbps uart_speed verification).
        if (com1_mon_en) {
            uint8_t uline = dut.uart_txd & 1;
            if (com1_state == 0) {
                if (com1_prev_line == 1 && uline == 0) {
                    com1_state = 1;
                    com1_ticks = 0;
                }
            } else if (com1_state == 1) {
                com1_ticks++;
                if (com1_ticks == (com1_bit_ticks / 2)) {
                    com1_state = (uline == 0) ? 2 : 0;
                    com1_ticks = 0;
                    com1_bit = 0;
                    com1_cur = 0;
                }
            } else if (com1_state == 2) {
                com1_ticks++;
                if (com1_ticks == com1_bit_ticks) {
                    com1_ticks = 0;
                    com1_cur |= static_cast<uint8_t>(uline << com1_bit);
                    com1_bit++;
                    if (com1_bit == 8) {
                        com1_state = 3;
                    }
                }
            } else if (com1_state == 3) {
                com1_ticks++;
                if (com1_ticks == com1_bit_ticks) {
                    if (uline == 1) {
                        com1_rx_bytes.push_back(com1_cur);
                    }
                    com1_state = 0;
                }
            }
            com1_prev_line = uline;
        }
    }

    // Service MiSTer hps_io WIDE=1 (16-bit) block transfers on clk_cpu.
    void service_hps_fdd() {
        dut.fdd_sd_buff_wr = 0;
        for (int d = 0; d < 2; d++) {
            uint8_t rd_req = (dut.fdd_sd_rd >> d) & 1;
            uint8_t wr_req = (dut.fdd_sd_wr >> d) & 1;
            uint32_t lba   = (d == 0) ? dut.fdd_sd_lba_0 : dut.fdd_sd_lba_1;

            if (!hps_busy[d]) {
                if (rd_req || wr_req) {
                    hps_busy[d]     = true;
                    hps_is_wr[d]    = (wr_req != 0);
                    hps_lba[d]      = lba;
                    hps_word_idx[d] = 0;
                    hps_step[d]     = 0;
                    dut.fdd_sd_ack |= (1u << d);
                    dut.fdd_sd_buff_addr = 0;
                }
            } else {
                if (!hps_is_wr[d]) {
                    // HPS -> FPGA read sector: 256 words of 16-bit data.
                    if (hps_word_idx[d] < 256) {
                        if (hps_step[d] == 0) {
                            size_t off = static_cast<size_t>(hps_lba[d]) * 512 + static_cast<size_t>(hps_word_idx[d]) * 2;
                            uint16_t w = 0;
                            if (off + 1 < fdd_img[d].size()) {
                                w = static_cast<uint16_t>(fdd_img[d][off]) |
                                    (static_cast<uint16_t>(fdd_img[d][off + 1]) << 8);
                            }
                            dut.fdd_sd_buff_addr = static_cast<uint16_t>(hps_word_idx[d]);
                            dut.fdd_sd_buff_dout = w;
                            dut.fdd_sd_buff_wr   = 1;
                            hps_step[d] = 1;
                        } else {
                            hps_word_idx[d]++;
                            hps_step[d] = 0;
                        }
                    } else {
                        dut.fdd_sd_ack &= ~(1u << d);
                        hps_busy[d] = false;
                    }
                } else {
                    // FPGA -> HPS write sector: address first, sample din 2 cycles later.
                    if (hps_word_idx[d] < 256) {
                        if (hps_step[d] == 0) {
                            dut.fdd_sd_buff_addr = static_cast<uint16_t>(hps_word_idx[d]);
                            hps_step[d] = 1;
                        } else if (hps_step[d] == 1) {
                            hps_step[d] = 2;
                        } else {
                            uint16_t w = (d == 0) ? dut.fdd_sd_buff_din_0 : dut.fdd_sd_buff_din_1;
                            size_t off = static_cast<size_t>(hps_lba[d]) * 512 + static_cast<size_t>(hps_word_idx[d]) * 2;
                            if (off + 1 < fdd_img[d].size()) {
                                fdd_img[d][off]     = static_cast<uint8_t>(w & 0xFF);
                                fdd_img[d][off + 1] = static_cast<uint8_t>((w >> 8) & 0xFF);
                            }
                            hps_word_idx[d]++;
                            hps_step[d] = 0;
                        }
                    } else {
                        dut.fdd_sd_ack &= ~(1u << d);
                        hps_busy[d] = false;
                    }
                }
            }
        }
    }

    void tick_clk() {
        pci_phase = !pci_phase;
        dut.pci_ce = pci_phase ? 1 : 0;

        dut.clk_cpu = 0;
        dut.eval();
        dut.clk_cpu = 1;
        dut.eval();
        clk_cnt++;
        if (dut.pci_ce) {
            pci_cnt++;
        }
        service_serial_monitors();
        service_hps_fdd();
    }

    void tick_pci(int n = 1) {
        for (int i = 0; i < n; i++) {
            do {
                tick_clk();
            } while (!dut.pci_ce);
        }
    }

    void reset() {
        dut.game_io_en     = 1;
        dut.game_io_base   = 0x40;
        dut.sb_claims_irq9 = 0;
        dut.rst = 1;
        tick_pci(8);
        dut.rst = 0;
        tick_pci(4);
    }

    void mount_fdd(int drv, uint64_t size_bytes, bool ro = false) {
        if (drv == 0) {
            dut.fdd_img_size_0 = size_bytes;
        } else {
            dut.fdd_img_size_1 = size_bytes;
        }
        dut.fdd_img_readonly = ro ? (1u << drv) : 0u;
        dut.fdd_img_mounted  = (1u << drv);
        tick_clk();
        dut.fdd_img_mounted  = 0;
        tick_pci(2);
    }

    // Standard byte-lane-aligned ISA I/O write (exercises be = 1 << (port & 3)).
    void isa_outb(uint16_t port, uint8_t val, bool* claimed_out = nullptr, bool* iochk_n_out = nullptr) {
        uint8_t lane = port & 3;
        dut.isa_aen   = 0;
        dut.isa_ior   = 0;
        dut.isa_iow   = 1;
        dut.isa_addr  = port;
        dut.isa_be    = (1u << lane);
        dut.isa_wdata = static_cast<uint32_t>(val) << (lane * 8);

        // Advance to next pci_ce edge so write commits.
        do {
            pci_phase = !pci_phase;
            dut.pci_ce = pci_phase ? 1 : 0;
            dut.clk_cpu = 0;
            dut.eval();
            if (dut.pci_ce) {
                if (claimed_out) *claimed_out = (dut.isa_claim != 0);
                if (iochk_n_out) *iochk_n_out = (dut.isa_iochk_n != 0);
            }
            dut.clk_cpu = 1;
            dut.eval();
            clk_cnt++;
            if (dut.pci_ce) pci_cnt++;
            service_serial_monitors();
            service_hps_fdd();
        } while (!dut.pci_ce);

        dut.isa_iow   = 0;
        dut.isa_be    = 0;
        dut.isa_wdata = 0;
        dut.eval();
    }

    // Standard byte-lane-aligned ISA I/O read.
    uint8_t isa_inb(uint16_t port, bool* claimed_out = nullptr) {
        uint8_t lane = port & 3;
        uint8_t res  = 0xFF;
        dut.isa_aen  = 0;
        dut.isa_iow  = 0;
        dut.isa_ior  = 1;
        dut.isa_addr = port;
        dut.isa_be   = (1u << lane);

        do {
            pci_phase = !pci_phase;
            dut.pci_ce = pci_phase ? 1 : 0;
            dut.clk_cpu = 0;
            dut.eval();
            if (dut.pci_ce) {
                if (claimed_out) *claimed_out = (dut.isa_claim != 0);
                res = static_cast<uint8_t>((dut.isa_rdata >> (lane * 8)) & 0xFF);
            }
            dut.clk_cpu = 1;
            dut.eval();
            clk_cnt++;
            if (dut.pci_ce) pci_cnt++;
            service_serial_monitors();
            service_hps_fdd();
        } while (!dut.pci_ce);

        dut.isa_ior = 0;
        dut.isa_be  = 0;
        dut.eval();
        return res;
    }

    // 8237A DMA read from peripheral (peripheral -> memory, e.g., FDC READ DATA).
    uint8_t dma_read_byte(int ch, bool tc) {
        uint8_t res = 0xFF;
        dut.isa_aen  = 1;
        dut.isa_dack = (1u << ch);
        dut.isa_ior  = 1;
        dut.isa_iow  = 0;
        dut.isa_tc   = tc ? 1 : 0;
        dut.isa_be   = 1;
        dut.isa_addr = 0;

        do {
            pci_phase = !pci_phase;
            dut.pci_ce = pci_phase ? 1 : 0;
            dut.clk_cpu = 0;
            dut.eval();
            if (dut.pci_ce) {
                res = static_cast<uint8_t>(dut.isa_rdata & 0xFF);
            }
            dut.clk_cpu = 1;
            dut.eval();
            clk_cnt++;
            if (dut.pci_ce) pci_cnt++;
            service_serial_monitors();
            service_hps_fdd();
        } while (!dut.pci_ce);

        dut.isa_aen  = 0;
        dut.isa_dack = 0;
        dut.isa_ior  = 0;
        dut.isa_tc   = 0;
        dut.isa_be   = 0;
        dut.eval();
        return res;
    }

    // 8237A DMA write to peripheral (memory -> peripheral, e.g., FDC WRITE DATA / FORMAT / ECP).
    void dma_write_byte(int ch, uint8_t val, bool tc) {
        dut.isa_aen   = 1;
        dut.isa_dack  = (1u << ch);
        dut.isa_ior   = 0;
        dut.isa_iow   = 1;
        dut.isa_tc    = tc ? 1 : 0;
        dut.isa_be    = 1;
        dut.isa_addr  = 0;
        dut.isa_wdata = val;

        do {
            pci_phase = !pci_phase;
            dut.pci_ce = pci_phase ? 1 : 0;
            dut.clk_cpu = 0;
            dut.eval();
            dut.clk_cpu = 1;
            dut.eval();
            clk_cnt++;
            if (dut.pci_ce) pci_cnt++;
            service_serial_monitors();
            service_hps_fdd();
        } while (!dut.pci_ce);

        dut.isa_aen   = 0;
        dut.isa_dack  = 0;
        dut.isa_iow   = 0;
        dut.isa_tc    = 0;
        dut.isa_be    = 0;
        dut.isa_wdata = 0;
        dut.eval();
    }

    void w83977_unlock() {
        isa_outb(0x3F0, 0x87);
        isa_outb(0x3F0, 0x87);
    }

    void w83977_lock() {
        isa_outb(0x3F0, 0xAA);
    }

    uint8_t w83977_rd(uint8_t idx) {
        isa_outb(0x3F0, idx);
        return isa_inb(0x3F1);
    }

    void w83977_wr(uint8_t idx, uint8_t val) {
        isa_outb(0x3F0, idx);
        isa_outb(0x3F1, val);
    }

    // FDC helpers.
    bool fdc_wait_rqm(bool want_dio, int max_ticks = 50000) {
        for (int i = 0; i < max_ticks; i++) {
            uint8_t msr = isa_inb(0x3F4);
            if ((msr & 0x80) && (static_cast<bool>(msr & 0x40) == want_dio)) {
                return true;
            }
        }
        return false;
    }

    void fdc_send_cmd(const std::vector<uint8_t>& bytes) {
        for (uint8_t b : bytes) {
            check_true("FDC RQM write ready", fdc_wait_rqm(false));
            isa_outb(0x3F5, b);
        }
    }

    std::vector<uint8_t> fdc_read_result(int count) {
        std::vector<uint8_t> r;
        for (int i = 0; i < count; i++) {
            check_true("FDC RQM read ready", fdc_wait_rqm(true));
            r.push_back(isa_inb(0x3F5));
        }
        return r;
    }

    // 8042 helpers.
    bool kbc_wait_obf(int max_ticks = 40000) {
        for (int i = 0; i < max_ticks; i++) {
            if (isa_inb(0x64) & 0x01) return true;
            tick_pci(1);
        }
        return false;
    }

    void kbc_aux_write(uint8_t b) {
        isa_outb(0x64, 0xD4);
        isa_outb(0x60, b);
    }

    void send_ps2_key(uint8_t sc2, bool pressed, bool extended) {
        ps2_key_tog ^= 1;
        dut.ps2_key = (static_cast<uint16_t>(ps2_key_tog) << 10) |
                      (static_cast<uint16_t>(pressed ? 1 : 0) << 9) |
                      (static_cast<uint16_t>(extended ? 1 : 0) << 8) |
                      sc2;
        tick_pci(4);
    }

    void send_ps2_mouse(uint8_t flags, int8_t dx, int8_t dy, int8_t dz, uint8_t ext_btns = 0) {
        ps2_mouse_tog ^= 1;
        uint32_t pm = (static_cast<uint32_t>(ps2_mouse_tog) << 24) |
                      (static_cast<uint32_t>(static_cast<uint8_t>(dy)) << 16) |
                      (static_cast<uint32_t>(static_cast<uint8_t>(dx)) << 8) |
                      flags;
        dut.ps2_mouse     = pm;
        dut.ps2_mouse_ext = (static_cast<uint16_t>(ext_btns) << 8) | static_cast<uint8_t>(dz);
        tick_pci(6);
    }
};

// -----------------------------------------------------------------------------
// Test 1: Winbond W83977TF PnP Unlock, Device ID, & Dynamic LDN Relocation
// -----------------------------------------------------------------------------
void test_w83977tf_pnp(TestBench& sim) {
    std::printf("[Test 1] Winbond W83977TF PnP Config & LDN Relocation...\n");

    // Verify locked initially: writing 0x20 to 0x3F0 does NOT unlock.
    sim.isa_outb(0x3F0, 0x20);
    uint8_t locked_rd = sim.isa_inb(0x3F1);
    check_true("W83977TF locked initially (0x3F1 != 0x97)", locked_rd != 0x97);

    // Unlock via 0x87, 0x87 and check Device ID (CR20=0x97) & Revision (CR21=0x73).
    sim.w83977_unlock();
    check_eq("W83977TF CR20 Device ID", sim.w83977_rd(0x20), 0x97);
    check_eq("W83977TF CR21 Device Rev", sim.w83977_rd(0x21), 0x73);

    // Verify default PC/AT LDNs are active at reset.
    sim.w83977_wr(0x07, 0x00); // LDN 0 FDC
    check_eq("LDN0 active", sim.w83977_rd(0x30), 0x01);
    check_eq("LDN0 base hi", sim.w83977_rd(0x60), 0x03);
    check_eq("LDN0 base lo", sim.w83977_rd(0x61), 0xF0);
    check_eq("LDN0 IRQ6", sim.w83977_rd(0x70), 6);
    check_eq("LDN0 DMA2", sim.w83977_rd(0x74), 2);

#if defined(USE_MLAB) && USE_MLAB
    // Under USE_MLAB=1, unconnected COM2 (0x2F8) is swept while COM1 (0x3F8) remains 100% active.
    bool claimed_com2 = true;
    (void)sim.isa_inb(0x2F8, &claimed_com2);
    check_true("USE_MLAB=1 sweeps unconnected COM2 0x2F8 (unclaimed)", !claimed_com2);
    sim.w83977_lock();
#else
    // Relocate LDN 3 (COM2) from 0x2F8/IRQ3 to 0x2E8/IRQ5.
    sim.w83977_wr(0x07, 0x03);
    check_eq("LDN3 default base lo", sim.w83977_rd(0x61), 0xF8);
    sim.w83977_wr(0x60, 0x02);
    sim.w83977_wr(0x61, 0xE8);
    sim.w83977_wr(0x70, 5);
    sim.w83977_lock();

    // Old base 0x2FF must no longer be claimed; new base 0x2EF (SCR) must work.
    bool claimed_old = true;
    sim.isa_inb(0x2FF, &claimed_old);
    check_true("Relocated COM2 old base 0x2FF unclaimed", !claimed_old);

    bool claimed_new = false;
    sim.isa_outb(0x2EF, 0xA5, &claimed_new);
    check_true("Relocated COM2 new base 0x2EF claimed", claimed_new);
    check_eq("Relocated COM2 SCR readback", sim.isa_inb(0x2EF), 0xA5);

    // Trigger THRE IRQ on relocated COM2 and verify it fires on IRQ5 (NOT IRQ3).
    sim.isa_outb(0x2EC, 0x08); // MCR OUT2=1
    sim.isa_outb(0x2E9, 0x02); // IER ETBEI=1
    sim.tick_pci(2);
    check_eq("Relocated COM2 asserts IRQ5", (sim.dut.isa_irq >> 5) & 1, 1);
    check_eq("Relocated COM2 does NOT assert IRQ3", (sim.dut.isa_irq >> 3) & 1, 0);
    sim.isa_outb(0x2E9, 0x00); // Disable IER
    sim.isa_outb(0x2EC, 0x00);

    // Restore COM2 to 0x2F8/IRQ3.
    sim.w83977_unlock();
    sim.w83977_wr(0x07, 0x03);
    sim.w83977_wr(0x60, 0x02);
    sim.w83977_wr(0x61, 0xF8);
    sim.w83977_wr(0x70, 3);
    sim.w83977_lock();
#endif
}

// -----------------------------------------------------------------------------
// Test 2: 82077AA Dual Floppy Controller (1.44 MB Multi-Sector DMA2 + PIO + Format)
// -----------------------------------------------------------------------------
void test_fdc_82077aa(TestBench& sim) {
    std::printf("[Test 2] 82077AA Dual FDC (1.44M DMA2 Read/Write/Format + PIO)...\n");

    // Mount 1.44 MB Drive A and 720 KB Drive B.
    sim.mount_fdd(0, 1474560, false);
    sim.mount_fdd(1, 737280, false);

    // Release reset via DOR = 0x1C (Motor A + DMA_EN + nRESET) -> drain 4 polling IRQs.
    sim.isa_outb(0x3F2, 0x1C);
    sim.tick_pci(2);
    check_eq("FDC reset asserts IRQ6", (sim.dut.isa_irq >> 6) & 1, 1);
    for (int d = 0; d < 4; d++) {
        sim.fdc_send_cmd({0x08}); // SENSE INTERRUPT STATUS
        auto r = sim.fdc_read_result(2);
        check_eq("FDC reset SIS ST0", r[0], static_cast<uint32_t>(0xC0 | d));
    }
    check_eq("FDC IRQ6 cleared after 4 SIS", (sim.dut.isa_irq >> 6) & 1, 0);

    // Award 4.51PG reset pattern: pulse DOR reset, issue only ONE SIS (0x08 -> 0xC0),
    // then immediately issue SPECIFY (0x03); verify unserviced reset-polling slots
    // cancel cleanly so subsequent RECALIBRATE generates a fresh 0->1 IRQ6 edge.
    sim.isa_outb(0x3F2, 0x08);
    sim.tick_pci(2);
    sim.isa_outb(0x3F2, 0x1C);
    sim.tick_pci(2);
    check_eq("FDC Award DOR reset asserts IRQ6", (sim.dut.isa_irq >> 6) & 1, 1);
    sim.fdc_send_cmd({0x08});
    check_eq("FDC Award single SIS ST0 == 0xC0", sim.fdc_read_result(2)[0], 0xC0);
    sim.fdc_send_cmd({0x03, 0xDF, 0x02});
    sim.tick_pci(2);
    check_eq("FDC IRQ6 deasserts on non-SIS command after 1x SIS", (sim.dut.isa_irq >> 6) & 1, 0);

    // VERSION -> 0x90, CONFIGURE, LOCK, DUMPREG.
    sim.fdc_send_cmd({0x10});
    check_eq("FDC VERSION == 0x90", sim.fdc_read_result(1)[0], 0x90);

    sim.fdc_send_cmd({0x13, 0x00, 0x47, 0x00}); // CONFIGURE: EIS=1, FIFO=on
    sim.fdc_send_cmd({0x94});                   // LOCK
    check_eq("FDC LOCK result", sim.fdc_read_result(1)[0], 0x10);
    sim.fdc_send_cmd({0x0E});                   // DUMPREG (10 bytes)
    auto dump = sim.fdc_read_result(10);
    check_eq("FDC DUMPREG cfg", dump[8], 0x47);
    check_eq("FDC DUMPREG lock bit", dump[7] & 0x80, 0x80);

    // SPECIFY DMA mode (ND=0), RECALIBRATE, SEEK C=1, SENSE DRIVE STATUS, READ ID.
    sim.fdc_send_cmd({0x03, 0xDF, 0x02}); // ND=0 (DMA mode)
    sim.fdc_send_cmd({0x07, 0x00});       // RECALIBRATE A:
    sim.tick_pci(2);
    check_eq("FDC RECAL IRQ6", (sim.dut.isa_irq >> 6) & 1, 1);
    sim.fdc_send_cmd({0x08});
    auto sis_rec = sim.fdc_read_result(2);
    check_eq("FDC RECAL ST0", sis_rec[0], 0x20);
    check_eq("FDC RECAL PCN", sis_rec[1], 0x00);

    sim.fdc_send_cmd({0x0F, 0x00, 0x01}); // SEEK A: C=1
    sim.fdc_send_cmd({0x08});
    auto sis_seek = sim.fdc_read_result(2);
    check_eq("FDC SEEK ST0", sis_seek[0], 0x20);
    check_eq("FDC SEEK PCN", sis_seek[1], 0x01);

    sim.fdc_send_cmd({0x04, 0x00}); // SENSE DRIVE STATUS
    check_eq("FDC SDS track0=0", sim.fdc_read_result(1)[0] & 0x10, 0x00);

    sim.fdc_send_cmd({0x4A, 0x00}); // READ ID (MFM)
    auto rid = sim.fdc_read_result(7);
    check_eq("FDC READ ID ST0", rid[0], 0x00);
    check_eq("FDC READ ID C", rid[3], 0x01);

    // Multi-sector READ DATA (MT=1, MFM=1, cmd=0xE6): 2 sectors across head boundary
    // (C=1, H=0, R=18) -> LBA 53, then (C=1, H=1, R=1) -> LBA 54!
    sim.fdc_send_cmd({0xE6, 0x00, 0x01, 0x00, 0x12, 0x02, 0x12, 0x1B, 0xFF});
    std::vector<uint8_t> rd_buf;
    rd_buf.reserve(1024);
    for (int i = 0; i < 1024; i++) {
        int guard = 0;
        while (((sim.dut.isa_drq >> 2) & 1) == 0) {
            sim.tick_clk();
            if (++guard > 20000) {
                check_true("FDC DMA2 READ DRQ timeout", false);
                return;
            }
        }
        rd_buf.push_back(sim.dma_read_byte(2, i == 1023));
    }
    sim.tick_pci(2);
    check_eq("FDC multi-sector READ IRQ6", (sim.dut.isa_irq >> 6) & 1, 1);
    auto rres = sim.fdc_read_result(7);
    check_eq("FDC READ ST0 normal", rres[0] & 0xC0, 0x00);
    check_eq("FDC READ end H=1", rres[4], 1);
    check_eq("FDC READ end R=2", rres[5], 2);

    bool rd_match = true;
    for (int i = 0; i < 512; i++) {
        if (rd_buf[i] != sim.fdd_img[0][53 * 512 + i]) rd_match = false;
        if (rd_buf[512 + i] != sim.fdd_img[0][54 * 512 + i]) rd_match = false;
    }
    check_true("FDC 1.44M multi-sector DMA2 READ matches LBAs 53 & 54 (1024B)", rd_match);

    // Multi-sector WRITE DATA (MFM=1, cmd=0xC5): 2 sectors at (C=0, H=0, R=1..2) -> LBAs 0 & 1.
    std::vector<uint8_t> wr_pat(1024);
    for (int i = 0; i < 1024; i++) wr_pat[i] = static_cast<uint8_t>((i * 7 + 0xA1) & 0xFF);

    sim.fdc_send_cmd({0xC5, 0x00, 0x00, 0x00, 0x01, 0x02, 0x12, 0x1B, 0xFF});
    for (int i = 0; i < 1024; i++) {
        int guard = 0;
        while (((sim.dut.isa_drq >> 2) & 1) == 0) {
            sim.tick_clk();
            if (++guard > 20000) {
                check_true("FDC DMA2 WRITE DRQ timeout", false);
                return;
            }
        }
        sim.dma_write_byte(2, wr_pat[i], i == 1023);
    }
    // Wait for HPS write flush & result phase.
    check_true("FDC WRITE result ready", sim.fdc_wait_rqm(true, 50000));
    check_eq("FDC multi-sector WRITE IRQ6", (sim.dut.isa_irq >> 6) & 1, 1);
    auto wres = sim.fdc_read_result(7);
    check_eq("FDC WRITE ST0 normal", wres[0] & 0xC0, 0x00);

    bool wr_match = true;
    for (int i = 0; i < 1024; i++) {
        if (sim.fdd_img[0][i] != wr_pat[i]) wr_match = false;
    }
    check_true("FDC 1.44M multi-sector DMA2 WRITE committed to LBAs 0 & 1 (1024B)", wr_match);

    // Non-DMA PIO READ DATA of LBA 0 (verify PIO mode reads back written pattern).
    sim.fdc_send_cmd({0x03, 0xDF, 0x03}); // SPECIFY ND=1 (PIO mode)
    sim.fdc_send_cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1B, 0xFF});
    bool pio_match = true;
    for (int i = 0; i < 512; i++) {
        check_true("FDC PIO RQM", sim.fdc_wait_rqm(true, 50000));
        uint8_t b = sim.isa_inb(0x3F5);
        if (b != wr_pat[i]) pio_match = false;
    }
    auto pres = sim.fdc_read_result(7);
    check_eq("FDC PIO ST0 normal", pres[0] & 0xC0, 0x00);
    check_true("FDC non-DMA PIO READ matches written LBA 0 (512B)", pio_match);

    // FORMAT A TRACK (2 sectors with fill byte 0xF6) over DMA2 on Drive B (720 KB, SPT=9).
    sim.fdc_send_cmd({0x03, 0xDF, 0x02}); // Back to DMA mode
    sim.fdc_send_cmd({0x4D, 0x01, 0x02, 0x02, 0x50, 0xF6}); // Drive B, N=2, SC=2, fill=0xF6
    uint8_t fmt_ids[8] = {0, 0, 1, 2,  0, 0, 2, 2};
    for (int i = 0; i < 8; i++) {
        int guard = 0;
        while (((sim.dut.isa_drq >> 2) & 1) == 0) {
            sim.tick_clk();
            if (++guard > 20000) {
                check_true("FDC FORMAT DRQ timeout", false);
                return;
            }
        }
        sim.dma_write_byte(2, fmt_ids[i], i == 7);
    }
    check_true("FDC FORMAT result ready", sim.fdc_wait_rqm(true, 50000));
    auto fres = sim.fdc_read_result(7);
    check_eq("FDC FORMAT ST0 normal", fres[0] & 0xC0, 0x00);
    bool fmt_ok = true;
    for (int i = 0; i < 1024; i++) {
        if (sim.fdd_img[1][i] != 0xF6) fmt_ok = false;
    }
    check_true("FDC FORMAT A TRACK filled 2 sectors on Drive B with 0xF6", fmt_ok);

    // Mount read-only 2.88 MB disk on Drive B -> verify WRITE DATA aborts with ST1.NW (0x02).
    sim.mount_fdd(1, 2949120, true);
    sim.fdc_send_cmd({0xC5, 0x01, 0x00, 0x00, 0x01, 0x02, 0x24, 0x1B, 0xFF});
    auto rores = sim.fdc_read_result(7);
    check_eq("FDC RO WRITE ST0 abnormal", rores[0] & 0xC0, 0x40);
    check_eq("FDC RO WRITE ST1 NW=1", rores[1] & 0x02, 0x02);
}

// -----------------------------------------------------------------------------
// Test 3: 16550A UARTs (FIFO Threshold IRQs, Timeout, Loopback, 4 Mbps uart_speed)
// -----------------------------------------------------------------------------
void test_uart_16550a(TestBench& sim) {
    std::printf("[Test 3] Dual 16550A UARTs (FIFO Triggers, Loopback, 4 Mbps Scaling)...\n");

    // Configure COM1 (0x3F8, IRQ4): DL=1 (115200 baud), 8N1, FIFO enable trigger=4, Loopback+OUT2.
    sim.isa_outb(0x3FB, 0x83); // LCR: DLAB=1, 8N1
    sim.isa_outb(0x3F8, 0x01); // DLL=1
    sim.isa_outb(0x3F9, 0x00); // DLM=0
    sim.isa_outb(0x3FB, 0x03); // LCR: DLAB=0, 8N1
    sim.isa_outb(0x3FA, 0x47); // FCR: enable + clr RX/TX + trigger=4
    sim.isa_outb(0x3FC, 0x1B); // MCR: LOOP=1, OUT2=1, RTS=1, DTR=1
    sim.isa_outb(0x3F9, 0x01); // IER: ERBFI (RX data avail)

    // Verify modem loopback pins (RTS->CTS, DTR->DSR, OUT1->RI, OUT2->DCD).
    uint8_t msr = sim.isa_inb(0x3FE);
    check_eq("COM1 loopback MSR[7:4] == 0xB (DCD|DSR|CTS)", msr & 0xF0, 0xB0);

    // Send 3 bytes (< trigger 4): wait for TX+RX serialization, verify IRQ4 still 0.
    const uint8_t seq[4] = {0x11, 0x22, 0x33, 0x44};
    for (int i = 0; i < 3; i++) sim.isa_outb(0x3F8, seq[i]);
    // At 115200 baud on 40 MHz pci_ce, 1 byte (10 bits) ~= 3472 pci_ce cycles; 3 bytes ~= 10417.
    sim.tick_pci(13000);
    check_eq("COM1 LSR DR=1 after 3 bytes", sim.isa_inb(0x3FD) & 0x01, 1);
    check_eq("COM1 IRQ4 still 0 below trigger 4", (sim.dut.isa_irq >> 4) & 1, 0);

    // Send 4th byte -> reaches trigger 4 -> IRQ4 must assert and IIR == 0xC4!
    sim.isa_outb(0x3F8, seq[3]);
    sim.tick_pci(5000);
    check_eq("COM1 IRQ4 asserts at FIFO trigger 4", (sim.dut.isa_irq >> 4) & 1, 1);
    check_eq("COM1 IIR == 0xC4 (FIFO+RDA)", sim.isa_inb(0x3FA), 0xC4);

    for (int i = 0; i < 4; i++) {
        check_eq("COM1 loopback RX byte", sim.isa_inb(0x3F8), seq[i]);
    }
    check_eq("COM1 IRQ4 clears after draining FIFO", (sim.dut.isa_irq >> 4) & 1, 0);

    // Test character timeout IRQ (trigger=8, send 2 bytes, wait > 4 char times).
    sim.isa_outb(0x3FA, 0x87); // Trigger=8
    sim.isa_outb(0x3F8, 0xAB);
    sim.isa_outb(0x3F8, 0xCD);
    sim.tick_pci(30000); // > 2 + 4 char times
    check_eq("COM1 timeout IRQ4 asserts", (sim.dut.isa_irq >> 4) & 1, 1);
    check_eq("COM1 IIR == 0xCC (Char Timeout)", sim.isa_inb(0x3FA), 0xCC);
    check_eq("COM1 timeout byte 0", sim.isa_inb(0x3F8), 0xAB);
    check_eq("COM1 timeout byte 1", sim.isa_inb(0x3F8), 0xCD);
    check_eq("COM1 timeout IRQ4 clears", (sim.dut.isa_irq >> 4) & 1, 0);

    // Test HPS uart_speed auto-scaling at 4,000,000 bps (4 Mbps = 10 pci_ce ticks/bit)!
    sim.isa_outb(0x3FC, 0x0B); // Disable loopback (external TX/RX active)
    sim.isa_outb(0x3F9, 0x00); // Disable IRQs
    sim.dut.uart_speed = 4000000;
    sim.com1_rx_bytes.clear();
    sim.com1_bit_ticks = 10;
    sim.com1_mon_en    = true;
    sim.tick_pci(20);

    sim.isa_outb(0x3F8, 0x5A);
    sim.isa_outb(0x3F8, 0xC3);
    sim.tick_pci(300); // 2 bytes at 4 Mbps = ~200 pci_ce cycles!
    sim.com1_mon_en = false;
    check_eq("COM1 4 Mbps TX byte count", static_cast<uint32_t>(sim.com1_rx_bytes.size()), 2);
    if (sim.com1_rx_bytes.size() == 2) {
        check_eq("COM1 4 Mbps TX byte 0", sim.com1_rx_bytes[0], 0x5A);
        check_eq("COM1 4 Mbps TX byte 1", sim.com1_rx_bytes[1], 0xC3);
    }
    sim.dut.uart_speed = 0;
}

// -----------------------------------------------------------------------------
// Test 4: LPT1 IEEE-1284 (SPP/EPP/ECP 16B FIFO + DMA3 + IRQ7) & Covox/DSS DAC
// -----------------------------------------------------------------------------
void test_lpt1_ecp_covox(TestBench& sim) {
    std::printf("[Test 4] LPT1 IEEE-1284 (ECP 16B FIFO, DMA3, EPP) & Covox/DSS PCM...\n");

    // Covox Speech Thing PCM output on aux_pcm_l / aux_pcm_r.
    sim.isa_outb(0x378, 0xFF);
    sim.tick_pci(2);
    check_eq("Covox 0xFF aux_pcm_l (+16256)", static_cast<uint32_t>(static_cast<int16_t>(sim.dut.aux_pcm_l)), 16256);
    check_eq("Covox 0xFF aux_pcm_r (+16256)", static_cast<uint32_t>(static_cast<int16_t>(sim.dut.aux_pcm_r)), 16256);

    sim.isa_outb(0x378, 0x80);
    sim.tick_pci(2);
    check_eq("Covox 0x80 aux_pcm_l (0)", static_cast<uint32_t>(static_cast<int16_t>(sim.dut.aux_pcm_l)), 0);

    sim.isa_outb(0x378, 0x00);
    sim.tick_pci(2);
    check_eq("Covox 0x00 aux_pcm_l (-16384)", static_cast<uint32_t>(static_cast<uint16_t>(sim.dut.aux_pcm_l)),
             static_cast<uint32_t>(static_cast<uint16_t>(-16384)));

#if defined(USE_MLAB) && USE_MLAB
    // Under USE_MLAB=1, standard SPP 0x378..0x37A + Covox stay active while ECP/EPP FIFOs are trimmed.
    sim.isa_outb(0x378, 0x5A);
    sim.isa_outb(0x37A, 0x0C);
    check_eq("LPT1 SPP DATA 0x378 readback", sim.isa_inb(0x378), 0x5A);
    check_eq("LPT1 SPP STATUS 0x379 ready", sim.isa_inb(0x379) & 0xF8, 0xD8);
    check_eq("LPT1 DRQ3 idle under USE_MLAB=1", (sim.dut.isa_drq >> 3) & 1, 0);
#else
    // EPP address & data register read/write.
    sim.isa_outb(0x37B, 0x42);
    sim.isa_outb(0x37C, 0x99);
    check_eq("LPT1 EPP_ADDR", sim.isa_inb(0x37B), 0x42);
    check_eq("LPT1 EPP_DATA0", sim.isa_inb(0x37C), 0x99);

    // ECP Config Mode (111): verify CNFG_A == 0x10.
    sim.isa_outb(0x77A, 0xF4); // Mode 111, nErr=1, Svc=1
    check_eq("LPT1 ECP CNFG_A", sim.isa_inb(0x778), 0x10);

    // ECP FIFO Test Mode (110): write 16 bytes, check FIFO_FULL, trigger IRQ7, read 16 bytes, check FIFO_EMPTY.
    sim.isa_outb(0x77A, 0x14); // SPP reset FIFO
    sim.isa_outb(0x77A, 0xD4); // Mode 110 (Test), nErr=1, Svc=1
    check_eq("LPT1 ECP FIFO initially empty", sim.isa_inb(0x77A) & 0x03, 0x01);

    for (int i = 0; i < 16; i++) {
        sim.isa_outb(0x778, static_cast<uint8_t>(0x30 + i));
    }
    check_eq("LPT1 ECP FIFO full after 16 writes", sim.isa_inb(0x77A) & 0x03, 0x02);

    // Enable ECP Service Interrupt (clear ECR[2]): count=16 >= 8 -> IRQ7 must assert!
    sim.isa_outb(0x77A, 0xD0);
    sim.tick_pci(1);
    check_eq("LPT1 ECP service IRQ7 asserts", (sim.dut.isa_irq >> 7) & 1, 1);

    bool fifo_ok = true;
    for (int i = 0; i < 16; i++) {
        if (sim.isa_inb(0x778) != static_cast<uint8_t>(0x30 + i)) fifo_ok = false;
    }
    check_true("LPT1 ECP 16-byte FIFO readback order exact", fifo_ok);
    check_eq("LPT1 ECP FIFO empty after 16 reads", sim.isa_inb(0x77A) & 0x03, 0x01);

    // ECP DMA3 forward push (mode 011, DMA_EN=1).
    sim.isa_outb(0x77A, 0x7C); // Mode 011, nErr=1, DMA_EN=1, Svc=1
    sim.tick_pci(1);
    check_eq("LPT1 ECP asserts DRQ3", (sim.dut.isa_drq >> 3) & 1, 1);
    sim.dma_write_byte(3, 0xEE, false);
    check_eq("LPT1 ECP FIFO non-empty after DMA3 write", sim.isa_inb(0x77A) & 0x01, 0x00);
    sim.isa_outb(0x77A, 0x14); // Return to SPP

    // Disney Sound Source: push sample 0xC0 via SLCTIN (CTRL[3]) rising edge and tick 7 kHz (~5714 pci_ce).
    sim.isa_outb(0x378, 0xC0);
    sim.isa_outb(0x37A, 0x04); // SLCTIN=0
    sim.isa_outb(0x37A, 0x0C); // SLCTIN=1 rising edge -> pushes 0xC0 into DSS FIFO
    sim.tick_pci(6000);
    check_eq("LPT1 DSS 7kHz playback 0xC0 (+8192)", static_cast<uint32_t>(static_cast<int16_t>(sim.dut.aux_pcm_l)), 8192);
#endif
}

// -----------------------------------------------------------------------------
// Test 5: 8042 PS/2 KBC (Set-2 -> Set-1) & ImPS/2 IntelliMouse Wheel Knock/Packets
// -----------------------------------------------------------------------------
void test_kbc_8042_imps2(TestBench& sim) {
    std::printf("[Test 5] 8042 PS/2 KBC (Set-2->Set-1) & ImPS/2 200-100-80 Wheel Mouse...\n");

    // 8042 Self-Test (0xAA -> 0x55) & SYS flag set.
    sim.isa_outb(0x64, 0xAA);
    check_true("8042 0xAA OBF ready", sim.kbc_wait_obf());
    check_eq("8042 0xAA self-test == 0x55", sim.isa_inb(0x60), 0x55);
    check_eq("8042 STATUS SYS flag set", sim.isa_inb(0x64) & 0x04, 0x04);

    // Enable KBD_INT + AUX_INT + XLAT (CCB = 0x47).
    sim.isa_outb(0x64, 0x60);
    sim.isa_outb(0x60, 0x47);
    sim.isa_outb(0x64, 0x20);
    check_true("8042 0x20 CCB ready", sim.kbc_wait_obf());
    check_eq("8042 CCB readback == 0x47", sim.isa_inb(0x60), 0x47);

    // Test 0xD2/0xD3 echo inject with IRQ1 & IRQ12.
    sim.isa_outb(0x64, 0xD2);
    sim.isa_outb(0x60, 0x77);
    check_true("8042 0xD2 KBD echo ready", sim.kbc_wait_obf());
    check_eq("8042 0xD2 asserts IRQ1", (sim.dut.isa_irq >> 1) & 1, 1);
    check_eq("8042 0xD2 data", sim.isa_inb(0x60), 0x77);

    sim.isa_outb(0x64, 0xD3);
    sim.isa_outb(0x60, 0x88);
    check_true("8042 0xD3 AUX echo ready", sim.kbc_wait_obf());
    check_eq("8042 0xD3 asserts IRQ12", (sim.dut.isa_irq >> 12) & 1, 1);
    check_eq("8042 0xD3 AUXB=1", (sim.isa_inb(0x64) >> 5) & 1, 1);
    check_eq("8042 0xD3 data", sim.isa_inb(0x60), 0x88);

    // Test Set-2 -> Set-1 Keyboard scancodes: 'A' (0x1C -> 0x1E make, 0x9E break)
    // and extended Up Arrow (E0 75 -> E0 48 make, E0 C8 break).
    sim.send_ps2_key(0x1C, true, false);
    check_true("KBD 'A' make ready", sim.kbc_wait_obf());
    check_eq("KBD 'A' make IRQ1", (sim.dut.isa_irq >> 1) & 1, 1);
    check_eq("KBD 'A' Set-1 make == 0x1E", sim.isa_inb(0x60), 0x1E);

    sim.send_ps2_key(0x1C, false, false);
    check_true("KBD 'A' break ready", sim.kbc_wait_obf());
    check_eq("KBD 'A' Set-1 break == 0x9E", sim.isa_inb(0x60), 0x9E);

    // Chained INT 09h regression: extended Up Arrow make (E0 48) and break (E0 C8).
    // After first IN AL,0x60 returns 0xE0, OBF and IRQ1 must remain 0 across 500 pci_ce
    // ticks while a second chained IN AL,0x60 still returns 0xE0, then byte 2 asserts cleanly.
    auto check_ext_up_chained = [&](bool pressed, uint8_t exp_b1, const char* tag) {
        sim.send_ps2_key(0x75, pressed, true);
        check_true(tag, sim.kbc_wait_obf());
        check_eq("KBD Up ext b0 IRQ1", (sim.dut.isa_irq >> 1) & 1, 1);
        check_eq("KBD Up ext b0 == 0xE0", sim.isa_inb(0x60), 0xE0);

        bool hold_clean = true;
        uint8_t chained_b0 = 0x00;
        // Authentic BIOS INT 09h sequence after chained TSR IN AL,0x60:
        // OUT 0x64, 0xAD (Disable KBD) -> IN AL, 0x60 -> OUT 0x64, 0xAE (Enable KBD).
        sim.isa_outb(0x64, 0xAD);
        for (int t = 0; t < 500; t++) {
            if ((sim.isa_inb(0x64) & 0x01) != 0 || ((sim.dut.isa_irq >> 1) & 1) != 0) {
                hold_clean = false;
            }
            if (t == 80) {
                chained_b0 = sim.isa_inb(0x60);
                sim.isa_outb(0x64, 0xAE);
            }
        }
        check_true("KBD Up ext OBF & IRQ1 stay 0 across 500 pci_ce holdoff", hold_clean);
        check_eq("KBD Up ext chained 2nd IN 0x60 still returns 0xE0", chained_b0, 0xE0);

        check_true("KBD Up ext b1 ready after holdoff", sim.kbc_wait_obf());
        check_eq("KBD Up ext b1 IRQ1", (sim.dut.isa_irq >> 1) & 1, 1);
        check_eq("KBD Up ext b1 scancode", sim.isa_inb(0x60), exp_b1);
    };

    check_ext_up_chained(true,  0x48, "KBD Up make ext b0 ready");
    check_ext_up_chained(false, 0xC8, "KBD Up break ext b0 ready");

    // Host 8042 command clears OBF holdoff immediately (no 24000-tick wait).
    sim.isa_outb(0x64, 0x20);
    check_true("8042 0x20 immediate reply after holdoff", sim.kbc_wait_obf(32));
    check_eq("8042 0x20 CCB == 0x47", sim.isa_inb(0x60), 0x47);

    // Test Keyboard 0xF2 Read ID with XLAT=1 (0xFA, 0xAB, 0x41) and raw Set-2 with XLAT=0.
    sim.isa_outb(0x60, 0xF2);
    check_true("KBD F2 ACK", sim.kbc_wait_obf());
    check_eq("KBD F2 b0=0xFA", sim.isa_inb(0x60), 0xFA);
    check_true("KBD F2 b1", sim.kbc_wait_obf());
    check_eq("KBD F2 b1=0xAB", sim.isa_inb(0x60), 0xAB);
    check_true("KBD F2 b2", sim.kbc_wait_obf());
    check_eq("KBD F2 b2=0x41 (XLAT=1)", sim.isa_inb(0x60), 0x41);

    sim.isa_outb(0x64, 0x60);
    sim.isa_outb(0x60, 0x07); // XLAT=0
    sim.send_ps2_key(0x1C, false, false); // Raw Set-2 'A' break -> 0xF0, 0x1C
    check_true("KBD raw Set-2 break b0", sim.kbc_wait_obf());
    check_eq("KBD raw Set-2 break b0=0xF0", sim.isa_inb(0x60), 0xF0);
    check_true("KBD raw Set-2 break b1", sim.kbc_wait_obf());
    check_eq("KBD raw Set-2 break b1=0x1C", sim.isa_inb(0x60), 0x1C);
    sim.isa_outb(0x64, 0x60);
    sim.isa_outb(0x60, 0x47); // Restore XLAT=1

    // PS/2 Mouse Reset (0xFF -> 0xFA, 0xAA, 0x00) and initial ID (0xF2 -> 0xFA, 0x00).
    sim.kbc_aux_write(0xFF);
    check_true("Mouse reset ACK", sim.kbc_wait_obf());
    check_eq("Mouse reset b0=0xFA", sim.isa_inb(0x60), 0xFA);
    check_true("Mouse reset BAT", sim.kbc_wait_obf());
    check_eq("Mouse reset b1=0xAA", sim.isa_inb(0x60), 0xAA);
    check_true("Mouse reset ID", sim.kbc_wait_obf());
    check_eq("Mouse reset b2=0x00", sim.isa_inb(0x60), 0x00);

    sim.kbc_aux_write(0xF2);
    check_true("Mouse ID ACK", sim.kbc_wait_obf());
    check_eq("Mouse ID b0=0xFA", sim.isa_inb(0x60), 0xFA);
    check_true("Mouse ID val", sim.kbc_wait_obf());
    check_eq("Mouse initial ID == 0x00", sim.isa_inb(0x60), 0x00);

    // Microsoft IntelliMouse knock sequence: 0xF3 200 -> 0xF3 100 -> 0xF3 80!
    const uint8_t knock_imps2[3] = {200, 100, 80};
    for (uint8_t rate : knock_imps2) {
        sim.kbc_aux_write(0xF3);
        check_true("ImPS/2 0xF3 ACK", sim.kbc_wait_obf());
        check_eq("ImPS/2 0xF3 ACK val", sim.isa_inb(0x60), 0xFA);
        sim.kbc_aux_write(rate);
        check_true("ImPS/2 rate ACK", sim.kbc_wait_obf());
        check_eq("ImPS/2 rate ACK val", sim.isa_inb(0x60), 0xFA);
    }

    // Read ID -> MUST now return 0x03 (ImPS/2 Scroll Wheel)!
    sim.kbc_aux_write(0xF2);
    check_true("ImPS/2 ID ACK", sim.kbc_wait_obf());
    check_eq("ImPS/2 ID ACK val", sim.isa_inb(0x60), 0xFA);
    check_true("ImPS/2 ID byte", sim.kbc_wait_obf());
    check_eq("ImPS/2 Mouse ID == 0x03", sim.isa_inb(0x60), 0x03);

    // Enable data reporting (0xF4) and inject a mouse + wheel movement (dz = -1 = 0xFF).
    sim.kbc_aux_write(0xF4);
    check_true("ImPS/2 0xF4 ACK", sim.kbc_wait_obf());
    check_eq("ImPS/2 0xF4 ACK val", sim.isa_inb(0x60), 0xFA);

    sim.send_ps2_mouse(0x09, 12, -5, -1); // Left btn, dx=+12, dy=-5, dz=-1
    uint8_t pkt[4] = {0, 0, 0, 0};
    for (int i = 0; i < 4; i++) {
        check_true("ImPS/2 4-byte pkt OBF", sim.kbc_wait_obf());
        check_eq("ImPS/2 pkt AUXB=1", (sim.isa_inb(0x64) >> 5) & 1, 1);
        check_eq("ImPS/2 pkt IRQ12", (sim.dut.isa_irq >> 12) & 1, 1);
        pkt[i] = sim.isa_inb(0x60);
    }
    check_eq("ImPS/2 pkt[0] flags", pkt[0], 0x09);
    check_eq("ImPS/2 pkt[1] dx", pkt[1], 12);
    check_eq("ImPS/2 pkt[2] dy", pkt[2], static_cast<uint8_t>(-5));
    check_eq("ImPS/2 pkt[3] dz (wheel=-1)", pkt[3], 0xFF);

    // Second knock: 200 -> 200 -> 80 -> Explorer 5-button ID == 0x04!
    const uint8_t knock_exp[3] = {200, 200, 80};
    for (uint8_t rate : knock_exp) {
        sim.kbc_aux_write(0xF3);
        check_true("ImExPS/2 0xF3 ACK", sim.kbc_wait_obf());
        (void)sim.isa_inb(0x60);
        sim.kbc_aux_write(rate);
        check_true("ImExPS/2 rate ACK", sim.kbc_wait_obf());
        (void)sim.isa_inb(0x60);
    }
    sim.kbc_aux_write(0xF2);
    check_true("ImExPS/2 ID ACK", sim.kbc_wait_obf());
    (void)sim.isa_inb(0x60);
    check_true("ImExPS/2 ID byte", sim.kbc_wait_obf());
    check_eq("ImExPS/2 Explorer ID == 0x04", sim.isa_inb(0x60), 0x04);

    // Send Explorer 4-byte packet with 4th button (bit 0 of ext_btns) & wheel=+2.
    sim.send_ps2_mouse(0x08, 3, 4, 2, 0x01);
    for (int i = 0; i < 4; i++) {
        check_true("ImExPS/2 pkt OBF", sim.kbc_wait_obf());
        pkt[i] = sim.isa_inb(0x60);
    }
    check_eq("ImExPS/2 pkt[3] btn4|wheel(+2)", pkt[3], 0x12);
}

// -----------------------------------------------------------------------------
// Test 6: Intelligent MPU-401 + 31,250-baud MIDI + MFBEN + Gameport + LM78
// -----------------------------------------------------------------------------
void test_mpu401_game_lm78(TestBench& sim) {
    std::printf("[Test 6] Intelligent MPU-401, 31250b MIDI, MFBEN, Gameport, LM78...\n");

    auto mpu_read_irq9 = [&](const char* label, int max_ticks = 200000) -> uint8_t {
        for (int i = 0; i < max_ticks; i++) {
            if ((sim.isa_inb(0x331) & 0x80) == 0) {
                check_eq(label, (sim.dut.isa_irq >> 9) & 1, 1);
                return sim.isa_inb(0x330);
            }
            sim.tick_pci(10);
        }
        check_true(label, false);
        return 0xFF;
    };

    // 1. MPU-401 Reset (0xFF -> 0xFE) & Read Version (0xAC -> 0xFE, 0x15).
    sim.isa_outb(0x331, 0xFF);
    check_eq("MPU RESET ACK", mpu_read_irq9("MPU RESET IRQ9"), 0xFE);

    sim.isa_outb(0x331, 0xAC);
    check_eq("MPU VER ACK", mpu_read_irq9("MPU VER ACK IRQ9"), 0xFE);
    check_eq("MPU VER == 0x15", mpu_read_irq9("MPU VER DATA IRQ9"), 0x15);

    // 2. Configure Intelligent mode: 192 PPQN (0xC8), 250 BPM (0xE0 250), Conductor On (0x8F), Track 0 Active (0xEC 0x01).
    sim.isa_outb(0x331, 0xC8);
    check_eq("MPU 192PPQN ACK", mpu_read_irq9("MPU 192PPQN IRQ9"), 0xFE);

    sim.isa_outb(0x331, 0xE0);
    check_eq("MPU TEMPO ACK", mpu_read_irq9("MPU TEMPO IRQ9"), 0xFE);
    sim.isa_outb(0x330, 250); // 250 BPM * 192 PPQN / 60 = 800 ticks/sec (1.25 ms/tick)

    sim.isa_outb(0x331, 0x8F); // Conductor ON
    check_eq("MPU COND ON ACK", mpu_read_irq9("MPU COND ON IRQ9"), 0xFE);

    sim.isa_outb(0x331, 0xEC); // Active tracks mask
    check_eq("MPU TRK MASK ACK", mpu_read_irq9("MPU TRK MASK IRQ9"), 0xFE);
    sim.isa_outb(0x330, 0x01); // Track 0 active

    // Start Play (0x0A): expects ACK 0xFE, then Conductor 0xF9, then Track 0 0xF0!
    sim.midi_rx_bytes.clear();
    sim.isa_outb(0x331, 0x0A);
    check_eq("MPU START ACK", mpu_read_irq9("MPU START IRQ9"), 0xFE);
    check_eq("MPU Conductor Req 0xF9", mpu_read_irq9("MPU COND 0xF9 IRQ9"), 0xF9);
    // Feed Conductor timing=2, cmd=0x00 (NOP).
    sim.isa_outb(0x330, 0x02);
    sim.isa_outb(0x330, 0x00);

    // Track 0 request 0xF0 -> feed timing=1, MIDI Note On (0x90, 0x3C, 0x7F)!
    check_eq("MPU Track 0 Req 0xF0", mpu_read_irq9("MPU TRK0 0xF0 IRQ9"), 0xF0);
    sim.isa_outb(0x330, 0x01); // 1 tempo tick delay before next request
    sim.isa_outb(0x330, 0x90); // Note On ch 0
    sim.isa_outb(0x330, 0x3C); // Middle C
    sim.isa_outb(0x330, 0x7F); // Velocity 127

    // Wait for tempo timer to fire next Track 0 request 0xF0 (1 tick = 50,000 pci_ce cycles)
    // and simultaneously verify 31,250-baud MIDI serial capture of {0x90, 0x3C, 0x7F}!
    check_eq("MPU Track 0 2nd Req 0xF0 after tempo tick", mpu_read_irq9("MPU TRK0 2nd IRQ9", 200000), 0xF0);
    // Respond with End-of-Track (0xFC) -> MPU must emit All-End (0xFC) + IRQ9!
    sim.isa_outb(0x330, 0x00);
    sim.isa_outb(0x330, 0xFC);
    check_eq("MPU All-End 0xFC", mpu_read_irq9("MPU ALL-END IRQ9"), 0xFC);

    // Allow final MIDI stop bit to finish (3 bytes * 12800 = 38400 pci_ce cycles; already elapsed >50k).
    sim.tick_pci(2000);
    check_eq("MPU 31250-baud MIDI TX byte count", static_cast<uint32_t>(sim.midi_rx_bytes.size()), 3);
    if (sim.midi_rx_bytes.size() == 3) {
        check_eq("MIDI TX[0] NoteOn 0x90", sim.midi_rx_bytes[0], 0x90);
        check_eq("MIDI TX[1] Pitch  0x3C", sim.midi_rx_bytes[1], 0x3C);
        check_eq("MIDI TX[2] Vel    0x7F", sim.midi_rx_bytes[2], 0x7F);
    }

    // 3. UART mode (0x3F -> 0xFE) + direct MIDI byte out.
    sim.midi_rx_bytes.clear();
    sim.isa_outb(0x331, 0x3F);
    check_eq("MPU UART mode ACK", mpu_read_irq9("MPU UART ACK IRQ9"), 0xFE);
    sim.isa_outb(0x330, 0xC0);
    sim.isa_outb(0x330, 0x05);
    sim.tick_pci(30000);
    check_eq("MPU UART 31250b TX count", static_cast<uint32_t>(sim.midi_rx_bytes.size()), 2);
    if (sim.midi_rx_bytes.size() == 2) {
        check_eq("MPU UART TX[0] 0xC0", sim.midi_rx_bytes[0], 0xC0);
        check_eq("MPU UART TX[1] 0x05", sim.midi_rx_bytes[1], 0x05);
    }
    sim.isa_outb(0x331, 0xFF);
    check_eq("MPU exit UART ACK", mpu_read_irq9("MPU exit UART IRQ9"), 0xFE);

    // 3b. Bidirectional 31,250-baud MIDI RX (UART mode & Intelligent-mode MT-32 SysEx).
    auto send_midi_rx_byte = [&](uint8_t b) {
        // 80 MHz clk_cpu / 40 MHz pci_ce -> 1280 pci_ce ticks per 31,250-baud bit.
        sim.dut.midi_rxd = 0; // Start bit
        sim.tick_pci(1280);
        for (int bit = 0; bit < 8; bit++) {
            sim.dut.midi_rxd = (b >> bit) & 1;
            sim.tick_pci(1280);
        }
        sim.dut.midi_rxd = 1; // Stop bit
        sim.tick_pci(1280);
    };

    // In Intelligent mode: unsolicited Active Sensing (0xFE) must NOT pollute 0x330 RX FIFO,
    // while Roland MT-32 SysEx (0xF0 0x41 0x10 0x16 0x12 0x7F 0xF7) MUST pass straight through!
    send_midi_rx_byte(0xFE);
    sim.tick_pci(200);
    check_eq("Intelligent mode filters unsolicited 0xFE Active Sensing", (sim.isa_inb(0x331) & 0x80) ? 1 : 0, 1);

    const uint8_t mt32_sysex[] = {0xF0, 0x41, 0x10, 0x16, 0x12, 0x7F, 0xF7};
    for (uint8_t b : mt32_sysex) send_midi_rx_byte(b);
    for (size_t i = 0; i < sizeof(mt32_sysex); i++) {
        check_eq("Intelligent mode MT-32 SysEx RX byte", mpu_read_irq9("MPU SYSEX RX IRQ9"), mt32_sysex[i]);
    }
    check_eq("MPU RX FIFO empty after SysEx drain", (sim.isa_inb(0x331) & 0x80) ? 1 : 0, 1);

    // In UART mode (0x3F): arbitrary incoming MIDI channel bytes arrive on 0x330 + IRQ9.
    sim.isa_outb(0x331, 0x3F);
    check_eq("MPU UART mode re-enter ACK", mpu_read_irq9("MPU UART RE-ACK IRQ9"), 0xFE);
    send_midi_rx_byte(0x90);
    send_midi_rx_byte(0x40);
    send_midi_rx_byte(0x64);
    check_eq("UART mode MIDI RX[0] == 0x90", mpu_read_irq9("MPU UART RX0"), 0x90);
    check_eq("UART mode MIDI RX[1] == 0x40", mpu_read_irq9("MPU UART RX1"), 0x40);
    check_eq("UART mode MIDI RX[2] == 0x64", mpu_read_irq9("MPU UART RX2"), 0x64);
    sim.isa_outb(0x331, 0xFF);
    check_eq("MPU exit UART after RX ACK", mpu_read_irq9("MPU exit UART2 IRQ9"), 0xFE);

    // 4. AWE32 MFBEN Hardware Loopback & IOCHK# (NMI) assertion.
    sim.dut.awe_mfben = 1;
    sim.tick_pci(1);
    bool iochk_n_on_wr = true;
    sim.isa_outb(0x330, 0x5A, nullptr, &iochk_n_on_wr);
    check_eq("MFBEN 0x330 write asserts iochk_n=0 immediately", iochk_n_on_wr ? 1 : 0, 0);
    check_eq("MFBEN iochk_n latched low until read", sim.dut.isa_iochk_n, 0);
    check_eq("MFBEN 0x330 feedback readback == 0x5A", sim.isa_inb(0x330), 0x5A);
    sim.tick_pci(1);
    check_eq("MFBEN iochk_n released after read", sim.dut.isa_iochk_n, 1);

    sim.isa_outb(0x331, 0xA3, nullptr, &iochk_n_on_wr);
    check_eq("MFBEN 0x331 write asserts iochk_n=0", iochk_n_on_wr ? 1 : 0, 0);
    check_eq("MFBEN 0x331 feedback readback == 0xA3", sim.isa_inb(0x331), 0xA3);
    sim.dut.awe_mfben = 0;
    sim.tick_pci(1);
    check_eq("MFBEN disabled -> iochk_n == 1", sim.dut.isa_iochk_n, 1);

    // 5. Dual Gameport (0x201): unplugged open-circuit timeout before controller activity,
    //    then 4 buttons + 4 microsecond RC analog/digital axes once connected.
    sim.dut.joy0   = 0;
    sim.dut.joy1   = 0;
    sim.dut.joy_a0 = 0;
    sim.dut.joy_a1 = 0;
    sim.tick_pci(2);
    sim.isa_outb(0x201, 0xFF);
    for (int us = 0; us < 1200; us++) sim.tick_pci(40);
    check_eq("Unplugged Gameport 0x201 keeps RC bits high (open circuit)", sim.isa_inb(0x201) & 0x0F, 0x0F);

    // joy0: btn0=1 (bit4), btn1=0 (bit5); joy1: btn0=0 (bit4), btn1=1 (bit5), D-pad Right (bit0) + Up (bit3)
    // joy_a0: X = -64 (u=64 -> 24+256=280 us), Y = +64 (u=192 -> 24+768=792 us)
    // joy_a1: 0 (digital fallback: X=Right -> 255 -> 1044 us, Y=Up -> 0 -> 24 us)
    sim.dut.joy0   = (1u << 4);
    sim.dut.joy1   = (1u << 5) | (1u << 0) | (1u << 3);
    sim.dut.joy_a0 = (static_cast<uint16_t>(static_cast<uint8_t>(64)) << 8) |
                     static_cast<uint8_t>(-64);
    sim.dut.joy_a1 = 0x0000;
    sim.tick_pci(2);

    // Buttons active-low: bit4=0 (pressed), bit5=1, bit6=1, bit7=0 (pressed) -> upper nibble 0x60.
    check_eq("Gameport 0x201 buttons", sim.isa_inb(0x201) & 0xF0, 0x60);

    // Trigger RC one-shots with write to 0x201 and measure microsecond pulse durations!
    sim.isa_outb(0x201, 0xFF);
    int axis_us[4] = {0, 0, 0, 0};
    for (int us = 0; us < 1200; us++) {
        uint8_t st = sim.isa_inb(0x201);
        for (int a = 0; a < 4; a++) {
            if (st & (1u << a)) axis_us[a] = us + 1;
        }
        // Advance 39 more pci_ce cycles (isa_inb consumed 1 pci_ce -> 40 total = 1.0 us).
        sim.tick_pci(39);
    }
    check_true("Gameport Joy1 Y (Up -> ~24 us)", axis_us[3] >= 22 && axis_us[3] <= 26);
    check_true("Gameport Joy0 X (-64 -> ~280 us)", axis_us[0] >= 278 && axis_us[0] <= 282);
    check_true("Gameport Joy0 Y (+64 -> ~792 us)", axis_us[1] >= 790 && axis_us[1] <= 794);
    check_true("Gameport Joy1 X (Right -> ~1044 us)", axis_us[2] >= 1042 && axis_us[2] <= 1046);

    // 5b. PnP Gameport 8-port range (0x200..0x207), relocation, and game_io_en disable.
    bool gp_all8_ok = true;
    for (uint16_t off = 0; off < 8; ++off) {
        bool gp_c = false;
        uint8_t gv = sim.isa_inb(static_cast<uint16_t>(0x200 + off), &gp_c);
        if (!gp_c || (gv & 0xF0) != 0x60) gp_all8_ok = false;
    }
    check_true("Gameport claims all 8 ports 0x200..0x207", gp_all8_ok);

    sim.dut.game_io_base = 0x41; // Relocate to 0x208..0x20F
    sim.tick_pci(1);
    bool gp_old_c = true, gp_new_c = false;
    (void)sim.isa_inb(0x201, &gp_old_c);
    uint8_t gp_reloc_v = sim.isa_inb(0x209, &gp_new_c);
    check_true("Relocated Gameport leaves 0x201 unclaimed", !gp_old_c);
    check_true("Relocated Gameport claims 0x209 with buttons 0x60", gp_new_c && (gp_reloc_v & 0xF0) == 0x60);

    sim.dut.game_io_en = 0;
    sim.tick_pci(1);
    bool gp_dis_c = true;
    (void)sim.isa_inb(0x209, &gp_dis_c);
    check_true("Disabled Gameport (game_io_en=0) leaves 0x209 unclaimed", !gp_dis_c);
    sim.dut.game_io_en   = 1;
    sim.dut.game_io_base = 0x40;
    sim.tick_pci(1);

    // 5c. MPU-401 IRQ 9 suppression when SB16 PnP/Mixer claims IRQ 9 (sb_claims_irq9=1).
    sim.isa_outb(0x331, 0xFF);
    bool mpu_rdy = false;
    for (int i = 0; i < 2000; ++i) {
        if ((sim.isa_inb(0x331) & 0x80) == 0) { mpu_rdy = true; break; }
        sim.tick_pci(2);
    }
    check_true("MPU RESET 0xFE queued", mpu_rdy);
    check_eq("MPU asserts IRQ9 when sb_claims_irq9==0", (sim.dut.isa_irq >> 9) & 1, 1);
    sim.dut.sb_claims_irq9 = 1;
    sim.tick_pci(1);
    check_eq("MPU IRQ9 gated off when sb_claims_irq9==1", (sim.dut.isa_irq >> 9) & 1, 0);
    sim.dut.sb_claims_irq9 = 0;
    sim.tick_pci(1);
    check_eq("MPU IRQ9 restored when sb_claims_irq9==0", (sim.dut.isa_irq >> 9) & 1, 1);
    check_eq("MPU 0x330 still drains 0xFE ACK cleanly", sim.isa_inb(0x330), 0xFE);
    sim.tick_pci(1);
    check_eq("MPU IRQ9 deasserted after 0xFE read", (sim.dut.isa_irq >> 9) & 1, 0);

#if defined(USE_MLAB) && USE_MLAB
    bool lm78_claimed = true;
    (void)sim.isa_inb(0x296, &lm78_claimed);
    check_true("USE_MLAB=1 stubs unused LM78 0x295/0x296 (unclaimed)", !lm78_claimed);
#else
    // 6. LM78 Hardware Monitor Stub (0x295/0x296).
    auto lm78_rd = [&](uint8_t reg) -> uint8_t {
        sim.isa_outb(0x295, reg);
        return sim.isa_inb(0x296);
    };
    check_eq("LM78 IN0 Vcore 2.80V (0xAF)", lm78_rd(0x20), 0xAF);
    check_eq("LM78 IN2 +3.3V (0xCE)", lm78_rd(0x22), 0xCE);
    check_eq("LM78 IN3 +5.0V (0xBA)", lm78_rd(0x23), 0xBA);
    check_eq("LM78 IN4 +12.0V (0xBC)", lm78_rd(0x24), 0xBC);
    check_eq("LM78 Temp 35C (0x23)", lm78_rd(0x27), 0x23);
    check_eq("LM78 Fan1 3000RPM (0xE1)", lm78_rd(0x28), 0xE1);
    check_eq("LM78 DevID (0x40)", lm78_rd(0x49), 0x40);
#endif
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    TestBench sim;
    sim.reset();

    test_w83977tf_pnp(sim);
    test_fdc_82077aa(sim);
    test_uart_16550a(sim);
    test_lpt1_ecp_covox(sim);
    test_kbc_8042_imps2(sim);
    test_mpu401_game_lm78(sim);

    std::printf("\n=== P1D Super I/O Testbench Summary: %d PASSED, %d FAILED ===\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
