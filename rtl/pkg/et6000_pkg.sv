// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Shared PCI/VRAM fastpath types, scanout formats, and raster-op helpers for
// Tseng Labs ET6000 (PCI 100C:3208) and MoSys MDRAM controller.
// Reference: Tseng Labs ET6000 Graphics and Multimedia Accelerator Data Book (1996),
//            MoSys MD908 Multibank DRAM Datasheet (1996).

package et6000_pkg;

    localparam logic [15:0] PCI_VID_TSENG  = 16'h100C;
    localparam logic [15:0] PCI_DID_ET6000 = 16'h3208;

    // Quasi-static decode flags exported from et6000_top to chipset_430tx_piix4
    // for zero-wait 64-bit host-bus -> MDRAM fastpath routing (clk_cpu domain).
    typedef struct packed {
        logic       lfb_en;       // PCI_CMD[1] && BAR0 mapped && linear aperture active
        logic       lin_mmio_en;  // CFG/IO 0x40[1]: exclude BAR0 + 0x3FE000..0x3FFFFF (8 KB MMIO)
        logic [7:0] bar0_base;    // BAR0[31:24] (16 MB aligned PCI aperture)
        logic       a0000_en;     // Eligible flat 64 KB 0xA0000..0xAFFFF fastpath window
        logic [5:0] wr_bank;      // {0x3CB[1:0], 0x3CD[3:0]} 64 KB write bank (0..63 -> 4 MB)
        logic [5:0] rd_bank;      // {0x3CB[5:4], 0x3CD[7:4]} 64 KB read bank  (0..63 -> 4 MB)
    } et6k_fast_cfg_t;

    // Direct 64-bit host-bus <-> et6000_top VRAM fastpath request/response (clk_cpu).
    typedef struct packed {
        logic        valid;
        logic        we;
        logic [21:3] qw_addr;     // Qword address inside 4 MB MDRAM (0x00_0000..0x3F_FFFF)
        logic [63:0] wdata;
        logic [7:0]  be;
    } vram_fast_req_t;

    typedef struct packed {
        logic        ready;
        logic        rvalid;
        logic [63:0] rdata;
    } vram_fast_rsp_t;

    localparam et6k_fast_cfg_t ET6K_FAST_CFG_IDLE = '0;
    localparam vram_fast_req_t VRAM_FAST_REQ_IDLE = '0;
    localparam vram_fast_rsp_t VRAM_FAST_RSP_IDLE = '0;

    // Scanout pixel format decoded from standard VGA + ET6000 AR16 / CFG 0x58
    typedef enum logic [2:0] {
        ET6K_SCAN_TEXT   = 3'd0,
        ET6K_SCAN_PLANAR = 3'd1,
        ET6K_SCAN_VGA256 = 3'd2,
        ET6K_SCAN_LIN8   = 3'd3,
        ET6K_SCAN_1555   = 3'd4,
        ET6K_SCAN_565    = 3'd5,
        ET6K_SCAN_24     = 3'd6,
        ET6K_SCAN_32     = 3'd7
    } et6k_scan_fmt_e;

    // Address decode helper for BAR0 LFB (lower 4 MB of 16 MB BAR0, excluding upper
    // 8 KB MMIO 0x3FE000..0x3FFFFF when lin_mmio_en == 1) and flat 0xA0000 window.
    function automatic logic et6k_bar0_lfb_hit(
        input et6k_fast_cfg_t cfg,
        input logic [31:0]    paddr
    );
        return cfg.lfb_en &&
               (paddr[31:24] == cfg.bar0_base) &&
               (paddr[23:22] == 2'b00) &&
               !(cfg.lin_mmio_en && (paddr[21:13] == 9'h1FF));
    endfunction

    function automatic logic et6k_a0000_fast_hit(
        input et6k_fast_cfg_t cfg,
        input logic [31:0]    paddr,
        input logic           smram_a0000_open
    );
        return cfg.a0000_en &&
               (paddr[31:16] == 16'h000A) &&
               !smram_a0000_open;
    endfunction

    // 8-bit Microsoft ROP3 evaluator across 32-bit pattern, source, and destination
    function automatic logic [31:0] et6k_apply_rop3_32(
        input logic [7:0]  rop,
        input logic [31:0] pat,
        input logic [31:0] src,
        input logic [31:0] dst
    );
        logic [31:0] r;
        r = (rop[7] ? ( pat &  src &  dst) : 32'h0) |
            (rop[6] ? ( pat &  src & ~dst) : 32'h0) |
            (rop[5] ? ( pat & ~src &  dst) : 32'h0) |
            (rop[4] ? ( pat & ~src & ~dst) : 32'h0) |
            (rop[3] ? (~pat &  src &  dst) : 32'h0) |
            (rop[2] ? (~pat &  src & ~dst) : 32'h0) |
            (rop[1] ? (~pat & ~src &  dst) : 32'h0) |
            (rop[0] ? (~pat & ~src & ~dst) : 32'h0);
        return r;
    endfunction

endpackage
