// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// HPS Hard DDR3 physical address map (64-bit Avalon-MM words, 29-bit word addr)
// and burst request/response contract.
// Reference: DE10-Nano Cyclone V SoC HPS-to-FPGA SDRAM bridge (sys/sysmem.sv).

package ddr3_map_pkg;

    // 64-bit word base addresses (DDRAM_ADDR[28:0] = byte_addr[31:3])
    localparam logic [28:0] DDR3_ENET_BASE          = 29'h03FE_0000; // 0x1FF0_0000 (64 KB)
    localparam logic [28:0] DDR3_ENET_WORDS         = 29'h0000_2000;

    // Reserved by sys_top ascal HDMI framebuffer (0x2000_0000..0x207F_FFFF)
    localparam logic [28:0] DDR3_ASCAL_FORBIDDEN_LO = 29'h0400_0000;
    localparam logic [28:0] DDR3_ASCAL_FORBIDDEN_HI = 29'h040F_FFFF;

    localparam logic [28:0] DDR3_WRAM_BASE          = 29'h0480_0000; // 0x2400_0000 (8 MB Matrox WRAM)
    localparam logic [28:0] DDR3_WRAM_WORDS         = 29'h0010_0000;

    localparam logic [28:0] DDR3_BIOS_BASE          = 29'h0490_0000; // 0x2480_0000 (256 KB BIOS Flash)
    localparam logic [28:0] DDR3_BIOS_WORDS         = 29'h0000_8000;

    localparam logic [28:0] DDR3_VBE_BASE           = 29'h0490_8000; // 0x2484_0000 (64 KB VBE Option ROM)
    localparam logic [28:0] DDR3_VBE_WORDS          = 29'h0000_2000;

    localparam logic [28:0] DDR3_DRAM_BASE          = 29'h0600_0000; // 0x3000_0000 (256 MB Main RAM)
    localparam logic [28:0] DDR3_DRAM_WORDS         = 29'h0200_0000;

    typedef struct packed {
        logic        valid;
        logic        we;
        logic [28:0] addr;
        logic [63:0] wdata;
        logic [7:0]  be;
        logic [7:0]  burstcnt;
    } ddr3_req_t;

    typedef struct packed {
        logic        ready;
        logic        rvalid;
        logic [63:0] rdata;
    } ddr3_rsp_t;

    localparam ddr3_req_t DDR3_REQ_IDLE = '0;
    localparam ddr3_rsp_t DDR3_RSP_IDLE = '0;

    function automatic logic ddr3_addr_is_forbidden(input logic [28:0] addr);
        return (addr >= DDR3_ASCAL_FORBIDDEN_LO) && (addr <= DDR3_ASCAL_FORBIDDEN_HI);
    endfunction

endpackage
