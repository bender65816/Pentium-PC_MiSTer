// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Flat-port Verilator harness wrapper around mga2064w_top.

module tb_matrox_wrap
    import pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        clk_vga,
    input  logic        rst,

    // VBE Option ROM ioctl
    input  logic        vbe_download,
    input  logic [7:0]  vbe_index,
    input  logic        vbe_wr,
    input  logic [24:0] vbe_addr,
    input  logic [15:0] vbe_dout,
    output logic        vbe_wait,

    // PCI target bus
    input  logic        pci_valid,
    input  logic [1:0]  pci_space,
    input  logic        pci_we,
    input  logic [15:0] pci_bdf,
    input  logic [31:0] pci_addr,
    input  logic [31:0] pci_wdata,
    input  logic [3:0]  pci_be,
    output logic        pci_devsel,
    output logic        pci_ready,
    output logic [31:0] pci_rdata,
    output logic        inta_n,

    // ISA bus
    input  logic        isa_ior,
    input  logic        isa_iow,
    input  logic        isa_memr,
    input  logic        isa_memw,
    input  logic        isa_aen,
    input  logic [23:0] isa_addr,
    input  logic [31:0] isa_wdata,
    input  logic [3:0]  isa_be,
    output logic        isa_claim,
    output logic        isa_iochrdy,
    output logic [31:0] isa_rdata,

    // DDR3 scanout port
    output logic        scan_valid,
    output logic        scan_we,
    output logic [28:0] scan_addr,
    output logic [63:0] scan_wdata,
    output logic [7:0]  scan_be,
    output logic [7:0]  scan_burstcnt,
    input  logic        scan_ready,
    input  logic        scan_rvalid,
    input  logic [63:0] scan_rdata,

    // DDR3 draw port
    output logic        draw_valid,
    output logic        draw_we,
    output logic [28:0] draw_addr,
    output logic [63:0] draw_wdata,
    output logic [7:0]  draw_be,
    output logic [7:0]  draw_burstcnt,
    input  logic        draw_ready,
    input  logic        draw_rvalid,
    input  logic [63:0] draw_rdata,

    // Video output
    output logic        ce_pixel,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_de
);

    rom_ioctl_t vbe_ioctl;
    pci_m2t_t   pci_m2t;
    pci_t2m_t   pci_t2m;
    isa_req_t   isa_req;
    isa_rsp_t   isa_rsp;
    ddr3_req_t  ddr3_scan_req, ddr3_draw_req;
    ddr3_rsp_t  ddr3_scan_rsp, ddr3_draw_rsp;

    always_comb begin
        vbe_ioctl.download = vbe_download;
        vbe_ioctl.index    = vbe_index;
        vbe_ioctl.wr       = vbe_wr;
        vbe_ioctl.addr     = vbe_addr;
        vbe_ioctl.dout     = vbe_dout;

        pci_m2t.valid      = pci_valid;
        pci_m2t.space      = pci_space_e'(pci_space);
        pci_m2t.we         = pci_we;
        pci_m2t.bdf        = pci_bdf;
        pci_m2t.addr       = pci_addr;
        pci_m2t.wdata      = pci_wdata;
        pci_m2t.be         = pci_be;
        pci_m2t.burst_cont = 1'b0;

        isa_req            = ISA_REQ_IDLE;
        isa_req.ior        = isa_ior;
        isa_req.iow        = isa_iow;
        isa_req.memr       = isa_memr;
        isa_req.memw       = isa_memw;
        isa_req.aen        = isa_aen;
        isa_req.addr       = isa_addr;
        isa_req.wdata      = isa_wdata;
        isa_req.be         = isa_be;

        ddr3_scan_rsp.ready  = scan_ready;
        ddr3_scan_rsp.rvalid = scan_rvalid;
        ddr3_scan_rsp.rdata  = scan_rdata;

        ddr3_draw_rsp.ready  = draw_ready;
        ddr3_draw_rsp.rvalid = draw_rvalid;
        ddr3_draw_rsp.rdata  = draw_rdata;

        pci_devsel   = pci_t2m.devsel;
        pci_ready    = pci_t2m.ready;
        pci_rdata    = pci_t2m.rdata;

        isa_claim    = isa_rsp.claim;
        isa_iochrdy  = isa_rsp.iochrdy;
        isa_rdata    = isa_rsp.rdata;

        scan_valid    = ddr3_scan_req.valid;
        scan_we       = ddr3_scan_req.we;
        scan_addr     = ddr3_scan_req.addr;
        scan_wdata    = ddr3_scan_req.wdata;
        scan_be       = ddr3_scan_req.be;
        scan_burstcnt = ddr3_scan_req.burstcnt;

        draw_valid    = ddr3_draw_req.valid;
        draw_we       = ddr3_draw_req.we;
        draw_addr     = ddr3_draw_req.addr;
        draw_wdata    = ddr3_draw_req.wdata;
        draw_be       = ddr3_draw_req.be;
        draw_burstcnt = ddr3_draw_req.burstcnt;
    end

    mga2064w_top u_dut (
        .clk_cpu          (clk_cpu),
        .pci_ce           (pci_ce),
        .clk_vga          (clk_vga),
        .rst              (rst),
        .cfg_vga_a0000_wc (1'b0),
        .vbe_ioctl        (vbe_ioctl),
        .vbe_wait      (vbe_wait),
        .pci_m2t       (pci_m2t),
        .pci_t2m       (pci_t2m),
        .inta_n        (inta_n),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp),
        .ddr3_scan_req (ddr3_scan_req),
        .ddr3_scan_rsp (ddr3_scan_rsp),
        .ddr3_draw_req (ddr3_draw_req),
        .ddr3_draw_rsp (ddr3_draw_rsp),
        .ce_pixel      (ce_pixel),
        .vga_r         (vga_r),
        .vga_g         (vga_g),
        .vga_b         (vga_b),
        .vga_hs        (vga_hs),
        .vga_vs        (vga_vs),
        .vga_de        (vga_de)
    );

endmodule
