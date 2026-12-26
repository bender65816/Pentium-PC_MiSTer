// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Unit testbench wrapper for pll_vram + et6000_mdram_ctrl.

module tb_et6k_mdram_wrap
    import et6000_pkg::*;
#(
    parameter int unsigned CAS_LATENCY = 3
) (
    input  logic         clk_cpu,
    input  logic         clk_vram_ref,
    input  logic         clk_vga,
    input  logic         rst,
    output logic         pll_locked,
    output logic         sdram_clk_out,
    output logic         init_done,

    // Host / Fastpath / VGA / ROM port (clk_cpu)
    input  logic         host_mem_valid,
    input  logic         host_mem_we,
    input  logic         host_mem_bypass_wc,
    input  logic [22:3]  host_mem_qw_addr,
    input  logic [63:0]  host_mem_wdata,
    input  logic [7:0]   host_mem_be,
    input  logic         wc_flush_req,
    output logic         host_mem_ready,
    output logic         host_mem_rvalid,
    output logic [63:0]  host_mem_rdata,
    output logic         wc_busy,

    // ET6000 ACL 2D port (clk_cpu)
    input  logic         acl_mem_valid,
    input  logic         acl_mem_we,
    input  logic [21:3]  acl_mem_qw_addr,
    input  logic [63:0]  acl_mem_wdata,
    input  logic [7:0]   acl_mem_be,
    output logic         acl_mem_ready,
    output logic         acl_mem_rvalid,
    output logic [63:0]  acl_mem_rdata,

    // Priority-0 Scanout & Sprite request port (clk_vram)
    input  logic         scan_req_valid,
    input  logic         scan_req_is_spr,
    input  logic [18:0]  scan_req_qw_addr,
    input  logic [3:0]   scan_req_len_qw,
    input  logic         scan_fifo_rst_vram,
    output logic         scan_req_ready,
    output logic [8:0]   scan_fifo_used_vram,

    // Scanout FIFO pop & Sprite output port (clk_vga)
    input  logic         scan_fifo_rd_en,
    input  logic         scan_fifo_rst_vga,
    output logic [63:0]  scan_fifo_rdata,
    output logic         scan_fifo_not_empty,
    output logic [127:0] spr_line_data,

    // External 16-bit SDR SDRAM pads
    output logic         sdram_cke,
    output logic [12:0]  sdram_a,
    output logic [1:0]   sdram_ba,
    output logic [15:0]  sdram_dq_o,
    output logic         sdram_dq_oe,
    input  logic [15:0]  sdram_dq_i,
    output logic         sdram_dqml,
    output logic         sdram_dqmh,
    output logic         sdram_ncs,
    output logic         sdram_ncas,
    output logic         sdram_nras,
    output logic         sdram_nwe
);

    wire clk_vram;
    wire clk_vram_cap;
    wire unused_vga_clk;
    wire _unused_pll_ok = &{1'b0, unused_vga_clk};

    pll_vram u_pll_vram (
        .refclk   (clk_vram_ref),
        .rst      (1'b0),
        .outclk_0 (clk_vram),
        .outclk_1 (sdram_clk_out),
        .outclk_2 (unused_vga_clk),
        .outclk_3 (clk_vram_cap),
        .locked   (pll_locked)
    );

    et6000_mdram_ctrl #(
        .INIT_WAIT_CLKS  (64),
        .REF_PERIOD_CLKS (420), // Aggressive refresh stress (~2.2x normal rate)
        .CAS_LATENCY     (CAS_LATENCY)
    ) u_dut (
        .clk_cpu             (clk_cpu),
        .clk_vram            (clk_vram),
        .clk_vram_cap        (clk_vram_cap),
        .clk_vga             (clk_vga),
        .rst                 (rst),
        .init_done           (init_done),

        .host_mem_valid      (host_mem_valid),
        .host_mem_we         (host_mem_we),
        .host_mem_bypass_wc  (host_mem_bypass_wc),
        .host_mem_qw_addr    (host_mem_qw_addr),
        .host_mem_wdata      (host_mem_wdata),
        .host_mem_be         (host_mem_be),
        .wc_flush_req        (wc_flush_req),
        .host_mem_ready      (host_mem_ready),
        .host_mem_rvalid     (host_mem_rvalid),
        .host_mem_rdata      (host_mem_rdata),
        .wc_busy             (wc_busy),

        .acl_mem_valid       (acl_mem_valid),
        .acl_mem_we          (acl_mem_we),
        .acl_mem_qw_addr     (acl_mem_qw_addr),
        .acl_mem_wdata       (acl_mem_wdata),
        .acl_mem_be          (acl_mem_be),
        .acl_mem_ready       (acl_mem_ready),
        .acl_mem_rvalid      (acl_mem_rvalid),
        .acl_mem_rdata       (acl_mem_rdata),

        .scan_req_valid      (scan_req_valid),
        .scan_req_is_spr     (scan_req_is_spr),
        .scan_req_qw_addr    (scan_req_qw_addr),
        .scan_req_len_qw     (scan_req_len_qw),
        .scan_fifo_rst_vram  (scan_fifo_rst_vram),
        .scan_req_ready      (scan_req_ready),
        .scan_fifo_used_vram (scan_fifo_used_vram),

        .scan_fifo_rd_en     (scan_fifo_rd_en),
        .scan_fifo_rst_vga   (scan_fifo_rst_vga),
        .scan_fifo_rdata     (scan_fifo_rdata),
        .scan_fifo_not_empty (scan_fifo_not_empty),
        .spr_line_data       (spr_line_data),

        .sdram_cke           (sdram_cke),
        .sdram_a             (sdram_a),
        .sdram_ba            (sdram_ba),
        .sdram_dq_o          (sdram_dq_o),
        .sdram_dq_oe         (sdram_dq_oe),
        .sdram_dq_i          (sdram_dq_i),
        .sdram_dqml          (sdram_dqml),
        .sdram_dqmh          (sdram_dqmh),
        .sdram_ncs           (sdram_ncs),
        .sdram_ncas          (sdram_ncas),
        .sdram_nras          (sdram_nras),
        .sdram_nwe           (sdram_nwe)
    );

endmodule
