// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V OOC synthesis & 4-corner STA wrapper for Tseng Labs
// ET6000 PCI (clk_cpu @ 105 MHz, clk_vram @ 120 MHz, clk_vga @ 108 MHz).

module et6k_syn_top
    import pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*, et6000_pkg::*;
(
    input  logic       clk_cpu,
    input  logic       clk_vram,
    input  logic       clk_vga,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_cpu_digest,
    output logic [7:0] out_vram_digest,
    output logic [7:0] out_vga_digest
);

    localparam int CPU_IN_W  = 2 + $bits(rom_ioctl_t) + $bits(vram_fast_req_t) +
                               $bits(pci_m2t_t) + $bits(isa_req_t) + (2 + 64) + (2 + 64) + 1;
    localparam int VRAM_IN_W = 1 + 9;
    localparam int VGA_IN_W  = 64 + 1 + 128;

    localparam int CPU_OUT_W = 1 + $bits(et6k_fast_cfg_t) + $bits(vram_fast_rsp_t) +
                               $bits(pci_t2m_t) + 1 + $bits(isa_rsp_t) +
                               (3 + 20 + 64 + 8 + 1) + (2 + 19 + 64 + 8);
    localparam int VRAM_OUT_W = 2 + 19 + 4 + 1;

    logic [CPU_IN_W-1:0]  cpu_sr_q;
    logic [VRAM_IN_W-1:0] vram_sr_q;
    logic [VGA_IN_W-1:0]  vga_sr_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) cpu_sr_q <= '0;
        else if (in_shift_en) cpu_sr_q <= {cpu_sr_q[CPU_IN_W-9:0], in_data};
    end

    always_ff @(posedge clk_vram) begin
        if (rst) vram_sr_q <= '0;
        else if (in_shift_en) vram_sr_q <= {vram_sr_q[VRAM_IN_W-9:0], in_data};
    end

    always_ff @(posedge clk_vga) begin
        if (rst) vga_sr_q <= '0;
        else if (in_shift_en) vga_sr_q <= {vga_sr_q[VGA_IN_W-9:0], in_data};
    end

    logic           pci_ce, cfg_vga_a0000_wc, mdram_init_done, wc_busy;
    rom_ioctl_t     vbe_ioctl;
    vram_fast_req_t vram_fast_req;
    pci_m2t_t       pci_m2t;
    isa_req_t       isa_req;
    logic           host_mem_ready, host_mem_rvalid;
    logic [63:0]    host_mem_rdata;
    logic           acl_mem_ready, acl_mem_rvalid;
    logic [63:0]    acl_mem_rdata;

    assign {pci_ce, cfg_vga_a0000_wc, vbe_ioctl, vram_fast_req, pci_m2t, isa_req,
            host_mem_ready, host_mem_rvalid, host_mem_rdata,
            acl_mem_ready, acl_mem_rvalid, acl_mem_rdata,
            mdram_init_done, wc_busy} = {cpu_sr_q, cpu_sr_q[0]};

    logic           scan_req_ready;
    logic [8:0]     scan_fifo_used_vram;
    assign {scan_req_ready, scan_fifo_used_vram} = vram_sr_q;

    logic [63:0]    scan_fifo_rdata;
    logic           scan_fifo_not_empty;
    logic [127:0]   spr_line_data;
    assign {scan_fifo_rdata, scan_fifo_not_empty, spr_line_data} = vga_sr_q;

    logic           vbe_wait, bios_ready_unused;
    et6k_fast_cfg_t et6k_fast_cfg;
    vram_fast_rsp_t vram_fast_rsp;
    pci_t2m_t       pci_t2m;
    logic           inta_n;
    isa_rsp_t       isa_rsp;
    logic           host_mem_valid, host_mem_we, host_mem_bypass_wc, wc_flush_req;
    logic [22:3]    host_mem_qw_addr;
    logic [63:0]    host_mem_wdata;
    logic [7:0]     host_mem_be;
    logic           acl_mem_valid, acl_mem_we;
    logic [21:3]    acl_mem_qw_addr;
    logic [63:0]    acl_mem_wdata;
    logic [7:0]     acl_mem_be;

    logic           scan_req_valid, scan_req_is_spr, scan_fifo_rst_vram;
    logic [18:0]    scan_req_qw_addr;
    logic [3:0]     scan_req_len_qw;

    logic           scan_fifo_rd_en, scan_fifo_rst_vga;
    logic           ce_pixel, vga_hs, vga_vs, vga_de;
    logic [7:0]     vga_r, vga_g, vga_b;

    et6000_top u_dut (
        .clk_cpu             (clk_cpu),
        .pci_ce              (pci_ce),
        .clk_vram            (clk_vram),
        .clk_vga             (clk_vga),
        .rst                 (rst),
        .por_rst             (rst),
        .cfg_vga_a0000_wc    (cfg_vga_a0000_wc),
        .vbe_ioctl           (vbe_ioctl),
        .vbe_wait            (vbe_wait),
        .bios_ready          (bios_ready_unused),
        .et6k_fast_cfg       (et6k_fast_cfg),
        .vram_fast_req       (vram_fast_req),
        .vram_fast_rsp       (vram_fast_rsp),
        .pci_m2t             (pci_m2t),
        .pci_t2m             (pci_t2m),
        .inta_n              (inta_n),
        .isa_req             (isa_req),
        .isa_rsp             (isa_rsp),
        .mdram_init_done     (mdram_init_done),
        .host_mem_valid      (host_mem_valid),
        .host_mem_we         (host_mem_we),
        .host_mem_bypass_wc  (host_mem_bypass_wc),
        .host_mem_qw_addr    (host_mem_qw_addr),
        .host_mem_wdata      (host_mem_wdata),
        .host_mem_be         (host_mem_be),
        .host_mem_ready      (host_mem_ready),
        .host_mem_rvalid     (host_mem_rvalid),
        .host_mem_rdata      (host_mem_rdata),
        .wc_flush_req        (wc_flush_req),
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
        .scan_req_ready      (scan_req_ready),
        .scan_fifo_rst_vram  (scan_fifo_rst_vram),
        .scan_fifo_used_vram (scan_fifo_used_vram),
        .scan_fifo_rd_en     (scan_fifo_rd_en),
        .scan_fifo_rst_vga   (scan_fifo_rst_vga),
        .scan_fifo_rdata     (scan_fifo_rdata),
        .scan_fifo_not_empty (scan_fifo_not_empty),
        .spr_line_data       (spr_line_data),
        .ce_pixel            (ce_pixel),
        .vga_r               (vga_r),
        .vga_g               (vga_g),
        .vga_b               (vga_b),
        .vga_hs              (vga_hs),
        .vga_vs              (vga_vs),
        .vga_de              (vga_de)
    );

    logic [CPU_OUT_W-1:0]  cpu_out_bus, cpu_out_bus_q;
    logic [VRAM_OUT_W-1:0] vram_out_bus, vram_out_bus_q;
    logic [7:0]            cpu_fold, vram_fold;

    assign cpu_out_bus = {vbe_wait, et6k_fast_cfg, vram_fast_rsp, pci_t2m, inta_n, isa_rsp,
                          host_mem_valid, host_mem_we, host_mem_bypass_wc, host_mem_qw_addr,
                          host_mem_wdata, host_mem_be, wc_flush_req,
                          acl_mem_valid, acl_mem_we, acl_mem_qw_addr, acl_mem_wdata, acl_mem_be};

    assign vram_out_bus = {scan_req_valid, scan_req_is_spr, scan_req_qw_addr,
                           scan_req_len_qw, scan_fifo_rst_vram};

    always_comb begin
        cpu_fold = 8'd0;
        for (int i = 0; i < CPU_OUT_W; i = i + 1) cpu_fold[i & 7] ^= cpu_out_bus_q[i];
        vram_fold = 8'd0;
        for (int j = 0; j < VRAM_OUT_W; j = j + 1) vram_fold[j & 7] ^= vram_out_bus_q[j];
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            cpu_out_bus_q  <= '0;
            out_cpu_digest <= 8'd0;
        end else begin
            cpu_out_bus_q  <= cpu_out_bus;
            out_cpu_digest <= cpu_fold;
        end
    end

    always_ff @(posedge clk_vram) begin
        if (rst) begin
            vram_out_bus_q  <= '0;
            out_vram_digest <= 8'd0;
        end else begin
            vram_out_bus_q  <= vram_out_bus;
            out_vram_digest <= vram_fold;
        end
    end

    always_ff @(posedge clk_vga) begin
        out_vga_digest <= vga_r ^ vga_g ^ vga_b ^
                          {2'd0, scan_fifo_rd_en, scan_fifo_rst_vga, ce_pixel, vga_hs, vga_vs, vga_de};
    end

endmodule
