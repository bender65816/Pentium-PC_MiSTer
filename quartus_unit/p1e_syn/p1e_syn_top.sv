// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1E (Matrox MGA-2064W + TVP3026).

module p1e_syn_top
    import pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic       clk_cpu,
    input  logic       clk_vga,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest,
    output logic [7:0] out_vga_digest
);

    localparam int IN_W  = $bits(rom_ioctl_t) + $bits(pci_m2t_t) + $bits(isa_req_t) + 2*$bits(ddr3_rsp_t);
    localparam int OUT_W = 1 + $bits(pci_t2m_t) + 1 + $bits(isa_rsp_t) + 2*$bits(ddr3_req_t);

    logic [IN_W-1:0]  in_sr_q;
    rom_ioctl_t       vbe_ioctl;
    pci_m2t_t         pci_m2t;
    isa_req_t         isa_req;
    ddr3_rsp_t        ddr3_scan_rsp, ddr3_draw_rsp;

    logic             vbe_wait;
    pci_t2m_t         pci_t2m;
    logic             inta_n;
    isa_rsp_t         isa_rsp;
    ddr3_req_t        ddr3_scan_req, ddr3_draw_req;
    logic             ce_pixel, vga_hs, vga_vs, vga_de;
    logic [7:0]       vga_r, vga_g, vga_b;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign {vbe_ioctl, pci_m2t, isa_req, ddr3_scan_rsp, ddr3_draw_rsp} = in_sr_q;

    mga2064w_top u_dut (
        .clk_cpu          (clk_cpu),
        .pci_ce           (1'b1),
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

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {vbe_wait, pci_t2m, inta_n, isa_rsp, ddr3_scan_req, ddr3_draw_req};

    always_comb begin
        out_fold = 8'd0;
        for (int i = 0; i < OUT_W; i = i + 1) begin
            out_fold[i & 7] ^= out_bus[i];
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            out_digest <= 8'd0;
        end else begin
            out_digest <= out_fold;
        end
    end

    always_ff @(posedge clk_vga) begin
        out_vga_digest <= vga_r ^ vga_g ^ vga_b ^ {4'd0, ce_pixel, vga_hs, vga_vs, vga_de};
    end

endmodule
