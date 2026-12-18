// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1C (430TX + PIIX4).

module p1c_syn_top
    import host_bus_pkg::*, pci_pkg::*, isa_pkg::*, ddr3_map_pkg::*;
(
    input  logic       clk_cpu,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest
);

    localparam int IN_W  = 1 + $bits(host_req_t) + $bits(snoop_rsp_t) + $bits(pci_t2m_t) +
                           $bits(pci_bm_req_t) + 4 + $bits(isa_rsp_t) + $bits(ddr3_rsp_t);
    localparam int OUT_W = $bits(host_rsp_t) + $bits(snoop_req_t) + $bits(cpu_sideband_t) +
                           $bits(pci_m2t_t) + $bits(pci_bm_rsp_t) + $bits(isa_req_t) +
                           $bits(ddr3_req_t) + 8;

    logic [IN_W-1:0]  in_sr_q;
    logic             cfg_id_440fx;
    host_req_t        host_req;
    snoop_rsp_t       snoop_rsp;
    pci_t2m_t         pci_t2m;
    pci_bm_req_t      pci_bm_req;
    logic [3:0]       pirq_n;
    isa_rsp_t         isa_rsp;
    ddr3_rsp_t        ddr3_rsp;

    host_rsp_t        host_rsp;
    snoop_req_t       snoop_req;
    cpu_sideband_t    sideband;
    pci_m2t_t         pci_m2t;
    pci_bm_rsp_t      pci_bm_rsp;
    isa_req_t         isa_req;
    ddr3_req_t        ddr3_req;
    logic [7:0]       port80_post;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign {cfg_id_440fx, host_req, snoop_rsp, pci_t2m, pci_bm_req, pirq_n, isa_rsp, ddr3_rsp} = in_sr_q;

    chipset_430tx_piix4 u_dut (
        .clk_cpu      (clk_cpu),
        .pci_ce       (1'b1),
        .rst          (rst),
        .cfg_id_440fx (cfg_id_440fx),
        .host_req     (host_req),
        .host_rsp     (host_rsp),
        .snoop_req    (snoop_req),
        .snoop_rsp    (snoop_rsp),
        .sideband     (sideband),
        .pci_m2t      (pci_m2t),
        .pci_t2m      (pci_t2m),
        .pci_bm_req   (pci_bm_req),
        .pci_bm_rsp   (pci_bm_rsp),
        .pirq_n       (pirq_n),
        .isa_req      (isa_req),
        .isa_rsp      (isa_rsp),
        .ddr3_req     (ddr3_req),
        .ddr3_rsp     (ddr3_rsp),
        .port80_post  (port80_post)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {host_rsp, snoop_req, sideband, pci_m2t, pci_bm_rsp, isa_req, ddr3_req, port80_post};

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

endmodule
