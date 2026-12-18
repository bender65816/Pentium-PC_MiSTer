// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1D (W83977TF Super I/O).

module p1d_syn_top
    import isa_pkg::*;
(
    input  logic       clk_cpu,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest
);

    localparam int IN_W  = $bits(isa_req_t) + 1 + 11 + 25 + 16 + 1;
    localparam int OUT_W = $bits(isa_rsp_t) + 1;

    logic [IN_W-1:0]  in_sr_q;
    isa_req_t         isa_req;
    logic             awe_mfben;
    logic [10:0]      ps2_key;
    logic [24:0]      ps2_mouse;
    logic [15:0]      ps2_mouse_ext;
    logic             uart_rxd;

    isa_rsp_t         isa_rsp;
    logic             uart_txd;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign {isa_req, awe_mfben, ps2_key, ps2_mouse, ps2_mouse_ext, uart_rxd} = in_sr_q;

    superio_w83977tf u_dut (
        .clk_cpu       (clk_cpu),
        .pci_ce        (1'b1),
        .rst           (rst),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp),
        .awe_mfben     (awe_mfben),
        .ps2_key       (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext),
        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {isa_rsp, uart_txd};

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
