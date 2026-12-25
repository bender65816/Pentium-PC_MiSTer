// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1B (x87 FPU + MMX).

module p1b_syn_top #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic       clk_cpu,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest
);

    import p55c_fpu_mmx_pkg::*;

    localparam int IN_W  = $bits(fpu_cmd_t);
    localparam int OUT_W = $bits(fpu_rsp_t);

    logic [IN_W-1:0]  in_sr_q;
    fpu_cmd_t         cmd;
    fpu_rsp_t         rsp;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign cmd = fpu_cmd_t'(in_sr_q);

    p55c_fpu_mmx #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_dut (
        .clk_cpu (clk_cpu),
        .rst     (rst),
        .cmd     (cmd),
        .rsp     (rsp)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = rsp;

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
