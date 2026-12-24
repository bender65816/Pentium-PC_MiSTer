// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 2-cycle fully pipelined 64x64 -> 128-bit unsigned significand multiplier
// mapped to 8 Cyclone V DSP blocks with reset-free DSP output registers.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_mul64
(
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    input  logic         en_in,
    input  logic [63:0]  a_in,
    input  logic [63:0]  b_in,

    output logic         out_valid,
    output logic [127:0] prod_out,
    output logic [63:0]  norm_sig,
    output logic         norm_g,
    output logic         norm_r,
    output logic         norm_s,
    output logic         norm_exp_inc
);

    logic cyc1_q;

    // Gate shared m_op_a_q / m_op_b_q before DSP inputs so Fitter never clones
    // m_op_a_q / m_op_b_q into DSP input registers across the DSP column.
    (* keep = 1 *) wire [63:0] a_g = en_in ? a_in : 64'd0;
    (* keep = 1 *) wire [63:0] b_g = en_in ? b_in : 64'd0;

    wire [15:0] a0 = a_g[15:0];
    wire [15:0] a1 = a_g[31:16];
    wire [15:0] a2 = a_g[47:32];
    wire [15:0] a3 = a_g[63:48];

    wire [15:0] b0 = b_g[15:0];
    wire [15:0] b1 = b_g[31:16];
    wire [15:0] b2 = b_g[47:32];
    wire [15:0] b3 = b_g[63:48];

    wire [31:0] m01 = a0 * b1;
    wire [31:0] m10 = a1 * b0;
    wire [31:0] m02 = a0 * b2;
    wire [31:0] m11 = a1 * b1;
    wire [31:0] m03 = a0 * b3;
    wire [31:0] m12 = a1 * b2;
    wire [31:0] m21 = a2 * b1;
    wire [31:0] m30 = a3 * b0;
    wire [31:0] m13 = a1 * b3;
    wire [31:0] m22 = a2 * b2;
    wire [31:0] m23 = a2 * b3;
    wire [31:0] m32 = a3 * b2;

    logic [31:0] p0_q, p2b_q, p4b_q, p6_q;
    logic [32:0] s1_q, s2a_q, s3a_q, s3b_q, s4a_q, s5_q;

    // Stage 1: Reset-free DSP multiply & sum-of-two-18x18 output registers (8 DSP blocks)
    always_ff @(posedge clk_cpu) begin
        p0_q  <= a0 * b0;
        s1_q  <= {1'b0, m01} + {1'b0, m10};
        s2a_q <= {1'b0, m02} + {1'b0, m11};
        p2b_q <= a2 * b0;
        s3a_q <= {1'b0, m03} + {1'b0, m12};
        s3b_q <= {1'b0, m21} + {1'b0, m30};
        s4a_q <= {1'b0, m13} + {1'b0, m22};
        p4b_q <= a3 * b1;
        s5_q  <= {1'b0, m23} + {1'b0, m32};
        p6_q  <= a3 * b3;
    end

    // Stage 2: 4-row non-overlapping 128-bit partial-product tree
    logic [127:0] row0, row1, row2, row3;
    logic [33:0]  mid_carries;
    always_comb begin
        mid_carries = {1'b0, s3b_q} + {1'b0, s3a_q[32], 15'd0, s2a_q[32], 15'd0, s1_q[32]};
        row0        = {p6_q, p4b_q, p2b_q, p0_q};
        row1        = {16'd0, s5_q[31:0], s3a_q[31:0], s1_q[31:0], 16'd0};
        row2        = {15'd0, s5_q[32], 15'd0, s4a_q[32], s4a_q[31:0], s2a_q[31:0], 32'd0};
        row3        = {46'd0, mid_carries, 48'd0};
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            cyc1_q    <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            cyc1_q    <= req_valid;
            out_valid <= cyc1_q;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (cyc1_q) prod_out <= (row0 + row1) + (row2 + row3);
    end

    always_comb begin
        if (prod_out[127]) begin
            norm_exp_inc = 1'b1;
            norm_sig     = prod_out[127:64];
            norm_g       = prod_out[63];
            norm_r       = prod_out[62];
            norm_s       = |prod_out[61:0];
        end else begin
            norm_exp_inc = 1'b0;
            norm_sig     = prod_out[126:63];
            norm_g       = prod_out[62];
            norm_r       = prod_out[61];
            norm_s       = |prod_out[60:0];
        end
    end

endmodule
