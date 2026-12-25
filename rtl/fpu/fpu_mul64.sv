// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 3-cycle time-multiplexed 64x64 -> 128-bit unsigned significand multiplier
// mapped to 5 Cyclone V DSP blocks with reset-free data registers.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_mul64 #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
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

    logic        cyc1_q, cyc2_q;
    logic [63:0] a_lat_q;
    logic [31:0] b_hi_q;

    logic [15:0] a0, a1, a2, a3, bl, bh;
    assign a0 = cyc1_q ? a_lat_q[15:0]  : a_in[15:0];
    assign a1 = cyc1_q ? a_lat_q[31:16] : a_in[31:16];
    assign a2 = cyc1_q ? a_lat_q[47:32] : a_in[47:32];
    assign a3 = cyc1_q ? a_lat_q[63:48] : a_in[63:48];
    assign bl = cyc1_q ? b_hi_q[15:0]   : b_in[15:0];
    assign bh = cyc1_q ? b_hi_q[31:16]  : b_in[31:16];

    logic [31:0] p0_q, p64_q;
    logic [32:0] s16_q, s32_q, s48_q;

    wire [31:0] m0h = a0 * bh;
    wire [31:0] m1l = a1 * bl;
    wire [31:0] m1h = a1 * bh;
    wire [31:0] m2l = a2 * bl;
    wire [31:0] m2h = a2 * bh;
    wire [31:0] m3l = a3 * bl;

    always_ff @(posedge clk_cpu) begin
        p0_q  <= a0 * bl;
        s16_q <= {1'b0, m0h} + {1'b0, m1l};
        s32_q <= {1'b0, m1h} + {1'b0, m2l};
        s48_q <= {1'b0, m2h} + {1'b0, m3l};
        p64_q <= a3 * bh;
    end

    logic [95:0] lo_prod_q;

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            cyc1_q    <= 1'b0;
            cyc2_q    <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            cyc1_q    <= req_valid;
            cyc2_q    <= cyc1_q;
            out_valid <= cyc2_q;
        end
    end

    generate
        if (!DOS_ULTIMATE) begin : gen_std
            logic [95:0] slice_a, slice_b, slice_c, slice_sum;
            always_comb begin
                slice_a   = {p64_q, 32'd0, p0_q};
                slice_b   = {15'd0, s48_q + {32'd0, s16_q[32]}, s16_q[31:0], 16'd0};
                slice_c   = {31'd0, s32_q, 32'd0};
                slice_sum = (slice_a + slice_b) + slice_c;
            end

            always_ff @(posedge clk_cpu) begin
                if (req_valid) begin
                    a_lat_q <= a_in;
                    b_hi_q  <= b_in[63:32];
                end
                if (cyc1_q) lo_prod_q <= slice_sum;
                if (cyc2_q) prod_out  <= {slice_sum, 32'd0} + {32'd0, lo_prod_q};
            end
        end else begin : gen_ult
            wire [95:0] x0 = {p64_q, 15'd0, s16_q[32], 16'd0, p0_q};
            wire [95:0] x1 = {15'd0, s48_q, s16_q[31:0], 16'd0};
            wire [95:0] x2 = {31'd0, s32_q, 32'd0};
            wire [95:0] x3 = {32'd0, lo_prod_q[95:32]};

            (* keep = 1 *) wire [95:0] csa1_s = x0 ^ x1 ^ x2;
            (* keep = 1 *) wire [95:0] csa1_c = ((x0 & x1) | (x0 & x2) | (x1 & x2)) << 1;

            (* keep = 1 *) wire [95:0] csa2_s = csa1_s ^ csa1_c ^ x3;
            (* keep = 1 *) wire [95:0] csa2_c = ((csa1_s & csa1_c) | (csa1_s & x3) | (csa1_c & x3)) << 1;

            always_ff @(posedge clk_cpu) begin
                if (req_valid) begin
                    a_lat_q <= a_in;
                    b_hi_q  <= b_in[63:32];
                end
                if (cyc1_q) lo_prod_q <= csa1_s + csa1_c;
                if (cyc2_q) prod_out  <= {csa2_s + csa2_c, lo_prod_q[31:0]};
            end
        end
    endgenerate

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
