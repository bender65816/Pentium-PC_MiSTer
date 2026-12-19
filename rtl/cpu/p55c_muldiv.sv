// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 3-cycle registered-I/O DSP 32x32->64 MUL/IMUL and registered-I/O iterative
// Radix-2 64/32 DIV/IDIV/AAM sharing div_quot_q/div_rem_q/div_d1_q across I/O latches.
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Vol. 3).

module p55c_muldiv
    import cpu_p55c_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        flush,

    input  logic        start,
    input  logic        is_div,
    input  logic        is_signed,
    input  op_sz_e      sz,
    input  logic [31:0] op_lo,
    input  logic [31:0] op_hi,
    input  logic [31:0] op_b,

    output logic        busy,
    output logic        done,
    output logic        div_err,
    output logic [31:0] res_lo,
    output logic [31:0] res_hi,
    output logic        mul_cf_of
);

    // 3-cycle registered DSP multiplier (registered inputs -> 4x 18x18 DSP -> registered 64b sum).
    logic               mul_s0_val_q, mul_s1_val_q, mul_s2_val_q;
    op_sz_e             mul_s0_sz_q,  mul_s1_sz_q,  mul_s2_sz_q;
    logic               mul_s0_sgn_q, mul_s1_sgn_q;
    logic signed [17:0] ma_lo_q, ma_hi_q, mb_lo_q, mb_hi_q;
    logic signed [35:0] p0_q, p1_q, p2_q, p3_q;
    logic [63:0]        mul_prod_q;
    logic               mul_ovf_q;

    logic [32:0] a33_c, b33_c;
    always_comb begin
        case (sz)
            OSZ_8: begin
                a33_c = is_signed ? {{25{op_lo[7]}}, op_lo[7:0]} : {25'd0, op_lo[7:0]};
                b33_c = is_signed ? {{25{op_b[7]}},  op_b[7:0]}  : {25'd0, op_b[7:0]};
            end
            OSZ_16: begin
                a33_c = is_signed ? {{17{op_lo[15]}}, op_lo[15:0]} : {17'd0, op_lo[15:0]};
                b33_c = is_signed ? {{17{op_b[15]}},  op_b[15:0]}  : {17'd0, op_b[15:0]};
            end
            default: begin
                a33_c = is_signed ? {op_lo[31], op_lo} : {1'b0, op_lo};
                b33_c = is_signed ? {op_b[31],  op_b}  : {1'b0, op_b};
            end
        endcase
    end

    logic signed [65:0] mul_sum66_c;
    logic               mul_ovf_c;
    always_comb begin
        mul_sum66_c = ($signed({p3_q, 30'd0}) <<< 4) +
                      ($signed({{13{p1_q[35]}}, p1_q, 17'd0}) + $signed({{13{p2_q[35]}}, p2_q, 17'd0})) +
                      $signed({{30{p0_q[35]}}, p0_q});
        case (mul_s1_sz_q)
            OSZ_8:   mul_ovf_c = mul_s1_sgn_q ? (mul_sum66_c[15:8]  != {8{mul_sum66_c[7]}})   : (mul_sum66_c[15:8]  != 8'sd0);
            OSZ_16:  mul_ovf_c = mul_s1_sgn_q ? (mul_sum66_c[31:16] != {16{mul_sum66_c[15]}}) : (mul_sum66_c[31:16] != 16'sd0);
            default: mul_ovf_c = mul_s1_sgn_q ? (mul_sum66_c[63:32] != {32{mul_sum66_c[31]}}) : (mul_sum66_c[63:32] != 32'sd0);
        endcase
    end

    // Registered-I/O iterative Radix-2 64/32 restoring divider (reuses working registers for I/O).
    typedef enum logic [2:0] {
        DIV_IDLE = 3'd0,
        DIV_PREP = 3'd1,
        DIV_RUN  = 3'd2,
        DIV_ADJ  = 3'd3,
        DIV_FIN  = 3'd4
    } div_st_e;

    div_st_e     div_st_q;
    op_sz_e      div_sz_q;
    logic        div_sgn_q;
    logic        div_q_neg_q;
    logic        div_r_neg_q;
    logic [5:0]  div_iter_q;
    logic [32:0] div_rem_q;
    logic [31:0] div_quot_q;
    logic [31:0] div_d1_q;
    logic        div_ovf_q;
    logic        div_out_err_q;

    wire  [32:0] r_shift = {div_rem_q[31:0], div_quot_q[31]};
    wire  [33:0] r_diff  = {1'b0, r_shift} - {2'b00, div_d1_q};
    wire         q_bit   = ~r_diff[33];
    wire  [32:0] r_next  = q_bit ? r_diff[32:0] : r_shift;

    assign busy      = mul_s0_val_q || mul_s1_val_q || mul_s2_val_q || (div_st_q != DIV_IDLE);
    assign done      = mul_s2_val_q || (div_st_q == DIV_FIN);
    assign div_err   = (div_st_q == DIV_FIN) ? div_out_err_q : 1'b0;
    assign mul_cf_of = mul_ovf_q;

    always_comb begin
        if (mul_s2_val_q) begin
            case (mul_s2_sz_q)
                OSZ_8:   begin res_lo = {16'd0, mul_prod_q[15:0]}; res_hi = 32'd0;                       end
                OSZ_16:  begin res_lo = {16'd0, mul_prod_q[15:0]}; res_hi = {16'd0, mul_prod_q[31:16]};  end
                default: begin res_lo = mul_prod_q[31:0];          res_hi = mul_prod_q[63:32];           end
            endcase
        end else begin
            res_lo = div_quot_q;
            res_hi = div_rem_q[31:0];
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            mul_s0_val_q  <= 1'b0;
            mul_s1_val_q  <= 1'b0;
            mul_s2_val_q  <= 1'b0;
            mul_s0_sz_q   <= OSZ_32;
            mul_s1_sz_q   <= OSZ_32;
            mul_s2_sz_q   <= OSZ_32;
            mul_s0_sgn_q  <= 1'b0;
            mul_s1_sgn_q  <= 1'b0;
            ma_lo_q       <= 18'sd0;
            ma_hi_q       <= 18'sd0;
            mb_lo_q       <= 18'sd0;
            mb_hi_q       <= 18'sd0;
            p0_q          <= 36'sd0;
            p1_q          <= 36'sd0;
            p2_q          <= 36'sd0;
            p3_q          <= 36'sd0;
            mul_prod_q    <= 64'd0;
            mul_ovf_q     <= 1'b0;
            div_st_q      <= DIV_IDLE;
            div_sz_q      <= OSZ_32;
            div_sgn_q     <= 1'b0;
            div_q_neg_q   <= 1'b0;
            div_r_neg_q   <= 1'b0;
            div_iter_q    <= 6'd0;
            div_rem_q     <= 33'd0;
            div_quot_q    <= 32'd0;
            div_d1_q      <= 32'd0;
            div_ovf_q     <= 1'b0;
            div_out_err_q <= 1'b0;
        end else begin
            mul_s0_val_q <= start && !is_div;
            if (start && !is_div) begin
                mul_s0_sz_q  <= sz;
                mul_s0_sgn_q <= is_signed;
                ma_lo_q      <= {1'b0, a33_c[16:0]};
                ma_hi_q      <= {{2{a33_c[32]}}, a33_c[32:17]};
                mb_lo_q      <= {1'b0, b33_c[16:0]};
                mb_hi_q      <= {{2{b33_c[32]}}, b33_c[32:17]};
            end

            mul_s1_val_q <= mul_s0_val_q;
            if (mul_s0_val_q) begin
                mul_s1_sz_q  <= mul_s0_sz_q;
                mul_s1_sgn_q <= mul_s0_sgn_q;
                p0_q         <= ma_lo_q * mb_lo_q;
                p1_q         <= ma_hi_q * mb_lo_q;
                p2_q         <= ma_lo_q * mb_hi_q;
                p3_q         <= ma_hi_q * mb_hi_q;
            end

            mul_s2_val_q <= mul_s1_val_q;
            if (mul_s1_val_q) begin
                mul_s2_sz_q <= mul_s1_sz_q;
                mul_prod_q  <= mul_sum66_c[63:0];
                mul_ovf_q   <= mul_ovf_c;
            end

            case (div_st_q)
                DIV_IDLE: begin
                    if (start && is_div) begin
                        div_sz_q   <= sz;
                        div_sgn_q  <= is_signed;
                        div_quot_q <= op_lo;
                        div_rem_q  <= {1'b0, op_hi};
                        div_d1_q   <= op_b;
                        div_st_q   <= DIV_PREP;
                    end
                end

                DIV_PREP: begin
                    logic [63:0] dvd_sext, dvd_abs;
                    logic [31:0] dvs_sext, dvs_neg_v, dvs_abs, hi_half;
                    logic        dvd_neg, dvs_neg;

                    case (div_sz_q)
                        OSZ_8: begin
                            dvd_neg  = div_sgn_q && div_quot_q[15];
                            dvs_neg  = div_sgn_q && div_d1_q[7];
                            dvd_sext = {{48{dvd_neg}}, div_quot_q[15:0]};
                            dvs_sext = {{24{dvs_neg}}, div_d1_q[7:0]};
                        end
                        OSZ_16: begin
                            dvd_neg  = div_sgn_q && div_rem_q[15];
                            dvs_neg  = div_sgn_q && div_d1_q[15];
                            dvd_sext = {{32{dvd_neg}}, div_rem_q[15:0], div_quot_q[15:0]};
                            dvs_sext = {{16{dvs_neg}}, div_d1_q[15:0]};
                        end
                        default: begin
                            dvd_neg  = div_sgn_q && div_rem_q[31];
                            dvs_neg  = div_sgn_q && div_d1_q[31];
                            dvd_sext = {div_rem_q[31:0], div_quot_q};
                            dvs_sext = div_d1_q;
                        end
                    endcase

                    dvd_abs   = dvd_neg ? -dvd_sext : dvd_sext;
                    dvs_neg_v = dvs_neg ? -dvs_sext : dvs_sext;

                    case (div_sz_q)
                        OSZ_8: begin
                            dvs_abs    = {24'd0, dvs_neg_v[7:0]};
                            hi_half    = {24'd0, dvd_abs[15:8]};
                            div_quot_q <= {dvd_abs[7:0], 24'd0};
                            div_iter_q <= 6'd8;
                        end
                        OSZ_16: begin
                            dvs_abs    = {16'd0, dvs_neg_v[15:0]};
                            hi_half    = {16'd0, dvd_abs[31:16]};
                            div_quot_q <= {dvd_abs[15:0], 16'd0};
                            div_iter_q <= 6'd16;
                        end
                        default: begin
                            dvs_abs    = dvs_neg_v;
                            hi_half    = dvd_abs[63:32];
                            div_quot_q <= dvd_abs[31:0];
                            div_iter_q <= 6'd32;
                        end
                    endcase

                    div_rem_q   <= {1'b0, hi_half};
                    div_ovf_q   <= (dvs_abs == 32'd0) || (hi_half >= dvs_abs);
                    div_q_neg_q <= dvd_neg ^ dvs_neg;
                    div_r_neg_q <= dvd_neg;
                    div_d1_q    <= dvs_abs;
                    div_st_q    <= (dvs_abs == 32'd0) ? DIV_ADJ : DIV_RUN;
                end

                DIV_RUN: begin
                    if (div_ovf_q) begin
                        div_st_q <= DIV_ADJ;
                    end else begin
                        div_rem_q  <= r_next;
                        div_quot_q <= {div_quot_q[30:0], q_bit};
                        if (div_iter_q == 6'd1) div_st_q   <= DIV_ADJ;
                        else                    div_iter_q <= div_iter_q - 6'd1;
                    end
                end

                DIV_ADJ: begin
                    logic [31:0] fq, fr;
                    logic        ferr;
                    fq   = div_quot_q;
                    fr   = div_rem_q[31:0];
                    ferr = div_ovf_q;
                    if (!div_ovf_q && div_sgn_q) begin
                        case (div_sz_q)
                            OSZ_8:   if (div_q_neg_q ? (div_quot_q > 32'h0000_0080) : (div_quot_q > 32'h0000_007F)) ferr = 1'b1;
                            OSZ_16:  if (div_q_neg_q ? (div_quot_q > 32'h0000_8000) : (div_quot_q > 32'h0000_7FFF)) ferr = 1'b1;
                            default: if (div_q_neg_q ? (div_quot_q > 32'h8000_0000) : (div_quot_q > 32'h7FFF_FFFF)) ferr = 1'b1;
                        endcase
                        if (div_q_neg_q) fq = -div_quot_q;
                        if (div_r_neg_q) fr = -div_rem_q[31:0];
                    end
                    div_out_err_q <= ferr;
                    case (div_sz_q)
                        OSZ_8:   begin div_quot_q <= {16'd0, fr[7:0], fq[7:0]}; div_rem_q <= 33'd0;                   end
                        OSZ_16:  begin div_quot_q <= {16'd0, fq[15:0]};         div_rem_q <= {17'd0, fr[15:0]};       end
                        default: begin div_quot_q <= fq;                        div_rem_q <= {1'b0, fr};              end
                    endcase
                    div_st_q <= DIV_FIN;
                end

                DIV_FIN: begin
                    div_st_q <= DIV_IDLE;
                end

                default: div_st_q <= DIV_IDLE;
            endcase
        end
    end

endmodule
