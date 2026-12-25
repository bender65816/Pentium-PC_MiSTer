// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Compact 3-stage pipelined IEEE-754 / x87 dynamic CW.PC (24/53/64-bit) & CW.RC rounder
// with Stage 0 input register, pre-decoded format bounds, and FMT_RINT integer mode.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_round
    import fpu_00_pkg::*;
(
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    input  fp_preround_t in,
    input  logic [1:0]   pc,
    input  logic [1:0]   rc,
    input  logic [1:0]   fmt_mode,
    input  logic         om_mask,
    input  logic         um_mask,

    output logic         out_valid,
    output logic [79:0]  res_fp80,
    output logic [63:0]  res_fp64,
    output logic [31:0]  res_fp32,
    output fp_exc_t      exc_out,
    output logic         c1_out,
    output logic         rint_ovf_out
);

    // Stage 0: Input isolation & pre-decoded format bounds
    logic               s0_valid_q;
    fp_preround_t       s0_in_q;
    logic [1:0]         s0_epc_q, s0_rc_q, s0_fmt_q;
    logic signed [17:0] s0_min_e_q, s0_max_e_q;
    logic               s0_om_q, s0_um_q;

    // Stage 1: Format bounds + 67-bit sticky right-shift
    logic               s1_valid_q;
    logic               s1_sign_q, s1_is_zero_q, s1_is_inf_q, s1_is_nan_q;
    fp_exc_t            s1_exc_q;
    logic [1:0]         s1_eff_pc_q, s1_rc_q, s1_fmt_q;
    logic               s1_om_q, s1_um_q, s1_is_tiny_q, s1_rint_ovf_q;
    logic signed [17:0] s1_min_exp_q, s1_max_exp_q, s1_exp_adj_q;
    logic [63:0]        s1_sig_q;
    logic               s1_g_q, s1_r_q, s1_s_q;

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            s0_valid_q <= 1'b0;
            s1_valid_q <= 1'b0;
            out_valid  <= 1'b0;
        end else begin
            s0_valid_q <= req_valid;
            s1_valid_q <= s0_valid_q;
            out_valid  <= s1_valid_q;
        end
    end

    // Reset-free datapath registers
    always_ff @(posedge clk_cpu) begin
        s0_in_q  <= in;
        s0_rc_q  <= rc;
        s0_fmt_q <= fmt_mode;
        s0_om_q  <= om_mask;
        s0_um_q  <= um_mask;
        case (fmt_mode)
            FMT_SGL32: begin s0_min_e_q <= 18'sd16257; s0_max_e_q <= 18'sd16510; s0_epc_q <= PC_24; end
            FMT_DBL64: begin s0_min_e_q <= 18'sd15361; s0_max_e_q <= 18'sd17406; s0_epc_q <= PC_53; end
            FMT_RINT:  begin s0_min_e_q <= 18'sd16446; s0_max_e_q <= 18'sd16446; s0_epc_q <= PC_64; end
            default: begin
                s0_min_e_q <= 18'sd1;
                s0_max_e_q <= 18'sd32766;
                s0_epc_q   <= (pc == PC_24) ? PC_24 : ((pc == PC_53) ? PC_53 : PC_64);
            end
        endcase

        if (s0_valid_q) begin
            logic signed [17:0] sh_diff, exp_sub_min, exp_a;
            logic               tiny, rovf;
            logic [6:0]         sh_raw;
            logic [66:0]        vec_in, vec_rsh, vec_sh;

            sh_diff     = s0_min_e_q - s0_in_q.exp;
            exp_sub_min = s0_in_q.exp - s0_min_e_q;
            rovf        = (s0_fmt_q == FMT_RINT) &&
                          (s0_in_q.is_inf || s0_in_q.is_nan || (!s0_in_q.is_zero && (s0_in_q.exp > 18'sd16446)));
            tiny        = (!s0_in_q.is_zero && !s0_in_q.is_inf && !s0_in_q.is_nan) && exp_sub_min[17];
            vec_in      = {s0_in_q.sig, s0_in_q.g, s0_in_q.r, s0_in_q.s};
            sh_raw      = {(|sh_diff[16:7]) ? 2'b11 : sh_diff[6:5], sh_diff[4:0]};
            vec_rsh     = rshift67_sticky(vec_in, sh_raw);

            if (tiny && !s0_um_q && (s0_fmt_q == FMT_EXT80)) begin
                exp_a  = s0_in_q.exp + 18'sd24576;
                vec_sh = vec_in;
            end else if (tiny) begin
                vec_sh = vec_rsh;
                exp_a  = s0_min_e_q - 18'sd1;
            end else begin
                exp_a  = s0_in_q.exp;
                vec_sh = vec_in;
            end

            s1_sign_q     <= s0_in_q.sign;
            s1_is_zero_q  <= s0_in_q.is_zero;
            s1_is_inf_q   <= s0_in_q.is_inf;
            s1_is_nan_q   <= s0_in_q.is_nan;
            s1_exc_q      <= s0_in_q.exc;
            s1_eff_pc_q   <= s0_epc_q;
            s1_rc_q       <= s0_rc_q;
            s1_fmt_q      <= s0_fmt_q;
            s1_om_q       <= s0_om_q;
            s1_um_q       <= s0_um_q;
            s1_is_tiny_q  <= tiny;
            s1_rint_ovf_q <= rovf;
            s1_min_exp_q  <= s0_min_e_q;
            s1_max_exp_q  <= s0_max_e_q;
            s1_exp_adj_q  <= exp_a;
            s1_sig_q      <= vec_sh[66:3];
            s1_g_q        <= vec_sh[2];
            s1_r_q        <= vec_sh[1];
            s1_s_q        <= vec_sh[0];
        end
    end

    logic [63:0]        s1_sig_masked_c, s1_inc_val_c, s1_max_sig_pc_c;
    logic               s1_inexact_c, s1_round_inc_c, s1_tiny_sub_c, s1_lt_min_base_c, s1_lt_min_p1_c;
    logic signed [17:0] s1_exp_p1_c;
    logic [14:0]        s1_wrap_base_c, s1_wrap_p1_c;
    (* keep = 1 *) logic s1_ovf_base_c, s1_ovf_p1_c;

    always_comb begin
        logic lsb_bit, g_bit, r_bit, s_bit;

        case (s1_eff_pc_q)
            PC_24: begin
                s1_sig_masked_c = {s1_sig_q[63:40], 40'd0};
                lsb_bit         = s1_sig_q[40]; g_bit = s1_sig_q[39]; r_bit = s1_sig_q[38];
                s_bit           = (|s1_sig_q[37:0]) | s1_g_q | s1_r_q | s1_s_q;
                s1_inc_val_c    = 64'h0000_0100_0000_0000;
                s1_max_sig_pc_c = 64'hFFFF_FF00_0000_0000;
            end
            PC_53: begin
                s1_sig_masked_c = {s1_sig_q[63:11], 11'd0};
                lsb_bit         = s1_sig_q[11]; g_bit = s1_sig_q[10]; r_bit = s1_sig_q[9];
                s_bit           = (|s1_sig_q[8:0]) | s1_g_q | s1_r_q | s1_s_q;
                s1_inc_val_c    = 64'h0000_0000_0000_0800;
                s1_max_sig_pc_c = 64'hFFFF_FFFF_FFFF_F800;
            end
            default: begin
                s1_sig_masked_c = s1_sig_q;
                lsb_bit         = s1_sig_q[0]; g_bit = s1_g_q; r_bit = s1_r_q; s_bit = s1_s_q;
                s1_inc_val_c    = 64'h0000_0000_0000_0001;
                s1_max_sig_pc_c = 64'hFFFF_FFFF_FFFF_FFFF;
            end
        endcase

        s1_inexact_c = g_bit | r_bit | s_bit;
        case (s1_rc_q)
            RC_RN: s1_round_inc_c = g_bit & (r_bit | s_bit | lsb_bit);
            RC_RD: s1_round_inc_c = s1_sign_q & s1_inexact_c;
            RC_RU: s1_round_inc_c = (~s1_sign_q) & s1_inexact_c;
            RC_RZ: s1_round_inc_c = 1'b0;
        endcase

        // Parallel 18-bit exponent bounds (decoupled from 65-bit significand carry chain).
        s1_tiny_sub_c    = s1_is_tiny_q && (s1_um_q || (s1_fmt_q != FMT_EXT80));
        s1_exp_p1_c      = s1_exp_adj_q + 18'sd1;
        s1_ovf_base_c    = (s1_exp_adj_q > s1_max_exp_q);
        s1_ovf_p1_c      = (s1_exp_p1_c > s1_max_exp_q);
        s1_lt_min_base_c = (s1_exp_adj_q < s1_min_exp_q);
        s1_lt_min_p1_c   = (s1_exp_p1_c < s1_min_exp_q);
        s1_wrap_base_c   = s1_exp_adj_q[14:0] - 15'd24576;
        s1_wrap_p1_c     = s1_exp_p1_c[14:0] - 15'd24576;
    end

    always_ff @(posedge clk_cpu) begin
        if (s1_valid_q) begin
            logic [64:0] sig_sum;
            logic [63:0] sig_post;
            logic        is_ovf, ovf_to_inf;
            logic [14:0] exp_wrap15, exp80_f;
            fp_exc_t     exc_n;

            sig_sum      = {1'b0, s1_sig_masked_c} + (s1_round_inc_c ? {1'b0, s1_inc_val_c} : 65'd0);
            exc_n        = s1_exc_q;
            c1_out       <= 1'b0;
            rint_ovf_out <= 1'b0;

            if (s1_fmt_q == FMT_RINT) begin
                if (s1_rint_ovf_q) begin
                    rint_ovf_out <= 1'b1;
                    res_fp80     <= {s1_sign_q, s1_exp_adj_q[14:0], s1_sig_q};
                end else if (s1_is_zero_q) begin
                    res_fp80 <= {s1_sign_q, 79'd0};
                end else if (sig_sum[64]) begin
                    rint_ovf_out <= 1'b1;
                    exc_n.pe     = exc_n.pe | s1_inexact_c;
                    c1_out       <= s1_round_inc_c;
                    res_fp80     <= {s1_sign_q, 15'd16447, 64'h8000_0000_0000_0000};
                end else begin
                    exc_n.pe = exc_n.pe | s1_inexact_c;
                    c1_out   <= s1_round_inc_c;
                    res_fp80 <= {s1_sign_q, 15'd0, sig_sum[63:0]};
                end
            end else if (s1_is_nan_q) begin
                res_fp80 <= {s1_sign_q, s1_exp_adj_q[14:0], s1_sig_q};
            end else if (s1_is_inf_q) begin
                res_fp80 <= {s1_sign_q, 15'h7FFF, 64'h8000_0000_0000_0000};
            end else if (s1_is_zero_q) begin
                res_fp80 <= {s1_sign_q, 79'd0};
            end else begin
                if (s1_tiny_sub_c) begin
                    sig_post   = sig_sum[63:0];
                    is_ovf     = 1'b0;
                    exp_wrap15 = 15'd0;
                    exp80_f    = sig_sum[63] ? s1_min_exp_q[14:0] : 15'd0;
                end else if (sig_sum[64]) begin
                    sig_post   = 64'h8000_0000_0000_0000;
                    is_ovf     = s1_ovf_p1_c;
                    exp_wrap15 = s1_wrap_p1_c;
                    exp80_f    = s1_lt_min_p1_c ? 15'd0 : s1_exp_p1_c[14:0];
                end else begin
                    sig_post   = sig_sum[63:0];
                    is_ovf     = s1_ovf_base_c;
                    exp_wrap15 = s1_wrap_base_c;
                    exp80_f    = s1_lt_min_base_c ? 15'd0 : s1_exp_adj_q[14:0];
                end

                ovf_to_inf = (s1_rc_q == RC_RN) ||
                             ((s1_rc_q == RC_RU) && !s1_sign_q) ||
                             ((s1_rc_q == RC_RD) && s1_sign_q);

                if (is_ovf) begin
                    exc_n.oe = 1'b1;
                    if (s1_om_q) begin
                        exc_n.pe = 1'b1;
                        c1_out   <= ovf_to_inf;
                        if (ovf_to_inf) res_fp80 <= {s1_sign_q, 15'h7FFF, 64'h8000_0000_0000_0000};
                        else            res_fp80 <= {s1_sign_q, s1_max_exp_q[14:0], s1_max_sig_pc_c};
                    end else begin
                        exc_n.pe = exc_n.pe | s1_inexact_c;
                        c1_out   <= s1_round_inc_c;
                        res_fp80 <= {s1_sign_q, exp_wrap15, sig_post};
                    end
                end else begin
                    if (s1_is_tiny_q && (!s1_um_q || s1_inexact_c)) exc_n.ue = 1'b1;
                    exc_n.pe = exc_n.pe | s1_inexact_c;
                    c1_out   <= s1_round_inc_c;
                    res_fp80 <= {s1_sign_q, exp80_f, sig_post};
                end
            end
            exc_out <= exc_n;
        end
    end

    always_comb begin
        logic [14:0] e80, e64_t, e32_t;
        e80   = res_fp80[78:64];
        e64_t = e80 - 15'd15360;
        e32_t = e80 - 15'd16256;
        if (e80 == 15'h7FFF) begin
            if (res_fp80[62:0] == 63'd0) begin
                res_fp64 = {res_fp80[79], 11'h7FF, 52'd0};
                res_fp32 = {res_fp80[79], 8'hFF,  23'd0};
            end else begin
                res_fp64 = {res_fp80[79], 11'h7FF, 1'b1, res_fp80[61:11]};
                res_fp32 = {res_fp80[79], 8'hFF,  1'b1, res_fp80[61:40]};
            end
        end else if (e80 == 15'd0) begin
            res_fp64 = {res_fp80[79], 11'd0, res_fp80[62:11]};
            res_fp32 = {res_fp80[79], 8'd0,  res_fp80[62:40]};
        end else begin
            res_fp64 = {res_fp80[79], e64_t[10:0], res_fp80[62:11]};
            res_fp32 = {res_fp80[79], e32_t[7:0],  res_fp80[62:40]};
        end
    end

endmodule
