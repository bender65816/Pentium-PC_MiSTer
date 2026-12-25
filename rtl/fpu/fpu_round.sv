// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Compact 3-stage pipelined IEEE-754 / x87 dynamic CW.PC (24/53/64-bit) & CW.RC rounder
// with Stage 0 input register, pre-decoded format bounds, and FMT_RINT integer mode.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_round
    import fpu_00_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    input  fp_preround_t in,
    input  logic [1:0]   in_src_sel,
    input  logic signed [17:0] in_exp_add,
    input  logic signed [17:0] in_exp_mul,
    input  logic signed [17:0] in_exp_div,
    input  logic signed [17:0] in_exp_exec,
    input  logic signed [17:0] in_exp_exec_alt,
    input  logic         in_exec_use_alt,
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

    // Stage 0: Input isolation & pre-decoded format bounds (zero Stage-0 carry chains)
    logic               s0_valid_q;
    fp_preround_t       s0_in_q;
    logic [1:0]         s0_epc_q, s0_rc_q, s0_fmt_q;
    logic signed [17:0] s0_min_e_q, s0_max_e_q;
    logic               s0_om_q, s0_um_q;
    (* maxfan = 16 *) logic [6:0] s0_sh_raw_q;
    logic               s0_tiny_q, s0_rovf_q;

    // Stage 1: Format bounds + 67-bit sticky right-shift (+ pre-reduced PC24/PC53 sticky under DOS_ULTIMATE)
    logic               s1_valid_q;
    logic               s1_sign_q, s1_is_zero_q, s1_is_inf_q, s1_is_nan_q;
    fp_exc_t            s1_exc_q;
    logic [1:0]         s1_eff_pc_q, s1_rc_q, s1_fmt_q;
    logic               s1_om_q, s1_um_q, s1_is_tiny_q, s1_rint_ovf_q;
    logic signed [17:0] s1_min_exp_q, s1_max_exp_q, s1_exp_adj_q;
    logic [63:0]        s1_sig_q;
    logic               s1_g_q, s1_r_q, s1_s_q, s1_s_pc24_q, s1_s_pc53_q;

    logic signed [17:0] in_min_e_c, in_max_e_c;
    logic [1:0]         in_epc_c;
    logic [6:0]         in_sh_raw_c;
    logic               in_tiny_c, in_rovf_c;

    function automatic logic [6:0] clamp_sh7(input logic signed [17:0] d);
        return {(|d[16:7]) ? 2'b11 : d[6:5], d[4:0]};
    endfunction

    function automatic logic prefix_or64(input logic [63:0] x, input logic [6:0] sh);
        logic [7:0] oct_nz, full_m, sel_oct, part_m;
        for (int g = 0; g < 8; g = g + 1) begin
            oct_nz[g] = |x[8*g +: 8];
        end
        case (sh[5:3])
            3'd0: begin full_m = 8'h00; sel_oct = x[7:0];   end
            3'd1: begin full_m = 8'h01; sel_oct = x[15:8];  end
            3'd2: begin full_m = 8'h03; sel_oct = x[23:16]; end
            3'd3: begin full_m = 8'h07; sel_oct = x[31:24]; end
            3'd4: begin full_m = 8'h0F; sel_oct = x[39:32]; end
            3'd5: begin full_m = 8'h1F; sel_oct = x[47:40]; end
            3'd6: begin full_m = 8'h3F; sel_oct = x[55:48]; end
            3'd7: begin full_m = 8'h7F; sel_oct = x[63:56]; end
        endcase
        case (sh[2:0])
            3'd0: part_m = 8'h00;
            3'd1: part_m = 8'h01;
            3'd2: part_m = 8'h03;
            3'd3: part_m = 8'h07;
            3'd4: part_m = 8'h0F;
            3'd5: part_m = 8'h1F;
            3'd6: part_m = 8'h3F;
            3'd7: part_m = 8'h7F;
        endcase
        return sh[6] ? (|oct_nz) : ((|(oct_nz & full_m)) | (|(sel_oct & part_m)));
    endfunction

    always_comb begin
        logic signed [17:0] d_add, d_mul, d_div, d_exec, d_exec_a, d_exec_b;
        logic signed [17:0] s_add, s_mul, s_div, s_exec, s_exec_a, s_exec_b;
        logic               lt_min_sel;
        case (fmt_mode)
            FMT_SGL32: begin in_min_e_c = 18'sd16257; in_max_e_c = 18'sd16510; in_epc_c = PC_24; end
            FMT_DBL64: begin in_min_e_c = 18'sd15361; in_max_e_c = 18'sd17406; in_epc_c = PC_53; end
            FMT_RINT:  begin in_min_e_c = 18'sd16446; in_max_e_c = 18'sd16446; in_epc_c = PC_64; end
            default: begin
                in_min_e_c = 18'sd1;
                in_max_e_c = 18'sd32766;
                in_epc_c   = (pc == PC_24) ? PC_24 : ((pc == PC_53) ? PC_53 : PC_64);
            end
        endcase
        // Pre-subtract per source BEFORE the 4:1 in_src_sel mux (and pre-subtract both normal & m_de_q
        // FST exponents in parallel so m_de_q/m_is_fst_q select AFTER the 18-bit carry chain).
        d_add    = 18'sd1     - in_exp_add;
        d_mul    = 18'sd1     - in_exp_mul;
        d_div    = 18'sd1     - in_exp_div;
        d_exec_a = in_min_e_c - in_exp_exec;
        d_exec_b = in_min_e_c - in_exp_exec_alt;
        d_exec   = (DOS_ULTIMATE && in_exec_use_alt) ? d_exec_b : d_exec_a;
        s_add    = in_exp_add  - 18'sd1;
        s_mul    = in_exp_mul  - 18'sd1;
        s_div    = in_exp_div  - 18'sd1;
        s_exec_a = in_exp_exec     - in_min_e_c;
        s_exec_b = in_exp_exec_alt - in_min_e_c;
        s_exec   = (DOS_ULTIMATE && in_exec_use_alt) ? s_exec_b : s_exec_a;

        case (in_src_sel)
            2'd0:    begin in_sh_raw_c = clamp_sh7(d_add);  lt_min_sel = s_add[17];  end
            2'd1:    begin in_sh_raw_c = clamp_sh7(d_mul);  lt_min_sel = s_mul[17];  end
            2'd2:    begin in_sh_raw_c = clamp_sh7(d_div);  lt_min_sel = s_div[17];  end
            default: begin in_sh_raw_c = clamp_sh7(d_exec); lt_min_sel = s_exec[17]; end
        endcase
        in_tiny_c = (!in.is_zero && !in.is_inf && !in.is_nan) && lt_min_sel;
        in_rovf_c = (fmt_mode == FMT_RINT) &&
                    (in.is_inf || in.is_nan || (!in.is_zero && (in_exp_exec > 18'sd16446)));
    end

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
        s0_in_q     <= in;
        s0_rc_q     <= rc;
        s0_fmt_q    <= fmt_mode;
        s0_om_q     <= om_mask;
        s0_um_q     <= um_mask;
        s0_min_e_q  <= in_min_e_c;
        s0_max_e_q  <= in_max_e_c;
        s0_epc_q    <= in_epc_c;
        s0_sh_raw_q <= in_sh_raw_c;
        s0_tiny_q   <= in_tiny_c;
        s0_rovf_q   <= in_rovf_c;

        if (s0_valid_q) begin
            logic signed [17:0] sh_diff, exp_sub_min, exp_a;
            logic               tiny, rovf, use_rsh, base_s24, base_s53, rsh_s24_hi, rsh_s53_hi;
            logic [6:0]         sh_raw;
            logic [66:0]        vec_in, vec_rsh, vec_sh;

            sh_diff     = DOS_ULTIMATE ? 18'sd0 : (s0_min_e_q - s0_in_q.exp);
            exp_sub_min = DOS_ULTIMATE ? 18'sd0 : (s0_in_q.exp - s0_min_e_q);
            rovf        = DOS_ULTIMATE ? s0_rovf_q :
                          ((s0_fmt_q == FMT_RINT) &&
                           (s0_in_q.is_inf || s0_in_q.is_nan || (!s0_in_q.is_zero && (s0_in_q.exp > 18'sd16446))));
            tiny        = DOS_ULTIMATE ? s0_tiny_q :
                          ((!s0_in_q.is_zero && !s0_in_q.is_inf && !s0_in_q.is_nan) && exp_sub_min[17]);
            vec_in      = {s0_in_q.sig, s0_in_q.g, s0_in_q.r, s0_in_q.s};
            sh_raw      = DOS_ULTIMATE ? s0_sh_raw_q :
                          {(|sh_diff[16:7]) ? 2'b11 : sh_diff[6:5], sh_diff[4:0]};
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

            use_rsh     = tiny && (s0_um_q || (s0_fmt_q != FMT_EXT80));
            base_s24    = |vec_in[40:0];
            base_s53    = |vec_in[11:0];
            rsh_s24_hi  = prefix_or64({38'd0, vec_in[66:41]}, sh_raw);
            rsh_s53_hi  = prefix_or64({9'd0,  vec_in[66:12]}, sh_raw);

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
            s1_s_pc24_q   <= DOS_ULTIMATE ? (base_s24 | (use_rsh & rsh_s24_hi)) : ((|vec_sh[40:3]) | (|vec_sh[2:0]));
            s1_s_pc53_q   <= DOS_ULTIMATE ? (base_s53 | (use_rsh & rsh_s53_hi)) : ((|vec_sh[11:3]) | (|vec_sh[2:0]));
        end
    end

    wire               r2_sign     = s1_sign_q;
    wire               r2_is_zero  = s1_is_zero_q;
    wire               r2_is_inf   = s1_is_inf_q;
    wire               r2_is_nan   = s1_is_nan_q;
    fp_exc_t           r2_exc;
    assign             r2_exc      = s1_exc_q;
    wire [1:0]         r2_eff_pc   = s1_eff_pc_q;
    wire [1:0]         r2_rc       = s1_rc_q;
    wire [1:0]         r2_fmt      = s1_fmt_q;
    wire               r2_om       = s1_om_q;
    wire               r2_um       = s1_um_q;
    wire               r2_is_tiny  = s1_is_tiny_q;
    wire               r2_rint_ovf = s1_rint_ovf_q;
    wire signed [17:0] r2_min_exp  = s1_min_exp_q;
    wire signed [17:0] r2_max_exp  = s1_max_exp_q;
    wire signed [17:0] r2_exp_adj  = s1_exp_adj_q;
    wire [63:0]        r2_sig      = s1_sig_q;
    wire               r2_g        = s1_g_q;
    wire               r2_r        = s1_r_q;
    wire               r2_s        = s1_s_q;
    wire               rnd_s2_fire = s1_valid_q;

    logic [63:0]        s1_sig_masked_c, s1_inc_val_c, s1_max_sig_pc_c;
    logic               s1_inexact_c, s1_round_inc_c, s1_tiny_sub_c, s1_lt_min_base_c, s1_lt_min_p1_c;
    logic signed [17:0] s1_exp_p1_c;
    logic [14:0]        s1_wrap_base_c, s1_wrap_p1_c;
    (* keep = 1 *) logic s1_ovf_base_c, s1_ovf_p1_c;

    always_comb begin
        logic lsb_bit, g_bit, r_bit, s_bit;

        case (r2_eff_pc)
            PC_24: begin
                s1_sig_masked_c = {r2_sig[63:40], 40'd0};
                lsb_bit         = r2_sig[40]; g_bit = r2_sig[39]; r_bit = r2_sig[38];
                s_bit           = DOS_ULTIMATE ? s1_s_pc24_q : ((|r2_sig[37:0]) | r2_g | r2_r | r2_s);
                s1_inc_val_c    = 64'h0000_0100_0000_0000;
                s1_max_sig_pc_c = 64'hFFFF_FF00_0000_0000;
            end
            PC_53: begin
                s1_sig_masked_c = {r2_sig[63:11], 11'd0};
                lsb_bit         = r2_sig[11]; g_bit = r2_sig[10]; r_bit = r2_sig[9];
                s_bit           = DOS_ULTIMATE ? s1_s_pc53_q : ((|r2_sig[8:0]) | r2_g | r2_r | r2_s);
                s1_inc_val_c    = 64'h0000_0000_0000_0800;
                s1_max_sig_pc_c = 64'hFFFF_FFFF_FFFF_F800;
            end
            default: begin
                s1_sig_masked_c = r2_sig;
                lsb_bit         = r2_sig[0]; g_bit = r2_g; r_bit = r2_r; s_bit = r2_s;
                s1_inc_val_c    = 64'h0000_0000_0000_0001;
                s1_max_sig_pc_c = 64'hFFFF_FFFF_FFFF_FFFF;
            end
        endcase

        s1_inexact_c = g_bit | r_bit | s_bit;
        case (r2_rc)
            RC_RN: s1_round_inc_c = g_bit & (r_bit | s_bit | lsb_bit);
            RC_RD: s1_round_inc_c = r2_sign & s1_inexact_c;
            RC_RU: s1_round_inc_c = (~r2_sign) & s1_inexact_c;
            RC_RZ: s1_round_inc_c = 1'b0;
        endcase

        // Parallel 18-bit exponent bounds (decoupled from 65-bit significand carry chain).
        s1_tiny_sub_c    = r2_is_tiny && (r2_um || (r2_fmt != FMT_EXT80));
        s1_exp_p1_c      = r2_exp_adj + 18'sd1;
        s1_ovf_base_c    = (r2_exp_adj > r2_max_exp);
        s1_ovf_p1_c      = (s1_exp_p1_c > r2_max_exp);
        s1_lt_min_base_c = (r2_exp_adj < r2_min_exp);
        s1_lt_min_p1_c   = (s1_exp_p1_c < r2_min_exp);
        s1_wrap_base_c   = r2_exp_adj[14:0] - 15'd24576;
        s1_wrap_p1_c     = s1_exp_p1_c[14:0] - 15'd24576;
    end

    always_ff @(posedge clk_cpu) begin
        if (rnd_s2_fire) begin
            logic [64:0] sig_sum;
            logic [63:0] sig_post;
            logic        is_ovf, ovf_to_inf;
            logic [14:0] exp_wrap15, exp80_f;
            fp_exc_t     exc_n;

            sig_sum      = {1'b0, s1_sig_masked_c} + (s1_round_inc_c ? {1'b0, s1_inc_val_c} : 65'd0);
            exc_n        = r2_exc;
            c1_out       <= 1'b0;
            rint_ovf_out <= 1'b0;

            if (r2_fmt == FMT_RINT) begin
                if (r2_rint_ovf) begin
                    rint_ovf_out <= 1'b1;
                    res_fp80     <= {r2_sign, r2_exp_adj[14:0], r2_sig};
                end else if (r2_is_zero) begin
                    res_fp80 <= {r2_sign, 79'd0};
                end else if (sig_sum[64]) begin
                    rint_ovf_out <= 1'b1;
                    exc_n.pe     = exc_n.pe | s1_inexact_c;
                    c1_out       <= s1_round_inc_c;
                    res_fp80     <= {r2_sign, 15'd16447, 64'h8000_0000_0000_0000};
                end else begin
                    exc_n.pe = exc_n.pe | s1_inexact_c;
                    c1_out   <= s1_round_inc_c;
                    res_fp80 <= {r2_sign, 15'd0, sig_sum[63:0]};
                end
            end else if (r2_is_nan) begin
                res_fp80 <= {r2_sign, r2_exp_adj[14:0], r2_sig};
            end else if (r2_is_inf) begin
                res_fp80 <= {r2_sign, 15'h7FFF, 64'h8000_0000_0000_0000};
            end else if (r2_is_zero) begin
                res_fp80 <= {r2_sign, 79'd0};
            end else begin
                if (s1_tiny_sub_c) begin
                    sig_post   = sig_sum[63:0];
                    is_ovf     = 1'b0;
                    exp_wrap15 = 15'd0;
                    exp80_f    = sig_sum[63] ? r2_min_exp[14:0] : 15'd0;
                end else if (sig_sum[64]) begin
                    sig_post   = 64'h8000_0000_0000_0000;
                    is_ovf     = s1_ovf_p1_c;
                    exp_wrap15 = s1_wrap_p1_c;
                    exp80_f    = s1_lt_min_p1_c ? 15'd0 : s1_exp_p1_c[14:0];
                end else begin
                    sig_post   = sig_sum[63:0];
                    is_ovf     = s1_ovf_base_c;
                    exp_wrap15 = s1_wrap_base_c;
                    exp80_f    = s1_lt_min_base_c ? 15'd0 : r2_exp_adj[14:0];
                end

                ovf_to_inf = (r2_rc == RC_RN) ||
                             ((r2_rc == RC_RU) && !r2_sign) ||
                             ((r2_rc == RC_RD) && r2_sign);

                if (is_ovf) begin
                    exc_n.oe = 1'b1;
                    if (r2_om) begin
                        exc_n.pe = 1'b1;
                        c1_out   <= ovf_to_inf;
                        if (ovf_to_inf) res_fp80 <= {r2_sign, 15'h7FFF, 64'h8000_0000_0000_0000};
                        else            res_fp80 <= {r2_sign, r2_max_exp[14:0], s1_max_sig_pc_c};
                    end else begin
                        exc_n.pe = exc_n.pe | s1_inexact_c;
                        c1_out   <= s1_round_inc_c;
                        res_fp80 <= {r2_sign, exp_wrap15, sig_post};
                    end
                end else begin
                    if (r2_is_tiny && (!r2_um || s1_inexact_c)) exc_n.ue = 1'b1;
                    exc_n.pe = exc_n.pe | s1_inexact_c;
                    c1_out   <= s1_round_inc_c;
                    res_fp80 <= {r2_sign, exp80_f, sig_post};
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
