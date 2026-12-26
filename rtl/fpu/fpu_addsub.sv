// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Sequential 80-bit x87 floating-point Add/Sub core with radix-16/4/1 sticky
// alignment and normalization shifters and pre-decoded exponent flags.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_addsub
    import fpu_00_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    input  logic [79:0]  op_a,
    input  logic [79:0]  op_b,
    input  logic         is_sub,
    input  logic [1:0]   rc,

    output logic         out_valid,
    output fp_preround_t out_pre
);

    typedef enum logic [2:0] {
        AS_IDLE  = 3'd0,
        AS_PREP  = 3'd1,
        AS_ALIGN = 3'd2,
        AS_ADD   = 3'd3,
        AS_NORM  = 3'd4
    } astate_e;

    (* syn_encoding = "one-hot" *) astate_e st_q;
    logic               sa_q, sb_q, ea_z_q, eb_z_q, ea_max_q, eb_max_q, ma_lo_z_q, mb_lo_z_q, sig_a_lt_b_q;
    logic               eff_sub_q, res_sign_q, sum_ovf_q, nan_indef_q, out_v_q;
    logic [1:0]         rc_q, spec_q; // 0=norm, 1=zero, 2=inf, 3=nan
    logic [14:0]        ea_q, eb_q;   // Pre-adjusted effective exponents (denorm -> 1)
    logic signed [17:0] exp_q, exp_p1_q;
    (* maxfan = 16 *) logic [6:0] sh_q;
    logic [66:0]        big_q, small_q;
    fp_exc_t            exc_q;

    function automatic fp_class_e cls_fast(
        input logic ez,
        input logic emax,
        input logic m63,
        input logic m62,
        input logic m61_0_z
    );
        if (ez) begin
            if (!m63 && !m62 && m61_0_z) return CLS_ZERO;
            else                         return CLS_DENORM;
        end else if (emax) begin
            if (!m63)                    return CLS_UNSUP;
            else if (!m62 && m61_0_z)    return CLS_INF;
            else if (m62)                return CLS_QNAN;
            else                         return CLS_SNAN;
        end else begin
            if (!m63)                    return CLS_UNSUP;
            else                         return CLS_NORMAL;
        end
    endfunction

    fp_class_e   ca_p, cb_p;
    logic [15:0] ediff_ab, ediff_ba;
    logic [64:0] sig_diff;
    logic [6:0]  sh_ab, sh_ba, sh_sel;
    logic        ea_eq_eb, sig_a_lt_b, a_ge_b;
    logic [66:0] align_out_c, norm_next_c;
    logic [67:0] add_sum_c;
    logic signed [17:0] exp_p1_c;
    logic [4:0]  norm_step_c;

    always_comb begin
        ca_p        = cls_fast(ea_z_q, ea_max_q, big_q[66],   big_q[65],   DOS_ULTIMATE ? ma_lo_z_q : (big_q[64:3]   == 62'd0));
        cb_p        = cls_fast(eb_z_q, eb_max_q, small_q[66], small_q[65], DOS_ULTIMATE ? mb_lo_z_q : (small_q[64:3] == 62'd0));
        ediff_ab    = {1'b0, ea_q} - {1'b0, eb_q};
        ediff_ba    = {1'b0, eb_q} - {1'b0, ea_q};
        ea_eq_eb    = (ea_q == eb_q);
        sh_ab       = (|ediff_ab[14:7]) ? 7'd68 : ediff_ab[6:0];
        sh_ba       = (|ediff_ba[14:7]) ? 7'd68 : ediff_ba[6:0];
        sig_diff    = DOS_ULTIMATE ? 65'd0 : ({1'b0, big_q[66:3]} - {1'b0, small_q[66:3]});
        sig_a_lt_b  = DOS_ULTIMATE ? sig_a_lt_b_q : sig_diff[64];
        a_ge_b      = (~ediff_ab[15]) & ((~ea_eq_eb) | (~sig_a_lt_b));
        sh_sel      = a_ge_b ? sh_ab : sh_ba;
        align_out_c = DOS_ULTIMATE ? rshift67_sticky(small_q, sh_q) : 67'd0;

        add_sum_c   = eff_sub_q ? ({1'b0, big_q} - {1'b0, small_q})
                                : ({1'b0, big_q} + {1'b0, small_q});
        exp_p1_c    = exp_q + 18'sd1;

        if (small_q[66:51] == 16'd0) begin
            norm_step_c = 5'd16;
            norm_next_c = {small_q[50:0], 16'd0};
        end else if (small_q[66:63] == 4'd0) begin
            norm_step_c = 5'd4;
            norm_next_c = {small_q[62:0], 4'd0};
        end else begin
            norm_step_c = 5'd1;
            norm_next_c = {small_q[65:0], 1'b0};
        end
    end

    wire norm_hi16_z = (small_q[66:51] == 16'd0);
    wire norm_hi4_z  = (small_q[66:63] == 4'd0);

    // Resettable FSM control
    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            st_q    <= AS_IDLE;
            out_v_q <= 1'b0;
        end else begin
            out_v_q <= 1'b0;
            case (st_q)
                AS_IDLE: if (req_valid) st_q <= AS_PREP;

                AS_PREP: begin
                    if ((ca_p == CLS_QNAN) || (ca_p == CLS_SNAN) || (ca_p == CLS_UNSUP) ||
                        (cb_p == CLS_QNAN) || (cb_p == CLS_SNAN) || (cb_p == CLS_UNSUP) ||
                        (ca_p == CLS_INF)  || (cb_p == CLS_INF)  ||
                        ((ca_p == CLS_ZERO) && (cb_p == CLS_ZERO))) begin
                        out_v_q <= 1'b1;
                        st_q    <= AS_IDLE;
                    end else if (DOS_ULTIMATE) begin
                        if (ca_p == CLS_ZERO) begin
                            if (small_q[66]) begin out_v_q <= 1'b1; st_q <= AS_IDLE; end
                            else                   st_q    <= AS_NORM;
                        end else if (cb_p == CLS_ZERO) begin
                            if (big_q[66])   begin out_v_q <= 1'b1; st_q <= AS_IDLE; end
                            else                   st_q    <= AS_NORM;
                        end else if (sh_sel == 7'd0) begin
                            st_q <= AS_ADD;
                        end else begin
                            st_q <= AS_ALIGN;
                        end
                    end else if ((ca_p == CLS_ZERO) || (cb_p == CLS_ZERO)) begin
                        st_q <= AS_NORM;
                    end else if (sh_sel == 7'd0) begin
                        st_q <= AS_ADD;
                    end else begin
                        st_q <= AS_ALIGN;
                    end
                end

                AS_ALIGN: begin
                    if (DOS_ULTIMATE || (sh_q == 7'd16) || (sh_q == 7'd4) || (sh_q == 7'd1))
                        st_q <= AS_ADD;
                end

                AS_ADD: begin
                    if (DOS_ULTIMATE) begin
                        if (add_sum_c[67] || add_sum_c[66]) begin
                            out_v_q <= 1'b1;
                            st_q    <= AS_IDLE;
                        end else begin
                            st_q <= AS_NORM;
                        end
                    end else begin
                        st_q <= AS_NORM;
                    end
                end

                AS_NORM: begin
                    if (DOS_ULTIMATE) begin
                        if ((small_q == 67'd0) || norm_next_c[66]) begin
                            out_v_q <= 1'b1;
                            st_q    <= AS_IDLE;
                        end
                    end else if (sum_ovf_q || small_q[66] || (norm_hi16_z && sh_q[2])) begin
                        out_v_q <= 1'b1;
                        st_q    <= AS_IDLE;
                    end
                end

                default: st_q <= AS_IDLE;
            endcase
        end
    end

    // Reset-free datapath registers (unconditional AS_IDLE latch breaks req_valid fanout)
    always_ff @(posedge clk_cpu) begin
        case (st_q)
            AS_IDLE: begin
                logic a_ez, b_ez;
                a_ez        = (op_a[78:64] == 15'd0);
                b_ez        = (op_b[78:64] == 15'd0);
                sa_q        <= op_a[79];
                sb_q        <= op_b[79] ^ is_sub;
                ea_z_q      <= a_ez;
                eb_z_q      <= b_ez;
                ea_max_q    <= (op_a[78:64] == 15'h7FFF);
                eb_max_q    <= (op_b[78:64] == 15'h7FFF);
                ma_lo_z_q   <= DOS_ULTIMATE ? (op_a[61:0] == 62'd0) : 1'b0;
                mb_lo_z_q   <= DOS_ULTIMATE ? (op_b[61:0] == 62'd0) : 1'b0;
                ea_q        <= {op_a[78:65], op_a[64] | a_ez};
                eb_q        <= {op_b[78:65], op_b[64] | b_ez};
                big_q        <= {op_a[63:0], 3'b000};
                small_q      <= {op_b[63:0], 3'b000};
                sig_a_lt_b_q <= DOS_ULTIMATE ? (op_a[63:0] < op_b[63:0]) : 1'b0;
                rc_q         <= rc;
                spec_q      <= 2'd0;
                nan_indef_q <= 1'b0;
                exc_q       <= '0;
                sum_ovf_q   <= 1'b0;
            end

            AS_PREP: begin
                logic a_nan, b_nan, pick_b;
                a_nan  = (ca_p == CLS_QNAN) || (ca_p == CLS_SNAN);
                b_nan  = (cb_p == CLS_QNAN) || (cb_p == CLS_SNAN);
                pick_b = (!a_nan) || (b_nan && !a_ge_b);
                sh_q   <= 7'd0;

                if ((ca_p == CLS_UNSUP) || (cb_p == CLS_UNSUP)) begin
                    spec_q      <= 2'd3;
                    nan_indef_q <= 1'b1;
                    res_sign_q  <= 1'b1;
                    exp_q       <= 18'sd32767;
                    exc_q.ie    <= 1'b1;
                end else if (a_nan || b_nan) begin
                    spec_q     <= 2'd3;
                    res_sign_q <= pick_b ? sb_q : sa_q;
                    exp_q      <= 18'sd32767;
                    if (!pick_b) small_q <= big_q;
                    exc_q.ie   <= (ca_p == CLS_SNAN) || (cb_p == CLS_SNAN);
                end else if ((ca_p == CLS_INF) && (cb_p == CLS_INF)) begin
                    if (sa_q != sb_q) begin
                        spec_q      <= 2'd3;
                        nan_indef_q <= 1'b1;
                        res_sign_q  <= 1'b1;
                        exp_q       <= 18'sd32767;
                        exc_q.ie    <= 1'b1;
                    end else begin
                        spec_q     <= 2'd2;
                        res_sign_q <= sa_q;
                    end
                end else if (ca_p == CLS_INF) begin
                    spec_q <= 2'd2; res_sign_q <= sa_q; exc_q.de <= (cb_p == CLS_DENORM);
                end else if (cb_p == CLS_INF) begin
                    spec_q <= 2'd2; res_sign_q <= sb_q; exc_q.de <= (ca_p == CLS_DENORM);
                end else if ((ca_p == CLS_ZERO) && (cb_p == CLS_ZERO)) begin
                    spec_q <= 2'd1; res_sign_q <= (sa_q == sb_q) ? sa_q : (rc_q == RC_RD);
                end else if (ca_p == CLS_ZERO) begin
                    res_sign_q <= sb_q; exp_q <= {3'd0, eb_q}; exc_q.de <= (cb_p == CLS_DENORM);
                end else if (cb_p == CLS_ZERO) begin
                    res_sign_q <= sa_q; exp_q <= {3'd0, ea_q}; small_q <= big_q; exc_q.de <= (ca_p == CLS_DENORM);
                end else begin
                    eff_sub_q <= (sa_q != sb_q);
                    exc_q.de  <= (ca_p == CLS_DENORM) || (cb_p == CLS_DENORM);
                    sh_q      <= sh_sel;
                    if (a_ge_b) begin
                        res_sign_q <= sa_q;
                        exp_q      <= {3'd0, ea_q};
                    end else begin
                        res_sign_q <= sb_q;
                        exp_q      <= {3'd0, eb_q};
                        big_q      <= small_q;
                        small_q    <= big_q;
                    end
                end
            end

            AS_ALIGN: begin
                if (DOS_ULTIMATE) begin
                    small_q <= align_out_c;
                end else if (|sh_q[6:4]) begin
                    small_q <= {16'd0, small_q[66:17], small_q[16] | (|small_q[15:0])};
                    sh_q    <= sh_q - 7'd16;
                end else if (|sh_q[3:2]) begin
                    small_q <= {4'd0, small_q[66:5], small_q[4] | (|small_q[3:0])};
                    sh_q    <= sh_q - 7'd4;
                end else begin
                    small_q <= {1'b0, small_q[66:2], small_q[1] | small_q[0]};
                    sh_q    <= sh_q - 7'd1;
                end
            end

            AS_ADD: begin
                if (DOS_ULTIMATE) begin
                    {sum_ovf_q, small_q} <= add_sum_c;
                    exp_p1_q             <= exp_p1_c;
                end else begin
                    sh_q <= 7'd0;
                    if (eff_sub_q) {sum_ovf_q, small_q} <= {1'b0, big_q} - {1'b0, small_q};
                    else           {sum_ovf_q, small_q} <= {1'b0, big_q} + {1'b0, small_q};
                end
            end

            AS_NORM: begin
                if (DOS_ULTIMATE) begin
                    sum_ovf_q <= 1'b0;
                    if (small_q == 67'd0) begin
                        spec_q     <= 2'd1;
                        res_sign_q <= (rc_q == RC_RD);
                    end else begin
                        small_q <= norm_next_c;
                        exp_q   <= exp_q - $signed({13'd0, norm_step_c});
                    end
                end else if (sum_ovf_q) begin
                    sum_ovf_q <= 1'b0;
                    exp_q     <= exp_q + 18'sd1;
                    small_q   <= {1'b1, small_q[66:2], small_q[1] | small_q[0]};
                end else if (!small_q[66]) begin
                    if (norm_hi16_z) begin
                        if (sh_q[2]) begin
                            spec_q     <= 2'd1;
                            res_sign_q <= (rc_q == RC_RD);
                        end else begin
                            small_q <= {small_q[50:0], 16'd0};
                            exp_q   <= exp_q - 18'sd16;
                            sh_q    <= sh_q + 7'd1;
                        end
                    end else if (norm_hi4_z) begin
                        small_q <= {small_q[62:0], 4'd0};
                        exp_q   <= exp_q - 18'sd4;
                    end else begin
                        small_q <= {small_q[65:0], 1'b0};
                        exp_q   <= exp_q - 18'sd1;
                    end
                end
            end

            default: ;
        endcase
    end

    assign out_valid = out_v_q;

    always_comb begin
        out_pre         = '0;
        out_pre.sign    = res_sign_q;
        out_pre.exp     = (DOS_ULTIMATE && sum_ovf_q) ? exp_p1_q : exp_q;
        out_pre.exc     = exc_q;
        out_pre.is_zero = (spec_q == 2'd1);
        out_pre.is_inf  = (spec_q == 2'd2);
        out_pre.is_nan  = (spec_q == 2'd3);
        out_pre.sig     = (spec_q == 2'd3) ? {2'b11, nan_indef_q ? 62'd0 : small_q[64:3]} :
                          ((DOS_ULTIMATE && sum_ovf_q) ? {1'b1, small_q[66:4]} : small_q[66:3]);
        out_pre.g       = (spec_q == 2'd0) ? ((DOS_ULTIMATE && sum_ovf_q) ? small_q[3] : small_q[2]) : 1'b0;
        out_pre.r       = (spec_q == 2'd0) ? ((DOS_ULTIMATE && sum_ovf_q) ? small_q[2] : small_q[1]) : 1'b0;
        out_pre.s       = (spec_q == 2'd0) ? ((DOS_ULTIMATE && sum_ovf_q) ? (small_q[1] | small_q[0]) : small_q[0]) : 1'b0;
    end

endmodule
