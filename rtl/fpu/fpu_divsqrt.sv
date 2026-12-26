// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Compact non-blocking 2-bit/cycle FDIV / FDIVR / FSQRT engine with dynamic CW.PC
// early-out, raw ST_IDLE latch, and parallelized 2-step restoring radix-4 step.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_divsqrt
    import fpu_00_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    input  logic         req_defer_ops,
    input  logic         req_is_sqrt,
    input  logic [79:0]  op_a,
    input  logic [79:0]  op_b,
    input  logic [1:0]   pc,
    input  logic [1:0]   rc,
    input  logic [2:0]   dst_phys,
    input  logic         do_pop,
    input  logic         is_internal,

    output logic         busy,
    output logic         done_valid,
    input  logic         done_ack,
    output fp_preround_t res_pre,
    output logic [1:0]   res_pc,
    output logic [1:0]   res_rc,
    output logic [2:0]   res_dst_phys,
    output logic         res_do_pop,
    output logic         res_is_internal
);

    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_CLASSIFY = 3'd1,
        ST_NORM     = 3'd2,
        ST_SETUP    = 3'd3,
        ST_RUN      = 3'd4,
        ST_DONE     = 3'd5,
        ST_LOAD     = 3'd6
    } state_e;

    (* syn_encoding = "one-hot", maxfan = 16 *) state_e st_q;
    (* maxfan = 16 *) logic is_internal_q;
    logic               is_sqrt_q, do_pop_q, res_sign_q, b_sign_q;
    logic               nan_indef_q, nan_use_den_q, raw_ea_z_q, raw_ea_max_q, raw_eb_z_q, raw_eb_max_q;
    logic [3:0]         ra_nz4_q, db_nz4_q;
    logic [1:0]         pc_q, rc_q, spec_q;
    logic [2:0]         dst_phys_q;
    logic [5:0]         iter_q;
    logic [14:0]        raw_ea_q, raw_eb_q;
    logic signed [17:0] res_exp_q, ea_q, eb_q;
    fp_exc_t            exc_q;

    logic [63:0]        den_q, rad_q;
    logic [65:0]        m3_q;
    logic [65:0]        rem_q;
    logic [64:0]        q_q;

    assign busy            = (st_q != ST_IDLE);
    assign done_valid      = (st_q == ST_DONE);
    assign res_pc          = pc_q;
    assign res_rc          = rc_q;
    assign res_dst_phys    = dst_phys_q;
    assign res_do_pop      = do_pop_q;
    assign res_is_internal = is_internal_q;

    // Parallelized restoring radix-4 step (1-carry-chain with m3_q under DOS_ULTIMATE)
    logic [67:0] r1, s1, r2_0, s2_0, r2_1, s2_1;
    logic [68:0] d1, d2_0, d2_1;
    logic [65:0] rem_next;
    logic        b1, b0, use_setup_r;
    logic [1:0]  q_digit;

    always_comb begin
        use_setup_r = (st_q != ST_RUN);
        r1          = use_setup_r ? {4'b0000, rad_q} : {rem_q, is_sqrt_q ? rad_q[63:62] : 2'b00};
        s1          = use_setup_r ? {4'b0000, den_q} :
                      (is_sqrt_q  ? {2'b00, q_q[63:0], 2'b01} : {3'b000, den_q, 1'b0});
        d1          = {1'b0, r1} - {1'b0, s1};
        b1          = ~d1[68];

        if (DOS_ULTIMATE) begin
            r2_0 = use_setup_r ? {3'b000, rad_q, 1'b0} :
                   (is_sqrt_q  ? {rem_q[63:0], rad_q[63:60]} : {2'b00, rem_q[63:0], 2'b00});
            s2_0 = (!use_setup_r && is_sqrt_q) ? {2'b00, q_q[62:0], 3'b001} : {4'b0000, den_q};
            d2_0 = {1'b0, r2_0} - {1'b0, s2_0};

            r2_1 = is_sqrt_q ? {rem_q[63:0], rad_q[63:60]} : {2'b00, rem_q[63:0], 2'b00};
            s2_1 = is_sqrt_q ? {m3_q[64:0], 3'b001}        : {2'b00, m3_q};
            d2_1 = {1'b0, r2_1} - {1'b0, s2_1};

            if (b1) begin
                b0       = ~d2_1[68];
                rem_next = b0 ? d2_1[65:0] : (is_sqrt_q ? {d1[63:0], rad_q[61:60]} : d1[65:0]);
            end else begin
                b0       = ~d2_0[68];
                rem_next = b0 ? d2_0[65:0] : r2_0[65:0];
            end
        end else begin
            r2_0 = use_setup_r ? {3'b000, rad_q, 1'b0} :
                   (is_sqrt_q  ? {r1[65:0], rad_q[61:60]} : {2'b00, r1[65:0]});
            s2_0 = (!use_setup_r && is_sqrt_q) ? {2'b00, q_q[62:0], 3'b001} : {4'b0000, den_q};
            d2_0 = {1'b0, r2_0} - {1'b0, s2_0};

            r2_1 = is_sqrt_q ? {d1[65:0], rad_q[61:60]} : {2'b00, d1[65:0]};
            s2_1 = is_sqrt_q ? {2'b00, q_q[62:0], 3'b101} : {4'b0000, den_q};
            d2_1 = {1'b0, r2_1} - {1'b0, s2_1};

            if (b1) begin
                b0       = ~d2_1[68];
                rem_next = b0 ? d2_1[65:0] : r2_1[65:0];
            end else begin
                b0       = ~d2_0[68];
                rem_next = b0 ? d2_0[65:0] : r2_0[65:0];
            end
        end
        q_digit = {b1, b0};
    end

    always_comb begin
        logic rem_nz;
        rem_nz       = (rem_q != 66'd0) || (is_sqrt_q && (rad_q != 64'd0));
        res_pre      = '0;
        res_pre.sign = res_sign_q;
        res_pre.exp  = (DOS_ULTIMATE && (spec_q == 2'd3)) ? 18'sd32767 : res_exp_q;
        res_pre.exc  = exc_q;
        if (spec_q == 2'd3) begin
            res_pre.is_nan = 1'b1;
            res_pre.sig    = {2'b11, nan_indef_q ? 62'd0 : (nan_use_den_q ? den_q[61:0] : rad_q[61:0])};
        end else if (spec_q == 2'd2) begin
            res_pre.is_inf = 1'b1;
        end else if (spec_q == 2'd1) begin
            res_pre.is_zero = 1'b1;
        end else begin
            case (pc_q)
                PC_24:   begin res_pre.sig = {q_q[24:0], 39'd0}; res_pre.s = rem_nz; end
                PC_53:   begin res_pre.sig = {q_q[54:0], 9'd0};  res_pre.s = rem_nz; end
                default: begin res_pre.sig = q_q[64:1]; res_pre.g = q_q[0]; res_pre.s = rem_nz; end
            endcase
        end
    end

    function automatic fp_class_e cls_div_fast(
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

    fp_class_e ca_cls, cb_cls;
    always_comb begin
        if (DOS_ULTIMATE) begin
            ca_cls = cls_div_fast(raw_ea_z_q, raw_ea_max_q, rad_q[63], rad_q[62], (ra_nz4_q == 4'd0));
            cb_cls = cls_div_fast(raw_eb_z_q, raw_eb_max_q, den_q[63], den_q[62], (db_nz4_q == 4'd0));
        end else begin
            ca_cls = fp80_classify({res_sign_q, raw_ea_q, rad_q});
            cb_cls = fp80_classify({b_sign_q,   raw_eb_q, den_q});
        end
    end

    wire signed [17:0] unb_e_w       = ea_q - 18'sd16383;
    wire signed [17:0] div_ediff_c   = (DOS_ULTIMATE && (st_q == ST_CLASSIFY)) ? ({3'd0, raw_ea_q} - {3'd0, raw_eb_q}) : (ea_q - eb_q);
    wire signed [17:0] div_exp_b0_c  = div_ediff_c + 18'sd16382;
    wire signed [17:0] div_exp_b1_c  = div_ediff_c + 18'sd16383;
    wire [5:0]         run_iters     = (pc_q == PC_24) ? 6'd12 : ((pc_q == PC_53) ? 6'd27 : 6'd32);
    wire [65:0]        den3_c        = {1'b0, den_q, 1'b0} + {2'b00, den_q};
    (* keep *) wire [63:0] m3_dec_c  = m3_q[63:0] - 64'd1;
    (* keep *) wire [63:0] m3_inc_c  = m3_q[63:0] + 64'd1;

    always_ff @(posedge clk_cpu) begin
        if ((DOS_ULTIMATE && (st_q == ST_CLASSIFY)) || (st_q == ST_SETUP)) begin
            q_q <= 65'd1;
        end else if (st_q == ST_RUN) begin
            q_q <= {q_q[62:0], q_digit};
        end

        if ((st_q == ST_IDLE) || (DOS_ULTIMATE && (st_q == ST_LOAD))) den_q <= op_b[63:0];
        else if (st_q == ST_NORM && !is_sqrt_q && !den_q[63])         den_q <= {den_q[62:0], 1'b0};

        if (DOS_ULTIMATE) begin
            if ((st_q == ST_CLASSIFY) || (st_q == ST_SETUP)) begin
                m3_q <= is_sqrt_q ? 66'd4 : den3_c;
            end else if ((st_q == ST_RUN) && is_sqrt_q) begin
                case (q_digit)
                    2'd0: m3_q <= {m3_dec_c, 2'b01};
                    2'd1: m3_q <= {m3_q[63:0], 2'b00};
                    2'd2: m3_q <= {m3_q[63:0], 2'b11};
                    2'd3: m3_q <= {m3_inc_c, 2'b10};
                endcase
            end
        end else begin
            m3_q <= 66'd0;
        end

        if ((st_q == ST_IDLE) || (DOS_ULTIMATE && (st_q == ST_LOAD))) begin
            rad_q <= op_a[63:0];
        end else if ((st_q == ST_NORM && !rad_q[63]) || (st_q == ST_SETUP && is_sqrt_q && !unb_e_w[0])) begin
            rad_q <= {rad_q[62:0], 1'b0};
        end else if (st_q == ST_SETUP && is_sqrt_q && unb_e_w[0]) begin
            rad_q <= {rad_q[61:0], 2'b00};
        end else if (st_q == ST_RUN && is_sqrt_q) begin
            rad_q <= {rad_q[59:0], 4'b0000};
        end

        if (st_q == ST_CLASSIFY) begin
            ea_q <= {3'd0, raw_ea_q[14:1], raw_ea_q[0] | (raw_ea_q == 15'd0)};
            eb_q <= {3'd0, raw_eb_q[14:1], raw_eb_q[0] | (raw_eb_q == 15'd0)};
        end else if (st_q == ST_NORM) begin
            if (!rad_q[63])               ea_q <= ea_q - 18'sd1;
            if (!is_sqrt_q && !den_q[63]) eb_q <= eb_q - 18'sd1;
        end

        case (st_q)
            ST_IDLE: begin
                is_sqrt_q     <= req_is_sqrt;
                pc_q          <= pc;
                rc_q          <= rc;
                dst_phys_q    <= dst_phys;
                do_pop_q      <= do_pop;
                is_internal_q <= is_internal;
                res_sign_q    <= op_a[79];
                b_sign_q      <= op_b[79];
                raw_ea_q      <= op_a[78:64];
                raw_eb_q      <= op_b[78:64];
                raw_ea_z_q    <= DOS_ULTIMATE ? (op_a[78:64] == 15'd0)    : 1'b0;
                raw_ea_max_q  <= DOS_ULTIMATE ? (op_a[78:64] == 15'h7FFF) : 1'b0;
                raw_eb_z_q    <= DOS_ULTIMATE ? (op_b[78:64] == 15'd0)    : 1'b0;
                raw_eb_max_q  <= DOS_ULTIMATE ? (op_b[78:64] == 15'h7FFF) : 1'b0;
                ra_nz4_q      <= DOS_ULTIMATE ? {|op_a[61:46], |op_a[45:30], |op_a[29:15], |op_a[14:0]} : 4'd0;
                db_nz4_q      <= DOS_ULTIMATE ? {|op_b[61:46], |op_b[45:30], |op_b[29:15], |op_b[14:0]} : 4'd0;
            end

            ST_LOAD: begin
                res_sign_q   <= op_a[79];
                b_sign_q     <= op_b[79];
                raw_ea_q     <= op_a[78:64];
                raw_eb_q     <= op_b[78:64];
                raw_ea_z_q   <= (op_a[78:64] == 15'd0);
                raw_ea_max_q <= (op_a[78:64] == 15'h7FFF);
                raw_eb_z_q   <= (op_b[78:64] == 15'd0);
                raw_eb_max_q <= (op_b[78:64] == 15'h7FFF);
                ra_nz4_q     <= {|op_a[61:46], |op_a[45:30], |op_a[29:15], |op_a[14:0]};
                db_nz4_q     <= {|op_b[61:46], |op_b[45:30], |op_b[29:15], |op_b[14:0]};
            end

            ST_CLASSIFY: begin
                logic a_nan, b_nan, pick_b;
                a_nan         = (ca_cls == CLS_QNAN) || (ca_cls == CLS_SNAN);
                b_nan         = (cb_cls == CLS_QNAN) || (cb_cls == CLS_SNAN);
                pick_b        = (!a_nan) || (b_nan && d1[68]);
                spec_q        <= 2'd0;
                exc_q         <= '0;
                nan_indef_q   <= 1'b0;
                nan_use_den_q <= 1'b0;
                if (DOS_ULTIMATE) begin
                    iter_q    <= run_iters;
                    res_exp_q <= d1[68] ? div_exp_b0_c : div_exp_b1_c;
                    rem_q     <= d1[68] ? d2_0[65:0] : d1[65:0];
                end

                if (is_sqrt_q) begin
                    if (ca_cls == CLS_UNSUP) begin
                        spec_q <= 2'd3; nan_indef_q <= 1'b1; res_sign_q <= 1'b1;
                        if (!DOS_ULTIMATE) res_exp_q <= 18'sd32767;
                        exc_q.ie <= 1'b1;
                    end else if (a_nan) begin
                        spec_q <= 2'd3;
                        if (!DOS_ULTIMATE) res_exp_q <= 18'sd32767;
                        exc_q.ie <= (ca_cls == CLS_SNAN);
                    end else if (ca_cls == CLS_ZERO) begin
                        spec_q <= 2'd1;
                    end else if (res_sign_q) begin
                        spec_q <= 2'd3; nan_indef_q <= 1'b1; res_sign_q <= 1'b1;
                        if (!DOS_ULTIMATE) res_exp_q <= 18'sd32767;
                        exc_q.ie <= 1'b1;
                        exc_q.de <= (ca_cls == CLS_DENORM);
                    end else if (ca_cls == CLS_INF) begin
                        spec_q <= 2'd2; res_sign_q <= 1'b0;
                    end else begin
                        exc_q.de <= (ca_cls == CLS_DENORM); res_sign_q <= 1'b0;
                    end
                end else begin
                    if ((ca_cls == CLS_UNSUP) || (cb_cls == CLS_UNSUP)) begin
                        spec_q <= 2'd3; nan_indef_q <= 1'b1; res_sign_q <= 1'b1;
                        if (!DOS_ULTIMATE) res_exp_q <= 18'sd32767;
                        exc_q.ie <= 1'b1;
                    end else if (a_nan || b_nan) begin
                        spec_q        <= 2'd3;
                        nan_use_den_q <= pick_b;
                        res_sign_q    <= pick_b ? b_sign_q : res_sign_q;
                        if (!DOS_ULTIMATE) res_exp_q <= 18'sd32767;
                        exc_q.ie      <= (ca_cls == CLS_SNAN) || (cb_cls == CLS_SNAN);
                    end else if (((ca_cls == CLS_ZERO) && (cb_cls == CLS_ZERO)) ||
                                 ((ca_cls == CLS_INF)  && (cb_cls == CLS_INF))) begin
                        spec_q <= 2'd3; nan_indef_q <= 1'b1; res_sign_q <= 1'b1;
                        if (!DOS_ULTIMATE) res_exp_q <= 18'sd32767;
                        exc_q.ie <= 1'b1;
                    end else if (cb_cls == CLS_ZERO) begin
                        spec_q <= 2'd2; res_sign_q <= res_sign_q ^ b_sign_q; exc_q.ze <= (ca_cls != CLS_INF);
                        exc_q.de <= (ca_cls == CLS_DENORM);
                    end else if (ca_cls == CLS_INF) begin
                        spec_q <= 2'd2; res_sign_q <= res_sign_q ^ b_sign_q; exc_q.de <= (cb_cls == CLS_DENORM);
                    end else if ((ca_cls == CLS_ZERO) || (cb_cls == CLS_INF)) begin
                        spec_q <= 2'd1; res_sign_q <= res_sign_q ^ b_sign_q;
                        exc_q.de <= (ca_cls == CLS_DENORM) || (cb_cls == CLS_DENORM);
                    end else begin
                        exc_q.de   <= (ca_cls == CLS_DENORM) || (cb_cls == CLS_DENORM);
                        res_sign_q <= res_sign_q ^ b_sign_q;
                    end
                end
            end

            ST_SETUP: begin
                iter_q <= run_iters;
                if (is_sqrt_q) begin
                    res_exp_q <= (unb_e_w >>> 1) + 18'sd16383;
                    rem_q     <= unb_e_w[0] ? ({64'd0, 1'b0, rad_q[62]} + 66'd1) : 66'd0;
                end else begin
                    res_exp_q <= DOS_ULTIMATE ? (d1[68] ? div_exp_b0_c : div_exp_b1_c)
                                              : (ea_q - eb_q + (d1[68] ? 18'sd16382 : 18'sd16383));
                    rem_q     <= d1[68] ? d2_0[65:0] : d1[65:0];
                end
            end

            ST_RUN: begin
                rem_q  <= rem_next;
                iter_q <= iter_q - 6'd1;
            end

            default: ;
        endcase
    end

    // FSM control state (resettable)
    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            st_q <= ST_IDLE;
        end else begin
            case (st_q)
                ST_IDLE: if (req_valid) st_q <= (DOS_ULTIMATE && req_defer_ops) ? ST_LOAD : ST_CLASSIFY;

                ST_LOAD: st_q <= ST_CLASSIFY;

                ST_CLASSIFY: begin
                    if (is_sqrt_q) begin
                        if ((ca_cls == CLS_QNAN) || (ca_cls == CLS_SNAN) || (ca_cls == CLS_UNSUP) ||
                            (ca_cls == CLS_ZERO) || res_sign_q || (ca_cls == CLS_INF))
                            st_q <= ST_DONE;
                        else
                            st_q <= (ca_cls == CLS_DENORM) ? ST_NORM : ST_SETUP;
                    end else begin
                        if ((ca_cls == CLS_QNAN) || (ca_cls == CLS_SNAN) || (ca_cls == CLS_UNSUP) ||
                            (cb_cls == CLS_QNAN) || (cb_cls == CLS_SNAN) || (cb_cls == CLS_UNSUP) ||
                            (ca_cls == CLS_ZERO) || (cb_cls == CLS_ZERO) || (ca_cls == CLS_INF) || (cb_cls == CLS_INF))
                            st_q <= ST_DONE;
                        else
                            st_q <= ((ca_cls == CLS_DENORM) || (cb_cls == CLS_DENORM)) ? ST_NORM :
                                    (DOS_ULTIMATE ? ST_RUN : ST_SETUP);
                    end
                end

                ST_NORM: if (rad_q[63] && (is_sqrt_q || den_q[63])) st_q <= ST_SETUP;

                ST_SETUP: st_q <= ST_RUN;

                ST_RUN: if (iter_q == 6'd1) st_q <= ST_DONE;

                ST_DONE: if (done_ack) st_q <= ST_IDLE;

                default: st_q <= ST_IDLE;
            endcase
        end
    end

endmodule
