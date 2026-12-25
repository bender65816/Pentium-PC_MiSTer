// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Compact 64-bit P55C MMX SIMD execution unit (all 57 opcodes).
// Uses registered 4-bit truth-table logical/move unit, sign-reduction saturators,
// single 72-bit carry-breakable adder/compare unit, 1-LUT/bit iterative lane shifter,
// and 4x 16x16 DSPs with internal input/output pipeline registers.
// Reference: Intel Architecture MMX Technology Programmer's Manual (243007).

module mmx_alu #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,

    input  logic        dec_latch,
    input  logic        req_valid,
    input  logic [7:0]  mmx_op,
    input  logic [7:0]  modrm,
    input  logic        has_mem,
    input  logic [63:0] dst_val,
    input  logic [63:0] src_val,
    input  logic [7:0]  imm8,

    output logic        dec_is_emms,
    output logic        ex_is_mul_q,
    output logic        ex_wr_mm_q,
    output logic        ex_wr_mem_q,
    output logic        ex_wr_gpr_q,
    output logic        ex_sz_64_q,

    output logic        mul_valid_q,
    output logic [63:0] out_res
);

    wire [2:0] reg_f = modrm[5:3];

    function automatic logic [7:0] sat_s16_8(input logic [15:0] x, input logic is_usat);
        logic neg, hi8;
        neg = x[15];
        hi8 = |x[14:8];
        if (is_usat) begin
            if (neg)      return 8'h00;
            else if (hi8) return 8'hFF;
            else          return x[7:0];
        end else begin
            if (!neg && (hi8 || x[7]))   return 8'h7F;
            else if (neg && (~&x[14:7])) return 8'h80;
            else                         return x[7:0];
        end
    endfunction

    function automatic logic [15:0] sat_s32_s16(input logic [31:0] x);
        if (!x[31] && (|x[30:15]))      return 16'h7FFF;
        else if (x[31] && (~&x[30:15])) return 16'h8000;
        else                            return x[15:0];
    endfunction

    // Intel 243007 bit-sliced MMX opcode decode
    logic        dec_is_mul, dec_is_sh, dec_wr_mm, dec_wr_mem, dec_wr_gpr, dec_sz_64;
    logic        c_sh_imm, c_alu_sub, c_is_cmp, c_is_gt, c_sh_left, c_sh_arith, c_is_pack, c_unpck_hi, c_log_z32;
    logic [1:0]  c_alu_sz, c_alu_sat, c_sh_sz, c_pack_op, c_unpck_sz, c_mul_op, c_out_cat;
    logic [3:0]  c_log_tt;

    always_comb begin
        logic is_addsub_op, is_shuf_op;
        dec_is_emms  = (mmx_op == 8'h77);
        dec_is_mul   = mmx_op[7] && (mmx_op[3:0] == 4'h5);
        dec_is_sh    = (mmx_op[3:2] == 2'b00) && (mmx_op[1:0] != 2'b00) && (mmx_op[7] || mmx_op[4]);
        dec_sz_64    = (mmx_op != 8'h6E) && (mmx_op != 8'h7E);
        dec_wr_mem   = has_mem && ((mmx_op == 8'h7E) || (mmx_op == 8'h7F));
        dec_wr_gpr   = (!has_mem) && (mmx_op == 8'h7E);
        dec_wr_mm    = (!dec_is_emms) && (mmx_op != 8'h7E) && !((mmx_op == 8'h7F) && has_mem);

        c_sh_imm     = ~mmx_op[7];
        c_is_cmp     = (!mmx_op[7]) && (mmx_op[3:2] == 2'b01) && (mmx_op[1:0] != 2'b11);
        c_is_gt      = ~mmx_op[4];
        is_addsub_op = mmx_op[7] && mmx_op[3] && (mmx_op[1:0] != 2'b11);
        c_alu_sub    = c_is_cmp || (!mmx_op[2]);
        c_alu_sz     = mmx_op[1:0];
        c_alu_sat    = (!mmx_op[7]) ? 2'd0 : ((mmx_op[5:4] == 2'b10) ? 2'd1 : ((mmx_op[5:4] == 2'b01) ? 2'd2 : 2'd0));

        c_sh_left    = c_sh_imm ? (reg_f == 3'd6) : (mmx_op[5:4] == 2'b11);
        c_sh_arith   = c_sh_imm ? (reg_f == 3'd4) : (mmx_op[5:4] == 2'b10);
        c_sh_sz      = mmx_op[1:0] - 2'd1;

        c_log_z32    = ~dec_sz_64;
        if (!mmx_op[7]) begin
            c_log_tt = ((mmx_op == 8'h7E) || ((mmx_op == 8'h7F) && has_mem)) ? 4'b1100 : 4'b1010;
        end else begin
            case ({mmx_op[4], mmx_op[2]})
                2'b10:   c_log_tt = 4'b1000;
                2'b11:   c_log_tt = 4'b0010;
                2'b00:   c_log_tt = 4'b1110;
                default: c_log_tt = 4'b0110;
            endcase
        end

        c_is_pack  = (mmx_op[1:0] == 2'b11);
        c_pack_op  = mmx_op[3:2];
        c_unpck_hi = mmx_op[3];
        c_unpck_sz = mmx_op[1:0];
        c_mul_op   = (mmx_op[5:4] == 2'b01) ? 2'd0 : ((mmx_op[5:4] == 2'b10) ? 2'd1 : 2'd2);

        is_shuf_op = (mmx_op[7:4] == 4'h6) && !c_is_cmp && (mmx_op[3:1] != 3'b111);
        if (c_is_cmp || is_addsub_op) c_out_cat = 2'd0;
        else if (is_shuf_op)          c_out_cat = 2'd1;
        else                          c_out_cat = 2'd2;
    end

    logic       sh_imm_q, alu_sub_q, alu_p1_q, alu_p2_q, is_cmp_q, is_gt_q;
    logic       sh_left_q, sh_arith_q, is_pack_q, unpck_hi_q, log_z32_q;
    logic       is_mul_op_q, is_sh_op_q;
    logic [1:0] alu_sz_q, alu_sat_q, sh_sz_q, pack_op_q, unpck_sz_q, ex_mul_op_q, out_cat_q;
    logic [3:0] log_tt_q;

    always_ff @(posedge clk_cpu) begin
        if (dec_latch) begin
            sh_imm_q    <= c_sh_imm;
            alu_sub_q   <= c_alu_sub;
            alu_p1_q    <= (c_alu_sz != 2'd0);
            alu_p2_q    <= (c_alu_sz == 2'd2);
            is_cmp_q    <= c_is_cmp;
            is_gt_q     <= c_is_gt;
            sh_left_q   <= c_sh_left;
            sh_arith_q  <= c_sh_arith;
            is_pack_q   <= c_is_pack;
            unpck_hi_q  <= c_unpck_hi;
            log_z32_q   <= c_log_z32;
            alu_sz_q    <= c_alu_sz;
            alu_sat_q   <= c_alu_sat;
            sh_sz_q     <= c_sh_sz;
            pack_op_q   <= c_pack_op;
            unpck_sz_q  <= c_unpck_sz;
            out_cat_q   <= c_out_cat;
            log_tt_q    <= c_log_tt;
            ex_mul_op_q <= c_mul_op;
            is_mul_op_q <= dec_is_mul;
            is_sh_op_q  <= dec_is_sh;
            ex_is_mul_q <= dec_is_mul || dec_is_sh;
            ex_wr_mm_q  <= dec_wr_mm;
            ex_wr_mem_q <= dec_wr_mem;
            ex_wr_gpr_q <= dec_wr_gpr;
            ex_sz_64_q  <= dec_sz_64;
        end
    end

    // Dual independent 36-bit carry-breakable adders + parallel byte-equal compare + saturation
    logic [63:0] alu_res;
    always_comb begin
        logic        sa, sb, sr, ovf_s, lane_eq;
        logic [7:0]  carry_out, byte_eq, cmp_byte;
        logic [35:0] a_lo, b_lo, sum_lo, a_hi, b_hi, sum_hi;
        logic [63:0] raw_sum;

        sa = 1'b0; sb = 1'b0; sr = 1'b0; ovf_s = 1'b0; lane_eq = 1'b0;
        a_lo = 36'd0; b_lo = 36'd0; a_hi = 36'd0; b_hi = 36'd0;
        raw_sum = 64'd0; carry_out = 8'd0; cmp_byte = 8'd0;

        for (int j = 0; j < 4; j = j + 1) begin
            a_lo[9*j +: 8] = dst_val[8*j +: 8];
            b_lo[9*j +: 8] = alu_sub_q ? (~src_val[8*j +: 8]) : src_val[8*j +: 8];
            a_hi[9*j +: 8] = dst_val[8*(j+4) +: 8];
            b_hi[9*j +: 8] = alu_sub_q ? (~src_val[8*(j+4) +: 8]) : src_val[8*(j+4) +: 8];
            if ((j == 0) || (j == 2)) begin
                a_lo[9*j + 8] = (~alu_p1_q) & alu_sub_q;
                b_lo[9*j + 8] = alu_p1_q | alu_sub_q;
                a_hi[9*j + 8] = (~alu_p1_q) & alu_sub_q;
                b_hi[9*j + 8] = alu_p1_q | alu_sub_q;
            end else if (j == 1) begin
                a_lo[9*j + 8] = (~alu_p2_q) & alu_sub_q;
                b_lo[9*j + 8] = alu_p2_q | alu_sub_q;
                a_hi[9*j + 8] = (~alu_p2_q) & alu_sub_q;
                b_hi[9*j + 8] = alu_p2_q | alu_sub_q;
            end
        end

        sum_lo = a_lo + b_lo + {35'd0, alu_sub_q};
        sum_hi = a_hi + b_hi + {35'd0, alu_sub_q};

        for (int j = 0; j < 4; j = j + 1) begin
            raw_sum[8*j +: 8]     = sum_lo[9*j +: 8];
            carry_out[j]          = sum_lo[9*j + 8];
            raw_sum[8*(j+4) +: 8] = sum_hi[9*j +: 8];
            carry_out[j+4]        = sum_hi[9*j + 8];
        end

        for (int i = 0; i < 8; i = i + 1) begin
            byte_eq[i] = (dst_val[8*i +: 8] == src_val[8*i +: 8]);
        end

        if (alu_sz_q == 2'd0) begin
            for (int i = 0; i < 8; i = i + 1) begin
                sa = dst_val[8*i+7]; sb = src_val[8*i+7]; sr = raw_sum[8*i+7];
                cmp_byte[i] = is_gt_q ? ((sa != sb) ? (~sa) : ((~byte_eq[i]) & (~sr))) : byte_eq[i];
            end
        end else if (alu_sz_q == 2'd1) begin
            for (int i = 0; i < 4; i = i + 1) begin
                sa = dst_val[16*i+15]; sb = src_val[16*i+15]; sr = raw_sum[16*i+15];
                lane_eq = byte_eq[2*i] & byte_eq[2*i+1];
                cmp_byte[2*i +: 2] = {2{is_gt_q ? ((sa != sb) ? (~sa) : ((~lane_eq) & (~sr))) : lane_eq}};
            end
        end else begin
            for (int i = 0; i < 2; i = i + 1) begin
                sa = dst_val[32*i+31]; sb = src_val[32*i+31]; sr = raw_sum[32*i+31];
                lane_eq = &byte_eq[4*i +: 4];
                cmp_byte[4*i +: 4] = {4{is_gt_q ? ((sa != sb) ? (~sa) : ((~lane_eq) & (~sr))) : lane_eq}};
            end
        end

        alu_res = raw_sum;
        if (is_cmp_q) begin
            for (int i = 0; i < 8; i = i + 1) alu_res[8*i +: 8] = {8{cmp_byte[i]}};
        end else if (alu_sat_q != 2'd0) begin
            if (alu_sz_q == 2'd0) begin
                for (int i = 0; i < 8; i = i + 1) begin
                    sa = dst_val[8*i+7]; sb = src_val[8*i+7] ^ alu_sub_q; sr = raw_sum[8*i+7];
                    ovf_s = (sa == sb) && (sr != sa);
                    if (alu_sat_q == 2'd1 && ovf_s)          alu_res[8*i +: 8] = sa ? 8'h80 : 8'h7F;
                    else if (alu_sat_q == 2'd2) begin
                        if (!alu_sub_q && carry_out[i])      alu_res[8*i +: 8] = 8'hFF;
                        else if (alu_sub_q && !carry_out[i]) alu_res[8*i +: 8] = 8'h00;
                    end
                end
            end else begin
                for (int i = 0; i < 4; i = i + 1) begin
                    sa = dst_val[16*i+15]; sb = src_val[16*i+15] ^ alu_sub_q; sr = raw_sum[16*i+15];
                    ovf_s = (sa == sb) && (sr != sa);
                    if (alu_sat_q == 2'd1 && ovf_s)            alu_res[16*i +: 16] = sa ? 16'h8000 : 16'h7FFF;
                    else if (alu_sat_q == 2'd2) begin
                        if (!alu_sub_q && carry_out[2*i+1])      alu_res[16*i +: 16] = 16'hFFFF;
                        else if (alu_sub_q && !carry_out[2*i+1]) alu_res[16*i +: 16] = 16'h0000;
                    end
                end
            end
        end
    end

    // Lane-masked MMX shifter (1-bit/cyc default; 8/2/1 under DOS_ULTIMATE)
    logic [63:0] sh_acc_q, sh_next;
    logic [5:0]  sh_cnt_q, sh_dec;
    logic        sh_busy_q, sh_ovf_q;
    (* maxfan = 16 *) logic sh_done_q;

    generate
        if (!DOS_ULTIMATE) begin : gen_sh_std
            assign sh_dec = 6'd1;
            always_comb begin
                for (int i = 0; i < 64; i = i + 1) begin
                    logic l_in, r_in;
                    if (i == 0)
                        l_in = 1'b0;
                    else if ((i == 16 || i == 48) && (sh_sz_q == 2'd0))
                        l_in = 1'b0;
                    else if ((i == 32) && (sh_sz_q != 2'd2))
                        l_in = 1'b0;
                    else
                        l_in = sh_acc_q[i - 1];

                    if (i == 63)
                        r_in = sh_arith_q & sh_acc_q[63];
                    else if ((i == 15 || i == 47) && (sh_sz_q == 2'd0))
                        r_in = sh_arith_q & sh_acc_q[i];
                    else if ((i == 31) && (sh_sz_q != 2'd2))
                        r_in = sh_arith_q & sh_acc_q[31];
                    else
                        r_in = sh_acc_q[i + 1];

                    sh_next[i] = sh_left_q ? l_in : r_in;
                end
            end
        end else begin : gen_sh_ult
            always_comb begin
                logic [63:0] sh1, sh2, sh8;
                logic        sgn_en, sh_step8, sh_step2;
                logic [3:0]  sf;

                sgn_en   = sh_arith_q & (~sh_left_q);
                sf[0]    = sgn_en & ((sh_sz_q == 2'd0) ? sh_acc_q[15] : sh_acc_q[31]);
                sf[1]    = sgn_en & sh_acc_q[31];
                sf[2]    = sgn_en & ((sh_sz_q == 2'd0) ? sh_acc_q[47] : sh_acc_q[63]);
                sf[3]    = sgn_en & sh_acc_q[63];

                sh_step8 = (sh_cnt_q >= 6'd8);
                sh_step2 = !sh_step8 && (sh_cnt_q >= 6'd2);
                sh_dec   = sh_step8 ? 6'd8 : (sh_step2 ? 6'd2 : 6'd1);

                sh1 = sh_left_q ? {sh_acc_q[62:48], (sh_sz_q == 2'd0) ? 1'b0 : sh_acc_q[47],
                                   sh_acc_q[46:32], (sh_sz_q != 2'd2) ? 1'b0 : sh_acc_q[31],
                                   sh_acc_q[30:16], (sh_sz_q == 2'd0) ? 1'b0 : sh_acc_q[15],
                                   sh_acc_q[14:0],  1'b0}
                                : {sf[3], sh_acc_q[63:49],
                                   (sh_sz_q == 2'd0) ? sf[2] : sh_acc_q[48], sh_acc_q[47:33],
                                   (sh_sz_q != 2'd2) ? sf[1] : sh_acc_q[32], sh_acc_q[31:17],
                                   (sh_sz_q == 2'd0) ? sf[0] : sh_acc_q[16], sh_acc_q[15:1]};

                sh2 = sh_left_q ? {sh_acc_q[61:48], (sh_sz_q == 2'd0) ? 2'd0 : sh_acc_q[47:46],
                                   sh_acc_q[45:32], (sh_sz_q != 2'd2) ? 2'd0 : sh_acc_q[31:30],
                                   sh_acc_q[29:16], (sh_sz_q == 2'd0) ? 2'd0 : sh_acc_q[15:14],
                                   sh_acc_q[13:0],  2'd0}
                                : {{2{sf[3]}}, sh_acc_q[63:50],
                                   (sh_sz_q == 2'd0) ? {2{sf[2]}} : sh_acc_q[49:48], sh_acc_q[47:34],
                                   (sh_sz_q != 2'd2) ? {2{sf[1]}} : sh_acc_q[33:32], sh_acc_q[31:18],
                                   (sh_sz_q == 2'd0) ? {2{sf[0]}} : sh_acc_q[17:16], sh_acc_q[15:2]};

                sh8 = sh_left_q ? {sh_acc_q[55:48], (sh_sz_q == 2'd0) ? 8'd0 : sh_acc_q[47:40],
                                   sh_acc_q[39:32], (sh_sz_q != 2'd2) ? 8'd0 : sh_acc_q[31:24],
                                   sh_acc_q[23:16], (sh_sz_q == 2'd0) ? 8'd0 : sh_acc_q[15:8],
                                   sh_acc_q[7:0],   8'd0}
                                : {{8{sf[3]}}, sh_acc_q[63:56],
                                   (sh_sz_q == 2'd0) ? {8{sf[2]}} : sh_acc_q[55:48], sh_acc_q[47:40],
                                   (sh_sz_q != 2'd2) ? {8{sf[1]}} : sh_acc_q[39:32], sh_acc_q[31:24],
                                   (sh_sz_q == 2'd0) ? {8{sf[0]}} : sh_acc_q[23:16], sh_acc_q[15:8]};

                sh_next = sh_step8 ? sh8 : (sh_step2 ? sh2 : sh1);
            end
        end
    endgenerate

    // 1-LUT/bit 4-bit truth-table logical/move + pack/unpack + 3:1 combinational mux
    logic [63:0] logmov_res, pack_res, unpck_res, shuf_res, comb_res, mul_res;
    always_comb begin
        for (int i = 0; i < 64; i = i + 1) begin
            logmov_res[i] = ((i >= 32) && log_z32_q) ? 1'b0 : log_tt_q[{dst_val[i], src_val[i]}];
        end

        pack_res = 64'd0;
        if (pack_op_q == 2'd2) begin
            for (int i = 0; i < 2; i = i + 1) begin
                pack_res[16*i +: 16]      = sat_s32_s16(dst_val[32*i +: 32]);
                pack_res[32 + 16*i +: 16] = sat_s32_s16(src_val[32*i +: 32]);
            end
        end else begin
            for (int i = 0; i < 4; i = i + 1) begin
                pack_res[8*i +: 8]      = sat_s16_8(dst_val[16*i +: 16], pack_op_q[0]);
                pack_res[32 + 8*i +: 8] = sat_s16_8(src_val[16*i +: 16], pack_op_q[0]);
            end
        end

        begin
            logic [31:0] da, sa_u;
            da   = unpck_hi_q ? dst_val[63:32] : dst_val[31:0];
            sa_u = unpck_hi_q ? src_val[63:32] : src_val[31:0];
            case (unpck_sz_q)
                2'd0:    unpck_res = {sa_u[31:24], da[31:24], sa_u[23:16], da[23:16], sa_u[15:8], da[15:8], sa_u[7:0], da[7:0]};
                2'd1:    unpck_res = {sa_u[31:16], da[31:16], sa_u[15:0], da[15:0]};
                default: unpck_res = {sa_u, da};
            endcase
        end

        shuf_res = is_pack_q ? pack_res : unpck_res;

        case (out_cat_q)
            2'd0:    comb_res = alu_res;
            2'd1:    comb_res = shuf_res;
            default: comb_res = logmov_res;
        endcase
    end

    // Dedicated DSP18x18 input + output registers and registered combinational output
    logic signed [15:0] dsp_a0_q, dsp_a1_q, dsp_a2_q, dsp_a3_q;
    logic signed [15:0] dsp_b0_q, dsp_b1_q, dsp_b2_q, dsp_b3_q;
    logic signed [31:0] prod0_q, prod1_q, prod2_q, prod3_q;
    logic [63:0]        comb_res_q;
    logic [1:0]         mul_op_q;
    logic               mul_s1_q, comb_done_q;
    (* maxfan = 16 *) logic mul_done_q;

    wire [63:0] sh_ovf_fill_c = (!sh_arith_q || sh_left_q) ? 64'd0 :
                                (sh_sz_q == 2'd0)
                                    ? {{16{sh_acc_q[63]}}, {16{sh_acc_q[47]}}, {16{sh_acc_q[31]}}, {16{sh_acc_q[15]}}}
                                    : {{32{sh_acc_q[63]}}, {32{sh_acc_q[31]}}};

    always_ff @(posedge clk_cpu) begin
        if (req_valid) comb_res_q <= comb_res;
        dsp_a0_q <= $signed(dst_val[15:0]);
        dsp_a1_q <= $signed(dst_val[31:16]);
        dsp_a2_q <= $signed(dst_val[47:32]);
        dsp_a3_q <= $signed(dst_val[63:48]);
        dsp_b0_q <= $signed(src_val[15:0]);
        dsp_b1_q <= $signed(src_val[31:16]);
        dsp_b2_q <= $signed(src_val[47:32]);
        dsp_b3_q <= $signed(src_val[63:48]);

        prod0_q  <= dsp_a0_q * dsp_b0_q;
        prod1_q  <= dsp_a1_q * dsp_b1_q;
        prod2_q  <= dsp_a2_q * dsp_b2_q;
        prod3_q  <= dsp_a3_q * dsp_b3_q;

        if (req_valid && is_sh_op_q) begin
            logic [7:0]  sh_lo8;
            logic [63:0] fill64;
            logic        sh_hi_nz, sh_ovf;
            sh_lo8   = sh_imm_q ? imm8 : src_val[7:0];
            sh_hi_nz = (~sh_imm_q) & (|src_val[63:8]);
            sh_ovf   = sh_hi_nz || ((sh_sz_q == 2'd0) ? (|sh_lo8[7:4]) :
                                    (sh_sz_q == 2'd1) ? (|sh_lo8[7:5]) : (|sh_lo8[7:6]));
            if (!sh_arith_q || sh_left_q)
                fill64 = 64'd0;
            else if (sh_sz_q == 2'd0)
                fill64 = {{16{dst_val[63]}}, {16{dst_val[47]}}, {16{dst_val[31]}}, {16{dst_val[15]}}};
            else
                fill64 = {{32{dst_val[63]}}, {32{dst_val[31]}}};

            sh_acc_q <= DOS_ULTIMATE ? dst_val : (sh_ovf ? fill64 : dst_val);
            sh_cnt_q <= sh_lo8[5:0];
        end else if (DOS_ULTIMATE && sh_ovf_q) begin
            sh_acc_q <= sh_ovf_fill_c;
        end else if (sh_busy_q) begin
            sh_acc_q <= sh_next;
            sh_cnt_q <= sh_cnt_q - sh_dec;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            mul_s1_q    <= 1'b0;
            mul_done_q  <= 1'b0;
            comb_done_q <= 1'b0;
            mul_op_q    <= 2'd0;
            sh_busy_q   <= 1'b0;
            sh_ovf_q    <= 1'b0;
            sh_done_q   <= 1'b0;
        end else begin
            mul_s1_q    <= req_valid && is_mul_op_q;
            mul_done_q  <= mul_s1_q;
            comb_done_q <= req_valid && !is_mul_op_q && !is_sh_op_q;
            sh_done_q   <= 1'b0;
            sh_ovf_q    <= 1'b0;

            if (req_valid && is_mul_op_q) begin
                mul_op_q <= ex_mul_op_q;
            end

            if (req_valid && is_sh_op_q) begin
                logic [7:0] sh_lo8;
                logic       sh_hi_nz, sh_ovf;
                sh_lo8   = sh_imm_q ? imm8 : src_val[7:0];
                sh_hi_nz = (~sh_imm_q) & (|src_val[63:8]);
                sh_ovf   = sh_hi_nz || ((sh_sz_q == 2'd0) ? (|sh_lo8[7:4]) :
                                        (sh_sz_q == 2'd1) ? (|sh_lo8[7:5]) : (|sh_lo8[7:6]));
                if (DOS_ULTIMATE && sh_ovf) begin
                    sh_busy_q <= 1'b0;
                    sh_ovf_q  <= 1'b1;
                end else if (sh_ovf || (sh_lo8[5:0] == 6'd0)) begin
                    sh_busy_q <= 1'b0;
                    sh_done_q <= 1'b1;
                end else begin
                    sh_busy_q <= 1'b1;
                end
            end else if (DOS_ULTIMATE && sh_ovf_q) begin
                sh_done_q <= 1'b1;
            end else if (sh_busy_q && (sh_cnt_q == sh_dec)) begin
                sh_busy_q <= 1'b0;
                sh_done_q <= 1'b1;
            end
        end
    end

    assign mul_valid_q = mul_done_q || sh_done_q || comb_done_q;

    always_comb begin
        case (mul_op_q)
            2'd0:    mul_res = {prod3_q[15:0], prod2_q[15:0], prod1_q[15:0], prod0_q[15:0]};
            2'd1:    mul_res = {prod3_q[31:16], prod2_q[31:16], prod1_q[31:16], prod0_q[31:16]};
            default: mul_res = {32'(prod3_q + prod2_q), 32'(prod1_q + prod0_q)};
        endcase
        out_res = mul_done_q ? mul_res : (sh_done_q ? sh_acc_q : comb_res_q);
    end

endmodule
