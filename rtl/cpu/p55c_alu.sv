// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// P55C EX-stage 32/16/8-bit Integer ALU:
//   - 1-cycle fast cone: single shared 33-bit adder/subtractor, bitwise logic,
//     33-bit barrel shifts (SHL/SHR/SAR), MOV/PASS, MOVZX/MOVSX, BSWAP, SETcc.
//   - 2-cycle pipelined cone (s1_latch -> Cycle 2): 66-bit funnel rotator/double-shifter
//     (ROL/ROR/RCL/RCR/SHLD/SHRD) split into Cycle-1 coarse + Cycle-2 fine shift,
//     BT/BTS/BTR/BTC, 2-level tree BSF/BSR, and BCD (DAA/DAS/AAA/AAS).
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Vol. 3).

module p55c_alu
    import cpu_p55c_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        s1_latch,

    input  alu_op_e     op,
    input  op_sz_e      sz,
    input  logic        is_sub_i,
    input  logic        is_inc_dec_i,
    input  logic        is_neg_i,
    input  logic        is_logic_i,
    input  logic        is_shift_i,
    input  logic        is_shl_i,
    input  logic        is_sar_i,
    input  logic [1:0]  logic_sel_i,
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [4:0]  sh_cnt_i,
    input  logic [31:0] shd_src,   // 3rd operand for SHLD/SHRD (reg)
    input  logic [31:0] flags_in,
    input  logic [3:0]  cc,        // Condition code for SETcc / fused CMP+Jcc

    output logic [31:0] fast_res,
    output logic [31:0] fast_flags,
    output logic        fast_uzf,
    output logic        fast_cc_tkn,

    output logic [31:0] slow_res,
    output logic [31:0] slow_flags,
    output logic        slow_uzf
);

    function automatic logic [3:0] mod9(input logic [4:0] c);
        case (c)
            5'd0,  5'd9,  5'd18, 5'd27: return 4'd0;
            5'd1,  5'd10, 5'd19, 5'd28: return 4'd1;
            5'd2,  5'd11, 5'd20, 5'd29: return 4'd2;
            5'd3,  5'd12, 5'd21, 5'd30: return 4'd3;
            5'd4,  5'd13, 5'd22, 5'd31: return 4'd4;
            5'd5,  5'd14, 5'd23:        return 4'd5;
            5'd6,  5'd15, 5'd24:        return 4'd6;
            5'd7,  5'd16, 5'd25:        return 4'd7;
            default:                    return 4'd8;
        endcase
    endfunction

    function automatic logic [4:0] mod17(input logic [4:0] c);
        case (c)
            5'd0,  5'd17: return 5'd0;
            5'd1,  5'd18: return 5'd1;
            5'd2,  5'd19: return 5'd2;
            5'd3,  5'd20: return 5'd3;
            5'd4,  5'd21: return 5'd4;
            5'd5,  5'd22: return 5'd5;
            5'd6,  5'd23: return 5'd6;
            5'd7,  5'd24: return 5'd7;
            5'd8,  5'd25: return 5'd8;
            5'd9,  5'd26: return 5'd9;
            5'd10, 5'd27: return 5'd10;
            5'd11, 5'd28: return 5'd11;
            5'd12, 5'd29: return 5'd12;
            5'd13, 5'd30: return 5'd13;
            5'd14, 5'd31: return 5'd14;
            5'd15:        return 5'd15;
            default:      return 5'd16;
        endcase
    endfunction

    function automatic logic parity8(input logic [7:0] v);
        return ~(^v);
    endfunction

    function automatic logic [2:0] ctz8(input logic [7:0] v);
        if (v[0])      return 3'd0;
        else if (v[1]) return 3'd1;
        else if (v[2]) return 3'd2;
        else if (v[3]) return 3'd3;
        else if (v[4]) return 3'd4;
        else if (v[5]) return 3'd5;
        else if (v[6]) return 3'd6;
        else           return 3'd7;
    endfunction

    function automatic logic [2:0] clz8(input logic [7:0] v);
        if (v[7])      return 3'd7;
        else if (v[6]) return 3'd6;
        else if (v[5]) return 3'd5;
        else if (v[4]) return 3'd4;
        else if (v[3]) return 3'd3;
        else if (v[2]) return 3'd2;
        else if (v[1]) return 3'd1;
        else           return 3'd0;
    endfunction

    logic [31:0] am, bm, wmask;
    always_comb begin
        case (sz)
            OSZ_8:   begin am = {24'd0, a[7:0]};  bm = {24'd0, b[7:0]};  wmask = 32'h0000_00FF; end
            OSZ_16:  begin am = {16'd0, a[15:0]}; bm = {16'd0, b[15:0]}; wmask = 32'h0000_FFFF; end
            default: begin am = a;                bm = b;                wmask = 32'hFFFF_FFFF; end
        endcase
    end

    // =========================================================================
    // 1-Cycle Fast ALU Cone (Arithmetic, Logic, Pass, Byte-Extend, SETcc)
    // =========================================================================
    wire        cf_in     = flags_in[FL_CF];
    wire        is_sub_op = is_sub_i;
    wire        rhs_use_b = !is_inc_dec_i && !is_neg_i;
    wire [31:0] add_lhs   = is_neg_i ? 32'd0 : am;
    wire [31:0] add_rhs   = is_inc_dec_i ? 32'd1 :
                            is_neg_i     ? am : bm;
    // Compute rhs_eff in a single LUT6 per bit directly from {a, b, wmask, is_inc_dec, is_neg, is_sub}
    // instead of serial bm -> add_rhs -> rhs_eff layers ahead of the 33-bit carry chain.
    logic [31:0] rhs_eff;
    always_comb begin
        rhs_eff[0] = (is_inc_dec_i ? 1'b1 : (is_neg_i ? a[0] : b[0])) ^ is_sub_op;
        for (int i = 1; i < 32; i = i + 1) begin
            rhs_eff[i] = wmask[i] & ((rhs_use_b ? b[i] : (is_neg_i ? a[i] : 1'b0)) ^ is_sub_op);
        end
    end
    wire        add_cin   = (op == ALU_ADC) ? cf_in :
                            (op == ALU_SBB) ? ~cf_in : is_sub_op;
    wire [32:0] sum33     = {1'b0, add_lhs} + {1'b0, rhs_eff} + {32'd0, add_cin};
    wire [4:0]  sum5      = {1'b0, add_lhs[3:0]} +
                            {1'b0, (is_sub_op ? ~add_rhs[3:0] : add_rhs[3:0])} +
                            {4'd0, add_cin};
    wire        raw_cout  = (sz == OSZ_8) ? sum33[8] : (sz == OSZ_16) ? sum33[16] : sum33[32];
    wire        add_cf    = is_sub_op ? ~raw_cout : raw_cout;
    wire        add_af    = is_sub_op ? ~sum5[4]  : sum5[4];
    wire [31:0] r_logic  = (logic_sel_i == 2'd0) ? (am & bm) :
                           (logic_sel_i == 2'd1) ? (am | bm) : (am ^ bm);
    wire        sh_msb_a = (sz == OSZ_8) ? a[7] : (sz == OSZ_16) ? a[15] : a[31];
    wire        sh_sfill = is_sar_i && sh_msb_a;

    // Dedicated radix-4 2-LUT6-stage left and zero-filled right barrel shifters (SAR sign-fill mask
    // is applied after shr_z33 so sh_msb_a never fans out ahead of the barrel-shift stages),
    // plus parallel surviving-bit mask shift_zf (decoupling ZF/UZF from the barrel shifter).
    logic [32:0] shl_s1, shl_s2, shl33;
    logic [32:0] shr_s1, shr_s2, shr_z33;
    logic [31:0] sh_zf_mask, sar_fill_mask;
    always_comb begin
        logic [32:0] shl_s0, shr_s0;
        logic [5:0]  shl_max_idx;
        logic        shl_keep_i;
        shl_s0 = {1'b0, a};
        case (sh_cnt_i[4:3])
            2'd0:    shl_s1 = shl_s0;
            2'd1:    shl_s1 = {shl_s0[24:0], 8'd0};
            2'd2:    shl_s1 = {shl_s0[16:0], 16'd0};
            default: shl_s1 = {shl_s0[8:0],  24'd0};
        endcase
        case (sh_cnt_i[2:1])
            2'd0:    shl_s2 = shl_s1;
            2'd1:    shl_s2 = {shl_s1[30:0], 2'd0};
            2'd2:    shl_s2 = {shl_s1[28:0], 4'd0};
            default: shl_s2 = {shl_s1[26:0], 6'd0};
        endcase
        shl33 = sh_cnt_i[0] ? {shl_s2[31:0], 1'b0} : shl_s2;

        shr_s0 = {a, 1'b0};
        case (sh_cnt_i[4:3])
            2'd0:    shr_s1 = shr_s0;
            2'd1:    shr_s1 = {8'd0,  shr_s0[32:8]};
            2'd2:    shr_s1 = {16'd0, shr_s0[32:16]};
            default: shr_s1 = {24'd0, shr_s0[32:24]};
        endcase
        case (sh_cnt_i[2:1])
            2'd0:    shr_s2 = shr_s1;
            2'd1:    shr_s2 = {2'd0, shr_s1[32:2]};
            2'd2:    shr_s2 = {4'd0, shr_s1[32:4]};
            default: shr_s2 = {6'd0, shr_s1[32:6]};
        endcase
        shr_z33 = sh_cnt_i[0] ? {1'b0, shr_s2[32:1]} : shr_s2;

        shl_max_idx = (sz == OSZ_8) ? 6'd7 : (sz == OSZ_16) ? 6'd15 : 6'd31;
        for (int i = 0; i < 32; i = i + 1) begin
            shl_keep_i       = ({1'b0, 5'(i)} + {1'b0, sh_cnt_i}) <= shl_max_idx;
            sar_fill_mask[i] = wmask[i] && !shl_keep_i;
            sh_zf_mask[i]    = is_shl_i ? shl_keep_i : ((5'(i) >= sh_cnt_i) && wmask[i]);
        end
    end

    // Fuse 1-bit shift + SAR fill + wmask into 1 LUT per direction, then fold is_shift_i /
    // is_shl_i directly into the final fast_res LUT (-2 LUT levels on mem_rdata -> dst_val).
    logic [31:0] shl_m_c, shr_m_c;
    always_comb begin
        for (int i = 0; i < 32; i = i + 1) begin
            logic shl_bit, shr_bit;
            shl_bit    = sh_cnt_i[0] ? ((i == 0)  ? 1'b0 : shl_s2[i-1]) : shl_s2[i];
            shr_bit    = sh_cnt_i[0] ? ((i == 31) ? 1'b0 : shr_s2[i+2]) : shr_s2[i+1];
            shl_m_c[i] = wmask[i] & shl_bit;
            shr_m_c[i] = wmask[i] & ((sh_sfill && sar_fill_mask[i]) | shr_bit);
        end
    end
    wire        shr_cf_c        = shr_z33[0] ||
                                  (sh_sfill && (((sz == OSZ_8)  && (sh_cnt_i > 5'd8)) ||
                                                ((sz == OSZ_16) && (sh_cnt_i > 5'd16))));
    wire [31:0] r_shift         = is_shl_i ? shl_m_c : shr_m_c;
    (* keep = 1 *) wire add_zf_lo8  = (sum33[7:0]   == 8'd0);
    (* keep = 1 *) wire add_zf_mid8 = (sum33[15:8]  == 8'd0);
    (* keep = 1 *) wire add_zf_h0   = (sum33[20:16] == 5'd0);
    (* keep = 1 *) wire add_zf_h1   = (sum33[26:21] == 6'd0);
    (* keep = 1 *) wire add_zf_h2   = (sum33[31:27] == 5'd0);
    (* keep = 1 *) wire logic_zf    = (r_logic == 32'd0);
    (* keep = 1 *) wire shift_zf    = !sh_sfill && ((a & sh_zf_mask) == 32'd0);
    wire        add_zf_lo16 = (sz == OSZ_8) ? add_zf_lo8 : (add_zf_lo8 && add_zf_mid8);
    wire        add_zf_all  = add_zf_lo16 && ((sz != OSZ_32) || (add_zf_h0 && add_zf_h1 && add_zf_h2));
    wire [31:0] r_zsp       = is_shift_i ? r_shift : (is_logic_i ? r_logic : (sum33[31:0] & wmask));

    // Direct CMP/TEST condition evaluation (decoupled from barrel shifter) for fused CMP/TEST + Jcc.
    // Pre-evaluates early condition coefficients from operand sign/parity/opcode fields so late
    // sum33[32:31] / add_zf_all pass through only 2 LUT6 stages inside p55c_alu.
    wire        cc_msb_l     = (sz == OSZ_8) ? am[7]      : (sz == OSZ_16) ? am[15]      : am[31];
    wire        cc_msb_r     = (sz == OSZ_8) ? bm[7]      : (sz == OSZ_16) ? bm[15]      : bm[31];
    wire        cc_l_msb     = (sz == OSZ_8) ? r_logic[7] : (sz == OSZ_16) ? r_logic[15] : r_logic[31];
    wire        cc_diff_sign = (cc_msb_l != cc_msb_r);
    wire        cc_cmp_pf    = parity8(is_logic_i ? r_logic[7:0] : sum33[7:0]);
    (* keep = 1 *) wire  cc_msb_s16  = (sz == OSZ_8) ? sum33[7] : sum33[15];
    (* keep = 1 *) wire  cc_cout_s16 = (sz == OSZ_8) ? sum33[8] : sum33[16];
    (* keep = 1 *) logic cc_k_const, cc_k_zf, cc_k_cf, cc_k_sp, cc_k_sn;
    always_comb begin
        cc_k_const = 1'b0;
        cc_k_zf    = 1'b0;
        cc_k_cf    = 1'b0;
        cc_k_sp    = 1'b0;
        cc_k_sn    = 1'b0;
        case (cc[3:1])
            3'd0: begin
                cc_k_sp = !is_logic_i && cc_diff_sign && !cc_msb_l;
                cc_k_sn = !is_logic_i && cc_diff_sign &&  cc_msb_l;
            end
            3'd1: begin
                cc_k_cf = !is_logic_i;
            end
            3'd2: begin
                cc_k_zf = 1'b1;
            end
            3'd3: begin
                cc_k_zf = 1'b1;
                cc_k_cf = !is_logic_i;
            end
            3'd4: begin
                cc_k_const = is_logic_i && cc_l_msb;
                cc_k_sp    = !is_logic_i;
            end
            3'd5: begin
                cc_k_const = cc_cmp_pf;
            end
            3'd6: begin
                cc_k_const = is_logic_i ? cc_l_msb : (cc_diff_sign && cc_msb_l);
                cc_k_sp    = !is_logic_i && !cc_diff_sign;
            end
            default: begin // 3'd7
                cc_k_const = is_logic_i ? cc_l_msb : (cc_diff_sign && cc_msb_l);
                cc_k_zf    = 1'b1;
                cc_k_sp    = !is_logic_i && !cc_diff_sign;
            end
        endcase
    end
    wire               cc_msb_s_c   = (sz == OSZ_32) ? sum33[31] : cc_msb_s16;
    (* keep = 1 *) wire cc_s_term_c  = (cc_k_sp && cc_msb_s_c) || (cc_k_sn && !cc_msb_s_c);
    (* keep = 1 *) wire cc_cf_term_c = cc_k_cf && (is_sub_op ^ ((sz == OSZ_32) ? sum33[32] : cc_cout_s16));
    (* keep = 1 *) wire cc_other_c   = cc_k_const || cc_cf_term_c || cc_s_term_c;
    // Single LUT6 after add_zf_all: {cc[0], cc_other_c, cc_k_zf, is_logic_i, logic_zf, add_zf_all}
    assign fast_cc_tkn = cc[0] ^ (cc_other_c || (cc_k_zf && (is_logic_i ? logic_zf : add_zf_all)));

    always_comb begin
        logic [31:0] r, fl;
        logic        cf, pf, af, zf, sf, of, zf_r;
        logic        upd_zsp;
        logic        msb_lhs, msb_rhs, msb_r;

        r       = am;
        fl      = flags_in;
        cf      = flags_in[FL_CF];
        pf      = flags_in[FL_PF];
        af      = flags_in[FL_AF];
        zf      = flags_in[FL_ZF];
        sf      = flags_in[FL_SF];
        of      = flags_in[FL_OF];
        upd_zsp = 1'b0;

        msb_lhs = (sz == OSZ_8) ? add_lhs[7] : (sz == OSZ_16) ? add_lhs[15] : add_lhs[31];
        msb_rhs = (sz == OSZ_8) ? add_rhs[7] : (sz == OSZ_16) ? add_rhs[15] : add_rhs[31];
        msb_r   = 1'b0;

        case (op)
            ALU_NOP, ALU_PASS_A: r = a;
            ALU_PASS_B:          r = b;

            ALU_ADD, ALU_ADC, ALU_SUB, ALU_SBB, ALU_CMP, ALU_INC, ALU_DEC, ALU_NEG: begin
                r     = sum33[31:0] & wmask;
                msb_r = (sz == OSZ_8) ? r[7] : (sz == OSZ_16) ? r[15] : r[31];
                if (op != ALU_INC && op != ALU_DEC) begin
                    cf = (op == ALU_NEG) ? (am != 32'd0) : add_cf;
                end
                af      = add_af;
                of      = is_sub_op ? ((msb_lhs != msb_rhs) && (msb_r != msb_lhs)) :
                                      ((msb_lhs == msb_rhs) && (msb_r != msb_lhs));
                upd_zsp = 1'b1;
            end

            ALU_AND, ALU_TEST: begin r = am & bm; cf = 1'b0; of = 1'b0; af = 1'b0; upd_zsp = 1'b1; end
            ALU_OR:            begin r = am | bm; cf = 1'b0; of = 1'b0; af = 1'b0; upd_zsp = 1'b1; end
            ALU_XOR:           begin r = am ^ bm; cf = 1'b0; of = 1'b0; af = 1'b0; upd_zsp = 1'b1; end
            ALU_NOT:           begin r = ~am & wmask; end

            ALU_BSWAP:   r = {a[7:0], a[15:8], a[23:16], a[31:24]};
            ALU_MOVZX8:  r = {24'd0, b[7:0]};
            ALU_MOVZX16: r = {16'd0, b[15:0]};
            ALU_MOVSX8:  r = {{24{b[7]}}, b[7:0]};
            ALU_MOVSX16: r = {{16{b[15]}}, b[15:0]};
            ALU_SETCC:   r = {31'd0, eval_cc(cc, flags_in)};

            ALU_SHL: begin
                if (sh_cnt_i != 5'd0) begin
                    msb_r   = (sz == OSZ_8) ? r_shift[7] : (sz == OSZ_16) ? r_shift[15] : r_shift[31];
                    cf      = (sz == OSZ_8) ? shl33[8] : (sz == OSZ_16) ? shl33[16] : shl33[32];
                    of      = msb_r ^ cf;
                    upd_zsp = 1'b1;
                end
            end

            ALU_SHR, ALU_SAR: begin
                if (sh_cnt_i != 5'd0) begin
                    cf      = shr_cf_c;
                    of      = is_sar_i ? 1'b0 : sh_msb_a;
                    upd_zsp = 1'b1;
                end
            end

            default:     r = a;
        endcase

        zf_r = is_shift_i ? shift_zf : (is_logic_i ? logic_zf : add_zf_all);
        if (upd_zsp) begin
            zf = zf_r;
            sf = (sz == OSZ_8) ? r_zsp[7] : (sz == OSZ_16) ? r_zsp[15] : r_zsp[31];
            pf = parity8(r_zsp[7:0]);
        end

        fl[FL_CF]  = cf;
        fl[FL_PF]  = pf;
        fl[FL_AF]  = af;
        fl[FL_ZF]  = zf;
        fl[FL_SF]  = sf;
        fl[FL_OF]  = of;

        // When sh_cnt_i == 0, shl_m_c == shr_m_c == am already; 5-input final LUT fuses
        // {is_shift_i, is_shl_i, shl_m_c, shr_m_c, r} in 1 LUT after barrel stage 2.
        fast_res   = is_shift_i ? (is_shl_i ? shl_m_c : shr_m_c) : r;
        fast_flags = fl;
        fast_uzf   = zf_r;
    end

    // =========================================================================
    // 2-Cycle Slow ALU Cone: Cycle 1 Coarse Byte Shift & Operand Latch
    // =========================================================================
    logic [47:0] sh_coarse_c;
    logic [3:0]  sh_amt_lo_c;

    always_comb begin
        logic [4:0]  cnt5;
        logic [65:0] fun_in;
        logic [79:0] fun_pad;
        logic [5:0]  fun_amt;

        cnt5    = sh_cnt_i;
        fun_in  = 66'd0;
        fun_amt = 6'd0;

        case (op)
            ALU_ROL: begin
                case (sz)
                    OSZ_8:   begin fun_in = {50'd0, am[7:0], am[7:0]};   fun_amt = 6'd8  - {3'd0, cnt5[2:0]}; end
                    OSZ_16:  begin fun_in = {34'd0, am[15:0], am[15:0]}; fun_amt = 6'd16 - {2'd0, cnt5[3:0]}; end
                    default: begin fun_in = {2'b00, am, am};             fun_amt = 6'd32 - {1'b0, cnt5};      end
                endcase
            end
            ALU_ROR: begin
                case (sz)
                    OSZ_8:   begin fun_in = {49'd0, am[7:0], am[7:0], 1'b0};   fun_amt = {3'd0, cnt5[2:0]}; end
                    OSZ_16:  begin fun_in = {33'd0, am[15:0], am[15:0], 1'b0}; fun_amt = {2'd0, cnt5[3:0]}; end
                    default: begin fun_in = {1'b0, am, am, 1'b0};              fun_amt = {1'b0, cnt5};      end
                endcase
            end
            ALU_RCL: begin
                case (sz)
                    OSZ_8: begin
                        fun_in  = {48'd0, cf_in, am[7:0], cf_in, am[7:0]};
                        fun_amt = 6'd9 - {2'd0, mod9(cnt5)};
                    end
                    OSZ_16: begin
                        fun_in  = {32'd0, cf_in, am[15:0], cf_in, am[15:0]};
                        fun_amt = 6'd17 - {1'b0, mod17(cnt5)};
                    end
                    default: begin
                        fun_in  = {cf_in, am, cf_in, am};
                        fun_amt = 6'd33 - {1'b0, cnt5};
                    end
                endcase
            end
            ALU_RCR: begin
                case (sz)
                    OSZ_8: begin
                        fun_in  = {48'd0, cf_in, am[7:0], cf_in, am[7:0]};
                        fun_amt = {2'd0, mod9(cnt5)};
                    end
                    OSZ_16: begin
                        fun_in  = {32'd0, cf_in, am[15:0], cf_in, am[15:0]};
                        fun_amt = {1'b0, mod17(cnt5)};
                    end
                    default: begin
                        fun_in  = {cf_in, am, cf_in, am};
                        fun_amt = {1'b0, cnt5};
                    end
                endcase
            end
            ALU_SHLD: begin
                if (sz == OSZ_16) fun_in = {18'd0, am[15:0], shd_src[15:0], shd_src[15:0]};
                else              fun_in = {2'b00, am, shd_src};
                fun_amt = 6'd32 - {1'b0, cnt5};
            end
            ALU_SHRD: begin
                if (sz == OSZ_16) fun_in = {17'd0, shd_src[15:0], shd_src[15:0], am[15:0], 1'b0};
                else              fun_in = {1'b0, shd_src, am, 1'b0};
                fun_amt = {1'b0, cnt5};
            end
            default: ;
        endcase

        fun_pad     = {14'd0, fun_in};
        sh_amt_lo_c = fun_amt[3:0];
        case (fun_amt[5:4])
            2'd0:    sh_coarse_c = fun_pad[0  +: 48];
            2'd1:    sh_coarse_c = fun_pad[16 +: 48];
            default: sh_coarse_c = fun_pad[32 +: 48];
        endcase
    end

    logic [31:0] s1_am_q, s1_bm_q, s1_fl_q;
    logic [23:0] s1_a_hi_q;
    logic [47:0] s1_sh_coarse_q;
    logic [3:0]  s1_sh_amt_lo_q;
    logic        s1_cnt_nz_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            s1_am_q        <= 32'd0;
            s1_bm_q        <= 32'd0;
            s1_fl_q        <= 32'd0;
            s1_a_hi_q      <= 24'd0;
            s1_sh_coarse_q <= 48'd0;
            s1_sh_amt_lo_q <= 4'd0;
            s1_cnt_nz_q    <= 1'b0;
        end else if (s1_latch) begin
            s1_am_q        <= am;
            s1_bm_q        <= bm;
            s1_fl_q        <= flags_in;
            s1_a_hi_q      <= a[31:8];
            s1_sh_coarse_q <= sh_coarse_c;
            s1_sh_amt_lo_q <= sh_amt_lo_c;
            s1_cnt_nz_q    <= (sh_cnt_i != 5'd0);
        end
    end

    // =========================================================================
    // 2-Cycle Slow ALU Cone: Cycle 2 Fine 0..7 Shift, Bit Ops, BSF/BSR, BCD
    // =========================================================================
    always_comb begin
        logic [31:0] r, fl;
        logic        cf, pf, af, zf, sf, of;
        logic        upd_zsp;
        logic        msb_a, msb_r;
        logic [47:0] fun_out;
        logic [4:0]  bit_idx;
        logic [31:0] bit_mask;
        logic        bit_val;
        logic [7:0]  al0, al1;
        logic [15:0] ax16;
        logic        c0, c1, a1;

        r        = s1_am_q;
        fl       = s1_fl_q;
        cf       = s1_fl_q[FL_CF];
        pf       = s1_fl_q[FL_PF];
        af       = s1_fl_q[FL_AF];
        zf       = s1_fl_q[FL_ZF];
        sf       = s1_fl_q[FL_SF];
        of       = s1_fl_q[FL_OF];
        upd_zsp  = 1'b0;
        al0      = 8'd0;
        al1      = 8'd0;
        ax16     = 16'd0;
        c0       = 1'b0;
        c1       = 1'b0;
        a1       = 1'b0;

        msb_a    = (sz == OSZ_8) ? s1_am_q[7] : (sz == OSZ_16) ? s1_am_q[15] : s1_am_q[31];
        msb_r    = 1'b0;
        fun_out  = s1_sh_coarse_q >> s1_sh_amt_lo_q;
        bit_idx  = (sz == OSZ_16) ? {1'b0, s1_bm_q[3:0]} : s1_bm_q[4:0];
        bit_mask = 32'd1 << bit_idx;
        bit_val  = |(s1_am_q & bit_mask);

        case (op)
            ALU_ROL: begin
                if (s1_cnt_nz_q) begin
                    r     = fun_out[31:0] & wmask;
                    msb_r = (sz == OSZ_8) ? r[7] : (sz == OSZ_16) ? r[15] : r[31];
                    cf    = r[0];
                    of    = msb_r ^ cf;
                end
            end
            ALU_ROR: begin
                if (s1_cnt_nz_q) begin
                    r     = fun_out[32:1] & wmask;
                    msb_r = (sz == OSZ_8) ? r[7] : (sz == OSZ_16) ? r[15] : r[31];
                    cf    = msb_r;
                    of    = (sz == OSZ_8) ? (r[7] ^ r[6]) : (sz == OSZ_16) ? (r[15] ^ r[14]) : (r[31] ^ r[30]);
                end
            end
            ALU_RCL: begin
                if (s1_cnt_nz_q) begin
                    r     = fun_out[31:0] & wmask;
                    cf    = (sz == OSZ_8) ? fun_out[8] : (sz == OSZ_16) ? fun_out[16] : fun_out[32];
                    msb_r = (sz == OSZ_8) ? r[7] : (sz == OSZ_16) ? r[15] : r[31];
                    of    = msb_r ^ cf;
                end
            end
            ALU_RCR: begin
                if (s1_cnt_nz_q) begin
                    r  = fun_out[31:0] & wmask;
                    cf = (sz == OSZ_8) ? fun_out[8] : (sz == OSZ_16) ? fun_out[16] : fun_out[32];
                    of = (sz == OSZ_8) ? (r[7] ^ r[6]) : (sz == OSZ_16) ? (r[15] ^ r[14]) : (r[31] ^ r[30]);
                end
            end
            ALU_SHLD: begin
                if (s1_cnt_nz_q) begin
                    r       = fun_out[31:0] & wmask;
                    cf      = (sz == OSZ_16) ? fun_out[16] : fun_out[32];
                    msb_r   = (sz == OSZ_16) ? r[15] : r[31];
                    of      = msb_r ^ msb_a;
                    upd_zsp = 1'b1;
                end
            end
            ALU_SHRD: begin
                if (s1_cnt_nz_q) begin
                    r       = fun_out[32:1] & wmask;
                    cf      = fun_out[0];
                    msb_r   = (sz == OSZ_16) ? r[15] : r[31];
                    of      = msb_r ^ msb_a;
                    upd_zsp = 1'b1;
                end
            end

            ALU_BT:  begin r = s1_am_q; cf = bit_val; end
            ALU_BTS: begin r = s1_am_q | bit_mask;  cf = bit_val; end
            ALU_BTR: begin r = s1_am_q & ~bit_mask; cf = bit_val; end
            ALU_BTC: begin r = s1_am_q ^ bit_mask;  cf = bit_val; end

            ALU_BSF: begin
                if (s1_bm_q == 32'd0) begin
                    zf = 1'b1;
                    r  = s1_am_q;
                end else begin
                    zf = 1'b0;
                    if (|s1_bm_q[7:0])        r = {27'd0, 2'd0, ctz8(s1_bm_q[7:0])};
                    else if (|s1_bm_q[15:8])  r = {27'd0, 2'd1, ctz8(s1_bm_q[15:8])};
                    else if (|s1_bm_q[23:16]) r = {27'd0, 2'd2, ctz8(s1_bm_q[23:16])};
                    else                      r = {27'd0, 2'd3, ctz8(s1_bm_q[31:24])};
                end
            end

            ALU_BSR: begin
                if (s1_bm_q == 32'd0) begin
                    zf = 1'b1;
                    r  = s1_am_q;
                end else begin
                    zf = 1'b0;
                    if (|s1_bm_q[31:24])      r = {27'd0, 2'd3, clz8(s1_bm_q[31:24])};
                    else if (|s1_bm_q[23:16]) r = {27'd0, 2'd2, clz8(s1_bm_q[23:16])};
                    else if (|s1_bm_q[15:8])  r = {27'd0, 2'd1, clz8(s1_bm_q[15:8])};
                    else                      r = {27'd0, 2'd0, clz8(s1_bm_q[7:0])};
                end
            end

            ALU_DAA: begin
                al0 = s1_am_q[7:0];
                c0  = s1_fl_q[FL_CF];
                if ((al0[3:0] > 4'd9) || s1_fl_q[FL_AF]) begin
                    {c1, al1} = {1'b0, al0} + 9'h006;
                    c1 = c0 | c1;
                    a1 = 1'b1;
                end else begin
                    al1 = al0;
                    c1  = c0;
                    a1  = 1'b0;
                end
                if ((al0 > 8'h99) || c0) begin
                    al1 = al1 + 8'h60;
                    c1  = 1'b1;
                end else begin
                    c1  = 1'b0;
                end
                r  = {s1_a_hi_q, al1};
                cf = c1;
                af = a1;
                zf = (al1 == 8'd0);
                sf = al1[7];
                pf = parity8(al1);
            end

            ALU_DAS: begin
                al0 = s1_am_q[7:0];
                c0  = s1_fl_q[FL_CF];
                if ((al0[3:0] > 4'd9) || s1_fl_q[FL_AF]) begin
                    {c1, al1} = {1'b0, al0} - 9'h006;
                    c1 = c0 | c1;
                    a1 = 1'b1;
                end else begin
                    al1 = al0;
                    c1  = c0;
                    a1  = 1'b0;
                end
                if ((al0 > 8'h99) || c0) begin
                    al1 = al1 - 8'h60;
                    c1  = 1'b1;
                end
                r  = {s1_a_hi_q, al1};
                cf = c1;
                af = a1;
                zf = (al1 == 8'd0);
                sf = al1[7];
                pf = parity8(al1);
            end

            ALU_AAA: begin
                ax16 = {s1_a_hi_q[7:0], s1_am_q[7:0]};
                if ((ax16[3:0] > 4'd9) || s1_fl_q[FL_AF]) begin
                    ax16 = ax16 + 16'h0106;
                    af   = 1'b1;
                    cf   = 1'b1;
                end else begin
                    af   = 1'b0;
                    cf   = 1'b0;
                end
                r = {s1_a_hi_q[23:8], ax16[15:8], 4'd0, ax16[3:0]};
            end

            ALU_AAS: begin
                ax16 = {s1_a_hi_q[7:0], s1_am_q[7:0]};
                if ((ax16[3:0] > 4'd9) || s1_fl_q[FL_AF]) begin
                    ax16       = ax16 - 16'd6;
                    ax16[15:8] = ax16[15:8] - 8'd1;
                    af         = 1'b1;
                    cf         = 1'b1;
                end else begin
                    af         = 1'b0;
                    cf         = 1'b0;
                end
                r = {s1_a_hi_q[23:8], ax16[15:8], 4'd0, ax16[3:0]};
            end

            default: r = s1_am_q;
        endcase

        begin
            logic        szf_r;
            logic [31:0] sh_r;
            sh_r  = ((op == ALU_SHLD) ? fun_out[31:0] : fun_out[32:1]) & wmask;
            szf_r = (sh_r == 32'd0);
            if (upd_zsp) begin
                zf = szf_r;
                sf = (sz == OSZ_8) ? sh_r[7] : (sz == OSZ_16) ? sh_r[15] : sh_r[31];
                pf = parity8(sh_r[7:0]);
            end

            fl[FL_CF]  = cf;
            fl[FL_PF]  = pf;
            fl[FL_AF]  = af;
            fl[FL_ZF]  = zf;
            fl[FL_SF]  = sf;
            fl[FL_OF]  = of;

            slow_res   = r;
            slow_flags = fl;
            slow_uzf   = szf_r;
        end
    end

endmodule
