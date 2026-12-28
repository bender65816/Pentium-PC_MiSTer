// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 26-byte shift-down instruction queue + 2-stage D1A/D1B Family 5 (P55C) x86 decoder:
//   D1A: Prefix peeler, 16/32-bit ModR/M + SIB length/field extractor & queue pop -> pd_q
//   D1B: Fast-path single-cycle micro-op PLA & 2K x 64 M10K uROM entry-point dispatcher.
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Vol. 3).

module p55c_decode
    import cpu_p55c_pkg::*, p55c_fpu_mmx_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,
    input  logic         d1_stall_early,
    input  logic         d1_m2_need_hit,
    input  logic         d1_l1d_m1_hit,

    // Current mode defaults (from CS.D / CR0.PE / EFLAGS.VM)
    input  logic         default_32,

    // Registered F2->IQ push interface (up to 16 bytes from aligned 16B half-line)
    input  logic         iq_push_valid,
    input  logic [127:0] iq_push_data,
    input  logic [3:0]   iq_push_off,      // Starting byte offset in 16B chunk
    input  logic [4:0]   iq_push_len,      // Exact byte count to push (1..16)
    input  logic [3:0]   iq_push_br_len,   // Exact byte length of trailing predicted branch (1..15)
    input  logic [31:0]  iq_push_eip,
    input  logic         iq_push_pred_taken,
    input  logic [31:0]  iq_push_pred_target,
    input  logic         iq_push_fault_pf,
    input  logic         iq_push_fault_gp,
    input  logic [3:0]   iq_push_pf_err,
    output logic         iq_can_push,
    output logic         dec_btb_recover,
    output logic [31:0]  dec_btb_redir_eip,

    // Decoded instruction output (D1B -> D2)
    output logic         dec_valid,
    output logic         dec_use_urom,
    output logic [10:0]  dec_urom_entry,
    output uop_t         dec_fast_uop,

    // Decoded instruction context
    output logic [31:0]  dec_eip,
    output logic [3:0]   dec_inst_len,
    output logic [7:0]   dec_opcode,
    output logic         dec_is_0f,
    output logic [7:0]   dec_modrm,
    output logic         dec_is_mem,
    output logic [2:0]   dec_base_reg,
    output logic         dec_has_base,
    output logic [2:0]   dec_idx_reg,
    output logic         dec_has_idx,
    output logic [1:0]   dec_scale,
    output logic [31:0]  dec_disp,
    output logic [31:0]  dec_imm,
    output logic         dec_op32,
    output logic         dec_ad32,
    output op_sz_e       dec_opsz,
    output logic [2:0]   dec_seg,          // Effective data segment (0..5)
    output logic [1:0]   dec_rep,          // 0=none, 1=REPNE(F2), 2=REP/REPE(F3)
    output logic         dec_lock,
    output logic         dec_hi8_reg,      // 8-bit high reg (AH/CH/DH/BH) for reg
    output logic         dec_hi8_rm,       // 8-bit high reg for r/m
    output alu_op_e      dec_rmw_alu,      // Sub-ALU op for uROM RMW sequences
    output logic [3:0]   dec_cc,
    output logic         dec_pred_taken,
    output logic [31:0]  dec_pred_target,
    output logic         dec_fault_ud,
    output logic         dec_fault_gp,
    output logic         dec_fault_pf,
    output logic [3:0]   dec_pf_err,
    output logic         dec_is_fpu,
    output logic         dec_is_mmx,
    output logic         dec_is_fwait,
    output fpu_mem_sz_e  dec_fpu_mem_sz,
    output logic         dec_fpu_mem_rd
);

    // Stage D1A: 26-byte (208-bit) shift-down queue, prefix peeler & length decode
    // Max non-prefix x86 body is 11 bytes, so pushing up to 16 bytes whenever
    // iq_cnt_q <= 10 (max 26B) never deadlocks or overflows.
    logic [207:0] iq_vec_q;
    logic         iq_zero_q;
    (* maxfan = 64 *) logic [4:0] iq_cnt_q;
    logic [5:0]   iq_rem_with_pfx_q;
    logic [31:0]  iq_eip_q;
    logic         iq_pred_t_q;
    logic [4:0]   iq_pred_len_q;
    logic [31:0]  iq_pred_tgt_q;
    logic         dec_btb_recover_q;
    logic [31:0]  dec_btb_redir_eip_q;
    logic         iq_pf_q;
    logic         iq_gp_q;
    logic [3:0]   iq_pf_err_q;

    logic         pfx_op_q;
    logic         pfx_ad_q;
    logic         pfx_seg_en_q;
    logic [2:0]   pfx_seg_q;
    logic [1:0]   pfx_rep_q;
    logic         pfx_lock_q;
    logic [3:0]   pfx_cnt_q;
    logic [31:0]  pfx_start_eip_q;

    assign iq_can_push       = (iq_cnt_q <= 5'd10) && !iq_pf_q && !iq_gp_q && !iq_pred_t_q && !dec_btb_recover_q;
    assign dec_btb_recover   = dec_btb_recover_q;
    assign dec_btb_redir_eip = dec_btb_redir_eip_q;

    wire [7:0] win [0:11];
    genvar gi;
    generate
        for (gi = 0; gi < 12; gi = gi + 1) begin : g_win
            assign win[gi] = iq_vec_q[gi*8 +: 8];
        end
    endgenerate

    function automatic logic is_prefix_byte(input logic [7:0] b);
        case (b)
            8'hF0, 8'hF2, 8'hF3,
            8'h26, 8'h2E, 8'h36, 8'h3E, 8'h64, 8'h65,
            8'h66, 8'h67: return 1'b1;
            default:      return 1'b0;
        endcase
    endfunction

    wire        peel_one_pfx = (iq_cnt_q >= 5'd1) && is_prefix_byte(win[0]) && (pfx_cnt_q < 4'd15);
    wire        s1_op32      = pfx_op_q ? ~default_32 : default_32;
    wire        s1_ad32      = pfx_ad_q ? ~default_32 : default_32;

    function automatic logic [2:0] calc_modrm_len(
        input logic       ad32,
        input logic [7:0] m,
        input logic [7:0] s
    );
        if (m[7:6] == 2'b11) begin
            return 3'd1;
        end else if (ad32) begin
            if (m[2:0] == 3'b100) begin
                if (m[7:6] == 2'b00 && s[2:0] == 3'b101) return 3'd6;
                else if (m[7:6] == 2'b01)                return 3'd3;
                else if (m[7:6] == 2'b10)                return 3'd6;
                else                                     return 3'd2;
            end else begin
                if (m[7:6] == 2'b00 && m[2:0] == 3'b101) return 3'd5;
                else if (m[7:6] == 2'b01)                return 3'd2;
                else if (m[7:6] == 2'b10)                return 3'd5;
                else                                     return 3'd1;
            end
        end else begin
            if (m[7:6] == 2'b00 && m[2:0] == 3'd6) return 3'd3;
            else if (m[7:6] == 2'b01)              return 3'd2;
            else if (m[7:6] == 2'b10)              return 3'd3;
            else                                   return 3'd1;
        end
    endfunction

    logic [7:0]  s1_op0, s1_op1, s1_modrm, s1_sib;
    logic        s1_is_0f;
    logic [7:0]  s1_op;
    logic [3:0]  s1_op_end;
    logic        s1_need_modrm;
    logic [2:0]  s1_imm_bytes;
    logic        s1_imm_is_ptr;
    logic        s1_has_sib;
    logic        s1_is_mem;
    logic [2:0]  s1_disp_bytes;
    logic [2:0]  s1_base_reg, s1_idx_reg;
    logic        s1_has_base, s1_has_idx;
    logic [1:0]  s1_scale;
    logic        s1_def_ss;
    logic [3:0]  s1_disp_off, s1_imm_off;
    logic [3:0]  cur_len;
    logic [4:0]  total_inst_len;
    logic        len_gt_15;
    logic        bytes_ready;
    logic [31:0] s1_disp_val;
    logic [31:0] s1_imm_val;
    logic [15:0] s1_imm_seg_val;

    wire  [2:0]  m_len0 = calc_modrm_len(s1_ad32, win[1], win[2]);
    wire  [2:0]  m_len1 = (win[1][7:2] == 6'b0010_00) ? 3'd1 : calc_modrm_len(s1_ad32, win[2], win[3]);

    always_comb begin
        logic       nm0, nm1, ptr0;
        logic [2:0] imm0, imm1;
        logic [3:0] off0, off1, len0, len1;

        s1_op0  = win[0];
        s1_op1  = win[1];
        s1_is_0f = (s1_op0 == 8'h0F);
        s1_op    = s1_is_0f ? s1_op1 : s1_op0;
        s1_op_end = s1_is_0f ? 4'd2 : 4'd1;

        nm0  = 1'b0;
        imm0 = 3'd0;
        ptr0 = 1'b0;
        casez (s1_op0)
            8'b00_???_0??: nm0 = 1'b1;
            8'b00_???_100: imm0 = 3'd1;
            8'b00_???_101: imm0 = s1_op32 ? 3'd4 : 3'd2;
            8'h62, 8'h63:  nm0 = 1'b1;
            8'h68:         imm0 = s1_op32 ? 3'd4 : 3'd2;
            8'h6A:         imm0 = 3'd1;
            8'h69:         begin nm0 = 1'b1; imm0 = s1_op32 ? 3'd4 : 3'd2; end
            8'h6B:         begin nm0 = 1'b1; imm0 = 3'd1; end
            8'b0111_????:  imm0 = 3'd1;
            8'h80, 8'h82, 8'h83: begin nm0 = 1'b1; imm0 = 3'd1; end
            8'h81:               begin nm0 = 1'b1; imm0 = s1_op32 ? 3'd4 : 3'd2; end
            8'h84, 8'h85, 8'h86, 8'h87,
            8'h88, 8'h89, 8'h8A, 8'h8B,
            8'h8C, 8'h8D, 8'h8E, 8'h8F: nm0 = 1'b1;
            8'h9A, 8'hEA: begin imm0 = s1_op32 ? 3'd6 : 3'd4; ptr0 = 1'b1; end
            8'hA0, 8'hA1, 8'hA2, 8'hA3: imm0 = s1_ad32 ? 3'd4 : 3'd2;
            8'hA8: imm0 = 3'd1;
            8'hA9: imm0 = s1_op32 ? 3'd4 : 3'd2;
            8'b1011_0???: imm0 = 3'd1;
            8'b1011_1???: imm0 = s1_op32 ? 3'd4 : 3'd2;
            8'hC0, 8'hC1: begin nm0 = 1'b1; imm0 = 3'd1; end
            8'hC2, 8'hCA: imm0 = 3'd2;
            8'hC4, 8'hC5: nm0 = 1'b1;
            8'hC6: begin nm0 = 1'b1; imm0 = 3'd1; end
            8'hC7: begin nm0 = 1'b1; imm0 = s1_op32 ? 3'd4 : 3'd2; end
            8'hC8: imm0 = 3'd3;
            8'hCD: imm0 = 3'd1;
            8'hD0, 8'hD1, 8'hD2, 8'hD3: nm0 = 1'b1;
            8'hD4, 8'hD5: imm0 = 3'd1;
            8'b1101_1???: nm0 = 1'b1;
            8'hE0, 8'hE1, 8'hE2, 8'hE3,
            8'hE4, 8'hE5, 8'hE6, 8'hE7,
            8'hEB: imm0 = 3'd1;
            8'hE8, 8'hE9: imm0 = s1_op32 ? 3'd4 : 3'd2;
            8'hF6: begin
                nm0 = 1'b1;
                if (s1_op1[5:4] == 2'b00) imm0 = 3'd1;
            end
            8'hF7: begin
                nm0 = 1'b1;
                if (s1_op1[5:4] == 2'b00) imm0 = s1_op32 ? 3'd4 : 3'd2;
            end
            8'hFE, 8'hFF: nm0 = 1'b1;
            default: ;
        endcase

        nm1  = 1'b0;
        imm1 = 3'd0;
        case (s1_op1)
            8'h00, 8'h01, 8'h02, 8'h03,
            8'h20, 8'h21, 8'h22, 8'h23,
            8'hA3, 8'hA5, 8'hAB, 8'hAD, 8'hAF,
            8'hB0, 8'hB1, 8'hB2, 8'hB3, 8'hB4, 8'hB5,
            8'hB6, 8'hB7, 8'hBB, 8'hBC, 8'hBD, 8'hBE, 8'hBF,
            8'hC0, 8'hC1, 8'hC7: nm1 = 1'b1;
            8'h80, 8'h81, 8'h82, 8'h83, 8'h84, 8'h85, 8'h86, 8'h87,
            8'h88, 8'h89, 8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F:
                imm1 = s1_op32 ? 3'd4 : 3'd2;
            8'h90, 8'h91, 8'h92, 8'h93, 8'h94, 8'h95, 8'h96, 8'h97,
            8'h98, 8'h99, 8'h9A, 8'h9B, 8'h9C, 8'h9D, 8'h9E, 8'h9F:
                nm1 = 1'b1;
            8'hA4, 8'hAC, 8'hBA: begin nm1 = 1'b1; imm1 = 3'd1; end
            8'h60, 8'h61, 8'h62, 8'h63, 8'h64, 8'h65, 8'h66, 8'h67,
            8'h68, 8'h69, 8'h6A, 8'h6B, 8'h6E, 8'h6F,
            8'h74, 8'h75, 8'h76, 8'h7E, 8'h7F,
            8'hD1, 8'hD2, 8'hD3, 8'hD5, 8'hD8, 8'hD9, 8'hDB, 8'hDC, 8'hDD, 8'hDF,
            8'hE1, 8'hE2, 8'hE5, 8'hE8, 8'hE9, 8'hEB, 8'hEC, 8'hED, 8'hEF,
            8'hF1, 8'hF2, 8'hF3, 8'hF5, 8'hF8, 8'hF9, 8'hFA, 8'hFC, 8'hFD, 8'hFE: nm1 = 1'b1;
            8'h71, 8'h72, 8'h73: begin nm1 = 1'b1; imm1 = 3'd1; end
            default: ;
        endcase

        if (DOS_ULTIMATE) begin
            automatic logic [3:0] m_off0 = 4'd1 + {1'b0, m_len0};
            automatic logic [3:0] m_off1 = 4'd2 + {1'b0, m_len1};
            off0 = nm0 ? m_off0 : 4'd1;
            off1 = nm1 ? m_off1 : 4'd2;
        end else begin
            off0 = nm0 ? (4'd1 + {1'b0, m_len0}) : 4'd1;
            off1 = nm1 ? (4'd2 + {1'b0, m_len1}) : 4'd2;
        end
        len0 = off0 + {1'b0, imm0};
        len1 = off1 + {1'b0, imm1};

        s1_need_modrm = s1_is_0f ? nm1  : nm0;
        s1_imm_bytes  = s1_is_0f ? imm1 : imm0;
        s1_imm_is_ptr = !s1_is_0f && ptr0;
        s1_imm_off    = s1_is_0f ? off1 : off0;
        cur_len       = s1_is_0f ? len1 : len0;
    end

    always_comb begin
        logic        s1_moffs;
        logic [31:0] disp_w32;
        logic [31:0] imm_w32;
        s1_moffs      = !s1_is_0f && (s1_op0[7:2] == 6'b1010_00);
        s1_modrm      = s1_is_0f ? win[2] : win[1];
        s1_sib        = s1_is_0f ? win[3] : win[2];
        s1_has_sib    = 1'b0;
        s1_is_mem     = 1'b0;
        s1_disp_bytes = s1_moffs ? (s1_ad32 ? 3'd4 : 3'd2) : 3'd0;
        s1_base_reg   = 3'd0;
        s1_has_base   = 1'b0;
        s1_idx_reg    = 3'd0;
        s1_has_idx    = 1'b0;
        s1_scale      = 2'd0;
        s1_def_ss     = 1'b0;

        if (s1_need_modrm && s1_modrm[7:6] != 2'b11 && !(s1_is_0f && (s1_op1[7:2] == 6'b0010_00))) begin
            s1_is_mem = 1'b1;
            if (s1_ad32) begin
                if (s1_modrm[2:0] == 3'b100) begin
                    s1_has_sib = 1'b1;
                    s1_scale   = s1_sib[7:6];
                    s1_idx_reg = s1_sib[5:3];
                    s1_has_idx = (s1_sib[5:3] != 3'b100);
                    if (s1_modrm[7:6] == 2'b00 && s1_sib[2:0] == 3'b101) begin
                        s1_has_base   = 1'b0;
                        s1_disp_bytes = 3'd4;
                    end else begin
                        s1_has_base   = 1'b1;
                        s1_base_reg   = s1_sib[2:0];
                        s1_def_ss     = (s1_sib[2:0] == 3'd4 || s1_sib[2:0] == 3'd5);
                        s1_disp_bytes = (s1_modrm[7:6] == 2'b01) ? 3'd1 :
                                        (s1_modrm[7:6] == 2'b10) ? 3'd4 : 3'd0;
                    end
                end else if (s1_modrm[7:6] == 2'b00 && s1_modrm[2:0] == 3'b101) begin
                    s1_has_base   = 1'b0;
                    s1_disp_bytes = 3'd4;
                end else begin
                    s1_has_base   = 1'b1;
                    s1_base_reg   = s1_modrm[2:0];
                    s1_def_ss     = (s1_modrm[2:0] == 3'd5);
                    s1_disp_bytes = (s1_modrm[7:6] == 2'b01) ? 3'd1 :
                                    (s1_modrm[7:6] == 2'b10) ? 3'd4 : 3'd0;
                end
            end else begin
                case (s1_modrm[2:0])
                    3'd0: begin s1_has_base = 1'b1; s1_base_reg = 3'd3; s1_has_idx = 1'b1; s1_idx_reg = 3'd6; end
                    3'd1: begin s1_has_base = 1'b1; s1_base_reg = 3'd3; s1_has_idx = 1'b1; s1_idx_reg = 3'd7; end
                    3'd2: begin s1_has_base = 1'b1; s1_base_reg = 3'd5; s1_has_idx = 1'b1; s1_idx_reg = 3'd6; s1_def_ss = 1'b1; end
                    3'd3: begin s1_has_base = 1'b1; s1_base_reg = 3'd5; s1_has_idx = 1'b1; s1_idx_reg = 3'd7; s1_def_ss = 1'b1; end
                    3'd4: begin s1_has_base = 1'b1; s1_base_reg = 3'd6; end
                    3'd5: begin s1_has_base = 1'b1; s1_base_reg = 3'd7; end
                    3'd6: begin
                        if (s1_modrm[7:6] == 2'b00) begin
                            s1_has_base   = 1'b0;
                            s1_disp_bytes = 3'd2;
                        end else begin
                            s1_has_base = 1'b1; s1_base_reg = 3'd5; s1_def_ss = 1'b1;
                        end
                    end
                    3'd7: begin s1_has_base = 1'b1; s1_base_reg = 3'd3; end
                endcase
                if (s1_modrm[7:6] == 2'b01)      s1_disp_bytes = 3'd1;
                else if (s1_modrm[7:6] == 2'b10) s1_disp_bytes = 3'd2;
            end
        end

        s1_disp_off    = s1_op_end + (s1_need_modrm ? 4'd1 : 4'd0) + (s1_has_sib ? 4'd1 : 4'd0);
        total_inst_len = {1'b0, pfx_cnt_q} + {1'b0, cur_len};
        len_gt_15      = (total_inst_len > 5'd15);
        bytes_ready    = !peel_one_pfx && ({1'b0, cur_len} <= iq_cnt_q) && (iq_cnt_q != 5'd0);

        if (DOS_ULTIMATE) begin
            logic [31:0] imm0_m_w32, imm1_m_w32;
            case (m_len0)
                3'd1:    imm0_m_w32 = iq_vec_q[16 +: 32];
                3'd2:    imm0_m_w32 = iq_vec_q[24 +: 32];
                3'd3:    imm0_m_w32 = iq_vec_q[32 +: 32];
                3'd5:    imm0_m_w32 = iq_vec_q[48 +: 32];
                default: imm0_m_w32 = iq_vec_q[56 +: 32];
            endcase
            case (m_len1)
                3'd1:    imm1_m_w32 = iq_vec_q[24 +: 32];
                3'd2:    imm1_m_w32 = iq_vec_q[32 +: 32];
                3'd3:    imm1_m_w32 = iq_vec_q[40 +: 32];
                3'd5:    imm1_m_w32 = iq_vec_q[56 +: 32];
                default: imm1_m_w32 = iq_vec_q[64 +: 32];
            endcase
            imm_w32 = s1_is_0f ? (s1_need_modrm ? imm1_m_w32 : iq_vec_q[16 +: 32])
                               : (s1_need_modrm ? imm0_m_w32 : iq_vec_q[8  +: 32]);
        end else begin
            case (s1_imm_off)
                4'd1:    imm_w32 = iq_vec_q[8  +: 32];
                4'd2:    imm_w32 = iq_vec_q[16 +: 32];
                4'd3:    imm_w32 = iq_vec_q[24 +: 32];
                4'd4:    imm_w32 = iq_vec_q[32 +: 32];
                4'd5:    imm_w32 = iq_vec_q[40 +: 32];
                4'd6:    imm_w32 = iq_vec_q[48 +: 32];
                4'd7:    imm_w32 = iq_vec_q[56 +: 32];
                default: imm_w32 = iq_vec_q[64 +: 32];
            endcase
        end
        s1_imm_seg_val = 16'd0;
        case (s1_imm_bytes)
            3'd1: s1_imm_val = {{24{imm_w32[7]}},  imm_w32[7:0]};
            3'd2: s1_imm_val = {{16{imm_w32[15]}}, imm_w32[15:0]};
            3'd3: begin
                s1_imm_val     = {16'd0, imm_w32[15:0]};
                s1_imm_seg_val = {8'd0,  imm_w32[23:16]};
            end
            3'd4: begin
                if (s1_imm_is_ptr) begin
                    s1_imm_val     = {16'd0, imm_w32[15:0]};
                    s1_imm_seg_val = imm_w32[31:16];
                end else begin
                    s1_imm_val = imm_w32;
                end
            end
            3'd6: begin
                s1_imm_val     = imm_w32;
                s1_imm_seg_val = iq_vec_q[40 +: 16];
            end
            default: s1_imm_val = 32'd0;
        endcase

        if (DOS_ULTIMATE) begin
            // Evaluate ModR/M displacement offset, byte mux, and sign-extension purely from
            // win[0]==0F, s1_ad32, modrm, and sib IN PARALLEL with the 256-opcode s1_need_modrm PLA.
            logic        raw_has_sib;
            logic [2:0]  raw_disp_b;
            logic [15:0] fast_seg16;
            logic [31:0] raw_dw32, raw_dval, non_mrm_dval;
            raw_has_sib = s1_ad32 && (s1_modrm[7:6] != 2'b11) && (s1_modrm[2:0] == 3'b100);
            raw_disp_b  = 3'd0;
            if (s1_modrm[7:6] != 2'b11) begin
                if (s1_ad32) begin
                    if (s1_modrm[2:0] == 3'b100) begin
                        if ((s1_modrm[7:6] == 2'b00 && s1_sib[2:0] == 3'b101) || (s1_modrm[7:6] == 2'b10))
                            raw_disp_b = 3'd4;
                        else if (s1_modrm[7:6] == 2'b01)
                            raw_disp_b = 3'd1;
                    end else if ((s1_modrm[7:6] == 2'b00 && s1_modrm[2:0] == 3'b101) || (s1_modrm[7:6] == 2'b10)) begin
                        raw_disp_b = 3'd4;
                    end else if (s1_modrm[7:6] == 2'b01) begin
                        raw_disp_b = 3'd1;
                    end
                end else begin
                    if ((s1_modrm[7:6] == 2'b00 && s1_modrm[2:0] == 3'd6) || (s1_modrm[7:6] == 2'b10))
                        raw_disp_b = 3'd2;
                    else if (s1_modrm[7:6] == 2'b01)
                        raw_disp_b = 3'd1;
                end
            end
            case ({s1_is_0f, raw_has_sib})
                2'b00:   raw_dw32 = iq_vec_q[16 +: 32];
                2'b01,
                2'b10:   raw_dw32 = iq_vec_q[24 +: 32];
                default: raw_dw32 = iq_vec_q[32 +: 32];
            endcase
            fast_seg16 = (!s1_is_0f && (s1_op0 == 8'hC8)) ? {8'd0, iq_vec_q[24 +: 8]} :
                         (!s1_is_0f && (s1_op0 == 8'h9A || s1_op0 == 8'hEA))
                             ? (s1_op32 ? iq_vec_q[40 +: 16] : iq_vec_q[24 +: 16])
                             : 16'd0;
            case (raw_disp_b)
                3'd1:    raw_dval = {{24{raw_dw32[7]}},  raw_dw32[7:0]};
                3'd2:    raw_dval = {{16{raw_dw32[15]}}, raw_dw32[15:0]};
                3'd4:    raw_dval = raw_dw32;
                default: raw_dval = 32'd0;
            endcase
            disp_w32     = raw_dw32;
            non_mrm_dval = s1_moffs ? (s1_ad32 ? iq_vec_q[8 +: 32] : {16'd0, iq_vec_q[8 +: 16]})
                                    : {16'd0, fast_seg16};
            s1_disp_val  = s1_need_modrm ? raw_dval : non_mrm_dval;
        end else begin
            case (s1_disp_off[2:0])
                3'd1:    disp_w32 = iq_vec_q[8  +: 32];
                3'd2:    disp_w32 = iq_vec_q[16 +: 32];
                3'd3:    disp_w32 = iq_vec_q[24 +: 32];
                default: disp_w32 = iq_vec_q[32 +: 32];
            endcase
            case (s1_disp_bytes)
                3'd1:    s1_disp_val = {{24{disp_w32[7]}}, disp_w32[7:0]};
                3'd2:    s1_disp_val = {s1_moffs ? 16'd0 : {16{disp_w32[15]}}, disp_w32[15:0]};
                3'd4:    s1_disp_val = disp_w32;
                default: s1_disp_val = {16'd0, s1_imm_seg_val};
            endcase
        end
    end

    // 2-stage logarithmic byte shifters: push shifts purely by registered iq_cnt_q,
    // and pop shifts the merged vector right by pop_amt_c (decoupling cur_len from push).
    logic [207:0] merged_push_c;
    logic [207:0] pop_shifted_c;
    logic         do_iq_push;
    logic         pd_ready;
    logic         btb_mismatch_c;
    logic         simul_pop_ok_c;
    logic         do_peel_c;
    logic         do_emit_pop_c;
    logic [3:0]   pop_amt_c;
    logic [4:0]   iq_cnt_pop_c;

    always_comb begin
        logic [127:0] r4, r1, pmask, pchunk;
        logic [207:0] l4, push_at_cnt, p4;

        pop_amt_c = peel_one_pfx ? 4'd1 : cur_len;

        case (iq_push_off[3:2])
            2'd0:    r4 = iq_push_data;
            2'd1:    r4 = {32'd0, iq_push_data[127:32]};
            2'd2:    r4 = {64'd0, iq_push_data[127:64]};
            default: r4 = {96'd0, iq_push_data[127:96]};
        endcase
        case (iq_push_off[1:0])
            2'd0:    r1 = r4;
            2'd1:    r1 = {8'd0,  r4[127:8]};
            2'd2:    r1 = {16'd0, r4[127:16]};
            default: r1 = {24'd0, r4[127:24]};
        endcase
        for (int b = 0; b < 16; b = b + 1) begin
            pmask[b*8 +: 8] = (b[4:0] < iq_push_len) ? 8'hFF : 8'h00;
        end
        pchunk = do_iq_push ? (r1 & pmask) : 128'd0;

        case (iq_cnt_q[3:2])
            2'd0:    l4 = {80'd0, pchunk};
            2'd1:    l4 = {48'd0, pchunk, 32'd0};
            default: l4 = {16'd0, pchunk, 64'd0};
        endcase
        case (iq_cnt_q[1:0])
            2'd0:    push_at_cnt = l4;
            2'd1:    push_at_cnt = {l4[199:0], 8'd0};
            2'd2:    push_at_cnt = {l4[191:0], 16'd0};
            default: push_at_cnt = {l4[183:0], 24'd0};
        endcase

        merged_push_c = (iq_zero_q ? 208'd0 : iq_vec_q) | push_at_cnt;

        case (pop_amt_c[3:2])
            2'd0:    p4 = merged_push_c;
            2'd1:    p4 = {32'd0, merged_push_c[207:32]};
            default: p4 = {64'd0, merged_push_c[207:64]};
        endcase
        case (pop_amt_c[1:0])
            2'd0:    pop_shifted_c = p4;
            2'd1:    pop_shifted_c = {8'd0,  p4[207:8]};
            2'd2:    pop_shifted_c = {16'd0, p4[207:16]};
            default: pop_shifted_c = {24'd0, p4[207:24]};
        endcase
    end

    // Pre-decoded D1A -> D1B pipeline register (cuts length chain from opcode PLA).
    typedef struct packed {
        logic        valid;
        logic [31:0] eip;
        logic [3:0]  inst_len;
        logic [7:0]  op;
        logic        is_0f;
        logic [7:0]  modrm_b;
        logic        need_modrm;
        logic        is_mem;
        logic [2:0]  base_reg;
        logic        has_base;
        logic [2:0]  idx_reg;
        logic        has_idx;
        logic [1:0]  scale;
        logic        def_ss;
        logic [31:0] disp_val;
        logic [31:0] imm_val;
        logic        eff_op32;
        logic        eff_ad32;
        logic        eff_seg_en;
        logic [2:0]  eff_seg;
        logic [1:0]  eff_rep;
        logic        eff_lock;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic        fault_pf;
        logic        fault_gp;
        logic [3:0]  pf_err;
    } predec_t;

    predec_t pd_q, pd_skid_q, d1a_pkt_c;
    logic    d1a_emit_c;

    wire [31:0] s1_start_eip    = (pfx_cnt_q != 4'd0) ? pfx_start_eip_q : iq_eip_q;
    wire [5:0]  iq_rem_with_pfx = iq_rem_with_pfx_q;
    wire [5:0]  iq_pre_budget_c = {1'b0, iq_cnt_q} - {1'b0, iq_pred_len_q};
    wire [26:0] iq_eip_hi_p1_c  = iq_eip_q[31:5] + 27'd1;
    logic [15:0] s1_eip_carry_tbl_c;
    logic [15:0] s1_btb_ex_tbl_c;
    always_comb begin
        for (int k = 0; k < 16; k = k + 1) begin
            logic [5:0] s6;
            s6 = {1'b0, iq_eip_q[4:0]} + 6'(k);
            s1_eip_carry_tbl_c[k] = s6[5];
            s1_btb_ex_tbl_c[k]    = (iq_rem_with_pfx == {1'b0, iq_pred_len_q}) &&
                                    (iq_cnt_q != 5'd0) && (iq_cnt_q == 5'(k));
        end
    end
    wire        pop_eip_c5_c    = peel_one_pfx ? (&iq_eip_q[4:0]) : s1_eip_carry_tbl_c[cur_len];
    wire [5:0]  pop_eip_lo6_c   = {1'b0, iq_eip_q[4:0]} + {2'b00, pop_amt_c};
    wire [31:0] s1_pop_eip      = DOS_ULTIMATE
                                  ? {pop_eip_c5_c ? iq_eip_hi_p1_c : iq_eip_q[31:5], pop_eip_lo6_c[4:0]}
                                  : (iq_eip_q + {28'd0, pop_amt_c});

    assign      do_iq_push        = iq_push_valid && iq_can_push;
    assign      pd_ready          = !pd_skid_q.valid;
    (* keep = 1 *) logic [15:0] s1_emit_len_ok_c;
    (* keep = 1 *) logic [15:0] s1_mism_len_c;
    wire        s1_pred_chk_c = iq_pred_t_q && !iq_pf_q && !iq_gp_q;
    wire        s1_rem_gt_c   = (iq_rem_with_pfx >  {1'b0, iq_pred_len_q}) && !iq_pre_budget_c[5];
    wire        s1_rem_eq_c   = (iq_rem_with_pfx == {1'b0, iq_pred_len_q});
    always_comb begin
        for (int k = 0; k < 16; k = k + 1) begin
            logic k_rdy, k_pre, k_ex, k_ok_pred;
            k_rdy     = (iq_cnt_q != 5'd0) && (5'(k) <= iq_cnt_q);
            k_pre     = k_rdy && s1_rem_gt_c && (iq_pre_budget_c[4:0] >= 5'(k));
            k_ex      = k_rdy && s1_rem_eq_c && (iq_cnt_q == 5'(k));
            k_ok_pred = !s1_pred_chk_c || k_pre || k_ex;
            s1_emit_len_ok_c[k] = k_rdy && k_ok_pred;
            s1_mism_len_c[k]    = s1_pred_chk_c && !k_pre && !k_ex;
        end
    end
    wire [4:0]  iq_cnt_push_c     = iq_cnt_q + iq_push_len;
    assign      iq_cnt_pop_c      = iq_cnt_q - {1'b0, pop_amt_c};
    wire [4:0]  iq_cnt_push_pop_c = iq_cnt_push_c - {1'b0, pop_amt_c};
    wire [5:0]  iq_rem_push_c     = iq_rem_with_pfx_q + {1'b0, iq_push_len};
    (* maxfan = 64 *) wire d1_stall_c = d1_stall_early || (d1_m2_need_hit && !d1_l1d_m1_hit);
    (* keep = 1 *) wire btb_is_ex_c = (iq_rem_with_pfx == {1'b0, iq_pred_len_q}) && (iq_cnt_q != 5'd0);
    wire        btb_exact_c       = DOS_ULTIMATE
                                    ? (!peel_one_pfx && s1_btb_ex_tbl_c[cur_len])
                                    : (!peel_one_pfx && btb_is_ex_c && (iq_cnt_q == {1'b0, cur_len}));
    assign      btb_mismatch_c    = !peel_one_pfx && s1_mism_len_c[cur_len];
    assign      simul_pop_ok_c    = !do_iq_push ||
                                    ((iq_cnt_q != 5'd0) && !iq_pred_t_q && !iq_pf_q && !iq_gp_q &&
                                     !iq_push_fault_pf && !iq_push_fault_gp);
    (* keep = 1 *) wire s1_can_emit_c = simul_pop_ok_c && pd_ready && !dec_btb_recover_q && !peel_one_pfx;
    assign      do_peel_c         = simul_pop_ok_c && pd_ready && !dec_btb_recover_q && peel_one_pfx;
    assign      do_emit_pop_c     = s1_can_emit_c && s1_emit_len_ok_c[cur_len];
    (* keep = 1 *) wire do_emit_eip_c  = s1_can_emit_c && s1_emit_len_ok_c[cur_len];
    (* keep = 1 *) wire btb_mism_eip_c = !peel_one_pfx && s1_mism_len_c[cur_len];

    // Prevent Quartus from inferring slow LAB-wide |sclr on upper zero-filled IQ bytes [207:120];
    // on rst/flush iq_zero_q<=1 already invalidates iq_vec_q, so flush never needs to gate [207:120].
    wire           iq_vec_do_pop_c  = (do_peel_c || do_emit_pop_c);
    wire           iq_vec_do_push_c = do_iq_push && !iq_push_fault_pf && !iq_push_fault_gp;
    wire [207:120] iq_vec_hi_next_c = iq_vec_do_pop_c  ? pop_shifted_c[207:120] :
                                      iq_vec_do_push_c ? merged_push_c[207:120] : iq_vec_q[207:120];
    always_ff @(posedge clk_cpu) begin
        iq_vec_q[207:120] <= iq_vec_hi_next_c;
    end

    always_comb begin
        d1a_emit_c          = pd_ready && !peel_one_pfx &&
                              !btb_mismatch_c && !dec_btb_recover_q &&
                              (do_emit_pop_c || (!do_iq_push && (iq_pf_q || iq_gp_q)));
        d1a_pkt_c           = '0;
        d1a_pkt_c.valid     = d1a_emit_c;
        d1a_pkt_c.eip       = s1_start_eip;
        d1a_pkt_c.inst_len  = total_inst_len[3:0];
        d1a_pkt_c.op        = s1_op;
        d1a_pkt_c.is_0f     = s1_is_0f;
        d1a_pkt_c.modrm_b   = s1_modrm;
        d1a_pkt_c.need_modrm = s1_need_modrm;
        d1a_pkt_c.is_mem    = s1_is_mem;
        d1a_pkt_c.base_reg  = s1_base_reg;
        d1a_pkt_c.has_base  = s1_has_base;
        d1a_pkt_c.idx_reg   = s1_idx_reg;
        d1a_pkt_c.has_idx   = s1_has_idx;
        d1a_pkt_c.scale     = s1_scale;
        d1a_pkt_c.def_ss    = s1_def_ss;
        d1a_pkt_c.disp_val  = s1_disp_val;
        d1a_pkt_c.imm_val   = s1_imm_val;
        d1a_pkt_c.eff_op32  = s1_op32;
        d1a_pkt_c.eff_ad32    = s1_ad32;
        d1a_pkt_c.eff_seg_en  = pfx_seg_en_q;
        d1a_pkt_c.eff_seg     = pfx_seg_q;
        d1a_pkt_c.eff_rep     = pfx_rep_q;
        d1a_pkt_c.eff_lock    = pfx_lock_q;
        d1a_pkt_c.pred_taken  = iq_pred_t_q && btb_exact_c;
        d1a_pkt_c.pred_target = iq_pred_tgt_q;
        d1a_pkt_c.fault_pf    = !bytes_ready && iq_pf_q;
        d1a_pkt_c.fault_gp    = bytes_ready ? len_gt_15 : iq_gp_q;
        d1a_pkt_c.pf_err      = iq_pf_err_q;
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            iq_zero_q         <= 1'b1;
            iq_cnt_q          <= 5'd0;
            iq_rem_with_pfx_q <= 6'd0;
            iq_pred_t_q       <= 1'b0;
            iq_pred_len_q     <= 5'd0;
            dec_btb_recover_q <= 1'b0;
            if (DOS_ULTIMATE && !dec_btb_recover_q) begin
                dec_btb_redir_eip_q <= s1_start_eip;
            end
            if (DOS_ULTIMATE && do_iq_push && (iq_push_fault_pf || (!iq_push_fault_gp && iq_push_pred_taken))) begin
                iq_pred_tgt_q <= iq_push_pred_target;
            end
            iq_pf_q           <= 1'b0;
            iq_gp_q           <= 1'b0;
            pfx_op_q          <= 1'b0;
            pfx_ad_q          <= 1'b0;
            pfx_seg_en_q      <= 1'b0;
            pfx_seg_q         <= SEG_DS;
            pfx_rep_q         <= 2'd0;
            pfx_lock_q        <= 1'b0;
            pfx_cnt_q         <= 4'd0;
            pd_q.valid        <= 1'b0;
            pd_q.fault_pf     <= 1'b0;
            pd_q.fault_gp     <= 1'b0;
            pd_skid_q.valid   <= 1'b0;
            pd_skid_q.fault_pf <= 1'b0;
            pd_skid_q.fault_gp <= 1'b0;
        end else begin
            dec_btb_recover_q <= 1'b0;
            if (DOS_ULTIMATE && !dec_btb_recover_q) begin
                dec_btb_redir_eip_q <= s1_start_eip;
            end
            if (DOS_ULTIMATE && do_iq_push && (iq_push_fault_pf || (!iq_push_fault_gp && iq_push_pred_taken))) begin
                iq_pred_tgt_q <= iq_push_pred_target;
            end

            if (!pd_skid_q.valid) begin
                pd_skid_q <= d1a_pkt_c;
            end
            pd_skid_q.valid <= d1_stall_c && (pd_skid_q.valid || (pd_q.valid && d1a_emit_c));

            if (!d1_stall_c || !pd_q.valid) begin
                pd_q <= pd_skid_q.valid ? pd_skid_q : d1a_pkt_c;
            end
            pd_q.valid <= d1_stall_c ? (pd_q.valid || d1a_emit_c) : (pd_skid_q.valid || d1a_emit_c);

            if (do_peel_c) begin
                if (pfx_cnt_q == 4'd0) pfx_start_eip_q <= iq_eip_q;
                pfx_cnt_q <= pfx_cnt_q + 4'd1;
                if (win[0] == 8'hF0) pfx_lock_q <= 1'b1;
                if ((win[0] == 8'hF2) || (win[0] == 8'hF3))
                    pfx_rep_q <= win[0][0] ? 2'd2 : 2'd1;
                if ((win[0] == 8'h26) || (win[0] == 8'h2E) || (win[0] == 8'h36) ||
                    (win[0] == 8'h3E) || (win[0] == 8'h64) || (win[0] == 8'h65)) begin
                    pfx_seg_en_q <= 1'b1;
                    pfx_seg_q    <= win[0][6] ? (win[0][0] ? SEG_GS : SEG_FS) :
                                    (win[0][4] ? (win[0][3] ? SEG_DS : SEG_SS) :
                                                 (win[0][3] ? SEG_CS : SEG_ES));
                end
                if (win[0] == 8'h66) pfx_op_q <= 1'b1;
                if (win[0] == 8'h67) pfx_ad_q <= 1'b1;
            end else if (do_emit_pop_c) begin
                pfx_op_q     <= 1'b0;
                pfx_ad_q     <= 1'b0;
                pfx_seg_en_q <= 1'b0;
                pfx_rep_q    <= 2'd0;
                pfx_lock_q   <= 1'b0;
                pfx_cnt_q    <= 4'd0;
            end

            if (do_iq_push && (do_peel_c || do_emit_pop_c)) begin
                if (iq_push_pred_taken) begin
                    iq_pred_t_q   <= 1'b1;
                    iq_pred_len_q <= {1'b0, iq_push_br_len};
                    if (!DOS_ULTIMATE) iq_pred_tgt_q <= iq_push_pred_target;
                end
                iq_vec_q[119:0]   <= pop_shifted_c[119:0];
                iq_zero_q         <= 1'b0;
                iq_cnt_q          <= iq_cnt_push_pop_c;
                iq_rem_with_pfx_q <= do_peel_c ? iq_rem_push_c : {1'b0, iq_cnt_push_pop_c};
            end else if (do_iq_push) begin
                if (iq_push_fault_pf) begin
                    iq_pf_q       <= 1'b1;
                    iq_pf_err_q   <= iq_push_pf_err;
                    if (!DOS_ULTIMATE) iq_pred_tgt_q <= iq_push_pred_target;
                end else if (iq_push_fault_gp) begin
                    iq_gp_q <= 1'b1;
                end else begin
                    if (iq_push_pred_taken) begin
                        iq_pred_t_q   <= 1'b1;
                        iq_pred_len_q <= {1'b0, iq_push_br_len};
                        if (!DOS_ULTIMATE) iq_pred_tgt_q <= iq_push_pred_target;
                    end
                    iq_vec_q[119:0]   <= merged_push_c[119:0];
                    iq_zero_q         <= 1'b0;
                    iq_cnt_q          <= iq_cnt_push_c;
                    iq_rem_with_pfx_q <= iq_rem_push_c;
                end
            end else if (do_peel_c) begin
                iq_vec_q[119:0] <= pop_shifted_c[119:0];
                iq_cnt_q <= iq_cnt_pop_c;
            end else if (do_emit_pop_c) begin
                iq_vec_q[119:0]   <= pop_shifted_c[119:0];
                iq_cnt_q          <= iq_cnt_pop_c;
                iq_rem_with_pfx_q <= {1'b0, iq_cnt_pop_c};
                if (iq_pred_t_q && btb_exact_c) begin
                    iq_pred_t_q <= 1'b0;
                end
            end else if (pd_ready && !dec_btb_recover_q) begin
                if (btb_mismatch_c) begin
                    dec_btb_recover_q   <= 1'b1;
                    if (!DOS_ULTIMATE) dec_btb_redir_eip_q <= s1_start_eip;
                    iq_zero_q           <= 1'b1;
                    iq_cnt_q            <= 5'd0;
                    iq_rem_with_pfx_q   <= 6'd0;
                    iq_pred_t_q         <= 1'b0;
                    pfx_op_q            <= 1'b0;
                    pfx_ad_q            <= 1'b0;
                    pfx_seg_en_q        <= 1'b0;
                    pfx_rep_q           <= 2'd0;
                    pfx_lock_q          <= 1'b0;
                    pfx_cnt_q           <= 4'd0;
                end else if (iq_pf_q || iq_gp_q) begin
                    iq_pf_q           <= 1'b0;
                    iq_gp_q           <= 1'b0;
                    pfx_op_q          <= 1'b0;
                    pfx_ad_q          <= 1'b0;
                    pfx_seg_en_q      <= 1'b0;
                    pfx_rep_q         <= 2'd0;
                    pfx_lock_q        <= 1'b0;
                    pfx_cnt_q         <= 4'd0;
                    iq_rem_with_pfx_q <= {1'b0, iq_cnt_q};
                end
            end
        end
    end

    wire iq_eip_use_pop_ctl_c = DOS_ULTIMATE ? do_emit_eip_c  : do_emit_pop_c;
    wire iq_eip_use_msm_ctl_c = DOS_ULTIMATE ? btb_mism_eip_c : btb_mismatch_c;
    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            iq_eip_q <= 32'd0;
        end else if (do_iq_push && (do_peel_c || iq_eip_use_pop_ctl_c)) begin
            iq_eip_q <= s1_pop_eip;
        end else if (do_iq_push) begin
            if (iq_cnt_q == 5'd0) iq_eip_q <= iq_push_eip;
        end else if (do_peel_c) begin
            iq_eip_q <= s1_pop_eip;
        end else if (iq_eip_use_pop_ctl_c) begin
            iq_eip_q <= (iq_pred_t_q && btb_exact_c) ? iq_pred_tgt_q : s1_pop_eip;
        end else if (pd_ready && !dec_btb_recover_q && iq_eip_use_msm_ctl_c) begin
            iq_eip_q <= s1_start_eip;
        end
    end


    // Stage D1B: Synchronous M10K opcode decode ROMs (2Kx64 main + 1Kx64 group)
    function automatic logic [5:0] classify_grp_op(input logic is_0f_i, input logic [7:0] op_i);
        // Returns {is_grp, grp_id[4:0]} for the 32 ModR/M reg-dependent opcodes
        if (!is_0f_i) begin
            case (op_i)
                8'h80: return 6'b1_00000; 8'h81: return 6'b1_00001;
                8'h82: return 6'b1_00010; 8'h83: return 6'b1_00011;
                8'h8C: return 6'b1_00100; 8'h8E: return 6'b1_00101; 8'h8F: return 6'b1_00110;
                8'hC0: return 6'b1_00111; 8'hC1: return 6'b1_01000;
                8'hC6: return 6'b1_01001; 8'hC7: return 6'b1_01010;
                8'hD0: return 6'b1_01011; 8'hD1: return 6'b1_01100;
                8'hD2: return 6'b1_01101; 8'hD3: return 6'b1_01110;
                8'hD9: return 6'b1_01111; 8'hDB: return 6'b1_10000;
                8'hDD: return 6'b1_10001; 8'hDF: return 6'b1_10010;
                8'hF6: return 6'b1_10011; 8'hF7: return 6'b1_10100;
                8'hFE: return 6'b1_10101; 8'hFF: return 6'b1_10110;
                default: return 6'b0_00000;
            endcase
        end else begin
            case (op_i)
                8'h00: return 6'b1_10111; 8'h01: return 6'b1_11000;
                8'h20: return 6'b1_11001; 8'h22: return 6'b1_11010;
                8'h71: return 6'b1_11011; 8'h72: return 6'b1_11100; 8'h73: return 6'b1_11101;
                8'hBA: return 6'b1_11110; 8'hC7: return 6'b1_11111;
                default: return 6'b0_00000;
            endcase
        end
    endfunction

    // Single 6-LUT M10K enable directly from late d1_l1d_m1_hit without cascading through d1_stall.
    wire          rom_en_c        = !pd_q.valid || (!d1_stall_early && (!d1_m2_need_hit || d1_l1d_m1_hit));
    predec_t      pd_src_c;
    assign        pd_src_c        = pd_skid_q.valid ? pd_skid_q : d1a_pkt_c;
    wire [5:0]    src_grp_c       = classify_grp_op(pd_src_c.is_0f, pd_src_c.op);
    wire [10:0]   rom_main_addr_c = {pd_src_c.is_0f, pd_src_c.op, pd_src_c.is_mem, pd_src_c.eff_op32};
    wire [9:0]    rom_grp_addr_c  = {src_grp_c[4:0], pd_src_c.modrm_b[5:3], pd_src_c.is_mem, pd_src_c.eff_op32};

    (* romstyle = "M10K" *) logic [59:0] main_rom [0:2047];
    (* romstyle = "M10K" *) logic [59:0] grp_rom  [0:1023];
    logic [59:0] main_rom_q;
    logic [59:0] grp_rom_q;
    logic        pd_is_grp_q;

    initial begin
        main_rom[   0]=60'h0001CAA22010600; main_rom[   1]=60'h0001CAA22010600; main_rom[   2]=60'h80207E200010608; main_rom[   3]=60'h80207E200010608;
        main_rom[   4]=60'h0001CAA22020600; main_rom[   5]=60'h0001CAA22040600; main_rom[   6]=60'h80207E200020608; main_rom[   7]=60'h80207E200040608;
        main_rom[   8]=60'h0001C6642010000; main_rom[   9]=60'h0001C6642010000; main_rom[  10]=60'h0001C66E6010000; main_rom[  11]=60'h0001C66E6010000;
        main_rom[  12]=60'h0001C6642020000; main_rom[  13]=60'h0001C6642040000; main_rom[  14]=60'h0001C66E6020000; main_rom[  15]=60'h0001C66E6040000;
        main_rom[  16]=60'h000180262010000; main_rom[  17]=60'h000180262010000; main_rom[  18]=60'h000180262010000; main_rom[  19]=60'h000180262010000;
        main_rom[  20]=60'h000180262020000; main_rom[  21]=60'h000180262040000; main_rom[  22]=60'h000180262020000; main_rom[  23]=60'h000180262040000;
        main_rom[  24]=60'h86007E200020000; main_rom[  25]=60'h86007E200040000; main_rom[  26]=60'h86007E200020000; main_rom[  27]=60'h86007E200040000;
        main_rom[  28]=60'h86407E200020000; main_rom[  29]=60'h86407E200040000; main_rom[  30]=60'h86407E200020000; main_rom[  31]=60'h86407E200040000;
        main_rom[  32]=60'h00024AA22010800; main_rom[  33]=60'h00024AA22010800; main_rom[  34]=60'h80207E200010808; main_rom[  35]=60'h80207E200010808;
        main_rom[  36]=60'h00024AA22020800; main_rom[  37]=60'h00024AA22040800; main_rom[  38]=60'h80207E200020808; main_rom[  39]=60'h80207E200040808;
        main_rom[  40]=60'h000246642010000; main_rom[  41]=60'h000246642010000; main_rom[  42]=60'h0002466E6010000; main_rom[  43]=60'h0002466E6010000;
        main_rom[  44]=60'h000246642020000; main_rom[  45]=60'h000246642040000; main_rom[  46]=60'h0002466E6020000; main_rom[  47]=60'h0002466E6040000;
        main_rom[  48]=60'h000200262010000; main_rom[  49]=60'h000200262010000; main_rom[  50]=60'h000200262010000; main_rom[  51]=60'h000200262010000;
        main_rom[  52]=60'h000200262020000; main_rom[  53]=60'h000200262040000; main_rom[  54]=60'h000200262020000; main_rom[  55]=60'h000200262040000;
        main_rom[  56]=60'h86007E200020000; main_rom[  57]=60'h86007E200040000; main_rom[  58]=60'h86007E200020000; main_rom[  59]=60'h86007E200040000;
        main_rom[  60]=60'h00007E200020010; main_rom[  61]=60'h00007E200040010; main_rom[  62]=60'h00007E200020010; main_rom[  63]=60'h00007E200040010;
        main_rom[  64]=60'h0002CAA22010A00; main_rom[  65]=60'h0002CAA22010A00; main_rom[  66]=60'h80207E200010A08; main_rom[  67]=60'h80207E200010A08;
        main_rom[  68]=60'h0002CAA22020A00; main_rom[  69]=60'h0002CAA22040A00; main_rom[  70]=60'h80207E200020A08; main_rom[  71]=60'h80207E200040A08;
        main_rom[  72]=60'h0002C6642010000; main_rom[  73]=60'h0002C6642010000; main_rom[  74]=60'h0002C66E6010000; main_rom[  75]=60'h0002C66E6010000;
        main_rom[  76]=60'h0002C6642020000; main_rom[  77]=60'h0002C6642040000; main_rom[  78]=60'h0002C66E6020000; main_rom[  79]=60'h0002C66E6040000;
        main_rom[  80]=60'h000280262010000; main_rom[  81]=60'h000280262010000; main_rom[  82]=60'h000280262010000; main_rom[  83]=60'h000280262010000;
        main_rom[  84]=60'h000280262020000; main_rom[  85]=60'h000280262040000; main_rom[  86]=60'h000280262020000; main_rom[  87]=60'h000280262040000;
        main_rom[  88]=60'h86007E200020000; main_rom[  89]=60'h86007E200040000; main_rom[  90]=60'h86007E200020000; main_rom[  91]=60'h86007E200040000;
        main_rom[  92]=60'h86407E200020000; main_rom[  93]=60'h86407E200040000; main_rom[  94]=60'h86407E200020000; main_rom[  95]=60'h86407E200040000;
        main_rom[  96]=60'h00034AA22010C00; main_rom[  97]=60'h00034AA22010C00; main_rom[  98]=60'h80207E200010C08; main_rom[  99]=60'h80207E200010C08;
        main_rom[ 100]=60'h00034AA22020C00; main_rom[ 101]=60'h00034AA22040C00; main_rom[ 102]=60'h80207E200020C08; main_rom[ 103]=60'h80207E200040C08;
        main_rom[ 104]=60'h000346642010000; main_rom[ 105]=60'h000346642010000; main_rom[ 106]=60'h0003466E6010000; main_rom[ 107]=60'h0003466E6010000;
        main_rom[ 108]=60'h000346642020000; main_rom[ 109]=60'h000346642040000; main_rom[ 110]=60'h0003466E6020000; main_rom[ 111]=60'h0003466E6040000;
        main_rom[ 112]=60'h000300262010000; main_rom[ 113]=60'h000300262010000; main_rom[ 114]=60'h000300262010000; main_rom[ 115]=60'h000300262010000;
        main_rom[ 116]=60'h000300262020000; main_rom[ 117]=60'h000300262040000; main_rom[ 118]=60'h000300262020000; main_rom[ 119]=60'h000300262040000;
        main_rom[ 120]=60'h86007E200020000; main_rom[ 121]=60'h86007E200040000; main_rom[ 122]=60'h86007E200020000; main_rom[ 123]=60'h86007E200040000;
        main_rom[ 124]=60'h86407E200020000; main_rom[ 125]=60'h86407E200040000; main_rom[ 126]=60'h86407E200020000; main_rom[ 127]=60'h86407E200040000;
        main_rom[ 128]=60'h0003CAA22010E00; main_rom[ 129]=60'h0003CAA22010E00; main_rom[ 130]=60'h80207E200010E08; main_rom[ 131]=60'h80207E200010E08;
        main_rom[ 132]=60'h0003CAA22020E00; main_rom[ 133]=60'h0003CAA22040E00; main_rom[ 134]=60'h80207E200020E08; main_rom[ 135]=60'h80207E200040E08;
        main_rom[ 136]=60'h0003C6642010000; main_rom[ 137]=60'h0003C6642010000; main_rom[ 138]=60'h0003C66E6010000; main_rom[ 139]=60'h0003C66E6010000;
        main_rom[ 140]=60'h0003C6642020000; main_rom[ 141]=60'h0003C6642040000; main_rom[ 142]=60'h0003C66E6020000; main_rom[ 143]=60'h0003C66E6040000;
        main_rom[ 144]=60'h000380262010000; main_rom[ 145]=60'h000380262010000; main_rom[ 146]=60'h000380262010000; main_rom[ 147]=60'h000380262010000;
        main_rom[ 148]=60'h000380262020000; main_rom[ 149]=60'h000380262040000; main_rom[ 150]=60'h000380262020000; main_rom[ 151]=60'h000380262040000;
        main_rom[ 152]=60'h00007E200020010; main_rom[ 153]=60'h00007E200040010; main_rom[ 154]=60'h00007E200020010; main_rom[ 155]=60'h00007E200040010;
        main_rom[ 156]=60'h001280202020000; main_rom[ 157]=60'h001280202040000; main_rom[ 158]=60'h001280202020000; main_rom[ 159]=60'h001280202040000;
        main_rom[ 160]=60'h00044AA22011000; main_rom[ 161]=60'h00044AA22011000; main_rom[ 162]=60'h80207E200011008; main_rom[ 163]=60'h80207E200011008;
        main_rom[ 164]=60'h00044AA22021000; main_rom[ 165]=60'h00044AA22041000; main_rom[ 166]=60'h80207E200021008; main_rom[ 167]=60'h80207E200041008;
        main_rom[ 168]=60'h000446642010000; main_rom[ 169]=60'h000446642010000; main_rom[ 170]=60'h0004466E6010000; main_rom[ 171]=60'h0004466E6010000;
        main_rom[ 172]=60'h000446642020000; main_rom[ 173]=60'h000446642040000; main_rom[ 174]=60'h0004466E6020000; main_rom[ 175]=60'h0004466E6040000;
        main_rom[ 176]=60'h000400262010000; main_rom[ 177]=60'h000400262010000; main_rom[ 178]=60'h000400262010000; main_rom[ 179]=60'h000400262010000;
        main_rom[ 180]=60'h000400262020000; main_rom[ 181]=60'h000400262040000; main_rom[ 182]=60'h000400262020000; main_rom[ 183]=60'h000400262040000;
        main_rom[ 184]=60'h00007E200020010; main_rom[ 185]=60'h00007E200040010; main_rom[ 186]=60'h00007E200020010; main_rom[ 187]=60'h00007E200040010;
        main_rom[ 188]=60'h001300202020000; main_rom[ 189]=60'h001300202040000; main_rom[ 190]=60'h001300202020000; main_rom[ 191]=60'h001300202040000;
        main_rom[ 192]=60'h0004CAA22011200; main_rom[ 193]=60'h0004CAA22011200; main_rom[ 194]=60'h80207E200011208; main_rom[ 195]=60'h80207E200011208;
        main_rom[ 196]=60'h0004CAA22021200; main_rom[ 197]=60'h0004CAA22041200; main_rom[ 198]=60'h80207E200021208; main_rom[ 199]=60'h80207E200041208;
        main_rom[ 200]=60'h0004C6642010000; main_rom[ 201]=60'h0004C6642010000; main_rom[ 202]=60'h0004C66E6010000; main_rom[ 203]=60'h0004C66E6010000;
        main_rom[ 204]=60'h0004C6642020000; main_rom[ 205]=60'h0004C6642040000; main_rom[ 206]=60'h0004C66E6020000; main_rom[ 207]=60'h0004C66E6040000;
        main_rom[ 208]=60'h000480262010000; main_rom[ 209]=60'h000480262010000; main_rom[ 210]=60'h000480262010000; main_rom[ 211]=60'h000480262010000;
        main_rom[ 212]=60'h000480262020000; main_rom[ 213]=60'h000480262040000; main_rom[ 214]=60'h000480262020000; main_rom[ 215]=60'h000480262040000;
        main_rom[ 216]=60'h00007E200020010; main_rom[ 217]=60'h00007E200040010; main_rom[ 218]=60'h00007E200020010; main_rom[ 219]=60'h00007E200040010;
        main_rom[ 220]=60'h001380202020000; main_rom[ 221]=60'h001380202040000; main_rom[ 222]=60'h001380202020000; main_rom[ 223]=60'h001380202040000;
        main_rom[ 224]=60'h00057EA22011400; main_rom[ 225]=60'h00057EA22011400; main_rom[ 226]=60'h00057FE26011400; main_rom[ 227]=60'h00057FE26011400;
        main_rom[ 228]=60'h00057EA22021400; main_rom[ 229]=60'h00057EA22041400; main_rom[ 230]=60'h00057FE26021400; main_rom[ 231]=60'h00057FE26041400;
        main_rom[ 232]=60'h00057E642010000; main_rom[ 233]=60'h00057E642010000; main_rom[ 234]=60'h00057E6E6010000; main_rom[ 235]=60'h00057E6E6010000;
        main_rom[ 236]=60'h00057E642020000; main_rom[ 237]=60'h00057E642040000; main_rom[ 238]=60'h00057E6E6020000; main_rom[ 239]=60'h00057E6E6040000;
        main_rom[ 240]=60'h00057C262010000; main_rom[ 241]=60'h00057C262010000; main_rom[ 242]=60'h00057C262010000; main_rom[ 243]=60'h00057C262010000;
        main_rom[ 244]=60'h00057C262020000; main_rom[ 245]=60'h00057C262040000; main_rom[ 246]=60'h00057C262020000; main_rom[ 247]=60'h00057C262040000;
        main_rom[ 248]=60'h00007E200020010; main_rom[ 249]=60'h00007E200040010; main_rom[ 250]=60'h00007E200020010; main_rom[ 251]=60'h00007E200040010;
        main_rom[ 252]=60'h001400202020000; main_rom[ 253]=60'h001400202040000; main_rom[ 254]=60'h001400202020000; main_rom[ 255]=60'h001400202040000;
        main_rom[ 256]=60'h000600202020000; main_rom[ 257]=60'h000600202040000; main_rom[ 258]=60'h000600202020000; main_rom[ 259]=60'h000600202040000;
        main_rom[ 260]=60'h000604602020000; main_rom[ 261]=60'h000604602040000; main_rom[ 262]=60'h000604602020000; main_rom[ 263]=60'h000604602040000;
        main_rom[ 264]=60'h000608A02020000; main_rom[ 265]=60'h000608A02040000; main_rom[ 266]=60'h000608A02020000; main_rom[ 267]=60'h000608A02040000;
        main_rom[ 268]=60'h00060CE02020000; main_rom[ 269]=60'h00060CE02040000; main_rom[ 270]=60'h00060CE02020000; main_rom[ 271]=60'h00060CE02040000;
        main_rom[ 272]=60'h000611202020000; main_rom[ 273]=60'h000611202040000; main_rom[ 274]=60'h000611202020000; main_rom[ 275]=60'h000611202040000;
        main_rom[ 276]=60'h000615602020000; main_rom[ 277]=60'h000615602040000; main_rom[ 278]=60'h000615602020000; main_rom[ 279]=60'h000615602040000;
        main_rom[ 280]=60'h000619A02020000; main_rom[ 281]=60'h000619A02040000; main_rom[ 282]=60'h000619A02020000; main_rom[ 283]=60'h000619A02040000;
        main_rom[ 284]=60'h00061DE02020000; main_rom[ 285]=60'h00061DE02040000; main_rom[ 286]=60'h00061DE02020000; main_rom[ 287]=60'h00061DE02040000;
        main_rom[ 288]=60'h000680202020000; main_rom[ 289]=60'h000680202040000; main_rom[ 290]=60'h000680202020000; main_rom[ 291]=60'h000680202040000;
        main_rom[ 292]=60'h000684602020000; main_rom[ 293]=60'h000684602040000; main_rom[ 294]=60'h000684602020000; main_rom[ 295]=60'h000684602040000;
        main_rom[ 296]=60'h000688A02020000; main_rom[ 297]=60'h000688A02040000; main_rom[ 298]=60'h000688A02020000; main_rom[ 299]=60'h000688A02040000;
        main_rom[ 300]=60'h00068CE02020000; main_rom[ 301]=60'h00068CE02040000; main_rom[ 302]=60'h00068CE02020000; main_rom[ 303]=60'h00068CE02040000;
        main_rom[ 304]=60'h000691202020000; main_rom[ 305]=60'h000691202040000; main_rom[ 306]=60'h000691202020000; main_rom[ 307]=60'h000691202040000;
        main_rom[ 308]=60'h000695602020000; main_rom[ 309]=60'h000695602040000; main_rom[ 310]=60'h000695602020000; main_rom[ 311]=60'h000695602040000;
        main_rom[ 312]=60'h000699A02020000; main_rom[ 313]=60'h000699A02040000; main_rom[ 314]=60'h000699A02020000; main_rom[ 315]=60'h000699A02040000;
        main_rom[ 316]=60'h00069DE02020000; main_rom[ 317]=60'h00069DE02040000; main_rom[ 318]=60'h00069DE02020000; main_rom[ 319]=60'h00069DE02040000;
        main_rom[ 320]=60'h00017E0181A0000; main_rom[ 321]=60'h00017E0181C0000; main_rom[ 322]=60'h00017E0181A0000; main_rom[ 323]=60'h00017E0181C0000;
        main_rom[ 324]=60'h00017E0381A0000; main_rom[ 325]=60'h00017E0381C0000; main_rom[ 326]=60'h00017E0381A0000; main_rom[ 327]=60'h00017E0381C0000;
        main_rom[ 328]=60'h00017E0581A0000; main_rom[ 329]=60'h00017E0581C0000; main_rom[ 330]=60'h00017E0581A0000; main_rom[ 331]=60'h00017E0581C0000;
        main_rom[ 332]=60'h00017E0781A0000; main_rom[ 333]=60'h00017E0781C0000; main_rom[ 334]=60'h00017E0781A0000; main_rom[ 335]=60'h00017E0781C0000;
        main_rom[ 336]=60'h00017E0981A0000; main_rom[ 337]=60'h00017E0981C0000; main_rom[ 338]=60'h00017E0981A0000; main_rom[ 339]=60'h00017E0981C0000;
        main_rom[ 340]=60'h00017E0B81A0000; main_rom[ 341]=60'h00017E0B81C0000; main_rom[ 342]=60'h00017E0B81A0000; main_rom[ 343]=60'h00017E0B81C0000;
        main_rom[ 344]=60'h00017E0D81A0000; main_rom[ 345]=60'h00017E0D81C0000; main_rom[ 346]=60'h00017E0D81A0000; main_rom[ 347]=60'h00017E0D81C0000;
        main_rom[ 348]=60'h00017E0F81A0000; main_rom[ 349]=60'h00017E0F81C0000; main_rom[ 350]=60'h00017E0F81A0000; main_rom[ 351]=60'h00017E0F81C0000;
        main_rom[ 352]=60'h0001022F4220000; main_rom[ 353]=60'h0001022F4240000; main_rom[ 354]=60'h0001022F4220000; main_rom[ 355]=60'h0001022F4240000;
        main_rom[ 356]=60'h0001062F4220000; main_rom[ 357]=60'h0001062F4240000; main_rom[ 358]=60'h0001062F4220000; main_rom[ 359]=60'h0001062F4240000;
        main_rom[ 360]=60'h00010A2F4220000; main_rom[ 361]=60'h00010A2F4240000; main_rom[ 362]=60'h00010A2F4220000; main_rom[ 363]=60'h00010A2F4240000;
        main_rom[ 364]=60'h00010E2F4220000; main_rom[ 365]=60'h00010E2F4240000; main_rom[ 366]=60'h00010E2F4220000; main_rom[ 367]=60'h00010E2F4240000;
        main_rom[ 368]=60'h0001122F4220000; main_rom[ 369]=60'h0001122F4240000; main_rom[ 370]=60'h0001122F4220000; main_rom[ 371]=60'h0001122F4240000;
        main_rom[ 372]=60'h0001162F4220000; main_rom[ 373]=60'h0001162F4240000; main_rom[ 374]=60'h0001162F4220000; main_rom[ 375]=60'h0001162F4240000;
        main_rom[ 376]=60'h00011A2F4220000; main_rom[ 377]=60'h00011A2F4240000; main_rom[ 378]=60'h00011A2F4220000; main_rom[ 379]=60'h00011A2F4240000;
        main_rom[ 380]=60'h00011E2F4220000; main_rom[ 381]=60'h00011E2F4240000; main_rom[ 382]=60'h00011E2F4220000; main_rom[ 383]=60'h00011E2F4240000;
        main_rom[ 384]=60'h89C07E200020000; main_rom[ 385]=60'h89C07E200040000; main_rom[ 386]=60'h89C07E200020000; main_rom[ 387]=60'h89C07E200040000;
        main_rom[ 388]=60'h8AE07E200020000; main_rom[ 389]=60'h8AE07E200040000; main_rom[ 390]=60'h8AE07E200020000; main_rom[ 391]=60'h8AE07E200040000;
        main_rom[ 392]=60'h00007E200020010; main_rom[ 393]=60'h00007E200040010; main_rom[ 394]=60'h96A07E200020000; main_rom[ 395]=60'h96A07E200040000;
        main_rom[ 396]=60'h9B407E200020000; main_rom[ 397]=60'h9B407E200020000; main_rom[ 398]=60'h9B407E200020000; main_rom[ 399]=60'h9B407E200020000;
        main_rom[ 400]=60'h00007E200020010; main_rom[ 401]=60'h00007E200040010; main_rom[ 402]=60'h00007E200020010; main_rom[ 403]=60'h00007E200040010;
        main_rom[ 404]=60'h00007E200020010; main_rom[ 405]=60'h00007E200040010; main_rom[ 406]=60'h00007E200020010; main_rom[ 407]=60'h00007E200040010;
        main_rom[ 408]=60'h00007E200020010; main_rom[ 409]=60'h00007E200040010; main_rom[ 410]=60'h00007E200020010; main_rom[ 411]=60'h00007E200040010;
        main_rom[ 412]=60'h00007E200020010; main_rom[ 413]=60'h00007E200040010; main_rom[ 414]=60'h00007E200020010; main_rom[ 415]=60'h00007E200040010;
        main_rom[ 416]=60'h00017E2781A0000; main_rom[ 417]=60'h00017E2781C0000; main_rom[ 418]=60'h00017E2781A0000; main_rom[ 419]=60'h00017E2781C0000;
        main_rom[ 420]=60'h84E07E200020000; main_rom[ 421]=60'h84E07E200040000; main_rom[ 422]=60'h84E07E200020000; main_rom[ 423]=60'h84E07E200040000;
        main_rom[ 424]=60'h00017E2781A0000; main_rom[ 425]=60'h00017E2781C0000; main_rom[ 426]=60'h00017E2781A0000; main_rom[ 427]=60'h00017E2781C0000;
        main_rom[ 428]=60'h84E07E200020000; main_rom[ 429]=60'h84E07E200040000; main_rom[ 430]=60'h84E07E200020000; main_rom[ 431]=60'h84E07E200040000;
        main_rom[ 432]=60'h93C07E200010000; main_rom[ 433]=60'h93C07E200010000; main_rom[ 434]=60'h93C07E200010000; main_rom[ 435]=60'h93C07E200010000;
        main_rom[ 436]=60'h93C07E200020000; main_rom[ 437]=60'h93C07E200040000; main_rom[ 438]=60'h93C07E200020000; main_rom[ 439]=60'h93C07E200040000;
        main_rom[ 440]=60'h95207E200010000; main_rom[ 441]=60'h95207E200010000; main_rom[ 442]=60'h95207E200010000; main_rom[ 443]=60'h95207E200010000;
        main_rom[ 444]=60'h95207E200020000; main_rom[ 445]=60'h95207E200040000; main_rom[ 446]=60'h95207E200020000; main_rom[ 447]=60'h95207E200040000;
        main_rom[ 448]=60'h0001FF661420000; main_rom[ 449]=60'h0001FF661440000; main_rom[ 450]=60'h0001FF661420000; main_rom[ 451]=60'h0001FF661440000;
        main_rom[ 452]=60'h0001FF661420020; main_rom[ 453]=60'h0001FF661440020; main_rom[ 454]=60'h0001FF661420020; main_rom[ 455]=60'h0001FF661440020;
        main_rom[ 456]=60'h0001FF661420040; main_rom[ 457]=60'h0001FF661440040; main_rom[ 458]=60'h0001FF661420040; main_rom[ 459]=60'h0001FF661440040;
        main_rom[ 460]=60'h0001FF661420060; main_rom[ 461]=60'h0001FF661440060; main_rom[ 462]=60'h0001FF661420060; main_rom[ 463]=60'h0001FF661440060;
        main_rom[ 464]=60'h0001FF661420080; main_rom[ 465]=60'h0001FF661440080; main_rom[ 466]=60'h0001FF661420080; main_rom[ 467]=60'h0001FF661440080;
        main_rom[ 468]=60'h0001FF6614200A0; main_rom[ 469]=60'h0001FF6614400A0; main_rom[ 470]=60'h0001FF6614200A0; main_rom[ 471]=60'h0001FF6614400A0;
        main_rom[ 472]=60'h0001FF6614200C0; main_rom[ 473]=60'h0001FF6614400C0; main_rom[ 474]=60'h0001FF6614200C0; main_rom[ 475]=60'h0001FF6614400C0;
        main_rom[ 476]=60'h0001FF6614200E0; main_rom[ 477]=60'h0001FF6614400E0; main_rom[ 478]=60'h0001FF6614200E0; main_rom[ 479]=60'h0001FF6614400E0;
        main_rom[ 480]=60'h0001FF661420100; main_rom[ 481]=60'h0001FF661440100; main_rom[ 482]=60'h0001FF661420100; main_rom[ 483]=60'h0001FF661440100;
        main_rom[ 484]=60'h0001FF661420120; main_rom[ 485]=60'h0001FF661440120; main_rom[ 486]=60'h0001FF661420120; main_rom[ 487]=60'h0001FF661440120;
        main_rom[ 488]=60'h0001FF661420140; main_rom[ 489]=60'h0001FF661440140; main_rom[ 490]=60'h0001FF661420140; main_rom[ 491]=60'h0001FF661440140;
        main_rom[ 492]=60'h0001FF661420160; main_rom[ 493]=60'h0001FF661440160; main_rom[ 494]=60'h0001FF661420160; main_rom[ 495]=60'h0001FF661440160;
        main_rom[ 496]=60'h0001FF661420180; main_rom[ 497]=60'h0001FF661440180; main_rom[ 498]=60'h0001FF661420180; main_rom[ 499]=60'h0001FF661440180;
        main_rom[ 500]=60'h0001FF6614201A0; main_rom[ 501]=60'h0001FF6614401A0; main_rom[ 502]=60'h0001FF6614201A0; main_rom[ 503]=60'h0001FF6614401A0;
        main_rom[ 504]=60'h0001FF6614201C0; main_rom[ 505]=60'h0001FF6614401C0; main_rom[ 506]=60'h0001FF6614201C0; main_rom[ 507]=60'h0001FF6614401C0;
        main_rom[ 508]=60'h0001FF6614201E0; main_rom[ 509]=60'h0001FF6614401E0; main_rom[ 510]=60'h0001FF6614201E0; main_rom[ 511]=60'h0001FF6614401E0;
        main_rom[ 512]=60'h0001CAA62010600; main_rom[ 513]=60'h0001CAA62010600; main_rom[ 514]=60'h80207E200010608; main_rom[ 515]=60'h80207E200010608;
        main_rom[ 516]=60'h0001CAA62020600; main_rom[ 517]=60'h0001CAA62040600; main_rom[ 518]=60'h80207E200020608; main_rom[ 519]=60'h80207E200040608;
        main_rom[ 520]=60'h0001CAA62010600; main_rom[ 521]=60'h0001CAA62010600; main_rom[ 522]=60'h80207E200010608; main_rom[ 523]=60'h80207E200010608;
        main_rom[ 524]=60'h0001CAA62020600; main_rom[ 525]=60'h0001CAA62040600; main_rom[ 526]=60'h80207E200020608; main_rom[ 527]=60'h80207E200040608;
        main_rom[ 528]=60'h0005FEA22010000; main_rom[ 529]=60'h0005FEA22010000; main_rom[ 530]=60'h0005FFE26010000; main_rom[ 531]=60'h0005FFE26010000;
        main_rom[ 532]=60'h0005FEA22020000; main_rom[ 533]=60'h0005FEA22040000; main_rom[ 534]=60'h0005FFE26020000; main_rom[ 535]=60'h0005FFE26040000;
        main_rom[ 536]=60'h81407E200010000; main_rom[ 537]=60'h81407E200010000; main_rom[ 538]=60'h80E07E200010008; main_rom[ 539]=60'h80E07E200010008;
        main_rom[ 540]=60'h81407E200020000; main_rom[ 541]=60'h81407E200040000; main_rom[ 542]=60'h80E07E200020008; main_rom[ 543]=60'h80E07E200040008;
        main_rom[ 544]=60'h00014A220010000; main_rom[ 545]=60'h00014A220010000; main_rom[ 546]=60'h00017E228010000; main_rom[ 547]=60'h00017E228010000;
        main_rom[ 548]=60'h00014A220020000; main_rom[ 549]=60'h00014A220040000; main_rom[ 550]=60'h00017E228020000; main_rom[ 551]=60'h00017E228040000;
        main_rom[ 552]=60'h000146240010000; main_rom[ 553]=60'h000146240010000; main_rom[ 554]=60'h0001462E4010000; main_rom[ 555]=60'h0001462E4010000;
        main_rom[ 556]=60'h000146240020000; main_rom[ 557]=60'h000146240040000; main_rom[ 558]=60'h0001462E4020000; main_rom[ 559]=60'h0001462E4040000;
        main_rom[ 560]=60'h00014A340020000; main_rom[ 561]=60'h00014A340040000; main_rom[ 562]=60'h00017E348020000; main_rom[ 563]=60'h00017E348020000;
        main_rom[ 564]=60'h00007E200020010; main_rom[ 565]=60'h00007E200040010; main_rom[ 566]=60'h0000C7A00020000; main_rom[ 567]=60'h0000C7A00040000;
        main_rom[ 568]=60'h86807E200020000; main_rom[ 569]=60'h86807E200020000; main_rom[ 570]=60'h86807E200020000; main_rom[ 571]=60'h86807E200020000;
        main_rom[ 572]=60'h00014A2F4220000; main_rom[ 573]=60'h00014A2F4240000; main_rom[ 574]=60'h85C07E200020000; main_rom[ 575]=60'h85C07E200040000;
        main_rom[ 576]=60'h00007E200020000; main_rom[ 577]=60'h00007E200040000; main_rom[ 578]=60'h00007E200020000; main_rom[ 579]=60'h00007E200040000;
        main_rom[ 580]=60'h81407E200020000; main_rom[ 581]=60'h81407E200040000; main_rom[ 582]=60'h81407E200020000; main_rom[ 583]=60'h81407E200040000;
        main_rom[ 584]=60'h81407E200020000; main_rom[ 585]=60'h81407E200040000; main_rom[ 586]=60'h81407E200020000; main_rom[ 587]=60'h81407E200040000;
        main_rom[ 588]=60'h81407E200020000; main_rom[ 589]=60'h81407E200040000; main_rom[ 590]=60'h81407E200020000; main_rom[ 591]=60'h81407E200040000;
        main_rom[ 592]=60'h81407E200020000; main_rom[ 593]=60'h81407E200040000; main_rom[ 594]=60'h81407E200020000; main_rom[ 595]=60'h81407E200040000;
        main_rom[ 596]=60'h81407E200020000; main_rom[ 597]=60'h81407E200040000; main_rom[ 598]=60'h81407E200020000; main_rom[ 599]=60'h81407E200040000;
        main_rom[ 600]=60'h81407E200020000; main_rom[ 601]=60'h81407E200040000; main_rom[ 602]=60'h81407E200020000; main_rom[ 603]=60'h81407E200040000;
        main_rom[ 604]=60'h81407E200020000; main_rom[ 605]=60'h81407E200040000; main_rom[ 606]=60'h81407E200020000; main_rom[ 607]=60'h81407E200040000;
        main_rom[ 608]=60'h001102000020000; main_rom[ 609]=60'h001182000040000; main_rom[ 610]=60'h001102000020000; main_rom[ 611]=60'h001182000040000;
        main_rom[ 612]=60'h01EB08300020000; main_rom[ 613]=60'h03EB08300040000; main_rom[ 614]=60'h01EB08300020000; main_rom[ 615]=60'h03EB08300040000;
        main_rom[ 616]=60'hA0607E200020000; main_rom[ 617]=60'hA0607E200040000; main_rom[ 618]=60'hA0607E200020000; main_rom[ 619]=60'hA0607E200040000;
        main_rom[ 620]=60'hE4807E2000200A5; main_rom[ 621]=60'hE4807E2000400A5; main_rom[ 622]=60'hE4807E2000200A5; main_rom[ 623]=60'hE4807E2000400A5;
        main_rom[ 624]=60'h97207E200020000; main_rom[ 625]=60'h97207E200040000; main_rom[ 626]=60'h97207E200020000; main_rom[ 627]=60'h97207E200040000;
        main_rom[ 628]=60'h97607E200020000; main_rom[ 629]=60'h97607E200040000; main_rom[ 630]=60'h97607E200020000; main_rom[ 631]=60'h97607E200040000;
        main_rom[ 632]=60'h00F6FC200020000; main_rom[ 633]=60'h00F6FC200040000; main_rom[ 634]=60'h00F6FC200020000; main_rom[ 635]=60'h00F6FC200040000;
        main_rom[ 636]=60'h011680200020000; main_rom[ 637]=60'h011680200040000; main_rom[ 638]=60'h011680200020000; main_rom[ 639]=60'h011680200040000;
        main_rom[ 640]=60'h0001022E4010000; main_rom[ 641]=60'h0001022E4010000; main_rom[ 642]=60'h0001022E4010000; main_rom[ 643]=60'h0001022E4010000;
        main_rom[ 644]=60'h0001022E4020000; main_rom[ 645]=60'h0001022E4040000; main_rom[ 646]=60'h0001022E4020000; main_rom[ 647]=60'h0001022E4040000;
        main_rom[ 648]=60'h00017E008010000; main_rom[ 649]=60'h00017E008010000; main_rom[ 650]=60'h00017E008010000; main_rom[ 651]=60'h00017E008010000;
        main_rom[ 652]=60'h00017E008020000; main_rom[ 653]=60'h00017E008040000; main_rom[ 654]=60'h00017E008020000; main_rom[ 655]=60'h00017E008040000;
        main_rom[ 656]=60'h8F407E200010000; main_rom[ 657]=60'h8F407E200010000; main_rom[ 658]=60'h8F407E200010000; main_rom[ 659]=60'h8F407E200010000;
        main_rom[ 660]=60'h8F407E200020000; main_rom[ 661]=60'h8F407E200040000; main_rom[ 662]=60'h8F407E200020000; main_rom[ 663]=60'h8F407E200040000;
        main_rom[ 664]=60'h90E07E200010000; main_rom[ 665]=60'h90E07E200010000; main_rom[ 666]=60'h90E07E200010000; main_rom[ 667]=60'h90E07E200010000;
        main_rom[ 668]=60'h90E07E200020000; main_rom[ 669]=60'h90E07E200040000; main_rom[ 670]=60'h90E07E200020000; main_rom[ 671]=60'h90E07E200040000;
        main_rom[ 672]=60'h0005FC262010000; main_rom[ 673]=60'h0005FC262010000; main_rom[ 674]=60'h0005FC262010000; main_rom[ 675]=60'h0005FC262010000;
        main_rom[ 676]=60'h0005FC262020000; main_rom[ 677]=60'h0005FC262040000; main_rom[ 678]=60'h0005FC262020000; main_rom[ 679]=60'h0005FC262040000;
        main_rom[ 680]=60'h8FE07E200010000; main_rom[ 681]=60'h8FE07E200010000; main_rom[ 682]=60'h8FE07E200010000; main_rom[ 683]=60'h8FE07E200010000;
        main_rom[ 684]=60'h8FE07E200020000; main_rom[ 685]=60'h8FE07E200040000; main_rom[ 686]=60'h8FE07E200020000; main_rom[ 687]=60'h8FE07E200040000;
        main_rom[ 688]=60'h90607E200010000; main_rom[ 689]=60'h90607E200010000; main_rom[ 690]=60'h90607E200010000; main_rom[ 691]=60'h90607E200010000;
        main_rom[ 692]=60'h90607E200020000; main_rom[ 693]=60'h90607E200040000; main_rom[ 694]=60'h90607E200020000; main_rom[ 695]=60'h90607E200040000;
        main_rom[ 696]=60'h91A07E200010000; main_rom[ 697]=60'h91A07E200010000; main_rom[ 698]=60'h91A07E200010000; main_rom[ 699]=60'h91A07E200010000;
        main_rom[ 700]=60'h91A07E200020000; main_rom[ 701]=60'h91A07E200040000; main_rom[ 702]=60'h91A07E200020000; main_rom[ 703]=60'h91A07E200040000;
        main_rom[ 704]=60'h000102260010000; main_rom[ 705]=60'h000102260010000; main_rom[ 706]=60'h000102260010000; main_rom[ 707]=60'h000102260010000;
        main_rom[ 708]=60'h000106260010000; main_rom[ 709]=60'h000106260010000; main_rom[ 710]=60'h000106260010000; main_rom[ 711]=60'h000106260010000;
        main_rom[ 712]=60'h00010A260010000; main_rom[ 713]=60'h00010A260010000; main_rom[ 714]=60'h00010A260010000; main_rom[ 715]=60'h00010A260010000;
        main_rom[ 716]=60'h00010E260010000; main_rom[ 717]=60'h00010E260010000; main_rom[ 718]=60'h00010E260010000; main_rom[ 719]=60'h00010E260010000;
        main_rom[ 720]=60'h040102260010000; main_rom[ 721]=60'h040102260010000; main_rom[ 722]=60'h040102260010000; main_rom[ 723]=60'h040102260010000;
        main_rom[ 724]=60'h040106260010000; main_rom[ 725]=60'h040106260010000; main_rom[ 726]=60'h040106260010000; main_rom[ 727]=60'h040106260010000;
        main_rom[ 728]=60'h04010A260010000; main_rom[ 729]=60'h04010A260010000; main_rom[ 730]=60'h04010A260010000; main_rom[ 731]=60'h04010A260010000;
        main_rom[ 732]=60'h04010E260010000; main_rom[ 733]=60'h04010E260010000; main_rom[ 734]=60'h04010E260010000; main_rom[ 735]=60'h04010E260010000;
        main_rom[ 736]=60'h000102260020000; main_rom[ 737]=60'h000102260040000; main_rom[ 738]=60'h000102260020000; main_rom[ 739]=60'h000102260040000;
        main_rom[ 740]=60'h000106260020000; main_rom[ 741]=60'h000106260040000; main_rom[ 742]=60'h000106260020000; main_rom[ 743]=60'h000106260040000;
        main_rom[ 744]=60'h00010A260020000; main_rom[ 745]=60'h00010A260040000; main_rom[ 746]=60'h00010A260020000; main_rom[ 747]=60'h00010A260040000;
        main_rom[ 748]=60'h00010E260020000; main_rom[ 749]=60'h00010E260040000; main_rom[ 750]=60'h00010E260020000; main_rom[ 751]=60'h00010E260040000;
        main_rom[ 752]=60'h000112260020000; main_rom[ 753]=60'h000112260040000; main_rom[ 754]=60'h000112260020000; main_rom[ 755]=60'h000112260040000;
        main_rom[ 756]=60'h000116260020000; main_rom[ 757]=60'h000116260040000; main_rom[ 758]=60'h000116260020000; main_rom[ 759]=60'h000116260040000;
        main_rom[ 760]=60'h00011A260020000; main_rom[ 761]=60'h00011A260040000; main_rom[ 762]=60'h00011A260020000; main_rom[ 763]=60'h00011A260040000;
        main_rom[ 764]=60'h00011E260020000; main_rom[ 765]=60'h00011E260040000; main_rom[ 766]=60'h00011E260020000; main_rom[ 767]=60'h00011E260040000;
        main_rom[ 768]=60'h00284AA62012000; main_rom[ 769]=60'h00284AA62012000; main_rom[ 770]=60'h80807E200012000; main_rom[ 771]=60'h80807E200012000;
        main_rom[ 772]=60'h00284AA62022000; main_rom[ 773]=60'h00284AA62042000; main_rom[ 774]=60'h80807E200022000; main_rom[ 775]=60'h80807E200042000;
        main_rom[ 776]=60'h04017E2F5E20000; main_rom[ 777]=60'h04017E2F5E40000; main_rom[ 778]=60'h04017E2F5E20000; main_rom[ 779]=60'h04017E2F5E40000;
        main_rom[ 780]=60'h00017E2F5E20000; main_rom[ 781]=60'h00017E2F5E40000; main_rom[ 782]=60'h00017E2F5E20000; main_rom[ 783]=60'h00017E2F5E40000;
        main_rom[ 784]=60'h00007E200020010; main_rom[ 785]=60'h00007E200040010; main_rom[ 786]=60'h87E07E200020000; main_rom[ 787]=60'h87E07E200040000;
        main_rom[ 788]=60'h00007E200020010; main_rom[ 789]=60'h00007E200040010; main_rom[ 790]=60'h87E07E200020000; main_rom[ 791]=60'h87E07E200040000;
        main_rom[ 792]=60'h00014A260010000; main_rom[ 793]=60'h00014A260010000; main_rom[ 794]=60'h00017E268010000; main_rom[ 795]=60'h00017E268010000;
        main_rom[ 796]=60'h00014A260020000; main_rom[ 797]=60'h00014A260040000; main_rom[ 798]=60'h00017E268020000; main_rom[ 799]=60'h00017E268040000;
        main_rom[ 800]=60'h8BE07E200020000; main_rom[ 801]=60'h8BE07E200040000; main_rom[ 802]=60'h8BE07E200020000; main_rom[ 803]=60'h8BE07E200040000;
        main_rom[ 804]=60'h8DC07E200020000; main_rom[ 805]=60'h8DC07E200040000; main_rom[ 806]=60'h8DC07E200020000; main_rom[ 807]=60'h8DC07E200040000;
        main_rom[ 808]=60'hA8C07E200020000; main_rom[ 809]=60'hA8C07E200040000; main_rom[ 810]=60'hA8C07E200020000; main_rom[ 811]=60'hA8C07E200040000;
        main_rom[ 812]=60'hA8C07E200020000; main_rom[ 813]=60'hA8C07E200040000; main_rom[ 814]=60'hA8C07E200020000; main_rom[ 815]=60'hA8C07E200040000;
        main_rom[ 816]=60'hAC007E200020000; main_rom[ 817]=60'hAC007E200040000; main_rom[ 818]=60'hAC007E200020000; main_rom[ 819]=60'hAC007E200040000;
        main_rom[ 820]=60'hAC007E200020000; main_rom[ 821]=60'hAC007E200040000; main_rom[ 822]=60'hAC007E200020000; main_rom[ 823]=60'hAC007E200040000;
        main_rom[ 824]=60'hAC007E200020000; main_rom[ 825]=60'hAC007E200040000; main_rom[ 826]=60'hAC007E200020000; main_rom[ 827]=60'hAC007E200040000;
        main_rom[ 828]=60'hB8C07E200020000; main_rom[ 829]=60'hB8C07E200040000; main_rom[ 830]=60'hB8C07E200020000; main_rom[ 831]=60'hB8C07E200040000;
        main_rom[ 832]=60'h00284AB02012000; main_rom[ 833]=60'h00284AB02012000; main_rom[ 834]=60'h80807E200012000; main_rom[ 835]=60'h80807E200012000;
        main_rom[ 836]=60'h00284AB02022000; main_rom[ 837]=60'h00284AB02042000; main_rom[ 838]=60'h80807E200022000; main_rom[ 839]=60'h80807E200042000;
        main_rom[ 840]=60'h00284A822012000; main_rom[ 841]=60'h00284A822012000; main_rom[ 842]=60'h80807E200012000; main_rom[ 843]=60'h80807E200012000;
        main_rom[ 844]=60'h00284A822022000; main_rom[ 845]=60'h00284A822042000; main_rom[ 846]=60'h80807E200022000; main_rom[ 847]=60'h80807E200042000;
        main_rom[ 848]=60'h001F00262020000; main_rom[ 849]=60'h001F00262040000; main_rom[ 850]=60'h001F00262020000; main_rom[ 851]=60'h001F00262040000;
        main_rom[ 852]=60'h001F80262020000; main_rom[ 853]=60'h001F80262040000; main_rom[ 854]=60'h001F80262020000; main_rom[ 855]=60'h001F80262040000;
        main_rom[ 856]=60'h000302200000000; main_rom[ 857]=60'h000302200000000; main_rom[ 858]=60'h000302200000000; main_rom[ 859]=60'h000302200000000;
        main_rom[ 860]=60'h96607E200010000; main_rom[ 861]=60'h96607E200010000; main_rom[ 862]=60'h96607E200010000; main_rom[ 863]=60'h96607E200010000;
        main_rom[ 864]=60'hE4807E2000200A4; main_rom[ 865]=60'hE4807E2000400A4; main_rom[ 866]=60'hE4807E2000200A4; main_rom[ 867]=60'hE4807E2000400A4;
        main_rom[ 868]=60'hE4807E2000200A4; main_rom[ 869]=60'hE4807E2000400A4; main_rom[ 870]=60'hE4807E2000200A4; main_rom[ 871]=60'hE4807E2000400A4;
        main_rom[ 872]=60'hE4807E2000200A4; main_rom[ 873]=60'hE4807E2000400A4; main_rom[ 874]=60'hE4807E2000200A4; main_rom[ 875]=60'hE4807E2000400A4;
        main_rom[ 876]=60'hE4807E2000200A4; main_rom[ 877]=60'hE4807E2000400A4; main_rom[ 878]=60'hE4807E2000200A4; main_rom[ 879]=60'hE4807E2000400A4;
        main_rom[ 880]=60'hE4807E2000200C4; main_rom[ 881]=60'hE4807E2000400C4; main_rom[ 882]=60'hE4807E2000200C4; main_rom[ 883]=60'hE4807E2000400C4;
        main_rom[ 884]=60'hE4807E2000200C4; main_rom[ 885]=60'hE4807E2000400C4; main_rom[ 886]=60'hE4807E2000200C4; main_rom[ 887]=60'hE4807E2000400C4;
        main_rom[ 888]=60'hE4807E200020084; main_rom[ 889]=60'hE4807E200040084; main_rom[ 890]=60'hE4807E200020084; main_rom[ 891]=60'hE4807E200040084;
        main_rom[ 892]=60'hE4807E200020084; main_rom[ 893]=60'hE4807E200040084; main_rom[ 894]=60'hE4807E200020084; main_rom[ 895]=60'hE4807E200040084;
        main_rom[ 896]=60'h8E007E200020000; main_rom[ 897]=60'h8E007E200040000; main_rom[ 898]=60'h8E007E200020000; main_rom[ 899]=60'h8E007E200040000;
        main_rom[ 900]=60'h8E007E200020000; main_rom[ 901]=60'h8E007E200040000; main_rom[ 902]=60'h8E007E200020000; main_rom[ 903]=60'h8E007E200040000;
        main_rom[ 904]=60'h8E007E200020000; main_rom[ 905]=60'h8E007E200040000; main_rom[ 906]=60'h8E007E200020000; main_rom[ 907]=60'h8E007E200040000;
        main_rom[ 908]=60'h8E607E200020000; main_rom[ 909]=60'h8E607E200040000; main_rom[ 910]=60'h8E607E200020000; main_rom[ 911]=60'h8E607E200040000;
        main_rom[ 912]=60'h92407E200010000; main_rom[ 913]=60'h92407E200010000; main_rom[ 914]=60'h92407E200010000; main_rom[ 915]=60'h92407E200010000;
        main_rom[ 916]=60'h92407E200020000; main_rom[ 917]=60'h92407E200040000; main_rom[ 918]=60'h92407E200020000; main_rom[ 919]=60'h92407E200040000;
        main_rom[ 920]=60'h93007E200010000; main_rom[ 921]=60'h93007E200010000; main_rom[ 922]=60'h93007E200010000; main_rom[ 923]=60'h93007E200010000;
        main_rom[ 924]=60'h93007E200020000; main_rom[ 925]=60'h93007E200040000; main_rom[ 926]=60'h93007E200020000; main_rom[ 927]=60'h93007E200040000;
        main_rom[ 928]=60'h0001FF6799A0000; main_rom[ 929]=60'h0001FF6799C0000; main_rom[ 930]=60'h0001FF6799A0000; main_rom[ 931]=60'h0001FF6799C0000;
        main_rom[ 932]=60'h0001FF661020000; main_rom[ 933]=60'h0001FF661040000; main_rom[ 934]=60'h0001FF661020000; main_rom[ 935]=60'h0001FF661040000;
        main_rom[ 936]=60'h9BA07E200020000; main_rom[ 937]=60'h9BA07E200040000; main_rom[ 938]=60'h9BA07E200020000; main_rom[ 939]=60'h9BA07E200040000;
        main_rom[ 940]=60'h0001FF661020000; main_rom[ 941]=60'h0001FF661040000; main_rom[ 942]=60'h0001FF661020000; main_rom[ 943]=60'h0001FF661040000;
        main_rom[ 944]=60'h92407E200010000; main_rom[ 945]=60'h92407E200010000; main_rom[ 946]=60'h92407E200010000; main_rom[ 947]=60'h92407E200010000;
        main_rom[ 948]=60'h92407E200020000; main_rom[ 949]=60'h92407E200040000; main_rom[ 950]=60'h92407E200020000; main_rom[ 951]=60'h92407E200040000;
        main_rom[ 952]=60'h93007E200010000; main_rom[ 953]=60'h93007E200010000; main_rom[ 954]=60'h93007E200010000; main_rom[ 955]=60'h93007E200010000;
        main_rom[ 956]=60'h93007E200020000; main_rom[ 957]=60'h93007E200040000; main_rom[ 958]=60'h93007E200020000; main_rom[ 959]=60'h93007E200040000;
        main_rom[ 960]=60'h00007E200020010; main_rom[ 961]=60'h00007E200040010; main_rom[ 962]=60'h00007E200020010; main_rom[ 963]=60'h00007E200040010;
        main_rom[ 964]=60'h00007E200020010; main_rom[ 965]=60'h00007E200040010; main_rom[ 966]=60'h00007E200020010; main_rom[ 967]=60'h00007E200040010;
        main_rom[ 968]=60'h00007E200020010; main_rom[ 969]=60'h00007E200040010; main_rom[ 970]=60'h00007E200020010; main_rom[ 971]=60'h00007E200040010;
        main_rom[ 972]=60'h00007E200020010; main_rom[ 973]=60'h00007E200040010; main_rom[ 974]=60'h00007E200020010; main_rom[ 975]=60'h00007E200040010;
        main_rom[ 976]=60'h007BFE200020000; main_rom[ 977]=60'h007BFE200040000; main_rom[ 978]=60'h007BFE200020000; main_rom[ 979]=60'h007BFE200040000;
        main_rom[ 980]=60'h0056FE200020000; main_rom[ 981]=60'h0056FE200040000; main_rom[ 982]=60'h0056FE200020000; main_rom[ 983]=60'h0056FE200040000;
        main_rom[ 984]=60'h0005FEA62010000; main_rom[ 985]=60'h0005FEA62010000; main_rom[ 986]=60'h0005FFE66010000; main_rom[ 987]=60'h0005FFE66010000;
        main_rom[ 988]=60'h0005FEA62020000; main_rom[ 989]=60'h0005FEA62040000; main_rom[ 990]=60'h0005FFE66020000; main_rom[ 991]=60'h0005FFE66040000;
        main_rom[ 992]=60'h0016FE200020000; main_rom[ 993]=60'h0016FE200040000; main_rom[ 994]=60'h0016FE200020000; main_rom[ 995]=60'h0016FE200040000;
        main_rom[ 996]=60'h0036FE200020000; main_rom[ 997]=60'h0036FE200040000; main_rom[ 998]=60'h0036FE200020000; main_rom[ 999]=60'h0036FE200040000;
        main_rom[1000]=60'h00B6FE200020000; main_rom[1001]=60'h00B6FE200040000; main_rom[1002]=60'h00B6FE200020000; main_rom[1003]=60'h00B6FE200040000;
        main_rom[1004]=60'h00D6FE200020000; main_rom[1005]=60'h00D6FE200040000; main_rom[1006]=60'h00D6FE200020000; main_rom[1007]=60'h00D6FE200040000;
        main_rom[1008]=60'h0076FE200020000; main_rom[1009]=60'h0076FE200040000; main_rom[1010]=60'h0076FE200020000; main_rom[1011]=60'h0076FE200040000;
        main_rom[1012]=60'h0096FE200020000; main_rom[1013]=60'h0096FE200040000; main_rom[1014]=60'h0096FE200020000; main_rom[1015]=60'h0096FE200040000;
        main_rom[1016]=60'h00064AA02011800; main_rom[1017]=60'h00064AA02011800; main_rom[1018]=60'h80207E200011808; main_rom[1019]=60'h80207E200011808;
        main_rom[1020]=60'h00064AA02021800; main_rom[1021]=60'h00064AA02041800; main_rom[1022]=60'h80207E200021808; main_rom[1023]=60'h80207E200041808;
        main_rom[1024]=60'h0119CA200020000; main_rom[1025]=60'h0119CA200040000; main_rom[1026]=60'h0119FE208020000; main_rom[1027]=60'h0119FE208020000;
        main_rom[1028]=60'h00007E200020010; main_rom[1029]=60'h00007E200040010; main_rom[1030]=60'h97A07E200020000; main_rom[1031]=60'h97A07E200040000;
        main_rom[1032]=60'h9A007E200020000; main_rom[1033]=60'h9A007E200040000; main_rom[1034]=60'h9A007E200020000; main_rom[1035]=60'h9A007E200040000;
        main_rom[1036]=60'h9A007E200020000; main_rom[1037]=60'h9A007E200040000; main_rom[1038]=60'h9A007E200020000; main_rom[1039]=60'h9A007E200040000;
        main_rom[1040]=60'h00007E200020010; main_rom[1041]=60'h00007E200040010; main_rom[1042]=60'h00007E200020010; main_rom[1043]=60'h00007E200040010;
        main_rom[1044]=60'h00007E200020010; main_rom[1045]=60'h00007E200040010; main_rom[1046]=60'h00007E200020010; main_rom[1047]=60'h00007E200040010;
        main_rom[1048]=60'h009BFE200020000; main_rom[1049]=60'h009BFE200040000; main_rom[1050]=60'h009BFE200020000; main_rom[1051]=60'h009BFE200040000;
        main_rom[1052]=60'h00007E200020010; main_rom[1053]=60'h00007E200040010; main_rom[1054]=60'h00007E200020010; main_rom[1055]=60'h00007E200040010;
        main_rom[1056]=60'h001BFE200020000; main_rom[1057]=60'h001BFE200040000; main_rom[1058]=60'h001BFE200020000; main_rom[1059]=60'h001BFE200040000;
        main_rom[1060]=60'h003BFE200020000; main_rom[1061]=60'h003BFE200040000; main_rom[1062]=60'h003BFE200020000; main_rom[1063]=60'h003BFE200040000;
        main_rom[1064]=60'h00007E200020010; main_rom[1065]=60'h00007E200040010; main_rom[1066]=60'h00007E200020010; main_rom[1067]=60'h00007E200040010;
        main_rom[1068]=60'h00007E200020010; main_rom[1069]=60'h00007E200040010; main_rom[1070]=60'h00007E200020010; main_rom[1071]=60'h00007E200040010;
        main_rom[1072]=60'h00007E200020010; main_rom[1073]=60'h00007E200040010; main_rom[1074]=60'h00007E200020010; main_rom[1075]=60'h00007E200040010;
        main_rom[1076]=60'h00007E200020010; main_rom[1077]=60'h00007E200040010; main_rom[1078]=60'h00007E200020010; main_rom[1079]=60'h00007E200040010;
        main_rom[1080]=60'h00007E200020010; main_rom[1081]=60'h00007E200040010; main_rom[1082]=60'h00007E200020010; main_rom[1083]=60'h00007E200040010;
        main_rom[1084]=60'h00007E200020010; main_rom[1085]=60'h00007E200040010; main_rom[1086]=60'h00007E200020010; main_rom[1087]=60'h00007E200040010;
        main_rom[1088]=60'h00007E200020010; main_rom[1089]=60'h00007E200040010; main_rom[1090]=60'h00007E200020010; main_rom[1091]=60'h00007E200040010;
        main_rom[1092]=60'h00007E200020010; main_rom[1093]=60'h00007E200040010; main_rom[1094]=60'h00007E200020010; main_rom[1095]=60'h00007E200040010;
        main_rom[1096]=60'h00007E200020010; main_rom[1097]=60'h00007E200040010; main_rom[1098]=60'h00007E200020010; main_rom[1099]=60'h00007E200040010;
        main_rom[1100]=60'h00007E200020010; main_rom[1101]=60'h00007E200040010; main_rom[1102]=60'h00007E200020010; main_rom[1103]=60'h00007E200040010;
        main_rom[1104]=60'h00007E200020010; main_rom[1105]=60'h00007E200040010; main_rom[1106]=60'h00007E200020010; main_rom[1107]=60'h00007E200040010;
        main_rom[1108]=60'h00007E200020010; main_rom[1109]=60'h00007E200040010; main_rom[1110]=60'h00007E200020010; main_rom[1111]=60'h00007E200040010;
        main_rom[1112]=60'h00007E200020010; main_rom[1113]=60'h00007E200040010; main_rom[1114]=60'h00007E200020010; main_rom[1115]=60'h00007E200040010;
        main_rom[1116]=60'h00007E200020010; main_rom[1117]=60'h00007E200040010; main_rom[1118]=60'h00007E200020010; main_rom[1119]=60'h00007E200040010;
        main_rom[1120]=60'h00007E200020010; main_rom[1121]=60'h00007E200040010; main_rom[1122]=60'h00007E200020010; main_rom[1123]=60'h00007E200040010;
        main_rom[1124]=60'h00007E200020010; main_rom[1125]=60'h00007E200040010; main_rom[1126]=60'h00007E200020010; main_rom[1127]=60'h00007E200040010;
        main_rom[1128]=60'h00007E200020010; main_rom[1129]=60'h00007E200040010; main_rom[1130]=60'h00007E200020010; main_rom[1131]=60'h00007E200040010;
        main_rom[1132]=60'h00007E200020010; main_rom[1133]=60'h00007E200040010; main_rom[1134]=60'h00007E200020010; main_rom[1135]=60'h00007E200040010;
        main_rom[1136]=60'h00007E200020010; main_rom[1137]=60'h00007E200040010; main_rom[1138]=60'h00007E200020010; main_rom[1139]=60'h00007E200040010;
        main_rom[1140]=60'h00007E200020010; main_rom[1141]=60'h00007E200040010; main_rom[1142]=60'h00007E200020010; main_rom[1143]=60'h00007E200040010;
        main_rom[1144]=60'h00007E200020010; main_rom[1145]=60'h00007E200040010; main_rom[1146]=60'h00007E200020010; main_rom[1147]=60'h00007E200040010;
        main_rom[1148]=60'h00007E200020010; main_rom[1149]=60'h00007E200040010; main_rom[1150]=60'h00007E200020010; main_rom[1151]=60'h00007E200040010;
        main_rom[1152]=60'h02D9CA200040000; main_rom[1153]=60'h02D9CA200040000; main_rom[1154]=60'h02D9CA200040000; main_rom[1155]=60'h02D9CA200040000;
        main_rom[1156]=60'h02F9CA200040000; main_rom[1157]=60'h02F9CA200040000; main_rom[1158]=60'h02F9CA200040000; main_rom[1159]=60'h02F9CA200040000;
        main_rom[1160]=60'h02DA7EA00040000; main_rom[1161]=60'h02DA7EA00040000; main_rom[1162]=60'h02DA7EA00040000; main_rom[1163]=60'h02DA7EA00040000;
        main_rom[1164]=60'h02FA7EA00040000; main_rom[1165]=60'h02FA7EA00040000; main_rom[1166]=60'h02FA7EA00040000; main_rom[1167]=60'h02FA7EA00040000;
        main_rom[1168]=60'h00007E200020010; main_rom[1169]=60'h00007E200040010; main_rom[1170]=60'h00007E200020010; main_rom[1171]=60'h00007E200040010;
        main_rom[1172]=60'h00007E200020010; main_rom[1173]=60'h00007E200040010; main_rom[1174]=60'h00007E200020010; main_rom[1175]=60'h00007E200040010;
        main_rom[1176]=60'h00007E200020010; main_rom[1177]=60'h00007E200040010; main_rom[1178]=60'h00007E200020010; main_rom[1179]=60'h00007E200040010;
        main_rom[1180]=60'h00007E200020010; main_rom[1181]=60'h00007E200040010; main_rom[1182]=60'h00007E200020010; main_rom[1183]=60'h00007E200040010;
        main_rom[1184]=60'h00007E200020010; main_rom[1185]=60'h00007E200040010; main_rom[1186]=60'h00007E200020010; main_rom[1187]=60'h00007E200040010;
        main_rom[1188]=60'h00007E200020010; main_rom[1189]=60'h00007E200040010; main_rom[1190]=60'h00007E200020010; main_rom[1191]=60'h00007E200040010;
        main_rom[1192]=60'h00007E200020010; main_rom[1193]=60'h00007E200040010; main_rom[1194]=60'h00007E200020010; main_rom[1195]=60'h00007E200040010;
        main_rom[1196]=60'h00007E200020010; main_rom[1197]=60'h00007E200040010; main_rom[1198]=60'h00007E200020010; main_rom[1199]=60'h00007E200040010;
        main_rom[1200]=60'h00007E200020010; main_rom[1201]=60'h00007E200040010; main_rom[1202]=60'h00007E200020010; main_rom[1203]=60'h00007E200040010;
        main_rom[1204]=60'h00007E200020010; main_rom[1205]=60'h00007E200040010; main_rom[1206]=60'h00007E200020010; main_rom[1207]=60'h00007E200040010;
        main_rom[1208]=60'h00007E200020010; main_rom[1209]=60'h00007E200040010; main_rom[1210]=60'h00007E200020010; main_rom[1211]=60'h00007E200040010;
        main_rom[1212]=60'h00007E200020010; main_rom[1213]=60'h00007E200040010; main_rom[1214]=60'h00007E200020010; main_rom[1215]=60'h00007E200040010;
        main_rom[1216]=60'h00197C040040000; main_rom[1217]=60'h00197C040040000; main_rom[1218]=60'h00197C040040000; main_rom[1219]=60'h00197C040040000;
        main_rom[1220]=60'h001782200040000; main_rom[1221]=60'h001782200040000; main_rom[1222]=60'h001782200040000; main_rom[1223]=60'h001782200040000;
        main_rom[1224]=60'h001882200040000; main_rom[1225]=60'h001882200040000; main_rom[1226]=60'h001882200040000; main_rom[1227]=60'h001882200040000;
        main_rom[1228]=60'h001802200040000; main_rom[1229]=60'h001802200040000; main_rom[1230]=60'h001802200040000; main_rom[1231]=60'h001802200040000;
        main_rom[1232]=60'h00007E200020010; main_rom[1233]=60'h00007E200040010; main_rom[1234]=60'h00007E200020010; main_rom[1235]=60'h00007E200040010;
        main_rom[1236]=60'h00007E200020010; main_rom[1237]=60'h00007E200040010; main_rom[1238]=60'h00007E200020010; main_rom[1239]=60'h00007E200040010;
        main_rom[1240]=60'h00007E200020010; main_rom[1241]=60'h00007E200040010; main_rom[1242]=60'h00007E200020010; main_rom[1243]=60'h00007E200040010;
        main_rom[1244]=60'h00007E200020010; main_rom[1245]=60'h00007E200040010; main_rom[1246]=60'h00007E200020010; main_rom[1247]=60'h00007E200040010;
        main_rom[1248]=60'h00007E200020010; main_rom[1249]=60'h00007E200040010; main_rom[1250]=60'h00007E200020010; main_rom[1251]=60'h00007E200040010;
        main_rom[1252]=60'h00007E200020010; main_rom[1253]=60'h00007E200040010; main_rom[1254]=60'h00007E200020010; main_rom[1255]=60'h00007E200040010;
        main_rom[1256]=60'h00007E200020010; main_rom[1257]=60'h00007E200040010; main_rom[1258]=60'h00007E200020010; main_rom[1259]=60'h00007E200040010;
        main_rom[1260]=60'h00007E200020010; main_rom[1261]=60'h00007E200040010; main_rom[1262]=60'h00007E200020010; main_rom[1263]=60'h00007E200040010;
        main_rom[1264]=60'h00007E200020010; main_rom[1265]=60'h00007E200040010; main_rom[1266]=60'h00007E200020010; main_rom[1267]=60'h00007E200040010;
        main_rom[1268]=60'h00007E200020010; main_rom[1269]=60'h00007E200040010; main_rom[1270]=60'h00007E200020010; main_rom[1271]=60'h00007E200040010;
        main_rom[1272]=60'h00007E200020010; main_rom[1273]=60'h00007E200040010; main_rom[1274]=60'h00007E200020010; main_rom[1275]=60'h00007E200040010;
        main_rom[1276]=60'h00007E200020010; main_rom[1277]=60'h00007E200040010; main_rom[1278]=60'h00007E200020010; main_rom[1279]=60'h00007E200040010;
        main_rom[1280]=60'h00007E200020010; main_rom[1281]=60'h00007E200040010; main_rom[1282]=60'h00007E200020010; main_rom[1283]=60'h00007E200040010;
        main_rom[1284]=60'h00007E200020010; main_rom[1285]=60'h00007E200040010; main_rom[1286]=60'h00007E200020010; main_rom[1287]=60'h00007E200040010;
        main_rom[1288]=60'h00007E200020010; main_rom[1289]=60'h00007E200040010; main_rom[1290]=60'h00007E200020010; main_rom[1291]=60'h00007E200040010;
        main_rom[1292]=60'h00007E200020010; main_rom[1293]=60'h00007E200040010; main_rom[1294]=60'h00007E200020010; main_rom[1295]=60'h00007E200040010;
        main_rom[1296]=60'h00007E200020010; main_rom[1297]=60'h00007E200040010; main_rom[1298]=60'h00007E200020010; main_rom[1299]=60'h00007E200040010;
        main_rom[1300]=60'h00007E200020010; main_rom[1301]=60'h00007E200040010; main_rom[1302]=60'h00007E200020010; main_rom[1303]=60'h00007E200040010;
        main_rom[1304]=60'h00007E200020010; main_rom[1305]=60'h00007E200040010; main_rom[1306]=60'h00007E200020010; main_rom[1307]=60'h00007E200040010;
        main_rom[1308]=60'h00007E200020010; main_rom[1309]=60'h00007E200040010; main_rom[1310]=60'h00007E200020010; main_rom[1311]=60'h00007E200040010;
        main_rom[1312]=60'h00007E200020010; main_rom[1313]=60'h00007E200040010; main_rom[1314]=60'h00007E200020010; main_rom[1315]=60'h00007E200040010;
        main_rom[1316]=60'h00007E200020010; main_rom[1317]=60'h00007E200040010; main_rom[1318]=60'h00007E200020010; main_rom[1319]=60'h00007E200040010;
        main_rom[1320]=60'h00007E200020010; main_rom[1321]=60'h00007E200040010; main_rom[1322]=60'h00007E200020010; main_rom[1323]=60'h00007E200040010;
        main_rom[1324]=60'h00007E200020010; main_rom[1325]=60'h00007E200040010; main_rom[1326]=60'h00007E200020010; main_rom[1327]=60'h00007E200040010;
        main_rom[1328]=60'h00007E200020010; main_rom[1329]=60'h00007E200040010; main_rom[1330]=60'h00007E200020010; main_rom[1331]=60'h00007E200040010;
        main_rom[1332]=60'h00007E200020010; main_rom[1333]=60'h00007E200040010; main_rom[1334]=60'h00007E200020010; main_rom[1335]=60'h00007E200040010;
        main_rom[1336]=60'h00007E200020010; main_rom[1337]=60'h00007E200040010; main_rom[1338]=60'h00007E200020010; main_rom[1339]=60'h00007E200040010;
        main_rom[1340]=60'h00007E200020010; main_rom[1341]=60'h00007E200040010; main_rom[1342]=60'h00007E200020010; main_rom[1343]=60'h00007E200040010;
        main_rom[1344]=60'h00007E200020010; main_rom[1345]=60'h00007E200040010; main_rom[1346]=60'h00007E200020010; main_rom[1347]=60'h00007E200040010;
        main_rom[1348]=60'h00007E200020010; main_rom[1349]=60'h00007E200040010; main_rom[1350]=60'h00007E200020010; main_rom[1351]=60'h00007E200040010;
        main_rom[1352]=60'h00007E200020010; main_rom[1353]=60'h00007E200040010; main_rom[1354]=60'h00007E200020010; main_rom[1355]=60'h00007E200040010;
        main_rom[1356]=60'h00007E200020010; main_rom[1357]=60'h00007E200040010; main_rom[1358]=60'h00007E200020010; main_rom[1359]=60'h00007E200040010;
        main_rom[1360]=60'h00007E200020010; main_rom[1361]=60'h00007E200040010; main_rom[1362]=60'h00007E200020010; main_rom[1363]=60'h00007E200040010;
        main_rom[1364]=60'h00007E200020010; main_rom[1365]=60'h00007E200040010; main_rom[1366]=60'h00007E200020010; main_rom[1367]=60'h00007E200040010;
        main_rom[1368]=60'h00007E200020010; main_rom[1369]=60'h00007E200040010; main_rom[1370]=60'h00007E200020010; main_rom[1371]=60'h00007E200040010;
        main_rom[1372]=60'h00007E200020010; main_rom[1373]=60'h00007E200040010; main_rom[1374]=60'h00007E200020010; main_rom[1375]=60'h00007E200040010;
        main_rom[1376]=60'h00007E200020010; main_rom[1377]=60'h00007E200040010; main_rom[1378]=60'h00007E200020010; main_rom[1379]=60'h00007E200040010;
        main_rom[1380]=60'h00007E200020010; main_rom[1381]=60'h00007E200040010; main_rom[1382]=60'h00007E200020010; main_rom[1383]=60'h00007E200040010;
        main_rom[1384]=60'h00007E200020010; main_rom[1385]=60'h00007E200040010; main_rom[1386]=60'h00007E200020010; main_rom[1387]=60'h00007E200040010;
        main_rom[1388]=60'h00007E200020010; main_rom[1389]=60'h00007E200040010; main_rom[1390]=60'h00007E200020010; main_rom[1391]=60'h00007E200040010;
        main_rom[1392]=60'h00007E200020010; main_rom[1393]=60'h00007E200040010; main_rom[1394]=60'h00007E200020010; main_rom[1395]=60'h00007E200040010;
        main_rom[1396]=60'h00007E200020010; main_rom[1397]=60'h00007E200040010; main_rom[1398]=60'h00007E200020010; main_rom[1399]=60'h00007E200040010;
        main_rom[1400]=60'h00007E200020010; main_rom[1401]=60'h00007E200040010; main_rom[1402]=60'h00007E200020010; main_rom[1403]=60'h00007E200040010;
        main_rom[1404]=60'h00007E200020010; main_rom[1405]=60'h00007E200040010; main_rom[1406]=60'h00007E200020010; main_rom[1407]=60'h00007E200040010;
        main_rom[1408]=60'hE4807E2000400C2; main_rom[1409]=60'hE4807E2000400C2; main_rom[1410]=60'hE4807E2000400C2; main_rom[1411]=60'hE4807E2000400C2;
        main_rom[1412]=60'hE4807E2000400C2; main_rom[1413]=60'hE4807E2000400C2; main_rom[1414]=60'hE4807E2000400C2; main_rom[1415]=60'hE4807E2000400C2;
        main_rom[1416]=60'hE4807E2000400C2; main_rom[1417]=60'hE4807E2000400C2; main_rom[1418]=60'hE4807E2000400C2; main_rom[1419]=60'hE4807E2000400C2;
        main_rom[1420]=60'hE4807E2000400C2; main_rom[1421]=60'hE4807E2000400C2; main_rom[1422]=60'hE4807E2000400C2; main_rom[1423]=60'hE4807E2000400C2;
        main_rom[1424]=60'hE4807E2000400C2; main_rom[1425]=60'hE4807E2000400C2; main_rom[1426]=60'hE4807E2000400C2; main_rom[1427]=60'hE4807E2000400C2;
        main_rom[1428]=60'hE4807E2000400C2; main_rom[1429]=60'hE4807E2000400C2; main_rom[1430]=60'hE4807E2000400C2; main_rom[1431]=60'hE4807E2000400C2;
        main_rom[1432]=60'hE4807E2000400C2; main_rom[1433]=60'hE4807E2000400C2; main_rom[1434]=60'hE4807E2000400C2; main_rom[1435]=60'hE4807E2000400C2;
        main_rom[1436]=60'hE4807E2000400C2; main_rom[1437]=60'hE4807E2000400C2; main_rom[1438]=60'hE4807E2000400C2; main_rom[1439]=60'hE4807E2000400C2;
        main_rom[1440]=60'hE4807E2000400C2; main_rom[1441]=60'hE4807E2000400C2; main_rom[1442]=60'hE4807E2000400C2; main_rom[1443]=60'hE4807E2000400C2;
        main_rom[1444]=60'hE4807E2000400C2; main_rom[1445]=60'hE4807E2000400C2; main_rom[1446]=60'hE4807E2000400C2; main_rom[1447]=60'hE4807E2000400C2;
        main_rom[1448]=60'hE4807E2000400C2; main_rom[1449]=60'hE4807E2000400C2; main_rom[1450]=60'hE4807E2000400C2; main_rom[1451]=60'hE4807E2000400C2;
        main_rom[1452]=60'hE4807E2000400C2; main_rom[1453]=60'hE4807E2000400C2; main_rom[1454]=60'hE4807E2000400C2; main_rom[1455]=60'hE4807E2000400C2;
        main_rom[1456]=60'h00007E200020010; main_rom[1457]=60'h00007E200040010; main_rom[1458]=60'h00007E200020010; main_rom[1459]=60'h00007E200040010;
        main_rom[1460]=60'h00007E200020010; main_rom[1461]=60'h00007E200040010; main_rom[1462]=60'h00007E200020010; main_rom[1463]=60'h00007E200040010;
        main_rom[1464]=60'hE4807E2000400A2; main_rom[1465]=60'hE4807E2000400A2; main_rom[1466]=60'hE4807E2000400A2; main_rom[1467]=60'hE4807E2000400A2;
        main_rom[1468]=60'hE4807E2000400C2; main_rom[1469]=60'hE4807E2000400C2; main_rom[1470]=60'hE4807E2000400C2; main_rom[1471]=60'hE4807E2000400C2;
        main_rom[1472]=60'h00007E200020010; main_rom[1473]=60'h00007E200040010; main_rom[1474]=60'h00007E200020010; main_rom[1475]=60'h00007E200040010;
        main_rom[1476]=60'h00007E200020010; main_rom[1477]=60'h00007E200040010; main_rom[1478]=60'h00007E200020010; main_rom[1479]=60'h00007E200040010;
        main_rom[1480]=60'h00007E200020010; main_rom[1481]=60'h00007E200040010; main_rom[1482]=60'h00007E200020010; main_rom[1483]=60'h00007E200040010;
        main_rom[1484]=60'h00007E200020010; main_rom[1485]=60'h00007E200040010; main_rom[1486]=60'h00007E200020010; main_rom[1487]=60'h00007E200040010;
        main_rom[1488]=60'hE4807E2000400C2; main_rom[1489]=60'hE4807E2000400C2; main_rom[1490]=60'hE4807E2000400C2; main_rom[1491]=60'hE4807E2000400C2;
        main_rom[1492]=60'hE4807E2000400C2; main_rom[1493]=60'hE4807E2000400C2; main_rom[1494]=60'hE4807E2000400C2; main_rom[1495]=60'hE4807E2000400C2;
        main_rom[1496]=60'hE4807E2000400C2; main_rom[1497]=60'hE4807E2000400C2; main_rom[1498]=60'hE4807E2000400C2; main_rom[1499]=60'hE4807E2000400C2;
        main_rom[1500]=60'hE4807E2000400C2; main_rom[1501]=60'hE4807E2000400C2; main_rom[1502]=60'hE4807E2000400C2; main_rom[1503]=60'hE4807E2000400C2;
        main_rom[1504]=60'h00007E200020010; main_rom[1505]=60'h00007E200040010; main_rom[1506]=60'h00007E200020010; main_rom[1507]=60'h00007E200040010;
        main_rom[1508]=60'h00007E200020010; main_rom[1509]=60'h00007E200040010; main_rom[1510]=60'h00007E200020010; main_rom[1511]=60'h00007E200040010;
        main_rom[1512]=60'h00007E200020010; main_rom[1513]=60'h00007E200040010; main_rom[1514]=60'h00007E200020010; main_rom[1515]=60'h00007E200040010;
        main_rom[1516]=60'h00007E200020010; main_rom[1517]=60'h00007E200040010; main_rom[1518]=60'h00007E200020010; main_rom[1519]=60'h00007E200040010;
        main_rom[1520]=60'h00007E200020010; main_rom[1521]=60'h00007E200040010; main_rom[1522]=60'h00007E200020010; main_rom[1523]=60'h00007E200040010;
        main_rom[1524]=60'h00007E200020010; main_rom[1525]=60'h00007E200040010; main_rom[1526]=60'h00007E200020010; main_rom[1527]=60'h00007E200040010;
        main_rom[1528]=60'hE4807E200040022; main_rom[1529]=60'hE4807E200040022; main_rom[1530]=60'hE4807E200040022; main_rom[1531]=60'hE4807E200040022;
        main_rom[1532]=60'hE4807E200040042; main_rom[1533]=60'hE4807E200040042; main_rom[1534]=60'hE4807E200040042; main_rom[1535]=60'hE4807E200040042;
        main_rom[1536]=60'h0001FF661420000; main_rom[1537]=60'h0001FF661440000; main_rom[1538]=60'h0001FF661420000; main_rom[1539]=60'h0001FF661440000;
        main_rom[1540]=60'h0001FF661420020; main_rom[1541]=60'h0001FF661440020; main_rom[1542]=60'h0001FF661420020; main_rom[1543]=60'h0001FF661440020;
        main_rom[1544]=60'h0001FF661420040; main_rom[1545]=60'h0001FF661440040; main_rom[1546]=60'h0001FF661420040; main_rom[1547]=60'h0001FF661440040;
        main_rom[1548]=60'h0001FF661420060; main_rom[1549]=60'h0001FF661440060; main_rom[1550]=60'h0001FF661420060; main_rom[1551]=60'h0001FF661440060;
        main_rom[1552]=60'h0001FF661420080; main_rom[1553]=60'h0001FF661440080; main_rom[1554]=60'h0001FF661420080; main_rom[1555]=60'h0001FF661440080;
        main_rom[1556]=60'h0001FF6614200A0; main_rom[1557]=60'h0001FF6614400A0; main_rom[1558]=60'h0001FF6614200A0; main_rom[1559]=60'h0001FF6614400A0;
        main_rom[1560]=60'h0001FF6614200C0; main_rom[1561]=60'h0001FF6614400C0; main_rom[1562]=60'h0001FF6614200C0; main_rom[1563]=60'h0001FF6614400C0;
        main_rom[1564]=60'h0001FF6614200E0; main_rom[1565]=60'h0001FF6614400E0; main_rom[1566]=60'h0001FF6614200E0; main_rom[1567]=60'h0001FF6614400E0;
        main_rom[1568]=60'h0001FF661420100; main_rom[1569]=60'h0001FF661440100; main_rom[1570]=60'h0001FF661420100; main_rom[1571]=60'h0001FF661440100;
        main_rom[1572]=60'h0001FF661420120; main_rom[1573]=60'h0001FF661440120; main_rom[1574]=60'h0001FF661420120; main_rom[1575]=60'h0001FF661440120;
        main_rom[1576]=60'h0001FF661420140; main_rom[1577]=60'h0001FF661440140; main_rom[1578]=60'h0001FF661420140; main_rom[1579]=60'h0001FF661440140;
        main_rom[1580]=60'h0001FF661420160; main_rom[1581]=60'h0001FF661440160; main_rom[1582]=60'h0001FF661420160; main_rom[1583]=60'h0001FF661440160;
        main_rom[1584]=60'h0001FF661420180; main_rom[1585]=60'h0001FF661440180; main_rom[1586]=60'h0001FF661420180; main_rom[1587]=60'h0001FF661440180;
        main_rom[1588]=60'h0001FF6614201A0; main_rom[1589]=60'h0001FF6614401A0; main_rom[1590]=60'h0001FF6614201A0; main_rom[1591]=60'h0001FF6614401A0;
        main_rom[1592]=60'h0001FF6614201C0; main_rom[1593]=60'h0001FF6614401C0; main_rom[1594]=60'h0001FF6614201C0; main_rom[1595]=60'h0001FF6614401C0;
        main_rom[1596]=60'h0001FF6614201E0; main_rom[1597]=60'h0001FF6614401E0; main_rom[1598]=60'h0001FF6614201E0; main_rom[1599]=60'h0001FF6614401E0;
        main_rom[1600]=60'h00124A200010000; main_rom[1601]=60'h00124A200010000; main_rom[1602]=60'h00127E208010000; main_rom[1603]=60'h00127E208010000;
        main_rom[1604]=60'h00124A200010020; main_rom[1605]=60'h00124A200010020; main_rom[1606]=60'h00127E208010020; main_rom[1607]=60'h00127E208010020;
        main_rom[1608]=60'h00124A200010040; main_rom[1609]=60'h00124A200010040; main_rom[1610]=60'h00127E208010040; main_rom[1611]=60'h00127E208010040;
        main_rom[1612]=60'h00124A200010060; main_rom[1613]=60'h00124A200010060; main_rom[1614]=60'h00127E208010060; main_rom[1615]=60'h00127E208010060;
        main_rom[1616]=60'h00124A200010080; main_rom[1617]=60'h00124A200010080; main_rom[1618]=60'h00127E208010080; main_rom[1619]=60'h00127E208010080;
        main_rom[1620]=60'h00124A2000100A0; main_rom[1621]=60'h00124A2000100A0; main_rom[1622]=60'h00127E2080100A0; main_rom[1623]=60'h00127E2080100A0;
        main_rom[1624]=60'h00124A2000100C0; main_rom[1625]=60'h00124A2000100C0; main_rom[1626]=60'h00127E2080100C0; main_rom[1627]=60'h00127E2080100C0;
        main_rom[1628]=60'h00124A2000100E0; main_rom[1629]=60'h00124A2000100E0; main_rom[1630]=60'h00127E2080100E0; main_rom[1631]=60'h00127E2080100E0;
        main_rom[1632]=60'h00124A200010100; main_rom[1633]=60'h00124A200010100; main_rom[1634]=60'h00127E208010100; main_rom[1635]=60'h00127E208010100;
        main_rom[1636]=60'h00124A200010120; main_rom[1637]=60'h00124A200010120; main_rom[1638]=60'h00127E208010120; main_rom[1639]=60'h00127E208010120;
        main_rom[1640]=60'h00124A200010140; main_rom[1641]=60'h00124A200010140; main_rom[1642]=60'h00127E208010140; main_rom[1643]=60'h00127E208010140;
        main_rom[1644]=60'h00124A200010160; main_rom[1645]=60'h00124A200010160; main_rom[1646]=60'h00127E208010160; main_rom[1647]=60'h00127E208010160;
        main_rom[1648]=60'h00124A200010180; main_rom[1649]=60'h00124A200010180; main_rom[1650]=60'h00127E208010180; main_rom[1651]=60'h00127E208010180;
        main_rom[1652]=60'h00124A2000101A0; main_rom[1653]=60'h00124A2000101A0; main_rom[1654]=60'h00127E2080101A0; main_rom[1655]=60'h00127E2080101A0;
        main_rom[1656]=60'h00124A2000101C0; main_rom[1657]=60'h00124A2000101C0; main_rom[1658]=60'h00127E2080101C0; main_rom[1659]=60'h00127E2080101C0;
        main_rom[1660]=60'h00124A2000101E0; main_rom[1661]=60'h00124A2000101E0; main_rom[1662]=60'h00127E2080101E0; main_rom[1663]=60'h00127E2080101E0;
        main_rom[1664]=60'h86007E200020000; main_rom[1665]=60'h86007E200040000; main_rom[1666]=60'h86007E200020000; main_rom[1667]=60'h86007E200040000;
        main_rom[1668]=60'h86407E200020000; main_rom[1669]=60'h86407E200040000; main_rom[1670]=60'h86407E200020000; main_rom[1671]=60'h86407E200040000;
        main_rom[1672]=60'h00177C200040000; main_rom[1673]=60'h00177C200040000; main_rom[1674]=60'h00177C200040000; main_rom[1675]=60'h00177C200040000;
        main_rom[1676]=60'h000CFEA22023200; main_rom[1677]=60'h000CFEA22043200; main_rom[1678]=60'hE7007E200023200; main_rom[1679]=60'hE7C07E200043200;
        main_rom[1680]=60'h000BCAA62022E00; main_rom[1681]=60'h000BCAA62042E00; main_rom[1682]=60'h80807E200022E00; main_rom[1683]=60'h80807E200042E00;
        main_rom[1684]=60'h000BCA822022E00; main_rom[1685]=60'h000BCA822042E00; main_rom[1686]=60'h80807E200022E00; main_rom[1687]=60'h80807E200042E00;
        main_rom[1688]=60'h00007E200020010; main_rom[1689]=60'h00007E200040010; main_rom[1690]=60'h00007E200020010; main_rom[1691]=60'h00007E200040010;
        main_rom[1692]=60'h00007E200020010; main_rom[1693]=60'h00007E200040010; main_rom[1694]=60'h00007E200020010; main_rom[1695]=60'h00007E200040010;
        main_rom[1696]=60'h86007E200020000; main_rom[1697]=60'h86007E200040000; main_rom[1698]=60'h86007E200020000; main_rom[1699]=60'h86007E200040000;
        main_rom[1700]=60'h86407E200020000; main_rom[1701]=60'h86407E200040000; main_rom[1702]=60'h86407E200020000; main_rom[1703]=60'h86407E200040000;
        main_rom[1704]=60'hD9407E200020000; main_rom[1705]=60'hD9407E200040000; main_rom[1706]=60'hD9407E200020000; main_rom[1707]=60'hD9407E200040000;
        main_rom[1708]=60'h000D4AA22023400; main_rom[1709]=60'h000D4AA22043400; main_rom[1710]=60'hE8607E200023408; main_rom[1711]=60'hE9407E200043408;
        main_rom[1712]=60'h000C4AA62023000; main_rom[1713]=60'h000C4AA62043000; main_rom[1714]=60'h80807E200023000; main_rom[1715]=60'h80807E200043000;
        main_rom[1716]=60'h000C4A822023000; main_rom[1717]=60'h000C4A822043000; main_rom[1718]=60'h80807E200023000; main_rom[1719]=60'h80807E200043000;
        main_rom[1720]=60'h00007E200020010; main_rom[1721]=60'h00007E200040010; main_rom[1722]=60'h00007E200020010; main_rom[1723]=60'h00007E200040010;
        main_rom[1724]=60'h84E07E200020000; main_rom[1725]=60'h84E07E200040000; main_rom[1726]=60'h84E07E200020000; main_rom[1727]=60'h84E07E200040000;
        main_rom[1728]=60'h83007E200010000; main_rom[1729]=60'h83007E200010000; main_rom[1730]=60'h82807E200010008; main_rom[1731]=60'h82807E200010008;
        main_rom[1732]=60'h83007E200020000; main_rom[1733]=60'h83007E200040000; main_rom[1734]=60'h82807E200020008; main_rom[1735]=60'h82807E200040008;
        main_rom[1736]=60'h00007E200020010; main_rom[1737]=60'h00007E200040010; main_rom[1738]=60'h87E07E200020000; main_rom[1739]=60'h87E07E200040000;
        main_rom[1740]=60'h000DCAA22023600; main_rom[1741]=60'h000DCAA22043600; main_rom[1742]=60'hE8607E200023608; main_rom[1743]=60'hE9407E200043608;
        main_rom[1744]=60'h00007E200020010; main_rom[1745]=60'h00007E200040010; main_rom[1746]=60'h87E07E200020000; main_rom[1747]=60'h87E07E200040000;
        main_rom[1748]=60'h00007E200020010; main_rom[1749]=60'h00007E200040010; main_rom[1750]=60'h87E07E200020000; main_rom[1751]=60'h87E07E200040000;
        main_rom[1752]=60'h001046240028000; main_rom[1753]=60'h001046240048000; main_rom[1754]=60'h0010462E4020000; main_rom[1755]=60'h0010462E4040000;
        main_rom[1756]=60'h0010C6240020000; main_rom[1757]=60'h0010C6240040000; main_rom[1758]=60'h0010C62E4020000; main_rom[1759]=60'h0010C62E4040000;
        main_rom[1760]=60'h00007E200020010; main_rom[1761]=60'h00007E200040010; main_rom[1762]=60'h00007E200020010; main_rom[1763]=60'h00007E200040010;
        main_rom[1764]=60'h00007E200020010; main_rom[1765]=60'h00007E200040010; main_rom[1766]=60'h00007E200020010; main_rom[1767]=60'h00007E200040010;
        main_rom[1768]=60'h00007E200020010; main_rom[1769]=60'h00007E200040010; main_rom[1770]=60'h00007E200020010; main_rom[1771]=60'h00007E200040010;
        main_rom[1772]=60'h000E4AA22023800; main_rom[1773]=60'h000E4AA22043800; main_rom[1774]=60'hE8607E200023808; main_rom[1775]=60'hE9407E200043808;
        main_rom[1776]=60'h000EC6642020000; main_rom[1777]=60'h000EC6642040000; main_rom[1778]=60'h000EC66E6020000; main_rom[1779]=60'h000EC66E6040000;
        main_rom[1780]=60'h000F46642020000; main_rom[1781]=60'h000F46642040000; main_rom[1782]=60'h000F466E6020000; main_rom[1783]=60'h000F466E6040000;
        main_rom[1784]=60'h001146240028000; main_rom[1785]=60'h001146240048000; main_rom[1786]=60'h0011462E4020000; main_rom[1787]=60'h0011462E4040000;
        main_rom[1788]=60'h0011C6240020000; main_rom[1789]=60'h0011C6240040000; main_rom[1790]=60'h0011C62E4020000; main_rom[1791]=60'h0011C62E4040000;
        main_rom[1792]=60'h82207E200010000; main_rom[1793]=60'h82207E200010000; main_rom[1794]=60'h81A07E200010008; main_rom[1795]=60'h81A07E200010008;
        main_rom[1796]=60'h82207E200020000; main_rom[1797]=60'h82207E200040000; main_rom[1798]=60'h81A07E200020008; main_rom[1799]=60'h81A07E200040008;
        main_rom[1800]=60'h00007E200020010; main_rom[1801]=60'h00007E200040010; main_rom[1802]=60'h00007E200020010; main_rom[1803]=60'h00007E200040010;
        main_rom[1804]=60'h00007E200020010; main_rom[1805]=60'h00007E200040010; main_rom[1806]=60'h00007E200020010; main_rom[1807]=60'h00007E200040010;
        main_rom[1808]=60'h00007E200020010; main_rom[1809]=60'h00007E200040010; main_rom[1810]=60'h00007E200020010; main_rom[1811]=60'h00007E200040010;
        main_rom[1812]=60'h00007E200020010; main_rom[1813]=60'h00007E200040010; main_rom[1814]=60'h00007E200020010; main_rom[1815]=60'h00007E200040010;
        main_rom[1816]=60'h00007E200020010; main_rom[1817]=60'h00007E200040010; main_rom[1818]=60'h00007E200020010; main_rom[1819]=60'h00007E200040010;
        main_rom[1820]=60'h00007E200020010; main_rom[1821]=60'h00007E200040010; main_rom[1822]=60'h00007E200020010; main_rom[1823]=60'h00007E200040010;
        main_rom[1824]=60'h000F80200040000; main_rom[1825]=60'h000F80200040000; main_rom[1826]=60'h000F80200040000; main_rom[1827]=60'h000F80200040000;
        main_rom[1828]=60'h000F84600040000; main_rom[1829]=60'h000F84600040000; main_rom[1830]=60'h000F84600040000; main_rom[1831]=60'h000F84600040000;
        main_rom[1832]=60'h000F88A00040000; main_rom[1833]=60'h000F88A00040000; main_rom[1834]=60'h000F88A00040000; main_rom[1835]=60'h000F88A00040000;
        main_rom[1836]=60'h000F8CE00040000; main_rom[1837]=60'h000F8CE00040000; main_rom[1838]=60'h000F8CE00040000; main_rom[1839]=60'h000F8CE00040000;
        main_rom[1840]=60'h000F91200040000; main_rom[1841]=60'h000F91200040000; main_rom[1842]=60'h000F91200040000; main_rom[1843]=60'h000F91200040000;
        main_rom[1844]=60'h000F95600040000; main_rom[1845]=60'h000F95600040000; main_rom[1846]=60'h000F95600040000; main_rom[1847]=60'h000F95600040000;
        main_rom[1848]=60'h000F99A00040000; main_rom[1849]=60'h000F99A00040000; main_rom[1850]=60'h000F99A00040000; main_rom[1851]=60'h000F99A00040000;
        main_rom[1852]=60'h000F9DE00040000; main_rom[1853]=60'h000F9DE00040000; main_rom[1854]=60'h000F9DE00040000; main_rom[1855]=60'h000F9DE00040000;
        main_rom[1856]=60'h00007E200020010; main_rom[1857]=60'h00007E200040010; main_rom[1858]=60'h00007E200020010; main_rom[1859]=60'h00007E200040010;
        main_rom[1860]=60'hE4807E2000400C2; main_rom[1861]=60'hE4807E2000400C2; main_rom[1862]=60'hE4807E2000400C2; main_rom[1863]=60'hE4807E2000400C2;
        main_rom[1864]=60'hE4807E2000400C2; main_rom[1865]=60'hE4807E2000400C2; main_rom[1866]=60'hE4807E2000400C2; main_rom[1867]=60'hE4807E2000400C2;
        main_rom[1868]=60'hE4807E2000400C2; main_rom[1869]=60'hE4807E2000400C2; main_rom[1870]=60'hE4807E2000400C2; main_rom[1871]=60'hE4807E2000400C2;
        main_rom[1872]=60'h00007E200020010; main_rom[1873]=60'h00007E200040010; main_rom[1874]=60'h00007E200020010; main_rom[1875]=60'h00007E200040010;
        main_rom[1876]=60'hE4807E2000400C2; main_rom[1877]=60'hE4807E2000400C2; main_rom[1878]=60'hE4807E2000400C2; main_rom[1879]=60'hE4807E2000400C2;
        main_rom[1880]=60'h00007E200020010; main_rom[1881]=60'h00007E200040010; main_rom[1882]=60'h00007E200020010; main_rom[1883]=60'h00007E200040010;
        main_rom[1884]=60'h00007E200020010; main_rom[1885]=60'h00007E200040010; main_rom[1886]=60'h00007E200020010; main_rom[1887]=60'h00007E200040010;
        main_rom[1888]=60'hE4807E2000400C2; main_rom[1889]=60'hE4807E2000400C2; main_rom[1890]=60'hE4807E2000400C2; main_rom[1891]=60'hE4807E2000400C2;
        main_rom[1892]=60'hE4807E2000400C2; main_rom[1893]=60'hE4807E2000400C2; main_rom[1894]=60'hE4807E2000400C2; main_rom[1895]=60'hE4807E2000400C2;
        main_rom[1896]=60'h00007E200020010; main_rom[1897]=60'h00007E200040010; main_rom[1898]=60'h00007E200020010; main_rom[1899]=60'h00007E200040010;
        main_rom[1900]=60'hE4807E2000400C2; main_rom[1901]=60'hE4807E2000400C2; main_rom[1902]=60'hE4807E2000400C2; main_rom[1903]=60'hE4807E2000400C2;
        main_rom[1904]=60'hE4807E2000400C2; main_rom[1905]=60'hE4807E2000400C2; main_rom[1906]=60'hE4807E2000400C2; main_rom[1907]=60'hE4807E2000400C2;
        main_rom[1908]=60'hE4807E2000400C2; main_rom[1909]=60'hE4807E2000400C2; main_rom[1910]=60'hE4807E2000400C2; main_rom[1911]=60'hE4807E2000400C2;
        main_rom[1912]=60'h00007E200020010; main_rom[1913]=60'h00007E200040010; main_rom[1914]=60'h00007E200020010; main_rom[1915]=60'h00007E200040010;
        main_rom[1916]=60'hE4807E2000400C2; main_rom[1917]=60'hE4807E2000400C2; main_rom[1918]=60'hE4807E2000400C2; main_rom[1919]=60'hE4807E2000400C2;
        main_rom[1920]=60'h00007E200020010; main_rom[1921]=60'h00007E200040010; main_rom[1922]=60'h00007E200020010; main_rom[1923]=60'h00007E200040010;
        main_rom[1924]=60'hE4807E2000400C2; main_rom[1925]=60'hE4807E2000400C2; main_rom[1926]=60'hE4807E2000400C2; main_rom[1927]=60'hE4807E2000400C2;
        main_rom[1928]=60'hE4807E2000400C2; main_rom[1929]=60'hE4807E2000400C2; main_rom[1930]=60'hE4807E2000400C2; main_rom[1931]=60'hE4807E2000400C2;
        main_rom[1932]=60'h00007E200020010; main_rom[1933]=60'h00007E200040010; main_rom[1934]=60'h00007E200020010; main_rom[1935]=60'h00007E200040010;
        main_rom[1936]=60'h00007E200020010; main_rom[1937]=60'h00007E200040010; main_rom[1938]=60'h00007E200020010; main_rom[1939]=60'h00007E200040010;
        main_rom[1940]=60'hE4807E2000400C2; main_rom[1941]=60'hE4807E2000400C2; main_rom[1942]=60'hE4807E2000400C2; main_rom[1943]=60'hE4807E2000400C2;
        main_rom[1944]=60'h00007E200020010; main_rom[1945]=60'h00007E200040010; main_rom[1946]=60'h00007E200020010; main_rom[1947]=60'h00007E200040010;
        main_rom[1948]=60'h00007E200020010; main_rom[1949]=60'h00007E200040010; main_rom[1950]=60'h00007E200020010; main_rom[1951]=60'h00007E200040010;
        main_rom[1952]=60'hE4807E2000400C2; main_rom[1953]=60'hE4807E2000400C2; main_rom[1954]=60'hE4807E2000400C2; main_rom[1955]=60'hE4807E2000400C2;
        main_rom[1956]=60'hE4807E2000400C2; main_rom[1957]=60'hE4807E2000400C2; main_rom[1958]=60'hE4807E2000400C2; main_rom[1959]=60'hE4807E2000400C2;
        main_rom[1960]=60'h00007E200020010; main_rom[1961]=60'h00007E200040010; main_rom[1962]=60'h00007E200020010; main_rom[1963]=60'h00007E200040010;
        main_rom[1964]=60'hE4807E2000400C2; main_rom[1965]=60'hE4807E2000400C2; main_rom[1966]=60'hE4807E2000400C2; main_rom[1967]=60'hE4807E2000400C2;
        main_rom[1968]=60'hE4807E2000400C2; main_rom[1969]=60'hE4807E2000400C2; main_rom[1970]=60'hE4807E2000400C2; main_rom[1971]=60'hE4807E2000400C2;
        main_rom[1972]=60'hE4807E2000400C2; main_rom[1973]=60'hE4807E2000400C2; main_rom[1974]=60'hE4807E2000400C2; main_rom[1975]=60'hE4807E2000400C2;
        main_rom[1976]=60'h00007E200020010; main_rom[1977]=60'h00007E200040010; main_rom[1978]=60'h00007E200020010; main_rom[1979]=60'h00007E200040010;
        main_rom[1980]=60'hE4807E2000400C2; main_rom[1981]=60'hE4807E2000400C2; main_rom[1982]=60'hE4807E2000400C2; main_rom[1983]=60'hE4807E2000400C2;
        main_rom[1984]=60'h00007E200020010; main_rom[1985]=60'h00007E200040010; main_rom[1986]=60'h00007E200020010; main_rom[1987]=60'h00007E200040010;
        main_rom[1988]=60'hE4807E2000400C2; main_rom[1989]=60'hE4807E2000400C2; main_rom[1990]=60'hE4807E2000400C2; main_rom[1991]=60'hE4807E2000400C2;
        main_rom[1992]=60'hE4807E2000400C2; main_rom[1993]=60'hE4807E2000400C2; main_rom[1994]=60'hE4807E2000400C2; main_rom[1995]=60'hE4807E2000400C2;
        main_rom[1996]=60'hE4807E2000400C2; main_rom[1997]=60'hE4807E2000400C2; main_rom[1998]=60'hE4807E2000400C2; main_rom[1999]=60'hE4807E2000400C2;
        main_rom[2000]=60'h00007E200020010; main_rom[2001]=60'h00007E200040010; main_rom[2002]=60'h00007E200020010; main_rom[2003]=60'h00007E200040010;
        main_rom[2004]=60'hE4807E2000400C2; main_rom[2005]=60'hE4807E2000400C2; main_rom[2006]=60'hE4807E2000400C2; main_rom[2007]=60'hE4807E2000400C2;
        main_rom[2008]=60'h00007E200020010; main_rom[2009]=60'h00007E200040010; main_rom[2010]=60'h00007E200020010; main_rom[2011]=60'h00007E200040010;
        main_rom[2012]=60'h00007E200020010; main_rom[2013]=60'h00007E200040010; main_rom[2014]=60'h00007E200020010; main_rom[2015]=60'h00007E200040010;
        main_rom[2016]=60'hE4807E2000400C2; main_rom[2017]=60'hE4807E2000400C2; main_rom[2018]=60'hE4807E2000400C2; main_rom[2019]=60'hE4807E2000400C2;
        main_rom[2020]=60'hE4807E2000400C2; main_rom[2021]=60'hE4807E2000400C2; main_rom[2022]=60'hE4807E2000400C2; main_rom[2023]=60'hE4807E2000400C2;
        main_rom[2024]=60'hE4807E2000400C2; main_rom[2025]=60'hE4807E2000400C2; main_rom[2026]=60'hE4807E2000400C2; main_rom[2027]=60'hE4807E2000400C2;
        main_rom[2028]=60'h00007E200020010; main_rom[2029]=60'h00007E200040010; main_rom[2030]=60'h00007E200020010; main_rom[2031]=60'h00007E200040010;
        main_rom[2032]=60'hE4807E2000400C2; main_rom[2033]=60'hE4807E2000400C2; main_rom[2034]=60'hE4807E2000400C2; main_rom[2035]=60'hE4807E2000400C2;
        main_rom[2036]=60'hE4807E2000400C2; main_rom[2037]=60'hE4807E2000400C2; main_rom[2038]=60'hE4807E2000400C2; main_rom[2039]=60'hE4807E2000400C2;
        main_rom[2040]=60'hE4807E2000400C2; main_rom[2041]=60'hE4807E2000400C2; main_rom[2042]=60'hE4807E2000400C2; main_rom[2043]=60'hE4807E2000400C2;
        main_rom[2044]=60'h00007E200020010; main_rom[2045]=60'h00007E200040010; main_rom[2046]=60'h00007E200020010; main_rom[2047]=60'h00007E200040010;
        grp_rom[   0]=60'h0001CAA62010600; grp_rom[   1]=60'h0001CAA62010600; grp_rom[   2]=60'h80207E200010608; grp_rom[   3]=60'h80207E200010608;
        grp_rom[   4]=60'h00024AA62010800; grp_rom[   5]=60'h00024AA62010800; grp_rom[   6]=60'h80207E200010808; grp_rom[   7]=60'h80207E200010808;
        grp_rom[   8]=60'h0002CAA62010A00; grp_rom[   9]=60'h0002CAA62010A00; grp_rom[  10]=60'h80207E200010A08; grp_rom[  11]=60'h80207E200010A08;
        grp_rom[  12]=60'h00034AA62010C00; grp_rom[  13]=60'h00034AA62010C00; grp_rom[  14]=60'h80207E200010C08; grp_rom[  15]=60'h80207E200010C08;
        grp_rom[  16]=60'h0003CAA62010E00; grp_rom[  17]=60'h0003CAA62010E00; grp_rom[  18]=60'h80207E200010E08; grp_rom[  19]=60'h80207E200010E08;
        grp_rom[  20]=60'h00044AA62011000; grp_rom[  21]=60'h00044AA62011000; grp_rom[  22]=60'h80207E200011008; grp_rom[  23]=60'h80207E200011008;
        grp_rom[  24]=60'h0004CAA62011200; grp_rom[  25]=60'h0004CAA62011200; grp_rom[  26]=60'h80207E200011208; grp_rom[  27]=60'h80207E200011208;
        grp_rom[  28]=60'h00057EA62011400; grp_rom[  29]=60'h00057EA62011400; grp_rom[  30]=60'h00057FE66011400; grp_rom[  31]=60'h00057FE66011400;
        grp_rom[  32]=60'h0001CAA62020600; grp_rom[  33]=60'h0001CAA62040600; grp_rom[  34]=60'h80207E200020608; grp_rom[  35]=60'h80207E200040608;
        grp_rom[  36]=60'h00024AA62020800; grp_rom[  37]=60'h00024AA62040800; grp_rom[  38]=60'h80207E200020808; grp_rom[  39]=60'h80207E200040808;
        grp_rom[  40]=60'h0002CAA62020A00; grp_rom[  41]=60'h0002CAA62040A00; grp_rom[  42]=60'h80207E200020A08; grp_rom[  43]=60'h80207E200040A08;
        grp_rom[  44]=60'h00034AA62020C00; grp_rom[  45]=60'h00034AA62040C00; grp_rom[  46]=60'h80207E200020C08; grp_rom[  47]=60'h80207E200040C08;
        grp_rom[  48]=60'h0003CAA62020E00; grp_rom[  49]=60'h0003CAA62040E00; grp_rom[  50]=60'h80207E200020E08; grp_rom[  51]=60'h80207E200040E08;
        grp_rom[  52]=60'h00044AA62021000; grp_rom[  53]=60'h00044AA62041000; grp_rom[  54]=60'h80207E200021008; grp_rom[  55]=60'h80207E200041008;
        grp_rom[  56]=60'h0004CAA62021200; grp_rom[  57]=60'h0004CAA62041200; grp_rom[  58]=60'h80207E200021208; grp_rom[  59]=60'h80207E200041208;
        grp_rom[  60]=60'h00057EA62021400; grp_rom[  61]=60'h00057EA62041400; grp_rom[  62]=60'h00057FE66021400; grp_rom[  63]=60'h00057FE66041400;
        grp_rom[  64]=60'h0001CAA62010600; grp_rom[  65]=60'h0001CAA62010600; grp_rom[  66]=60'h80207E200010608; grp_rom[  67]=60'h80207E200010608;
        grp_rom[  68]=60'h00024AA62010800; grp_rom[  69]=60'h00024AA62010800; grp_rom[  70]=60'h80207E200010808; grp_rom[  71]=60'h80207E200010808;
        grp_rom[  72]=60'h0002CAA62010A00; grp_rom[  73]=60'h0002CAA62010A00; grp_rom[  74]=60'h80207E200010A08; grp_rom[  75]=60'h80207E200010A08;
        grp_rom[  76]=60'h00034AA62010C00; grp_rom[  77]=60'h00034AA62010C00; grp_rom[  78]=60'h80207E200010C08; grp_rom[  79]=60'h80207E200010C08;
        grp_rom[  80]=60'h0003CAA62010E00; grp_rom[  81]=60'h0003CAA62010E00; grp_rom[  82]=60'h80207E200010E08; grp_rom[  83]=60'h80207E200010E08;
        grp_rom[  84]=60'h00044AA62011000; grp_rom[  85]=60'h00044AA62011000; grp_rom[  86]=60'h80207E200011008; grp_rom[  87]=60'h80207E200011008;
        grp_rom[  88]=60'h0004CAA62011200; grp_rom[  89]=60'h0004CAA62011200; grp_rom[  90]=60'h80207E200011208; grp_rom[  91]=60'h80207E200011208;
        grp_rom[  92]=60'h00057EA62011400; grp_rom[  93]=60'h00057EA62011400; grp_rom[  94]=60'h00057FE66011400; grp_rom[  95]=60'h00057FE66011400;
        grp_rom[  96]=60'h0001CAA62020600; grp_rom[  97]=60'h0001CAA62040600; grp_rom[  98]=60'h80207E200020608; grp_rom[  99]=60'h80207E200040608;
        grp_rom[ 100]=60'h00024AA62020800; grp_rom[ 101]=60'h00024AA62040800; grp_rom[ 102]=60'h80207E200020808; grp_rom[ 103]=60'h80207E200040808;
        grp_rom[ 104]=60'h0002CAA62020A00; grp_rom[ 105]=60'h0002CAA62040A00; grp_rom[ 106]=60'h80207E200020A08; grp_rom[ 107]=60'h80207E200040A08;
        grp_rom[ 108]=60'h00034AA62020C00; grp_rom[ 109]=60'h00034AA62040C00; grp_rom[ 110]=60'h80207E200020C08; grp_rom[ 111]=60'h80207E200040C08;
        grp_rom[ 112]=60'h0003CAA62020E00; grp_rom[ 113]=60'h0003CAA62040E00; grp_rom[ 114]=60'h80207E200020E08; grp_rom[ 115]=60'h80207E200040E08;
        grp_rom[ 116]=60'h00044AA62021000; grp_rom[ 117]=60'h00044AA62041000; grp_rom[ 118]=60'h80207E200021008; grp_rom[ 119]=60'h80207E200041008;
        grp_rom[ 120]=60'h0004CAA62021200; grp_rom[ 121]=60'h0004CAA62041200; grp_rom[ 122]=60'h80207E200021208; grp_rom[ 123]=60'h80207E200041208;
        grp_rom[ 124]=60'h00057EA62021400; grp_rom[ 125]=60'h00057EA62041400; grp_rom[ 126]=60'h00057FE66021400; grp_rom[ 127]=60'h00057FE66041400;
        grp_rom[ 128]=60'h00014A340020000; grp_rom[ 129]=60'h00014A340040000; grp_rom[ 130]=60'h00017E348020000; grp_rom[ 131]=60'h00017E348020000;
        grp_rom[ 132]=60'h04014A340020000; grp_rom[ 133]=60'h04014A340040000; grp_rom[ 134]=60'h04017E348020000; grp_rom[ 135]=60'h04017E348020000;
        grp_rom[ 136]=60'h08014A340020000; grp_rom[ 137]=60'h08014A340040000; grp_rom[ 138]=60'h08017E348020000; grp_rom[ 139]=60'h08017E348020000;
        grp_rom[ 140]=60'h0C014A340020000; grp_rom[ 141]=60'h0C014A340040000; grp_rom[ 142]=60'h0C017E348020000; grp_rom[ 143]=60'h0C017E348020000;
        grp_rom[ 144]=60'h10014A340020000; grp_rom[ 145]=60'h10014A340040000; grp_rom[ 146]=60'h10017E348020000; grp_rom[ 147]=60'h10017E348020000;
        grp_rom[ 148]=60'h14014A340020000; grp_rom[ 149]=60'h14014A340040000; grp_rom[ 150]=60'h14017E348020000; grp_rom[ 151]=60'h14017E348020000;
        grp_rom[ 152]=60'h00007E200020010; grp_rom[ 153]=60'h00007E200040010; grp_rom[ 154]=60'h00007E200020010; grp_rom[ 155]=60'h00007E200040010;
        grp_rom[ 156]=60'h00007E200020010; grp_rom[ 157]=60'h00007E200040010; grp_rom[ 158]=60'h00007E200020010; grp_rom[ 159]=60'h00007E200040010;
        grp_rom[ 160]=60'h86807E200020000; grp_rom[ 161]=60'h86807E200020000; grp_rom[ 162]=60'h86807E200020000; grp_rom[ 163]=60'h86807E200020000;
        grp_rom[ 164]=60'h00007E200020010; grp_rom[ 165]=60'h00007E200040010; grp_rom[ 166]=60'h00007E200020010; grp_rom[ 167]=60'h00007E200040010;
        grp_rom[ 168]=60'h86807E200020000; grp_rom[ 169]=60'h86807E200020000; grp_rom[ 170]=60'h86807E200020000; grp_rom[ 171]=60'h86807E200020000;
        grp_rom[ 172]=60'h86807E200020000; grp_rom[ 173]=60'h86807E200020000; grp_rom[ 174]=60'h86807E200020000; grp_rom[ 175]=60'h86807E200020000;
        grp_rom[ 176]=60'h86807E200020000; grp_rom[ 177]=60'h86807E200020000; grp_rom[ 178]=60'h86807E200020000; grp_rom[ 179]=60'h86807E200020000;
        grp_rom[ 180]=60'h86807E200020000; grp_rom[ 181]=60'h86807E200020000; grp_rom[ 182]=60'h86807E200020000; grp_rom[ 183]=60'h86807E200020000;
        grp_rom[ 184]=60'h00007E200020010; grp_rom[ 185]=60'h00007E200040010; grp_rom[ 186]=60'h00007E200020010; grp_rom[ 187]=60'h00007E200040010;
        grp_rom[ 188]=60'h00007E200020010; grp_rom[ 189]=60'h00007E200040010; grp_rom[ 190]=60'h00007E200020010; grp_rom[ 191]=60'h00007E200040010;
        grp_rom[ 192]=60'h00014A2F4220000; grp_rom[ 193]=60'h00014A2F4240000; grp_rom[ 194]=60'h85C07E200020000; grp_rom[ 195]=60'h85C07E200040000;
        grp_rom[ 196]=60'h00007E200020010; grp_rom[ 197]=60'h00007E200040010; grp_rom[ 198]=60'h00007E200020010; grp_rom[ 199]=60'h00007E200040010;
        grp_rom[ 200]=60'h00007E200020010; grp_rom[ 201]=60'h00007E200040010; grp_rom[ 202]=60'h00007E200020010; grp_rom[ 203]=60'h00007E200040010;
        grp_rom[ 204]=60'h00007E200020010; grp_rom[ 205]=60'h00007E200040010; grp_rom[ 206]=60'h00007E200020010; grp_rom[ 207]=60'h00007E200040010;
        grp_rom[ 208]=60'h00007E200020010; grp_rom[ 209]=60'h00007E200040010; grp_rom[ 210]=60'h00007E200020010; grp_rom[ 211]=60'h00007E200040010;
        grp_rom[ 212]=60'h00007E200020010; grp_rom[ 213]=60'h00007E200040010; grp_rom[ 214]=60'h00007E200020010; grp_rom[ 215]=60'h00007E200040010;
        grp_rom[ 216]=60'h00007E200020010; grp_rom[ 217]=60'h00007E200040010; grp_rom[ 218]=60'h00007E200020010; grp_rom[ 219]=60'h00007E200040010;
        grp_rom[ 220]=60'h00007E200020010; grp_rom[ 221]=60'h00007E200040010; grp_rom[ 222]=60'h00007E200020010; grp_rom[ 223]=60'h00007E200040010;
        grp_rom[ 224]=60'h00284AA62012000; grp_rom[ 225]=60'h00284AA62012000; grp_rom[ 226]=60'h80807E200012000; grp_rom[ 227]=60'h80807E200012000;
        grp_rom[ 228]=60'h0028CAA62012200; grp_rom[ 229]=60'h0028CAA62012200; grp_rom[ 230]=60'h80807E200012200; grp_rom[ 231]=60'h80807E200012200;
        grp_rom[ 232]=60'h00294AA62012400; grp_rom[ 233]=60'h00294AA62012400; grp_rom[ 234]=60'h80807E200012400; grp_rom[ 235]=60'h80807E200012400;
        grp_rom[ 236]=60'h0029CAA62012600; grp_rom[ 237]=60'h0029CAA62012600; grp_rom[ 238]=60'h80807E200012600; grp_rom[ 239]=60'h80807E200012600;
        grp_rom[ 240]=60'h002A4AA62012800; grp_rom[ 241]=60'h002A4AA62012800; grp_rom[ 242]=60'h80807E200012800; grp_rom[ 243]=60'h80807E200012800;
        grp_rom[ 244]=60'h002ACAA62012A00; grp_rom[ 245]=60'h002ACAA62012A00; grp_rom[ 246]=60'h80807E200012A00; grp_rom[ 247]=60'h80807E200012A00;
        grp_rom[ 248]=60'h002A4AA62012800; grp_rom[ 249]=60'h002A4AA62012800; grp_rom[ 250]=60'h80807E200012800; grp_rom[ 251]=60'h80807E200012800;
        grp_rom[ 252]=60'h002B4AA62012C00; grp_rom[ 253]=60'h002B4AA62012C00; grp_rom[ 254]=60'h80807E200012C00; grp_rom[ 255]=60'h80807E200012C00;
        grp_rom[ 256]=60'h00284AA62022000; grp_rom[ 257]=60'h00284AA62042000; grp_rom[ 258]=60'h80807E200022000; grp_rom[ 259]=60'h80807E200042000;
        grp_rom[ 260]=60'h0028CAA62022200; grp_rom[ 261]=60'h0028CAA62042200; grp_rom[ 262]=60'h80807E200022200; grp_rom[ 263]=60'h80807E200042200;
        grp_rom[ 264]=60'h00294AA62022400; grp_rom[ 265]=60'h00294AA62042400; grp_rom[ 266]=60'h80807E200022400; grp_rom[ 267]=60'h80807E200042400;
        grp_rom[ 268]=60'h0029CAA62022600; grp_rom[ 269]=60'h0029CAA62042600; grp_rom[ 270]=60'h80807E200022600; grp_rom[ 271]=60'h80807E200042600;
        grp_rom[ 272]=60'h002A4AA62022800; grp_rom[ 273]=60'h002A4AA62042800; grp_rom[ 274]=60'h80807E200022800; grp_rom[ 275]=60'h80807E200042800;
        grp_rom[ 276]=60'h002ACAA62022A00; grp_rom[ 277]=60'h002ACAA62042A00; grp_rom[ 278]=60'h80807E200022A00; grp_rom[ 279]=60'h80807E200042A00;
        grp_rom[ 280]=60'h002A4AA62022800; grp_rom[ 281]=60'h002A4AA62042800; grp_rom[ 282]=60'h80807E200022800; grp_rom[ 283]=60'h80807E200042800;
        grp_rom[ 284]=60'h002B4AA62022C00; grp_rom[ 285]=60'h002B4AA62042C00; grp_rom[ 286]=60'h80807E200022C00; grp_rom[ 287]=60'h80807E200042C00;
        grp_rom[ 288]=60'h00014A260010000; grp_rom[ 289]=60'h00014A260010000; grp_rom[ 290]=60'h00017E268010000; grp_rom[ 291]=60'h00017E268010000;
        grp_rom[ 292]=60'h00007E200020010; grp_rom[ 293]=60'h00007E200040010; grp_rom[ 294]=60'h00007E200020010; grp_rom[ 295]=60'h00007E200040010;
        grp_rom[ 296]=60'h00007E200020010; grp_rom[ 297]=60'h00007E200040010; grp_rom[ 298]=60'h00007E200020010; grp_rom[ 299]=60'h00007E200040010;
        grp_rom[ 300]=60'h00007E200020010; grp_rom[ 301]=60'h00007E200040010; grp_rom[ 302]=60'h00007E200020010; grp_rom[ 303]=60'h00007E200040010;
        grp_rom[ 304]=60'h00007E200020010; grp_rom[ 305]=60'h00007E200040010; grp_rom[ 306]=60'h00007E200020010; grp_rom[ 307]=60'h00007E200040010;
        grp_rom[ 308]=60'h00007E200020010; grp_rom[ 309]=60'h00007E200040010; grp_rom[ 310]=60'h00007E200020010; grp_rom[ 311]=60'h00007E200040010;
        grp_rom[ 312]=60'h00007E200020010; grp_rom[ 313]=60'h00007E200040010; grp_rom[ 314]=60'h00007E200020010; grp_rom[ 315]=60'h00007E200040010;
        grp_rom[ 316]=60'h00007E200020010; grp_rom[ 317]=60'h00007E200040010; grp_rom[ 318]=60'h00007E200020010; grp_rom[ 319]=60'h00007E200040010;
        grp_rom[ 320]=60'h00014A260020000; grp_rom[ 321]=60'h00014A260040000; grp_rom[ 322]=60'h00017E268020000; grp_rom[ 323]=60'h00017E268040000;
        grp_rom[ 324]=60'h00007E200020010; grp_rom[ 325]=60'h00007E200040010; grp_rom[ 326]=60'h00007E200020010; grp_rom[ 327]=60'h00007E200040010;
        grp_rom[ 328]=60'h00007E200020010; grp_rom[ 329]=60'h00007E200040010; grp_rom[ 330]=60'h00007E200020010; grp_rom[ 331]=60'h00007E200040010;
        grp_rom[ 332]=60'h00007E200020010; grp_rom[ 333]=60'h00007E200040010; grp_rom[ 334]=60'h00007E200020010; grp_rom[ 335]=60'h00007E200040010;
        grp_rom[ 336]=60'h00007E200020010; grp_rom[ 337]=60'h00007E200040010; grp_rom[ 338]=60'h00007E200020010; grp_rom[ 339]=60'h00007E200040010;
        grp_rom[ 340]=60'h00007E200020010; grp_rom[ 341]=60'h00007E200040010; grp_rom[ 342]=60'h00007E200020010; grp_rom[ 343]=60'h00007E200040010;
        grp_rom[ 344]=60'h00007E200020010; grp_rom[ 345]=60'h00007E200040010; grp_rom[ 346]=60'h00007E200020010; grp_rom[ 347]=60'h00007E200040010;
        grp_rom[ 348]=60'h00007E200020010; grp_rom[ 349]=60'h00007E200040010; grp_rom[ 350]=60'h00007E200020010; grp_rom[ 351]=60'h00007E200040010;
        grp_rom[ 352]=60'h00284AB02012000; grp_rom[ 353]=60'h00284AB02012000; grp_rom[ 354]=60'h80807E200012000; grp_rom[ 355]=60'h80807E200012000;
        grp_rom[ 356]=60'h0028CAB02012200; grp_rom[ 357]=60'h0028CAB02012200; grp_rom[ 358]=60'h80807E200012200; grp_rom[ 359]=60'h80807E200012200;
        grp_rom[ 360]=60'h00294AB02012400; grp_rom[ 361]=60'h00294AB02012400; grp_rom[ 362]=60'h80807E200012400; grp_rom[ 363]=60'h80807E200012400;
        grp_rom[ 364]=60'h0029CAB02012600; grp_rom[ 365]=60'h0029CAB02012600; grp_rom[ 366]=60'h80807E200012600; grp_rom[ 367]=60'h80807E200012600;
        grp_rom[ 368]=60'h002A4AB02012800; grp_rom[ 369]=60'h002A4AB02012800; grp_rom[ 370]=60'h80807E200012800; grp_rom[ 371]=60'h80807E200012800;
        grp_rom[ 372]=60'h002ACAB02012A00; grp_rom[ 373]=60'h002ACAB02012A00; grp_rom[ 374]=60'h80807E200012A00; grp_rom[ 375]=60'h80807E200012A00;
        grp_rom[ 376]=60'h002A4AB02012800; grp_rom[ 377]=60'h002A4AB02012800; grp_rom[ 378]=60'h80807E200012800; grp_rom[ 379]=60'h80807E200012800;
        grp_rom[ 380]=60'h002B4AB02012C00; grp_rom[ 381]=60'h002B4AB02012C00; grp_rom[ 382]=60'h80807E200012C00; grp_rom[ 383]=60'h80807E200012C00;
        grp_rom[ 384]=60'h00284AB02022000; grp_rom[ 385]=60'h00284AB02042000; grp_rom[ 386]=60'h80807E200022000; grp_rom[ 387]=60'h80807E200042000;
        grp_rom[ 388]=60'h0028CAB02022200; grp_rom[ 389]=60'h0028CAB02042200; grp_rom[ 390]=60'h80807E200022200; grp_rom[ 391]=60'h80807E200042200;
        grp_rom[ 392]=60'h00294AB02022400; grp_rom[ 393]=60'h00294AB02042400; grp_rom[ 394]=60'h80807E200022400; grp_rom[ 395]=60'h80807E200042400;
        grp_rom[ 396]=60'h0029CAB02022600; grp_rom[ 397]=60'h0029CAB02042600; grp_rom[ 398]=60'h80807E200022600; grp_rom[ 399]=60'h80807E200042600;
        grp_rom[ 400]=60'h002A4AB02022800; grp_rom[ 401]=60'h002A4AB02042800; grp_rom[ 402]=60'h80807E200022800; grp_rom[ 403]=60'h80807E200042800;
        grp_rom[ 404]=60'h002ACAB02022A00; grp_rom[ 405]=60'h002ACAB02042A00; grp_rom[ 406]=60'h80807E200022A00; grp_rom[ 407]=60'h80807E200042A00;
        grp_rom[ 408]=60'h002A4AB02022800; grp_rom[ 409]=60'h002A4AB02042800; grp_rom[ 410]=60'h80807E200022800; grp_rom[ 411]=60'h80807E200042800;
        grp_rom[ 412]=60'h002B4AB02022C00; grp_rom[ 413]=60'h002B4AB02042C00; grp_rom[ 414]=60'h80807E200022C00; grp_rom[ 415]=60'h80807E200042C00;
        grp_rom[ 416]=60'h00284A822012000; grp_rom[ 417]=60'h00284A822012000; grp_rom[ 418]=60'h80807E200012000; grp_rom[ 419]=60'h80807E200012000;
        grp_rom[ 420]=60'h0028CA822012200; grp_rom[ 421]=60'h0028CA822012200; grp_rom[ 422]=60'h80807E200012200; grp_rom[ 423]=60'h80807E200012200;
        grp_rom[ 424]=60'h00294A822012400; grp_rom[ 425]=60'h00294A822012400; grp_rom[ 426]=60'h80807E200012400; grp_rom[ 427]=60'h80807E200012400;
        grp_rom[ 428]=60'h0029CA822012600; grp_rom[ 429]=60'h0029CA822012600; grp_rom[ 430]=60'h80807E200012600; grp_rom[ 431]=60'h80807E200012600;
        grp_rom[ 432]=60'h002A4A822012800; grp_rom[ 433]=60'h002A4A822012800; grp_rom[ 434]=60'h80807E200012800; grp_rom[ 435]=60'h80807E200012800;
        grp_rom[ 436]=60'h002ACA822012A00; grp_rom[ 437]=60'h002ACA822012A00; grp_rom[ 438]=60'h80807E200012A00; grp_rom[ 439]=60'h80807E200012A00;
        grp_rom[ 440]=60'h002A4A822012800; grp_rom[ 441]=60'h002A4A822012800; grp_rom[ 442]=60'h80807E200012800; grp_rom[ 443]=60'h80807E200012800;
        grp_rom[ 444]=60'h002B4A822012C00; grp_rom[ 445]=60'h002B4A822012C00; grp_rom[ 446]=60'h80807E200012C00; grp_rom[ 447]=60'h80807E200012C00;
        grp_rom[ 448]=60'h00284A822022000; grp_rom[ 449]=60'h00284A822042000; grp_rom[ 450]=60'h80807E200022000; grp_rom[ 451]=60'h80807E200042000;
        grp_rom[ 452]=60'h0028CA822022200; grp_rom[ 453]=60'h0028CA822042200; grp_rom[ 454]=60'h80807E200022200; grp_rom[ 455]=60'h80807E200042200;
        grp_rom[ 456]=60'h00294A822022400; grp_rom[ 457]=60'h00294A822042400; grp_rom[ 458]=60'h80807E200022400; grp_rom[ 459]=60'h80807E200042400;
        grp_rom[ 460]=60'h0029CA822022600; grp_rom[ 461]=60'h0029CA822042600; grp_rom[ 462]=60'h80807E200022600; grp_rom[ 463]=60'h80807E200042600;
        grp_rom[ 464]=60'h002A4A822022800; grp_rom[ 465]=60'h002A4A822042800; grp_rom[ 466]=60'h80807E200022800; grp_rom[ 467]=60'h80807E200042800;
        grp_rom[ 468]=60'h002ACA822022A00; grp_rom[ 469]=60'h002ACA822042A00; grp_rom[ 470]=60'h80807E200022A00; grp_rom[ 471]=60'h80807E200042A00;
        grp_rom[ 472]=60'h002A4A822022800; grp_rom[ 473]=60'h002A4A822042800; grp_rom[ 474]=60'h80807E200022800; grp_rom[ 475]=60'h80807E200042800;
        grp_rom[ 476]=60'h002B4A822022C00; grp_rom[ 477]=60'h002B4A822042C00; grp_rom[ 478]=60'h80807E200022C00; grp_rom[ 479]=60'h80807E200042C00;
        grp_rom[ 480]=60'hE4807E2000200A4; grp_rom[ 481]=60'hE4807E2000400A4; grp_rom[ 482]=60'hE4807E2000200A4; grp_rom[ 483]=60'hE4807E2000400A4;
        grp_rom[ 484]=60'hE4807E200020024; grp_rom[ 485]=60'hE4807E200040024; grp_rom[ 486]=60'hE4807E200020024; grp_rom[ 487]=60'hE4807E200040024;
        grp_rom[ 488]=60'hE4807E200020024; grp_rom[ 489]=60'hE4807E200040024; grp_rom[ 490]=60'hE4807E200020024; grp_rom[ 491]=60'hE4807E200040024;
        grp_rom[ 492]=60'hE4807E200020024; grp_rom[ 493]=60'hE4807E200040024; grp_rom[ 494]=60'hE4807E200020024; grp_rom[ 495]=60'hE4807E200040024;
        grp_rom[ 496]=60'hE4807E200020024; grp_rom[ 497]=60'hE4807E200040024; grp_rom[ 498]=60'hE5A07E2000200A4; grp_rom[ 499]=60'hE5A07E2000400A4;
        grp_rom[ 500]=60'hE4807E200020084; grp_rom[ 501]=60'hE4807E200040084; grp_rom[ 502]=60'hE4807E200020084; grp_rom[ 503]=60'hE4807E200040084;
        grp_rom[ 504]=60'hE4807E200020024; grp_rom[ 505]=60'hE4807E200040024; grp_rom[ 506]=60'hE4A07E2000200A4; grp_rom[ 507]=60'hE4A07E2000400A4;
        grp_rom[ 508]=60'hE4807E200020004; grp_rom[ 509]=60'hE4807E200040004; grp_rom[ 510]=60'hE4807E200020004; grp_rom[ 511]=60'hE4807E200040004;
        grp_rom[ 512]=60'hE4807E2000200A4; grp_rom[ 513]=60'hE4807E2000400A4; grp_rom[ 514]=60'hE4807E2000200A4; grp_rom[ 515]=60'hE4807E2000400A4;
        grp_rom[ 516]=60'hE4807E200020024; grp_rom[ 517]=60'hE4807E200040024; grp_rom[ 518]=60'hE4807E200020024; grp_rom[ 519]=60'hE4807E200040024;
        grp_rom[ 520]=60'hE4807E200020024; grp_rom[ 521]=60'hE4807E200040024; grp_rom[ 522]=60'hE4807E200020024; grp_rom[ 523]=60'hE4807E200040024;
        grp_rom[ 524]=60'hE4807E200020024; grp_rom[ 525]=60'hE4807E200040024; grp_rom[ 526]=60'hE4807E200020024; grp_rom[ 527]=60'hE4807E200040024;
        grp_rom[ 528]=60'hE4807E200020024; grp_rom[ 529]=60'hE4807E200040024; grp_rom[ 530]=60'hE4807E200020024; grp_rom[ 531]=60'hE4807E200040024;
        grp_rom[ 532]=60'hE4807E2000200E4; grp_rom[ 533]=60'hE4807E2000400E4; grp_rom[ 534]=60'hEA007E2000200E4; grp_rom[ 535]=60'hEA007E2000400E4;
        grp_rom[ 536]=60'hE4807E200020024; grp_rom[ 537]=60'hE4807E200040024; grp_rom[ 538]=60'hE4807E200020024; grp_rom[ 539]=60'hE4807E200040024;
        grp_rom[ 540]=60'hE4807E200020064; grp_rom[ 541]=60'hE4807E200040064; grp_rom[ 542]=60'hEA807E200020064; grp_rom[ 543]=60'hEA807E200040064;
        grp_rom[ 544]=60'hE4807E2000200C4; grp_rom[ 545]=60'hE4807E2000400C4; grp_rom[ 546]=60'hE4807E2000200C4; grp_rom[ 547]=60'hE4807E2000400C4;
        grp_rom[ 548]=60'hE4807E200020044; grp_rom[ 549]=60'hE4807E200040044; grp_rom[ 550]=60'hE4807E200020044; grp_rom[ 551]=60'hE4807E200040044;
        grp_rom[ 552]=60'hE4807E200020044; grp_rom[ 553]=60'hE4807E200040044; grp_rom[ 554]=60'hE4807E200020044; grp_rom[ 555]=60'hE4807E200040044;
        grp_rom[ 556]=60'hE4807E200020044; grp_rom[ 557]=60'hE4807E200040044; grp_rom[ 558]=60'hE4807E200020044; grp_rom[ 559]=60'hE4807E200040044;
        grp_rom[ 560]=60'hE4807E200020044; grp_rom[ 561]=60'hE4807E200040044; grp_rom[ 562]=60'hE5A07E2000200A4; grp_rom[ 563]=60'hE5A07E2000400A4;
        grp_rom[ 564]=60'hE4807E200020044; grp_rom[ 565]=60'hE4807E200040044; grp_rom[ 566]=60'hE4807E200020044; grp_rom[ 567]=60'hE4807E200040044;
        grp_rom[ 568]=60'hE4807E200020044; grp_rom[ 569]=60'hE4807E200040044; grp_rom[ 570]=60'hE4A07E2000200A4; grp_rom[ 571]=60'hE4A07E2000400A4;
        grp_rom[ 572]=60'hE4807E200020004; grp_rom[ 573]=60'hE4807E200040004; grp_rom[ 574]=60'hE4807E200020004; grp_rom[ 575]=60'hE4807E200040004;
        grp_rom[ 576]=60'hE4807E200020084; grp_rom[ 577]=60'hE4807E200040084; grp_rom[ 578]=60'hE4807E200020084; grp_rom[ 579]=60'hE4807E200040084;
        grp_rom[ 580]=60'hE4807E200020004; grp_rom[ 581]=60'hE4807E200040004; grp_rom[ 582]=60'hE4807E200020004; grp_rom[ 583]=60'hE4807E200040004;
        grp_rom[ 584]=60'hE4807E200020004; grp_rom[ 585]=60'hE4807E200040004; grp_rom[ 586]=60'hE4807E200020004; grp_rom[ 587]=60'hE4807E200040004;
        grp_rom[ 588]=60'hE4807E200020004; grp_rom[ 589]=60'hE4807E200040004; grp_rom[ 590]=60'hE4807E200020004; grp_rom[ 591]=60'hE4807E200040004;
        grp_rom[ 592]=60'hE4807E2000200E4; grp_rom[ 593]=60'hE4807E2000400E4; grp_rom[ 594]=60'hEA007E2000200E4; grp_rom[ 595]=60'hEA007E2000400E4;
        grp_rom[ 596]=60'hE4807E2000200C4; grp_rom[ 597]=60'hE4807E2000400C4; grp_rom[ 598]=60'hE4807E2000200C4; grp_rom[ 599]=60'hE4807E2000400C4;
        grp_rom[ 600]=60'hE4807E200020064; grp_rom[ 601]=60'hE4807E200040064; grp_rom[ 602]=60'hEA807E200020064; grp_rom[ 603]=60'hEA807E200040064;
        grp_rom[ 604]=60'hE4807E200020044; grp_rom[ 605]=60'hE4807E200040044; grp_rom[ 606]=60'hE4807E200020044; grp_rom[ 607]=60'hE4807E200040044;
        grp_rom[ 608]=60'h0005FEA62010000; grp_rom[ 609]=60'h0005FEA62010000; grp_rom[ 610]=60'h0005FFE66010000; grp_rom[ 611]=60'h0005FFE66010000;
        grp_rom[ 612]=60'h0005FEA62010000; grp_rom[ 613]=60'h0005FEA62010000; grp_rom[ 614]=60'h0005FFE66010000; grp_rom[ 615]=60'h0005FFE66010000;
        grp_rom[ 616]=60'h0007CAA00011E00; grp_rom[ 617]=60'h0007CAA00011E00; grp_rom[ 618]=60'h80207E200011E08; grp_rom[ 619]=60'h80207E200011E08;
        grp_rom[ 620]=60'h00074AA02011C00; grp_rom[ 621]=60'h00074AA02011C00; grp_rom[ 622]=60'h80207E200011C08; grp_rom[ 623]=60'h80207E200011C08;
        grp_rom[ 624]=60'h84807E200015200; grp_rom[ 625]=60'h84807E200015200; grp_rom[ 626]=60'h84807E200015200; grp_rom[ 627]=60'h84807E200015200;
        grp_rom[ 628]=60'h84807E200015400; grp_rom[ 629]=60'h84807E200015400; grp_rom[ 630]=60'h84807E200015400; grp_rom[ 631]=60'h84807E200015400;
        grp_rom[ 632]=60'h85207E200015600; grp_rom[ 633]=60'h85207E200015600; grp_rom[ 634]=60'h85207E200015600; grp_rom[ 635]=60'h85207E200015600;
        grp_rom[ 636]=60'h85207E200015800; grp_rom[ 637]=60'h85207E200015800; grp_rom[ 638]=60'h85207E200015800; grp_rom[ 639]=60'h85207E200015800;
        grp_rom[ 640]=60'h0005FEA62020000; grp_rom[ 641]=60'h0005FEA62040000; grp_rom[ 642]=60'h0005FFE66020000; grp_rom[ 643]=60'h0005FFE66040000;
        grp_rom[ 644]=60'h0005FEA62020000; grp_rom[ 645]=60'h0005FEA62040000; grp_rom[ 646]=60'h0005FFE66020000; grp_rom[ 647]=60'h0005FFE66040000;
        grp_rom[ 648]=60'h0007CAA00021E00; grp_rom[ 649]=60'h0007CAA00041E00; grp_rom[ 650]=60'h80207E200021E08; grp_rom[ 651]=60'h80207E200041E08;
        grp_rom[ 652]=60'h00074AA02021C00; grp_rom[ 653]=60'h00074AA02041C00; grp_rom[ 654]=60'h80207E200021C08; grp_rom[ 655]=60'h80207E200041C08;
        grp_rom[ 656]=60'h84807E200025200; grp_rom[ 657]=60'h84807E200045200; grp_rom[ 658]=60'h84807E200025200; grp_rom[ 659]=60'h84807E200045200;
        grp_rom[ 660]=60'h84807E200025400; grp_rom[ 661]=60'h84807E200045400; grp_rom[ 662]=60'h84807E200025400; grp_rom[ 663]=60'h84807E200045400;
        grp_rom[ 664]=60'h85207E200025600; grp_rom[ 665]=60'h85207E200045600; grp_rom[ 666]=60'h85207E200025600; grp_rom[ 667]=60'h85207E200045600;
        grp_rom[ 668]=60'h85207E200025800; grp_rom[ 669]=60'h85207E200045800; grp_rom[ 670]=60'h85207E200025800; grp_rom[ 671]=60'h85207E200045800;
        grp_rom[ 672]=60'h00064AA02011800; grp_rom[ 673]=60'h00064AA02011800; grp_rom[ 674]=60'h80207E200011808; grp_rom[ 675]=60'h80207E200011808;
        grp_rom[ 676]=60'h0006CAA02011A00; grp_rom[ 677]=60'h0006CAA02011A00; grp_rom[ 678]=60'h80207E200011A08; grp_rom[ 679]=60'h80207E200011A08;
        grp_rom[ 680]=60'h00007E200010010; grp_rom[ 681]=60'h00007E200010010; grp_rom[ 682]=60'h00007E200010010; grp_rom[ 683]=60'h00007E200010010;
        grp_rom[ 684]=60'h00007E200010010; grp_rom[ 685]=60'h00007E200010010; grp_rom[ 686]=60'h00007E200010010; grp_rom[ 687]=60'h00007E200010010;
        grp_rom[ 688]=60'h00007E200010010; grp_rom[ 689]=60'h00007E200010010; grp_rom[ 690]=60'h00007E200010010; grp_rom[ 691]=60'h00007E200010010;
        grp_rom[ 692]=60'h00007E200010010; grp_rom[ 693]=60'h00007E200010010; grp_rom[ 694]=60'h00007E200010010; grp_rom[ 695]=60'h00007E200010010;
        grp_rom[ 696]=60'h00007E200010010; grp_rom[ 697]=60'h00007E200010010; grp_rom[ 698]=60'h00007E200010010; grp_rom[ 699]=60'h00007E200010010;
        grp_rom[ 700]=60'h00007E200010010; grp_rom[ 701]=60'h00007E200010010; grp_rom[ 702]=60'h00007E200010010; grp_rom[ 703]=60'h00007E200010010;
        grp_rom[ 704]=60'h00064AA02021800; grp_rom[ 705]=60'h00064AA02041800; grp_rom[ 706]=60'h80207E200021808; grp_rom[ 707]=60'h80207E200041808;
        grp_rom[ 708]=60'h0006CAA02021A00; grp_rom[ 709]=60'h0006CAA02041A00; grp_rom[ 710]=60'h80207E200021A08; grp_rom[ 711]=60'h80207E200041A08;
        grp_rom[ 712]=60'h8EC07E200020000; grp_rom[ 713]=60'h8EC07E200040000; grp_rom[ 714]=60'h8EC07E200020000; grp_rom[ 715]=60'h8EC07E200040000;
        grp_rom[ 716]=60'h00007E200020010; grp_rom[ 717]=60'h00007E200040010; grp_rom[ 718]=60'hA0607E200020000; grp_rom[ 719]=60'hA0607E200040000;
        grp_rom[ 720]=60'h8F007E200020000; grp_rom[ 721]=60'h8F007E200040000; grp_rom[ 722]=60'h8F007E200020000; grp_rom[ 723]=60'h8F007E200040000;
        grp_rom[ 724]=60'h00007E200020010; grp_rom[ 725]=60'h00007E200040010; grp_rom[ 726]=60'h9BA07E200020000; grp_rom[ 727]=60'h9BA07E200040000;
        grp_rom[ 728]=60'h00017E2581A0000; grp_rom[ 729]=60'h00017E2581C0000; grp_rom[ 730]=60'h85807E200020000; grp_rom[ 731]=60'h85807E200040000;
        grp_rom[ 732]=60'h00007E200020010; grp_rom[ 733]=60'h00007E200040010; grp_rom[ 734]=60'h00007E200020010; grp_rom[ 735]=60'h00007E200040010;
        grp_rom[ 736]=60'h0119CA200020000; grp_rom[ 737]=60'h0119CA200040000; grp_rom[ 738]=60'h0119FE208020000; grp_rom[ 739]=60'h0119FE208020000;
        grp_rom[ 740]=60'h0179CA200020000; grp_rom[ 741]=60'h0179CA200040000; grp_rom[ 742]=60'h0179FE208020000; grp_rom[ 743]=60'h0179FE208020000;
        grp_rom[ 744]=60'h98E07E200020000; grp_rom[ 745]=60'h98E07E200020000; grp_rom[ 746]=60'h98E07E200020000; grp_rom[ 747]=60'h98E07E200020000;
        grp_rom[ 748]=60'h98E07E200020000; grp_rom[ 749]=60'h98E07E200020000; grp_rom[ 750]=60'h98E07E200020000; grp_rom[ 751]=60'h98E07E200020000;
        grp_rom[ 752]=60'h9A007E200020000; grp_rom[ 753]=60'h9A007E200020000; grp_rom[ 754]=60'h9A007E200020000; grp_rom[ 755]=60'h9A007E200020000;
        grp_rom[ 756]=60'h9A007E200020000; grp_rom[ 757]=60'h9A007E200020000; grp_rom[ 758]=60'h9A007E200020000; grp_rom[ 759]=60'h9A007E200020000;
        grp_rom[ 760]=60'h00007E200020010; grp_rom[ 761]=60'h00007E200020010; grp_rom[ 762]=60'h00007E200020010; grp_rom[ 763]=60'h00007E200020010;
        grp_rom[ 764]=60'h00007E200020010; grp_rom[ 765]=60'h00007E200020010; grp_rom[ 766]=60'h00007E200020010; grp_rom[ 767]=60'h00007E200020010;
        grp_rom[ 768]=60'h00007E200020010; grp_rom[ 769]=60'h00007E200040010; grp_rom[ 770]=60'h97A07E200020000; grp_rom[ 771]=60'h97A07E200040000;
        grp_rom[ 772]=60'h00007E200020010; grp_rom[ 773]=60'h00007E200040010; grp_rom[ 774]=60'h97A07E200020000; grp_rom[ 775]=60'h97A07E200040000;
        grp_rom[ 776]=60'h00007E200020010; grp_rom[ 777]=60'h00007E200040010; grp_rom[ 778]=60'h98407E200020000; grp_rom[ 779]=60'h98407E200040000;
        grp_rom[ 780]=60'h00007E200020010; grp_rom[ 781]=60'h00007E200040010; grp_rom[ 782]=60'h98407E200020000; grp_rom[ 783]=60'h98407E200040000;
        grp_rom[ 784]=60'h03D9CA200020000; grp_rom[ 785]=60'h03D9CA200040000; grp_rom[ 786]=60'h03D9FE208020000; grp_rom[ 787]=60'h03D9FE208020000;
        grp_rom[ 788]=60'h00007E200020010; grp_rom[ 789]=60'h00007E200040010; grp_rom[ 790]=60'h00007E200020010; grp_rom[ 791]=60'h00007E200040010;
        grp_rom[ 792]=60'h03DA7EA00020000; grp_rom[ 793]=60'h03DA7EA00020000; grp_rom[ 794]=60'h03DA7FE04020000; grp_rom[ 795]=60'h03DA7FE04020000;
        grp_rom[ 796]=60'h00007E200020010; grp_rom[ 797]=60'h00007E200040010; grp_rom[ 798]=60'h005BFFA00020000; grp_rom[ 799]=60'h005BFFA00040000;
        grp_rom[ 800]=60'h02D9CA200040000; grp_rom[ 801]=60'h02D9CA200040000; grp_rom[ 802]=60'h02D9CA200040000; grp_rom[ 803]=60'h02D9CA200040000;
        grp_rom[ 804]=60'h00007E200020010; grp_rom[ 805]=60'h00007E200040010; grp_rom[ 806]=60'h00007E200020010; grp_rom[ 807]=60'h00007E200040010;
        grp_rom[ 808]=60'h02D9CA200040000; grp_rom[ 809]=60'h02D9CA200040000; grp_rom[ 810]=60'h02D9CA200040000; grp_rom[ 811]=60'h02D9CA200040000;
        grp_rom[ 812]=60'h02D9CA200040000; grp_rom[ 813]=60'h02D9CA200040000; grp_rom[ 814]=60'h02D9CA200040000; grp_rom[ 815]=60'h02D9CA200040000;
        grp_rom[ 816]=60'h02D9CA200040000; grp_rom[ 817]=60'h02D9CA200040000; grp_rom[ 818]=60'h02D9CA200040000; grp_rom[ 819]=60'h02D9CA200040000;
        grp_rom[ 820]=60'h00007E200020010; grp_rom[ 821]=60'h00007E200040010; grp_rom[ 822]=60'h00007E200020010; grp_rom[ 823]=60'h00007E200040010;
        grp_rom[ 824]=60'h00007E200020010; grp_rom[ 825]=60'h00007E200040010; grp_rom[ 826]=60'h00007E200020010; grp_rom[ 827]=60'h00007E200040010;
        grp_rom[ 828]=60'h00007E200020010; grp_rom[ 829]=60'h00007E200040010; grp_rom[ 830]=60'h00007E200020010; grp_rom[ 831]=60'h00007E200040010;
        grp_rom[ 832]=60'h02DA7EA00040000; grp_rom[ 833]=60'h02DA7EA00040000; grp_rom[ 834]=60'h02DA7EA00040000; grp_rom[ 835]=60'h02DA7EA00040000;
        grp_rom[ 836]=60'h00007E200020010; grp_rom[ 837]=60'h00007E200040010; grp_rom[ 838]=60'h00007E200020010; grp_rom[ 839]=60'h00007E200040010;
        grp_rom[ 840]=60'h02DA7EA00040000; grp_rom[ 841]=60'h02DA7EA00040000; grp_rom[ 842]=60'h02DA7EA00040000; grp_rom[ 843]=60'h02DA7EA00040000;
        grp_rom[ 844]=60'h02DA7EA00040000; grp_rom[ 845]=60'h02DA7EA00040000; grp_rom[ 846]=60'h02DA7EA00040000; grp_rom[ 847]=60'h02DA7EA00040000;
        grp_rom[ 848]=60'h02DA7EA00040000; grp_rom[ 849]=60'h02DA7EA00040000; grp_rom[ 850]=60'h02DA7EA00040000; grp_rom[ 851]=60'h02DA7EA00040000;
        grp_rom[ 852]=60'h00007E200020010; grp_rom[ 853]=60'h00007E200040010; grp_rom[ 854]=60'h00007E200020010; grp_rom[ 855]=60'h00007E200040010;
        grp_rom[ 856]=60'h00007E200020010; grp_rom[ 857]=60'h00007E200040010; grp_rom[ 858]=60'h00007E200020010; grp_rom[ 859]=60'h00007E200040010;
        grp_rom[ 860]=60'h00007E200020010; grp_rom[ 861]=60'h00007E200040010; grp_rom[ 862]=60'h00007E200020010; grp_rom[ 863]=60'h00007E200040010;
        grp_rom[ 864]=60'h00007E200020010; grp_rom[ 865]=60'h00007E200040010; grp_rom[ 866]=60'h00007E200020010; grp_rom[ 867]=60'h00007E200040010;
        grp_rom[ 868]=60'h00007E200020010; grp_rom[ 869]=60'h00007E200040010; grp_rom[ 870]=60'h00007E200020010; grp_rom[ 871]=60'h00007E200040010;
        grp_rom[ 872]=60'hE4807E2000400C2; grp_rom[ 873]=60'hE4807E2000400C2; grp_rom[ 874]=60'h00007E200020010; grp_rom[ 875]=60'h00007E200040010;
        grp_rom[ 876]=60'h00007E200020010; grp_rom[ 877]=60'h00007E200040010; grp_rom[ 878]=60'h00007E200020010; grp_rom[ 879]=60'h00007E200040010;
        grp_rom[ 880]=60'hE4807E2000400C2; grp_rom[ 881]=60'hE4807E2000400C2; grp_rom[ 882]=60'h00007E200020010; grp_rom[ 883]=60'h00007E200040010;
        grp_rom[ 884]=60'h00007E200020010; grp_rom[ 885]=60'h00007E200040010; grp_rom[ 886]=60'h00007E200020010; grp_rom[ 887]=60'h00007E200040010;
        grp_rom[ 888]=60'hE4807E2000400C2; grp_rom[ 889]=60'hE4807E2000400C2; grp_rom[ 890]=60'h00007E200020010; grp_rom[ 891]=60'h00007E200040010;
        grp_rom[ 892]=60'h00007E200020010; grp_rom[ 893]=60'h00007E200040010; grp_rom[ 894]=60'h00007E200020010; grp_rom[ 895]=60'h00007E200040010;
        grp_rom[ 896]=60'h00007E200020010; grp_rom[ 897]=60'h00007E200040010; grp_rom[ 898]=60'h00007E200020010; grp_rom[ 899]=60'h00007E200040010;
        grp_rom[ 900]=60'h00007E200020010; grp_rom[ 901]=60'h00007E200040010; grp_rom[ 902]=60'h00007E200020010; grp_rom[ 903]=60'h00007E200040010;
        grp_rom[ 904]=60'hE4807E2000400C2; grp_rom[ 905]=60'hE4807E2000400C2; grp_rom[ 906]=60'h00007E200020010; grp_rom[ 907]=60'h00007E200040010;
        grp_rom[ 908]=60'h00007E200020010; grp_rom[ 909]=60'h00007E200040010; grp_rom[ 910]=60'h00007E200020010; grp_rom[ 911]=60'h00007E200040010;
        grp_rom[ 912]=60'hE4807E2000400C2; grp_rom[ 913]=60'hE4807E2000400C2; grp_rom[ 914]=60'h00007E200020010; grp_rom[ 915]=60'h00007E200040010;
        grp_rom[ 916]=60'h00007E200020010; grp_rom[ 917]=60'h00007E200040010; grp_rom[ 918]=60'h00007E200020010; grp_rom[ 919]=60'h00007E200040010;
        grp_rom[ 920]=60'hE4807E2000400C2; grp_rom[ 921]=60'hE4807E2000400C2; grp_rom[ 922]=60'h00007E200020010; grp_rom[ 923]=60'h00007E200040010;
        grp_rom[ 924]=60'h00007E200020010; grp_rom[ 925]=60'h00007E200040010; grp_rom[ 926]=60'h00007E200020010; grp_rom[ 927]=60'h00007E200040010;
        grp_rom[ 928]=60'h00007E200020010; grp_rom[ 929]=60'h00007E200040010; grp_rom[ 930]=60'h00007E200020010; grp_rom[ 931]=60'h00007E200040010;
        grp_rom[ 932]=60'h00007E200020010; grp_rom[ 933]=60'h00007E200040010; grp_rom[ 934]=60'h00007E200020010; grp_rom[ 935]=60'h00007E200040010;
        grp_rom[ 936]=60'hE4807E2000400C2; grp_rom[ 937]=60'hE4807E2000400C2; grp_rom[ 938]=60'h00007E200020010; grp_rom[ 939]=60'h00007E200040010;
        grp_rom[ 940]=60'h00007E200020010; grp_rom[ 941]=60'h00007E200040010; grp_rom[ 942]=60'h00007E200020010; grp_rom[ 943]=60'h00007E200040010;
        grp_rom[ 944]=60'h00007E200020010; grp_rom[ 945]=60'h00007E200040010; grp_rom[ 946]=60'h00007E200020010; grp_rom[ 947]=60'h00007E200040010;
        grp_rom[ 948]=60'h00007E200020010; grp_rom[ 949]=60'h00007E200040010; grp_rom[ 950]=60'h00007E200020010; grp_rom[ 951]=60'h00007E200040010;
        grp_rom[ 952]=60'hE4807E2000400C2; grp_rom[ 953]=60'hE4807E2000400C2; grp_rom[ 954]=60'h00007E200020010; grp_rom[ 955]=60'h00007E200040010;
        grp_rom[ 956]=60'h00007E200020010; grp_rom[ 957]=60'h00007E200040010; grp_rom[ 958]=60'h00007E200020010; grp_rom[ 959]=60'h00007E200040010;
        grp_rom[ 960]=60'h00007E200020010; grp_rom[ 961]=60'h00007E200040010; grp_rom[ 962]=60'h00007E200020010; grp_rom[ 963]=60'h00007E200040010;
        grp_rom[ 964]=60'h00007E200020010; grp_rom[ 965]=60'h00007E200040010; grp_rom[ 966]=60'h00007E200020010; grp_rom[ 967]=60'h00007E200040010;
        grp_rom[ 968]=60'h00007E200020010; grp_rom[ 969]=60'h00007E200040010; grp_rom[ 970]=60'h00007E200020010; grp_rom[ 971]=60'h00007E200040010;
        grp_rom[ 972]=60'h00007E200020010; grp_rom[ 973]=60'h00007E200040010; grp_rom[ 974]=60'h00007E200020010; grp_rom[ 975]=60'h00007E200040010;
        grp_rom[ 976]=60'h000CFEA62023200; grp_rom[ 977]=60'h000CFEA62043200; grp_rom[ 978]=60'h000CFFE66023200; grp_rom[ 979]=60'h000CFFE66043200;
        grp_rom[ 980]=60'h000D4AA62023400; grp_rom[ 981]=60'h000D4AA62043400; grp_rom[ 982]=60'h80207E200023408; grp_rom[ 983]=60'h80207E200043408;
        grp_rom[ 984]=60'h000DCAA62023600; grp_rom[ 985]=60'h000DCAA62043600; grp_rom[ 986]=60'h80207E200023608; grp_rom[ 987]=60'h80207E200043608;
        grp_rom[ 988]=60'h000E4AA62023800; grp_rom[ 989]=60'h000E4AA62043800; grp_rom[ 990]=60'h80207E200023808; grp_rom[ 991]=60'h80207E200043808;
        grp_rom[ 992]=60'h00007E200020010; grp_rom[ 993]=60'h00007E200040010; grp_rom[ 994]=60'h00007E200020010; grp_rom[ 995]=60'h00007E200040010;
        grp_rom[ 996]=60'h00007E200020010; grp_rom[ 997]=60'h00007E200040010; grp_rom[ 998]=60'h83807E200040008; grp_rom[ 999]=60'h83807E200040008;
        grp_rom[1000]=60'h00007E200020010; grp_rom[1001]=60'h00007E200040010; grp_rom[1002]=60'h00007E200020010; grp_rom[1003]=60'h00007E200040010;
        grp_rom[1004]=60'h00007E200020010; grp_rom[1005]=60'h00007E200040010; grp_rom[1006]=60'h00007E200020010; grp_rom[1007]=60'h00007E200040010;
        grp_rom[1008]=60'h00007E200020010; grp_rom[1009]=60'h00007E200040010; grp_rom[1010]=60'h00007E200020010; grp_rom[1011]=60'h00007E200040010;
        grp_rom[1012]=60'h00007E200020010; grp_rom[1013]=60'h00007E200040010; grp_rom[1014]=60'h00007E200020010; grp_rom[1015]=60'h00007E200040010;
        grp_rom[1016]=60'h00007E200020010; grp_rom[1017]=60'h00007E200040010; grp_rom[1018]=60'h00007E200020010; grp_rom[1019]=60'h00007E200040010;
        grp_rom[1020]=60'h00007E200020010; grp_rom[1021]=60'h00007E200040010; grp_rom[1022]=60'h00007E200020010; grp_rom[1023]=60'h00007E200040010;
    end

    always_ff @(posedge clk_cpu) begin
        if (rom_en_c) begin
            main_rom_q  <= main_rom[rom_main_addr_c];
            grp_rom_q   <= grp_rom[rom_grp_addr_c];
            pd_is_grp_q <= src_grp_c[5];
        end
    end

    wire [7:0] op         = pd_q.op;
    wire       is_0f      = pd_q.is_0f;
    wire [7:0] modrm_b    = pd_q.modrm_b;
    wire       need_modrm = pd_q.need_modrm;
    wire       is_mem     = pd_q.is_mem;
    wire       eff_seg_en = pd_q.eff_seg_en;
    wire [2:0] eff_seg    = pd_q.eff_seg;
    wire       def_ss     = pd_q.def_ss;
    wire       eff_lock   = pd_q.eff_lock;

    wire [59:0] rom_raw60_c = pd_is_grp_q ? grp_rom_q : main_rom_q;
    wire [63:0] rom_w_c     = {rom_raw60_c[59], 1'b0, rom_raw60_c[58:37], 1'b0,
                               rom_raw60_c[36:28], 1'b0, rom_raw60_c[27:26], 1'b0, rom_raw60_c[25:0]};

    logic         use_urom_c;
    logic [10:0]  urom_ent_c;
    uop_t         fast_uop_c;
    op_sz_e       opsz_c;
    logic         hi8_reg_c, hi8_rm_c;
    alu_op_e      rmw_alu_c;
    logic [3:0]   cc_c;
    logic         fault_ud_c;
    logic         is_fpu_c, is_mmx_c, is_fwait_c;
    fpu_mem_sz_e  fpu_msz_c;
    logic         fpu_mrd_c;

    always_comb begin
        logic [10:0] u_pay;
        logic        force_ss, is_bop, is_brm, lock_ok;
        logic [3:0]  ccfpu;

        use_urom_c = rom_w_c[63];
        u_pay      = rom_w_c[62:52];
        force_ss   = rom_w_c[30];
        is_bop     = rom_w_c[16];
        is_brm     = rom_w_c[15];
        ccfpu      = rom_w_c[8:5];
        lock_ok    = rom_w_c[3];
        is_fpu_c   = rom_w_c[2];
        is_mmx_c   = rom_w_c[1];
        is_fwait_c = rom_w_c[0];

        // Drive urom_ent_c directly from rom_w_c[62:52] (only consumed when dec_use_urom=1)
        // to eliminate M10K->LUT->M10K gating between decode ROMs and u_urom.
        urom_ent_c           = u_pay;
        fast_uop_c           = '0;
        fast_uop_c.u_end     = 1'b1;
        fast_uop_c.alu_op    = alu_op_e'(rom_w_c[51:46]);
        fast_uop_c.dst       = rom_w_c[45:41];
        fast_uop_c.src_a     = rom_w_c[40:36];
        fast_uop_c.src_b     = rom_w_c[35:31];
        fast_uop_c.seg_sel   = force_ss ? SEG_SS : (eff_seg_en ? eff_seg : (def_ss ? SEG_SS : SEG_DS));
        fast_uop_c.mem_op    = mem_op_e'(rom_w_c[29:27]);
        fast_uop_c.sz_mode   = 2'd0;
        fast_uop_c.flag_mode = rom_w_c[26:25];
        fast_uop_c.br_op     = br_op_e'(rom_w_c[24:22]);
        fast_uop_c.agu_mode  = agu_mode_e'(rom_w_c[21:19]);
        fast_uop_c.aux_op    = use_urom_c ? 4'd0 : u_pay[8:5];
        fast_uop_c.u_target  = 11'd0;
        fast_uop_c.u_imm     = use_urom_c ? 11'd0 : {6'd0, u_pay[4:0]};

        // Fast-path 1-uop UROM_FPU_OP (x87/MMX/FWAIT) & UROM_IMUL23 (0F AF, 69, 6B) on dec_fast_uop.
        if (use_urom_c && (u_pay == UROM_FPU_OP)) begin
            use_urom_c          = 1'b0;
            fast_uop_c.alu_op   = ALU_FPU_MMX;
            fast_uop_c.dst      = R_NONE;
            fast_uop_c.src_a    = R_EA;
            fast_uop_c.src_b    = R_INST_RM;
            fast_uop_c.mem_op   = MEM_NONE;
            fast_uop_c.agu_mode = AGU_INST_EA;
            fast_uop_c.aux_op   = 4'd0;
            fast_uop_c.u_imm    = 11'd0;
        end else if (use_urom_c && (u_pay == UROM_IMUL23)) begin
            use_urom_c           = 1'b0;
            fast_uop_c.alu_op    = ALU_MUL_S;
            fast_uop_c.dst       = R_INST_REG;
            fast_uop_c.src_a     = is_0f ? R_INST_REG : R_INST_IMM;
            fast_uop_c.src_b     = is_mem ? R_MEM : R_INST_RM;
            fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
            fast_uop_c.flag_mode = 2'd1;
            fast_uop_c.agu_mode  = AGU_INST_EA;
            fast_uop_c.aux_op    = 4'd0;
            fast_uop_c.u_imm     = 11'd0;
        end

        opsz_c    = (!is_0f && (op == 8'hDF) && !is_mem && (modrm_b == 8'hE0)) ? OSZ_16 : op_sz_e'(rom_w_c[18:17]);
        hi8_reg_c = (is_bop && need_modrm) ? modrm_b[5] : 1'b0;
        hi8_rm_c  = ((is_bop && need_modrm && !is_mem) || is_brm) ? modrm_b[2] : (!is_0f && (op[7:2] == 6'b101101));
        rmw_alu_c = alu_op_e'(rom_w_c[14:9]);
        cc_c      = (is_fpu_c || is_mmx_c) ? 4'd0 : ccfpu;
        fpu_msz_c = (is_fpu_c || is_mmx_c) ? fpu_mem_sz_e'(ccfpu[1:0]) : FPU_MEM_32;
        fpu_mrd_c = (is_fpu_c || is_mmx_c) ? ccfpu[2] : 1'b1;
        fault_ud_c = rom_w_c[4] || (eff_lock && !lock_ok);
    end

    wire inst_fault_pf = pd_q.fault_pf;
    wire inst_fault_gp = pd_q.fault_gp;
    wire inst_fault_ud = !inst_fault_pf && !inst_fault_gp && fault_ud_c;

    assign dec_valid       = pd_q.valid;
    assign dec_use_urom    = (!inst_fault_pf && !inst_fault_gp && !inst_fault_ud) ? use_urom_c : 1'b0;
    assign dec_urom_entry  = urom_ent_c;
    assign dec_fast_uop    = fast_uop_c;
    assign dec_eip         = pd_q.eip;
    assign dec_inst_len    = pd_q.inst_len;
    assign dec_opcode      = pd_q.op;
    assign dec_is_0f       = pd_q.is_0f;
    assign dec_modrm       = pd_q.modrm_b;
    assign dec_is_mem      = pd_q.is_mem;
    assign dec_base_reg    = pd_q.base_reg;
    assign dec_has_base    = pd_q.has_base;
    assign dec_idx_reg     = pd_q.idx_reg;
    assign dec_has_idx     = pd_q.has_idx;
    assign dec_scale       = pd_q.scale;
    assign dec_disp        = pd_q.disp_val;
    assign dec_imm         = pd_q.imm_val;
    assign dec_op32        = pd_q.eff_op32;
    assign dec_ad32        = pd_q.eff_ad32;
    assign dec_opsz        = opsz_c;
    assign dec_seg         = eff_seg_en ? eff_seg : (def_ss ? SEG_SS : SEG_DS);
    assign dec_rep         = pd_q.eff_rep;
    assign dec_lock        = (inst_fault_ud || inst_fault_gp || inst_fault_pf) ? 1'b0 : eff_lock;
    assign dec_hi8_reg     = hi8_reg_c;
    assign dec_hi8_rm      = hi8_rm_c;
    assign dec_rmw_alu     = rmw_alu_c;
    assign dec_cc          = cc_c;
    assign dec_pred_taken  = pd_q.pred_taken;
    assign dec_pred_target = pd_q.pred_target;
    assign dec_fault_ud    = inst_fault_ud;
    assign dec_fault_gp    = inst_fault_gp;
    assign dec_fault_pf    = inst_fault_pf;
    assign dec_pf_err      = pd_q.pf_err;
    assign dec_is_fpu      = is_fpu_c;
    assign dec_is_mmx      = is_mmx_c;
    assign dec_is_fwait    = is_fwait_c;
    assign dec_fpu_mem_sz  = fpu_msz_c;
    assign dec_fpu_mem_rd  = fpu_mrd_c;

endmodule
