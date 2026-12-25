// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 26-byte shift-down instruction queue + 2-stage D1A/D1B Family 5 (P55C) x86 decoder:
//   D1A: Prefix peeler, 16/32-bit ModR/M + SIB length/field extractor & queue pop -> pd_q
//   D1B: Fast-path single-cycle micro-op PLA & 2K x 64 M10K uROM entry-point dispatcher.
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Vol. 3).

module p55c_decode
    import cpu_p55c_pkg::*, p55c_fpu_mmx_pkg::*;
(
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         flush,
    input  logic         d1_stall_early,
    input  logic         d1_m2_need_hit,
    input  logic         d1_l1d_m1_hit,

    // Current mode defaults (from CS.D / CR0.PE / EFLAGS.VM)
    input  logic         default_32,
    input  logic         fusion_en_i,
    input  logic [3:0]   cs_base_lo4_i,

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
    input  logic [31:0]  iq_push_pf_vaddr,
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
    output logic [31:0]  dec_next_eip,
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
    output logic [15:0]  dec_imm_seg,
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
    output logic [31:0]  dec_pf_vaddr,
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
    logic [31:0]  iq_pf_vaddr_q;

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
    wire        peel_two_pfx = (iq_cnt_q >= 5'd2) && is_prefix_byte(win[0]) && is_prefix_byte(win[1]) && (pfx_cnt_q <= 4'd13);
    wire [3:0]  peel_amt_c   = peel_two_pfx ? 4'd2 : 4'd1;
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
    wire  [2:0]  m_len1 = calc_modrm_len(s1_ad32, win[2], win[3]);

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

        off0 = nm0 ? (4'd1 + {1'b0, m_len0}) : 4'd1;
        off1 = nm1 ? (4'd2 + {1'b0, m_len1}) : 4'd2;
        len0 = off0 + {1'b0, imm0};
        len1 = off1 + {1'b0, imm1};

        s1_need_modrm = s1_is_0f ? nm1  : nm0;
        s1_imm_bytes  = s1_is_0f ? imm1 : imm0;
        s1_imm_is_ptr = !s1_is_0f && ptr0;
        s1_imm_off    = s1_is_0f ? off1 : off0;
        cur_len       = s1_is_0f ? len1 : len0;
    end

    always_comb begin
        logic [31:0] disp_w32;
        logic [31:0] imm_w32;
        s1_modrm      = s1_is_0f ? win[2] : win[1];
        s1_sib        = s1_is_0f ? win[3] : win[2];
        s1_has_sib    = 1'b0;
        s1_is_mem     = 1'b0;
        s1_disp_bytes = 3'd0;
        s1_base_reg   = 3'd0;
        s1_has_base   = 1'b0;
        s1_idx_reg    = 3'd0;
        s1_has_idx    = 1'b0;
        s1_scale      = 2'd0;
        s1_def_ss     = 1'b0;

        if (s1_need_modrm && s1_modrm[7:6] != 2'b11) begin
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

        case (s1_disp_off[2:0])
            3'd1:    disp_w32 = iq_vec_q[8  +: 32];
            3'd2:    disp_w32 = iq_vec_q[16 +: 32];
            3'd3:    disp_w32 = iq_vec_q[24 +: 32];
            default: disp_w32 = iq_vec_q[32 +: 32];
        endcase
        case (s1_disp_bytes)
            3'd1:    s1_disp_val = {{24{disp_w32[7]}},  disp_w32[7:0]};
            3'd2:    s1_disp_val = {{16{disp_w32[15]}}, disp_w32[15:0]};
            3'd4:    s1_disp_val = disp_w32;
            default: s1_disp_val = 32'd0;
        endcase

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

        if (!s1_is_0f && (s1_op[7:2] == 6'b1010_00)) begin
            s1_disp_val = s1_ad32 ? iq_vec_q[8 +: 32] : {16'd0, iq_vec_q[8 +: 16]};
        end
    end

    // 2-stage logarithmic byte shifters: push shifts purely by registered iq_cnt_q,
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
    (* keep = 1 *) logic [4:0] iq_cnt_pop_c;
    (* keep = 1 *) logic       s1_pop_ovr_c;
    (* keep = 1 *) logic [3:0] s1_pop_ovr_len_c;

    always_comb begin
        logic [127:0] r4, r1, pmask, pchunk;
        logic [207:0] l4, push_at_cnt, p4;

        pop_amt_c = s1_pop_ovr_c ? s1_pop_ovr_len_c : cur_len;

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
        // Gate pchunk by do_iq_push (free in the r1 & pmask LUT) so merged_push_c == iq_vec_q
        // when !do_iq_push && !iq_zero_q; pops require !iq_zero_q and simul_pop_ok_c, removing the
        // 208-bit pre_pop 2:1 mux (~104 ALMs and 1 LUT level off pop_shifted_c).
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
        logic [31:0] next_eip;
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
        logic [15:0] imm_seg_val;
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
        logic [31:0] pf_vaddr;
    } predec_t;

    predec_t pd_q, pd_skid_q, d1a_pkt_c;
    logic    d1a_emit_c;

    wire [31:0] s1_start_eip    = (pfx_cnt_q != 4'd0) ? pfx_start_eip_q : iq_eip_q;
    wire [5:0]  iq_rem_with_pfx = iq_rem_with_pfx_q;
    wire [5:0]  iq_pre_budget_c = {1'b0, iq_cnt_q} - {1'b0, iq_pred_len_q};

    // Fast parallel D1A CMP/TEST (reg/imm) + Jcc rel8 detector (decoupled from ModR/M/SIB cur_len chain;
    // raw rel8 is forwarded in imm_seg_val[15:8] and added to registered next_eip in D2).
    wire        s1_mod11_c    = (win[1][7:6] == 2'b11);
    wire        s1_f_len2_c   = ((win[0][7:2] == 6'b0011_10) && s1_mod11_c) ||
                                (((win[0] == 8'h84) || (win[0] == 8'h85)) && s1_mod11_c) ||
                                (win[0] == 8'h3C) || (win[0] == 8'hA8);
    wire        s1_f_grp80_c  = ((win[0] == 8'h80) || (win[0] == 8'h83)) && (win[1][7:3] == 5'b11_111);
    wire        s1_f_grpf6_c  = (win[0] == 8'hF6) && (win[1][7:3] == 5'b11_000);
    wire        s1_f_ax_imm_c = (win[0] == 8'h3D) || (win[0] == 8'hA9);
    wire        s1_f_rm_imm_c = ((win[0] == 8'h81) && (win[1][7:3] == 5'b11_111)) ||
                                ((win[0] == 8'hF7) && (win[1][7:3] == 5'b11_000));
    wire        s1_f_len3_c   = s1_f_grp80_c || s1_f_grpf6_c || (!default_32 && s1_f_ax_imm_c);
    wire        s1_f_len4_c   = !default_32 && s1_f_rm_imm_c;
    wire        s1_f_len5_c   =  default_32 && s1_f_ax_imm_c;
    wire        s1_f_len6_c   =  default_32 && s1_f_rm_imm_c;

    logic [3:0] fused_body_len;
    logic [3:0] jcc_cc_c;
    logic [7:0] jcc_rel8_c;
    always_comb begin
        fused_body_len = 4'd4;
        jcc_cc_c       = win[2][3:0];
        jcc_rel8_c     = win[3];
        if (s1_f_len3_c) begin
            fused_body_len = 4'd5;
            jcc_cc_c       = win[3][3:0];
            jcc_rel8_c     = win[4];
        end else if (s1_f_len4_c) begin
            fused_body_len = 4'd6;
            jcc_cc_c       = win[4][3:0];
            jcc_rel8_c     = win[5];
        end else if (s1_f_len5_c) begin
            fused_body_len = 4'd7;
            jcc_cc_c       = win[5][3:0];
            jcc_rel8_c     = win[6];
        end else if (s1_f_len6_c) begin
            fused_body_len = 4'd8;
            jcc_cc_c       = win[6][3:0];
            jcc_rel8_c     = win[7];
        end
    end

    // Pre-evaluate per-length IQ/16B-window/BTB eligibility purely from registered IQ state
    // so s1_do_fuse and btb_mismatch_c never serialize fused_body_len comparators after win[0..6].
    wire fuse_env_ok_c = fusion_en_i && (cs_base_lo4_i == 4'd0) && (pfx_cnt_q == 4'd0) && !iq_pf_q && !iq_gp_q;
    function automatic logic fuse_len_slot_ok(input logic [4:0] flen, input logic [3:0] max_lo4);
        return fuse_env_ok_c && (iq_cnt_q >= flen) && (iq_eip_q[3:0] <= max_lo4) &&
               (!iq_pred_t_q ||
                ((iq_cnt_q == iq_pred_len_q) && (iq_cnt_q == flen)) ||
                ((iq_cnt_q > iq_pred_len_q) && !iq_pre_budget_c[5] && (iq_pre_budget_c[4:0] >= flen)));
    endfunction
    (* keep = 1 *) wire fuse_slot_ok_4 = fuse_len_slot_ok(5'd4, 4'd12);
    (* keep = 1 *) wire fuse_slot_ok_5 = fuse_len_slot_ok(5'd5, 4'd11);
    (* keep = 1 *) wire fuse_slot_ok_6 = fuse_len_slot_ok(5'd6, 4'd10);
    (* keep = 1 *) wire fuse_slot_ok_7 = fuse_len_slot_ok(5'd7, 4'd9);
    (* keep = 1 *) wire fuse_slot_ok_8 = fuse_len_slot_ok(5'd8, 4'd8);

    wire        s1_do_fuse       = (s1_f_len2_c && (win[2][7:4] == 4'h7) && fuse_slot_ok_4) ||
                                   (s1_f_len3_c && (win[3][7:4] == 4'h7) && fuse_slot_ok_5) ||
                                   (s1_f_len4_c && (win[4][7:4] == 4'h7) && fuse_slot_ok_6) ||
                                   (s1_f_len5_c && (win[5][7:4] == 4'h7) && fuse_slot_ok_7) ||
                                   (s1_f_len6_c && (win[6][7:4] == 4'h7) && fuse_slot_ok_8);
    assign      s1_pop_ovr_c     = peel_one_pfx || s1_do_fuse;
    assign      s1_pop_ovr_len_c = peel_one_pfx ? peel_amt_c : fused_body_len;
    wire [31:0] s1_pop_eip       = iq_eip_q + {28'd0, pop_amt_c};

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
    // Pre-compute candidate next iq_cnt values in parallel with s1_emit_len_ok_c so late do_emit_pop_c
    // drives only a 1-LUT final mux into iq_cnt_q instead of entering a 5-bit carry chain.
    (* keep = 1 *) wire [4:0] iq_cnt_push_c     = iq_cnt_q + iq_push_len;
    assign                    iq_cnt_pop_c      = iq_cnt_q - {1'b0, pop_amt_c};
    (* keep = 1 *) wire [4:0] iq_cnt_push_pop_c = iq_cnt_push_c - {1'b0, pop_amt_c};
    (* keep = 1 *) wire [5:0] iq_rem_push_c     = iq_rem_with_pfx_q + {1'b0, iq_push_len};
    (* maxfan = 64 *) wire d1_stall_c = d1_stall_early || (d1_m2_need_hit && !d1_l1d_m1_hit);
    (* keep = 1 *) wire btb_is_ex_c = (iq_rem_with_pfx == {1'b0, iq_pred_len_q}) && (iq_cnt_q != 5'd0);
    wire        btb_exact_raw_c   = !peel_one_pfx && btb_is_ex_c && (iq_cnt_q == {1'b0, cur_len});
    wire        btb_exact_c       = s1_do_fuse ? (iq_cnt_q == iq_pred_len_q) : btb_exact_raw_c;
    assign      btb_mismatch_c    = !peel_one_pfx && !s1_do_fuse && s1_mism_len_c[cur_len];
    assign      simul_pop_ok_c    = !do_iq_push ||
                                    ((iq_cnt_q != 5'd0) && !iq_pred_t_q && !iq_pf_q && !iq_gp_q &&
                                     !iq_push_fault_pf && !iq_push_fault_gp);
    (* keep = 1 *) wire s1_can_emit_c = simul_pop_ok_c && pd_ready && !dec_btb_recover_q && !peel_one_pfx;
    assign      do_peel_c         = simul_pop_ok_c && pd_ready && !dec_btb_recover_q && peel_one_pfx;
    assign      do_emit_pop_c     = s1_can_emit_c && (s1_do_fuse || s1_emit_len_ok_c[cur_len]);

    // Prevent Quartus from inferring slow LAB-wide |sclr on upper zero-filled IQ bytes [207:120];
    // on rst/flush iq_zero_q<=1 already invalidates iq_vec_q, so flush never needs to gate [207:120].
    (* keep = 1 *) wire         iq_vec_do_pop_c  = (do_peel_c || do_emit_pop_c);
    (* keep = 1 *) wire         iq_vec_do_push_c = do_iq_push && !iq_push_fault_pf && !iq_push_fault_gp;
    (* keep = 1 *) wire [207:120] iq_vec_hi_next_c = iq_vec_do_pop_c  ? pop_shifted_c[207:120] :
                                                     iq_vec_do_push_c ? merged_push_c[207:120] : iq_vec_q[207:120];
    always_ff @(posedge clk_cpu) begin
        iq_vec_q[207:120] <= iq_vec_hi_next_c;
    end

    always_comb begin
        d1a_emit_c            = pd_ready && !peel_one_pfx &&
                                !btb_mismatch_c && !dec_btb_recover_q &&
                                (do_emit_pop_c || (!do_iq_push && (iq_pf_q || iq_gp_q)));
        d1a_pkt_c             = '0;
        d1a_pkt_c.valid       = d1a_emit_c;
        d1a_pkt_c.eip         = s1_start_eip;
        d1a_pkt_c.next_eip    = s1_pop_eip;
        d1a_pkt_c.op          = s1_op;
        d1a_pkt_c.is_0f       = s1_is_0f;
        d1a_pkt_c.modrm_b     = s1_modrm;
        d1a_pkt_c.need_modrm  = s1_need_modrm;
        d1a_pkt_c.is_mem      = s1_is_mem;
        d1a_pkt_c.base_reg    = s1_base_reg;
        d1a_pkt_c.has_base    = s1_has_base;
        d1a_pkt_c.idx_reg     = s1_idx_reg;
        d1a_pkt_c.has_idx     = s1_has_idx;
        d1a_pkt_c.scale       = s1_scale;
        d1a_pkt_c.def_ss      = s1_def_ss;
        d1a_pkt_c.disp_val    = s1_disp_val;
        d1a_pkt_c.imm_val     = s1_imm_val;
        d1a_pkt_c.imm_seg_val = s1_do_fuse ? {jcc_rel8_c, 3'd0, 1'b1, jcc_cc_c} : s1_imm_seg_val;
        d1a_pkt_c.eff_op32    = s1_op32;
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
        d1a_pkt_c.pf_vaddr    = iq_pf_vaddr_q;
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            iq_zero_q         <= 1'b1;
            iq_cnt_q          <= 5'd0;
            iq_rem_with_pfx_q <= 6'd0;
            iq_eip_q          <= 32'd0;
            iq_pred_t_q       <= 1'b0;
            iq_pred_len_q     <= 5'd0;
            dec_btb_recover_q <= 1'b0;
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

            if (!pd_skid_q.valid) begin
                pd_skid_q <= d1a_pkt_c;
            end
            pd_skid_q.valid <= d1_stall_c && (pd_skid_q.valid || (pd_q.valid && d1a_emit_c));

            if (!d1_stall_c || !pd_q.valid) begin
                pd_q <= pd_skid_q.valid ? pd_skid_q : d1a_pkt_c;
            end
            pd_q.valid <= d1_stall_c ? (pd_q.valid || d1a_emit_c) : (pd_skid_q.valid || d1a_emit_c);

            // Prefix / instruction consume (can run simultaneously with non-faulting do_iq_push).
            if (do_peel_c) begin
                if (pfx_cnt_q == 4'd0) pfx_start_eip_q <= iq_eip_q;
                pfx_cnt_q <= pfx_cnt_q + peel_amt_c;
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
                if (peel_two_pfx) begin
                    if (win[1] == 8'hF0) pfx_lock_q <= 1'b1;
                    if ((win[1] == 8'hF2) || (win[1] == 8'hF3))
                        pfx_rep_q <= win[1][0] ? 2'd2 : 2'd1;
                    if ((win[1] == 8'h26) || (win[1] == 8'h2E) || (win[1] == 8'h36) ||
                        (win[1] == 8'h3E) || (win[1] == 8'h64) || (win[1] == 8'h65)) begin
                        pfx_seg_en_q <= 1'b1;
                        pfx_seg_q    <= win[1][6] ? (win[1][0] ? SEG_GS : SEG_FS) :
                                        (win[1][4] ? (win[1][3] ? SEG_DS : SEG_SS) :
                                                     (win[1][3] ? SEG_CS : SEG_ES));
                    end
                    if (win[1] == 8'h66) pfx_op_q <= 1'b1;
                    if (win[1] == 8'h67) pfx_ad_q <= 1'b1;
                end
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
                    iq_pred_tgt_q <= iq_push_pred_target;
                end
                iq_vec_q[119:0]   <= pop_shifted_c[119:0];
                iq_zero_q         <= 1'b0;
                iq_cnt_q          <= iq_cnt_push_pop_c;
                iq_rem_with_pfx_q <= do_peel_c ? iq_rem_push_c : {1'b0, iq_cnt_push_pop_c};
                iq_eip_q          <= s1_pop_eip;
            end else if (do_iq_push) begin
                if (iq_push_fault_pf) begin
                    iq_pf_q       <= 1'b1;
                    iq_pf_err_q   <= iq_push_pf_err;
                    iq_pf_vaddr_q <= iq_push_pf_vaddr;
                    if (iq_cnt_q == 5'd0) iq_eip_q <= iq_push_eip;
                end else if (iq_push_fault_gp) begin
                    iq_gp_q <= 1'b1;
                    if (iq_cnt_q == 5'd0) iq_eip_q <= iq_push_eip;
                end else begin
                    if (iq_cnt_q == 5'd0) iq_eip_q <= iq_push_eip;
                    if (iq_push_pred_taken) begin
                        iq_pred_t_q   <= 1'b1;
                        iq_pred_len_q <= {1'b0, iq_push_br_len};
                        iq_pred_tgt_q <= iq_push_pred_target;
                    end
                    iq_vec_q[119:0]   <= merged_push_c[119:0];
                    iq_zero_q         <= 1'b0;
                    iq_cnt_q          <= iq_cnt_push_c;
                    iq_rem_with_pfx_q <= iq_rem_push_c;
                end
            end else if (do_peel_c) begin
                iq_vec_q[119:0] <= pop_shifted_c[119:0];
                iq_cnt_q <= iq_cnt_pop_c;
                iq_eip_q <= s1_pop_eip;
            end else if (do_emit_pop_c) begin
                iq_vec_q[119:0]   <= pop_shifted_c[119:0];
                iq_cnt_q          <= iq_cnt_pop_c;
                iq_rem_with_pfx_q <= {1'b0, iq_cnt_pop_c};
                if (iq_pred_t_q && btb_exact_c) begin
                    iq_pred_t_q <= 1'b0;
                    iq_eip_q    <= iq_pred_tgt_q;
                end else begin
                    iq_eip_q    <= s1_pop_eip;
                end
            end else if (pd_ready && !dec_btb_recover_q) begin
                if (btb_mismatch_c) begin
                    dec_btb_recover_q   <= 1'b1;
                    dec_btb_redir_eip_q <= s1_start_eip;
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
                    iq_eip_q            <= s1_start_eip;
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

    (* romstyle = "M10K" *) logic [63:0] main_rom [0:2047];
    (* romstyle = "M10K" *) logic [63:0] grp_rom  [0:1023];
    logic [63:0] main_rom_q;
    logic [63:0] grp_rom_q;
    logic        pd_is_grp_q;

    initial begin
        main_rom[   0]=64'h0000E52882010600; main_rom[   1]=64'h0000E52882010600; main_rom[   2]=64'h80403F0800010608; main_rom[   3]=64'h80403F0800010608;
        main_rom[   4]=64'h0000E52882020600; main_rom[   5]=64'h0000E52882040600; main_rom[   6]=64'h80403F0800020608; main_rom[   7]=64'h80403F0800040608;
        main_rom[   8]=64'h0000E31902010000; main_rom[   9]=64'h0000E31902010000; main_rom[  10]=64'h0000E31B8A010000; main_rom[  11]=64'h0000E31B8A010000;
        main_rom[  12]=64'h0000E31902020000; main_rom[  13]=64'h0000E31902040000; main_rom[  14]=64'h0000E31B8A020000; main_rom[  15]=64'h0000E31B8A040000;
        main_rom[  16]=64'h0000C00982010000; main_rom[  17]=64'h0000C00982010000; main_rom[  18]=64'h0000C00982010000; main_rom[  19]=64'h0000C00982010000;
        main_rom[  20]=64'h0000C00982020000; main_rom[  21]=64'h0000C00982040000; main_rom[  22]=64'h0000C00982020000; main_rom[  23]=64'h0000C00982040000;
        main_rom[  24]=64'h89C03F0800020000; main_rom[  25]=64'h89C03F0800040000; main_rom[  26]=64'h89C03F0800020000; main_rom[  27]=64'h89C03F0800040000;
        main_rom[  28]=64'h8A403F0800020000; main_rom[  29]=64'h8A403F0800040000; main_rom[  30]=64'h8A403F0800020000; main_rom[  31]=64'h8A403F0800040000;
        main_rom[  32]=64'h0001252882010800; main_rom[  33]=64'h0001252882010800; main_rom[  34]=64'h80403F0800010808; main_rom[  35]=64'h80403F0800010808;
        main_rom[  36]=64'h0001252882020800; main_rom[  37]=64'h0001252882040800; main_rom[  38]=64'h80403F0800020808; main_rom[  39]=64'h80403F0800040808;
        main_rom[  40]=64'h0001231902010000; main_rom[  41]=64'h0001231902010000; main_rom[  42]=64'h0001231B8A010000; main_rom[  43]=64'h0001231B8A010000;
        main_rom[  44]=64'h0001231902020000; main_rom[  45]=64'h0001231902040000; main_rom[  46]=64'h0001231B8A020000; main_rom[  47]=64'h0001231B8A040000;
        main_rom[  48]=64'h0001000982010000; main_rom[  49]=64'h0001000982010000; main_rom[  50]=64'h0001000982010000; main_rom[  51]=64'h0001000982010000;
        main_rom[  52]=64'h0001000982020000; main_rom[  53]=64'h0001000982040000; main_rom[  54]=64'h0001000982020000; main_rom[  55]=64'h0001000982040000;
        main_rom[  56]=64'h89C03F0800020000; main_rom[  57]=64'h89C03F0800040000; main_rom[  58]=64'h89C03F0800020000; main_rom[  59]=64'h89C03F0800040000;
        main_rom[  60]=64'h00003F0800020010; main_rom[  61]=64'h00003F0800040010; main_rom[  62]=64'h00003F0800020010; main_rom[  63]=64'h00003F0800040010;
        main_rom[  64]=64'h0001652882010A00; main_rom[  65]=64'h0001652882010A00; main_rom[  66]=64'h80403F0800010A08; main_rom[  67]=64'h80403F0800010A08;
        main_rom[  68]=64'h0001652882020A00; main_rom[  69]=64'h0001652882040A00; main_rom[  70]=64'h80403F0800020A08; main_rom[  71]=64'h80403F0800040A08;
        main_rom[  72]=64'h0001631902010000; main_rom[  73]=64'h0001631902010000; main_rom[  74]=64'h0001631B8A010000; main_rom[  75]=64'h0001631B8A010000;
        main_rom[  76]=64'h0001631902020000; main_rom[  77]=64'h0001631902040000; main_rom[  78]=64'h0001631B8A020000; main_rom[  79]=64'h0001631B8A040000;
        main_rom[  80]=64'h0001400982010000; main_rom[  81]=64'h0001400982010000; main_rom[  82]=64'h0001400982010000; main_rom[  83]=64'h0001400982010000;
        main_rom[  84]=64'h0001400982020000; main_rom[  85]=64'h0001400982040000; main_rom[  86]=64'h0001400982020000; main_rom[  87]=64'h0001400982040000;
        main_rom[  88]=64'h89C03F0800020000; main_rom[  89]=64'h89C03F0800040000; main_rom[  90]=64'h89C03F0800020000; main_rom[  91]=64'h89C03F0800040000;
        main_rom[  92]=64'h8A403F0800020000; main_rom[  93]=64'h8A403F0800040000; main_rom[  94]=64'h8A403F0800020000; main_rom[  95]=64'h8A403F0800040000;
        main_rom[  96]=64'h0001A52882010C00; main_rom[  97]=64'h0001A52882010C00; main_rom[  98]=64'h80403F0800010C08; main_rom[  99]=64'h80403F0800010C08;
        main_rom[ 100]=64'h0001A52882020C00; main_rom[ 101]=64'h0001A52882040C00; main_rom[ 102]=64'h80403F0800020C08; main_rom[ 103]=64'h80403F0800040C08;
        main_rom[ 104]=64'h0001A31902010000; main_rom[ 105]=64'h0001A31902010000; main_rom[ 106]=64'h0001A31B8A010000; main_rom[ 107]=64'h0001A31B8A010000;
        main_rom[ 108]=64'h0001A31902020000; main_rom[ 109]=64'h0001A31902040000; main_rom[ 110]=64'h0001A31B8A020000; main_rom[ 111]=64'h0001A31B8A040000;
        main_rom[ 112]=64'h0001800982010000; main_rom[ 113]=64'h0001800982010000; main_rom[ 114]=64'h0001800982010000; main_rom[ 115]=64'h0001800982010000;
        main_rom[ 116]=64'h0001800982020000; main_rom[ 117]=64'h0001800982040000; main_rom[ 118]=64'h0001800982020000; main_rom[ 119]=64'h0001800982040000;
        main_rom[ 120]=64'h89C03F0800020000; main_rom[ 121]=64'h89C03F0800040000; main_rom[ 122]=64'h89C03F0800020000; main_rom[ 123]=64'h89C03F0800040000;
        main_rom[ 124]=64'h8A403F0800020000; main_rom[ 125]=64'h8A403F0800040000; main_rom[ 126]=64'h8A403F0800020000; main_rom[ 127]=64'h8A403F0800040000;
        main_rom[ 128]=64'h0001E52882010E00; main_rom[ 129]=64'h0001E52882010E00; main_rom[ 130]=64'h80403F0800010E08; main_rom[ 131]=64'h80403F0800010E08;
        main_rom[ 132]=64'h0001E52882020E00; main_rom[ 133]=64'h0001E52882040E00; main_rom[ 134]=64'h80403F0800020E08; main_rom[ 135]=64'h80403F0800040E08;
        main_rom[ 136]=64'h0001E31902010000; main_rom[ 137]=64'h0001E31902010000; main_rom[ 138]=64'h0001E31B8A010000; main_rom[ 139]=64'h0001E31B8A010000;
        main_rom[ 140]=64'h0001E31902020000; main_rom[ 141]=64'h0001E31902040000; main_rom[ 142]=64'h0001E31B8A020000; main_rom[ 143]=64'h0001E31B8A040000;
        main_rom[ 144]=64'h0001C00982010000; main_rom[ 145]=64'h0001C00982010000; main_rom[ 146]=64'h0001C00982010000; main_rom[ 147]=64'h0001C00982010000;
        main_rom[ 148]=64'h0001C00982020000; main_rom[ 149]=64'h0001C00982040000; main_rom[ 150]=64'h0001C00982020000; main_rom[ 151]=64'h0001C00982040000;
        main_rom[ 152]=64'h00003F0800020010; main_rom[ 153]=64'h00003F0800040010; main_rom[ 154]=64'h00003F0800020010; main_rom[ 155]=64'h00003F0800040010;
        main_rom[ 156]=64'h0009400802020000; main_rom[ 157]=64'h0009400802040000; main_rom[ 158]=64'h0009400802020000; main_rom[ 159]=64'h0009400802040000;
        main_rom[ 160]=64'h0002252882011000; main_rom[ 161]=64'h0002252882011000; main_rom[ 162]=64'h80403F0800011008; main_rom[ 163]=64'h80403F0800011008;
        main_rom[ 164]=64'h0002252882021000; main_rom[ 165]=64'h0002252882041000; main_rom[ 166]=64'h80403F0800021008; main_rom[ 167]=64'h80403F0800041008;
        main_rom[ 168]=64'h0002231902010000; main_rom[ 169]=64'h0002231902010000; main_rom[ 170]=64'h0002231B8A010000; main_rom[ 171]=64'h0002231B8A010000;
        main_rom[ 172]=64'h0002231902020000; main_rom[ 173]=64'h0002231902040000; main_rom[ 174]=64'h0002231B8A020000; main_rom[ 175]=64'h0002231B8A040000;
        main_rom[ 176]=64'h0002000982010000; main_rom[ 177]=64'h0002000982010000; main_rom[ 178]=64'h0002000982010000; main_rom[ 179]=64'h0002000982010000;
        main_rom[ 180]=64'h0002000982020000; main_rom[ 181]=64'h0002000982040000; main_rom[ 182]=64'h0002000982020000; main_rom[ 183]=64'h0002000982040000;
        main_rom[ 184]=64'h00003F0800020010; main_rom[ 185]=64'h00003F0800040010; main_rom[ 186]=64'h00003F0800020010; main_rom[ 187]=64'h00003F0800040010;
        main_rom[ 188]=64'h0009800802020000; main_rom[ 189]=64'h0009800802040000; main_rom[ 190]=64'h0009800802020000; main_rom[ 191]=64'h0009800802040000;
        main_rom[ 192]=64'h0002652882011200; main_rom[ 193]=64'h0002652882011200; main_rom[ 194]=64'h80403F0800011208; main_rom[ 195]=64'h80403F0800011208;
        main_rom[ 196]=64'h0002652882021200; main_rom[ 197]=64'h0002652882041200; main_rom[ 198]=64'h80403F0800021208; main_rom[ 199]=64'h80403F0800041208;
        main_rom[ 200]=64'h0002631902010000; main_rom[ 201]=64'h0002631902010000; main_rom[ 202]=64'h0002631B8A010000; main_rom[ 203]=64'h0002631B8A010000;
        main_rom[ 204]=64'h0002631902020000; main_rom[ 205]=64'h0002631902040000; main_rom[ 206]=64'h0002631B8A020000; main_rom[ 207]=64'h0002631B8A040000;
        main_rom[ 208]=64'h0002400982010000; main_rom[ 209]=64'h0002400982010000; main_rom[ 210]=64'h0002400982010000; main_rom[ 211]=64'h0002400982010000;
        main_rom[ 212]=64'h0002400982020000; main_rom[ 213]=64'h0002400982040000; main_rom[ 214]=64'h0002400982020000; main_rom[ 215]=64'h0002400982040000;
        main_rom[ 216]=64'h00003F0800020010; main_rom[ 217]=64'h00003F0800040010; main_rom[ 218]=64'h00003F0800020010; main_rom[ 219]=64'h00003F0800040010;
        main_rom[ 220]=64'h0009C00802020000; main_rom[ 221]=64'h0009C00802040000; main_rom[ 222]=64'h0009C00802020000; main_rom[ 223]=64'h0009C00802040000;
        main_rom[ 224]=64'h0002BF2882011400; main_rom[ 225]=64'h0002BF2882011400; main_rom[ 226]=64'h0002BF788A011400; main_rom[ 227]=64'h0002BF788A011400;
        main_rom[ 228]=64'h0002BF2882021400; main_rom[ 229]=64'h0002BF2882041400; main_rom[ 230]=64'h0002BF788A021400; main_rom[ 231]=64'h0002BF788A041400;
        main_rom[ 232]=64'h0002BF1902010000; main_rom[ 233]=64'h0002BF1902010000; main_rom[ 234]=64'h0002BF1B8A010000; main_rom[ 235]=64'h0002BF1B8A010000;
        main_rom[ 236]=64'h0002BF1902020000; main_rom[ 237]=64'h0002BF1902040000; main_rom[ 238]=64'h0002BF1B8A020000; main_rom[ 239]=64'h0002BF1B8A040000;
        main_rom[ 240]=64'h0002BE0982010000; main_rom[ 241]=64'h0002BE0982010000; main_rom[ 242]=64'h0002BE0982010000; main_rom[ 243]=64'h0002BE0982010000;
        main_rom[ 244]=64'h0002BE0982020000; main_rom[ 245]=64'h0002BE0982040000; main_rom[ 246]=64'h0002BE0982020000; main_rom[ 247]=64'h0002BE0982040000;
        main_rom[ 248]=64'h00003F0800020010; main_rom[ 249]=64'h00003F0800040010; main_rom[ 250]=64'h00003F0800020010; main_rom[ 251]=64'h00003F0800040010;
        main_rom[ 252]=64'h000A000802020000; main_rom[ 253]=64'h000A000802040000; main_rom[ 254]=64'h000A000802020000; main_rom[ 255]=64'h000A000802040000;
        main_rom[ 256]=64'h0003000802020000; main_rom[ 257]=64'h0003000802040000; main_rom[ 258]=64'h0003000802020000; main_rom[ 259]=64'h0003000802040000;
        main_rom[ 260]=64'h0003021802020000; main_rom[ 261]=64'h0003021802040000; main_rom[ 262]=64'h0003021802020000; main_rom[ 263]=64'h0003021802040000;
        main_rom[ 264]=64'h0003042802020000; main_rom[ 265]=64'h0003042802040000; main_rom[ 266]=64'h0003042802020000; main_rom[ 267]=64'h0003042802040000;
        main_rom[ 268]=64'h0003063802020000; main_rom[ 269]=64'h0003063802040000; main_rom[ 270]=64'h0003063802020000; main_rom[ 271]=64'h0003063802040000;
        main_rom[ 272]=64'h0003084802020000; main_rom[ 273]=64'h0003084802040000; main_rom[ 274]=64'h0003084802020000; main_rom[ 275]=64'h0003084802040000;
        main_rom[ 276]=64'h00030A5802020000; main_rom[ 277]=64'h00030A5802040000; main_rom[ 278]=64'h00030A5802020000; main_rom[ 279]=64'h00030A5802040000;
        main_rom[ 280]=64'h00030C6802020000; main_rom[ 281]=64'h00030C6802040000; main_rom[ 282]=64'h00030C6802020000; main_rom[ 283]=64'h00030C6802040000;
        main_rom[ 284]=64'h00030E7802020000; main_rom[ 285]=64'h00030E7802040000; main_rom[ 286]=64'h00030E7802020000; main_rom[ 287]=64'h00030E7802040000;
        main_rom[ 288]=64'h0003400802020000; main_rom[ 289]=64'h0003400802040000; main_rom[ 290]=64'h0003400802020000; main_rom[ 291]=64'h0003400802040000;
        main_rom[ 292]=64'h0003421802020000; main_rom[ 293]=64'h0003421802040000; main_rom[ 294]=64'h0003421802020000; main_rom[ 295]=64'h0003421802040000;
        main_rom[ 296]=64'h0003442802020000; main_rom[ 297]=64'h0003442802040000; main_rom[ 298]=64'h0003442802020000; main_rom[ 299]=64'h0003442802040000;
        main_rom[ 300]=64'h0003463802020000; main_rom[ 301]=64'h0003463802040000; main_rom[ 302]=64'h0003463802020000; main_rom[ 303]=64'h0003463802040000;
        main_rom[ 304]=64'h0003484802020000; main_rom[ 305]=64'h0003484802040000; main_rom[ 306]=64'h0003484802020000; main_rom[ 307]=64'h0003484802040000;
        main_rom[ 308]=64'h00034A5802020000; main_rom[ 309]=64'h00034A5802040000; main_rom[ 310]=64'h00034A5802020000; main_rom[ 311]=64'h00034A5802040000;
        main_rom[ 312]=64'h00034C6802020000; main_rom[ 313]=64'h00034C6802040000; main_rom[ 314]=64'h00034C6802020000; main_rom[ 315]=64'h00034C6802040000;
        main_rom[ 316]=64'h00034E7802020000; main_rom[ 317]=64'h00034E7802040000; main_rom[ 318]=64'h00034E7802020000; main_rom[ 319]=64'h00034E7802040000;
        main_rom[ 320]=64'h0000BF00501A0000; main_rom[ 321]=64'h0000BF00501C0000; main_rom[ 322]=64'h0000BF00501A0000; main_rom[ 323]=64'h0000BF00501C0000;
        main_rom[ 324]=64'h0000BF00D01A0000; main_rom[ 325]=64'h0000BF00D01C0000; main_rom[ 326]=64'h0000BF00D01A0000; main_rom[ 327]=64'h0000BF00D01C0000;
        main_rom[ 328]=64'h0000BF01501A0000; main_rom[ 329]=64'h0000BF01501C0000; main_rom[ 330]=64'h0000BF01501A0000; main_rom[ 331]=64'h0000BF01501C0000;
        main_rom[ 332]=64'h0000BF01D01A0000; main_rom[ 333]=64'h0000BF01D01C0000; main_rom[ 334]=64'h0000BF01D01A0000; main_rom[ 335]=64'h0000BF01D01C0000;
        main_rom[ 336]=64'h0000BF02501A0000; main_rom[ 337]=64'h0000BF02501C0000; main_rom[ 338]=64'h0000BF02501A0000; main_rom[ 339]=64'h0000BF02501C0000;
        main_rom[ 340]=64'h0000BF02D01A0000; main_rom[ 341]=64'h0000BF02D01C0000; main_rom[ 342]=64'h0000BF02D01A0000; main_rom[ 343]=64'h0000BF02D01C0000;
        main_rom[ 344]=64'h0000BF03501A0000; main_rom[ 345]=64'h0000BF03501C0000; main_rom[ 346]=64'h0000BF03501A0000; main_rom[ 347]=64'h0000BF03501C0000;
        main_rom[ 348]=64'h0000BF03D01A0000; main_rom[ 349]=64'h0000BF03D01C0000; main_rom[ 350]=64'h0000BF03D01A0000; main_rom[ 351]=64'h0000BF03D01C0000;
        main_rom[ 352]=64'h0000810BC8220000; main_rom[ 353]=64'h0000810BC8240000; main_rom[ 354]=64'h0000810BC8220000; main_rom[ 355]=64'h0000810BC8240000;
        main_rom[ 356]=64'h0000830BC8220000; main_rom[ 357]=64'h0000830BC8240000; main_rom[ 358]=64'h0000830BC8220000; main_rom[ 359]=64'h0000830BC8240000;
        main_rom[ 360]=64'h0000850BC8220000; main_rom[ 361]=64'h0000850BC8240000; main_rom[ 362]=64'h0000850BC8220000; main_rom[ 363]=64'h0000850BC8240000;
        main_rom[ 364]=64'h0000870BC8220000; main_rom[ 365]=64'h0000870BC8240000; main_rom[ 366]=64'h0000870BC8220000; main_rom[ 367]=64'h0000870BC8240000;
        main_rom[ 368]=64'h0000890BC8220000; main_rom[ 369]=64'h0000890BC8240000; main_rom[ 370]=64'h0000890BC8220000; main_rom[ 371]=64'h0000890BC8240000;
        main_rom[ 372]=64'h00008B0BC8220000; main_rom[ 373]=64'h00008B0BC8240000; main_rom[ 374]=64'h00008B0BC8220000; main_rom[ 375]=64'h00008B0BC8240000;
        main_rom[ 376]=64'h00008D0BC8220000; main_rom[ 377]=64'h00008D0BC8240000; main_rom[ 378]=64'h00008D0BC8220000; main_rom[ 379]=64'h00008D0BC8240000;
        main_rom[ 380]=64'h00008F0BC8220000; main_rom[ 381]=64'h00008F0BC8240000; main_rom[ 382]=64'h00008F0BC8220000; main_rom[ 383]=64'h00008F0BC8240000;
        main_rom[ 384]=64'h8D403F0800020000; main_rom[ 385]=64'h8D403F0800040000; main_rom[ 386]=64'h8D403F0800020000; main_rom[ 387]=64'h8D403F0800040000;
        main_rom[ 388]=64'h8E403F0800020000; main_rom[ 389]=64'h8E403F0800040000; main_rom[ 390]=64'h8E403F0800020000; main_rom[ 391]=64'h8E403F0800040000;
        main_rom[ 392]=64'h00003F0800020010; main_rom[ 393]=64'h00003F0800040010; main_rom[ 394]=64'h9E803F0800020000; main_rom[ 395]=64'h9E803F0800040000;
        main_rom[ 396]=64'hA6803F0800020000; main_rom[ 397]=64'hA6803F0800020000; main_rom[ 398]=64'hA6803F0800020000; main_rom[ 399]=64'hA6803F0800020000;
        main_rom[ 400]=64'h00003F0800020010; main_rom[ 401]=64'h00003F0800040010; main_rom[ 402]=64'h00003F0800020010; main_rom[ 403]=64'h00003F0800040010;
        main_rom[ 404]=64'h00003F0800020010; main_rom[ 405]=64'h00003F0800040010; main_rom[ 406]=64'h00003F0800020010; main_rom[ 407]=64'h00003F0800040010;
        main_rom[ 408]=64'h00003F0800020010; main_rom[ 409]=64'h00003F0800040010; main_rom[ 410]=64'h00003F0800020010; main_rom[ 411]=64'h00003F0800040010;
        main_rom[ 412]=64'h00003F0800020010; main_rom[ 413]=64'h00003F0800040010; main_rom[ 414]=64'h00003F0800020010; main_rom[ 415]=64'h00003F0800040010;
        main_rom[ 416]=64'h0000BF09D01A0000; main_rom[ 417]=64'h0000BF09D01C0000; main_rom[ 418]=64'h0000BF09D01A0000; main_rom[ 419]=64'h0000BF09D01C0000;
        main_rom[ 420]=64'h87003F0800020000; main_rom[ 421]=64'h87003F0800040000; main_rom[ 422]=64'h87003F0800020000; main_rom[ 423]=64'h87003F0800040000;
        main_rom[ 424]=64'h0000BF09D01A0000; main_rom[ 425]=64'h0000BF09D01C0000; main_rom[ 426]=64'h0000BF09D01A0000; main_rom[ 427]=64'h0000BF09D01C0000;
        main_rom[ 428]=64'h87003F0800020000; main_rom[ 429]=64'h87003F0800040000; main_rom[ 430]=64'h87003F0800020000; main_rom[ 431]=64'h87003F0800040000;
        main_rom[ 432]=64'h9B003F0800010000; main_rom[ 433]=64'h9B003F0800010000; main_rom[ 434]=64'h9B003F0800010000; main_rom[ 435]=64'h9B003F0800010000;
        main_rom[ 436]=64'h9B003F0800020000; main_rom[ 437]=64'h9B003F0800040000; main_rom[ 438]=64'h9B003F0800020000; main_rom[ 439]=64'h9B003F0800040000;
        main_rom[ 440]=64'h9C803F0800010000; main_rom[ 441]=64'h9C803F0800010000; main_rom[ 442]=64'h9C803F0800010000; main_rom[ 443]=64'h9C803F0800010000;
        main_rom[ 444]=64'h9C803F0800020000; main_rom[ 445]=64'h9C803F0800040000; main_rom[ 446]=64'h9C803F0800020000; main_rom[ 447]=64'h9C803F0800040000;
        main_rom[ 448]=64'h0000FF5981420000; main_rom[ 449]=64'h0000FF5981440000; main_rom[ 450]=64'h0000FF5981420000; main_rom[ 451]=64'h0000FF5981440000;
        main_rom[ 452]=64'h0000FF5981420020; main_rom[ 453]=64'h0000FF5981440020; main_rom[ 454]=64'h0000FF5981420020; main_rom[ 455]=64'h0000FF5981440020;
        main_rom[ 456]=64'h0000FF5981420040; main_rom[ 457]=64'h0000FF5981440040; main_rom[ 458]=64'h0000FF5981420040; main_rom[ 459]=64'h0000FF5981440040;
        main_rom[ 460]=64'h0000FF5981420060; main_rom[ 461]=64'h0000FF5981440060; main_rom[ 462]=64'h0000FF5981420060; main_rom[ 463]=64'h0000FF5981440060;
        main_rom[ 464]=64'h0000FF5981420080; main_rom[ 465]=64'h0000FF5981440080; main_rom[ 466]=64'h0000FF5981420080; main_rom[ 467]=64'h0000FF5981440080;
        main_rom[ 468]=64'h0000FF59814200A0; main_rom[ 469]=64'h0000FF59814400A0; main_rom[ 470]=64'h0000FF59814200A0; main_rom[ 471]=64'h0000FF59814400A0;
        main_rom[ 472]=64'h0000FF59814200C0; main_rom[ 473]=64'h0000FF59814400C0; main_rom[ 474]=64'h0000FF59814200C0; main_rom[ 475]=64'h0000FF59814400C0;
        main_rom[ 476]=64'h0000FF59814200E0; main_rom[ 477]=64'h0000FF59814400E0; main_rom[ 478]=64'h0000FF59814200E0; main_rom[ 479]=64'h0000FF59814400E0;
        main_rom[ 480]=64'h0000FF5981420100; main_rom[ 481]=64'h0000FF5981440100; main_rom[ 482]=64'h0000FF5981420100; main_rom[ 483]=64'h0000FF5981440100;
        main_rom[ 484]=64'h0000FF5981420120; main_rom[ 485]=64'h0000FF5981440120; main_rom[ 486]=64'h0000FF5981420120; main_rom[ 487]=64'h0000FF5981440120;
        main_rom[ 488]=64'h0000FF5981420140; main_rom[ 489]=64'h0000FF5981440140; main_rom[ 490]=64'h0000FF5981420140; main_rom[ 491]=64'h0000FF5981440140;
        main_rom[ 492]=64'h0000FF5981420160; main_rom[ 493]=64'h0000FF5981440160; main_rom[ 494]=64'h0000FF5981420160; main_rom[ 495]=64'h0000FF5981440160;
        main_rom[ 496]=64'h0000FF5981420180; main_rom[ 497]=64'h0000FF5981440180; main_rom[ 498]=64'h0000FF5981420180; main_rom[ 499]=64'h0000FF5981440180;
        main_rom[ 500]=64'h0000FF59814201A0; main_rom[ 501]=64'h0000FF59814401A0; main_rom[ 502]=64'h0000FF59814201A0; main_rom[ 503]=64'h0000FF59814401A0;
        main_rom[ 504]=64'h0000FF59814201C0; main_rom[ 505]=64'h0000FF59814401C0; main_rom[ 506]=64'h0000FF59814201C0; main_rom[ 507]=64'h0000FF59814401C0;
        main_rom[ 508]=64'h0000FF59814201E0; main_rom[ 509]=64'h0000FF59814401E0; main_rom[ 510]=64'h0000FF59814201E0; main_rom[ 511]=64'h0000FF59814401E0;
        main_rom[ 512]=64'h0000E52982010600; main_rom[ 513]=64'h0000E52982010600; main_rom[ 514]=64'h80403F0800010608; main_rom[ 515]=64'h80403F0800010608;
        main_rom[ 516]=64'h0000E52982020600; main_rom[ 517]=64'h0000E52982040600; main_rom[ 518]=64'h80403F0800020608; main_rom[ 519]=64'h80403F0800040608;
        main_rom[ 520]=64'h0000E52982010600; main_rom[ 521]=64'h0000E52982010600; main_rom[ 522]=64'h80403F0800010608; main_rom[ 523]=64'h80403F0800010608;
        main_rom[ 524]=64'h0000E52982020600; main_rom[ 525]=64'h0000E52982040600; main_rom[ 526]=64'h80403F0800020608; main_rom[ 527]=64'h80403F0800040608;
        main_rom[ 528]=64'h0002FF2882010000; main_rom[ 529]=64'h0002FF2882010000; main_rom[ 530]=64'h0002FF788A010000; main_rom[ 531]=64'h0002FF788A010000;
        main_rom[ 532]=64'h0002FF2882020000; main_rom[ 533]=64'h0002FF2882040000; main_rom[ 534]=64'h0002FF788A020000; main_rom[ 535]=64'h0002FF788A040000;
        main_rom[ 536]=64'h81C03F0800010000; main_rom[ 537]=64'h81C03F0800010000; main_rom[ 538]=64'h81403F0800010008; main_rom[ 539]=64'h81403F0800010008;
        main_rom[ 540]=64'h81C03F0800020000; main_rom[ 541]=64'h81C03F0800040000; main_rom[ 542]=64'h81403F0800020008; main_rom[ 543]=64'h81403F0800040008;
        main_rom[ 544]=64'h0000A50880010000; main_rom[ 545]=64'h0000A50880010000; main_rom[ 546]=64'h0000BF0890010000; main_rom[ 547]=64'h0000BF0890010000;
        main_rom[ 548]=64'h0000A50880020000; main_rom[ 549]=64'h0000A50880040000; main_rom[ 550]=64'h0000BF0890020000; main_rom[ 551]=64'h0000BF0890040000;
        main_rom[ 552]=64'h0000A30900010000; main_rom[ 553]=64'h0000A30900010000; main_rom[ 554]=64'h0000A30B88010000; main_rom[ 555]=64'h0000A30B88010000;
        main_rom[ 556]=64'h0000A30900020000; main_rom[ 557]=64'h0000A30900040000; main_rom[ 558]=64'h0000A30B88020000; main_rom[ 559]=64'h0000A30B88040000;
        main_rom[ 560]=64'h0000A50D00020000; main_rom[ 561]=64'h0000A50D00040000; main_rom[ 562]=64'h0000BF0D10020000; main_rom[ 563]=64'h0000BF0D10020000;
        main_rom[ 564]=64'h00003F0800020010; main_rom[ 565]=64'h00003F0800040010; main_rom[ 566]=64'h0000636800020000; main_rom[ 567]=64'h0000636800040000;
        main_rom[ 568]=64'h8B003F0800020000; main_rom[ 569]=64'h8B003F0800020000; main_rom[ 570]=64'h8B003F0800020000; main_rom[ 571]=64'h8B003F0800020000;
        main_rom[ 572]=64'h0000A50BC8220000; main_rom[ 573]=64'h0000A50BC8240000; main_rom[ 574]=64'h89403F0800020000; main_rom[ 575]=64'h89403F0800040000;
        main_rom[ 576]=64'h00003F0800020000; main_rom[ 577]=64'h00003F0800040000; main_rom[ 578]=64'h00003F0800020000; main_rom[ 579]=64'h00003F0800040000;
        main_rom[ 580]=64'h81C03F0800020000; main_rom[ 581]=64'h81C03F0800040000; main_rom[ 582]=64'h81C03F0800020000; main_rom[ 583]=64'h81C03F0800040000;
        main_rom[ 584]=64'h81C03F0800020000; main_rom[ 585]=64'h81C03F0800040000; main_rom[ 586]=64'h81C03F0800020000; main_rom[ 587]=64'h81C03F0800040000;
        main_rom[ 588]=64'h81C03F0800020000; main_rom[ 589]=64'h81C03F0800040000; main_rom[ 590]=64'h81C03F0800020000; main_rom[ 591]=64'h81C03F0800040000;
        main_rom[ 592]=64'h81C03F0800020000; main_rom[ 593]=64'h81C03F0800040000; main_rom[ 594]=64'h81C03F0800020000; main_rom[ 595]=64'h81C03F0800040000;
        main_rom[ 596]=64'h81C03F0800020000; main_rom[ 597]=64'h81C03F0800040000; main_rom[ 598]=64'h81C03F0800020000; main_rom[ 599]=64'h81C03F0800040000;
        main_rom[ 600]=64'h81C03F0800020000; main_rom[ 601]=64'h81C03F0800040000; main_rom[ 602]=64'h81C03F0800020000; main_rom[ 603]=64'h81C03F0800040000;
        main_rom[ 604]=64'h81C03F0800020000; main_rom[ 605]=64'h81C03F0800040000; main_rom[ 606]=64'h81C03F0800020000; main_rom[ 607]=64'h81C03F0800040000;
        main_rom[ 608]=64'h0008810000020000; main_rom[ 609]=64'h0008C10000040000; main_rom[ 610]=64'h0008810000020000; main_rom[ 611]=64'h0008C10000040000;
        main_rom[ 612]=64'h00F5840C00020000; main_rom[ 613]=64'h01F5840C00040000; main_rom[ 614]=64'h00F5840C00020000; main_rom[ 615]=64'h01F5840C00040000;
        main_rom[ 616]=64'hAC003F0800020000; main_rom[ 617]=64'hAC003F0800040000; main_rom[ 618]=64'hAC003F0800020000; main_rom[ 619]=64'hAC003F0800040000;
        main_rom[ 620]=64'hF0803F08000200A5; main_rom[ 621]=64'hF0803F08000400A5; main_rom[ 622]=64'hF0803F08000200A5; main_rom[ 623]=64'hF0803F08000400A5;
        main_rom[ 624]=64'h9F803F0800020000; main_rom[ 625]=64'h9F803F0800040000; main_rom[ 626]=64'h9F803F0800020000; main_rom[ 627]=64'h9F803F0800040000;
        main_rom[ 628]=64'hA0003F0800020000; main_rom[ 629]=64'hA0003F0800040000; main_rom[ 630]=64'hA0003F0800020000; main_rom[ 631]=64'hA0003F0800040000;
        main_rom[ 632]=64'h007B7E0800020000; main_rom[ 633]=64'h007B7E0800040000; main_rom[ 634]=64'h007B7E0800020000; main_rom[ 635]=64'h007B7E0800040000;
        main_rom[ 636]=64'h008B400800020000; main_rom[ 637]=64'h008B400800040000; main_rom[ 638]=64'h008B400800020000; main_rom[ 639]=64'h008B400800040000;
        main_rom[ 640]=64'h0000810B88010000; main_rom[ 641]=64'h0000810B88010000; main_rom[ 642]=64'h0000810B88010000; main_rom[ 643]=64'h0000810B88010000;
        main_rom[ 644]=64'h0000810B88020000; main_rom[ 645]=64'h0000810B88040000; main_rom[ 646]=64'h0000810B88020000; main_rom[ 647]=64'h0000810B88040000;
        main_rom[ 648]=64'h0000BF0010010000; main_rom[ 649]=64'h0000BF0010010000; main_rom[ 650]=64'h0000BF0010010000; main_rom[ 651]=64'h0000BF0010010000;
        main_rom[ 652]=64'h0000BF0010020000; main_rom[ 653]=64'h0000BF0010040000; main_rom[ 654]=64'h0000BF0010020000; main_rom[ 655]=64'h0000BF0010040000;
        main_rom[ 656]=64'h93803F0800010000; main_rom[ 657]=64'h93803F0800010000; main_rom[ 658]=64'h93803F0800010000; main_rom[ 659]=64'h93803F0800010000;
        main_rom[ 660]=64'h93803F0800020000; main_rom[ 661]=64'h93803F0800040000; main_rom[ 662]=64'h93803F0800020000; main_rom[ 663]=64'h93803F0800040000;
        main_rom[ 664]=64'h96803F0800010000; main_rom[ 665]=64'h96803F0800010000; main_rom[ 666]=64'h96803F0800010000; main_rom[ 667]=64'h96803F0800010000;
        main_rom[ 668]=64'h96803F0800020000; main_rom[ 669]=64'h96803F0800040000; main_rom[ 670]=64'h96803F0800020000; main_rom[ 671]=64'h96803F0800040000;
        main_rom[ 672]=64'h0002FE0982010000; main_rom[ 673]=64'h0002FE0982010000; main_rom[ 674]=64'h0002FE0982010000; main_rom[ 675]=64'h0002FE0982010000;
        main_rom[ 676]=64'h0002FE0982020000; main_rom[ 677]=64'h0002FE0982040000; main_rom[ 678]=64'h0002FE0982020000; main_rom[ 679]=64'h0002FE0982040000;
        main_rom[ 680]=64'h94803F0800010000; main_rom[ 681]=64'h94803F0800010000; main_rom[ 682]=64'h94803F0800010000; main_rom[ 683]=64'h94803F0800010000;
        main_rom[ 684]=64'h94803F0800020000; main_rom[ 685]=64'h94803F0800040000; main_rom[ 686]=64'h94803F0800020000; main_rom[ 687]=64'h94803F0800040000;
        main_rom[ 688]=64'h95803F0800010000; main_rom[ 689]=64'h95803F0800010000; main_rom[ 690]=64'h95803F0800010000; main_rom[ 691]=64'h95803F0800010000;
        main_rom[ 692]=64'h95803F0800020000; main_rom[ 693]=64'h95803F0800040000; main_rom[ 694]=64'h95803F0800020000; main_rom[ 695]=64'h95803F0800040000;
        main_rom[ 696]=64'h97803F0800010000; main_rom[ 697]=64'h97803F0800010000; main_rom[ 698]=64'h97803F0800010000; main_rom[ 699]=64'h97803F0800010000;
        main_rom[ 700]=64'h97803F0800020000; main_rom[ 701]=64'h97803F0800040000; main_rom[ 702]=64'h97803F0800020000; main_rom[ 703]=64'h97803F0800040000;
        main_rom[ 704]=64'h0000810980010000; main_rom[ 705]=64'h0000810980010000; main_rom[ 706]=64'h0000810980010000; main_rom[ 707]=64'h0000810980010000;
        main_rom[ 708]=64'h0000830980010000; main_rom[ 709]=64'h0000830980010000; main_rom[ 710]=64'h0000830980010000; main_rom[ 711]=64'h0000830980010000;
        main_rom[ 712]=64'h0000850980010000; main_rom[ 713]=64'h0000850980010000; main_rom[ 714]=64'h0000850980010000; main_rom[ 715]=64'h0000850980010000;
        main_rom[ 716]=64'h0000870980010000; main_rom[ 717]=64'h0000870980010000; main_rom[ 718]=64'h0000870980010000; main_rom[ 719]=64'h0000870980010000;
        main_rom[ 720]=64'h0200810980010000; main_rom[ 721]=64'h0200810980010000; main_rom[ 722]=64'h0200810980010000; main_rom[ 723]=64'h0200810980010000;
        main_rom[ 724]=64'h0200830980010000; main_rom[ 725]=64'h0200830980010000; main_rom[ 726]=64'h0200830980010000; main_rom[ 727]=64'h0200830980010000;
        main_rom[ 728]=64'h0200850980010000; main_rom[ 729]=64'h0200850980010000; main_rom[ 730]=64'h0200850980010000; main_rom[ 731]=64'h0200850980010000;
        main_rom[ 732]=64'h0200870980010000; main_rom[ 733]=64'h0200870980010000; main_rom[ 734]=64'h0200870980010000; main_rom[ 735]=64'h0200870980010000;
        main_rom[ 736]=64'h0000810980020000; main_rom[ 737]=64'h0000810980040000; main_rom[ 738]=64'h0000810980020000; main_rom[ 739]=64'h0000810980040000;
        main_rom[ 740]=64'h0000830980020000; main_rom[ 741]=64'h0000830980040000; main_rom[ 742]=64'h0000830980020000; main_rom[ 743]=64'h0000830980040000;
        main_rom[ 744]=64'h0000850980020000; main_rom[ 745]=64'h0000850980040000; main_rom[ 746]=64'h0000850980020000; main_rom[ 747]=64'h0000850980040000;
        main_rom[ 748]=64'h0000870980020000; main_rom[ 749]=64'h0000870980040000; main_rom[ 750]=64'h0000870980020000; main_rom[ 751]=64'h0000870980040000;
        main_rom[ 752]=64'h0000890980020000; main_rom[ 753]=64'h0000890980040000; main_rom[ 754]=64'h0000890980020000; main_rom[ 755]=64'h0000890980040000;
        main_rom[ 756]=64'h00008B0980020000; main_rom[ 757]=64'h00008B0980040000; main_rom[ 758]=64'h00008B0980020000; main_rom[ 759]=64'h00008B0980040000;
        main_rom[ 760]=64'h00008D0980020000; main_rom[ 761]=64'h00008D0980040000; main_rom[ 762]=64'h00008D0980020000; main_rom[ 763]=64'h00008D0980040000;
        main_rom[ 764]=64'h00008F0980020000; main_rom[ 765]=64'h00008F0980040000; main_rom[ 766]=64'h00008F0980020000; main_rom[ 767]=64'h00008F0980040000;
        main_rom[ 768]=64'h0014252982012000; main_rom[ 769]=64'h0014252982012000; main_rom[ 770]=64'h80C03F0800012000; main_rom[ 771]=64'h80C03F0800012000;
        main_rom[ 772]=64'h0014252982022000; main_rom[ 773]=64'h0014252982042000; main_rom[ 774]=64'h80C03F0800022000; main_rom[ 775]=64'h80C03F0800042000;
        main_rom[ 776]=64'h0200BF0BC9E20000; main_rom[ 777]=64'h0200BF0BC9E40000; main_rom[ 778]=64'h0200BF0BC9E20000; main_rom[ 779]=64'h0200BF0BC9E40000;
        main_rom[ 780]=64'h0000BF0BC9E20000; main_rom[ 781]=64'h0000BF0BC9E40000; main_rom[ 782]=64'h0000BF0BC9E20000; main_rom[ 783]=64'h0000BF0BC9E40000;
        main_rom[ 784]=64'h00003F0800020010; main_rom[ 785]=64'h00003F0800040010; main_rom[ 786]=64'h8C003F0800020000; main_rom[ 787]=64'h8C003F0800040000;
        main_rom[ 788]=64'h00003F0800020010; main_rom[ 789]=64'h00003F0800040010; main_rom[ 790]=64'h8C003F0800020000; main_rom[ 791]=64'h8C003F0800040000;
        main_rom[ 792]=64'h0000A50980010000; main_rom[ 793]=64'h0000A50980010000; main_rom[ 794]=64'h0000BF0990010000; main_rom[ 795]=64'h0000BF0990010000;
        main_rom[ 796]=64'h0000A50980020000; main_rom[ 797]=64'h0000A50980040000; main_rom[ 798]=64'h0000BF0990020000; main_rom[ 799]=64'h0000BF0990040000;
        main_rom[ 800]=64'h8F403F0800020000; main_rom[ 801]=64'h8F403F0800040000; main_rom[ 802]=64'h8F403F0800020000; main_rom[ 803]=64'h8F403F0800040000;
        main_rom[ 804]=64'h90C03F0800020000; main_rom[ 805]=64'h90C03F0800040000; main_rom[ 806]=64'h90C03F0800020000; main_rom[ 807]=64'h90C03F0800040000;
        main_rom[ 808]=64'hB2003F0800020000; main_rom[ 809]=64'hB2003F0800040000; main_rom[ 810]=64'hB2003F0800020000; main_rom[ 811]=64'hB2003F0800040000;
        main_rom[ 812]=64'hB2003F0800020000; main_rom[ 813]=64'hB2003F0800040000; main_rom[ 814]=64'hB2003F0800020000; main_rom[ 815]=64'hB2003F0800040000;
        main_rom[ 816]=64'hB6003F0800020000; main_rom[ 817]=64'hB6003F0800040000; main_rom[ 818]=64'hB6003F0800020000; main_rom[ 819]=64'hB6003F0800040000;
        main_rom[ 820]=64'hB6003F0800020000; main_rom[ 821]=64'hB6003F0800040000; main_rom[ 822]=64'hB6003F0800020000; main_rom[ 823]=64'hB6003F0800040000;
        main_rom[ 824]=64'hB6003F0800020000; main_rom[ 825]=64'hB6003F0800040000; main_rom[ 826]=64'hB6003F0800020000; main_rom[ 827]=64'hB6003F0800040000;
        main_rom[ 828]=64'hC2003F0800020000; main_rom[ 829]=64'hC2003F0800040000; main_rom[ 830]=64'hC2003F0800020000; main_rom[ 831]=64'hC2003F0800040000;
        main_rom[ 832]=64'h0014252C02012000; main_rom[ 833]=64'h0014252C02012000; main_rom[ 834]=64'h80C03F0800012000; main_rom[ 835]=64'h80C03F0800012000;
        main_rom[ 836]=64'h0014252C02022000; main_rom[ 837]=64'h0014252C02042000; main_rom[ 838]=64'h80C03F0800022000; main_rom[ 839]=64'h80C03F0800042000;
        main_rom[ 840]=64'h0014252082012000; main_rom[ 841]=64'h0014252082012000; main_rom[ 842]=64'h80C03F0800012000; main_rom[ 843]=64'h80C03F0800012000;
        main_rom[ 844]=64'h0014252082022000; main_rom[ 845]=64'h0014252082042000; main_rom[ 846]=64'h80C03F0800022000; main_rom[ 847]=64'h80C03F0800042000;
        main_rom[ 848]=64'h000F800982020000; main_rom[ 849]=64'h000F800982040000; main_rom[ 850]=64'h000F800982020000; main_rom[ 851]=64'h000F800982040000;
        main_rom[ 852]=64'h000FC00982020000; main_rom[ 853]=64'h000FC00982040000; main_rom[ 854]=64'h000FC00982020000; main_rom[ 855]=64'h000FC00982040000;
        main_rom[ 856]=64'h0001810800000000; main_rom[ 857]=64'h0001810800000000; main_rom[ 858]=64'h0001810800000000; main_rom[ 859]=64'h0001810800000000;
        main_rom[ 860]=64'h9E003F0800010000; main_rom[ 861]=64'h9E003F0800010000; main_rom[ 862]=64'h9E003F0800010000; main_rom[ 863]=64'h9E003F0800010000;
        main_rom[ 864]=64'hF0803F08000200A4; main_rom[ 865]=64'hF0803F08000400A4; main_rom[ 866]=64'hF0803F08000200A4; main_rom[ 867]=64'hF0803F08000400A4;
        main_rom[ 868]=64'hF0803F08000200A4; main_rom[ 869]=64'hF0803F08000400A4; main_rom[ 870]=64'hF0803F08000200A4; main_rom[ 871]=64'hF0803F08000400A4;
        main_rom[ 872]=64'hF0803F08000200A4; main_rom[ 873]=64'hF0803F08000400A4; main_rom[ 874]=64'hF0803F08000200A4; main_rom[ 875]=64'hF0803F08000400A4;
        main_rom[ 876]=64'hF0803F08000200A4; main_rom[ 877]=64'hF0803F08000400A4; main_rom[ 878]=64'hF0803F08000200A4; main_rom[ 879]=64'hF0803F08000400A4;
        main_rom[ 880]=64'hF0803F08000200C4; main_rom[ 881]=64'hF0803F08000400C4; main_rom[ 882]=64'hF0803F08000200C4; main_rom[ 883]=64'hF0803F08000400C4;
        main_rom[ 884]=64'hF0803F08000200C4; main_rom[ 885]=64'hF0803F08000400C4; main_rom[ 886]=64'hF0803F08000200C4; main_rom[ 887]=64'hF0803F08000400C4;
        main_rom[ 888]=64'hF0803F0800020084; main_rom[ 889]=64'hF0803F0800040084; main_rom[ 890]=64'hF0803F0800020084; main_rom[ 891]=64'hF0803F0800040084;
        main_rom[ 892]=64'hF0803F0800020084; main_rom[ 893]=64'hF0803F0800040084; main_rom[ 894]=64'hF0803F0800020084; main_rom[ 895]=64'hF0803F0800040084;
        main_rom[ 896]=64'h91403F0800020000; main_rom[ 897]=64'h91403F0800040000; main_rom[ 898]=64'h91403F0800020000; main_rom[ 899]=64'h91403F0800040000;
        main_rom[ 900]=64'h91403F0800020000; main_rom[ 901]=64'h91403F0800040000; main_rom[ 902]=64'h91403F0800020000; main_rom[ 903]=64'h91403F0800040000;
        main_rom[ 904]=64'h91403F0800020000; main_rom[ 905]=64'h91403F0800040000; main_rom[ 906]=64'h91403F0800020000; main_rom[ 907]=64'h91403F0800040000;
        main_rom[ 908]=64'h92003F0800020000; main_rom[ 909]=64'h92003F0800040000; main_rom[ 910]=64'h92003F0800020000; main_rom[ 911]=64'h92003F0800040000;
        main_rom[ 912]=64'h98803F0800010000; main_rom[ 913]=64'h98803F0800010000; main_rom[ 914]=64'h98803F0800010000; main_rom[ 915]=64'h98803F0800010000;
        main_rom[ 916]=64'h98803F0800020000; main_rom[ 917]=64'h98803F0800040000; main_rom[ 918]=64'h98803F0800020000; main_rom[ 919]=64'h98803F0800040000;
        main_rom[ 920]=64'h99C03F0800010000; main_rom[ 921]=64'h99C03F0800010000; main_rom[ 922]=64'h99C03F0800010000; main_rom[ 923]=64'h99C03F0800010000;
        main_rom[ 924]=64'h99C03F0800020000; main_rom[ 925]=64'h99C03F0800040000; main_rom[ 926]=64'h99C03F0800020000; main_rom[ 927]=64'h99C03F0800040000;
        main_rom[ 928]=64'h0000FF59D19A0000; main_rom[ 929]=64'h0000FF59D19C0000; main_rom[ 930]=64'h0000FF59D19A0000; main_rom[ 931]=64'h0000FF59D19C0000;
        main_rom[ 932]=64'h0000FF5981020000; main_rom[ 933]=64'h0000FF5981040000; main_rom[ 934]=64'h0000FF5981020000; main_rom[ 935]=64'h0000FF5981040000;
        main_rom[ 936]=64'hA7803F0800020000; main_rom[ 937]=64'hA7803F0800040000; main_rom[ 938]=64'hA7803F0800020000; main_rom[ 939]=64'hA7803F0800040000;
        main_rom[ 940]=64'h0000FF5981020000; main_rom[ 941]=64'h0000FF5981040000; main_rom[ 942]=64'h0000FF5981020000; main_rom[ 943]=64'h0000FF5981040000;
        main_rom[ 944]=64'h98803F0800010000; main_rom[ 945]=64'h98803F0800010000; main_rom[ 946]=64'h98803F0800010000; main_rom[ 947]=64'h98803F0800010000;
        main_rom[ 948]=64'h98803F0800020000; main_rom[ 949]=64'h98803F0800040000; main_rom[ 950]=64'h98803F0800020000; main_rom[ 951]=64'h98803F0800040000;
        main_rom[ 952]=64'h99C03F0800010000; main_rom[ 953]=64'h99C03F0800010000; main_rom[ 954]=64'h99C03F0800010000; main_rom[ 955]=64'h99C03F0800010000;
        main_rom[ 956]=64'h99C03F0800020000; main_rom[ 957]=64'h99C03F0800040000; main_rom[ 958]=64'h99C03F0800020000; main_rom[ 959]=64'h99C03F0800040000;
        main_rom[ 960]=64'h00003F0800020010; main_rom[ 961]=64'h00003F0800040010; main_rom[ 962]=64'h00003F0800020010; main_rom[ 963]=64'h00003F0800040010;
        main_rom[ 964]=64'h00003F0800020010; main_rom[ 965]=64'h00003F0800040010; main_rom[ 966]=64'h00003F0800020010; main_rom[ 967]=64'h00003F0800040010;
        main_rom[ 968]=64'h00003F0800020010; main_rom[ 969]=64'h00003F0800040010; main_rom[ 970]=64'h00003F0800020010; main_rom[ 971]=64'h00003F0800040010;
        main_rom[ 972]=64'h00003F0800020010; main_rom[ 973]=64'h00003F0800040010; main_rom[ 974]=64'h00003F0800020010; main_rom[ 975]=64'h00003F0800040010;
        main_rom[ 976]=64'h003DFF0800020000; main_rom[ 977]=64'h003DFF0800040000; main_rom[ 978]=64'h003DFF0800020000; main_rom[ 979]=64'h003DFF0800040000;
        main_rom[ 980]=64'h002B7F0800020000; main_rom[ 981]=64'h002B7F0800040000; main_rom[ 982]=64'h002B7F0800020000; main_rom[ 983]=64'h002B7F0800040000;
        main_rom[ 984]=64'h0002FF2982010000; main_rom[ 985]=64'h0002FF2982010000; main_rom[ 986]=64'h0002FF798A010000; main_rom[ 987]=64'h0002FF798A010000;
        main_rom[ 988]=64'h0002FF2982020000; main_rom[ 989]=64'h0002FF2982040000; main_rom[ 990]=64'h0002FF798A020000; main_rom[ 991]=64'h0002FF798A040000;
        main_rom[ 992]=64'h000B7F0800020000; main_rom[ 993]=64'h000B7F0800040000; main_rom[ 994]=64'h000B7F0800020000; main_rom[ 995]=64'h000B7F0800040000;
        main_rom[ 996]=64'h001B7F0800020000; main_rom[ 997]=64'h001B7F0800040000; main_rom[ 998]=64'h001B7F0800020000; main_rom[ 999]=64'h001B7F0800040000;
        main_rom[1000]=64'h005B7F0800020000; main_rom[1001]=64'h005B7F0800040000; main_rom[1002]=64'h005B7F0800020000; main_rom[1003]=64'h005B7F0800040000;
        main_rom[1004]=64'h006B7F0800020000; main_rom[1005]=64'h006B7F0800040000; main_rom[1006]=64'h006B7F0800020000; main_rom[1007]=64'h006B7F0800040000;
        main_rom[1008]=64'h003B7F0800020000; main_rom[1009]=64'h003B7F0800040000; main_rom[1010]=64'h003B7F0800020000; main_rom[1011]=64'h003B7F0800040000;
        main_rom[1012]=64'h004B7F0800020000; main_rom[1013]=64'h004B7F0800040000; main_rom[1014]=64'h004B7F0800020000; main_rom[1015]=64'h004B7F0800040000;
        main_rom[1016]=64'h0003252802011800; main_rom[1017]=64'h0003252802011800; main_rom[1018]=64'h80403F0800011808; main_rom[1019]=64'h80403F0800011808;
        main_rom[1020]=64'h0003252802021800; main_rom[1021]=64'h0003252802041800; main_rom[1022]=64'h80403F0800021808; main_rom[1023]=64'h80403F0800041808;
        main_rom[1024]=64'h008CE50800020000; main_rom[1025]=64'h008CE50800040000; main_rom[1026]=64'h008CFF0810020000; main_rom[1027]=64'h008CFF0810020000;
        main_rom[1028]=64'h00003F0800020010; main_rom[1029]=64'h00003F0800040010; main_rom[1030]=64'hA0803F0800020000; main_rom[1031]=64'hA0803F0800040000;
        main_rom[1032]=64'hA4803F0800020000; main_rom[1033]=64'hA4803F0800040000; main_rom[1034]=64'hA4803F0800020000; main_rom[1035]=64'hA4803F0800040000;
        main_rom[1036]=64'hA4803F0800020000; main_rom[1037]=64'hA4803F0800040000; main_rom[1038]=64'hA4803F0800020000; main_rom[1039]=64'hA4803F0800040000;
        main_rom[1040]=64'h00003F0800020010; main_rom[1041]=64'h00003F0800040010; main_rom[1042]=64'h00003F0800020010; main_rom[1043]=64'h00003F0800040010;
        main_rom[1044]=64'h00003F0800020010; main_rom[1045]=64'h00003F0800040010; main_rom[1046]=64'h00003F0800020010; main_rom[1047]=64'h00003F0800040010;
        main_rom[1048]=64'h004DFF0800020000; main_rom[1049]=64'h004DFF0800040000; main_rom[1050]=64'h004DFF0800020000; main_rom[1051]=64'h004DFF0800040000;
        main_rom[1052]=64'h00003F0800020010; main_rom[1053]=64'h00003F0800040010; main_rom[1054]=64'h00003F0800020010; main_rom[1055]=64'h00003F0800040010;
        main_rom[1056]=64'h000DFF0800020000; main_rom[1057]=64'h000DFF0800040000; main_rom[1058]=64'h000DFF0800020000; main_rom[1059]=64'h000DFF0800040000;
        main_rom[1060]=64'h001DFF0800020000; main_rom[1061]=64'h001DFF0800040000; main_rom[1062]=64'h001DFF0800020000; main_rom[1063]=64'h001DFF0800040000;
        main_rom[1064]=64'h00003F0800020010; main_rom[1065]=64'h00003F0800040010; main_rom[1066]=64'h00003F0800020010; main_rom[1067]=64'h00003F0800040010;
        main_rom[1068]=64'h00003F0800020010; main_rom[1069]=64'h00003F0800040010; main_rom[1070]=64'h00003F0800020010; main_rom[1071]=64'h00003F0800040010;
        main_rom[1072]=64'h00003F0800020010; main_rom[1073]=64'h00003F0800040010; main_rom[1074]=64'h00003F0800020010; main_rom[1075]=64'h00003F0800040010;
        main_rom[1076]=64'h00003F0800020010; main_rom[1077]=64'h00003F0800040010; main_rom[1078]=64'h00003F0800020010; main_rom[1079]=64'h00003F0800040010;
        main_rom[1080]=64'h00003F0800020010; main_rom[1081]=64'h00003F0800040010; main_rom[1082]=64'h00003F0800020010; main_rom[1083]=64'h00003F0800040010;
        main_rom[1084]=64'h00003F0800020010; main_rom[1085]=64'h00003F0800040010; main_rom[1086]=64'h00003F0800020010; main_rom[1087]=64'h00003F0800040010;
        main_rom[1088]=64'h00003F0800020010; main_rom[1089]=64'h00003F0800040010; main_rom[1090]=64'h00003F0800020010; main_rom[1091]=64'h00003F0800040010;
        main_rom[1092]=64'h00003F0800020010; main_rom[1093]=64'h00003F0800040010; main_rom[1094]=64'h00003F0800020010; main_rom[1095]=64'h00003F0800040010;
        main_rom[1096]=64'h00003F0800020010; main_rom[1097]=64'h00003F0800040010; main_rom[1098]=64'h00003F0800020010; main_rom[1099]=64'h00003F0800040010;
        main_rom[1100]=64'h00003F0800020010; main_rom[1101]=64'h00003F0800040010; main_rom[1102]=64'h00003F0800020010; main_rom[1103]=64'h00003F0800040010;
        main_rom[1104]=64'h00003F0800020010; main_rom[1105]=64'h00003F0800040010; main_rom[1106]=64'h00003F0800020010; main_rom[1107]=64'h00003F0800040010;
        main_rom[1108]=64'h00003F0800020010; main_rom[1109]=64'h00003F0800040010; main_rom[1110]=64'h00003F0800020010; main_rom[1111]=64'h00003F0800040010;
        main_rom[1112]=64'h00003F0800020010; main_rom[1113]=64'h00003F0800040010; main_rom[1114]=64'h00003F0800020010; main_rom[1115]=64'h00003F0800040010;
        main_rom[1116]=64'h00003F0800020010; main_rom[1117]=64'h00003F0800040010; main_rom[1118]=64'h00003F0800020010; main_rom[1119]=64'h00003F0800040010;
        main_rom[1120]=64'h00003F0800020010; main_rom[1121]=64'h00003F0800040010; main_rom[1122]=64'h00003F0800020010; main_rom[1123]=64'h00003F0800040010;
        main_rom[1124]=64'h00003F0800020010; main_rom[1125]=64'h00003F0800040010; main_rom[1126]=64'h00003F0800020010; main_rom[1127]=64'h00003F0800040010;
        main_rom[1128]=64'h00003F0800020010; main_rom[1129]=64'h00003F0800040010; main_rom[1130]=64'h00003F0800020010; main_rom[1131]=64'h00003F0800040010;
        main_rom[1132]=64'h00003F0800020010; main_rom[1133]=64'h00003F0800040010; main_rom[1134]=64'h00003F0800020010; main_rom[1135]=64'h00003F0800040010;
        main_rom[1136]=64'h00003F0800020010; main_rom[1137]=64'h00003F0800040010; main_rom[1138]=64'h00003F0800020010; main_rom[1139]=64'h00003F0800040010;
        main_rom[1140]=64'h00003F0800020010; main_rom[1141]=64'h00003F0800040010; main_rom[1142]=64'h00003F0800020010; main_rom[1143]=64'h00003F0800040010;
        main_rom[1144]=64'h00003F0800020010; main_rom[1145]=64'h00003F0800040010; main_rom[1146]=64'h00003F0800020010; main_rom[1147]=64'h00003F0800040010;
        main_rom[1148]=64'h00003F0800020010; main_rom[1149]=64'h00003F0800040010; main_rom[1150]=64'h00003F0800020010; main_rom[1151]=64'h00003F0800040010;
        main_rom[1152]=64'h016CE50800040000; main_rom[1153]=64'h016CE50800040000; main_rom[1154]=64'h016CE50800040000; main_rom[1155]=64'h016CE50800040000;
        main_rom[1156]=64'h017CE50800040000; main_rom[1157]=64'h017CE50800040000; main_rom[1158]=64'h017CE50800040000; main_rom[1159]=64'h017CE50800040000;
        main_rom[1160]=64'h016D3F2800040000; main_rom[1161]=64'h016D3F2800040000; main_rom[1162]=64'h016D3F2800040000; main_rom[1163]=64'h016D3F2800040000;
        main_rom[1164]=64'h017D3F2800040000; main_rom[1165]=64'h017D3F2800040000; main_rom[1166]=64'h017D3F2800040000; main_rom[1167]=64'h017D3F2800040000;
        main_rom[1168]=64'h00003F0800020010; main_rom[1169]=64'h00003F0800040010; main_rom[1170]=64'h00003F0800020010; main_rom[1171]=64'h00003F0800040010;
        main_rom[1172]=64'h00003F0800020010; main_rom[1173]=64'h00003F0800040010; main_rom[1174]=64'h00003F0800020010; main_rom[1175]=64'h00003F0800040010;
        main_rom[1176]=64'h00003F0800020010; main_rom[1177]=64'h00003F0800040010; main_rom[1178]=64'h00003F0800020010; main_rom[1179]=64'h00003F0800040010;
        main_rom[1180]=64'h00003F0800020010; main_rom[1181]=64'h00003F0800040010; main_rom[1182]=64'h00003F0800020010; main_rom[1183]=64'h00003F0800040010;
        main_rom[1184]=64'h00003F0800020010; main_rom[1185]=64'h00003F0800040010; main_rom[1186]=64'h00003F0800020010; main_rom[1187]=64'h00003F0800040010;
        main_rom[1188]=64'h00003F0800020010; main_rom[1189]=64'h00003F0800040010; main_rom[1190]=64'h00003F0800020010; main_rom[1191]=64'h00003F0800040010;
        main_rom[1192]=64'h00003F0800020010; main_rom[1193]=64'h00003F0800040010; main_rom[1194]=64'h00003F0800020010; main_rom[1195]=64'h00003F0800040010;
        main_rom[1196]=64'h00003F0800020010; main_rom[1197]=64'h00003F0800040010; main_rom[1198]=64'h00003F0800020010; main_rom[1199]=64'h00003F0800040010;
        main_rom[1200]=64'h00003F0800020010; main_rom[1201]=64'h00003F0800040010; main_rom[1202]=64'h00003F0800020010; main_rom[1203]=64'h00003F0800040010;
        main_rom[1204]=64'h00003F0800020010; main_rom[1205]=64'h00003F0800040010; main_rom[1206]=64'h00003F0800020010; main_rom[1207]=64'h00003F0800040010;
        main_rom[1208]=64'h00003F0800020010; main_rom[1209]=64'h00003F0800040010; main_rom[1210]=64'h00003F0800020010; main_rom[1211]=64'h00003F0800040010;
        main_rom[1212]=64'h00003F0800020010; main_rom[1213]=64'h00003F0800040010; main_rom[1214]=64'h00003F0800020010; main_rom[1215]=64'h00003F0800040010;
        main_rom[1216]=64'h000CBE0100040000; main_rom[1217]=64'h000CBE0100040000; main_rom[1218]=64'h000CBE0100040000; main_rom[1219]=64'h000CBE0100040000;
        main_rom[1220]=64'h000BC10800040000; main_rom[1221]=64'h000BC10800040000; main_rom[1222]=64'h000BC10800040000; main_rom[1223]=64'h000BC10800040000;
        main_rom[1224]=64'h000C410800040000; main_rom[1225]=64'h000C410800040000; main_rom[1226]=64'h000C410800040000; main_rom[1227]=64'h000C410800040000;
        main_rom[1228]=64'h000C010800040000; main_rom[1229]=64'h000C010800040000; main_rom[1230]=64'h000C010800040000; main_rom[1231]=64'h000C010800040000;
        main_rom[1232]=64'h00003F0800020010; main_rom[1233]=64'h00003F0800040010; main_rom[1234]=64'h00003F0800020010; main_rom[1235]=64'h00003F0800040010;
        main_rom[1236]=64'h00003F0800020010; main_rom[1237]=64'h00003F0800040010; main_rom[1238]=64'h00003F0800020010; main_rom[1239]=64'h00003F0800040010;
        main_rom[1240]=64'h00003F0800020010; main_rom[1241]=64'h00003F0800040010; main_rom[1242]=64'h00003F0800020010; main_rom[1243]=64'h00003F0800040010;
        main_rom[1244]=64'h00003F0800020010; main_rom[1245]=64'h00003F0800040010; main_rom[1246]=64'h00003F0800020010; main_rom[1247]=64'h00003F0800040010;
        main_rom[1248]=64'h00003F0800020010; main_rom[1249]=64'h00003F0800040010; main_rom[1250]=64'h00003F0800020010; main_rom[1251]=64'h00003F0800040010;
        main_rom[1252]=64'h00003F0800020010; main_rom[1253]=64'h00003F0800040010; main_rom[1254]=64'h00003F0800020010; main_rom[1255]=64'h00003F0800040010;
        main_rom[1256]=64'h00003F0800020010; main_rom[1257]=64'h00003F0800040010; main_rom[1258]=64'h00003F0800020010; main_rom[1259]=64'h00003F0800040010;
        main_rom[1260]=64'h00003F0800020010; main_rom[1261]=64'h00003F0800040010; main_rom[1262]=64'h00003F0800020010; main_rom[1263]=64'h00003F0800040010;
        main_rom[1264]=64'h00003F0800020010; main_rom[1265]=64'h00003F0800040010; main_rom[1266]=64'h00003F0800020010; main_rom[1267]=64'h00003F0800040010;
        main_rom[1268]=64'h00003F0800020010; main_rom[1269]=64'h00003F0800040010; main_rom[1270]=64'h00003F0800020010; main_rom[1271]=64'h00003F0800040010;
        main_rom[1272]=64'h00003F0800020010; main_rom[1273]=64'h00003F0800040010; main_rom[1274]=64'h00003F0800020010; main_rom[1275]=64'h00003F0800040010;
        main_rom[1276]=64'h00003F0800020010; main_rom[1277]=64'h00003F0800040010; main_rom[1278]=64'h00003F0800020010; main_rom[1279]=64'h00003F0800040010;
        main_rom[1280]=64'h00003F0800020010; main_rom[1281]=64'h00003F0800040010; main_rom[1282]=64'h00003F0800020010; main_rom[1283]=64'h00003F0800040010;
        main_rom[1284]=64'h00003F0800020010; main_rom[1285]=64'h00003F0800040010; main_rom[1286]=64'h00003F0800020010; main_rom[1287]=64'h00003F0800040010;
        main_rom[1288]=64'h00003F0800020010; main_rom[1289]=64'h00003F0800040010; main_rom[1290]=64'h00003F0800020010; main_rom[1291]=64'h00003F0800040010;
        main_rom[1292]=64'h00003F0800020010; main_rom[1293]=64'h00003F0800040010; main_rom[1294]=64'h00003F0800020010; main_rom[1295]=64'h00003F0800040010;
        main_rom[1296]=64'h00003F0800020010; main_rom[1297]=64'h00003F0800040010; main_rom[1298]=64'h00003F0800020010; main_rom[1299]=64'h00003F0800040010;
        main_rom[1300]=64'h00003F0800020010; main_rom[1301]=64'h00003F0800040010; main_rom[1302]=64'h00003F0800020010; main_rom[1303]=64'h00003F0800040010;
        main_rom[1304]=64'h00003F0800020010; main_rom[1305]=64'h00003F0800040010; main_rom[1306]=64'h00003F0800020010; main_rom[1307]=64'h00003F0800040010;
        main_rom[1308]=64'h00003F0800020010; main_rom[1309]=64'h00003F0800040010; main_rom[1310]=64'h00003F0800020010; main_rom[1311]=64'h00003F0800040010;
        main_rom[1312]=64'h00003F0800020010; main_rom[1313]=64'h00003F0800040010; main_rom[1314]=64'h00003F0800020010; main_rom[1315]=64'h00003F0800040010;
        main_rom[1316]=64'h00003F0800020010; main_rom[1317]=64'h00003F0800040010; main_rom[1318]=64'h00003F0800020010; main_rom[1319]=64'h00003F0800040010;
        main_rom[1320]=64'h00003F0800020010; main_rom[1321]=64'h00003F0800040010; main_rom[1322]=64'h00003F0800020010; main_rom[1323]=64'h00003F0800040010;
        main_rom[1324]=64'h00003F0800020010; main_rom[1325]=64'h00003F0800040010; main_rom[1326]=64'h00003F0800020010; main_rom[1327]=64'h00003F0800040010;
        main_rom[1328]=64'h00003F0800020010; main_rom[1329]=64'h00003F0800040010; main_rom[1330]=64'h00003F0800020010; main_rom[1331]=64'h00003F0800040010;
        main_rom[1332]=64'h00003F0800020010; main_rom[1333]=64'h00003F0800040010; main_rom[1334]=64'h00003F0800020010; main_rom[1335]=64'h00003F0800040010;
        main_rom[1336]=64'h00003F0800020010; main_rom[1337]=64'h00003F0800040010; main_rom[1338]=64'h00003F0800020010; main_rom[1339]=64'h00003F0800040010;
        main_rom[1340]=64'h00003F0800020010; main_rom[1341]=64'h00003F0800040010; main_rom[1342]=64'h00003F0800020010; main_rom[1343]=64'h00003F0800040010;
        main_rom[1344]=64'h00003F0800020010; main_rom[1345]=64'h00003F0800040010; main_rom[1346]=64'h00003F0800020010; main_rom[1347]=64'h00003F0800040010;
        main_rom[1348]=64'h00003F0800020010; main_rom[1349]=64'h00003F0800040010; main_rom[1350]=64'h00003F0800020010; main_rom[1351]=64'h00003F0800040010;
        main_rom[1352]=64'h00003F0800020010; main_rom[1353]=64'h00003F0800040010; main_rom[1354]=64'h00003F0800020010; main_rom[1355]=64'h00003F0800040010;
        main_rom[1356]=64'h00003F0800020010; main_rom[1357]=64'h00003F0800040010; main_rom[1358]=64'h00003F0800020010; main_rom[1359]=64'h00003F0800040010;
        main_rom[1360]=64'h00003F0800020010; main_rom[1361]=64'h00003F0800040010; main_rom[1362]=64'h00003F0800020010; main_rom[1363]=64'h00003F0800040010;
        main_rom[1364]=64'h00003F0800020010; main_rom[1365]=64'h00003F0800040010; main_rom[1366]=64'h00003F0800020010; main_rom[1367]=64'h00003F0800040010;
        main_rom[1368]=64'h00003F0800020010; main_rom[1369]=64'h00003F0800040010; main_rom[1370]=64'h00003F0800020010; main_rom[1371]=64'h00003F0800040010;
        main_rom[1372]=64'h00003F0800020010; main_rom[1373]=64'h00003F0800040010; main_rom[1374]=64'h00003F0800020010; main_rom[1375]=64'h00003F0800040010;
        main_rom[1376]=64'h00003F0800020010; main_rom[1377]=64'h00003F0800040010; main_rom[1378]=64'h00003F0800020010; main_rom[1379]=64'h00003F0800040010;
        main_rom[1380]=64'h00003F0800020010; main_rom[1381]=64'h00003F0800040010; main_rom[1382]=64'h00003F0800020010; main_rom[1383]=64'h00003F0800040010;
        main_rom[1384]=64'h00003F0800020010; main_rom[1385]=64'h00003F0800040010; main_rom[1386]=64'h00003F0800020010; main_rom[1387]=64'h00003F0800040010;
        main_rom[1388]=64'h00003F0800020010; main_rom[1389]=64'h00003F0800040010; main_rom[1390]=64'h00003F0800020010; main_rom[1391]=64'h00003F0800040010;
        main_rom[1392]=64'h00003F0800020010; main_rom[1393]=64'h00003F0800040010; main_rom[1394]=64'h00003F0800020010; main_rom[1395]=64'h00003F0800040010;
        main_rom[1396]=64'h00003F0800020010; main_rom[1397]=64'h00003F0800040010; main_rom[1398]=64'h00003F0800020010; main_rom[1399]=64'h00003F0800040010;
        main_rom[1400]=64'h00003F0800020010; main_rom[1401]=64'h00003F0800040010; main_rom[1402]=64'h00003F0800020010; main_rom[1403]=64'h00003F0800040010;
        main_rom[1404]=64'h00003F0800020010; main_rom[1405]=64'h00003F0800040010; main_rom[1406]=64'h00003F0800020010; main_rom[1407]=64'h00003F0800040010;
        main_rom[1408]=64'hF0803F08000400C2; main_rom[1409]=64'hF0803F08000400C2; main_rom[1410]=64'hF0803F08000400C2; main_rom[1411]=64'hF0803F08000400C2;
        main_rom[1412]=64'hF0803F08000400C2; main_rom[1413]=64'hF0803F08000400C2; main_rom[1414]=64'hF0803F08000400C2; main_rom[1415]=64'hF0803F08000400C2;
        main_rom[1416]=64'hF0803F08000400C2; main_rom[1417]=64'hF0803F08000400C2; main_rom[1418]=64'hF0803F08000400C2; main_rom[1419]=64'hF0803F08000400C2;
        main_rom[1420]=64'hF0803F08000400C2; main_rom[1421]=64'hF0803F08000400C2; main_rom[1422]=64'hF0803F08000400C2; main_rom[1423]=64'hF0803F08000400C2;
        main_rom[1424]=64'hF0803F08000400C2; main_rom[1425]=64'hF0803F08000400C2; main_rom[1426]=64'hF0803F08000400C2; main_rom[1427]=64'hF0803F08000400C2;
        main_rom[1428]=64'hF0803F08000400C2; main_rom[1429]=64'hF0803F08000400C2; main_rom[1430]=64'hF0803F08000400C2; main_rom[1431]=64'hF0803F08000400C2;
        main_rom[1432]=64'hF0803F08000400C2; main_rom[1433]=64'hF0803F08000400C2; main_rom[1434]=64'hF0803F08000400C2; main_rom[1435]=64'hF0803F08000400C2;
        main_rom[1436]=64'hF0803F08000400C2; main_rom[1437]=64'hF0803F08000400C2; main_rom[1438]=64'hF0803F08000400C2; main_rom[1439]=64'hF0803F08000400C2;
        main_rom[1440]=64'hF0803F08000400C2; main_rom[1441]=64'hF0803F08000400C2; main_rom[1442]=64'hF0803F08000400C2; main_rom[1443]=64'hF0803F08000400C2;
        main_rom[1444]=64'hF0803F08000400C2; main_rom[1445]=64'hF0803F08000400C2; main_rom[1446]=64'hF0803F08000400C2; main_rom[1447]=64'hF0803F08000400C2;
        main_rom[1448]=64'hF0803F08000400C2; main_rom[1449]=64'hF0803F08000400C2; main_rom[1450]=64'hF0803F08000400C2; main_rom[1451]=64'hF0803F08000400C2;
        main_rom[1452]=64'hF0803F08000400C2; main_rom[1453]=64'hF0803F08000400C2; main_rom[1454]=64'hF0803F08000400C2; main_rom[1455]=64'hF0803F08000400C2;
        main_rom[1456]=64'h00003F0800020010; main_rom[1457]=64'h00003F0800040010; main_rom[1458]=64'h00003F0800020010; main_rom[1459]=64'h00003F0800040010;
        main_rom[1460]=64'h00003F0800020010; main_rom[1461]=64'h00003F0800040010; main_rom[1462]=64'h00003F0800020010; main_rom[1463]=64'h00003F0800040010;
        main_rom[1464]=64'hF0803F08000400A2; main_rom[1465]=64'hF0803F08000400A2; main_rom[1466]=64'hF0803F08000400A2; main_rom[1467]=64'hF0803F08000400A2;
        main_rom[1468]=64'hF0803F08000400C2; main_rom[1469]=64'hF0803F08000400C2; main_rom[1470]=64'hF0803F08000400C2; main_rom[1471]=64'hF0803F08000400C2;
        main_rom[1472]=64'h00003F0800020010; main_rom[1473]=64'h00003F0800040010; main_rom[1474]=64'h00003F0800020010; main_rom[1475]=64'h00003F0800040010;
        main_rom[1476]=64'h00003F0800020010; main_rom[1477]=64'h00003F0800040010; main_rom[1478]=64'h00003F0800020010; main_rom[1479]=64'h00003F0800040010;
        main_rom[1480]=64'h00003F0800020010; main_rom[1481]=64'h00003F0800040010; main_rom[1482]=64'h00003F0800020010; main_rom[1483]=64'h00003F0800040010;
        main_rom[1484]=64'h00003F0800020010; main_rom[1485]=64'h00003F0800040010; main_rom[1486]=64'h00003F0800020010; main_rom[1487]=64'h00003F0800040010;
        main_rom[1488]=64'hF0803F08000400C2; main_rom[1489]=64'hF0803F08000400C2; main_rom[1490]=64'hF0803F08000400C2; main_rom[1491]=64'hF0803F08000400C2;
        main_rom[1492]=64'hF0803F08000400C2; main_rom[1493]=64'hF0803F08000400C2; main_rom[1494]=64'hF0803F08000400C2; main_rom[1495]=64'hF0803F08000400C2;
        main_rom[1496]=64'hF0803F08000400C2; main_rom[1497]=64'hF0803F08000400C2; main_rom[1498]=64'hF0803F08000400C2; main_rom[1499]=64'hF0803F08000400C2;
        main_rom[1500]=64'hF0803F08000400C2; main_rom[1501]=64'hF0803F08000400C2; main_rom[1502]=64'hF0803F08000400C2; main_rom[1503]=64'hF0803F08000400C2;
        main_rom[1504]=64'h00003F0800020010; main_rom[1505]=64'h00003F0800040010; main_rom[1506]=64'h00003F0800020010; main_rom[1507]=64'h00003F0800040010;
        main_rom[1508]=64'h00003F0800020010; main_rom[1509]=64'h00003F0800040010; main_rom[1510]=64'h00003F0800020010; main_rom[1511]=64'h00003F0800040010;
        main_rom[1512]=64'h00003F0800020010; main_rom[1513]=64'h00003F0800040010; main_rom[1514]=64'h00003F0800020010; main_rom[1515]=64'h00003F0800040010;
        main_rom[1516]=64'h00003F0800020010; main_rom[1517]=64'h00003F0800040010; main_rom[1518]=64'h00003F0800020010; main_rom[1519]=64'h00003F0800040010;
        main_rom[1520]=64'h00003F0800020010; main_rom[1521]=64'h00003F0800040010; main_rom[1522]=64'h00003F0800020010; main_rom[1523]=64'h00003F0800040010;
        main_rom[1524]=64'h00003F0800020010; main_rom[1525]=64'h00003F0800040010; main_rom[1526]=64'h00003F0800020010; main_rom[1527]=64'h00003F0800040010;
        main_rom[1528]=64'hF0803F0800040022; main_rom[1529]=64'hF0803F0800040022; main_rom[1530]=64'hF0803F0800040022; main_rom[1531]=64'hF0803F0800040022;
        main_rom[1532]=64'hF0803F0800040042; main_rom[1533]=64'hF0803F0800040042; main_rom[1534]=64'hF0803F0800040042; main_rom[1535]=64'hF0803F0800040042;
        main_rom[1536]=64'h0000FF5981420000; main_rom[1537]=64'h0000FF5981440000; main_rom[1538]=64'h0000FF5981420000; main_rom[1539]=64'h0000FF5981440000;
        main_rom[1540]=64'h0000FF5981420020; main_rom[1541]=64'h0000FF5981440020; main_rom[1542]=64'h0000FF5981420020; main_rom[1543]=64'h0000FF5981440020;
        main_rom[1544]=64'h0000FF5981420040; main_rom[1545]=64'h0000FF5981440040; main_rom[1546]=64'h0000FF5981420040; main_rom[1547]=64'h0000FF5981440040;
        main_rom[1548]=64'h0000FF5981420060; main_rom[1549]=64'h0000FF5981440060; main_rom[1550]=64'h0000FF5981420060; main_rom[1551]=64'h0000FF5981440060;
        main_rom[1552]=64'h0000FF5981420080; main_rom[1553]=64'h0000FF5981440080; main_rom[1554]=64'h0000FF5981420080; main_rom[1555]=64'h0000FF5981440080;
        main_rom[1556]=64'h0000FF59814200A0; main_rom[1557]=64'h0000FF59814400A0; main_rom[1558]=64'h0000FF59814200A0; main_rom[1559]=64'h0000FF59814400A0;
        main_rom[1560]=64'h0000FF59814200C0; main_rom[1561]=64'h0000FF59814400C0; main_rom[1562]=64'h0000FF59814200C0; main_rom[1563]=64'h0000FF59814400C0;
        main_rom[1564]=64'h0000FF59814200E0; main_rom[1565]=64'h0000FF59814400E0; main_rom[1566]=64'h0000FF59814200E0; main_rom[1567]=64'h0000FF59814400E0;
        main_rom[1568]=64'h0000FF5981420100; main_rom[1569]=64'h0000FF5981440100; main_rom[1570]=64'h0000FF5981420100; main_rom[1571]=64'h0000FF5981440100;
        main_rom[1572]=64'h0000FF5981420120; main_rom[1573]=64'h0000FF5981440120; main_rom[1574]=64'h0000FF5981420120; main_rom[1575]=64'h0000FF5981440120;
        main_rom[1576]=64'h0000FF5981420140; main_rom[1577]=64'h0000FF5981440140; main_rom[1578]=64'h0000FF5981420140; main_rom[1579]=64'h0000FF5981440140;
        main_rom[1580]=64'h0000FF5981420160; main_rom[1581]=64'h0000FF5981440160; main_rom[1582]=64'h0000FF5981420160; main_rom[1583]=64'h0000FF5981440160;
        main_rom[1584]=64'h0000FF5981420180; main_rom[1585]=64'h0000FF5981440180; main_rom[1586]=64'h0000FF5981420180; main_rom[1587]=64'h0000FF5981440180;
        main_rom[1588]=64'h0000FF59814201A0; main_rom[1589]=64'h0000FF59814401A0; main_rom[1590]=64'h0000FF59814201A0; main_rom[1591]=64'h0000FF59814401A0;
        main_rom[1592]=64'h0000FF59814201C0; main_rom[1593]=64'h0000FF59814401C0; main_rom[1594]=64'h0000FF59814201C0; main_rom[1595]=64'h0000FF59814401C0;
        main_rom[1596]=64'h0000FF59814201E0; main_rom[1597]=64'h0000FF59814401E0; main_rom[1598]=64'h0000FF59814201E0; main_rom[1599]=64'h0000FF59814401E0;
        main_rom[1600]=64'h0009250800010000; main_rom[1601]=64'h0009250800010000; main_rom[1602]=64'h00093F0810010000; main_rom[1603]=64'h00093F0810010000;
        main_rom[1604]=64'h0009250800010020; main_rom[1605]=64'h0009250800010020; main_rom[1606]=64'h00093F0810010020; main_rom[1607]=64'h00093F0810010020;
        main_rom[1608]=64'h0009250800010040; main_rom[1609]=64'h0009250800010040; main_rom[1610]=64'h00093F0810010040; main_rom[1611]=64'h00093F0810010040;
        main_rom[1612]=64'h0009250800010060; main_rom[1613]=64'h0009250800010060; main_rom[1614]=64'h00093F0810010060; main_rom[1615]=64'h00093F0810010060;
        main_rom[1616]=64'h0009250800010080; main_rom[1617]=64'h0009250800010080; main_rom[1618]=64'h00093F0810010080; main_rom[1619]=64'h00093F0810010080;
        main_rom[1620]=64'h00092508000100A0; main_rom[1621]=64'h00092508000100A0; main_rom[1622]=64'h00093F08100100A0; main_rom[1623]=64'h00093F08100100A0;
        main_rom[1624]=64'h00092508000100C0; main_rom[1625]=64'h00092508000100C0; main_rom[1626]=64'h00093F08100100C0; main_rom[1627]=64'h00093F08100100C0;
        main_rom[1628]=64'h00092508000100E0; main_rom[1629]=64'h00092508000100E0; main_rom[1630]=64'h00093F08100100E0; main_rom[1631]=64'h00093F08100100E0;
        main_rom[1632]=64'h0009250800010100; main_rom[1633]=64'h0009250800010100; main_rom[1634]=64'h00093F0810010100; main_rom[1635]=64'h00093F0810010100;
        main_rom[1636]=64'h0009250800010120; main_rom[1637]=64'h0009250800010120; main_rom[1638]=64'h00093F0810010120; main_rom[1639]=64'h00093F0810010120;
        main_rom[1640]=64'h0009250800010140; main_rom[1641]=64'h0009250800010140; main_rom[1642]=64'h00093F0810010140; main_rom[1643]=64'h00093F0810010140;
        main_rom[1644]=64'h0009250800010160; main_rom[1645]=64'h0009250800010160; main_rom[1646]=64'h00093F0810010160; main_rom[1647]=64'h00093F0810010160;
        main_rom[1648]=64'h0009250800010180; main_rom[1649]=64'h0009250800010180; main_rom[1650]=64'h00093F0810010180; main_rom[1651]=64'h00093F0810010180;
        main_rom[1652]=64'h00092508000101A0; main_rom[1653]=64'h00092508000101A0; main_rom[1654]=64'h00093F08100101A0; main_rom[1655]=64'h00093F08100101A0;
        main_rom[1656]=64'h00092508000101C0; main_rom[1657]=64'h00092508000101C0; main_rom[1658]=64'h00093F08100101C0; main_rom[1659]=64'h00093F08100101C0;
        main_rom[1660]=64'h00092508000101E0; main_rom[1661]=64'h00092508000101E0; main_rom[1662]=64'h00093F08100101E0; main_rom[1663]=64'h00093F08100101E0;
        main_rom[1664]=64'h89C03F0800020000; main_rom[1665]=64'h89C03F0800040000; main_rom[1666]=64'h89C03F0800020000; main_rom[1667]=64'h89C03F0800040000;
        main_rom[1668]=64'h8A403F0800020000; main_rom[1669]=64'h8A403F0800040000; main_rom[1670]=64'h8A403F0800020000; main_rom[1671]=64'h8A403F0800040000;
        main_rom[1672]=64'h000BBE0800040000; main_rom[1673]=64'h000BBE0800040000; main_rom[1674]=64'h000BBE0800040000; main_rom[1675]=64'h000BBE0800040000;
        main_rom[1676]=64'h00067F2882023200; main_rom[1677]=64'h00067F2882043200; main_rom[1678]=64'hF7803F0800023200; main_rom[1679]=64'hF8403F0800043200;
        main_rom[1680]=64'h0005E52982022E00; main_rom[1681]=64'h0005E52982042E00; main_rom[1682]=64'h80C03F0800022E00; main_rom[1683]=64'h80C03F0800042E00;
        main_rom[1684]=64'h0005E52082022E00; main_rom[1685]=64'h0005E52082042E00; main_rom[1686]=64'h80C03F0800022E00; main_rom[1687]=64'h80C03F0800042E00;
        main_rom[1688]=64'h00003F0800020010; main_rom[1689]=64'h00003F0800040010; main_rom[1690]=64'h00003F0800020010; main_rom[1691]=64'h00003F0800040010;
        main_rom[1692]=64'h00003F0800020010; main_rom[1693]=64'h00003F0800040010; main_rom[1694]=64'h00003F0800020010; main_rom[1695]=64'h00003F0800040010;
        main_rom[1696]=64'h89C03F0800020000; main_rom[1697]=64'h89C03F0800040000; main_rom[1698]=64'h89C03F0800020000; main_rom[1699]=64'h89C03F0800040000;
        main_rom[1700]=64'h8A403F0800020000; main_rom[1701]=64'h8A403F0800040000; main_rom[1702]=64'h8A403F0800020000; main_rom[1703]=64'h8A403F0800040000;
        main_rom[1704]=64'hE4003F0800020000; main_rom[1705]=64'hE4003F0800040000; main_rom[1706]=64'hE4003F0800020000; main_rom[1707]=64'hE4003F0800040000;
        main_rom[1708]=64'h0006A52882023400; main_rom[1709]=64'h0006A52882043400; main_rom[1710]=64'hF9003F0800023408; main_rom[1711]=64'hF9C03F0800043408;
        main_rom[1712]=64'h0006252982023000; main_rom[1713]=64'h0006252982043000; main_rom[1714]=64'h80C03F0800023000; main_rom[1715]=64'h80C03F0800043000;
        main_rom[1716]=64'h0006252082023000; main_rom[1717]=64'h0006252082043000; main_rom[1718]=64'h80C03F0800023000; main_rom[1719]=64'h80C03F0800043000;
        main_rom[1720]=64'h00003F0800020010; main_rom[1721]=64'h00003F0800040010; main_rom[1722]=64'h00003F0800020010; main_rom[1723]=64'h00003F0800040010;
        main_rom[1724]=64'h87003F0800020000; main_rom[1725]=64'h87003F0800040000; main_rom[1726]=64'h87003F0800020000; main_rom[1727]=64'h87003F0800040000;
        main_rom[1728]=64'h84003F0800010000; main_rom[1729]=64'h84003F0800010000; main_rom[1730]=64'h83403F0800010008; main_rom[1731]=64'h83403F0800010008;
        main_rom[1732]=64'h84003F0800020000; main_rom[1733]=64'h84003F0800040000; main_rom[1734]=64'h83403F0800020008; main_rom[1735]=64'h83403F0800040008;
        main_rom[1736]=64'h00003F0800020010; main_rom[1737]=64'h00003F0800040010; main_rom[1738]=64'h8C003F0800020000; main_rom[1739]=64'h8C003F0800040000;
        main_rom[1740]=64'h0006E52882023600; main_rom[1741]=64'h0006E52882043600; main_rom[1742]=64'hF9003F0800023608; main_rom[1743]=64'hF9C03F0800043608;
        main_rom[1744]=64'h00003F0800020010; main_rom[1745]=64'h00003F0800040010; main_rom[1746]=64'h8C003F0800020000; main_rom[1747]=64'h8C003F0800040000;
        main_rom[1748]=64'h00003F0800020010; main_rom[1749]=64'h00003F0800040010; main_rom[1750]=64'h8C003F0800020000; main_rom[1751]=64'h8C003F0800040000;
        main_rom[1752]=64'h0008230900028000; main_rom[1753]=64'h0008230900048000; main_rom[1754]=64'h0008230B88020000; main_rom[1755]=64'h0008230B88040000;
        main_rom[1756]=64'h0008630900020000; main_rom[1757]=64'h0008630900040000; main_rom[1758]=64'h0008630B88020000; main_rom[1759]=64'h0008630B88040000;
        main_rom[1760]=64'h00003F0800020010; main_rom[1761]=64'h00003F0800040010; main_rom[1762]=64'h00003F0800020010; main_rom[1763]=64'h00003F0800040010;
        main_rom[1764]=64'h00003F0800020010; main_rom[1765]=64'h00003F0800040010; main_rom[1766]=64'h00003F0800020010; main_rom[1767]=64'h00003F0800040010;
        main_rom[1768]=64'h00003F0800020010; main_rom[1769]=64'h00003F0800040010; main_rom[1770]=64'h00003F0800020010; main_rom[1771]=64'h00003F0800040010;
        main_rom[1772]=64'h0007252882023800; main_rom[1773]=64'h0007252882043800; main_rom[1774]=64'hF9003F0800023808; main_rom[1775]=64'hF9C03F0800043808;
        main_rom[1776]=64'h0007631902020000; main_rom[1777]=64'h0007631902040000; main_rom[1778]=64'h0007631B8A020000; main_rom[1779]=64'h0007631B8A040000;
        main_rom[1780]=64'h0007A31902020000; main_rom[1781]=64'h0007A31902040000; main_rom[1782]=64'h0007A31B8A020000; main_rom[1783]=64'h0007A31B8A040000;
        main_rom[1784]=64'h0008A30900028000; main_rom[1785]=64'h0008A30900048000; main_rom[1786]=64'h0008A30B88020000; main_rom[1787]=64'h0008A30B88040000;
        main_rom[1788]=64'h0008E30900020000; main_rom[1789]=64'h0008E30900040000; main_rom[1790]=64'h0008E30B88020000; main_rom[1791]=64'h0008E30B88040000;
        main_rom[1792]=64'h82C03F0800010000; main_rom[1793]=64'h82C03F0800010000; main_rom[1794]=64'h82403F0800010008; main_rom[1795]=64'h82403F0800010008;
        main_rom[1796]=64'h82C03F0800020000; main_rom[1797]=64'h82C03F0800040000; main_rom[1798]=64'h82403F0800020008; main_rom[1799]=64'h82403F0800040008;
        main_rom[1800]=64'h00003F0800020010; main_rom[1801]=64'h00003F0800040010; main_rom[1802]=64'h00003F0800020010; main_rom[1803]=64'h00003F0800040010;
        main_rom[1804]=64'h00003F0800020010; main_rom[1805]=64'h00003F0800040010; main_rom[1806]=64'h00003F0800020010; main_rom[1807]=64'h00003F0800040010;
        main_rom[1808]=64'h00003F0800020010; main_rom[1809]=64'h00003F0800040010; main_rom[1810]=64'h00003F0800020010; main_rom[1811]=64'h00003F0800040010;
        main_rom[1812]=64'h00003F0800020010; main_rom[1813]=64'h00003F0800040010; main_rom[1814]=64'h00003F0800020010; main_rom[1815]=64'h00003F0800040010;
        main_rom[1816]=64'h00003F0800020010; main_rom[1817]=64'h00003F0800040010; main_rom[1818]=64'h00003F0800020010; main_rom[1819]=64'h00003F0800040010;
        main_rom[1820]=64'h00003F0800020010; main_rom[1821]=64'h00003F0800040010; main_rom[1822]=64'h00003F0800020010; main_rom[1823]=64'h00003F0800040010;
        main_rom[1824]=64'h0007C00800040000; main_rom[1825]=64'h0007C00800040000; main_rom[1826]=64'h0007C00800040000; main_rom[1827]=64'h0007C00800040000;
        main_rom[1828]=64'h0007C21800040000; main_rom[1829]=64'h0007C21800040000; main_rom[1830]=64'h0007C21800040000; main_rom[1831]=64'h0007C21800040000;
        main_rom[1832]=64'h0007C42800040000; main_rom[1833]=64'h0007C42800040000; main_rom[1834]=64'h0007C42800040000; main_rom[1835]=64'h0007C42800040000;
        main_rom[1836]=64'h0007C63800040000; main_rom[1837]=64'h0007C63800040000; main_rom[1838]=64'h0007C63800040000; main_rom[1839]=64'h0007C63800040000;
        main_rom[1840]=64'h0007C84800040000; main_rom[1841]=64'h0007C84800040000; main_rom[1842]=64'h0007C84800040000; main_rom[1843]=64'h0007C84800040000;
        main_rom[1844]=64'h0007CA5800040000; main_rom[1845]=64'h0007CA5800040000; main_rom[1846]=64'h0007CA5800040000; main_rom[1847]=64'h0007CA5800040000;
        main_rom[1848]=64'h0007CC6800040000; main_rom[1849]=64'h0007CC6800040000; main_rom[1850]=64'h0007CC6800040000; main_rom[1851]=64'h0007CC6800040000;
        main_rom[1852]=64'h0007CE7800040000; main_rom[1853]=64'h0007CE7800040000; main_rom[1854]=64'h0007CE7800040000; main_rom[1855]=64'h0007CE7800040000;
        main_rom[1856]=64'h00003F0800020010; main_rom[1857]=64'h00003F0800040010; main_rom[1858]=64'h00003F0800020010; main_rom[1859]=64'h00003F0800040010;
        main_rom[1860]=64'hF0803F08000400C2; main_rom[1861]=64'hF0803F08000400C2; main_rom[1862]=64'hF0803F08000400C2; main_rom[1863]=64'hF0803F08000400C2;
        main_rom[1864]=64'hF0803F08000400C2; main_rom[1865]=64'hF0803F08000400C2; main_rom[1866]=64'hF0803F08000400C2; main_rom[1867]=64'hF0803F08000400C2;
        main_rom[1868]=64'hF0803F08000400C2; main_rom[1869]=64'hF0803F08000400C2; main_rom[1870]=64'hF0803F08000400C2; main_rom[1871]=64'hF0803F08000400C2;
        main_rom[1872]=64'h00003F0800020010; main_rom[1873]=64'h00003F0800040010; main_rom[1874]=64'h00003F0800020010; main_rom[1875]=64'h00003F0800040010;
        main_rom[1876]=64'hF0803F08000400C2; main_rom[1877]=64'hF0803F08000400C2; main_rom[1878]=64'hF0803F08000400C2; main_rom[1879]=64'hF0803F08000400C2;
        main_rom[1880]=64'h00003F0800020010; main_rom[1881]=64'h00003F0800040010; main_rom[1882]=64'h00003F0800020010; main_rom[1883]=64'h00003F0800040010;
        main_rom[1884]=64'h00003F0800020010; main_rom[1885]=64'h00003F0800040010; main_rom[1886]=64'h00003F0800020010; main_rom[1887]=64'h00003F0800040010;
        main_rom[1888]=64'hF0803F08000400C2; main_rom[1889]=64'hF0803F08000400C2; main_rom[1890]=64'hF0803F08000400C2; main_rom[1891]=64'hF0803F08000400C2;
        main_rom[1892]=64'hF0803F08000400C2; main_rom[1893]=64'hF0803F08000400C2; main_rom[1894]=64'hF0803F08000400C2; main_rom[1895]=64'hF0803F08000400C2;
        main_rom[1896]=64'h00003F0800020010; main_rom[1897]=64'h00003F0800040010; main_rom[1898]=64'h00003F0800020010; main_rom[1899]=64'h00003F0800040010;
        main_rom[1900]=64'hF0803F08000400C2; main_rom[1901]=64'hF0803F08000400C2; main_rom[1902]=64'hF0803F08000400C2; main_rom[1903]=64'hF0803F08000400C2;
        main_rom[1904]=64'hF0803F08000400C2; main_rom[1905]=64'hF0803F08000400C2; main_rom[1906]=64'hF0803F08000400C2; main_rom[1907]=64'hF0803F08000400C2;
        main_rom[1908]=64'hF0803F08000400C2; main_rom[1909]=64'hF0803F08000400C2; main_rom[1910]=64'hF0803F08000400C2; main_rom[1911]=64'hF0803F08000400C2;
        main_rom[1912]=64'h00003F0800020010; main_rom[1913]=64'h00003F0800040010; main_rom[1914]=64'h00003F0800020010; main_rom[1915]=64'h00003F0800040010;
        main_rom[1916]=64'hF0803F08000400C2; main_rom[1917]=64'hF0803F08000400C2; main_rom[1918]=64'hF0803F08000400C2; main_rom[1919]=64'hF0803F08000400C2;
        main_rom[1920]=64'h00003F0800020010; main_rom[1921]=64'h00003F0800040010; main_rom[1922]=64'h00003F0800020010; main_rom[1923]=64'h00003F0800040010;
        main_rom[1924]=64'hF0803F08000400C2; main_rom[1925]=64'hF0803F08000400C2; main_rom[1926]=64'hF0803F08000400C2; main_rom[1927]=64'hF0803F08000400C2;
        main_rom[1928]=64'hF0803F08000400C2; main_rom[1929]=64'hF0803F08000400C2; main_rom[1930]=64'hF0803F08000400C2; main_rom[1931]=64'hF0803F08000400C2;
        main_rom[1932]=64'h00003F0800020010; main_rom[1933]=64'h00003F0800040010; main_rom[1934]=64'h00003F0800020010; main_rom[1935]=64'h00003F0800040010;
        main_rom[1936]=64'h00003F0800020010; main_rom[1937]=64'h00003F0800040010; main_rom[1938]=64'h00003F0800020010; main_rom[1939]=64'h00003F0800040010;
        main_rom[1940]=64'hF0803F08000400C2; main_rom[1941]=64'hF0803F08000400C2; main_rom[1942]=64'hF0803F08000400C2; main_rom[1943]=64'hF0803F08000400C2;
        main_rom[1944]=64'h00003F0800020010; main_rom[1945]=64'h00003F0800040010; main_rom[1946]=64'h00003F0800020010; main_rom[1947]=64'h00003F0800040010;
        main_rom[1948]=64'h00003F0800020010; main_rom[1949]=64'h00003F0800040010; main_rom[1950]=64'h00003F0800020010; main_rom[1951]=64'h00003F0800040010;
        main_rom[1952]=64'hF0803F08000400C2; main_rom[1953]=64'hF0803F08000400C2; main_rom[1954]=64'hF0803F08000400C2; main_rom[1955]=64'hF0803F08000400C2;
        main_rom[1956]=64'hF0803F08000400C2; main_rom[1957]=64'hF0803F08000400C2; main_rom[1958]=64'hF0803F08000400C2; main_rom[1959]=64'hF0803F08000400C2;
        main_rom[1960]=64'h00003F0800020010; main_rom[1961]=64'h00003F0800040010; main_rom[1962]=64'h00003F0800020010; main_rom[1963]=64'h00003F0800040010;
        main_rom[1964]=64'hF0803F08000400C2; main_rom[1965]=64'hF0803F08000400C2; main_rom[1966]=64'hF0803F08000400C2; main_rom[1967]=64'hF0803F08000400C2;
        main_rom[1968]=64'hF0803F08000400C2; main_rom[1969]=64'hF0803F08000400C2; main_rom[1970]=64'hF0803F08000400C2; main_rom[1971]=64'hF0803F08000400C2;
        main_rom[1972]=64'hF0803F08000400C2; main_rom[1973]=64'hF0803F08000400C2; main_rom[1974]=64'hF0803F08000400C2; main_rom[1975]=64'hF0803F08000400C2;
        main_rom[1976]=64'h00003F0800020010; main_rom[1977]=64'h00003F0800040010; main_rom[1978]=64'h00003F0800020010; main_rom[1979]=64'h00003F0800040010;
        main_rom[1980]=64'hF0803F08000400C2; main_rom[1981]=64'hF0803F08000400C2; main_rom[1982]=64'hF0803F08000400C2; main_rom[1983]=64'hF0803F08000400C2;
        main_rom[1984]=64'h00003F0800020010; main_rom[1985]=64'h00003F0800040010; main_rom[1986]=64'h00003F0800020010; main_rom[1987]=64'h00003F0800040010;
        main_rom[1988]=64'hF0803F08000400C2; main_rom[1989]=64'hF0803F08000400C2; main_rom[1990]=64'hF0803F08000400C2; main_rom[1991]=64'hF0803F08000400C2;
        main_rom[1992]=64'hF0803F08000400C2; main_rom[1993]=64'hF0803F08000400C2; main_rom[1994]=64'hF0803F08000400C2; main_rom[1995]=64'hF0803F08000400C2;
        main_rom[1996]=64'hF0803F08000400C2; main_rom[1997]=64'hF0803F08000400C2; main_rom[1998]=64'hF0803F08000400C2; main_rom[1999]=64'hF0803F08000400C2;
        main_rom[2000]=64'h00003F0800020010; main_rom[2001]=64'h00003F0800040010; main_rom[2002]=64'h00003F0800020010; main_rom[2003]=64'h00003F0800040010;
        main_rom[2004]=64'hF0803F08000400C2; main_rom[2005]=64'hF0803F08000400C2; main_rom[2006]=64'hF0803F08000400C2; main_rom[2007]=64'hF0803F08000400C2;
        main_rom[2008]=64'h00003F0800020010; main_rom[2009]=64'h00003F0800040010; main_rom[2010]=64'h00003F0800020010; main_rom[2011]=64'h00003F0800040010;
        main_rom[2012]=64'h00003F0800020010; main_rom[2013]=64'h00003F0800040010; main_rom[2014]=64'h00003F0800020010; main_rom[2015]=64'h00003F0800040010;
        main_rom[2016]=64'hF0803F08000400C2; main_rom[2017]=64'hF0803F08000400C2; main_rom[2018]=64'hF0803F08000400C2; main_rom[2019]=64'hF0803F08000400C2;
        main_rom[2020]=64'hF0803F08000400C2; main_rom[2021]=64'hF0803F08000400C2; main_rom[2022]=64'hF0803F08000400C2; main_rom[2023]=64'hF0803F08000400C2;
        main_rom[2024]=64'hF0803F08000400C2; main_rom[2025]=64'hF0803F08000400C2; main_rom[2026]=64'hF0803F08000400C2; main_rom[2027]=64'hF0803F08000400C2;
        main_rom[2028]=64'h00003F0800020010; main_rom[2029]=64'h00003F0800040010; main_rom[2030]=64'h00003F0800020010; main_rom[2031]=64'h00003F0800040010;
        main_rom[2032]=64'hF0803F08000400C2; main_rom[2033]=64'hF0803F08000400C2; main_rom[2034]=64'hF0803F08000400C2; main_rom[2035]=64'hF0803F08000400C2;
        main_rom[2036]=64'hF0803F08000400C2; main_rom[2037]=64'hF0803F08000400C2; main_rom[2038]=64'hF0803F08000400C2; main_rom[2039]=64'hF0803F08000400C2;
        main_rom[2040]=64'hF0803F08000400C2; main_rom[2041]=64'hF0803F08000400C2; main_rom[2042]=64'hF0803F08000400C2; main_rom[2043]=64'hF0803F08000400C2;
        main_rom[2044]=64'h00003F0800020010; main_rom[2045]=64'h00003F0800040010; main_rom[2046]=64'h00003F0800020010; main_rom[2047]=64'h00003F0800040010;
        grp_rom[   0]=64'h0000E52982010600; grp_rom[   1]=64'h0000E52982010600; grp_rom[   2]=64'h80403F0800010608; grp_rom[   3]=64'h80403F0800010608;
        grp_rom[   4]=64'h0001252982010800; grp_rom[   5]=64'h0001252982010800; grp_rom[   6]=64'h80403F0800010808; grp_rom[   7]=64'h80403F0800010808;
        grp_rom[   8]=64'h0001652982010A00; grp_rom[   9]=64'h0001652982010A00; grp_rom[  10]=64'h80403F0800010A08; grp_rom[  11]=64'h80403F0800010A08;
        grp_rom[  12]=64'h0001A52982010C00; grp_rom[  13]=64'h0001A52982010C00; grp_rom[  14]=64'h80403F0800010C08; grp_rom[  15]=64'h80403F0800010C08;
        grp_rom[  16]=64'h0001E52982010E00; grp_rom[  17]=64'h0001E52982010E00; grp_rom[  18]=64'h80403F0800010E08; grp_rom[  19]=64'h80403F0800010E08;
        grp_rom[  20]=64'h0002252982011000; grp_rom[  21]=64'h0002252982011000; grp_rom[  22]=64'h80403F0800011008; grp_rom[  23]=64'h80403F0800011008;
        grp_rom[  24]=64'h0002652982011200; grp_rom[  25]=64'h0002652982011200; grp_rom[  26]=64'h80403F0800011208; grp_rom[  27]=64'h80403F0800011208;
        grp_rom[  28]=64'h0002BF2982011400; grp_rom[  29]=64'h0002BF2982011400; grp_rom[  30]=64'h0002BF798A011400; grp_rom[  31]=64'h0002BF798A011400;
        grp_rom[  32]=64'h0000E52982020600; grp_rom[  33]=64'h0000E52982040600; grp_rom[  34]=64'h80403F0800020608; grp_rom[  35]=64'h80403F0800040608;
        grp_rom[  36]=64'h0001252982020800; grp_rom[  37]=64'h0001252982040800; grp_rom[  38]=64'h80403F0800020808; grp_rom[  39]=64'h80403F0800040808;
        grp_rom[  40]=64'h0001652982020A00; grp_rom[  41]=64'h0001652982040A00; grp_rom[  42]=64'h80403F0800020A08; grp_rom[  43]=64'h80403F0800040A08;
        grp_rom[  44]=64'h0001A52982020C00; grp_rom[  45]=64'h0001A52982040C00; grp_rom[  46]=64'h80403F0800020C08; grp_rom[  47]=64'h80403F0800040C08;
        grp_rom[  48]=64'h0001E52982020E00; grp_rom[  49]=64'h0001E52982040E00; grp_rom[  50]=64'h80403F0800020E08; grp_rom[  51]=64'h80403F0800040E08;
        grp_rom[  52]=64'h0002252982021000; grp_rom[  53]=64'h0002252982041000; grp_rom[  54]=64'h80403F0800021008; grp_rom[  55]=64'h80403F0800041008;
        grp_rom[  56]=64'h0002652982021200; grp_rom[  57]=64'h0002652982041200; grp_rom[  58]=64'h80403F0800021208; grp_rom[  59]=64'h80403F0800041208;
        grp_rom[  60]=64'h0002BF2982021400; grp_rom[  61]=64'h0002BF2982041400; grp_rom[  62]=64'h0002BF798A021400; grp_rom[  63]=64'h0002BF798A041400;
        grp_rom[  64]=64'h0000E52982010600; grp_rom[  65]=64'h0000E52982010600; grp_rom[  66]=64'h80403F0800010608; grp_rom[  67]=64'h80403F0800010608;
        grp_rom[  68]=64'h0001252982010800; grp_rom[  69]=64'h0001252982010800; grp_rom[  70]=64'h80403F0800010808; grp_rom[  71]=64'h80403F0800010808;
        grp_rom[  72]=64'h0001652982010A00; grp_rom[  73]=64'h0001652982010A00; grp_rom[  74]=64'h80403F0800010A08; grp_rom[  75]=64'h80403F0800010A08;
        grp_rom[  76]=64'h0001A52982010C00; grp_rom[  77]=64'h0001A52982010C00; grp_rom[  78]=64'h80403F0800010C08; grp_rom[  79]=64'h80403F0800010C08;
        grp_rom[  80]=64'h0001E52982010E00; grp_rom[  81]=64'h0001E52982010E00; grp_rom[  82]=64'h80403F0800010E08; grp_rom[  83]=64'h80403F0800010E08;
        grp_rom[  84]=64'h0002252982011000; grp_rom[  85]=64'h0002252982011000; grp_rom[  86]=64'h80403F0800011008; grp_rom[  87]=64'h80403F0800011008;
        grp_rom[  88]=64'h0002652982011200; grp_rom[  89]=64'h0002652982011200; grp_rom[  90]=64'h80403F0800011208; grp_rom[  91]=64'h80403F0800011208;
        grp_rom[  92]=64'h0002BF2982011400; grp_rom[  93]=64'h0002BF2982011400; grp_rom[  94]=64'h0002BF798A011400; grp_rom[  95]=64'h0002BF798A011400;
        grp_rom[  96]=64'h0000E52982020600; grp_rom[  97]=64'h0000E52982040600; grp_rom[  98]=64'h80403F0800020608; grp_rom[  99]=64'h80403F0800040608;
        grp_rom[ 100]=64'h0001252982020800; grp_rom[ 101]=64'h0001252982040800; grp_rom[ 102]=64'h80403F0800020808; grp_rom[ 103]=64'h80403F0800040808;
        grp_rom[ 104]=64'h0001652982020A00; grp_rom[ 105]=64'h0001652982040A00; grp_rom[ 106]=64'h80403F0800020A08; grp_rom[ 107]=64'h80403F0800040A08;
        grp_rom[ 108]=64'h0001A52982020C00; grp_rom[ 109]=64'h0001A52982040C00; grp_rom[ 110]=64'h80403F0800020C08; grp_rom[ 111]=64'h80403F0800040C08;
        grp_rom[ 112]=64'h0001E52982020E00; grp_rom[ 113]=64'h0001E52982040E00; grp_rom[ 114]=64'h80403F0800020E08; grp_rom[ 115]=64'h80403F0800040E08;
        grp_rom[ 116]=64'h0002252982021000; grp_rom[ 117]=64'h0002252982041000; grp_rom[ 118]=64'h80403F0800021008; grp_rom[ 119]=64'h80403F0800041008;
        grp_rom[ 120]=64'h0002652982021200; grp_rom[ 121]=64'h0002652982041200; grp_rom[ 122]=64'h80403F0800021208; grp_rom[ 123]=64'h80403F0800041208;
        grp_rom[ 124]=64'h0002BF2982021400; grp_rom[ 125]=64'h0002BF2982041400; grp_rom[ 126]=64'h0002BF798A021400; grp_rom[ 127]=64'h0002BF798A041400;
        grp_rom[ 128]=64'h0000A50D00020000; grp_rom[ 129]=64'h0000A50D00040000; grp_rom[ 130]=64'h0000BF0D10020000; grp_rom[ 131]=64'h0000BF0D10020000;
        grp_rom[ 132]=64'h0200A50D00020000; grp_rom[ 133]=64'h0200A50D00040000; grp_rom[ 134]=64'h0200BF0D10020000; grp_rom[ 135]=64'h0200BF0D10020000;
        grp_rom[ 136]=64'h0400A50D00020000; grp_rom[ 137]=64'h0400A50D00040000; grp_rom[ 138]=64'h0400BF0D10020000; grp_rom[ 139]=64'h0400BF0D10020000;
        grp_rom[ 140]=64'h0600A50D00020000; grp_rom[ 141]=64'h0600A50D00040000; grp_rom[ 142]=64'h0600BF0D10020000; grp_rom[ 143]=64'h0600BF0D10020000;
        grp_rom[ 144]=64'h0800A50D00020000; grp_rom[ 145]=64'h0800A50D00040000; grp_rom[ 146]=64'h0800BF0D10020000; grp_rom[ 147]=64'h0800BF0D10020000;
        grp_rom[ 148]=64'h0A00A50D00020000; grp_rom[ 149]=64'h0A00A50D00040000; grp_rom[ 150]=64'h0A00BF0D10020000; grp_rom[ 151]=64'h0A00BF0D10020000;
        grp_rom[ 152]=64'h00003F0800020010; grp_rom[ 153]=64'h00003F0800040010; grp_rom[ 154]=64'h00003F0800020010; grp_rom[ 155]=64'h00003F0800040010;
        grp_rom[ 156]=64'h00003F0800020010; grp_rom[ 157]=64'h00003F0800040010; grp_rom[ 158]=64'h00003F0800020010; grp_rom[ 159]=64'h00003F0800040010;
        grp_rom[ 160]=64'h8B003F0800020000; grp_rom[ 161]=64'h8B003F0800020000; grp_rom[ 162]=64'h8B003F0800020000; grp_rom[ 163]=64'h8B003F0800020000;
        grp_rom[ 164]=64'h00003F0800020010; grp_rom[ 165]=64'h00003F0800040010; grp_rom[ 166]=64'h00003F0800020010; grp_rom[ 167]=64'h00003F0800040010;
        grp_rom[ 168]=64'h8B003F0800020000; grp_rom[ 169]=64'h8B003F0800020000; grp_rom[ 170]=64'h8B003F0800020000; grp_rom[ 171]=64'h8B003F0800020000;
        grp_rom[ 172]=64'h8B003F0800020000; grp_rom[ 173]=64'h8B003F0800020000; grp_rom[ 174]=64'h8B003F0800020000; grp_rom[ 175]=64'h8B003F0800020000;
        grp_rom[ 176]=64'h8B003F0800020000; grp_rom[ 177]=64'h8B003F0800020000; grp_rom[ 178]=64'h8B003F0800020000; grp_rom[ 179]=64'h8B003F0800020000;
        grp_rom[ 180]=64'h8B003F0800020000; grp_rom[ 181]=64'h8B003F0800020000; grp_rom[ 182]=64'h8B003F0800020000; grp_rom[ 183]=64'h8B003F0800020000;
        grp_rom[ 184]=64'h00003F0800020010; grp_rom[ 185]=64'h00003F0800040010; grp_rom[ 186]=64'h00003F0800020010; grp_rom[ 187]=64'h00003F0800040010;
        grp_rom[ 188]=64'h00003F0800020010; grp_rom[ 189]=64'h00003F0800040010; grp_rom[ 190]=64'h00003F0800020010; grp_rom[ 191]=64'h00003F0800040010;
        grp_rom[ 192]=64'h0000A50BC8220000; grp_rom[ 193]=64'h0000A50BC8240000; grp_rom[ 194]=64'h89403F0800020000; grp_rom[ 195]=64'h89403F0800040000;
        grp_rom[ 196]=64'h00003F0800020010; grp_rom[ 197]=64'h00003F0800040010; grp_rom[ 198]=64'h00003F0800020010; grp_rom[ 199]=64'h00003F0800040010;
        grp_rom[ 200]=64'h00003F0800020010; grp_rom[ 201]=64'h00003F0800040010; grp_rom[ 202]=64'h00003F0800020010; grp_rom[ 203]=64'h00003F0800040010;
        grp_rom[ 204]=64'h00003F0800020010; grp_rom[ 205]=64'h00003F0800040010; grp_rom[ 206]=64'h00003F0800020010; grp_rom[ 207]=64'h00003F0800040010;
        grp_rom[ 208]=64'h00003F0800020010; grp_rom[ 209]=64'h00003F0800040010; grp_rom[ 210]=64'h00003F0800020010; grp_rom[ 211]=64'h00003F0800040010;
        grp_rom[ 212]=64'h00003F0800020010; grp_rom[ 213]=64'h00003F0800040010; grp_rom[ 214]=64'h00003F0800020010; grp_rom[ 215]=64'h00003F0800040010;
        grp_rom[ 216]=64'h00003F0800020010; grp_rom[ 217]=64'h00003F0800040010; grp_rom[ 218]=64'h00003F0800020010; grp_rom[ 219]=64'h00003F0800040010;
        grp_rom[ 220]=64'h00003F0800020010; grp_rom[ 221]=64'h00003F0800040010; grp_rom[ 222]=64'h00003F0800020010; grp_rom[ 223]=64'h00003F0800040010;
        grp_rom[ 224]=64'h0014252982012000; grp_rom[ 225]=64'h0014252982012000; grp_rom[ 226]=64'h80C03F0800012000; grp_rom[ 227]=64'h80C03F0800012000;
        grp_rom[ 228]=64'h0014652982012200; grp_rom[ 229]=64'h0014652982012200; grp_rom[ 230]=64'h80C03F0800012200; grp_rom[ 231]=64'h80C03F0800012200;
        grp_rom[ 232]=64'h0014A52982012400; grp_rom[ 233]=64'h0014A52982012400; grp_rom[ 234]=64'h80C03F0800012400; grp_rom[ 235]=64'h80C03F0800012400;
        grp_rom[ 236]=64'h0014E52982012600; grp_rom[ 237]=64'h0014E52982012600; grp_rom[ 238]=64'h80C03F0800012600; grp_rom[ 239]=64'h80C03F0800012600;
        grp_rom[ 240]=64'h0015252982012800; grp_rom[ 241]=64'h0015252982012800; grp_rom[ 242]=64'h80C03F0800012800; grp_rom[ 243]=64'h80C03F0800012800;
        grp_rom[ 244]=64'h0015652982012A00; grp_rom[ 245]=64'h0015652982012A00; grp_rom[ 246]=64'h80C03F0800012A00; grp_rom[ 247]=64'h80C03F0800012A00;
        grp_rom[ 248]=64'h0015252982012800; grp_rom[ 249]=64'h0015252982012800; grp_rom[ 250]=64'h80C03F0800012800; grp_rom[ 251]=64'h80C03F0800012800;
        grp_rom[ 252]=64'h0015A52982012C00; grp_rom[ 253]=64'h0015A52982012C00; grp_rom[ 254]=64'h80C03F0800012C00; grp_rom[ 255]=64'h80C03F0800012C00;
        grp_rom[ 256]=64'h0014252982022000; grp_rom[ 257]=64'h0014252982042000; grp_rom[ 258]=64'h80C03F0800022000; grp_rom[ 259]=64'h80C03F0800042000;
        grp_rom[ 260]=64'h0014652982022200; grp_rom[ 261]=64'h0014652982042200; grp_rom[ 262]=64'h80C03F0800022200; grp_rom[ 263]=64'h80C03F0800042200;
        grp_rom[ 264]=64'h0014A52982022400; grp_rom[ 265]=64'h0014A52982042400; grp_rom[ 266]=64'h80C03F0800022400; grp_rom[ 267]=64'h80C03F0800042400;
        grp_rom[ 268]=64'h0014E52982022600; grp_rom[ 269]=64'h0014E52982042600; grp_rom[ 270]=64'h80C03F0800022600; grp_rom[ 271]=64'h80C03F0800042600;
        grp_rom[ 272]=64'h0015252982022800; grp_rom[ 273]=64'h0015252982042800; grp_rom[ 274]=64'h80C03F0800022800; grp_rom[ 275]=64'h80C03F0800042800;
        grp_rom[ 276]=64'h0015652982022A00; grp_rom[ 277]=64'h0015652982042A00; grp_rom[ 278]=64'h80C03F0800022A00; grp_rom[ 279]=64'h80C03F0800042A00;
        grp_rom[ 280]=64'h0015252982022800; grp_rom[ 281]=64'h0015252982042800; grp_rom[ 282]=64'h80C03F0800022800; grp_rom[ 283]=64'h80C03F0800042800;
        grp_rom[ 284]=64'h0015A52982022C00; grp_rom[ 285]=64'h0015A52982042C00; grp_rom[ 286]=64'h80C03F0800022C00; grp_rom[ 287]=64'h80C03F0800042C00;
        grp_rom[ 288]=64'h0000A50980010000; grp_rom[ 289]=64'h0000A50980010000; grp_rom[ 290]=64'h0000BF0990010000; grp_rom[ 291]=64'h0000BF0990010000;
        grp_rom[ 292]=64'h00003F0800020010; grp_rom[ 293]=64'h00003F0800040010; grp_rom[ 294]=64'h00003F0800020010; grp_rom[ 295]=64'h00003F0800040010;
        grp_rom[ 296]=64'h00003F0800020010; grp_rom[ 297]=64'h00003F0800040010; grp_rom[ 298]=64'h00003F0800020010; grp_rom[ 299]=64'h00003F0800040010;
        grp_rom[ 300]=64'h00003F0800020010; grp_rom[ 301]=64'h00003F0800040010; grp_rom[ 302]=64'h00003F0800020010; grp_rom[ 303]=64'h00003F0800040010;
        grp_rom[ 304]=64'h00003F0800020010; grp_rom[ 305]=64'h00003F0800040010; grp_rom[ 306]=64'h00003F0800020010; grp_rom[ 307]=64'h00003F0800040010;
        grp_rom[ 308]=64'h00003F0800020010; grp_rom[ 309]=64'h00003F0800040010; grp_rom[ 310]=64'h00003F0800020010; grp_rom[ 311]=64'h00003F0800040010;
        grp_rom[ 312]=64'h00003F0800020010; grp_rom[ 313]=64'h00003F0800040010; grp_rom[ 314]=64'h00003F0800020010; grp_rom[ 315]=64'h00003F0800040010;
        grp_rom[ 316]=64'h00003F0800020010; grp_rom[ 317]=64'h00003F0800040010; grp_rom[ 318]=64'h00003F0800020010; grp_rom[ 319]=64'h00003F0800040010;
        grp_rom[ 320]=64'h0000A50980020000; grp_rom[ 321]=64'h0000A50980040000; grp_rom[ 322]=64'h0000BF0990020000; grp_rom[ 323]=64'h0000BF0990040000;
        grp_rom[ 324]=64'h00003F0800020010; grp_rom[ 325]=64'h00003F0800040010; grp_rom[ 326]=64'h00003F0800020010; grp_rom[ 327]=64'h00003F0800040010;
        grp_rom[ 328]=64'h00003F0800020010; grp_rom[ 329]=64'h00003F0800040010; grp_rom[ 330]=64'h00003F0800020010; grp_rom[ 331]=64'h00003F0800040010;
        grp_rom[ 332]=64'h00003F0800020010; grp_rom[ 333]=64'h00003F0800040010; grp_rom[ 334]=64'h00003F0800020010; grp_rom[ 335]=64'h00003F0800040010;
        grp_rom[ 336]=64'h00003F0800020010; grp_rom[ 337]=64'h00003F0800040010; grp_rom[ 338]=64'h00003F0800020010; grp_rom[ 339]=64'h00003F0800040010;
        grp_rom[ 340]=64'h00003F0800020010; grp_rom[ 341]=64'h00003F0800040010; grp_rom[ 342]=64'h00003F0800020010; grp_rom[ 343]=64'h00003F0800040010;
        grp_rom[ 344]=64'h00003F0800020010; grp_rom[ 345]=64'h00003F0800040010; grp_rom[ 346]=64'h00003F0800020010; grp_rom[ 347]=64'h00003F0800040010;
        grp_rom[ 348]=64'h00003F0800020010; grp_rom[ 349]=64'h00003F0800040010; grp_rom[ 350]=64'h00003F0800020010; grp_rom[ 351]=64'h00003F0800040010;
        grp_rom[ 352]=64'h0014252C02012000; grp_rom[ 353]=64'h0014252C02012000; grp_rom[ 354]=64'h80C03F0800012000; grp_rom[ 355]=64'h80C03F0800012000;
        grp_rom[ 356]=64'h0014652C02012200; grp_rom[ 357]=64'h0014652C02012200; grp_rom[ 358]=64'h80C03F0800012200; grp_rom[ 359]=64'h80C03F0800012200;
        grp_rom[ 360]=64'h0014A52C02012400; grp_rom[ 361]=64'h0014A52C02012400; grp_rom[ 362]=64'h80C03F0800012400; grp_rom[ 363]=64'h80C03F0800012400;
        grp_rom[ 364]=64'h0014E52C02012600; grp_rom[ 365]=64'h0014E52C02012600; grp_rom[ 366]=64'h80C03F0800012600; grp_rom[ 367]=64'h80C03F0800012600;
        grp_rom[ 368]=64'h0015252C02012800; grp_rom[ 369]=64'h0015252C02012800; grp_rom[ 370]=64'h80C03F0800012800; grp_rom[ 371]=64'h80C03F0800012800;
        grp_rom[ 372]=64'h0015652C02012A00; grp_rom[ 373]=64'h0015652C02012A00; grp_rom[ 374]=64'h80C03F0800012A00; grp_rom[ 375]=64'h80C03F0800012A00;
        grp_rom[ 376]=64'h0015252C02012800; grp_rom[ 377]=64'h0015252C02012800; grp_rom[ 378]=64'h80C03F0800012800; grp_rom[ 379]=64'h80C03F0800012800;
        grp_rom[ 380]=64'h0015A52C02012C00; grp_rom[ 381]=64'h0015A52C02012C00; grp_rom[ 382]=64'h80C03F0800012C00; grp_rom[ 383]=64'h80C03F0800012C00;
        grp_rom[ 384]=64'h0014252C02022000; grp_rom[ 385]=64'h0014252C02042000; grp_rom[ 386]=64'h80C03F0800022000; grp_rom[ 387]=64'h80C03F0800042000;
        grp_rom[ 388]=64'h0014652C02022200; grp_rom[ 389]=64'h0014652C02042200; grp_rom[ 390]=64'h80C03F0800022200; grp_rom[ 391]=64'h80C03F0800042200;
        grp_rom[ 392]=64'h0014A52C02022400; grp_rom[ 393]=64'h0014A52C02042400; grp_rom[ 394]=64'h80C03F0800022400; grp_rom[ 395]=64'h80C03F0800042400;
        grp_rom[ 396]=64'h0014E52C02022600; grp_rom[ 397]=64'h0014E52C02042600; grp_rom[ 398]=64'h80C03F0800022600; grp_rom[ 399]=64'h80C03F0800042600;
        grp_rom[ 400]=64'h0015252C02022800; grp_rom[ 401]=64'h0015252C02042800; grp_rom[ 402]=64'h80C03F0800022800; grp_rom[ 403]=64'h80C03F0800042800;
        grp_rom[ 404]=64'h0015652C02022A00; grp_rom[ 405]=64'h0015652C02042A00; grp_rom[ 406]=64'h80C03F0800022A00; grp_rom[ 407]=64'h80C03F0800042A00;
        grp_rom[ 408]=64'h0015252C02022800; grp_rom[ 409]=64'h0015252C02042800; grp_rom[ 410]=64'h80C03F0800022800; grp_rom[ 411]=64'h80C03F0800042800;
        grp_rom[ 412]=64'h0015A52C02022C00; grp_rom[ 413]=64'h0015A52C02042C00; grp_rom[ 414]=64'h80C03F0800022C00; grp_rom[ 415]=64'h80C03F0800042C00;
        grp_rom[ 416]=64'h0014252082012000; grp_rom[ 417]=64'h0014252082012000; grp_rom[ 418]=64'h80C03F0800012000; grp_rom[ 419]=64'h80C03F0800012000;
        grp_rom[ 420]=64'h0014652082012200; grp_rom[ 421]=64'h0014652082012200; grp_rom[ 422]=64'h80C03F0800012200; grp_rom[ 423]=64'h80C03F0800012200;
        grp_rom[ 424]=64'h0014A52082012400; grp_rom[ 425]=64'h0014A52082012400; grp_rom[ 426]=64'h80C03F0800012400; grp_rom[ 427]=64'h80C03F0800012400;
        grp_rom[ 428]=64'h0014E52082012600; grp_rom[ 429]=64'h0014E52082012600; grp_rom[ 430]=64'h80C03F0800012600; grp_rom[ 431]=64'h80C03F0800012600;
        grp_rom[ 432]=64'h0015252082012800; grp_rom[ 433]=64'h0015252082012800; grp_rom[ 434]=64'h80C03F0800012800; grp_rom[ 435]=64'h80C03F0800012800;
        grp_rom[ 436]=64'h0015652082012A00; grp_rom[ 437]=64'h0015652082012A00; grp_rom[ 438]=64'h80C03F0800012A00; grp_rom[ 439]=64'h80C03F0800012A00;
        grp_rom[ 440]=64'h0015252082012800; grp_rom[ 441]=64'h0015252082012800; grp_rom[ 442]=64'h80C03F0800012800; grp_rom[ 443]=64'h80C03F0800012800;
        grp_rom[ 444]=64'h0015A52082012C00; grp_rom[ 445]=64'h0015A52082012C00; grp_rom[ 446]=64'h80C03F0800012C00; grp_rom[ 447]=64'h80C03F0800012C00;
        grp_rom[ 448]=64'h0014252082022000; grp_rom[ 449]=64'h0014252082042000; grp_rom[ 450]=64'h80C03F0800022000; grp_rom[ 451]=64'h80C03F0800042000;
        grp_rom[ 452]=64'h0014652082022200; grp_rom[ 453]=64'h0014652082042200; grp_rom[ 454]=64'h80C03F0800022200; grp_rom[ 455]=64'h80C03F0800042200;
        grp_rom[ 456]=64'h0014A52082022400; grp_rom[ 457]=64'h0014A52082042400; grp_rom[ 458]=64'h80C03F0800022400; grp_rom[ 459]=64'h80C03F0800042400;
        grp_rom[ 460]=64'h0014E52082022600; grp_rom[ 461]=64'h0014E52082042600; grp_rom[ 462]=64'h80C03F0800022600; grp_rom[ 463]=64'h80C03F0800042600;
        grp_rom[ 464]=64'h0015252082022800; grp_rom[ 465]=64'h0015252082042800; grp_rom[ 466]=64'h80C03F0800022800; grp_rom[ 467]=64'h80C03F0800042800;
        grp_rom[ 468]=64'h0015652082022A00; grp_rom[ 469]=64'h0015652082042A00; grp_rom[ 470]=64'h80C03F0800022A00; grp_rom[ 471]=64'h80C03F0800042A00;
        grp_rom[ 472]=64'h0015252082022800; grp_rom[ 473]=64'h0015252082042800; grp_rom[ 474]=64'h80C03F0800022800; grp_rom[ 475]=64'h80C03F0800042800;
        grp_rom[ 476]=64'h0015A52082022C00; grp_rom[ 477]=64'h0015A52082042C00; grp_rom[ 478]=64'h80C03F0800022C00; grp_rom[ 479]=64'h80C03F0800042C00;
        grp_rom[ 480]=64'hF0803F08000200A4; grp_rom[ 481]=64'hF0803F08000400A4; grp_rom[ 482]=64'hF0803F08000200A4; grp_rom[ 483]=64'hF0803F08000400A4;
        grp_rom[ 484]=64'hF0803F0800020024; grp_rom[ 485]=64'hF0803F0800040024; grp_rom[ 486]=64'hF0803F0800020024; grp_rom[ 487]=64'hF0803F0800040024;
        grp_rom[ 488]=64'hF0803F0800020024; grp_rom[ 489]=64'hF0803F0800040024; grp_rom[ 490]=64'hF0803F0800020024; grp_rom[ 491]=64'hF0803F0800040024;
        grp_rom[ 492]=64'hF0803F0800020024; grp_rom[ 493]=64'hF0803F0800040024; grp_rom[ 494]=64'hF0803F0800020024; grp_rom[ 495]=64'hF0803F0800040024;
        grp_rom[ 496]=64'hF0803F0800020024; grp_rom[ 497]=64'hF0803F0800040024; grp_rom[ 498]=64'hF4003F08000200A4; grp_rom[ 499]=64'hF4003F08000400A4;
        grp_rom[ 500]=64'hF0803F0800020084; grp_rom[ 501]=64'hF0803F0800040084; grp_rom[ 502]=64'hF0803F0800020084; grp_rom[ 503]=64'hF0803F0800040084;
        grp_rom[ 504]=64'hF0803F0800020024; grp_rom[ 505]=64'hF0803F0800040024; grp_rom[ 506]=64'hF2003F08000200A4; grp_rom[ 507]=64'hF2003F08000400A4;
        grp_rom[ 508]=64'hF0803F0800020004; grp_rom[ 509]=64'hF0803F0800040004; grp_rom[ 510]=64'hF0803F0800020004; grp_rom[ 511]=64'hF0803F0800040004;
        grp_rom[ 512]=64'hF0803F08000200A4; grp_rom[ 513]=64'hF0803F08000400A4; grp_rom[ 514]=64'hF0803F08000200A4; grp_rom[ 515]=64'hF0803F08000400A4;
        grp_rom[ 516]=64'hF0803F0800020024; grp_rom[ 517]=64'hF0803F0800040024; grp_rom[ 518]=64'hF0803F0800020024; grp_rom[ 519]=64'hF0803F0800040024;
        grp_rom[ 520]=64'hF0803F0800020024; grp_rom[ 521]=64'hF0803F0800040024; grp_rom[ 522]=64'hF0803F0800020024; grp_rom[ 523]=64'hF0803F0800040024;
        grp_rom[ 524]=64'hF0803F0800020024; grp_rom[ 525]=64'hF0803F0800040024; grp_rom[ 526]=64'hF0803F0800020024; grp_rom[ 527]=64'hF0803F0800040024;
        grp_rom[ 528]=64'hF0803F0800020024; grp_rom[ 529]=64'hF0803F0800040024; grp_rom[ 530]=64'hF0803F0800020024; grp_rom[ 531]=64'hF0803F0800040024;
        grp_rom[ 532]=64'hF0803F08000200E4; grp_rom[ 533]=64'hF0803F08000400E4; grp_rom[ 534]=64'hFA803F08000200E4; grp_rom[ 535]=64'hFA803F08000400E4;
        grp_rom[ 536]=64'hF0803F0800020024; grp_rom[ 537]=64'hF0803F0800040024; grp_rom[ 538]=64'hF0803F0800020024; grp_rom[ 539]=64'hF0803F0800040024;
        grp_rom[ 540]=64'hF0803F0800020064; grp_rom[ 541]=64'hF0803F0800040064; grp_rom[ 542]=64'hFB803F0800020064; grp_rom[ 543]=64'hFB803F0800040064;
        grp_rom[ 544]=64'hF0803F08000200C4; grp_rom[ 545]=64'hF0803F08000400C4; grp_rom[ 546]=64'hF0803F08000200C4; grp_rom[ 547]=64'hF0803F08000400C4;
        grp_rom[ 548]=64'hF0803F0800020044; grp_rom[ 549]=64'hF0803F0800040044; grp_rom[ 550]=64'hF0803F0800020044; grp_rom[ 551]=64'hF0803F0800040044;
        grp_rom[ 552]=64'hF0803F0800020044; grp_rom[ 553]=64'hF0803F0800040044; grp_rom[ 554]=64'hF0803F0800020044; grp_rom[ 555]=64'hF0803F0800040044;
        grp_rom[ 556]=64'hF0803F0800020044; grp_rom[ 557]=64'hF0803F0800040044; grp_rom[ 558]=64'hF0803F0800020044; grp_rom[ 559]=64'hF0803F0800040044;
        grp_rom[ 560]=64'hF0803F0800020044; grp_rom[ 561]=64'hF0803F0800040044; grp_rom[ 562]=64'hF4003F08000200A4; grp_rom[ 563]=64'hF4003F08000400A4;
        grp_rom[ 564]=64'hF0803F0800020044; grp_rom[ 565]=64'hF0803F0800040044; grp_rom[ 566]=64'hF0803F0800020044; grp_rom[ 567]=64'hF0803F0800040044;
        grp_rom[ 568]=64'hF0803F0800020044; grp_rom[ 569]=64'hF0803F0800040044; grp_rom[ 570]=64'hF2003F08000200A4; grp_rom[ 571]=64'hF2003F08000400A4;
        grp_rom[ 572]=64'hF0803F0800020004; grp_rom[ 573]=64'hF0803F0800040004; grp_rom[ 574]=64'hF0803F0800020004; grp_rom[ 575]=64'hF0803F0800040004;
        grp_rom[ 576]=64'hF0803F0800020084; grp_rom[ 577]=64'hF0803F0800040084; grp_rom[ 578]=64'hF0803F0800020084; grp_rom[ 579]=64'hF0803F0800040084;
        grp_rom[ 580]=64'hF0803F0800020004; grp_rom[ 581]=64'hF0803F0800040004; grp_rom[ 582]=64'hF0803F0800020004; grp_rom[ 583]=64'hF0803F0800040004;
        grp_rom[ 584]=64'hF0803F0800020004; grp_rom[ 585]=64'hF0803F0800040004; grp_rom[ 586]=64'hF0803F0800020004; grp_rom[ 587]=64'hF0803F0800040004;
        grp_rom[ 588]=64'hF0803F0800020004; grp_rom[ 589]=64'hF0803F0800040004; grp_rom[ 590]=64'hF0803F0800020004; grp_rom[ 591]=64'hF0803F0800040004;
        grp_rom[ 592]=64'hF0803F08000200E4; grp_rom[ 593]=64'hF0803F08000400E4; grp_rom[ 594]=64'hFA803F08000200E4; grp_rom[ 595]=64'hFA803F08000400E4;
        grp_rom[ 596]=64'hF0803F08000200C4; grp_rom[ 597]=64'hF0803F08000400C4; grp_rom[ 598]=64'hF0803F08000200C4; grp_rom[ 599]=64'hF0803F08000400C4;
        grp_rom[ 600]=64'hF0803F0800020064; grp_rom[ 601]=64'hF0803F0800040064; grp_rom[ 602]=64'hFB803F0800020064; grp_rom[ 603]=64'hFB803F0800040064;
        grp_rom[ 604]=64'hF0803F0800020044; grp_rom[ 605]=64'hF0803F0800040044; grp_rom[ 606]=64'hF0803F0800020044; grp_rom[ 607]=64'hF0803F0800040044;
        grp_rom[ 608]=64'h0002FF2982010000; grp_rom[ 609]=64'h0002FF2982010000; grp_rom[ 610]=64'h0002FF798A010000; grp_rom[ 611]=64'h0002FF798A010000;
        grp_rom[ 612]=64'h0002FF2982010000; grp_rom[ 613]=64'h0002FF2982010000; grp_rom[ 614]=64'h0002FF798A010000; grp_rom[ 615]=64'h0002FF798A010000;
        grp_rom[ 616]=64'h0003E52800011E00; grp_rom[ 617]=64'h0003E52800011E00; grp_rom[ 618]=64'h80403F0800011E08; grp_rom[ 619]=64'h80403F0800011E08;
        grp_rom[ 620]=64'h0003A52802011C00; grp_rom[ 621]=64'h0003A52802011C00; grp_rom[ 622]=64'h80403F0800011C08; grp_rom[ 623]=64'h80403F0800011C08;
        grp_rom[ 624]=64'h86003F0800015200; grp_rom[ 625]=64'h86003F0800015200; grp_rom[ 626]=64'h86003F0800015200; grp_rom[ 627]=64'h86003F0800015200;
        grp_rom[ 628]=64'h86003F0800015400; grp_rom[ 629]=64'h86003F0800015400; grp_rom[ 630]=64'h86003F0800015400; grp_rom[ 631]=64'h86003F0800015400;
        grp_rom[ 632]=64'h87C03F0800015600; grp_rom[ 633]=64'h87C03F0800015600; grp_rom[ 634]=64'h87C03F0800015600; grp_rom[ 635]=64'h87C03F0800015600;
        grp_rom[ 636]=64'h87C03F0800015800; grp_rom[ 637]=64'h87C03F0800015800; grp_rom[ 638]=64'h87C03F0800015800; grp_rom[ 639]=64'h87C03F0800015800;
        grp_rom[ 640]=64'h0002FF2982020000; grp_rom[ 641]=64'h0002FF2982040000; grp_rom[ 642]=64'h0002FF798A020000; grp_rom[ 643]=64'h0002FF798A040000;
        grp_rom[ 644]=64'h0002FF2982020000; grp_rom[ 645]=64'h0002FF2982040000; grp_rom[ 646]=64'h0002FF798A020000; grp_rom[ 647]=64'h0002FF798A040000;
        grp_rom[ 648]=64'h0003E52800021E00; grp_rom[ 649]=64'h0003E52800041E00; grp_rom[ 650]=64'h80403F0800021E08; grp_rom[ 651]=64'h80403F0800041E08;
        grp_rom[ 652]=64'h0003A52802021C00; grp_rom[ 653]=64'h0003A52802041C00; grp_rom[ 654]=64'h80403F0800021C08; grp_rom[ 655]=64'h80403F0800041C08;
        grp_rom[ 656]=64'h86003F0800025200; grp_rom[ 657]=64'h86003F0800045200; grp_rom[ 658]=64'h86003F0800025200; grp_rom[ 659]=64'h86003F0800045200;
        grp_rom[ 660]=64'h86003F0800025400; grp_rom[ 661]=64'h86003F0800045400; grp_rom[ 662]=64'h86003F0800025400; grp_rom[ 663]=64'h86003F0800045400;
        grp_rom[ 664]=64'h87C03F0800025600; grp_rom[ 665]=64'h87C03F0800045600; grp_rom[ 666]=64'h87C03F0800025600; grp_rom[ 667]=64'h87C03F0800045600;
        grp_rom[ 668]=64'h87C03F0800025800; grp_rom[ 669]=64'h87C03F0800045800; grp_rom[ 670]=64'h87C03F0800025800; grp_rom[ 671]=64'h87C03F0800045800;
        grp_rom[ 672]=64'h0003252802011800; grp_rom[ 673]=64'h0003252802011800; grp_rom[ 674]=64'h80403F0800011808; grp_rom[ 675]=64'h80403F0800011808;
        grp_rom[ 676]=64'h0003652802011A00; grp_rom[ 677]=64'h0003652802011A00; grp_rom[ 678]=64'h80403F0800011A08; grp_rom[ 679]=64'h80403F0800011A08;
        grp_rom[ 680]=64'h00003F0800010010; grp_rom[ 681]=64'h00003F0800010010; grp_rom[ 682]=64'h00003F0800010010; grp_rom[ 683]=64'h00003F0800010010;
        grp_rom[ 684]=64'h00003F0800010010; grp_rom[ 685]=64'h00003F0800010010; grp_rom[ 686]=64'h00003F0800010010; grp_rom[ 687]=64'h00003F0800010010;
        grp_rom[ 688]=64'h00003F0800010010; grp_rom[ 689]=64'h00003F0800010010; grp_rom[ 690]=64'h00003F0800010010; grp_rom[ 691]=64'h00003F0800010010;
        grp_rom[ 692]=64'h00003F0800010010; grp_rom[ 693]=64'h00003F0800010010; grp_rom[ 694]=64'h00003F0800010010; grp_rom[ 695]=64'h00003F0800010010;
        grp_rom[ 696]=64'h00003F0800010010; grp_rom[ 697]=64'h00003F0800010010; grp_rom[ 698]=64'h00003F0800010010; grp_rom[ 699]=64'h00003F0800010010;
        grp_rom[ 700]=64'h00003F0800010010; grp_rom[ 701]=64'h00003F0800010010; grp_rom[ 702]=64'h00003F0800010010; grp_rom[ 703]=64'h00003F0800010010;
        grp_rom[ 704]=64'h0003252802021800; grp_rom[ 705]=64'h0003252802041800; grp_rom[ 706]=64'h80403F0800021808; grp_rom[ 707]=64'h80403F0800041808;
        grp_rom[ 708]=64'h0003652802021A00; grp_rom[ 709]=64'h0003652802041A00; grp_rom[ 710]=64'h80403F0800021A08; grp_rom[ 711]=64'h80403F0800041A08;
        grp_rom[ 712]=64'h92803F0800020000; grp_rom[ 713]=64'h92803F0800040000; grp_rom[ 714]=64'h92803F0800020000; grp_rom[ 715]=64'h92803F0800040000;
        grp_rom[ 716]=64'h00003F0800020010; grp_rom[ 717]=64'h00003F0800040010; grp_rom[ 718]=64'hAC003F0800020000; grp_rom[ 719]=64'hAC003F0800040000;
        grp_rom[ 720]=64'h93003F0800020000; grp_rom[ 721]=64'h93003F0800040000; grp_rom[ 722]=64'h93003F0800020000; grp_rom[ 723]=64'h93003F0800040000;
        grp_rom[ 724]=64'h00003F0800020010; grp_rom[ 725]=64'h00003F0800040010; grp_rom[ 726]=64'hA7803F0800020000; grp_rom[ 727]=64'hA7803F0800040000;
        grp_rom[ 728]=64'h0000BF09501A0000; grp_rom[ 729]=64'h0000BF09501C0000; grp_rom[ 730]=64'h88C03F0800020000; grp_rom[ 731]=64'h88C03F0800040000;
        grp_rom[ 732]=64'h00003F0800020010; grp_rom[ 733]=64'h00003F0800040010; grp_rom[ 734]=64'h00003F0800020010; grp_rom[ 735]=64'h00003F0800040010;
        grp_rom[ 736]=64'h008CE50800020000; grp_rom[ 737]=64'h008CE50800040000; grp_rom[ 738]=64'h008CFF0810020000; grp_rom[ 739]=64'h008CFF0810020000;
        grp_rom[ 740]=64'h00BCE50800020000; grp_rom[ 741]=64'h00BCE50800040000; grp_rom[ 742]=64'h00BCFF0810020000; grp_rom[ 743]=64'h00BCFF0810020000;
        grp_rom[ 744]=64'hA2C03F0800020000; grp_rom[ 745]=64'hA2C03F0800020000; grp_rom[ 746]=64'hA2C03F0800020000; grp_rom[ 747]=64'hA2C03F0800020000;
        grp_rom[ 748]=64'hA2C03F0800020000; grp_rom[ 749]=64'hA2C03F0800020000; grp_rom[ 750]=64'hA2C03F0800020000; grp_rom[ 751]=64'hA2C03F0800020000;
        grp_rom[ 752]=64'hA4803F0800020000; grp_rom[ 753]=64'hA4803F0800020000; grp_rom[ 754]=64'hA4803F0800020000; grp_rom[ 755]=64'hA4803F0800020000;
        grp_rom[ 756]=64'hA4803F0800020000; grp_rom[ 757]=64'hA4803F0800020000; grp_rom[ 758]=64'hA4803F0800020000; grp_rom[ 759]=64'hA4803F0800020000;
        grp_rom[ 760]=64'h00003F0800020010; grp_rom[ 761]=64'h00003F0800020010; grp_rom[ 762]=64'h00003F0800020010; grp_rom[ 763]=64'h00003F0800020010;
        grp_rom[ 764]=64'h00003F0800020010; grp_rom[ 765]=64'h00003F0800020010; grp_rom[ 766]=64'h00003F0800020010; grp_rom[ 767]=64'h00003F0800020010;
        grp_rom[ 768]=64'h00003F0800020010; grp_rom[ 769]=64'h00003F0800040010; grp_rom[ 770]=64'hA0803F0800020000; grp_rom[ 771]=64'hA0803F0800040000;
        grp_rom[ 772]=64'h00003F0800020010; grp_rom[ 773]=64'h00003F0800040010; grp_rom[ 774]=64'hA0803F0800020000; grp_rom[ 775]=64'hA0803F0800040000;
        grp_rom[ 776]=64'h00003F0800020010; grp_rom[ 777]=64'h00003F0800040010; grp_rom[ 778]=64'hA1803F0800020000; grp_rom[ 779]=64'hA1803F0800040000;
        grp_rom[ 780]=64'h00003F0800020010; grp_rom[ 781]=64'h00003F0800040010; grp_rom[ 782]=64'hA1803F0800020000; grp_rom[ 783]=64'hA1803F0800040000;
        grp_rom[ 784]=64'h01ECE50800020000; grp_rom[ 785]=64'h01ECE50800040000; grp_rom[ 786]=64'h01ECFF0810020000; grp_rom[ 787]=64'h01ECFF0810020000;
        grp_rom[ 788]=64'h00003F0800020010; grp_rom[ 789]=64'h00003F0800040010; grp_rom[ 790]=64'h00003F0800020010; grp_rom[ 791]=64'h00003F0800040010;
        grp_rom[ 792]=64'h01ED3F2800020000; grp_rom[ 793]=64'h01ED3F2800020000; grp_rom[ 794]=64'h01ED3F7808020000; grp_rom[ 795]=64'h01ED3F7808020000;
        grp_rom[ 796]=64'h00003F0800020010; grp_rom[ 797]=64'h00003F0800040010; grp_rom[ 798]=64'h002DFF6800020000; grp_rom[ 799]=64'h002DFF6800040000;
        grp_rom[ 800]=64'h016CE50800040000; grp_rom[ 801]=64'h016CE50800040000; grp_rom[ 802]=64'h016CE50800040000; grp_rom[ 803]=64'h016CE50800040000;
        grp_rom[ 804]=64'h00003F0800020010; grp_rom[ 805]=64'h00003F0800040010; grp_rom[ 806]=64'h00003F0800020010; grp_rom[ 807]=64'h00003F0800040010;
        grp_rom[ 808]=64'h016CE50800040000; grp_rom[ 809]=64'h016CE50800040000; grp_rom[ 810]=64'h016CE50800040000; grp_rom[ 811]=64'h016CE50800040000;
        grp_rom[ 812]=64'h016CE50800040000; grp_rom[ 813]=64'h016CE50800040000; grp_rom[ 814]=64'h016CE50800040000; grp_rom[ 815]=64'h016CE50800040000;
        grp_rom[ 816]=64'h016CE50800040000; grp_rom[ 817]=64'h016CE50800040000; grp_rom[ 818]=64'h016CE50800040000; grp_rom[ 819]=64'h016CE50800040000;
        grp_rom[ 820]=64'h00003F0800020010; grp_rom[ 821]=64'h00003F0800040010; grp_rom[ 822]=64'h00003F0800020010; grp_rom[ 823]=64'h00003F0800040010;
        grp_rom[ 824]=64'h00003F0800020010; grp_rom[ 825]=64'h00003F0800040010; grp_rom[ 826]=64'h00003F0800020010; grp_rom[ 827]=64'h00003F0800040010;
        grp_rom[ 828]=64'h00003F0800020010; grp_rom[ 829]=64'h00003F0800040010; grp_rom[ 830]=64'h00003F0800020010; grp_rom[ 831]=64'h00003F0800040010;
        grp_rom[ 832]=64'h016D3F2800040000; grp_rom[ 833]=64'h016D3F2800040000; grp_rom[ 834]=64'h016D3F2800040000; grp_rom[ 835]=64'h016D3F2800040000;
        grp_rom[ 836]=64'h00003F0800020010; grp_rom[ 837]=64'h00003F0800040010; grp_rom[ 838]=64'h00003F0800020010; grp_rom[ 839]=64'h00003F0800040010;
        grp_rom[ 840]=64'h016D3F2800040000; grp_rom[ 841]=64'h016D3F2800040000; grp_rom[ 842]=64'h016D3F2800040000; grp_rom[ 843]=64'h016D3F2800040000;
        grp_rom[ 844]=64'h016D3F2800040000; grp_rom[ 845]=64'h016D3F2800040000; grp_rom[ 846]=64'h016D3F2800040000; grp_rom[ 847]=64'h016D3F2800040000;
        grp_rom[ 848]=64'h016D3F2800040000; grp_rom[ 849]=64'h016D3F2800040000; grp_rom[ 850]=64'h016D3F2800040000; grp_rom[ 851]=64'h016D3F2800040000;
        grp_rom[ 852]=64'h00003F0800020010; grp_rom[ 853]=64'h00003F0800040010; grp_rom[ 854]=64'h00003F0800020010; grp_rom[ 855]=64'h00003F0800040010;
        grp_rom[ 856]=64'h00003F0800020010; grp_rom[ 857]=64'h00003F0800040010; grp_rom[ 858]=64'h00003F0800020010; grp_rom[ 859]=64'h00003F0800040010;
        grp_rom[ 860]=64'h00003F0800020010; grp_rom[ 861]=64'h00003F0800040010; grp_rom[ 862]=64'h00003F0800020010; grp_rom[ 863]=64'h00003F0800040010;
        grp_rom[ 864]=64'h00003F0800020010; grp_rom[ 865]=64'h00003F0800040010; grp_rom[ 866]=64'h00003F0800020010; grp_rom[ 867]=64'h00003F0800040010;
        grp_rom[ 868]=64'h00003F0800020010; grp_rom[ 869]=64'h00003F0800040010; grp_rom[ 870]=64'h00003F0800020010; grp_rom[ 871]=64'h00003F0800040010;
        grp_rom[ 872]=64'hF0803F08000400C2; grp_rom[ 873]=64'hF0803F08000400C2; grp_rom[ 874]=64'h00003F0800020010; grp_rom[ 875]=64'h00003F0800040010;
        grp_rom[ 876]=64'h00003F0800020010; grp_rom[ 877]=64'h00003F0800040010; grp_rom[ 878]=64'h00003F0800020010; grp_rom[ 879]=64'h00003F0800040010;
        grp_rom[ 880]=64'hF0803F08000400C2; grp_rom[ 881]=64'hF0803F08000400C2; grp_rom[ 882]=64'h00003F0800020010; grp_rom[ 883]=64'h00003F0800040010;
        grp_rom[ 884]=64'h00003F0800020010; grp_rom[ 885]=64'h00003F0800040010; grp_rom[ 886]=64'h00003F0800020010; grp_rom[ 887]=64'h00003F0800040010;
        grp_rom[ 888]=64'hF0803F08000400C2; grp_rom[ 889]=64'hF0803F08000400C2; grp_rom[ 890]=64'h00003F0800020010; grp_rom[ 891]=64'h00003F0800040010;
        grp_rom[ 892]=64'h00003F0800020010; grp_rom[ 893]=64'h00003F0800040010; grp_rom[ 894]=64'h00003F0800020010; grp_rom[ 895]=64'h00003F0800040010;
        grp_rom[ 896]=64'h00003F0800020010; grp_rom[ 897]=64'h00003F0800040010; grp_rom[ 898]=64'h00003F0800020010; grp_rom[ 899]=64'h00003F0800040010;
        grp_rom[ 900]=64'h00003F0800020010; grp_rom[ 901]=64'h00003F0800040010; grp_rom[ 902]=64'h00003F0800020010; grp_rom[ 903]=64'h00003F0800040010;
        grp_rom[ 904]=64'hF0803F08000400C2; grp_rom[ 905]=64'hF0803F08000400C2; grp_rom[ 906]=64'h00003F0800020010; grp_rom[ 907]=64'h00003F0800040010;
        grp_rom[ 908]=64'h00003F0800020010; grp_rom[ 909]=64'h00003F0800040010; grp_rom[ 910]=64'h00003F0800020010; grp_rom[ 911]=64'h00003F0800040010;
        grp_rom[ 912]=64'hF0803F08000400C2; grp_rom[ 913]=64'hF0803F08000400C2; grp_rom[ 914]=64'h00003F0800020010; grp_rom[ 915]=64'h00003F0800040010;
        grp_rom[ 916]=64'h00003F0800020010; grp_rom[ 917]=64'h00003F0800040010; grp_rom[ 918]=64'h00003F0800020010; grp_rom[ 919]=64'h00003F0800040010;
        grp_rom[ 920]=64'hF0803F08000400C2; grp_rom[ 921]=64'hF0803F08000400C2; grp_rom[ 922]=64'h00003F0800020010; grp_rom[ 923]=64'h00003F0800040010;
        grp_rom[ 924]=64'h00003F0800020010; grp_rom[ 925]=64'h00003F0800040010; grp_rom[ 926]=64'h00003F0800020010; grp_rom[ 927]=64'h00003F0800040010;
        grp_rom[ 928]=64'h00003F0800020010; grp_rom[ 929]=64'h00003F0800040010; grp_rom[ 930]=64'h00003F0800020010; grp_rom[ 931]=64'h00003F0800040010;
        grp_rom[ 932]=64'h00003F0800020010; grp_rom[ 933]=64'h00003F0800040010; grp_rom[ 934]=64'h00003F0800020010; grp_rom[ 935]=64'h00003F0800040010;
        grp_rom[ 936]=64'hF0803F08000400C2; grp_rom[ 937]=64'hF0803F08000400C2; grp_rom[ 938]=64'h00003F0800020010; grp_rom[ 939]=64'h00003F0800040010;
        grp_rom[ 940]=64'h00003F0800020010; grp_rom[ 941]=64'h00003F0800040010; grp_rom[ 942]=64'h00003F0800020010; grp_rom[ 943]=64'h00003F0800040010;
        grp_rom[ 944]=64'h00003F0800020010; grp_rom[ 945]=64'h00003F0800040010; grp_rom[ 946]=64'h00003F0800020010; grp_rom[ 947]=64'h00003F0800040010;
        grp_rom[ 948]=64'h00003F0800020010; grp_rom[ 949]=64'h00003F0800040010; grp_rom[ 950]=64'h00003F0800020010; grp_rom[ 951]=64'h00003F0800040010;
        grp_rom[ 952]=64'hF0803F08000400C2; grp_rom[ 953]=64'hF0803F08000400C2; grp_rom[ 954]=64'h00003F0800020010; grp_rom[ 955]=64'h00003F0800040010;
        grp_rom[ 956]=64'h00003F0800020010; grp_rom[ 957]=64'h00003F0800040010; grp_rom[ 958]=64'h00003F0800020010; grp_rom[ 959]=64'h00003F0800040010;
        grp_rom[ 960]=64'h00003F0800020010; grp_rom[ 961]=64'h00003F0800040010; grp_rom[ 962]=64'h00003F0800020010; grp_rom[ 963]=64'h00003F0800040010;
        grp_rom[ 964]=64'h00003F0800020010; grp_rom[ 965]=64'h00003F0800040010; grp_rom[ 966]=64'h00003F0800020010; grp_rom[ 967]=64'h00003F0800040010;
        grp_rom[ 968]=64'h00003F0800020010; grp_rom[ 969]=64'h00003F0800040010; grp_rom[ 970]=64'h00003F0800020010; grp_rom[ 971]=64'h00003F0800040010;
        grp_rom[ 972]=64'h00003F0800020010; grp_rom[ 973]=64'h00003F0800040010; grp_rom[ 974]=64'h00003F0800020010; grp_rom[ 975]=64'h00003F0800040010;
        grp_rom[ 976]=64'h00067F2982023200; grp_rom[ 977]=64'h00067F2982043200; grp_rom[ 978]=64'h00067F798A023200; grp_rom[ 979]=64'h00067F798A043200;
        grp_rom[ 980]=64'h0006A52982023400; grp_rom[ 981]=64'h0006A52982043400; grp_rom[ 982]=64'h80403F0800023408; grp_rom[ 983]=64'h80403F0800043408;
        grp_rom[ 984]=64'h0006E52982023600; grp_rom[ 985]=64'h0006E52982043600; grp_rom[ 986]=64'h80403F0800023608; grp_rom[ 987]=64'h80403F0800043608;
        grp_rom[ 988]=64'h0007252982023800; grp_rom[ 989]=64'h0007252982043800; grp_rom[ 990]=64'h80403F0800023808; grp_rom[ 991]=64'h80403F0800043808;
        grp_rom[ 992]=64'h00003F0800020010; grp_rom[ 993]=64'h00003F0800040010; grp_rom[ 994]=64'h00003F0800020010; grp_rom[ 995]=64'h00003F0800040010;
        grp_rom[ 996]=64'h00003F0800020010; grp_rom[ 997]=64'h00003F0800040010; grp_rom[ 998]=64'h84C03F0800040008; grp_rom[ 999]=64'h84C03F0800040008;
        grp_rom[1000]=64'h00003F0800020010; grp_rom[1001]=64'h00003F0800040010; grp_rom[1002]=64'h00003F0800020010; grp_rom[1003]=64'h00003F0800040010;
        grp_rom[1004]=64'h00003F0800020010; grp_rom[1005]=64'h00003F0800040010; grp_rom[1006]=64'h00003F0800020010; grp_rom[1007]=64'h00003F0800040010;
        grp_rom[1008]=64'h00003F0800020010; grp_rom[1009]=64'h00003F0800040010; grp_rom[1010]=64'h00003F0800020010; grp_rom[1011]=64'h00003F0800040010;
        grp_rom[1012]=64'h00003F0800020010; grp_rom[1013]=64'h00003F0800040010; grp_rom[1014]=64'h00003F0800020010; grp_rom[1015]=64'h00003F0800040010;
        grp_rom[1016]=64'h00003F0800020010; grp_rom[1017]=64'h00003F0800040010; grp_rom[1018]=64'h00003F0800020010; grp_rom[1019]=64'h00003F0800040010;
        grp_rom[1020]=64'h00003F0800020010; grp_rom[1021]=64'h00003F0800040010; grp_rom[1022]=64'h00003F0800020010; grp_rom[1023]=64'h00003F0800040010;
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

    wire [63:0] rom_w_c = pd_is_grp_q ? grp_rom_q : main_rom_q;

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
        end else if (!use_urom_c && pd_q.imm_seg_val[4]) begin
            fast_uop_c.br_op     = BR_ARCH_JCC;
            fast_uop_c.agu_mode  = AGU_INST_EA;
        end

        opsz_c    = (!is_0f && (op == 8'hDF) && !is_mem && (modrm_b == 8'hE0)) ? OSZ_16 : op_sz_e'(rom_w_c[18:17]);
        hi8_reg_c = (is_bop && need_modrm) ? modrm_b[5] : 1'b0;
        hi8_rm_c  = ((is_bop && need_modrm && !is_mem) || is_brm) ? modrm_b[2] : (!is_0f && (op[7:2] == 6'b101101));
        rmw_alu_c = alu_op_e'(rom_w_c[14:9]);
        cc_c      = (!use_urom_c && pd_q.imm_seg_val[4]) ? pd_q.imm_seg_val[3:0] :
                    ((is_fpu_c || is_mmx_c) ? 4'd0 : ccfpu);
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
    assign dec_next_eip    = pd_q.next_eip;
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
    assign dec_imm_seg     = pd_q.imm_seg_val;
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
    assign dec_pf_vaddr    = pd_q.pf_vaddr;
    assign dec_is_fpu      = is_fpu_c;
    assign dec_is_mmx      = is_mmx_c;
    assign dec_is_fwait    = is_fwait_c;
    assign dec_fpu_mem_sz  = fpu_msz_c;
    assign dec_fpu_mem_rd  = fpu_mrd_c;

endmodule
