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
    input  logic         d1_stall,

    // Current mode defaults (from CS.D / CR0.PE / EFLAGS.VM)
    input  logic         default_32,

    // Registered F2->IQ push interface (up to 16 bytes from aligned 16B half-line)
    input  logic         iq_push_valid,
    input  logic [127:0] iq_push_data,
    input  logic [3:0]   iq_push_off,      // Starting byte offset in 16B chunk
    input  logic [4:0]   iq_push_len,      // Exact byte count to push (1..16)
    input  logic [31:0]  iq_push_eip,
    input  logic         iq_push_pred_taken,
    input  logic [31:0]  iq_push_pred_target,
    input  logic         iq_push_fault_pf,
    input  logic         iq_push_fault_gp,
    input  logic [3:0]   iq_push_pf_err,
    input  logic [31:0]  iq_push_pf_vaddr,
    output logic         iq_can_push,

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

    // =========================================================================
    // Stage D1A: 26-Byte (208-bit) Shift-Down Queue, Prefix Peeler & Length Decode
    // =========================================================================
    // Max non-prefix x86 body is 11 bytes, so pushing up to 16 bytes whenever
    // iq_cnt_q <= 10 (max 26B) never deadlocks or overflows.
    logic [207:0] iq_vec_q;
    logic [4:0]   iq_cnt_q;
    logic [31:0]  iq_eip_q;
    logic         iq_pred_t_q;
    logic [31:0]  iq_pred_br_eip_q;
    logic [31:0]  iq_pred_tgt_q;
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

    assign iq_can_push = (iq_cnt_q <= 5'd10) && !iq_pf_q && !iq_gp_q && !iq_pred_t_q;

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

        if (!s1_is_0f && (s1_op >= 8'hA0 && s1_op <= 8'hA3)) begin
            s1_disp_val = s1_ad32 ? s1_imm_val : {16'd0, s1_imm_val[15:0]};
        end
    end

    // 2-stage logarithmic byte shifters for push (0..10B left) and pop (1..11B right).
    logic [207:0] push_shifted_c;
    logic [207:0] pop_shifted_c;

    always_comb begin
        logic [127:0] r4, r1, pmask, pchunk;
        logic [207:0] l4, p4;
        logic [3:0]   pop_amt;

        pop_amt = peel_one_pfx ? 4'd1 : cur_len;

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
        pchunk = r1 & pmask;

        case (iq_cnt_q[3:2])
            2'd0:    l4 = {80'd0, pchunk};
            2'd1:    l4 = {48'd0, pchunk, 32'd0};
            default: l4 = {16'd0, pchunk, 64'd0};
        endcase
        case (iq_cnt_q[1:0])
            2'd0:    push_shifted_c = l4;
            2'd1:    push_shifted_c = {l4[199:0], 8'd0};
            2'd2:    push_shifted_c = {l4[191:0], 16'd0};
            default: push_shifted_c = {l4[183:0], 24'd0};
        endcase

        case (pop_amt[3:2])
            2'd0:    p4 = iq_vec_q;
            2'd1:    p4 = {32'd0, iq_vec_q[207:32]};
            default: p4 = {64'd0, iq_vec_q[207:64]};
        endcase
        case (pop_amt[1:0])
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

    wire [31:0] s1_start_eip = (pfx_cnt_q != 4'd0) ? pfx_start_eip_q : iq_eip_q;
    wire [31:0] s1_end_eip   = iq_eip_q + {28'd0, cur_len};
    wire        do_iq_push   = iq_push_valid && iq_can_push;
    wire        pd_ready     = !pd_skid_q.valid;

    always_comb begin
        d1a_emit_c            = !do_iq_push && pd_ready && !peel_one_pfx &&
                                (bytes_ready || iq_pf_q || iq_gp_q);
        d1a_pkt_c             = '0;
        d1a_pkt_c.valid       = d1a_emit_c;
        d1a_pkt_c.eip         = s1_start_eip;
        d1a_pkt_c.next_eip    = s1_end_eip;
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
        d1a_pkt_c.imm_seg_val = s1_imm_seg_val;
        d1a_pkt_c.eff_op32    = s1_op32;
        d1a_pkt_c.eff_ad32    = s1_ad32;
        d1a_pkt_c.eff_seg_en  = pfx_seg_en_q;
        d1a_pkt_c.eff_seg     = pfx_seg_q;
        d1a_pkt_c.eff_rep     = pfx_rep_q;
        d1a_pkt_c.eff_lock    = pfx_lock_q;
        d1a_pkt_c.pred_taken  = bytes_ready && iq_pred_t_q && (s1_start_eip == iq_pred_br_eip_q);
        d1a_pkt_c.pred_target = iq_pred_tgt_q;
        d1a_pkt_c.fault_pf    = !bytes_ready && iq_pf_q;
        d1a_pkt_c.fault_gp    = bytes_ready ? len_gt_15 : iq_gp_q;
        d1a_pkt_c.pf_err      = iq_pf_err_q;
        d1a_pkt_c.pf_vaddr    = iq_pf_vaddr_q;
    end

    always_ff @(posedge clk_cpu) begin
        if (rst || flush) begin
            iq_vec_q         <= 208'd0;
            iq_cnt_q         <= 5'd0;
            iq_eip_q         <= 32'd0;
            iq_pred_t_q      <= 1'b0;
            iq_pred_br_eip_q <= 32'd0;
            iq_pred_tgt_q    <= 32'd0;
            iq_pf_q          <= 1'b0;
            iq_gp_q          <= 1'b0;
            iq_pf_err_q      <= 4'd0;
            iq_pf_vaddr_q    <= 32'd0;
            pfx_op_q         <= 1'b0;
            pfx_ad_q         <= 1'b0;
            pfx_seg_en_q     <= 1'b0;
            pfx_seg_q        <= SEG_DS;
            pfx_rep_q        <= 2'd0;
            pfx_lock_q       <= 1'b0;
            pfx_cnt_q        <= 4'd0;
            pfx_start_eip_q  <= 32'd0;
            pd_q             <= '0;
            pd_skid_q        <= '0;
        end else begin
            if (!pd_skid_q.valid) begin
                pd_skid_q <= d1a_pkt_c;
            end
            pd_skid_q.valid <= d1_stall && (pd_skid_q.valid || (pd_q.valid && d1a_emit_c));

            if (!d1_stall || !pd_q.valid) begin
                pd_q <= pd_skid_q.valid ? pd_skid_q : d1a_pkt_c;
            end
            pd_q.valid <= d1_stall ? (pd_q.valid || d1a_emit_c) : (pd_skid_q.valid || d1a_emit_c);

            if (do_iq_push) begin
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
                        iq_pred_t_q      <= 1'b1;
                        iq_pred_br_eip_q <= iq_push_eip;
                        iq_pred_tgt_q    <= iq_push_pred_target;
                    end
                    iq_vec_q <= iq_vec_q | push_shifted_c;
                    iq_cnt_q <= iq_cnt_q + iq_push_len;
                end
            end else if (pd_ready) begin
                if (peel_one_pfx) begin
                    if (pfx_cnt_q == 4'd0) pfx_start_eip_q <= iq_eip_q;
                    pfx_cnt_q <= pfx_cnt_q + 4'd1;
                    case (win[0])
                        8'hF0: pfx_lock_q   <= 1'b1;
                        8'hF2: pfx_rep_q    <= 2'd1;
                        8'hF3: pfx_rep_q    <= 2'd2;
                        8'h26: begin pfx_seg_en_q <= 1'b1; pfx_seg_q <= SEG_ES; end
                        8'h2E: begin pfx_seg_en_q <= 1'b1; pfx_seg_q <= SEG_CS; end
                        8'h36: begin pfx_seg_en_q <= 1'b1; pfx_seg_q <= SEG_SS; end
                        8'h3E: begin pfx_seg_en_q <= 1'b1; pfx_seg_q <= SEG_DS; end
                        8'h64: begin pfx_seg_en_q <= 1'b1; pfx_seg_q <= SEG_FS; end
                        8'h65: begin pfx_seg_en_q <= 1'b1; pfx_seg_q <= SEG_GS; end
                        8'h66: pfx_op_q     <= 1'b1;
                        8'h67: pfx_ad_q     <= 1'b1;
                        default: ;
                    endcase
                    iq_vec_q <= pop_shifted_c;
                    iq_cnt_q <= iq_cnt_q - 5'd1;
                    iq_eip_q <= iq_eip_q + 32'd1;
                end else if (bytes_ready) begin
                    pfx_op_q     <= 1'b0;
                    pfx_ad_q     <= 1'b0;
                    pfx_seg_en_q <= 1'b0;
                    pfx_rep_q    <= 2'd0;
                    pfx_lock_q   <= 1'b0;
                    pfx_cnt_q    <= 4'd0;
                    iq_vec_q     <= pop_shifted_c;
                    iq_cnt_q     <= iq_cnt_q - {1'b0, cur_len};
                    if (iq_pred_t_q && (s1_start_eip == iq_pred_br_eip_q)) begin
                        iq_pred_t_q <= 1'b0;
                        iq_eip_q    <= iq_pred_tgt_q;
                    end else begin
                        iq_eip_q    <= s1_end_eip;
                    end
                end else if (iq_pf_q || iq_gp_q) begin
                    iq_pf_q      <= 1'b0;
                    iq_gp_q      <= 1'b0;
                    pfx_op_q     <= 1'b0;
                    pfx_ad_q     <= 1'b0;
                    pfx_seg_en_q <= 1'b0;
                    pfx_rep_q    <= 2'd0;
                    pfx_lock_q   <= 1'b0;
                    pfx_cnt_q    <= 4'd0;
                end
            end
        end
    end

    // =========================================================================
    // Stage D1B: Opcode / Micro-Op PLA from Registered pd_q
    // =========================================================================
    function automatic alu_op_e map_alu3(input logic [2:0] f);
        case (f)
            3'd0: return ALU_ADD;
            3'd1: return ALU_OR;
            3'd2: return ALU_ADC;
            3'd3: return ALU_SBB;
            3'd4: return ALU_AND;
            3'd5: return ALU_SUB;
            3'd6: return ALU_XOR;
            default: return ALU_CMP;
        endcase
    endfunction

    function automatic alu_op_e map_sh3(input logic [2:0] f);
        case (f)
            3'd0: return ALU_ROL;
            3'd1: return ALU_ROR;
            3'd2: return ALU_RCL;
            3'd3: return ALU_RCR;
            3'd4, 3'd6: return ALU_SHL;
            3'd5: return ALU_SHR;
            default: return ALU_SAR;
        endcase
    endfunction

    wire [7:0] op         = pd_q.op;
    wire       is_0f      = pd_q.is_0f;
    wire [7:0] modrm_b    = pd_q.modrm_b;
    wire       need_modrm = pd_q.need_modrm;
    wire       is_mem     = pd_q.is_mem;
    wire       eff_op32   = pd_q.eff_op32;
    wire       eff_seg_en = pd_q.eff_seg_en;
    wire [2:0] eff_seg    = pd_q.eff_seg;
    wire       def_ss     = pd_q.def_ss;
    wire       eff_lock   = pd_q.eff_lock;

    logic         use_urom_c;
    logic [10:0]  urom_ent_c;
    uop_t         fast_uop_c;
    op_sz_e       opsz_c;
    logic         hi8_reg_c, hi8_rm_c;
    alu_op_e      rmw_alu_c;
    logic [3:0]   cc_c;
    logic         fault_ud_c;
    logic         lock_ok_c;
    logic         is_fpu_c, is_mmx_c, is_fwait_c;
    fpu_mem_sz_e  fpu_msz_c;
    logic         fpu_mrd_c;

    always_comb begin
        logic [2:0] reg_f;
        logic [2:0] rm_f;
        logic       is_byte_op;
        alu_op_e    aop, sop, bop;

        reg_f      = modrm_b[5:3];
        rm_f       = modrm_b[2:0];
        is_byte_op = 1'b0;
        aop        = ALU_NOP;
        sop        = ALU_NOP;
        bop        = ALU_NOP;

        use_urom_c           = 1'b0;
        urom_ent_c           = UROM_NOP;
        fast_uop_c           = '0;
        fast_uop_c.u_end     = 1'b1;
        fast_uop_c.alu_op    = ALU_NOP;
        fast_uop_c.dst       = R_NONE;
        fast_uop_c.src_a     = R_ZERO;
        fast_uop_c.src_b     = R_ZERO;
        fast_uop_c.seg_sel   = eff_seg_en ? eff_seg : (def_ss ? SEG_SS : SEG_DS);
        fast_uop_c.mem_op    = MEM_NONE;
        fast_uop_c.sz_mode   = 2'd0;
        fast_uop_c.flag_mode = 2'd0;
        fast_uop_c.br_op     = BR_NONE;
        fast_uop_c.agu_mode  = AGU_INST_EA;

        opsz_c     = eff_op32 ? OSZ_32 : OSZ_16;
        hi8_reg_c  = 1'b0;
        hi8_rm_c   = 1'b0;
        rmw_alu_c  = ALU_NOP;
        cc_c       = 4'd0;
        fault_ud_c = 1'b0;
        lock_ok_c  = 1'b0;
        is_fpu_c   = 1'b0;
        is_mmx_c   = 1'b0;
        is_fwait_c = 1'b0;
        fpu_msz_c  = FPU_MEM_32;
        fpu_mrd_c  = 1'b1;

        if (!is_0f) begin
            casez (op)
                8'b00_???_00?: begin
                    aop        = map_alu3(op[5:3]);
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    rmw_alu_c  = aop;
                    lock_ok_c  = is_mem && (aop != ALU_CMP);
                    if (is_mem && aop != ALU_CMP) begin
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_RMW_ALU;
                    end else begin
                        fast_uop_c.alu_op    = aop;
                        fast_uop_c.dst       = (aop == ALU_CMP) ? R_NONE : R_INST_RM;
                        fast_uop_c.src_a     = is_mem ? R_MEM : R_INST_RM;
                        fast_uop_c.src_b     = R_INST_REG;
                        fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                        fast_uop_c.flag_mode = 2'd1;
                    end
                end

                8'b00_???_01?: begin
                    aop        = map_alu3(op[5:3]);
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op    = aop;
                    fast_uop_c.dst       = (aop == ALU_CMP) ? R_NONE : R_INST_REG;
                    fast_uop_c.src_a     = R_INST_REG;
                    fast_uop_c.src_b     = is_mem ? R_MEM : R_INST_RM;
                    fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                    fast_uop_c.flag_mode = 2'd1;
                end

                8'b00_???_10?: begin
                    aop        = map_alu3(op[5:3]);
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op    = aop;
                    fast_uop_c.dst       = (aop == ALU_CMP) ? R_NONE : R_EAX;
                    fast_uop_c.src_a     = R_EAX;
                    fast_uop_c.src_b     = R_INST_IMM;
                    fast_uop_c.flag_mode = 2'd1;
                end

                8'h06, 8'h0E, 8'h16, 8'h1E: begin use_urom_c = 1'b1; urom_ent_c = UROM_PUSH_SEG; end
                8'h07, 8'h17, 8'h1F:        begin use_urom_c = 1'b1; urom_ent_c = UROM_POP_SEG;  end

                8'h27: begin fast_uop_c.alu_op = ALU_DAA; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; fast_uop_c.flag_mode = 2'd1; end
                8'h2F: begin fast_uop_c.alu_op = ALU_DAS; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; fast_uop_c.flag_mode = 2'd1; end
                8'h37: begin fast_uop_c.alu_op = ALU_AAA; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; fast_uop_c.flag_mode = 2'd1; end
                8'h3F: begin fast_uop_c.alu_op = ALU_AAS; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; fast_uop_c.flag_mode = 2'd1; end

                8'b0100_0???: begin
                    fast_uop_c.alu_op    = ALU_INC;
                    fast_uop_c.dst       = {2'b00, op[2:0]};
                    fast_uop_c.src_a     = {2'b00, op[2:0]};
                    fast_uop_c.flag_mode = 2'd1;
                end
                8'b0100_1???: begin
                    fast_uop_c.alu_op    = ALU_DEC;
                    fast_uop_c.dst       = {2'b00, op[2:0]};
                    fast_uop_c.src_a     = {2'b00, op[2:0]};
                    fast_uop_c.flag_mode = 2'd1;
                end

                8'b0101_0???: begin
                    fast_uop_c.alu_op   = ALU_PASS_B;
                    fast_uop_c.src_b    = {2'b00, op[2:0]};
                    fast_uop_c.seg_sel  = SEG_SS;
                    fast_uop_c.mem_op   = MEM_WR_SEG;
                    fast_uop_c.agu_mode = AGU_PUSH;
                end
                8'b0101_1???: begin
                    fast_uop_c.alu_op   = ALU_PASS_B;
                    fast_uop_c.dst      = {2'b00, op[2:0]};
                    fast_uop_c.src_b    = R_MEM;
                    fast_uop_c.seg_sel  = SEG_SS;
                    fast_uop_c.mem_op   = MEM_RD_SEG;
                    fast_uop_c.agu_mode = AGU_POP;
                end

                8'h60: begin use_urom_c = 1'b1; urom_ent_c = UROM_PUSHA; end
                8'h61: begin use_urom_c = 1'b1; urom_ent_c = UROM_POPA;  end
                8'h62: begin
                    if (!is_mem) fault_ud_c = 1'b1;
                    else begin use_urom_c = 1'b1; urom_ent_c = UROM_BOUND; end
                end
                8'h63: begin opsz_c = OSZ_16; use_urom_c = 1'b1; urom_ent_c = UROM_ARPL; end

                8'h68, 8'h6A: begin
                    fast_uop_c.alu_op   = ALU_PASS_B;
                    fast_uop_c.src_b    = R_INST_IMM;
                    fast_uop_c.seg_sel  = SEG_SS;
                    fast_uop_c.mem_op   = MEM_WR_SEG;
                    fast_uop_c.agu_mode = AGU_PUSH;
                end

                8'h69, 8'h6B: begin use_urom_c = 1'b1; urom_ent_c = UROM_IMUL23; end

                8'h6C, 8'h6D: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    use_urom_c = 1'b1;
                    urom_ent_c = UROM_STR_INS;
                end
                8'h6E, 8'h6F: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    use_urom_c = 1'b1;
                    urom_ent_c = UROM_STR_OUTS;
                end

                8'b0111_????: begin
                    cc_c              = op[3:0];
                    fast_uop_c.alu_op = ALU_ADD;
                    fast_uop_c.src_a  = R_NEXT_EIP;
                    fast_uop_c.src_b  = R_INST_IMM;
                    fast_uop_c.br_op  = BR_ARCH_JCC;
                end

                8'h80, 8'h81, 8'h82, 8'h83: begin
                    aop        = map_alu3(reg_f);
                    is_byte_op = (op == 8'h80 || op == 8'h82);
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    rmw_alu_c  = aop;
                    lock_ok_c  = is_mem && (aop != ALU_CMP);
                    if (is_mem && aop != ALU_CMP) begin
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_RMW_ALU;
                    end else begin
                        fast_uop_c.alu_op    = aop;
                        fast_uop_c.dst       = (aop == ALU_CMP) ? R_NONE : R_INST_RM;
                        fast_uop_c.src_a     = is_mem ? R_MEM : R_INST_RM;
                        fast_uop_c.src_b     = R_INST_IMM;
                        fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                        fast_uop_c.flag_mode = 2'd1;
                    end
                end

                8'h84, 8'h85: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op    = ALU_TEST;
                    fast_uop_c.dst       = R_NONE;
                    fast_uop_c.src_a     = is_mem ? R_MEM : R_INST_RM;
                    fast_uop_c.src_b     = R_INST_REG;
                    fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                    fast_uop_c.flag_mode = 2'd1;
                end

                8'h86, 8'h87: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    lock_ok_c  = is_mem;
                    use_urom_c = 1'b1;
                    urom_ent_c = is_mem ? UROM_XCHG_RM : UROM_XCHG_RR;
                end

                8'h88, 8'h89: begin
                    is_byte_op        = !op[0];
                    opsz_c            = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op = ALU_PASS_B;
                    fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                    fast_uop_c.src_b  = R_INST_REG;
                    fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                end

                8'h8A, 8'h8B: begin
                    is_byte_op        = !op[0];
                    opsz_c            = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op = ALU_PASS_B;
                    fast_uop_c.dst    = R_INST_REG;
                    fast_uop_c.src_b  = is_mem ? R_MEM : R_INST_RM;
                    fast_uop_c.mem_op = is_mem ? MEM_RD_SEG : MEM_NONE;
                end

                8'h8C: begin
                    if (reg_f >= 3'd6) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        opsz_c            = is_mem ? OSZ_16 : (eff_op32 ? OSZ_32 : OSZ_16);
                        fast_uop_c.alu_op = ALU_PASS_B;
                        fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                        fast_uop_c.src_b  = R_SEG_SEL;
                        fast_uop_c.seg_sel= eff_seg_en ? eff_seg : (def_ss ? SEG_SS : SEG_DS);
                        fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                        fast_uop_c.aux_op = {1'b0, reg_f};
                    end
                end

                8'h8D: begin
                    if (!is_mem) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        fast_uop_c.alu_op = ALU_PASS_A;
                        fast_uop_c.dst    = R_INST_REG;
                        fast_uop_c.src_a  = R_EA;
                    end
                end

                8'h8E: begin
                    if (reg_f == 3'd1 || reg_f >= 3'd6) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        opsz_c     = OSZ_16;
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_MOV_TO_SEG;
                    end
                end

                8'h8F: begin
                    if (reg_f != 3'd0) begin
                        fault_ud_c = 1'b1;
                    end else if (!is_mem) begin
                        fast_uop_c.alu_op   = ALU_PASS_B;
                        fast_uop_c.dst      = R_INST_RM;
                        fast_uop_c.src_b    = R_MEM;
                        fast_uop_c.seg_sel  = SEG_SS;
                        fast_uop_c.mem_op   = MEM_RD_SEG;
                        fast_uop_c.agu_mode = AGU_POP;
                    end else begin
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_POP_MEM;
                    end
                end

                8'h90: fast_uop_c.alu_op = ALU_NOP;
                8'h91, 8'h92, 8'h93, 8'h94, 8'h95, 8'h96, 8'h97: begin
                    use_urom_c = 1'b1;
                    urom_ent_c = UROM_XCHG_RR;
                end

                8'h98: begin
                    fast_uop_c.alu_op = eff_op32 ? ALU_MOVSX16 : ALU_MOVSX8;
                    fast_uop_c.dst    = R_EAX;
                    fast_uop_c.src_b  = R_EAX;
                end
                8'h99: begin
                    fast_uop_c.alu_op = ALU_SAR;
                    fast_uop_c.dst    = R_EDX;
                    fast_uop_c.src_a  = R_EAX;
                    fast_uop_c.src_b  = R_UIMM;
                    fast_uop_c.u_imm  = eff_op32 ? 11'd31 : 11'd15;
                end

                8'h9A: begin use_urom_c = 1'b1; urom_ent_c = UROM_FAR_CALL; end
                8'h9B: begin
                    is_fwait_c = 1'b1;
                    is_fpu_c   = 1'b1;
                    use_urom_c = 1'b1;
                    urom_ent_c = UROM_FPU_OP;
                end
                8'h9C: begin use_urom_c = 1'b1; urom_ent_c = UROM_PUSHF; end
                8'h9D: begin use_urom_c = 1'b1; urom_ent_c = UROM_POPF;  end
                8'h9E: begin fast_uop_c.alu_op = ALU_FLAG_OP; fast_uop_c.u_imm = 11'd7; fast_uop_c.src_a = R_EAX; end
                8'h9F: begin fast_uop_c.alu_op = ALU_FLAG_OP; fast_uop_c.u_imm = 11'd8; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; end

                8'hA0, 8'hA1: begin
                    is_byte_op        = !op[0];
                    opsz_c            = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op = ALU_PASS_B;
                    fast_uop_c.dst    = R_EAX;
                    fast_uop_c.src_b  = R_MEM;
                    fast_uop_c.mem_op = MEM_RD_SEG;
                end
                8'hA2, 8'hA3: begin
                    is_byte_op        = !op[0];
                    opsz_c            = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op = ALU_PASS_B;
                    fast_uop_c.src_b  = R_EAX;
                    fast_uop_c.mem_op = MEM_WR_SEG;
                end

                8'hA4, 8'hA5: begin is_byte_op = !op[0]; opsz_c = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16); use_urom_c = 1'b1; urom_ent_c = UROM_STR_MOVS; end
                8'hA6, 8'hA7: begin is_byte_op = !op[0]; opsz_c = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16); use_urom_c = 1'b1; urom_ent_c = UROM_STR_CMPS; end
                8'hAA, 8'hAB: begin is_byte_op = !op[0]; opsz_c = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16); use_urom_c = 1'b1; urom_ent_c = UROM_STR_STOS; end
                8'hAC, 8'hAD: begin is_byte_op = !op[0]; opsz_c = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16); use_urom_c = 1'b1; urom_ent_c = UROM_STR_LODS; end
                8'hAE, 8'hAF: begin is_byte_op = !op[0]; opsz_c = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16); use_urom_c = 1'b1; urom_ent_c = UROM_STR_SCAS; end

                8'hA8, 8'hA9: begin
                    is_byte_op           = !op[0];
                    opsz_c               = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    fast_uop_c.alu_op    = ALU_TEST;
                    fast_uop_c.src_a     = R_EAX;
                    fast_uop_c.src_b     = R_INST_IMM;
                    fast_uop_c.flag_mode = 2'd1;
                end

                8'b1011_0???: begin
                    is_byte_op        = 1'b1;
                    opsz_c            = OSZ_8;
                    hi8_rm_c          = op[2];
                    fast_uop_c.alu_op = ALU_PASS_B;
                    fast_uop_c.dst    = {3'b000, op[1:0]};
                    fast_uop_c.src_b  = R_INST_IMM;
                    fast_uop_c.aux_op = {3'b000, op[2]};
                end
                8'b1011_1???: begin
                    fast_uop_c.alu_op = ALU_PASS_B;
                    fast_uop_c.dst    = {2'b00, op[2:0]};
                    fast_uop_c.src_b  = R_INST_IMM;
                end

                8'hC0, 8'hC1, 8'hD0, 8'hD1, 8'hD2, 8'hD3: begin
                    sop        = map_sh3(reg_f);
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    rmw_alu_c  = sop;
                    if (is_mem) begin
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_RMW_SHIFT;
                    end else begin
                        fast_uop_c.alu_op    = sop;
                        fast_uop_c.dst       = R_INST_RM;
                        fast_uop_c.src_a     = R_INST_RM;
                        fast_uop_c.src_b     = (op[4] == 1'b0) ? R_INST_IMM :
                                               (op[1] == 1'b0) ? R_UIMM : R_ECX;
                        fast_uop_c.u_imm     = 11'd1;
                        fast_uop_c.flag_mode = 2'd1;
                    end
                end

                8'hC2, 8'hC3: begin
                    fast_uop_c.alu_op   = ALU_PASS_B;
                    fast_uop_c.src_b    = R_MEM;
                    fast_uop_c.seg_sel  = SEG_SS;
                    fast_uop_c.mem_op   = MEM_RD_SEG;
                    fast_uop_c.agu_mode = AGU_POP;
                    fast_uop_c.br_op    = BR_ARCH_RET;
                    fast_uop_c.aux_op   = (op == 8'hC2) ? 4'd1 : 4'd0;
                end

                8'hC4, 8'hC5: begin
                    if (!is_mem) fault_ud_c = 1'b1;
                    else begin use_urom_c = 1'b1; urom_ent_c = UROM_LSEG; end
                end

                8'hC6, 8'hC7: begin
                    if (reg_f != 3'd0) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        is_byte_op        = !op[0];
                        opsz_c            = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                        fast_uop_c.alu_op = ALU_PASS_B;
                        fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                        fast_uop_c.src_b  = R_INST_IMM;
                        fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                    end
                end

                8'hC8:        begin use_urom_c = 1'b1; urom_ent_c = UROM_ENTER;   end
                8'hC9:        begin use_urom_c = 1'b1; urom_ent_c = UROM_LEAVE;   end
                8'hCA, 8'hCB: begin use_urom_c = 1'b1; urom_ent_c = UROM_FAR_RET; end

                8'hCC, 8'hCD, 8'hCE: begin use_urom_c = 1'b1; urom_ent_c = UROM_INT_SW; end
                8'hCF:               begin use_urom_c = 1'b1; urom_ent_c = UROM_IRET;   end

                8'hD4: begin fast_uop_c.alu_op = ALU_AAM; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; fast_uop_c.src_b = R_INST_IMM; fast_uop_c.flag_mode = 2'd1; end
                8'hD5: begin fast_uop_c.alu_op = ALU_AAD; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_EAX; fast_uop_c.src_b = R_INST_IMM; fast_uop_c.flag_mode = 2'd1; end
                8'hD6: begin opsz_c = OSZ_8; fast_uop_c.alu_op = ALU_SBB; fast_uop_c.dst = R_EAX; fast_uop_c.src_a = R_ZERO; fast_uop_c.src_b = R_ZERO; end
                8'hD7: begin is_byte_op = 1'b1; opsz_c = OSZ_8; use_urom_c = 1'b1; urom_ent_c = UROM_XLAT; end

                8'b1101_1???: begin
                    is_fpu_c   = 1'b1;
                    use_urom_c = 1'b1;
                    if (!is_mem && op == 8'hDF && modrm_b == 8'hE0) begin
                        opsz_c = OSZ_16;
                    end
                    if (is_mem && (op == 8'hD9 || op == 8'hDD) && (reg_f == 3'd4 || reg_f == 3'd6)) begin
                        urom_ent_c = (reg_f == 3'd6) ? UROM_FPU_ENV_SAVE : UROM_FPU_ENV_RSTOR;
                    end else if (is_mem && ((op == 8'hDB && reg_f == 3'd5) || (op == 8'hDF && reg_f == 3'd4))) begin
                        fpu_msz_c  = FPU_MEM_80;
                        fpu_mrd_c  = 1'b1;
                        urom_ent_c = UROM_FPU_LD80;
                    end else if (is_mem && ((op == 8'hDB && reg_f == 3'd7) || (op == 8'hDF && reg_f == 3'd6))) begin
                        fpu_msz_c  = FPU_MEM_80;
                        fpu_mrd_c  = 1'b0;
                        urom_ent_c = UROM_FPU_ST80;
                    end else begin
                        urom_ent_c = UROM_FPU_OP;
                        case (op[2:0])
                            3'd0: begin fpu_msz_c = FPU_MEM_32; fpu_mrd_c = 1'b1; end
                            3'd1: begin fpu_msz_c = (reg_f == 3'd5 || reg_f == 3'd7) ? FPU_MEM_16 : FPU_MEM_32; fpu_mrd_c = (reg_f == 3'd0 || reg_f == 3'd5); end
                            3'd2: begin fpu_msz_c = FPU_MEM_32; fpu_mrd_c = 1'b1; end
                            3'd3: begin fpu_msz_c = (reg_f == 3'd5 || reg_f == 3'd7) ? FPU_MEM_80 : FPU_MEM_32; fpu_mrd_c = (reg_f == 3'd0 || reg_f == 3'd5); end
                            3'd4: begin fpu_msz_c = FPU_MEM_64; fpu_mrd_c = 1'b1; end
                            3'd5: begin fpu_msz_c = (reg_f == 3'd7) ? FPU_MEM_16 : FPU_MEM_64; fpu_mrd_c = (reg_f == 3'd0); end
                            3'd6: begin fpu_msz_c = FPU_MEM_16; fpu_mrd_c = 1'b1; end
                            3'd7: begin fpu_msz_c = (reg_f >= 3'd4) ? ((reg_f == 3'd4 || reg_f == 3'd6) ? FPU_MEM_80 : FPU_MEM_64) : FPU_MEM_16; fpu_mrd_c = (reg_f == 3'd0 || reg_f == 3'd4 || reg_f == 3'd5); end
                        endcase
                    end
                end

                8'hE0, 8'hE1, 8'hE2: begin use_urom_c = 1'b1; urom_ent_c = UROM_LOOP; end
                8'hE3:               begin use_urom_c = 1'b1; urom_ent_c = UROM_JCXZ; end

                8'hE4, 8'hE5, 8'hEC, 8'hED: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    use_urom_c = 1'b1;
                    urom_ent_c = UROM_IO_IN;
                end
                8'hE6, 8'hE7, 8'hEE, 8'hEF: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    use_urom_c = 1'b1;
                    urom_ent_c = UROM_IO_OUT;
                end

                8'hE8: begin
                    fast_uop_c.alu_op   = ALU_ADD;
                    fast_uop_c.src_a    = R_NEXT_EIP;
                    fast_uop_c.src_b    = R_INST_IMM;
                    fast_uop_c.seg_sel  = SEG_SS;
                    fast_uop_c.mem_op   = MEM_WR_SEG;
                    fast_uop_c.agu_mode = AGU_PUSH;
                    fast_uop_c.br_op    = BR_ARCH_CALL;
                end

                8'hE9, 8'hEB: begin
                    fast_uop_c.alu_op   = ALU_ADD;
                    fast_uop_c.src_a    = R_NEXT_EIP;
                    fast_uop_c.src_b    = R_INST_IMM;
                    fast_uop_c.br_op    = BR_ARCH_JMP;
                end

                8'hEA: begin use_urom_c = 1'b1; urom_ent_c = UROM_FAR_JMP; end

                8'hF4: begin fast_uop_c.alu_op = ALU_CACHE_OP; fast_uop_c.u_imm = 11'd3; end
                8'hF5: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd2; end
                8'hF8: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd0; end
                8'hF9: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd1; end
                8'hFA: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd5; end
                8'hFB: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd6; end
                8'hFC: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd3; end
                8'hFD: begin fast_uop_c.alu_op = ALU_FLAG_OP;  fast_uop_c.u_imm = 11'd4; end

                8'hF6, 8'hF7: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    case (reg_f)
                        3'd0, 3'd1: begin
                            fast_uop_c.alu_op    = ALU_TEST;
                            fast_uop_c.src_a     = is_mem ? R_MEM : R_INST_RM;
                            fast_uop_c.src_b     = R_INST_IMM;
                            fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                            fast_uop_c.flag_mode = 2'd1;
                        end
                        3'd2, 3'd3: begin
                            rmw_alu_c = (reg_f == 3'd2) ? ALU_NOT : ALU_NEG;
                            lock_ok_c = is_mem;
                            if (is_mem) begin
                                use_urom_c = 1'b1;
                                urom_ent_c = UROM_RMW_ALU;
                            end else begin
                                fast_uop_c.alu_op    = rmw_alu_c;
                                fast_uop_c.dst       = R_INST_RM;
                                fast_uop_c.src_a     = R_INST_RM;
                                fast_uop_c.flag_mode = (reg_f == 3'd3) ? 2'd1 : 2'd0;
                            end
                        end
                        3'd4, 3'd5: begin
                            rmw_alu_c  = (reg_f == 3'd4) ? ALU_MUL_U : ALU_MUL_S;
                            use_urom_c = 1'b1;
                            urom_ent_c = UROM_MUL1;
                        end
                        3'd6, 3'd7: begin
                            rmw_alu_c  = (reg_f == 3'd6) ? ALU_DIV_U : ALU_DIV_S;
                            use_urom_c = 1'b1;
                            urom_ent_c = UROM_DIV1;
                        end
                    endcase
                end

                8'hFE: begin
                    is_byte_op = 1'b1;
                    opsz_c     = OSZ_8;
                    if (reg_f == 3'd0 || reg_f == 3'd1) begin
                        rmw_alu_c = (reg_f == 3'd0) ? ALU_INC : ALU_DEC;
                        lock_ok_c = is_mem;
                        if (is_mem) begin
                            use_urom_c = 1'b1;
                            urom_ent_c = UROM_RMW_ALU;
                        end else begin
                            fast_uop_c.alu_op    = rmw_alu_c;
                            fast_uop_c.dst       = R_INST_RM;
                            fast_uop_c.src_a     = R_INST_RM;
                            fast_uop_c.flag_mode = 2'd1;
                        end
                    end else begin
                        fault_ud_c = 1'b1;
                    end
                end

                8'hFF: begin
                    case (reg_f)
                        3'd0, 3'd1: begin
                            rmw_alu_c = (reg_f == 3'd0) ? ALU_INC : ALU_DEC;
                            lock_ok_c = is_mem;
                            if (is_mem) begin
                                use_urom_c = 1'b1;
                                urom_ent_c = UROM_RMW_ALU;
                            end else begin
                                fast_uop_c.alu_op    = rmw_alu_c;
                                fast_uop_c.dst       = R_INST_RM;
                                fast_uop_c.src_a     = R_INST_RM;
                                fast_uop_c.flag_mode = 2'd1;
                            end
                        end
                        3'd2: begin use_urom_c = 1'b1; urom_ent_c = UROM_CALL_RM; end
                        3'd3: begin if (!is_mem) fault_ud_c = 1'b1; else begin use_urom_c = 1'b1; urom_ent_c = UROM_FAR_CALL; end end
                        3'd4: begin use_urom_c = 1'b1; urom_ent_c = UROM_JMP_RM; end
                        3'd5: begin if (!is_mem) fault_ud_c = 1'b1; else begin use_urom_c = 1'b1; urom_ent_c = UROM_FAR_JMP; end end
                        3'd6: begin
                            if (is_mem) begin
                                use_urom_c = 1'b1;
                                urom_ent_c = UROM_PUSH_MEM;
                            end else begin
                                fast_uop_c.alu_op   = ALU_PASS_B;
                                fast_uop_c.src_b    = R_INST_RM;
                                fast_uop_c.seg_sel  = SEG_SS;
                                fast_uop_c.mem_op   = MEM_WR_SEG;
                                fast_uop_c.agu_mode = AGU_PUSH;
                            end
                        end
                        default: fault_ud_c = 1'b1;
                    endcase
                end

                default: fault_ud_c = 1'b1;
            endcase
        end else begin
            case (op)
                8'h00: begin
                    opsz_c = ((reg_f == 3'd0 || reg_f == 3'd1) && !is_mem && eff_op32) ? OSZ_32 : OSZ_16;
                    case (reg_f)
                        3'd0: begin
                            fast_uop_c.alu_op = ALU_SYS_RD;
                            fast_uop_c.u_imm  = {6'd0, SYS_LDTR_SEL};
                            fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                            fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                        end
                        3'd1: begin
                            fast_uop_c.alu_op = ALU_SYS_RD;
                            fast_uop_c.u_imm  = {6'd0, SYS_TR_SEL};
                            fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                            fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                        end
                        3'd2, 3'd3: begin use_urom_c = 1'b1; urom_ent_c = UROM_LLDT_LTR; end
                        3'd4, 3'd5: begin use_urom_c = 1'b1; urom_ent_c = UROM_LAR_LSL_VER; end
                        default: fault_ud_c = 1'b1;
                    endcase
                end

                8'h01: begin
                    case (reg_f)
                        3'd0, 3'd1: begin if (!is_mem) fault_ud_c = 1'b1; else begin use_urom_c = 1'b1; urom_ent_c = UROM_SGDT_SIDT; end end
                        3'd2, 3'd3: begin if (!is_mem) fault_ud_c = 1'b1; else begin use_urom_c = 1'b1; urom_ent_c = UROM_LGDT_LIDT; end end
                        3'd4: begin
                            opsz_c            = is_mem ? OSZ_16 : (eff_op32 ? OSZ_32 : OSZ_16);
                            fast_uop_c.alu_op = ALU_SYS_RD;
                            fast_uop_c.u_imm  = {6'd0, SYS_SMSW_LMSW};
                            fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                            fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                        end
                        3'd6: begin
                            opsz_c            = OSZ_16;
                            fast_uop_c.alu_op = ALU_SYS_WR;
                            fast_uop_c.u_imm  = {6'd0, SYS_SMSW_LMSW};
                            fast_uop_c.src_a  = is_mem ? R_MEM : R_INST_RM;
                            fast_uop_c.mem_op = is_mem ? MEM_RD_SEG : MEM_NONE;
                        end
                        3'd7: begin
                            if (!is_mem) fault_ud_c = 1'b1;
                            else begin
                                fast_uop_c.alu_op = ALU_CACHE_OP;
                                fast_uop_c.u_imm  = 11'd2;
                                fast_uop_c.src_a  = R_EA;
                            end
                        end
                        default: fault_ud_c = 1'b1;
                    endcase
                end

                8'h02, 8'h03: begin use_urom_c = 1'b1; urom_ent_c = UROM_LAR_LSL_VER; end
                8'h06:        begin fast_uop_c.alu_op = ALU_CACHE_OP; fast_uop_c.u_imm = 11'd4; end
                8'h08:        begin fast_uop_c.alu_op = ALU_CACHE_OP; fast_uop_c.u_imm = 11'd0; end
                8'h09:        begin fast_uop_c.alu_op = ALU_CACHE_OP; fast_uop_c.u_imm = 11'd1; end
                8'h0B:        fault_ud_c = 1'b1;

                8'h20: begin
                    if (reg_f != 3'd0 && reg_f != 3'd2 && reg_f != 3'd3 && reg_f != 3'd4) fault_ud_c = 1'b1;
                    else begin
                        opsz_c            = OSZ_32;
                        fast_uop_c.alu_op = ALU_SYS_RD;
                        fast_uop_c.u_imm  = {6'd0, SYS_CR_BY_REG};
                        fast_uop_c.dst    = R_INST_RM;
                    end
                end
                8'h22: begin
                    if (reg_f != 3'd0 && reg_f != 3'd2 && reg_f != 3'd3 && reg_f != 3'd4) fault_ud_c = 1'b1;
                    else begin
                        opsz_c            = OSZ_32;
                        fast_uop_c.alu_op = ALU_SYS_WR;
                        fast_uop_c.u_imm  = {6'd0, SYS_CR_BY_REG};
                        fast_uop_c.src_a  = R_INST_RM;
                    end
                end
                8'h21: begin
                    opsz_c            = OSZ_32;
                    fast_uop_c.alu_op = ALU_SYS_RD;
                    fast_uop_c.u_imm  = {6'd0, SYS_DR_BY_REG};
                    fast_uop_c.dst    = R_INST_RM;
                end
                8'h23: begin
                    opsz_c            = OSZ_32;
                    fast_uop_c.alu_op = ALU_SYS_WR;
                    fast_uop_c.u_imm  = {6'd0, SYS_DR_BY_REG};
                    fast_uop_c.src_a  = R_INST_RM;
                end
                8'h24, 8'h26: fault_ud_c = 1'b1;

                8'h30: begin opsz_c = OSZ_32; fast_uop_c.alu_op = ALU_WRMSR; fast_uop_c.src_a = R_EAX; fast_uop_c.src_b = R_EDX; end
                8'h31: begin opsz_c = OSZ_32; fast_uop_c.alu_op = ALU_RDTSC; fast_uop_c.dst = R_EAX; end
                8'h32: begin opsz_c = OSZ_32; fast_uop_c.alu_op = ALU_RDMSR; fast_uop_c.dst = R_EAX; end
                8'h33: begin opsz_c = OSZ_32; fast_uop_c.alu_op = ALU_RDPMC; fast_uop_c.dst = R_EAX; end

                8'h60, 8'h61, 8'h62, 8'h63, 8'h64, 8'h65, 8'h66, 8'h67,
                8'h68, 8'h69, 8'h6A, 8'h6B, 8'h6E, 8'h6F,
                8'h71, 8'h72, 8'h73, 8'h74, 8'h75, 8'h76, 8'h77, 8'h7E, 8'h7F,
                8'hD1, 8'hD2, 8'hD3, 8'hD5, 8'hD8, 8'hD9, 8'hDB, 8'hDC, 8'hDD, 8'hDF,
                8'hE1, 8'hE2, 8'hE5, 8'hE8, 8'hE9, 8'hEB, 8'hEC, 8'hED, 8'hEF,
                8'hF1, 8'hF2, 8'hF3, 8'hF5, 8'hF8, 8'hF9, 8'hFA, 8'hFC, 8'hFD, 8'hFE: begin
                    if (((op == 8'h71 || op == 8'h72) && (is_mem || (reg_f != 3'd2 && reg_f != 3'd4 && reg_f != 3'd6))) ||
                        ((op == 8'h73)                && (is_mem || (reg_f != 3'd2 && reg_f != 3'd6)))) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        opsz_c     = OSZ_32;
                        is_mmx_c   = 1'b1;
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_FPU_OP;
                        fpu_msz_c  = (op == 8'h6E || op == 8'h7E) ? FPU_MEM_32 : FPU_MEM_64;
                        fpu_mrd_c  = (op != 8'h7E && op != 8'h7F);
                    end
                end

                8'h80, 8'h81, 8'h82, 8'h83, 8'h84, 8'h85, 8'h86, 8'h87,
                8'h88, 8'h89, 8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F: begin
                    cc_c              = op[3:0];
                    fast_uop_c.alu_op = ALU_ADD;
                    fast_uop_c.src_a  = R_NEXT_EIP;
                    fast_uop_c.src_b  = R_INST_IMM;
                    fast_uop_c.br_op  = BR_ARCH_JCC;
                end

                8'h90, 8'h91, 8'h92, 8'h93, 8'h94, 8'h95, 8'h96, 8'h97,
                8'h98, 8'h99, 8'h9A, 8'h9B, 8'h9C, 8'h9D, 8'h9E, 8'h9F: begin
                    is_byte_op        = 1'b1;
                    opsz_c            = OSZ_8;
                    cc_c              = op[3:0];
                    fast_uop_c.alu_op = ALU_SETCC;
                    fast_uop_c.dst    = is_mem ? R_NONE : R_INST_RM;
                    fast_uop_c.mem_op = is_mem ? MEM_WR_SEG : MEM_NONE;
                end

                8'hA0, 8'hA8: begin use_urom_c = 1'b1; urom_ent_c = UROM_PUSH_SEG; end
                8'hA1, 8'hA9: begin use_urom_c = 1'b1; urom_ent_c = UROM_POP_SEG;  end

                8'hA2: begin opsz_c = OSZ_32; fast_uop_c.alu_op = ALU_CPUID; fast_uop_c.src_a = R_EAX; end
                8'hAA: begin use_urom_c = 1'b1; urom_ent_c = UROM_RSM; end

                8'hA3, 8'hAB, 8'hB3, 8'hBB: begin
                    bop = (op == 8'hA3) ? ALU_BT :
                          (op == 8'hAB) ? ALU_BTS :
                          (op == 8'hB3) ? ALU_BTR : ALU_BTC;
                    rmw_alu_c = bop;
                    lock_ok_c = is_mem && (bop != ALU_BT);
                    if (is_mem) begin
                        use_urom_c = 1'b1;
                        urom_ent_c = (bop == ALU_BT) ? (eff_op32 ? UROM_BT32_MEM    : UROM_BT16_MEM) :
                                                       (eff_op32 ? UROM_BTRMW32_MEM : UROM_BTRMW16_MEM);
                    end else begin
                        fast_uop_c.alu_op    = bop;
                        fast_uop_c.dst       = (bop == ALU_BT) ? R_NONE : R_INST_RM;
                        fast_uop_c.src_a     = R_INST_RM;
                        fast_uop_c.src_b     = R_INST_REG;
                        fast_uop_c.mem_op    = MEM_NONE;
                        fast_uop_c.flag_mode = 2'd1;
                    end
                end
                8'hBA: begin
                    if (reg_f < 3'd4) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        bop = (reg_f == 3'd4) ? ALU_BT :
                              (reg_f == 3'd5) ? ALU_BTS :
                              (reg_f == 3'd6) ? ALU_BTR : ALU_BTC;
                        rmw_alu_c = bop;
                        lock_ok_c = is_mem && (bop != ALU_BT);
                        if (is_mem && bop != ALU_BT) begin
                            use_urom_c = 1'b1;
                            urom_ent_c = UROM_RMW_ALU;
                        end else begin
                            fast_uop_c.alu_op    = bop;
                            fast_uop_c.dst       = (bop == ALU_BT) ? R_NONE : R_INST_RM;
                            fast_uop_c.src_a     = is_mem ? R_MEM : R_INST_RM;
                            fast_uop_c.src_b     = R_INST_IMM;
                            fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                            fast_uop_c.flag_mode = 2'd1;
                        end
                    end
                end

                8'hA4, 8'hA5, 8'hAC, 8'hAD: begin
                    sop       = (op[3] == 1'b0) ? ALU_SHLD : ALU_SHRD;
                    rmw_alu_c = sop;
                    if (is_mem) begin
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_RMW_SHIFT;
                    end else begin
                        fast_uop_c.alu_op    = sop;
                        fast_uop_c.dst       = R_INST_RM;
                        fast_uop_c.src_a     = R_INST_RM;
                        fast_uop_c.src_b     = op[0] ? R_ECX : R_INST_IMM;
                        fast_uop_c.flag_mode = 2'd1;
                    end
                end

                8'hAF: begin use_urom_c = 1'b1; urom_ent_c = UROM_IMUL23; end

                8'hB0, 8'hB1: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    lock_ok_c  = is_mem;
                    use_urom_c = 1'b1;
                    urom_ent_c = is_mem ? UROM_CMPXCHG_RM : UROM_CMPXCHG_RR;
                end

                8'hB2, 8'hB4, 8'hB5: begin
                    if (!is_mem) fault_ud_c = 1'b1;
                    else begin use_urom_c = 1'b1; urom_ent_c = UROM_LSEG; end
                end

                8'hB6, 8'hB7, 8'hBE, 8'hBF: begin
                    fast_uop_c.alu_op = (op == 8'hB6) ? ALU_MOVZX8  :
                                        (op == 8'hB7) ? ALU_MOVZX16 :
                                        (op == 8'hBE) ? ALU_MOVSX8  : ALU_MOVSX16;
                    fast_uop_c.dst    = R_INST_REG;
                    fast_uop_c.src_b  = is_mem ? R_MEM : R_INST_RM;
                    fast_uop_c.mem_op = is_mem ? MEM_RD_SEG : MEM_NONE;
                    if (!op[0] && !is_mem) hi8_rm_c = rm_f[2];
                end

                8'hBC, 8'hBD: begin
                    fast_uop_c.alu_op    = (op == 8'hBC) ? ALU_BSF : ALU_BSR;
                    fast_uop_c.dst       = R_INST_REG;
                    fast_uop_c.src_a     = R_INST_REG;
                    fast_uop_c.src_b     = is_mem ? R_MEM : R_INST_RM;
                    fast_uop_c.mem_op    = is_mem ? MEM_RD_SEG : MEM_NONE;
                    fast_uop_c.flag_mode = 2'd1;
                end

                8'hC0, 8'hC1: begin
                    is_byte_op = !op[0];
                    opsz_c     = is_byte_op ? OSZ_8 : (eff_op32 ? OSZ_32 : OSZ_16);
                    lock_ok_c  = is_mem;
                    use_urom_c = 1'b1;
                    urom_ent_c = is_mem ? UROM_XADD_RM : UROM_XADD_RR;
                end

                8'hC7: begin
                    if (reg_f != 3'd1 || !is_mem) begin
                        fault_ud_c = 1'b1;
                    end else begin
                        opsz_c     = OSZ_32;
                        lock_ok_c  = 1'b1;
                        use_urom_c = 1'b1;
                        urom_ent_c = UROM_CMPXCHG8B;
                    end
                end

                8'hC8, 8'hC9, 8'hCA, 8'hCB, 8'hCC, 8'hCD, 8'hCE, 8'hCF: begin
                    opsz_c            = OSZ_32;
                    fast_uop_c.alu_op = ALU_BSWAP;
                    fast_uop_c.dst    = {2'b00, op[2:0]};
                    fast_uop_c.src_a  = {2'b00, op[2:0]};
                end

                default: fault_ud_c = 1'b1;
            endcase
        end

        if (is_byte_op && need_modrm) begin
            hi8_reg_c = reg_f[2];
            if (!is_mem) hi8_rm_c = rm_f[2];
        end

        if (eff_lock && !lock_ok_c) begin
            fault_ud_c = 1'b1;
        end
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
