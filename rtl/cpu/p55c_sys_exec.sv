// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// P55C 2-Cycle EX-stage System, Protected-Mode Descriptor/Gate/TSS/IOBP/VME Checker,
// and EFLAGS/VME/PVI Validator:
//   - Cycle 1 (s1_latch): registers op_a, op_b, target segment cache entry,
//     shared 32-bit linear-address sum, and 32-bit limit comparison.
//   - Cycle 2: evaluates descriptor/privilege checks directly from registered FFs.
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Ch. 3-7, 12, 16).

module p55c_sys_exec
    import cpu_p55c_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        s1_latch,

    input  alu_op_e     alu_op,
    input  logic        is_desc_chk_i,
    input  op_sz_e      sz,
    input  logic [3:0]  aux_op,
    input  logic [10:0] u_imm,
    input  logic [2:0]  uop_seg,
    input  logic [2:0]  dec_target_seg,
    input  logic [2:0]  rd_seg_idx,
    input  logic [7:0]  dec_opcode,
    input  logic [7:0]  dec_modrm,
    input  logic        dec_op32,
    input  logic [7:0]  dec_imm8,

    input  logic [31:0] op_a,
    input  logic [31:0] op_b,
    input  logic [31:0] bnd_lo,
    input  logic [31:0] bnd_hi,
    input  logic [31:0] tmp_t2,       // Latched selector / vector (committed tmp_q[2])
    input  logic [31:0] tmp_t5,       // Committed tmp_q[5]
    input  logic [31:0] inst_reg_val, // Committed gpr_q[modrm[5:3]]
    input  logic [31:0] port_addr,

    // Architectural system state
    input  logic [31:0] cr0,
    input  logic [31:0] cr4,
    input  logic [31:0] eflags,
    input  logic [1:0]  cpl,
    input  logic [31:0] gdtr_base,
    input  logic [15:0] gdtr_lim,
    input  logic [31:0] idtr_base,
    input  logic [15:0] idtr_lim,
    input  seg_desc_t   segs [0:7],   // ES, CS, SS, DS, FS, GS, LDTR, TR
    input  logic        gate_is_32_q,
    input  logic        gate_is_int_q,
    input  logic        exc_is_sw_q,

    // Registered S1 operand & segment read outputs (shared across EX & WB)
    output logic [31:0] s1_op_a_o,
    output logic [31:0] s1_op_b_o,
    output seg_desc_t   s1_seg_dsc_o,

    // Outputs (valid on Cycle 2)
    output logic [31:0] res,
    output logic        uzf,
    output logic        fault_valid,
    output logic [7:0]  fault_vec,
    output logic [15:0] fault_err,
    output logic        fault_has_err,

    // Side-effect updates applied on WB commit
    output logic        seg_wr_en,
    output logic [2:0]  seg_wr_idx,
    output seg_desc_t   seg_wr_val,
    output logic        cpl_wr_en,
    output logic [1:0]  cpl_wr_val,
    output logic        scrub_segs_en,
    output logic        zero_v86_segs_en,
    output logic        save_old_cs_en,
    output logic        t2_wr_en,
    output logic [31:0] t2_wr_val,
    output logic        gate_meta_we,
    output logic        gate_meta_is32,
    output logic        gate_meta_isint,
    output logic        flags_wr_en,
    output logic [31:0] flags_wr_val,
    output logic        set_int_shadow,
    output logic        sw_int_setup_en,
    output logic [7:0]  sw_int_vec,
    output logic        tss_install_en
);

    wire        pe      = cr0[0];
    wire        vm      = eflags[FL_VM];
    wire        vme     = cr4[0];
    wire        pvi     = cr4[1];
    wire [1:0]  iopl    = eflags[13:12];
    wire        pm      = pe && !vm;
    wire [2:0]  eff_seg = (u_imm[0] ||
                           (alu_op == ALU_SEG_LD && (aux_op == SEGLD_HIDDEN_WR || aux_op == SEGLD_V86_SEG)))
                          ? uop_seg : dec_target_seg;

    wire [2:0]  seg_mux_idx = (alu_op == ALU_PASS_B || alu_op == ALU_CACHE_OP) ? rd_seg_idx : eff_seg;

    // Cycle-1 shared 32-bit descriptor/TSS linear address mux (32-bit add in Cycle 2, 17-bit limit compare registered in Cycle 1).
    logic [31:0] lin_base_c, lin_off_c, lim_rhs_c;
    logic [16:0] lim_lhs17_c;

    always_comb begin
        logic       use_ldt, tss32;
        logic [1:0] dpl_c;
        use_ldt = op_a[2];
        tss32   = segs[SEG_TR].ar[3];
        dpl_c   = op_b[14:13];

        lin_base_c  = segs[SEG_TR].base;
        lin_off_c   = 32'd102;
        lim_lhs17_c = 17'd0;
        lim_rhs_c   = segs[SEG_TR].limit;

        if (is_desc_chk_i) begin
            if (u_imm[3:0] == 4'd7) begin
                lin_base_c  = idtr_base;
                lin_off_c   = {21'd0, op_a[7:0], 3'b000};
                lim_lhs17_c = {6'd0,  op_a[7:0], 3'b111};
                lim_rhs_c   = {16'd0, idtr_lim};
            end else if (u_imm[3:0] == 4'd1) begin
                lin_base_c  = use_ldt ? segs[SEG_LDTR].base  : gdtr_base;
                lin_off_c   = {16'd0, op_a[15:3], 3'b000};
                lim_lhs17_c = {1'b0,  op_a[15:3], 3'b111};
                lim_rhs_c   = use_ldt ? segs[SEG_LDTR].limit : {16'd0, gdtr_lim};
            end
        end else if (aux_op == SEGLD_DESC_ADDR) begin
            lin_base_c  = use_ldt ? segs[SEG_LDTR].base  : gdtr_base;
            lin_off_c   = {16'd0, op_a[15:3], 3'b000};
            lim_lhs17_c = {1'b0,  op_a[15:3], 3'b111};
            lim_rhs_c   = use_ldt ? segs[SEG_LDTR].limit : {16'd0, gdtr_lim};
        end else if (aux_op == SEGLD_RING_CHK) begin
            lin_base_c  = segs[SEG_TR].base;
            lin_off_c   = tss32 ? (32'd4 + {27'd0, dpl_c, 3'b000}) : (32'd2 + {28'd0, dpl_c, 2'b00});
            lim_lhs17_c = lin_off_c[16:0] + 17'd5;
            lim_rhs_c   = segs[SEG_TR].limit;
        end else if (aux_op == SEGLD_IOBP_CHK) begin
            automatic logic [17:0] iobp_p1 = {1'b0, op_a[15:0], 1'b1} + {4'd0, port_addr[15:3], 1'b1};
            lin_base_c  = segs[SEG_TR].base;
            lin_off_c   = {15'd0, ({1'b0, op_a[15:0]} + {4'd0, port_addr[15:3]})};
            lim_lhs17_c = iobp_p1[17:1];
            lim_rhs_c   = segs[SEG_TR].limit;
        end else if (aux_op == SEGLD_VME_CHK) begin
            lin_base_c  = segs[SEG_TR].base;
            lin_off_c   = {16'd0, op_a[15:0]} + {27'h7FF_FFFF, op_b[7:3]};
            lim_lhs17_c = DOS_ULTIMATE ? ({1'b0, op_a[15:0]} + {12'hFFF, op_b[7:3]}) : lin_off_c[16:0];
            lim_rhs_c   = segs[SEG_TR].limit;
        end
    end

    logic [31:0] s1_op_a_q, s1_op_b_q, s1_lin_base_q, s1_lin_off_q;
    wire  [31:0] s1_lin_sum_q = s1_lin_base_q + s1_lin_off_q;
    logic        s1_lim_gt_q;
    logic        s1_tr_vme_bad_q;
    logic        s1_bound_fail_q;
    logic [31:0] s1_bnd_bv_q, s1_bnd_lo_q, s1_bnd_hi_q;
    logic        s1_is_ltr_q;
    logic        s1_is_verr_q;
    logic [2:0]  s1_eff_seg_q;
    logic        s1_is_ss_q;
    logic        s1_is_cs_q;
    logic [3:0]  s1_u_imm4_q;
    logic [3:0]  s1_aux_op_q;
    logic        s1_op32_q;
    logic        s1_op_lar_q;
    logic        s1_op_lsl_q;
    logic        s1_op_into_q;
    logic        s1_op_intn_q;
    (* maxfan = 16 *) alu_op_e s1_alu_op_q;
    logic [7:0]  s1_sw_vec_q;
    seg_desc_t   s1_cur_seg_q;

    assign s1_op_a_o    = s1_op_a_q;
    assign s1_op_b_o    = s1_op_b_q;
    assign s1_seg_dsc_o = s1_cur_seg_q;

    logic bnd_fail_c, bnd_fail_s2_c;
    always_comb begin
        logic signed [31:0] bv_c, blo_c, bhi_c;
        logic signed [31:0] bv2_c, blo2_c, bhi2_c;
        if (dec_op32) begin
            bv_c  = inst_reg_val;
            blo_c = bnd_lo;
            bhi_c = bnd_hi;
        end else begin
            bv_c  = {{16{inst_reg_val[15]}}, inst_reg_val[15:0]};
            blo_c = {{16{bnd_lo[15]}}, bnd_lo[15:0]};
            bhi_c = {{16{bnd_hi[15]}}, bnd_hi[15:0]};
        end
        bnd_fail_c = (bv_c < blo_c) || (bv_c > bhi_c);

        if (s1_op32_q) begin
            bv2_c  = s1_bnd_bv_q;
            blo2_c = s1_bnd_lo_q;
            bhi2_c = s1_bnd_hi_q;
        end else begin
            bv2_c  = {{16{s1_bnd_bv_q[15]}}, s1_bnd_bv_q[15:0]};
            blo2_c = {{16{s1_bnd_lo_q[15]}}, s1_bnd_lo_q[15:0]};
            bhi2_c = {{16{s1_bnd_hi_q[15]}}, s1_bnd_hi_q[15:0]};
        end
        bnd_fail_s2_c = (bv2_c < blo2_c) || (bv2_c > bhi2_c);
    end

    always_ff @(posedge clk_cpu) begin
        if (s1_latch) begin
            s1_op_a_q          <= op_a;
            s1_op_b_q          <= op_b;
            s1_lin_base_q      <= lin_base_c;
            s1_lin_off_q       <= lin_off_c;
            s1_lim_gt_q        <= (lim_rhs_c[31:17] == 15'd0) && (lim_lhs17_c > lim_rhs_c[16:0]);
            s1_tr_vme_bad_q    <= !segs[SEG_TR].usable || (segs[SEG_TR].limit < 32'd103);
            s1_bound_fail_q    <= DOS_ULTIMATE ? 1'b0 : bnd_fail_c;
            s1_bnd_bv_q        <= inst_reg_val;
            s1_bnd_lo_q        <= bnd_lo;
            s1_bnd_hi_q        <= bnd_hi;
            s1_is_ltr_q        <= !u_imm[0] && dec_modrm[3];
            s1_is_verr_q       <= (dec_modrm[5:3] == 3'd4);
            s1_eff_seg_q       <= eff_seg;
            s1_is_ss_q         <= (eff_seg == SEG_SS);
            s1_is_cs_q         <= (eff_seg == SEG_CS);
            s1_u_imm4_q        <= u_imm[3:0];
            s1_aux_op_q        <= aux_op;
            s1_op32_q          <= dec_op32;
            s1_op_lar_q        <= (dec_opcode == 8'h02);
            s1_op_lsl_q        <= (dec_opcode == 8'h03);
            s1_op_into_q       <= (dec_opcode == 8'hCE);
            s1_op_intn_q       <= (dec_opcode == 8'hCD);
            s1_sw_vec_q        <= (dec_opcode == 8'hCC) ? 8'd3 :
                                  (dec_opcode == 8'hCE) ? 8'd4 : dec_imm8;
            s1_alu_op_q        <= alu_op;
            s1_cur_seg_q       <= segs[seg_mux_idx];
        end
    end

    // Cycle-2 evaluation purely from registered s1_*_q and committed arch state.
    always_comb begin
        logic [15:0] sel;
        logic [31:0] d_lo, d_hi;
        logic [7:0]  ar;
        logic [1:0]  dpl, rpl;
        logic [3:0]  dtype;
        logic        s_bit, present;
        logic [31:0] fl_new;
        logic [15:0] err_sel;
        seg_desc_t   parsed_desc;
        logic        is_iret;
        logic [31:0] fl_mask;

        res              = s1_op_a_q;
        is_iret          = 1'b0;
        fl_mask          = 32'd0;
        uzf              = 1'b0;
        fault_valid      = 1'b0;
        fault_vec        = EXC_GP;
        fault_err        = 16'd0;
        fault_has_err    = 1'b1;

        seg_wr_en        = 1'b0;
        seg_wr_idx       = s1_eff_seg_q;
        seg_wr_val       = s1_cur_seg_q;
        cpl_wr_en        = 1'b0;
        cpl_wr_val       = cpl;
        scrub_segs_en    = 1'b0;
        zero_v86_segs_en = 1'b0;
        save_old_cs_en   = 1'b0;
        t2_wr_en         = 1'b0;
        t2_wr_val        = 32'd0;
        gate_meta_we     = 1'b0;
        gate_meta_is32   = gate_is_32_q;
        gate_meta_isint  = gate_is_int_q;
        flags_wr_en      = 1'b0;
        flags_wr_val     = eflags;
        set_int_shadow   = 1'b0;
        sw_int_setup_en  = 1'b0;
        sw_int_vec       = 8'd0;
        tss_install_en   = 1'b0;

        sel     = tmp_t2[15:0];
        d_lo    = s1_op_a_q;
        d_hi    = s1_op_b_q;
        ar      = d_hi[15:8];
        present = ar[7];
        dpl     = ar[6:5];
        s_bit   = ar[4];
        dtype   = ar[3:0];
        rpl     = sel[1:0];
        err_sel     = {sel[15:2], 2'b00};
        fl_new      = eflags;
        parsed_desc = parse_x86_desc(sel, {d_hi, d_lo});

        case (DOS_ULTIMATE ? s1_alu_op_q : alu_op)
            ALU_FLAG_OP: begin
                case (s1_u_imm4_q)
                    4'd0: begin fl_new[FL_CF] = 1'b0; flags_wr_en = 1'b1; end
                    4'd1: begin fl_new[FL_CF] = 1'b1; flags_wr_en = 1'b1; end
                    4'd2: begin fl_new[FL_CF] = ~eflags[FL_CF]; flags_wr_en = 1'b1; end
                    4'd3: begin fl_new[FL_DF] = 1'b0; flags_wr_en = 1'b1; end
                    4'd4: begin fl_new[FL_DF] = 1'b1; flags_wr_en = 1'b1; end

                    4'd5: begin // CLI
                        if (!pe || (!vm && cpl <= iopl) || (vm && iopl == 2'd3)) begin
                            fl_new[FL_IF] = 1'b0;
                            flags_wr_en   = 1'b1;
                        end else if ((vm && vme) || (!vm && cpl == 2'd3 && pvi)) begin
                            fl_new[FL_VIF] = 1'b0;
                            flags_wr_en    = 1'b1;
                        end else begin
                            fault_valid = 1'b1;
                        end
                    end

                    4'd6: begin // STI
                        if (!pe || (!vm && cpl <= iopl) || (vm && iopl == 2'd3)) begin
                            fl_new[FL_IF]  = 1'b1;
                            flags_wr_en    = 1'b1;
                            set_int_shadow = !eflags[FL_IF];
                        end else if ((vm && vme) || (!vm && cpl == 2'd3 && pvi)) begin
                            if (eflags[FL_VIP]) begin
                                fault_valid = 1'b1;
                            end else begin
                                fl_new[FL_VIF] = 1'b1;
                                flags_wr_en    = 1'b1;
                            end
                        end else begin
                            fault_valid = 1'b1;
                        end
                    end

                    4'd7: begin // SAHF
                        fl_new[7:0] = {s1_op_a_q[15:14], 1'b0, s1_op_a_q[12], 1'b0, s1_op_a_q[10], 1'b1, s1_op_a_q[8]};
                        flags_wr_en = 1'b1;
                    end

                    4'd8: begin // LAHF
                        res = {s1_op_a_q[31:16], eflags[FL_SF], eflags[FL_ZF], 1'b0, eflags[FL_AF],
                               1'b0, eflags[FL_PF], 1'b1, eflags[FL_CF], s1_op_a_q[7:0]};
                    end

                    4'd9: begin // PUSHF
                        if (vm && iopl < 2'd3) begin
                            if (vme && !s1_op32_q) begin
                                res        = eflags & 32'h0000_FFFF;
                                res[FL_IF] = eflags[FL_VIF];
                                res[13:12] = 2'b11;
                            end else begin
                                fault_valid = 1'b1;
                            end
                        end else begin
                            res = eflags & 32'h00FC_FFFF;
                        end
                    end

                    4'd10, 4'd11: begin // POPF / IRET / RSM EFLAGS writer
                        is_iret = (s1_u_imm4_q == 4'd11);
                        if (is_iret && (s1_aux_op_q == 4'd14)) begin
                            fl_new      = (s1_op_a_q & 32'h003F_7FD5) | 32'h0000_0002;
                            flags_wr_en = 1'b1;
                        end else if (vm && iopl < 2'd3) begin
                            if (vme && !s1_op32_q) begin
                                if (s1_op_a_q[FL_TF] || (eflags[FL_VIP] && s1_op_a_q[FL_IF])) begin
                                    fault_valid = 1'b1;
                                end else begin
                                    fl_new[15:0]   = (s1_op_a_q[15:0] & 16'h0FD5) | (eflags[15:0] & 16'h3200) | 16'h0002;
                                    fl_new[FL_VIF] = s1_op_a_q[FL_IF];
                                    flags_wr_en    = 1'b1;
                                end
                            end else begin
                                fault_valid = 1'b1;
                            end
                        end else begin
                            fl_mask = s1_op32_q ? (is_iret ? 32'h003F_7FD5 : 32'h0024_7FD5) : 32'h0000_7FD5;
                            if (pe && cpl > 2'd0) begin
                                fl_mask[13:12] = 2'b00;
                                if (is_iret) begin
                                    fl_mask[FL_VM]  = 1'b0;
                                    fl_mask[FL_VIF] = 1'b0;
                                    fl_mask[FL_VIP] = 1'b0;
                                end
                            end
                            if (pe && cpl > iopl) fl_mask[FL_IF] = 1'b0;
                            if (!is_iret && vm) begin
                                fl_mask[13:12] = 2'b00;
                                fl_mask[FL_VM] = 1'b0;
                            end
                            fl_new      = (eflags & ~fl_mask) | (s1_op_a_q & fl_mask) | 32'h0000_0002;
                            flags_wr_en = 1'b1;
                            if (is_iret && fl_new[FL_VM]) begin
                                cpl_wr_en  = 1'b1;
                                cpl_wr_val = 2'd3;
                            end
                        end
                    end

                    4'd12: begin fl_new[FL_VIF] = 1'b0; fl_new[FL_TF] = 1'b0; flags_wr_en = 1'b1; end
                    4'd13: begin fl_new[FL_IF] = 1'b0; fl_new[FL_TF] = 1'b0; fl_new[FL_AC] = 1'b0; flags_wr_en = 1'b1; end
                    4'd14: begin
                        fl_new[FL_VM] = 1'b0;
                        fl_new[FL_RF] = 1'b0;
                        fl_new[FL_NT] = 1'b0;
                        fl_new[FL_TF] = 1'b0;
                        if (gate_is_int_q) fl_new[FL_IF] = 1'b0;
                        flags_wr_en = 1'b1;
                    end
                    4'd15: begin
                        if (vm && iopl < 2'd3 && !(vme && !s1_op32_q)) fault_valid = 1'b1;
                    end
                    default: ;
                endcase
                flags_wr_val = fl_new;
            end

            ALU_SEG_LD: begin
                case (s1_aux_op_q)
                    SEGLD_REAL: begin
                        seg_wr_en         = 1'b1;
                        seg_wr_idx        = s1_eff_seg_q;
                        seg_wr_val        = s1_cur_seg_q;
                        seg_wr_val.sel    = s1_op_a_q[15:0];
                        seg_wr_val.base   = {12'd0, s1_op_a_q[15:0], 4'd0};
                        seg_wr_val.usable = 1'b1;
                        if (vm) begin
                            seg_wr_val.limit = 32'h0000_FFFF;
                            seg_wr_val.d_b   = 1'b0;
                            seg_wr_val.ar    = s1_is_cs_q ? 8'hFB : 8'hF3;
                        end
                        if (s1_is_ss_q && !s1_u_imm4_q[0]) begin
                            set_int_shadow = 1'b1;
                        end
                    end

                    SEGLD_DESC_ADDR: begin
                        logic [15:0] s_in;
                        logic        use_ldt;
                        logic [7:0]  fvec;
                        s_in    = s1_op_a_q[15:0];
                        use_ldt = s_in[2];
                        fvec    = (s1_u_imm4_q[1:0] == 2'd3) ? EXC_TS : EXC_GP;

                        if (s1_u_imm4_q[2] && !pm) begin
                            fault_valid   = 1'b1;
                            fault_vec     = EXC_UD;
                            fault_has_err = 1'b0;
                        end else if (s1_u_imm4_q[2] && cpl != 2'd0) begin
                            fault_valid = 1'b1;
                        end else if (s_in[15:2] == 14'd0) begin
                            if (s1_u_imm4_q[1:0] == 2'd1) begin
                                fault_valid = 1'b1;
                                fault_vec   = fvec;
                            end else begin
                                uzf = 1'b1;
                                res = 32'd0;
                            end
                        end else if (s1_u_imm4_q[1:0] == 2'd2 && use_ldt) begin
                            fault_valid = 1'b1;
                            fault_err   = {s_in[15:2], 2'b00};
                        end else if ((use_ldt && !segs[SEG_LDTR].usable) || s1_lim_gt_q) begin
                            fault_valid = 1'b1;
                            fault_vec   = fvec;
                            fault_err   = {s_in[15:2], 2'b00};
                        end else begin
                            uzf = 1'b0;
                            res = s1_lin_sum_q;
                        end
                    end

                    SEGLD_DATA: begin
                        if (sel[15:2] == 14'd0) begin
                            if (s1_is_ss_q) begin
                                fault_valid = 1'b1;
                            end else begin
                                seg_wr_en         = 1'b1;
                                seg_wr_idx        = s1_eff_seg_q;
                                seg_wr_val        = '0;
                                seg_wr_val.sel    = sel;
                                seg_wr_val.usable = 1'b0;
                            end
                        end else if (s1_is_ss_q) begin
                            if (!s_bit || dtype[3] || !dtype[1] || (rpl != cpl) || (dpl != cpl)) begin
                                fault_valid = 1'b1;
                                fault_err   = err_sel;
                            end else if (!present) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_SS;
                                fault_err   = err_sel;
                            end else begin
                                seg_wr_en      = 1'b1;
                                seg_wr_idx     = SEG_SS;
                                seg_wr_val     = parsed_desc;
                                set_int_shadow = !s1_u_imm4_q[0];
                            end
                        end else begin
                            logic ok_type, ok_priv;
                            ok_type = s_bit && (!dtype[3] || dtype[1]);
                            ok_priv = (dtype[3] && dtype[2]) || ((dpl >= cpl) && (dpl >= rpl));
                            if (!ok_type || !ok_priv) begin
                                fault_valid = 1'b1;
                                fault_err   = err_sel;
                            end else if (!present) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_NP;
                                fault_err   = err_sel;
                            end else begin
                                seg_wr_en  = 1'b1;
                                seg_wr_idx = s1_eff_seg_q;
                                seg_wr_val = parsed_desc;
                            end
                        end
                    end

                    SEGLD_CODE: begin
                        if (!s_bit && (s1_u_imm4_q[2:0] == 3'd0 || s1_u_imm4_q[2:0] == 3'd2)) begin
                            if (dtype == 4'd1 || dtype == 4'd4 || dtype == 4'd5 ||
                                dtype == 4'd9 || dtype == 4'd12) begin
                                if ((dpl < cpl) || (dpl < rpl)) begin
                                    fault_valid = 1'b1;
                                    fault_err   = err_sel;
                                end else if (!present) begin
                                    fault_valid = 1'b1;
                                    fault_vec   = EXC_NP;
                                    fault_err   = err_sel;
                                end else begin
                                    uzf = 1'b0;
                                    res = {28'd0, dtype};
                                end
                            end else begin
                                fault_valid = 1'b1;
                                fault_err   = err_sel;
                            end
                        end else begin
                            logic priv_ok;
                            if (s1_u_imm4_q[2:0] == 3'd4)                                  priv_ok = dtype[2] ? (dpl <= rpl) : (dpl == rpl);
                            else if (s1_u_imm4_q[2:0] == 3'd3 || s1_u_imm4_q[2:0] == 3'd1) priv_ok = (dpl <= cpl);
                            else                                                           priv_ok = dtype[2] ? (dpl <= cpl) : ((rpl <= cpl) && (dpl == cpl));

                            if (!s_bit || !dtype[3] || !priv_ok) begin
                                fault_valid = 1'b1;
                                fault_vec   = (s1_u_imm4_q[2:0] == 3'd4) ? EXC_TS : EXC_GP;
                                fault_err   = err_sel;
                            end else if (!present) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_NP;
                                fault_err   = err_sel;
                            end else begin
                                uzf = 1'b1;
                                if (s1_u_imm4_q[2:0] != 3'd2) begin
                                    logic [1:0] new_cpl;
                                    new_cpl = (s1_u_imm4_q[2:0] == 3'd4) ? rpl :
                                              (s1_u_imm4_q[2:0] == 3'd3) ? (dtype[2] ? cpl : dpl) : cpl;
                                    seg_wr_en           = 1'b1;
                                    seg_wr_idx          = SEG_CS;
                                    seg_wr_val          = parsed_desc;
                                    seg_wr_val.sel[1:0] = new_cpl;
                                    if (s1_u_imm4_q[2:0] == 3'd3 || s1_u_imm4_q[2:0] == 3'd4) begin
                                        cpl_wr_en      = 1'b1;
                                        cpl_wr_val     = new_cpl;
                                        save_old_cs_en = (s1_u_imm4_q[2:0] == 3'd3);
                                    end
                                end
                            end
                        end
                    end

                    SEGLD_LDTR: begin
                        logic is_ltr;
                        is_ltr = s1_is_ltr_q;
                        if (sel[15:2] == 14'd0) begin
                            if (is_ltr) begin
                                fault_valid = 1'b1;
                            end else begin
                                seg_wr_en         = 1'b1;
                                seg_wr_idx        = SEG_LDTR;
                                seg_wr_val        = '0;
                                seg_wr_val.usable = 1'b0;
                            end
                        end else if (is_ltr) begin
                            if (s_bit || (dtype != 4'd1 && dtype != 4'd9)) begin
                                fault_valid = 1'b1;
                                fault_err   = err_sel;
                            end else if (!present) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_NP;
                                fault_err   = err_sel;
                            end else begin
                                seg_wr_en       = 1'b1;
                                seg_wr_idx      = SEG_TR;
                                seg_wr_val      = parsed_desc;
                                seg_wr_val.ar[1] = 1'b1;
                                res             = d_hi | 32'h0000_0200;
                                uzf             = 1'b1;
                            end
                        end else begin
                            if (s_bit || dtype != 4'd2) begin
                                fault_valid = 1'b1;
                                fault_vec   = s1_u_imm4_q[0] ? EXC_TS : EXC_GP;
                                fault_err   = err_sel;
                            end else if (!present) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_NP;
                                fault_err   = err_sel;
                            end else begin
                                seg_wr_en  = 1'b1;
                                seg_wr_idx = SEG_LDTR;
                                seg_wr_val = parsed_desc;
                            end
                        end
                    end

                    SEGLD_IDT_GATE: begin
                        logic [15:0] idt_err;
                        idt_err = {5'd0, tmp_t2[7:0], 2'b01, !exc_is_sw_q};
                        if (s_bit || !(dtype == 4'd5 || dtype == 4'd6 || dtype == 4'd7 ||
                                       dtype == 4'd14 || dtype == 4'd15)) begin
                            fault_valid = 1'b1;
                            fault_err   = idt_err;
                        end else if (exc_is_sw_q && (dpl < cpl)) begin
                            fault_valid = 1'b1;
                            fault_err   = idt_err;
                        end else if (!present) begin
                            fault_valid = 1'b1;
                            fault_vec   = EXC_NP;
                            fault_err   = idt_err;
                        end else begin
                            t2_wr_en        = 1'b1;
                            t2_wr_val       = {16'd0, d_lo[31:16]};
                            res             = (dtype == 4'd14 || dtype == 4'd15) ?
                                              {d_hi[31:16], d_lo[15:0]} : {16'd0, d_lo[15:0]};
                            gate_meta_we    = 1'b1;
                            gate_meta_is32  = (dtype == 4'd14 || dtype == 4'd15);
                            gate_meta_isint = (dtype == 4'd6  || dtype == 4'd14);
                            uzf             = (dtype == 4'd5);
                        end
                    end

                    SEGLD_CALL_GATE: begin
                        t2_wr_en        = 1'b1;
                        t2_wr_val       = {16'd0, d_lo[31:16]};
                        res             = (dtype == 4'd12) ? {d_hi[31:16], d_lo[15:0]} : {16'd0, d_lo[15:0]};
                        gate_meta_we    = 1'b1;
                        gate_meta_is32  = (dtype == 4'd12);
                        gate_meta_isint = 1'b0;
                    end

                    SEGLD_RING_CHK: begin
                        if (!s_bit || !dtype[3] || (dpl > cpl)) begin
                            fault_valid = 1'b1;
                            fault_err   = err_sel;
                        end else if (!present) begin
                            fault_valid = 1'b1;
                            fault_vec   = EXC_NP;
                            fault_err   = err_sel;
                        end else if ((!dtype[2] && dpl < cpl) || vm) begin
                            if (!segs[SEG_TR].usable || s1_lim_gt_q) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_TS;
                                fault_err   = {segs[SEG_TR].sel[15:2], 2'b00};
                            end else begin
                                uzf = 1'b1;
                                res = s1_lin_sum_q;
                            end
                        end else begin
                            uzf = 1'b0;
                        end
                    end

                    SEGLD_RET_CS: begin
                        if (rpl < cpl || !s_bit || !dtype[3] ||
                            (dtype[2] ? (dpl > rpl) : (dpl != rpl))) begin
                            fault_valid = 1'b1;
                            fault_err   = err_sel;
                        end else if (!present) begin
                            fault_valid = 1'b1;
                            fault_vec   = EXC_NP;
                            fault_err   = err_sel;
                        end else begin
                            uzf = (rpl > cpl);
                            if ((rpl == cpl) || s1_u_imm4_q[0]) begin
                                seg_wr_en     = 1'b1;
                                seg_wr_idx    = SEG_CS;
                                seg_wr_val    = parsed_desc;
                                cpl_wr_en     = 1'b1;
                                cpl_wr_val    = rpl;
                                scrub_segs_en = (rpl > cpl);
                            end
                        end
                    end

                    SEGLD_V86_SEG: begin
                        if (s1_u_imm4_q[0] == 1'b0) begin
                            zero_v86_segs_en = 1'b1;
                        end else begin
                            seg_wr_en  = 1'b1;
                            seg_wr_idx = s1_eff_seg_q;
                            seg_wr_val = make_real_seg(s1_op_a_q[15:0], {12'd0, s1_op_a_q[15:0], 4'd0},
                                                       32'h0000_FFFF,
                                                       s1_is_cs_q ? 8'hFB : 8'hF3, 1'b0);
                        end
                    end

                    SEGLD_HIDDEN_WR: begin
                        seg_wr_en  = 1'b1;
                        seg_wr_idx = s1_eff_seg_q;
                        seg_wr_val = s1_cur_seg_q;
                        if (s1_u_imm4_q[0]) begin
                            seg_wr_val.sel = s1_op_a_q[15:0];
                        end else begin
                            seg_wr_val.base   = s1_op_a_q;
                            seg_wr_val.limit  = s1_op_b_q;
                            seg_wr_val.ar     = tmp_t2[7:0];
                            seg_wr_val.d_b    = tmp_t2[8];
                            seg_wr_val.g      = tmp_t2[9];
                            seg_wr_val.usable = tmp_t2[10];
                        end
                    end

                    SEGLD_TSS_CHK: begin
                        seg_desc_t new_tr;
                        new_tr       = parsed_desc;
                        new_tr.ar[1] = 1'b1;
                        if (s1_u_imm4_q[0] == 1'b0) begin
                            logic expect_busy;
                            expect_busy = (tmp_t5[1:0] == 2'd2);
                            if (s_bit || !(expect_busy ? (dtype == 4'd3 || dtype == 4'd11) :
                                                         (dtype == 4'd1 || dtype == 4'd9))) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_TS;
                                fault_err   = err_sel;
                            end else if (!present) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_NP;
                                fault_err   = err_sel;
                            end else if (new_tr.limit < 32'd103) begin
                                fault_valid = 1'b1;
                                fault_vec   = EXC_TS;
                                fault_err   = err_sel;
                            end else begin
                                res = new_tr.base;
                            end
                        end else begin
                            seg_wr_en      = 1'b1;
                            seg_wr_idx     = SEG_TR;
                            seg_wr_val     = new_tr;
                            tss_install_en = 1'b1;
                        end
                    end

                    SEGLD_IO_CHK: begin
                        if (!pe || (!vm && cpl <= iopl)) begin
                            uzf = 1'b1;
                        end else if (!segs[SEG_TR].usable || segs[SEG_TR].limit < 32'd103) begin
                            fault_valid = 1'b1;
                        end else begin
                            uzf = 1'b0;
                            res = s1_lin_sum_q;
                        end
                    end

                    SEGLD_IOBP_CHK: begin
                        if (s1_u_imm4_q[0] == 1'b0) begin
                            if (s1_lim_gt_q) fault_valid = 1'b1;
                            else             res         = s1_lin_sum_q;
                        end else begin
                            logic [3:0]  mask4;
                            logic [15:0] shifted;
                            mask4   = (sz == OSZ_8) ? 4'b0001 : (sz == OSZ_16) ? 4'b0011 : 4'b1111;
                            shifted = s1_op_a_q[15:0] >> port_addr[2:0];
                            if ((shifted[3:0] & mask4) != 4'b0000) fault_valid = 1'b1;
                        end
                    end

                    SEGLD_VME_CHK: begin
                        if (s1_u_imm4_q[0] == 1'b0) begin
                            if ({16'd0, s1_op_a_q[15:0]} < 32'd32 || s1_lim_gt_q) fault_valid = 1'b1;
                            else                                                  res         = s1_lin_sum_q;
                        end else begin
                            logic [7:0] vme_sh;
                            vme_sh = s1_op_a_q[7:0] >> s1_op_b_q[2:0];
                            if (!vme_sh[0])       uzf         = 1'b1;
                            else if (iopl < 2'd3) fault_valid = 1'b1;
                            else                  uzf         = 1'b0;
                        end
                    end

                    default: ;
                endcase
            end

            ALU_DESC_CHK: begin
                case (s1_u_imm4_q)
                    4'd0: begin // BOUND
                        if (DOS_ULTIMATE ? bnd_fail_s2_c : s1_bound_fail_q) begin
                            fault_valid   = 1'b1;
                            fault_vec     = EXC_BR;
                            fault_has_err = 1'b0;
                        end
                    end

                    4'd1: begin // Non-faulting descriptor addr for LAR/LSL/VERR/VERW
                        if (!pm) begin
                            fault_valid   = 1'b1;
                            fault_vec     = EXC_UD;
                            fault_has_err = 1'b0;
                        end else if (s1_op_a_q[15:2] == 14'd0 || (s1_op_a_q[2] && !segs[SEG_LDTR].usable) || s1_lim_gt_q) begin
                            uzf = 1'b1;
                        end else begin
                            uzf = 1'b0;
                            res = s1_lin_sum_q;
                        end
                    end

                    4'd2: begin // LAR / LSL / VERR / VERW
                        logic ok;
                        logic [19:0] lim20;
                        ok    = 1'b0;
                        lim20 = {d_hi[19:16], d_lo[15:0]};
                        if (s1_op_lar_q) begin
                            ok = (s_bit && dtype[3] && dtype[2]) || ((dpl >= cpl) && (dpl >= rpl));
                            if (!s_bit && (dtype == 4'd0 || dtype == 4'd6 || dtype == 4'd7 ||
                                           dtype == 4'd8 || dtype == 4'd10 || dtype == 4'd13 ||
                                           dtype == 4'd14 || dtype == 4'd15)) ok = 1'b0;
                            res = d_hi & 32'h00FF_FF00;
                            uzf = ok;
                        end else if (s1_op_lsl_q) begin
                            ok = (s_bit && dtype[3] && dtype[2]) || ((dpl >= cpl) && (dpl >= rpl));
                            if (!s_bit && !(dtype == 4'd1 || dtype == 4'd2 || dtype == 4'd3 ||
                                            dtype == 4'd9 || dtype == 4'd11)) ok = 1'b0;
                            res = d_hi[23] ? {lim20, 12'hFFF} : {12'd0, lim20};
                            uzf = ok;
                        end else if (s1_is_verr_q) begin
                            ok  = s_bit && (!dtype[3] || dtype[1]) &&
                                  ((dtype[3] && dtype[2]) || ((dpl >= cpl) && (dpl >= rpl)));
                            uzf = 1'b0;
                        end else begin
                            ok  = s_bit && !dtype[3] && dtype[1] && (dpl >= cpl) && (dpl >= rpl);
                            uzf = 1'b0;
                        end
                        fl_new[FL_ZF] = ok;
                        flags_wr_en   = 1'b1;
                        flags_wr_val  = fl_new;
                    end

                    4'd3: begin
                        fl_new[FL_ZF] = 1'b0;
                        flags_wr_en   = 1'b1;
                        flags_wr_val  = fl_new;
                    end

                    4'd4: begin // ARPL
                        if (!pm) begin
                            fault_valid   = 1'b1;
                            fault_vec     = EXC_UD;
                            fault_has_err = 1'b0;
                        end else if (s1_op_a_q[1:0] < s1_op_b_q[1:0]) begin
                            res           = {s1_op_a_q[31:2], s1_op_b_q[1:0]};
                            fl_new[FL_ZF] = 1'b1;
                            flags_wr_en   = 1'b1;
                            flags_wr_val  = fl_new;
                        end else begin
                            res           = s1_op_a_q;
                            fl_new[FL_ZF] = 1'b0;
                            flags_wr_en   = 1'b1;
                            flags_wr_val  = fl_new;
                        end
                    end

                    4'd5: begin // Software INT setup
                        if (s1_op_into_q && !eflags[FL_OF]) begin
                            uzf = 1'b1;
                        end else begin
                            sw_int_setup_en = 1'b1;
                            sw_int_vec      = s1_sw_vec_q;
                            res             = {24'd0, s1_sw_vec_q};
                            uzf             = 1'b0;
                        end
                    end

                    4'd6: begin // V86 INT n / INT3 / INTO check
                        if (vm && s1_op_intn_q) begin
                            if (vme) begin
                                if (s1_tr_vme_bad_q) begin
                                    fault_valid = 1'b1;
                                end else begin
                                    uzf = 1'b1;
                                    res = s1_lin_sum_q;
                                end
                            end else if (iopl < 2'd3) begin
                                fault_valid = 1'b1;
                            end else begin
                                uzf = 1'b0;
                            end
                        end else if (vm && (iopl < 2'd3)) begin
                            fault_valid = 1'b1;
                        end else begin
                            uzf = 1'b0;
                        end
                    end

                    4'd7: begin // IDT descriptor address + limit check
                        if (s1_lim_gt_q) begin
                            fault_valid = 1'b1;
                            fault_err   = {5'd0, s1_op_a_q[7:0], 2'b01, !exc_is_sw_q};
                        end else begin
                            res = s1_lin_sum_q;
                        end
                    end

                    4'd8: begin uzf = eflags[FL_NT]; res = segs[SEG_TR].base; end
                    4'd9: begin uzf = (cpl == 2'd0) && s1_op32_q && s1_op_a_q[FL_VM]; end
                    4'd10: begin res = (s1_op_b_q[1:0] == 2'd2) ? (eflags & ~(32'd1 << FL_NT)) : eflags; end
                    4'd11: begin
                        fl_new = (s1_op_a_q & 32'h003F_7FD5) | 32'h0000_0002;
                        if (s1_op_b_q[1:0] == 2'd1) fl_new[FL_NT] = 1'b1;
                        uzf          = fl_new[FL_VM];
                        flags_wr_en  = 1'b1;
                        flags_wr_val = fl_new;
                        if (fl_new[FL_VM]) begin
                            cpl_wr_en  = 1'b1;
                            cpl_wr_val = 2'd3;
                        end
                    end
                    default: ;
                endcase
            end

            default: ;
        endcase
    end

endmodule
