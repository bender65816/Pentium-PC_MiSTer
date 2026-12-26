// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Track P1B: 80-bit Extended-Precision x87 FPU (0-cycle FXCH, non-blocking
// radix-4 FDIV/FSQRT, M10K-microcoded transcendentals, BCD, FSAVE/FRSTOR) and
// 64-bit P55C MMX SIMD coprocessor (all 57 opcodes + EMMS).
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192)
//            and Intel Architecture MMX Technology Programmer's Manual (243007).

module p55c_fpu_mmx
    import p55c_fpu_mmx_pkg::*, fpu_00_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic     clk_cpu,
    input  logic     rst,
    input  fpu_cmd_t cmd,
    output fpu_rsp_t rsp
);

    // Architectural x87 Control, Status, and Environment Registers
    logic [15:0] fcw_q;
    logic [6:0]  fsw_exc_q;     // {SF, PE, UE, OE, ZE, DE, IE}
    logic [3:0]  fsw_cc_q;      // {C3, C2, C1, C0}
    logic [31:0] fip_q, fdp_q;
    logic [15:0] fcs_q, fds_q;
    logic [10:0] fop_q;
    logic        fsave_pend_q, fstenv_pend_q;
    logic        env_rd_saw_end_q, env_rd_saw_env_q;

    // Regfile interface (deferred FTW tag classification + dedicated env read ports)
    logic [2:0]  rf_rd_a_phys, rf_rd_b_phys, rf_env_a_phys, rf_env_b_phys;
    logic [79:0] rf_rd_a_data, rf_rd_b_data, rf_env_a_data;
    logic [15:0] rf_env_b_lo16;
    logic        rf_rd_a_empty, rf_rd_b_empty;
    logic [7:0]  st_empty;
    logic        rf_data_we, rf_empty_we, rf_wr_indef, rf_wr_keep_tag, rf_a_qbit;
    logic [2:0]  rf_data_phys, rf_empty_phys;
    logic [1:0]  rf_wsel;
    logic        rf_a_wsgn;
    logic [79:0] rf_wr_data;
    logic        rf_fxch_en;
    logic [2:0]  rf_fxch_a, rf_fxch_b, rf_fxch_st_b;
    logic        rf_mmx_touch, rf_emms;
    logic        rf_top_we;
    logic [2:0]  rf_top_wdata;
    logic        rf_ftw_we, rf_rename_rst;
    logic [15:0] rf_ftw_wdata;
    logic        rf_fninit;
    logic [2:0]  top_q;
    logic [15:0] ftw_arch;
    logic [2:0]  rename_tbl  [0:7];
    logic [2:0]  st_phys_tbl [0:7];

    wire         fsw_es   = |(fsw_exc_q[5:0] & ~fcw_q[5:0]);
    wire  [15:0] fsw_arch = {fsw_es, fsw_cc_q[3], top_q, fsw_cc_q[2:0], fsw_es, fsw_exc_q};

    fp_class_e    rf_rd_a_cls;
    logic         rf_rd_a_ge_16447;

    fpu_regfile #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_regfile (
        .clk_cpu       (clk_cpu),
        .rst           (rst),
        .fninit_we     (rf_fninit),
        .rd_a_phys     (rf_rd_a_phys),
        .rd_b_phys     (rf_rd_b_phys),
        .rd_a_data     (rf_rd_a_data),
        .rd_b_data     (rf_rd_b_data),
        .rd_a_cls      (rf_rd_a_cls),
        .rd_a_ge_16447 (rf_rd_a_ge_16447),
        .rd_a_empty    (rf_rd_a_empty),
        .rd_b_empty    (rf_rd_b_empty),
        .st_empty      (st_empty),
        .env_rd_a_phys (rf_env_a_phys),
        .env_rd_b_phys (rf_env_b_phys),
        .env_rd_a_data (rf_env_a_data),
        .env_rd_b_lo16 (rf_env_b_lo16),
        .data_we       (rf_data_we),
        .data_phys    (rf_data_phys),
        .wr_data      (rf_wr_data),
        .wr_indef     (rf_wr_indef),
        .wr_keep_tag  (rf_wr_keep_tag),
        .empty_we     (rf_empty_we),
        .empty_phys   (rf_empty_phys),
        .fxch_en      (rf_fxch_en),
        .fxch_arch_a  (rf_fxch_a),
        .fxch_arch_b  (rf_fxch_b),
        .fxch_st_b    (rf_fxch_st_b),
        .mmx_touch_en (rf_mmx_touch),
        .emms_en      (rf_emms),
        .top_we       (rf_top_we),
        .top_wdata    (rf_top_wdata),
        .ftw_we       (rf_ftw_we),
        .ftw_wdata    (rf_ftw_wdata),
        .rename_reset (rf_rename_rst),
        .top_q        (top_q),
        .ftw_arch     (ftw_arch),
        .rename_tbl   (rename_tbl),
        .st_phys_tbl  (st_phys_tbl)
    );

    typedef enum logic [3:0] {
        M_IDLE       = 4'd0,
        M_DEC        = 4'd1,
        M_NORM       = 4'd2,
        M_EXEC       = 4'd3,
        M_WAIT_RND   = 4'd4,
        M_WAIT_TRANS = 4'd5,
        M_PUSH2      = 4'd6,
        M_MMX_EXEC   = 4'd7,
        M_MMX_MUL    = 4'd8,
        M_WAIT_RINT  = 4'd9,
        M_FSCALE_GO  = 4'd10,
        M_PREP       = 4'd11
    } mstate_e;

    (* syn_encoding = "one-hot" *) mstate_e mst_q;

    typedef enum logic [3:0] {
        N_MEM_B  = 4'd0,
        N_FMUL_A = 4'd1,
        N_FMUL_B = 4'd2,
        N_FST_A  = 4'd3,
        N_FSC_A  = 4'd4,
        N_FXT_A  = 4'd5,
        N_FXT_E  = 4'd6,
        N_FRND   = 4'd7,
        N_TMUL_A = 4'd8,
        N_TMUL_B = 4'd9,
        N_TPLO   = 4'd10
    } nret_e;

    nret_e              nret_q;
    (* maxfan = 16 *) logic signed [17:0] norm_e_q;
    (* maxfan = 16 *) logic norm_tplo_le1_q, norm_tplo_gt16_q;
    logic [5:0]         norm_cnt_q;

    typedef enum logic [5:0] {
        XOP_INVALID = 6'd0,    XOP_NOP = 6'd1,        XOP_FADD = 6'd2,
        XOP_FSUB = 6'd3,       XOP_FSUBR = 6'd4,      XOP_FMUL = 6'd5,
        XOP_FDIV = 6'd6,       XOP_FDIVR = 6'd7,      XOP_FCOM = 6'd8,
        XOP_FUCOM = 6'd9,      XOP_FTST = 6'd10,      XOP_FXAM = 6'd11,
        XOP_FCHS = 6'd12,      XOP_FABS = 6'd13,      XOP_FLD = 6'd14,
        XOP_FST = 6'd15,       XOP_FXCH = 6'd16,      XOP_FFREE = 6'd17,
        XOP_FDECSTP = 6'd18,   XOP_FINCSTP = 6'd19,   XOP_FLD_CONST = 6'd20,
        XOP_FLDCW = 6'd21,     XOP_FNSTCW = 6'd22,    XOP_FNSTSW_M = 6'd23,
        XOP_FNSTSW_AX = 6'd24, XOP_FNCLEX = 6'd25,    XOP_FNINIT = 6'd26,
        XOP_FNSTENV = 6'd27,   XOP_FLDENV = 6'd28,    XOP_FNSAVE = 6'd29,
        XOP_FRSTOR = 6'd30,    XOP_FILD = 6'd31,      XOP_FIST = 6'd32,
        XOP_FSQRT = 6'd33,     XOP_FRNDINT = 6'd34,   XOP_FSCALE = 6'd35,
        XOP_FXTRACT = 6'd36,   XOP_TRANS = 6'd37
    } x87_op_e;

    typedef enum logic [2:0] {
        SRC_REG = 3'd0,    SRC_M32FP = 3'd1,  SRC_M64FP = 3'd2,  SRC_M80FP = 3'd3,
        SRC_M16INT = 3'd4, SRC_M32INT = 3'd5, SRC_M64INT = 3'd6, SRC_M80BCD = 3'd7
    } x87_src_e;

    // Registered M_DEC command & pre-decoded regfile addresses (0 decode LUTs before MLAB read)
    (* maxfan = 20 *) logic m_is_mmx_q;
    logic               m_has_mem_q, m_mem_conv_q, m_mem_fp_q, m_dec_ffree_q, m_dec_emms_q, m_mmx_is_6e_q;
    logic [1:0]         m_st_cwsw_q, m_mem_int_sz_q;
    logic [2:0]         m_esc_op_q, m_rd_a_phys_q, m_rd_b_phys_q, m_rd_b_arch_q, m_rd_b_st_q, div_active_phys_q;
    logic [7:0]         m_modrm_q, m_mmx_op_q, m_imm8_q;
    fpu_mem_sz_e        m_mem_sz_q;
    logic               pend_ptr_we_q;
    logic [31:0]        pend_fip_q, pend_fdp_q;
    logic [15:0]        pend_fcs_q, pend_fds_q;
    logic [10:0]        pend_fop_q;

    (* maxfan = 20 *) x87_op_e m_xop_q;
    (* maxfan = 16 *) logic m_is_rev_q, m_is_fscale_q, m_is_fst_q, m_is_fmul_q;
    x87_src_e           m_src_q;
    logic [3:0]         m_trans_op_q;
    logic [2:0]         m_dst_phys_q, m_st0_phys_q, m_sti_phys_q, m_const_q;
    logic [1:0]         m_pop_cnt_q, m_fmt_q, m_fsc_spec_q;
    logic               m_st0_empty_q, m_is_push_q, m_is_mem_q, m_pop_on_done_q;
    logic               m_de_q, m_mem_de_q;
    (* maxfan = 20 *) logic m_stk_fault_q;
    logic               m_stk_ovf_q, m_stk_a_emp_q, m_stk_b_emp_q;
    logic               m_fsc_ie_q, m_fsc_sgn_q, m_fld_snan_q;
    logic [79:0]        m_op_a_q, m_op_b_q;
    logic signed [17:0] m_ea_q, m_fsc_exp_q;
    logic               m_rint_sgn_q, m_rint_ovf_q, m_rint_big_q, fast_div_rd_q;
    (* maxfan = 20 *) fp_class_e cls_a_q;
    fp_class_e          cls_b_q;
    logic               mag_b_gt_a_q, mag_a_eq_b_q, a_is_one_mag_q, a_ge_16447_q;
    logic [63:0]        tplo_tail_q;
    logic signed [17:0] tplo_e_q;
    logic               tplo_z_q;

    // MMX ALU driven purely from registered m_*_q
    logic        mmx_req, mmx_dec_latch, mmx_dec_emms;
    logic        mmx_ex_mul_q, mmx_ex_wr_mm_q, mmx_ex_wr_mem_q, mmx_ex_wr_gpr_q, mmx_ex_sz64_q;
    logic        mmx_mul_valid_q;
    logic [63:0] mmx_res;

    assign mmx_dec_latch = (mst_q == M_DEC) && m_is_mmx_q && !mmx_dec_emms;

    mmx_alu #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_mmx (
        .clk_cpu     (clk_cpu),
        .rst         (rst),
        .dec_latch   (mmx_dec_latch),
        .req_valid   (mmx_req),
        .mmx_op      (m_mmx_op_q),
        .modrm       (m_modrm_q),
        .has_mem     (m_has_mem_q),
        .dst_val     (m_op_a_q[63:0]),
        .src_val     (m_op_b_q[63:0]),
        .imm8        (m_imm8_q),
        .dec_is_emms (mmx_dec_emms),
        .ex_is_mul_q (mmx_ex_mul_q),
        .ex_wr_mm_q  (mmx_ex_wr_mm_q),
        .ex_wr_mem_q (mmx_ex_wr_mem_q),
        .ex_wr_gpr_q (mmx_ex_wr_gpr_q),
        .ex_sz_64_q  (mmx_ex_sz64_q),
        .mul_valid_q (mmx_mul_valid_q),
        .out_res     (mmx_res)
    );

    // Shared FP Units: Add/Sub, 5-DSP 3-Cycle Mul64, Radix-4 DivSqrt, 3-Stage Round
    logic         add_req_mux, add_is_sub_mux;
    logic [79:0]  add_a_mux, add_b_mux;
    logic [1:0]   add_rc_mux;
    logic         add_out_valid;
    fp_preround_t add_out_pre;

    fpu_addsub #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_addsub (
        .clk_cpu   (clk_cpu),
        .rst       (rst),
        .flush     (cmd.flush),
        .req_valid (add_req_mux),
        .op_a      (add_a_mux),
        .op_b      (add_b_mux),
        .is_sub    (add_is_sub_mux),
        .rc        (add_rc_mux),
        .out_valid (add_out_valid),
        .out_pre   (add_out_pre)
    );

    logic         mul_req_mux;
    logic         mul_out_valid;
    logic [127:0] mul_prod_out;
    logic [63:0]  mul_norm_sig;
    logic         mul_norm_g, mul_norm_r, mul_norm_s, mul_norm_exp_inc;

    fpu_mul64 #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_mul64 (
        .clk_cpu      (clk_cpu),
        .rst          (rst),
        .flush        (cmd.flush),
        .req_valid    (mul_req_mux),
        .a_in         (m_op_a_q[63:0]),
        .b_in         (m_op_b_q[63:0]),
        .out_valid    (mul_out_valid),
        .prod_out     (mul_prod_out),
        .norm_sig     (mul_norm_sig),
        .norm_g       (mul_norm_g),
        .norm_r       (mul_norm_r),
        .norm_s       (mul_norm_s),
        .norm_exp_inc (mul_norm_exp_inc)
    );

    logic         div_req_mux, div_is_sqrt_mux, div_do_pop_mux, div_is_int_mux;
    logic [79:0]  div_a_mux, div_b_mux;
    logic [1:0]   div_pc_mux, div_rc_mux;
    logic [2:0]   div_dst_phys_mux;
    logic         div_busy, div_done_valid, div_done_ack;
    fp_preround_t div_res_pre;
    logic [1:0]   div_res_pc, div_res_rc;
    logic [2:0]   div_res_dst_phys;
    logic         div_res_do_pop, div_res_is_int;

    fpu_divsqrt #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_divsqrt (
        .clk_cpu         (clk_cpu),
        .rst             (rst),
        .flush           (cmd.flush),
        .req_valid       (div_req_mux),
        .req_defer_ops   (DOS_ULTIMATE && (mst_q == M_IDLE)),
        .req_is_sqrt     (div_is_sqrt_mux),
        .op_a            (div_a_mux),
        .op_b            (div_b_mux),
        .pc              (div_pc_mux),
        .rc              (div_rc_mux),
        .dst_phys        (div_dst_phys_mux),
        .do_pop          (div_do_pop_mux),
        .is_internal     (div_is_int_mux),
        .busy            (div_busy),
        .done_valid      (div_done_valid),
        .done_ack        (div_done_ack),
        .res_pre         (div_res_pre),
        .res_pc          (div_res_pc),
        .res_rc          (div_res_rc),
        .res_dst_phys    (div_res_dst_phys),
        .res_do_pop      (div_res_do_pop),
        .res_is_internal (div_res_is_int)
    );

    logic         rnd_req_valid;
    fp_preround_t rnd_in, mul_out_pre, exec_pre;
    (* maxfan = 16 *) logic [1:0] rnd_src_sel;
    logic [1:0]   rnd_pc, rnd_rc, rnd_fmt;
    logic         rnd_om_mask, rnd_um_mask;
    logic         rnd_out_valid;
    logic [79:0]  rnd_fp80;
    logic [63:0]  rnd_fp64;
    logic [31:0]  rnd_fp32;
    fp_exc_t      rnd_exc;
    logic         rnd_c1, rnd_rint_ovf;

    logic signed [17:0] exec_sh_exp_c;

    fpu_round #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_round (
        .clk_cpu      (clk_cpu),
        .rst          (rst),
        .flush        (cmd.flush),
        .req_valid    (rnd_req_valid),
        .in           (rnd_in),
        .in_src_sel   (rnd_src_sel),
        .in_exp_add       (add_out_pre.exp),
        .in_exp_mul       (mul_out_pre.exp),
        .in_exp_div       (div_res_pre.exp),
        .in_exp_exec      (DOS_ULTIMATE ? exec_sh_exp_c : exec_pre.exp),
        .in_exp_exec_alt  (m_ea_q),
        .in_exec_use_alt  ((mst_q != M_FSCALE_GO) && m_de_q && m_is_fst_q),
        .pc           (rnd_pc),
        .rc           (rnd_rc),
        .fmt_mode     (rnd_fmt),
        .om_mask      (rnd_om_mask),
        .um_mask      (rnd_um_mask),
        .out_valid    (rnd_out_valid),
        .res_fp80     (rnd_fp80),
        .res_fp64     (rnd_fp64),
        .res_fp32     (rnd_fp32),
        .exc_out      (rnd_exc),
        .c1_out       (rnd_c1),
        .rint_ovf_out (rnd_rint_ovf)
    );

    logic [7:0]  trom_addr, t_rom_addr, fld_rom_addr;
    logic [79:0] trom_data;
    assign trom_addr = (mst_q == M_WAIT_TRANS) ? t_rom_addr : fld_rom_addr;
    fpu_trans_rom u_trans_rom (.clk_cpu(clk_cpu), .addr(trom_addr), .q(trom_data));

    // Shared 79-bit magnitude subtractor + classifier + NaN propagator on m_op_a_q / m_op_b_q
    fp_class_e   cls_a, cls_b;
    logic        nan_ab_ie, pick_nan_b, trans_any_nan, trans_is_bin;
    logic [79:0] nan_ab_val;
    logic        tmul_pend_q, tp_done_q;
    logic        t_add_req, t_add_sub, t_mul_req, t_mul_raw, t_want_tplo, t_div_req;
    logic        t_opa_nan, t_opa_hdr_we, t_opa_sig_we, t_opb_hdr_we, t_opb_sig_we;
    logic [79:0] t_wdata;
    logic        trans_req, trans_busy, trans_done, trans_has_res1, trans_no_write, trans_cc_we;
    logic [3:0]  trans_op, trans_cc_val;
    fp_exc_t     trans_exc;
    logic        t_add_done, t_raw_mul_done, t_mul_hi_done, t_div_done;
    logic [79:0] fld_const_adj;

    wire [79:0] mag_diff      = {1'b0, m_op_a_q[78:0]} - {1'b0, m_op_b_q[78:0]};
    wire        mag_b_gt_a    = mag_b_gt_a_q;
    wire        mag_a_eq_b    = mag_a_eq_b_q;
    wire        any_nan_a     = (cls_a == CLS_QNAN) || (cls_a == CLS_SNAN) || (cls_a == CLS_UNSUP);
    wire        any_nan_b     = (cls_b == CLS_QNAN) || (cls_b == CLS_SNAN) || (cls_b == CLS_UNSUP);
    wire        unary_nan_sel = ((mst_q == M_WAIT_TRANS) && !trans_is_bin && !t_mul_req && !tmul_pend_q) ||
                                ((mst_q == M_EXEC) && (m_xop_q == XOP_FXTRACT)) ||
                                (mst_q == M_WAIT_RINT);
    assign      trans_any_nan = any_nan_a || (trans_is_bin && any_nan_b);
    wire        fmul_has_den  = ((cls_a == CLS_DENORM) && (cls_b == CLS_NORMAL || cls_b == CLS_DENORM)) ||
                                ((cls_b == CLS_DENORM) && (cls_a == CLS_NORMAL || cls_a == CLS_DENORM));

    always_comb begin
        logic a_is_nan, b_is_nan;
        cls_a      = cls_a_q;
        cls_b      = cls_b_q;
        a_is_nan   = (cls_a == CLS_QNAN) || (cls_a == CLS_SNAN);
        b_is_nan   = !unary_nan_sel && ((cls_b == CLS_QNAN) || (cls_b == CLS_SNAN));
        nan_ab_ie  = (cls_a == CLS_SNAN) || (cls_a == CLS_UNSUP) ||
                     (!unary_nan_sel && ((cls_b == CLS_SNAN) || (cls_b == CLS_UNSUP)));
        pick_nan_b = (!a_is_nan) || (b_is_nan && mag_b_gt_a);
        if ((cls_a == CLS_UNSUP) || (!unary_nan_sel && (cls_b == CLS_UNSUP)))
            nan_ab_val = FP80_QNAN_IND;
        else if (pick_nan_b)
            nan_ab_val = {m_op_b_q[79:63], 1'b1, m_op_b_q[61:0]};
        else
            nan_ab_val = {m_op_a_q[79:63], 1'b1, m_op_a_q[61:0]};
    end

    fpu_trans #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_trans (
        .clk_cpu         (clk_cpu),
        .rst             (rst),
        .flush           (cmd.flush),
        .req_valid       (trans_req),
        .req_op          (trans_op),
        .opa             (m_op_a_q),
        .opb             (m_op_b_q),
        .rc              (fcw_q[11:10]),
        .in_cls_a        (cls_a),
        .in_cls_b        (cls_b),
        .in_any_nan      (trans_any_nan),
        .in_nan_ie       (nan_ab_ie),
        .in_b_gt_a       (mag_b_gt_a),
        .in_a_is_one_mag (a_is_one_mag_q),
        .is_bin_op       (trans_is_bin),
        .t_opa_nan       (t_opa_nan),
        .t_opa_hdr_we    (t_opa_hdr_we),
        .t_opa_sig_we    (t_opa_sig_we),
        .t_opb_hdr_we    (t_opb_hdr_we),
        .t_opb_sig_we    (t_opb_sig_we),
        .t_wdata         (t_wdata),
        .busy            (trans_busy),
        .done_valid      (trans_done),
        .has_res1        (trans_has_res1),
        .no_write        (trans_no_write),
        .cc_we           (trans_cc_we),
        .cc_val          (trans_cc_val),
        .exc_out         (trans_exc),
        .rom_addr        (t_rom_addr),
        .rom_data        (trom_data),
        .add_req         (t_add_req),
        .add_sub         (t_add_sub),
        .mul_req         (t_mul_req),
        .mul_raw         (t_mul_raw),
        .want_tplo       (t_want_tplo),
        .div_req         (t_div_req),
        .add_done        (t_add_done),
        .raw_mul_done    (t_raw_mul_done),
        .mul_hi_done     (t_mul_hi_done),
        .tp_lo_done      (tp_done_q),
        .div_done        (t_div_done),
        .rnd_fp80        (rnd_fp80),
        .mul_lo_exp      (norm_e_q[14:0]),
        .mul_raw_res     (mul_prod_out)
    );

    // Synchronous reset-free M10K x87 instruction decode ROM (1024 x 22 = 3 M10Ks)
    (* romstyle = "M10K" *) logic [21:0] x87_dec_rom [0:1023];
    logic [21:0] x87_dec_rom_q;
    wire  [9:0]  x87_dec_addr_c = {cmd.has_mem, cmd.esc_op,
                                   cmd.has_mem ? {3'b000, cmd.modrm[5:3]} : cmd.modrm[5:0]};

    initial begin
        x87_dec_rom[0]=22'h020180; x87_dec_rom[1]=22'h020180; x87_dec_rom[2]=22'h020180; x87_dec_rom[3]=22'h020180; x87_dec_rom[4]=22'h020180; x87_dec_rom[5]=22'h020180; x87_dec_rom[6]=22'h020180; x87_dec_rom[7]=22'h020180;
        x87_dec_rom[8]=22'h050180; x87_dec_rom[9]=22'h050180; x87_dec_rom[10]=22'h050180; x87_dec_rom[11]=22'h050180; x87_dec_rom[12]=22'h050180; x87_dec_rom[13]=22'h050180; x87_dec_rom[14]=22'h050180; x87_dec_rom[15]=22'h050180;
        x87_dec_rom[16]=22'h080180; x87_dec_rom[17]=22'h080180; x87_dec_rom[18]=22'h080180; x87_dec_rom[19]=22'h080180; x87_dec_rom[20]=22'h080180; x87_dec_rom[21]=22'h080180; x87_dec_rom[22]=22'h080180; x87_dec_rom[23]=22'h080180;
        x87_dec_rom[24]=22'h080580; x87_dec_rom[25]=22'h080580; x87_dec_rom[26]=22'h080580; x87_dec_rom[27]=22'h080580; x87_dec_rom[28]=22'h080580; x87_dec_rom[29]=22'h080580; x87_dec_rom[30]=22'h080580; x87_dec_rom[31]=22'h080580;
        x87_dec_rom[32]=22'h030180; x87_dec_rom[33]=22'h030180; x87_dec_rom[34]=22'h030180; x87_dec_rom[35]=22'h030180; x87_dec_rom[36]=22'h030180; x87_dec_rom[37]=22'h030180; x87_dec_rom[38]=22'h030180; x87_dec_rom[39]=22'h030180;
        x87_dec_rom[40]=22'h040180; x87_dec_rom[41]=22'h040180; x87_dec_rom[42]=22'h040180; x87_dec_rom[43]=22'h040180; x87_dec_rom[44]=22'h040180; x87_dec_rom[45]=22'h040180; x87_dec_rom[46]=22'h040180; x87_dec_rom[47]=22'h040180;
        x87_dec_rom[48]=22'h060180; x87_dec_rom[49]=22'h060180; x87_dec_rom[50]=22'h060180; x87_dec_rom[51]=22'h060180; x87_dec_rom[52]=22'h060180; x87_dec_rom[53]=22'h060180; x87_dec_rom[54]=22'h060180; x87_dec_rom[55]=22'h060180;
        x87_dec_rom[56]=22'h070180; x87_dec_rom[57]=22'h070180; x87_dec_rom[58]=22'h070180; x87_dec_rom[59]=22'h070180; x87_dec_rom[60]=22'h070180; x87_dec_rom[61]=22'h070180; x87_dec_rom[62]=22'h070180; x87_dec_rom[63]=22'h070180;
        x87_dec_rom[64]=22'h0E0280; x87_dec_rom[65]=22'h0E0280; x87_dec_rom[66]=22'h0E0280; x87_dec_rom[67]=22'h0E0280; x87_dec_rom[68]=22'h0E0280; x87_dec_rom[69]=22'h0E0280; x87_dec_rom[70]=22'h0E0280; x87_dec_rom[71]=22'h0E0280;
        x87_dec_rom[72]=22'h100180; x87_dec_rom[73]=22'h100180; x87_dec_rom[74]=22'h100180; x87_dec_rom[75]=22'h100180; x87_dec_rom[76]=22'h100180; x87_dec_rom[77]=22'h100180; x87_dec_rom[78]=22'h100180; x87_dec_rom[79]=22'h100180;
        x87_dec_rom[80]=22'h010000; x87_dec_rom[81]=22'h000000; x87_dec_rom[82]=22'h000000; x87_dec_rom[83]=22'h000000; x87_dec_rom[84]=22'h000000; x87_dec_rom[85]=22'h000000; x87_dec_rom[86]=22'h000000; x87_dec_rom[87]=22'h000000;
        x87_dec_rom[88]=22'h0F1500; x87_dec_rom[89]=22'h0F1500; x87_dec_rom[90]=22'h0F1500; x87_dec_rom[91]=22'h0F1500; x87_dec_rom[92]=22'h0F1500; x87_dec_rom[93]=22'h0F1500; x87_dec_rom[94]=22'h0F1500; x87_dec_rom[95]=22'h0F1500;
        x87_dec_rom[96]=22'h0C0100; x87_dec_rom[97]=22'h0D0100; x87_dec_rom[98]=22'h000000; x87_dec_rom[99]=22'h000000; x87_dec_rom[100]=22'h0A0100; x87_dec_rom[101]=22'h0B0000; x87_dec_rom[102]=22'h000000; x87_dec_rom[103]=22'h000000;
        x87_dec_rom[104]=22'h140200; x87_dec_rom[105]=22'h140201; x87_dec_rom[106]=22'h140202; x87_dec_rom[107]=22'h140203; x87_dec_rom[108]=22'h140204; x87_dec_rom[109]=22'h140205; x87_dec_rom[110]=22'h140206; x87_dec_rom[111]=22'h000000;
        x87_dec_rom[112]=22'h250128; x87_dec_rom[113]=22'h2515B0; x87_dec_rom[114]=22'h250318; x87_dec_rom[115]=22'h2515A0; x87_dec_rom[116]=22'h240300; x87_dec_rom[117]=22'h2501C8; x87_dec_rom[118]=22'h120000; x87_dec_rom[119]=22'h130000;
        x87_dec_rom[120]=22'h2501C0; x87_dec_rom[121]=22'h2515B8; x87_dec_rom[122]=22'h210100; x87_dec_rom[123]=22'h250310; x87_dec_rom[124]=22'h220100; x87_dec_rom[125]=22'h230180; x87_dec_rom[126]=22'h250100; x87_dec_rom[127]=22'h250108;
        x87_dec_rom[128]=22'h000000; x87_dec_rom[129]=22'h000000; x87_dec_rom[130]=22'h000000; x87_dec_rom[131]=22'h000000; x87_dec_rom[132]=22'h000000; x87_dec_rom[133]=22'h000000; x87_dec_rom[134]=22'h000000; x87_dec_rom[135]=22'h000000;
        x87_dec_rom[136]=22'h000000; x87_dec_rom[137]=22'h000000; x87_dec_rom[138]=22'h000000; x87_dec_rom[139]=22'h000000; x87_dec_rom[140]=22'h000000; x87_dec_rom[141]=22'h000000; x87_dec_rom[142]=22'h000000; x87_dec_rom[143]=22'h000000;
        x87_dec_rom[144]=22'h000000; x87_dec_rom[145]=22'h000000; x87_dec_rom[146]=22'h000000; x87_dec_rom[147]=22'h000000; x87_dec_rom[148]=22'h000000; x87_dec_rom[149]=22'h000000; x87_dec_rom[150]=22'h000000; x87_dec_rom[151]=22'h000000;
        x87_dec_rom[152]=22'h000000; x87_dec_rom[153]=22'h000000; x87_dec_rom[154]=22'h000000; x87_dec_rom[155]=22'h000000; x87_dec_rom[156]=22'h000000; x87_dec_rom[157]=22'h000000; x87_dec_rom[158]=22'h000000; x87_dec_rom[159]=22'h000000;
        x87_dec_rom[160]=22'h000000; x87_dec_rom[161]=22'h000000; x87_dec_rom[162]=22'h000000; x87_dec_rom[163]=22'h000000; x87_dec_rom[164]=22'h000000; x87_dec_rom[165]=22'h000000; x87_dec_rom[166]=22'h000000; x87_dec_rom[167]=22'h000000;
        x87_dec_rom[168]=22'h000000; x87_dec_rom[169]=22'h090980; x87_dec_rom[170]=22'h000000; x87_dec_rom[171]=22'h000000; x87_dec_rom[172]=22'h000000; x87_dec_rom[173]=22'h000000; x87_dec_rom[174]=22'h000000; x87_dec_rom[175]=22'h000000;
        x87_dec_rom[176]=22'h000000; x87_dec_rom[177]=22'h000000; x87_dec_rom[178]=22'h000000; x87_dec_rom[179]=22'h000000; x87_dec_rom[180]=22'h000000; x87_dec_rom[181]=22'h000000; x87_dec_rom[182]=22'h000000; x87_dec_rom[183]=22'h000000;
        x87_dec_rom[184]=22'h000000; x87_dec_rom[185]=22'h000000; x87_dec_rom[186]=22'h000000; x87_dec_rom[187]=22'h000000; x87_dec_rom[188]=22'h000000; x87_dec_rom[189]=22'h000000; x87_dec_rom[190]=22'h000000; x87_dec_rom[191]=22'h000000;
        x87_dec_rom[192]=22'h000000; x87_dec_rom[193]=22'h000000; x87_dec_rom[194]=22'h000000; x87_dec_rom[195]=22'h000000; x87_dec_rom[196]=22'h000000; x87_dec_rom[197]=22'h000000; x87_dec_rom[198]=22'h000000; x87_dec_rom[199]=22'h000000;
        x87_dec_rom[200]=22'h000000; x87_dec_rom[201]=22'h000000; x87_dec_rom[202]=22'h000000; x87_dec_rom[203]=22'h000000; x87_dec_rom[204]=22'h000000; x87_dec_rom[205]=22'h000000; x87_dec_rom[206]=22'h000000; x87_dec_rom[207]=22'h000000;
        x87_dec_rom[208]=22'h000000; x87_dec_rom[209]=22'h000000; x87_dec_rom[210]=22'h000000; x87_dec_rom[211]=22'h000000; x87_dec_rom[212]=22'h000000; x87_dec_rom[213]=22'h000000; x87_dec_rom[214]=22'h000000; x87_dec_rom[215]=22'h000000;
        x87_dec_rom[216]=22'h000000; x87_dec_rom[217]=22'h000000; x87_dec_rom[218]=22'h000000; x87_dec_rom[219]=22'h000000; x87_dec_rom[220]=22'h000000; x87_dec_rom[221]=22'h000000; x87_dec_rom[222]=22'h000000; x87_dec_rom[223]=22'h000000;
        x87_dec_rom[224]=22'h010000; x87_dec_rom[225]=22'h010000; x87_dec_rom[226]=22'h190000; x87_dec_rom[227]=22'h1A0000; x87_dec_rom[228]=22'h010000; x87_dec_rom[229]=22'h000000; x87_dec_rom[230]=22'h000000; x87_dec_rom[231]=22'h000000;
        x87_dec_rom[232]=22'h000000; x87_dec_rom[233]=22'h000000; x87_dec_rom[234]=22'h000000; x87_dec_rom[235]=22'h000000; x87_dec_rom[236]=22'h000000; x87_dec_rom[237]=22'h000000; x87_dec_rom[238]=22'h000000; x87_dec_rom[239]=22'h000000;
        x87_dec_rom[240]=22'h000000; x87_dec_rom[241]=22'h000000; x87_dec_rom[242]=22'h000000; x87_dec_rom[243]=22'h000000; x87_dec_rom[244]=22'h000000; x87_dec_rom[245]=22'h000000; x87_dec_rom[246]=22'h000000; x87_dec_rom[247]=22'h000000;
        x87_dec_rom[248]=22'h000000; x87_dec_rom[249]=22'h000000; x87_dec_rom[250]=22'h000000; x87_dec_rom[251]=22'h000000; x87_dec_rom[252]=22'h000000; x87_dec_rom[253]=22'h000000; x87_dec_rom[254]=22'h000000; x87_dec_rom[255]=22'h000000;
        x87_dec_rom[256]=22'h021180; x87_dec_rom[257]=22'h021180; x87_dec_rom[258]=22'h021180; x87_dec_rom[259]=22'h021180; x87_dec_rom[260]=22'h021180; x87_dec_rom[261]=22'h021180; x87_dec_rom[262]=22'h021180; x87_dec_rom[263]=22'h021180;
        x87_dec_rom[264]=22'h051180; x87_dec_rom[265]=22'h051180; x87_dec_rom[266]=22'h051180; x87_dec_rom[267]=22'h051180; x87_dec_rom[268]=22'h051180; x87_dec_rom[269]=22'h051180; x87_dec_rom[270]=22'h051180; x87_dec_rom[271]=22'h051180;
        x87_dec_rom[272]=22'h080180; x87_dec_rom[273]=22'h080180; x87_dec_rom[274]=22'h080180; x87_dec_rom[275]=22'h080180; x87_dec_rom[276]=22'h080180; x87_dec_rom[277]=22'h080180; x87_dec_rom[278]=22'h080180; x87_dec_rom[279]=22'h080180;
        x87_dec_rom[280]=22'h080580; x87_dec_rom[281]=22'h080580; x87_dec_rom[282]=22'h080580; x87_dec_rom[283]=22'h080580; x87_dec_rom[284]=22'h080580; x87_dec_rom[285]=22'h080580; x87_dec_rom[286]=22'h080580; x87_dec_rom[287]=22'h080580;
        x87_dec_rom[288]=22'h031180; x87_dec_rom[289]=22'h031180; x87_dec_rom[290]=22'h031180; x87_dec_rom[291]=22'h031180; x87_dec_rom[292]=22'h031180; x87_dec_rom[293]=22'h031180; x87_dec_rom[294]=22'h031180; x87_dec_rom[295]=22'h031180;
        x87_dec_rom[296]=22'h041180; x87_dec_rom[297]=22'h041180; x87_dec_rom[298]=22'h041180; x87_dec_rom[299]=22'h041180; x87_dec_rom[300]=22'h041180; x87_dec_rom[301]=22'h041180; x87_dec_rom[302]=22'h041180; x87_dec_rom[303]=22'h041180;
        x87_dec_rom[304]=22'h061180; x87_dec_rom[305]=22'h061180; x87_dec_rom[306]=22'h061180; x87_dec_rom[307]=22'h061180; x87_dec_rom[308]=22'h061180; x87_dec_rom[309]=22'h061180; x87_dec_rom[310]=22'h061180; x87_dec_rom[311]=22'h061180;
        x87_dec_rom[312]=22'h071180; x87_dec_rom[313]=22'h071180; x87_dec_rom[314]=22'h071180; x87_dec_rom[315]=22'h071180; x87_dec_rom[316]=22'h071180; x87_dec_rom[317]=22'h071180; x87_dec_rom[318]=22'h071180; x87_dec_rom[319]=22'h071180;
        x87_dec_rom[320]=22'h110000; x87_dec_rom[321]=22'h110000; x87_dec_rom[322]=22'h110000; x87_dec_rom[323]=22'h110000; x87_dec_rom[324]=22'h110000; x87_dec_rom[325]=22'h110000; x87_dec_rom[326]=22'h110000; x87_dec_rom[327]=22'h110000;
        x87_dec_rom[328]=22'h100180; x87_dec_rom[329]=22'h100180; x87_dec_rom[330]=22'h100180; x87_dec_rom[331]=22'h100180; x87_dec_rom[332]=22'h100180; x87_dec_rom[333]=22'h100180; x87_dec_rom[334]=22'h100180; x87_dec_rom[335]=22'h100180;
        x87_dec_rom[336]=22'h0F1100; x87_dec_rom[337]=22'h0F1100; x87_dec_rom[338]=22'h0F1100; x87_dec_rom[339]=22'h0F1100; x87_dec_rom[340]=22'h0F1100; x87_dec_rom[341]=22'h0F1100; x87_dec_rom[342]=22'h0F1100; x87_dec_rom[343]=22'h0F1100;
        x87_dec_rom[344]=22'h0F1500; x87_dec_rom[345]=22'h0F1500; x87_dec_rom[346]=22'h0F1500; x87_dec_rom[347]=22'h0F1500; x87_dec_rom[348]=22'h0F1500; x87_dec_rom[349]=22'h0F1500; x87_dec_rom[350]=22'h0F1500; x87_dec_rom[351]=22'h0F1500;
        x87_dec_rom[352]=22'h090180; x87_dec_rom[353]=22'h090180; x87_dec_rom[354]=22'h090180; x87_dec_rom[355]=22'h090180; x87_dec_rom[356]=22'h090180; x87_dec_rom[357]=22'h090180; x87_dec_rom[358]=22'h090180; x87_dec_rom[359]=22'h090180;
        x87_dec_rom[360]=22'h090580; x87_dec_rom[361]=22'h090580; x87_dec_rom[362]=22'h090580; x87_dec_rom[363]=22'h090580; x87_dec_rom[364]=22'h090580; x87_dec_rom[365]=22'h090580; x87_dec_rom[366]=22'h090580; x87_dec_rom[367]=22'h090580;
        x87_dec_rom[368]=22'h000000; x87_dec_rom[369]=22'h000000; x87_dec_rom[370]=22'h000000; x87_dec_rom[371]=22'h000000; x87_dec_rom[372]=22'h000000; x87_dec_rom[373]=22'h000000; x87_dec_rom[374]=22'h000000; x87_dec_rom[375]=22'h000000;
        x87_dec_rom[376]=22'h000000; x87_dec_rom[377]=22'h000000; x87_dec_rom[378]=22'h000000; x87_dec_rom[379]=22'h000000; x87_dec_rom[380]=22'h000000; x87_dec_rom[381]=22'h000000; x87_dec_rom[382]=22'h000000; x87_dec_rom[383]=22'h000000;
        x87_dec_rom[384]=22'h021580; x87_dec_rom[385]=22'h021580; x87_dec_rom[386]=22'h021580; x87_dec_rom[387]=22'h021580; x87_dec_rom[388]=22'h021580; x87_dec_rom[389]=22'h021580; x87_dec_rom[390]=22'h021580; x87_dec_rom[391]=22'h021580;
        x87_dec_rom[392]=22'h051580; x87_dec_rom[393]=22'h051580; x87_dec_rom[394]=22'h051580; x87_dec_rom[395]=22'h051580; x87_dec_rom[396]=22'h051580; x87_dec_rom[397]=22'h051580; x87_dec_rom[398]=22'h051580; x87_dec_rom[399]=22'h051580;
        x87_dec_rom[400]=22'h080580; x87_dec_rom[401]=22'h080580; x87_dec_rom[402]=22'h080580; x87_dec_rom[403]=22'h080580; x87_dec_rom[404]=22'h080580; x87_dec_rom[405]=22'h080580; x87_dec_rom[406]=22'h080580; x87_dec_rom[407]=22'h080580;
        x87_dec_rom[408]=22'h001580; x87_dec_rom[409]=22'h080980; x87_dec_rom[410]=22'h001580; x87_dec_rom[411]=22'h001580; x87_dec_rom[412]=22'h001580; x87_dec_rom[413]=22'h001580; x87_dec_rom[414]=22'h001580; x87_dec_rom[415]=22'h001580;
        x87_dec_rom[416]=22'h031580; x87_dec_rom[417]=22'h031580; x87_dec_rom[418]=22'h031580; x87_dec_rom[419]=22'h031580; x87_dec_rom[420]=22'h031580; x87_dec_rom[421]=22'h031580; x87_dec_rom[422]=22'h031580; x87_dec_rom[423]=22'h031580;
        x87_dec_rom[424]=22'h041580; x87_dec_rom[425]=22'h041580; x87_dec_rom[426]=22'h041580; x87_dec_rom[427]=22'h041580; x87_dec_rom[428]=22'h041580; x87_dec_rom[429]=22'h041580; x87_dec_rom[430]=22'h041580; x87_dec_rom[431]=22'h041580;
        x87_dec_rom[432]=22'h061580; x87_dec_rom[433]=22'h061580; x87_dec_rom[434]=22'h061580; x87_dec_rom[435]=22'h061580; x87_dec_rom[436]=22'h061580; x87_dec_rom[437]=22'h061580; x87_dec_rom[438]=22'h061580; x87_dec_rom[439]=22'h061580;
        x87_dec_rom[440]=22'h071580; x87_dec_rom[441]=22'h071580; x87_dec_rom[442]=22'h071580; x87_dec_rom[443]=22'h071580; x87_dec_rom[444]=22'h071580; x87_dec_rom[445]=22'h071580; x87_dec_rom[446]=22'h071580; x87_dec_rom[447]=22'h071580;
        x87_dec_rom[448]=22'h110400; x87_dec_rom[449]=22'h110400; x87_dec_rom[450]=22'h110400; x87_dec_rom[451]=22'h110400; x87_dec_rom[452]=22'h110400; x87_dec_rom[453]=22'h110400; x87_dec_rom[454]=22'h110400; x87_dec_rom[455]=22'h110400;
        x87_dec_rom[456]=22'h100180; x87_dec_rom[457]=22'h100180; x87_dec_rom[458]=22'h100180; x87_dec_rom[459]=22'h100180; x87_dec_rom[460]=22'h100180; x87_dec_rom[461]=22'h100180; x87_dec_rom[462]=22'h100180; x87_dec_rom[463]=22'h100180;
        x87_dec_rom[464]=22'h0F1500; x87_dec_rom[465]=22'h0F1500; x87_dec_rom[466]=22'h0F1500; x87_dec_rom[467]=22'h0F1500; x87_dec_rom[468]=22'h0F1500; x87_dec_rom[469]=22'h0F1500; x87_dec_rom[470]=22'h0F1500; x87_dec_rom[471]=22'h0F1500;
        x87_dec_rom[472]=22'h0F1500; x87_dec_rom[473]=22'h0F1500; x87_dec_rom[474]=22'h0F1500; x87_dec_rom[475]=22'h0F1500; x87_dec_rom[476]=22'h0F1500; x87_dec_rom[477]=22'h0F1500; x87_dec_rom[478]=22'h0F1500; x87_dec_rom[479]=22'h0F1500;
        x87_dec_rom[480]=22'h180000; x87_dec_rom[481]=22'h000000; x87_dec_rom[482]=22'h000000; x87_dec_rom[483]=22'h000000; x87_dec_rom[484]=22'h000000; x87_dec_rom[485]=22'h000000; x87_dec_rom[486]=22'h000000; x87_dec_rom[487]=22'h000000;
        x87_dec_rom[488]=22'h000000; x87_dec_rom[489]=22'h000000; x87_dec_rom[490]=22'h000000; x87_dec_rom[491]=22'h000000; x87_dec_rom[492]=22'h000000; x87_dec_rom[493]=22'h000000; x87_dec_rom[494]=22'h000000; x87_dec_rom[495]=22'h000000;
        x87_dec_rom[496]=22'h000000; x87_dec_rom[497]=22'h000000; x87_dec_rom[498]=22'h000000; x87_dec_rom[499]=22'h000000; x87_dec_rom[500]=22'h000000; x87_dec_rom[501]=22'h000000; x87_dec_rom[502]=22'h000000; x87_dec_rom[503]=22'h000000;
        x87_dec_rom[504]=22'h000000; x87_dec_rom[505]=22'h000000; x87_dec_rom[506]=22'h000000; x87_dec_rom[507]=22'h000000; x87_dec_rom[508]=22'h000000; x87_dec_rom[509]=22'h000000; x87_dec_rom[510]=22'h000000; x87_dec_rom[511]=22'h000000;
        x87_dec_rom[512]=22'h022100; x87_dec_rom[513]=22'h052100; x87_dec_rom[514]=22'h082100; x87_dec_rom[515]=22'h082500; x87_dec_rom[516]=22'h032100; x87_dec_rom[517]=22'h042100; x87_dec_rom[518]=22'h062100; x87_dec_rom[519]=22'h072100;
        x87_dec_rom[520]=22'h022100; x87_dec_rom[521]=22'h052100; x87_dec_rom[522]=22'h082100; x87_dec_rom[523]=22'h082500; x87_dec_rom[524]=22'h032100; x87_dec_rom[525]=22'h042100; x87_dec_rom[526]=22'h062100; x87_dec_rom[527]=22'h072100;
        x87_dec_rom[528]=22'h022100; x87_dec_rom[529]=22'h052100; x87_dec_rom[530]=22'h082100; x87_dec_rom[531]=22'h082500; x87_dec_rom[532]=22'h032100; x87_dec_rom[533]=22'h042100; x87_dec_rom[534]=22'h062100; x87_dec_rom[535]=22'h072100;
        x87_dec_rom[536]=22'h022100; x87_dec_rom[537]=22'h052100; x87_dec_rom[538]=22'h082100; x87_dec_rom[539]=22'h082500; x87_dec_rom[540]=22'h032100; x87_dec_rom[541]=22'h042100; x87_dec_rom[542]=22'h062100; x87_dec_rom[543]=22'h072100;
        x87_dec_rom[544]=22'h022100; x87_dec_rom[545]=22'h052100; x87_dec_rom[546]=22'h082100; x87_dec_rom[547]=22'h082500; x87_dec_rom[548]=22'h032100; x87_dec_rom[549]=22'h042100; x87_dec_rom[550]=22'h062100; x87_dec_rom[551]=22'h072100;
        x87_dec_rom[552]=22'h022100; x87_dec_rom[553]=22'h052100; x87_dec_rom[554]=22'h082100; x87_dec_rom[555]=22'h082500; x87_dec_rom[556]=22'h032100; x87_dec_rom[557]=22'h042100; x87_dec_rom[558]=22'h062100; x87_dec_rom[559]=22'h072100;
        x87_dec_rom[560]=22'h022100; x87_dec_rom[561]=22'h052100; x87_dec_rom[562]=22'h082100; x87_dec_rom[563]=22'h082500; x87_dec_rom[564]=22'h032100; x87_dec_rom[565]=22'h042100; x87_dec_rom[566]=22'h062100; x87_dec_rom[567]=22'h072100;
        x87_dec_rom[568]=22'h022100; x87_dec_rom[569]=22'h052100; x87_dec_rom[570]=22'h082100; x87_dec_rom[571]=22'h082500; x87_dec_rom[572]=22'h032100; x87_dec_rom[573]=22'h042100; x87_dec_rom[574]=22'h062100; x87_dec_rom[575]=22'h072100;
        x87_dec_rom[576]=22'h0E2200; x87_dec_rom[577]=22'h000000; x87_dec_rom[578]=22'h0F2100; x87_dec_rom[579]=22'h0F2500; x87_dec_rom[580]=22'h1C0000; x87_dec_rom[581]=22'h150000; x87_dec_rom[582]=22'h1B0000; x87_dec_rom[583]=22'h160000;
        x87_dec_rom[584]=22'h0E2200; x87_dec_rom[585]=22'h000000; x87_dec_rom[586]=22'h0F2100; x87_dec_rom[587]=22'h0F2500; x87_dec_rom[588]=22'h1C0000; x87_dec_rom[589]=22'h150000; x87_dec_rom[590]=22'h1B0000; x87_dec_rom[591]=22'h160000;
        x87_dec_rom[592]=22'h0E2200; x87_dec_rom[593]=22'h000000; x87_dec_rom[594]=22'h0F2100; x87_dec_rom[595]=22'h0F2500; x87_dec_rom[596]=22'h1C0000; x87_dec_rom[597]=22'h150000; x87_dec_rom[598]=22'h1B0000; x87_dec_rom[599]=22'h160000;
        x87_dec_rom[600]=22'h0E2200; x87_dec_rom[601]=22'h000000; x87_dec_rom[602]=22'h0F2100; x87_dec_rom[603]=22'h0F2500; x87_dec_rom[604]=22'h1C0000; x87_dec_rom[605]=22'h150000; x87_dec_rom[606]=22'h1B0000; x87_dec_rom[607]=22'h160000;
        x87_dec_rom[608]=22'h0E2200; x87_dec_rom[609]=22'h000000; x87_dec_rom[610]=22'h0F2100; x87_dec_rom[611]=22'h0F2500; x87_dec_rom[612]=22'h1C0000; x87_dec_rom[613]=22'h150000; x87_dec_rom[614]=22'h1B0000; x87_dec_rom[615]=22'h160000;
        x87_dec_rom[616]=22'h0E2200; x87_dec_rom[617]=22'h000000; x87_dec_rom[618]=22'h0F2100; x87_dec_rom[619]=22'h0F2500; x87_dec_rom[620]=22'h1C0000; x87_dec_rom[621]=22'h150000; x87_dec_rom[622]=22'h1B0000; x87_dec_rom[623]=22'h160000;
        x87_dec_rom[624]=22'h0E2200; x87_dec_rom[625]=22'h000000; x87_dec_rom[626]=22'h0F2100; x87_dec_rom[627]=22'h0F2500; x87_dec_rom[628]=22'h1C0000; x87_dec_rom[629]=22'h150000; x87_dec_rom[630]=22'h1B0000; x87_dec_rom[631]=22'h160000;
        x87_dec_rom[632]=22'h0E2200; x87_dec_rom[633]=22'h000000; x87_dec_rom[634]=22'h0F2100; x87_dec_rom[635]=22'h0F2500; x87_dec_rom[636]=22'h1C0000; x87_dec_rom[637]=22'h150000; x87_dec_rom[638]=22'h1B0000; x87_dec_rom[639]=22'h160000;
        x87_dec_rom[640]=22'h02A100; x87_dec_rom[641]=22'h05A100; x87_dec_rom[642]=22'h08A100; x87_dec_rom[643]=22'h08A500; x87_dec_rom[644]=22'h03A100; x87_dec_rom[645]=22'h04A100; x87_dec_rom[646]=22'h06A100; x87_dec_rom[647]=22'h07A100;
        x87_dec_rom[648]=22'h02A100; x87_dec_rom[649]=22'h05A100; x87_dec_rom[650]=22'h08A100; x87_dec_rom[651]=22'h08A500; x87_dec_rom[652]=22'h03A100; x87_dec_rom[653]=22'h04A100; x87_dec_rom[654]=22'h06A100; x87_dec_rom[655]=22'h07A100;
        x87_dec_rom[656]=22'h02A100; x87_dec_rom[657]=22'h05A100; x87_dec_rom[658]=22'h08A100; x87_dec_rom[659]=22'h08A500; x87_dec_rom[660]=22'h03A100; x87_dec_rom[661]=22'h04A100; x87_dec_rom[662]=22'h06A100; x87_dec_rom[663]=22'h07A100;
        x87_dec_rom[664]=22'h02A100; x87_dec_rom[665]=22'h05A100; x87_dec_rom[666]=22'h08A100; x87_dec_rom[667]=22'h08A500; x87_dec_rom[668]=22'h03A100; x87_dec_rom[669]=22'h04A100; x87_dec_rom[670]=22'h06A100; x87_dec_rom[671]=22'h07A100;
        x87_dec_rom[672]=22'h02A100; x87_dec_rom[673]=22'h05A100; x87_dec_rom[674]=22'h08A100; x87_dec_rom[675]=22'h08A500; x87_dec_rom[676]=22'h03A100; x87_dec_rom[677]=22'h04A100; x87_dec_rom[678]=22'h06A100; x87_dec_rom[679]=22'h07A100;
        x87_dec_rom[680]=22'h02A100; x87_dec_rom[681]=22'h05A100; x87_dec_rom[682]=22'h08A100; x87_dec_rom[683]=22'h08A500; x87_dec_rom[684]=22'h03A100; x87_dec_rom[685]=22'h04A100; x87_dec_rom[686]=22'h06A100; x87_dec_rom[687]=22'h07A100;
        x87_dec_rom[688]=22'h02A100; x87_dec_rom[689]=22'h05A100; x87_dec_rom[690]=22'h08A100; x87_dec_rom[691]=22'h08A500; x87_dec_rom[692]=22'h03A100; x87_dec_rom[693]=22'h04A100; x87_dec_rom[694]=22'h06A100; x87_dec_rom[695]=22'h07A100;
        x87_dec_rom[696]=22'h02A100; x87_dec_rom[697]=22'h05A100; x87_dec_rom[698]=22'h08A100; x87_dec_rom[699]=22'h08A500; x87_dec_rom[700]=22'h03A100; x87_dec_rom[701]=22'h04A100; x87_dec_rom[702]=22'h06A100; x87_dec_rom[703]=22'h07A100;
        x87_dec_rom[704]=22'h1FA200; x87_dec_rom[705]=22'h000000; x87_dec_rom[706]=22'h20A100; x87_dec_rom[707]=22'h20A500; x87_dec_rom[708]=22'h000000; x87_dec_rom[709]=22'h0E6200; x87_dec_rom[710]=22'h000000; x87_dec_rom[711]=22'h0F6500;
        x87_dec_rom[712]=22'h1FA200; x87_dec_rom[713]=22'h000000; x87_dec_rom[714]=22'h20A100; x87_dec_rom[715]=22'h20A500; x87_dec_rom[716]=22'h000000; x87_dec_rom[717]=22'h0E6200; x87_dec_rom[718]=22'h000000; x87_dec_rom[719]=22'h0F6500;
        x87_dec_rom[720]=22'h1FA200; x87_dec_rom[721]=22'h000000; x87_dec_rom[722]=22'h20A100; x87_dec_rom[723]=22'h20A500; x87_dec_rom[724]=22'h000000; x87_dec_rom[725]=22'h0E6200; x87_dec_rom[726]=22'h000000; x87_dec_rom[727]=22'h0F6500;
        x87_dec_rom[728]=22'h1FA200; x87_dec_rom[729]=22'h000000; x87_dec_rom[730]=22'h20A100; x87_dec_rom[731]=22'h20A500; x87_dec_rom[732]=22'h000000; x87_dec_rom[733]=22'h0E6200; x87_dec_rom[734]=22'h000000; x87_dec_rom[735]=22'h0F6500;
        x87_dec_rom[736]=22'h1FA200; x87_dec_rom[737]=22'h000000; x87_dec_rom[738]=22'h20A100; x87_dec_rom[739]=22'h20A500; x87_dec_rom[740]=22'h000000; x87_dec_rom[741]=22'h0E6200; x87_dec_rom[742]=22'h000000; x87_dec_rom[743]=22'h0F6500;
        x87_dec_rom[744]=22'h1FA200; x87_dec_rom[745]=22'h000000; x87_dec_rom[746]=22'h20A100; x87_dec_rom[747]=22'h20A500; x87_dec_rom[748]=22'h000000; x87_dec_rom[749]=22'h0E6200; x87_dec_rom[750]=22'h000000; x87_dec_rom[751]=22'h0F6500;
        x87_dec_rom[752]=22'h1FA200; x87_dec_rom[753]=22'h000000; x87_dec_rom[754]=22'h20A100; x87_dec_rom[755]=22'h20A500; x87_dec_rom[756]=22'h000000; x87_dec_rom[757]=22'h0E6200; x87_dec_rom[758]=22'h000000; x87_dec_rom[759]=22'h0F6500;
        x87_dec_rom[760]=22'h1FA200; x87_dec_rom[761]=22'h000000; x87_dec_rom[762]=22'h20A100; x87_dec_rom[763]=22'h20A500; x87_dec_rom[764]=22'h000000; x87_dec_rom[765]=22'h0E6200; x87_dec_rom[766]=22'h000000; x87_dec_rom[767]=22'h0F6500;
        x87_dec_rom[768]=22'h024100; x87_dec_rom[769]=22'h054100; x87_dec_rom[770]=22'h084100; x87_dec_rom[771]=22'h084500; x87_dec_rom[772]=22'h034100; x87_dec_rom[773]=22'h044100; x87_dec_rom[774]=22'h064100; x87_dec_rom[775]=22'h074100;
        x87_dec_rom[776]=22'h024100; x87_dec_rom[777]=22'h054100; x87_dec_rom[778]=22'h084100; x87_dec_rom[779]=22'h084500; x87_dec_rom[780]=22'h034100; x87_dec_rom[781]=22'h044100; x87_dec_rom[782]=22'h064100; x87_dec_rom[783]=22'h074100;
        x87_dec_rom[784]=22'h024100; x87_dec_rom[785]=22'h054100; x87_dec_rom[786]=22'h084100; x87_dec_rom[787]=22'h084500; x87_dec_rom[788]=22'h034100; x87_dec_rom[789]=22'h044100; x87_dec_rom[790]=22'h064100; x87_dec_rom[791]=22'h074100;
        x87_dec_rom[792]=22'h024100; x87_dec_rom[793]=22'h054100; x87_dec_rom[794]=22'h084100; x87_dec_rom[795]=22'h084500; x87_dec_rom[796]=22'h034100; x87_dec_rom[797]=22'h044100; x87_dec_rom[798]=22'h064100; x87_dec_rom[799]=22'h074100;
        x87_dec_rom[800]=22'h024100; x87_dec_rom[801]=22'h054100; x87_dec_rom[802]=22'h084100; x87_dec_rom[803]=22'h084500; x87_dec_rom[804]=22'h034100; x87_dec_rom[805]=22'h044100; x87_dec_rom[806]=22'h064100; x87_dec_rom[807]=22'h074100;
        x87_dec_rom[808]=22'h024100; x87_dec_rom[809]=22'h054100; x87_dec_rom[810]=22'h084100; x87_dec_rom[811]=22'h084500; x87_dec_rom[812]=22'h034100; x87_dec_rom[813]=22'h044100; x87_dec_rom[814]=22'h064100; x87_dec_rom[815]=22'h074100;
        x87_dec_rom[816]=22'h024100; x87_dec_rom[817]=22'h054100; x87_dec_rom[818]=22'h084100; x87_dec_rom[819]=22'h084500; x87_dec_rom[820]=22'h034100; x87_dec_rom[821]=22'h044100; x87_dec_rom[822]=22'h064100; x87_dec_rom[823]=22'h074100;
        x87_dec_rom[824]=22'h024100; x87_dec_rom[825]=22'h054100; x87_dec_rom[826]=22'h084100; x87_dec_rom[827]=22'h084500; x87_dec_rom[828]=22'h034100; x87_dec_rom[829]=22'h044100; x87_dec_rom[830]=22'h064100; x87_dec_rom[831]=22'h074100;
        x87_dec_rom[832]=22'h0E4200; x87_dec_rom[833]=22'h000000; x87_dec_rom[834]=22'h0F4100; x87_dec_rom[835]=22'h0F4500; x87_dec_rom[836]=22'h1E0000; x87_dec_rom[837]=22'h000000; x87_dec_rom[838]=22'h1D0000; x87_dec_rom[839]=22'h170000;
        x87_dec_rom[840]=22'h0E4200; x87_dec_rom[841]=22'h000000; x87_dec_rom[842]=22'h0F4100; x87_dec_rom[843]=22'h0F4500; x87_dec_rom[844]=22'h1E0000; x87_dec_rom[845]=22'h000000; x87_dec_rom[846]=22'h1D0000; x87_dec_rom[847]=22'h170000;
        x87_dec_rom[848]=22'h0E4200; x87_dec_rom[849]=22'h000000; x87_dec_rom[850]=22'h0F4100; x87_dec_rom[851]=22'h0F4500; x87_dec_rom[852]=22'h1E0000; x87_dec_rom[853]=22'h000000; x87_dec_rom[854]=22'h1D0000; x87_dec_rom[855]=22'h170000;
        x87_dec_rom[856]=22'h0E4200; x87_dec_rom[857]=22'h000000; x87_dec_rom[858]=22'h0F4100; x87_dec_rom[859]=22'h0F4500; x87_dec_rom[860]=22'h1E0000; x87_dec_rom[861]=22'h000000; x87_dec_rom[862]=22'h1D0000; x87_dec_rom[863]=22'h170000;
        x87_dec_rom[864]=22'h0E4200; x87_dec_rom[865]=22'h000000; x87_dec_rom[866]=22'h0F4100; x87_dec_rom[867]=22'h0F4500; x87_dec_rom[868]=22'h1E0000; x87_dec_rom[869]=22'h000000; x87_dec_rom[870]=22'h1D0000; x87_dec_rom[871]=22'h170000;
        x87_dec_rom[872]=22'h0E4200; x87_dec_rom[873]=22'h000000; x87_dec_rom[874]=22'h0F4100; x87_dec_rom[875]=22'h0F4500; x87_dec_rom[876]=22'h1E0000; x87_dec_rom[877]=22'h000000; x87_dec_rom[878]=22'h1D0000; x87_dec_rom[879]=22'h170000;
        x87_dec_rom[880]=22'h0E4200; x87_dec_rom[881]=22'h000000; x87_dec_rom[882]=22'h0F4100; x87_dec_rom[883]=22'h0F4500; x87_dec_rom[884]=22'h1E0000; x87_dec_rom[885]=22'h000000; x87_dec_rom[886]=22'h1D0000; x87_dec_rom[887]=22'h170000;
        x87_dec_rom[888]=22'h0E4200; x87_dec_rom[889]=22'h000000; x87_dec_rom[890]=22'h0F4100; x87_dec_rom[891]=22'h0F4500; x87_dec_rom[892]=22'h1E0000; x87_dec_rom[893]=22'h000000; x87_dec_rom[894]=22'h1D0000; x87_dec_rom[895]=22'h170000;
        x87_dec_rom[896]=22'h028100; x87_dec_rom[897]=22'h058100; x87_dec_rom[898]=22'h088100; x87_dec_rom[899]=22'h088500; x87_dec_rom[900]=22'h038100; x87_dec_rom[901]=22'h048100; x87_dec_rom[902]=22'h068100; x87_dec_rom[903]=22'h078100;
        x87_dec_rom[904]=22'h028100; x87_dec_rom[905]=22'h058100; x87_dec_rom[906]=22'h088100; x87_dec_rom[907]=22'h088500; x87_dec_rom[908]=22'h038100; x87_dec_rom[909]=22'h048100; x87_dec_rom[910]=22'h068100; x87_dec_rom[911]=22'h078100;
        x87_dec_rom[912]=22'h028100; x87_dec_rom[913]=22'h058100; x87_dec_rom[914]=22'h088100; x87_dec_rom[915]=22'h088500; x87_dec_rom[916]=22'h038100; x87_dec_rom[917]=22'h048100; x87_dec_rom[918]=22'h068100; x87_dec_rom[919]=22'h078100;
        x87_dec_rom[920]=22'h028100; x87_dec_rom[921]=22'h058100; x87_dec_rom[922]=22'h088100; x87_dec_rom[923]=22'h088500; x87_dec_rom[924]=22'h038100; x87_dec_rom[925]=22'h048100; x87_dec_rom[926]=22'h068100; x87_dec_rom[927]=22'h078100;
        x87_dec_rom[928]=22'h028100; x87_dec_rom[929]=22'h058100; x87_dec_rom[930]=22'h088100; x87_dec_rom[931]=22'h088500; x87_dec_rom[932]=22'h038100; x87_dec_rom[933]=22'h048100; x87_dec_rom[934]=22'h068100; x87_dec_rom[935]=22'h078100;
        x87_dec_rom[936]=22'h028100; x87_dec_rom[937]=22'h058100; x87_dec_rom[938]=22'h088100; x87_dec_rom[939]=22'h088500; x87_dec_rom[940]=22'h038100; x87_dec_rom[941]=22'h048100; x87_dec_rom[942]=22'h068100; x87_dec_rom[943]=22'h078100;
        x87_dec_rom[944]=22'h028100; x87_dec_rom[945]=22'h058100; x87_dec_rom[946]=22'h088100; x87_dec_rom[947]=22'h088500; x87_dec_rom[948]=22'h038100; x87_dec_rom[949]=22'h048100; x87_dec_rom[950]=22'h068100; x87_dec_rom[951]=22'h078100;
        x87_dec_rom[952]=22'h028100; x87_dec_rom[953]=22'h058100; x87_dec_rom[954]=22'h088100; x87_dec_rom[955]=22'h088500; x87_dec_rom[956]=22'h038100; x87_dec_rom[957]=22'h048100; x87_dec_rom[958]=22'h068100; x87_dec_rom[959]=22'h078100;
        x87_dec_rom[960]=22'h1F8200; x87_dec_rom[961]=22'h000000; x87_dec_rom[962]=22'h208100; x87_dec_rom[963]=22'h208500; x87_dec_rom[964]=22'h25E250; x87_dec_rom[965]=22'h1FC200; x87_dec_rom[966]=22'h25E558; x87_dec_rom[967]=22'h20C500;
        x87_dec_rom[968]=22'h1F8200; x87_dec_rom[969]=22'h000000; x87_dec_rom[970]=22'h208100; x87_dec_rom[971]=22'h208500; x87_dec_rom[972]=22'h25E250; x87_dec_rom[973]=22'h1FC200; x87_dec_rom[974]=22'h25E558; x87_dec_rom[975]=22'h20C500;
        x87_dec_rom[976]=22'h1F8200; x87_dec_rom[977]=22'h000000; x87_dec_rom[978]=22'h208100; x87_dec_rom[979]=22'h208500; x87_dec_rom[980]=22'h25E250; x87_dec_rom[981]=22'h1FC200; x87_dec_rom[982]=22'h25E558; x87_dec_rom[983]=22'h20C500;
        x87_dec_rom[984]=22'h1F8200; x87_dec_rom[985]=22'h000000; x87_dec_rom[986]=22'h208100; x87_dec_rom[987]=22'h208500; x87_dec_rom[988]=22'h25E250; x87_dec_rom[989]=22'h1FC200; x87_dec_rom[990]=22'h25E558; x87_dec_rom[991]=22'h20C500;
        x87_dec_rom[992]=22'h1F8200; x87_dec_rom[993]=22'h000000; x87_dec_rom[994]=22'h208100; x87_dec_rom[995]=22'h208500; x87_dec_rom[996]=22'h25E250; x87_dec_rom[997]=22'h1FC200; x87_dec_rom[998]=22'h25E558; x87_dec_rom[999]=22'h20C500;
        x87_dec_rom[1000]=22'h1F8200; x87_dec_rom[1001]=22'h000000; x87_dec_rom[1002]=22'h208100; x87_dec_rom[1003]=22'h208500; x87_dec_rom[1004]=22'h25E250; x87_dec_rom[1005]=22'h1FC200; x87_dec_rom[1006]=22'h25E558; x87_dec_rom[1007]=22'h20C500;
        x87_dec_rom[1008]=22'h1F8200; x87_dec_rom[1009]=22'h000000; x87_dec_rom[1010]=22'h208100; x87_dec_rom[1011]=22'h208500; x87_dec_rom[1012]=22'h25E250; x87_dec_rom[1013]=22'h1FC200; x87_dec_rom[1014]=22'h25E558; x87_dec_rom[1015]=22'h20C500;
        x87_dec_rom[1016]=22'h1F8200; x87_dec_rom[1017]=22'h000000; x87_dec_rom[1018]=22'h208100; x87_dec_rom[1019]=22'h208500; x87_dec_rom[1020]=22'h25E250; x87_dec_rom[1021]=22'h1FC200; x87_dec_rom[1022]=22'h25E558; x87_dec_rom[1023]=22'h20C500;
    end

    function automatic logic [21:0] x87_decode_fn(input logic [9:0] a);
        if (a[9]) begin
            case ({a[8:6], a[2:0]})
                6'h00: return 22'h022100;
                6'h01: return 22'h052100;
                6'h02: return 22'h082100;
                6'h03: return 22'h082500;
                6'h04: return 22'h032100;
                6'h05: return 22'h042100;
                6'h06: return 22'h062100;
                6'h07: return 22'h072100;
                6'h08: return 22'h0E2200;
                6'h0A: return 22'h0F2100;
                6'h0B: return 22'h0F2500;
                6'h0C: return 22'h1C0000;
                6'h0D: return 22'h150000;
                6'h0E: return 22'h1B0000;
                6'h0F: return 22'h160000;
                6'h10: return 22'h02A100;
                6'h11: return 22'h05A100;
                6'h12: return 22'h08A100;
                6'h13: return 22'h08A500;
                6'h14: return 22'h03A100;
                6'h15: return 22'h04A100;
                6'h16: return 22'h06A100;
                6'h17: return 22'h07A100;
                6'h18: return 22'h1FA200;
                6'h1A: return 22'h20A100;
                6'h1B: return 22'h20A500;
                6'h1D: return 22'h0E6200;
                6'h1F: return 22'h0F6500;
                6'h20: return 22'h024100;
                6'h21: return 22'h054100;
                6'h22: return 22'h084100;
                6'h23: return 22'h084500;
                6'h24: return 22'h034100;
                6'h25: return 22'h044100;
                6'h26: return 22'h064100;
                6'h27: return 22'h074100;
                6'h28: return 22'h0E4200;
                6'h2A: return 22'h0F4100;
                6'h2B: return 22'h0F4500;
                6'h2C: return 22'h1E0000;
                6'h2E: return 22'h1D0000;
                6'h2F: return 22'h170000;
                6'h30: return 22'h028100;
                6'h31: return 22'h058100;
                6'h32: return 22'h088100;
                6'h33: return 22'h088500;
                6'h34: return 22'h038100;
                6'h35: return 22'h048100;
                6'h36: return 22'h068100;
                6'h37: return 22'h078100;
                6'h38: return 22'h1F8200;
                6'h3A: return 22'h208100;
                6'h3B: return 22'h208500;
                6'h3C: return 22'h25E250;
                6'h3D: return 22'h1FC200;
                6'h3E: return 22'h25E558;
                6'h3F: return 22'h20C500;
                default: return 22'h000000;
            endcase
        end else begin
            casez (a[8:0])
                9'b000_000_???: return 22'h020180;
                9'b000_001_???: return 22'h050180;
                9'b000_010_???: return 22'h080180;
                9'b000_011_???: return 22'h080580;
                9'b000_100_???: return 22'h030180;
                9'b000_101_???: return 22'h040180;
                9'b000_110_???: return 22'h060180;
                9'b000_111_???: return 22'h070180;
                9'b001_000_???: return 22'h0E0280;
                9'b001_001_???: return 22'h100180;
                9'b001_010_000: return 22'h010000;
                9'b001_011_???: return 22'h0F1500;
                9'b001_100_000: return 22'h0C0100;
                9'b001_100_001: return 22'h0D0100;
                9'b001_100_100: return 22'h0A0100;
                9'b001_100_101: return 22'h0B0000;
                9'b001_101_000: return 22'h140200;
                9'b001_101_001: return 22'h140201;
                9'b001_101_010: return 22'h140202;
                9'b001_101_011: return 22'h140203;
                9'b001_101_100: return 22'h140204;
                9'b001_101_101: return 22'h140205;
                9'b001_101_110: return 22'h140206;
                9'b001_110_000: return 22'h250128;
                9'b001_110_001: return 22'h2515B0;
                9'b001_110_010: return 22'h250318;
                9'b001_110_011: return 22'h2515A0;
                9'b001_110_100: return 22'h240300;
                9'b001_110_101: return 22'h2501C8;
                9'b001_110_110: return 22'h120000;
                9'b001_110_111: return 22'h130000;
                9'b001_111_000: return 22'h2501C0;
                9'b001_111_001: return 22'h2515B8;
                9'b001_111_010: return 22'h210100;
                9'b001_111_011: return 22'h250310;
                9'b001_111_100: return 22'h220100;
                9'b001_111_101: return 22'h230180;
                9'b001_111_110: return 22'h250100;
                9'b001_111_111: return 22'h250108;
                9'b010_101_001: return 22'h090980;
                9'b011_100_000: return 22'h010000;
                9'b011_100_001: return 22'h010000;
                9'b011_100_010: return 22'h190000;
                9'b011_100_011: return 22'h1A0000;
                9'b011_100_100: return 22'h010000;
                9'b100_000_???: return 22'h021180;
                9'b100_001_???: return 22'h051180;
                9'b100_010_???: return 22'h080180;
                9'b100_011_???: return 22'h080580;
                9'b100_100_???: return 22'h031180;
                9'b100_101_???: return 22'h041180;
                9'b100_110_???: return 22'h061180;
                9'b100_111_???: return 22'h071180;
                9'b101_000_???: return 22'h110000;
                9'b101_001_???: return 22'h100180;
                9'b101_010_???: return 22'h0F1100;
                9'b101_011_???: return 22'h0F1500;
                9'b101_100_???: return 22'h090180;
                9'b101_101_???: return 22'h090580;
                9'b110_000_???: return 22'h021580;
                9'b110_001_???: return 22'h051580;
                9'b110_010_???: return 22'h080580;
                9'b110_011_000: return 22'h001580;
                9'b110_011_001: return 22'h080980;
                9'b110_011_010: return 22'h001580;
                9'b110_011_011: return 22'h001580;
                9'b110_011_100: return 22'h001580;
                9'b110_011_101: return 22'h001580;
                9'b110_011_110: return 22'h001580;
                9'b110_011_111: return 22'h001580;
                9'b110_100_???: return 22'h031580;
                9'b110_101_???: return 22'h041580;
                9'b110_110_???: return 22'h061580;
                9'b110_111_???: return 22'h071580;
                9'b111_000_???: return 22'h110400;
                9'b111_001_???: return 22'h100180;
                9'b111_010_???: return 22'h0F1500;
                9'b111_011_???: return 22'h0F1500;
                9'b111_100_000: return 22'h180000;
                default: return 22'h000000;
            endcase
        end
    endfunction

    wire cmd_non11_inv = !cmd.has_mem && ((cmd.esc_op == 3'd2) || (cmd.esc_op == 3'd3)) &&
                         (cmd.modrm[7:6] != 2'b11);
    wire x87_non11_inv = !m_has_mem_q && ((m_esc_op_q == 3'd2) || (m_esc_op_q == 3'd3)) &&
                         (m_modrm_q[7:6] != 2'b11);

    generate
        if (!DOS_ULTIMATE) begin : gen_dec_rom_m10k
            always_ff @(posedge clk_cpu) begin
                if (mst_q == M_IDLE)
                    x87_dec_rom_q <= x87_dec_rom[x87_dec_addr_c];
            end
        end else begin : gen_dec_rom_ff
            always_ff @(posedge clk_cpu) begin
                if (mst_q == M_IDLE)
                    x87_dec_rom_q <= cmd_non11_inv ? 22'd0 : x87_decode_fn(x87_dec_addr_c);
            end
        end
    endgenerate

    wire [21:0] x87_dec_w = DOS_ULTIMATE ? x87_dec_rom_q : (x87_non11_inv ? 22'd0 : x87_dec_rom_q);

    x87_op_e    dec_xop;
    x87_src_e   dec_src;
    logic [2:0] dec_const_sel;
    logic       dec_dst_sti, dec_is_push, dec_need_st0, dec_need_sti;
    logic [1:0] dec_pop_cnt;
    logic [3:0] dec_trans_op;

    assign dec_xop       = x87_op_e'(x87_dec_w[21:16]);
    assign dec_src       = x87_src_e'(x87_dec_w[15:13]);
    assign dec_dst_sti   = x87_dec_w[12];
    assign dec_pop_cnt   = x87_dec_w[11:10];
    assign dec_is_push   = x87_dec_w[9];
    assign dec_need_st0  = x87_dec_w[8];
    assign dec_need_sti  = x87_dec_w[7];
    assign dec_trans_op  = x87_dec_w[6:3];
    assign dec_const_sel = x87_dec_w[2:0];

    // FLD constant ROM address (driven in M_DEC by registered m_modrm_q[2:0] -> ready in M_EXEC)
    always_comb begin
        case (m_modrm_q[2:0])
            3'd0:    fld_rom_addr = 8'd129; // +1.0
            3'd1:    fld_rom_addr = 8'd135; // L2T
            3'd2:    fld_rom_addr = 8'd136; // L2E
            3'd3:    fld_rom_addr = 8'd52;  // PI
            3'd4:    fld_rom_addr = 8'd137; // LG2
            3'd5:    fld_rom_addr = 8'd53;  // LN2
            default: fld_rom_addr = 8'd128; // +0.0
        endcase
    end

    // Port-split Environment Stream Read Mux:
    // Port A (rf_rd_a_data) feeds ONLY env_rdata[15:0]; Port B (rf_rd_b_data) feeds ONLY env_rdata[31:16].
    logic [2:0]  env_rd_st_a, env_rd_st_b, env_lo_sel, env_hi_sel;
    logic        env_lo_is_reg, env_hi_is_reg;
    logic [15:0] env_reg_lo16;
    logic [15:0] env_reg_hi16;
    logic [31:0] env_hdr_word;
    logic [31:0] env_rdata_comb;
    wire  [4:0]  env_last_idx     = cmd.env_mode_32 ? 5'd26 : 5'd23;
    wire  [4:0]  env_hdr_last_idx = cmd.env_mode_32 ? 5'd6  : 5'd3;

    // Single-LUT6 direct lookup table on 6-bit {cmd.env_mode_32, cmd.env_idx}
    always_comb begin
        logic [13:0] row;
        case ({cmd.env_mode_32, cmd.env_idx})
            // 32-bit mode: env_idx 7..26 -> {lo_reg, hi_reg, st_a[2:0], lo_sel[2:0], st_b[2:0], hi_sel[2:0]}
            {1'b1, 5'd7}:  row = {2'b11, 3'd0, 3'd0, 3'd0, 3'd1};
            {1'b1, 5'd8}:  row = {2'b11, 3'd0, 3'd2, 3'd0, 3'd3};
            {1'b1, 5'd9}:  row = {2'b11, 3'd0, 3'd4, 3'd1, 3'd0};
            {1'b1, 5'd10}: row = {2'b11, 3'd1, 3'd1, 3'd1, 3'd2};
            {1'b1, 5'd11}: row = {2'b11, 3'd1, 3'd3, 3'd1, 3'd4};
            {1'b1, 5'd12}: row = {2'b11, 3'd2, 3'd0, 3'd2, 3'd1};
            {1'b1, 5'd13}: row = {2'b11, 3'd2, 3'd2, 3'd2, 3'd3};
            {1'b1, 5'd14}: row = {2'b11, 3'd2, 3'd4, 3'd3, 3'd0};
            {1'b1, 5'd15}: row = {2'b11, 3'd3, 3'd1, 3'd3, 3'd2};
            {1'b1, 5'd16}: row = {2'b11, 3'd3, 3'd3, 3'd3, 3'd4};
            {1'b1, 5'd17}: row = {2'b11, 3'd4, 3'd0, 3'd4, 3'd1};
            {1'b1, 5'd18}: row = {2'b11, 3'd4, 3'd2, 3'd4, 3'd3};
            {1'b1, 5'd19}: row = {2'b11, 3'd4, 3'd4, 3'd5, 3'd0};
            {1'b1, 5'd20}: row = {2'b11, 3'd5, 3'd1, 3'd5, 3'd2};
            {1'b1, 5'd21}: row = {2'b11, 3'd5, 3'd3, 3'd5, 3'd4};
            {1'b1, 5'd22}: row = {2'b11, 3'd6, 3'd0, 3'd6, 3'd1};
            {1'b1, 5'd23}: row = {2'b11, 3'd6, 3'd2, 3'd6, 3'd3};
            {1'b1, 5'd24}: row = {2'b11, 3'd6, 3'd4, 3'd7, 3'd0};
            {1'b1, 5'd25}: row = {2'b11, 3'd7, 3'd1, 3'd7, 3'd2};
            {1'b1, 5'd26}: row = {2'b11, 3'd7, 3'd3, 3'd7, 3'd4};
            // 16-bit mode: env_idx 3..23
            {1'b0, 5'd3}:  row = {2'b01, 3'd0, 3'd0, 3'd0, 3'd0};
            {1'b0, 5'd4}:  row = {2'b11, 3'd0, 3'd1, 3'd0, 3'd2};
            {1'b0, 5'd5}:  row = {2'b11, 3'd0, 3'd3, 3'd0, 3'd4};
            {1'b0, 5'd6}:  row = {2'b11, 3'd1, 3'd0, 3'd1, 3'd1};
            {1'b0, 5'd7}:  row = {2'b11, 3'd1, 3'd2, 3'd1, 3'd3};
            {1'b0, 5'd8}:  row = {2'b11, 3'd1, 3'd4, 3'd2, 3'd0};
            {1'b0, 5'd9}:  row = {2'b11, 3'd2, 3'd1, 3'd2, 3'd2};
            {1'b0, 5'd10}: row = {2'b11, 3'd2, 3'd3, 3'd2, 3'd4};
            {1'b0, 5'd11}: row = {2'b11, 3'd3, 3'd0, 3'd3, 3'd1};
            {1'b0, 5'd12}: row = {2'b11, 3'd3, 3'd2, 3'd3, 3'd3};
            {1'b0, 5'd13}: row = {2'b11, 3'd3, 3'd4, 3'd4, 3'd0};
            {1'b0, 5'd14}: row = {2'b11, 3'd4, 3'd1, 3'd4, 3'd2};
            {1'b0, 5'd15}: row = {2'b11, 3'd4, 3'd3, 3'd4, 3'd4};
            {1'b0, 5'd16}: row = {2'b11, 3'd5, 3'd0, 3'd5, 3'd1};
            {1'b0, 5'd17}: row = {2'b11, 3'd5, 3'd2, 3'd5, 3'd3};
            {1'b0, 5'd18}: row = {2'b11, 3'd5, 3'd4, 3'd6, 3'd0};
            {1'b0, 5'd19}: row = {2'b11, 3'd6, 3'd1, 3'd6, 3'd2};
            {1'b0, 5'd20}: row = {2'b11, 3'd6, 3'd3, 3'd6, 3'd4};
            {1'b0, 5'd21}: row = {2'b11, 3'd7, 3'd0, 3'd7, 3'd1};
            {1'b0, 5'd22}: row = {2'b11, 3'd7, 3'd2, 3'd7, 3'd3};
            {1'b0, 5'd23}: row = {2'b10, 3'd7, 3'd4, 3'd0, 3'd0};
            default:       row = 14'd0;
        endcase
        {env_lo_is_reg, env_hi_is_reg, env_rd_st_a, env_lo_sel, env_rd_st_b, env_hi_sel} = row;
    end

    always_comb begin
        case (env_lo_sel)
            3'd0:    env_reg_lo16 = rf_env_a_data[15:0];
            3'd1:    env_reg_lo16 = rf_env_a_data[31:16];
            3'd2:    env_reg_lo16 = rf_env_a_data[47:32];
            3'd3:    env_reg_lo16 = rf_env_a_data[63:48];
            default: env_reg_lo16 = rf_env_a_data[79:64];
        endcase

        case (env_hi_sel)
            3'd0:    env_reg_hi16 = rf_env_b_lo16;
            3'd1:    env_reg_hi16 = rf_env_a_data[31:16];
            3'd2:    env_reg_hi16 = rf_env_a_data[47:32];
            3'd3:    env_reg_hi16 = rf_env_a_data[63:48];
            default: env_reg_hi16 = rf_env_a_data[79:64];
        endcase

        env_hdr_word = 32'd0;
        if (cmd.env_mode_32) begin
            case (cmd.env_idx[2:0])
                3'd0: env_hdr_word = {16'd0, fcw_q};
                3'd1: env_hdr_word = {16'd0, fsw_arch};
                3'd2: env_hdr_word = {16'd0, ftw_arch};
                3'd3: env_hdr_word = cmd.env_prot_mode ? fip_q : {16'd0, fip_q[15:0]};
                3'd4: env_hdr_word = cmd.env_prot_mode ? {5'd0, fop_q, fcs_q} : {4'd0, fip_q[31:16], 1'b0, fop_q};
                3'd5: env_hdr_word = cmd.env_prot_mode ? fdp_q : {16'd0, fdp_q[15:0]};
                3'd6: env_hdr_word = cmd.env_prot_mode ? {16'd0, fds_q} : {4'd0, fdp_q[31:16], 12'd0};
                default: ;
            endcase
        end else if (cmd.env_idx <= 5'd3) begin
            case (cmd.env_idx[1:0])
                2'd0: env_hdr_word = {fsw_arch, fcw_q};
                2'd1: env_hdr_word = {fip_q[15:0], ftw_arch};
                2'd2: env_hdr_word = cmd.env_prot_mode ? {fdp_q[15:0], fcs_q} : {fdp_q[15:0], fip_q[19:16], 1'b0, fop_q};
                2'd3: env_hdr_word = {16'd0, cmd.env_prot_mode ? fds_q : {fdp_q[19:16], 12'd0}};
            endcase
        end

        env_rdata_comb = cmd.env_rd_valid
                         ? {env_hi_is_reg ? env_reg_hi16 : env_hdr_word[31:16],
                            env_lo_is_reg ? env_reg_lo16 : env_hdr_word[15:0]}
                         : 32'd0;
    end

    // Rounder pipeline tags
    typedef enum logic [2:0] {
        RT_NONE      = 3'd0,
        RT_USER_REG  = 3'd1,
        RT_USER_FST  = 3'd2,
        RT_USER_RINT = 3'd3,
        RT_DIV_USER  = 3'd4,
        RT_TRANS_ADD = 3'd5,
        RT_TRANS_MUL = 3'd6,
        RT_TRANS_DIV = 3'd7
    } rnd_tag_e;

    rnd_tag_e           rnd_t0_q, rnd_t1_q, rnd_t2_q;
    logic [2:0]         div_wb_phys0_q, div_wb_phys1_q, div_wb_phys2_q;
    logic               div_wb_pop0_q, div_wb_pop1_q, div_wb_pop2_q;

    logic               mul_is_raw_q, mul_sign_q;
    logic [1:0]         mul_spec_q;
    logic signed [17:0] mul_exp_q;
    fp_exc_t            mul_exc_q;

    // Architectural -> Physical register indices via pre-rotated st_phys_tbl
    wire [2:0] c_reg        = cmd.modrm[5:3];
    wire [2:0] c_rm         = cmd.modrm[2:0];
    wire [2:0] arch_st0     = top_q;
    wire [2:0] arch_push    = top_q - 3'd1;
    wire [2:0] fast_rm_arch = top_q + c_rm;
    wire [2:0] phys_st0     = st_phys_tbl[0];
    wire [2:0] phys_push    = st_phys_tbl[7];
    wire [2:0] phys_fast_rm = st_phys_tbl[c_rm];

    wire [2:0] idle_st_idx   = (!cmd.has_mem && (cmd.esc_op == 3'd1) && (cmd.modrm[5:4] == 2'b11)) ? 3'd1 : c_rm;
    wire       idle_mmx_rm_d = ((cmd.mmx_op == 8'h7F) && !cmd.has_mem) ||
                               ((cmd.mmx_op[7:2] == 6'b0111_00) && (cmd.mmx_op[1:0] != 2'b00));
    wire [2:0] idle_mmx_a    = idle_mmx_rm_d ? c_rm : c_reg;
    wire [2:0] idle_mmx_b    = (cmd.mmx_op == 8'h7F) ? c_reg : c_rm;

    assign     rf_rd_a_phys  = DOS_ULTIMATE ? m_rd_a_phys_q : ((mst_q == M_DEC) ? m_rd_a_phys_q : phys_st0);
    assign     rf_rd_b_phys  = DOS_ULTIMATE ? m_rd_b_phys_q : ((mst_q == M_DEC) ? m_rd_b_phys_q : phys_fast_rm);
    assign     rf_env_a_phys = st_phys_tbl[env_rd_st_a];
    assign     rf_env_b_phys = st_phys_tbl[env_rd_st_b];
    wire [2:0] phys_sti      = rf_rd_b_phys;

    wire div_rnd_pipe    = (rnd_t0_q == RT_DIV_USER) || (rnd_t1_q == RT_DIV_USER) || (rnd_t2_q == RT_DIV_USER);
    wire div_user_busy   = (div_busy && !div_res_is_int) || div_rnd_pipe;
    wire div_retire_pend = (div_done_valid && !div_res_is_int) || div_rnd_pipe;
    wire main_busy       = (mst_q != M_IDLE);
    wire div_wb_now      = (rnd_t2_q == RT_DIV_USER);

    // Lightweight raw-bit M_IDLE command pre-check (0 wr_pend_data_q, dec_*, or u_mmx fanout)
    logic cmd_mmx_valid, cmd_x87_valid, cmd_no_wait, cmd_is_ctrl;
    logic div_hazard, cmd_fault_ud, cmd_fault_nm, cmd_fault_mf, cmd_ignne_stall, div_retire_req;

    wire fast_st0_ok    = ~st_empty[0];
    wire fast_rm_ok     = ~st_empty[c_rm];
    wire is_fast_fxch   = !cmd.is_mmx && !cmd.is_fwait && !cmd.has_mem &&
                          ((cmd.esc_op == 3'd1) || (cmd.esc_op == 3'd5) || (cmd.esc_op == 3'd7)) &&
                          (c_reg == 3'd1);
    wire is_fast_sqrt   = !cmd.is_mmx && !cmd.is_fwait && !cmd.has_mem &&
                          (cmd.esc_op == 3'd1) && (cmd.modrm == 8'hFA);
    wire is_fast_div    = !cmd.is_mmx && !cmd.is_fwait && !cmd.has_mem &&
                          ((cmd.esc_op == 3'd0) || (cmd.esc_op == 3'd4) || (cmd.esc_op == 3'd6)) &&
                          (cmd.modrm[5:4] == 2'b11);
    wire fire_fast_fxch = is_fast_fxch && fast_st0_ok && fast_rm_ok;
    wire fire_fast_div  = (is_fast_sqrt && fast_st0_ok) || (is_fast_div && fast_st0_ok && fast_rm_ok);
    wire fast_fxch_go   = (mst_q == M_IDLE) && cmd.valid && !div_retire_pend && !cmd.env_wr_valid &&
                          !cmd.cr0_em && !cmd.cr0_ts && (!fsw_es || (!cmd.cr0_ne && !cmd.ignne_n)) &&
                          fire_fast_fxch;
    wire fast_div_go    = (mst_q == M_IDLE) && cmd.valid && !div_user_busy && !div_retire_pend && !cmd.env_wr_valid &&
                          !cmd.cr0_em && !cmd.cr0_ts && (!fsw_es || (!cmd.cr0_ne && !cmd.ignne_n)) &&
                          fire_fast_div;

    always_comb begin
        cmd_mmx_valid = 1'b0;
        case (cmd.mmx_op)
            8'h60, 8'h61, 8'h62, 8'h63, 8'h64, 8'h65, 8'h66, 8'h67,
            8'h68, 8'h69, 8'h6A, 8'h6B, 8'h6E, 8'h6F,
            8'h74, 8'h75, 8'h76, 8'h77, 8'h7E, 8'h7F,
            8'hD1, 8'hD2, 8'hD3, 8'hD5, 8'hD8, 8'hD9, 8'hDB, 8'hDC, 8'hDD, 8'hDF,
            8'hE1, 8'hE2, 8'hE5, 8'hE8, 8'hE9, 8'hEB, 8'hEC, 8'hED, 8'hEF,
            8'hF1, 8'hF2, 8'hF3, 8'hF5, 8'hF8, 8'hF9, 8'hFA, 8'hFC, 8'hFD, 8'hFE:
                cmd_mmx_valid = 1'b1;
            8'h71, 8'h72:
                cmd_mmx_valid = !cmd.has_mem && ((c_reg == 3'd2) || (c_reg == 3'd4) || (c_reg == 3'd6));
            8'h73:
                cmd_mmx_valid = !cmd.has_mem && ((c_reg == 3'd2) || (c_reg == 3'd6));
            default:
                cmd_mmx_valid = 1'b0;
        endcase

        cmd_x87_valid = 1'b0;
        cmd_no_wait   = 1'b0;
        cmd_is_ctrl   = 1'b0;
        if (cmd.has_mem) begin
            case (cmd.esc_op)
                3'd0, 3'd2, 3'd4, 3'd6: cmd_x87_valid = 1'b1;
                3'd1: begin
                    cmd_x87_valid = (c_reg != 3'd1);
                    cmd_is_ctrl   = (c_reg >= 3'd4);
                    cmd_no_wait   = (c_reg == 3'd4) || (c_reg >= 3'd6);
                end
                3'd3: cmd_x87_valid = (c_reg == 3'd0) || (c_reg == 3'd2) || (c_reg == 3'd3) || (c_reg == 3'd5) || (c_reg == 3'd7);
                3'd5: begin
                    cmd_x87_valid = (c_reg != 3'd1) && (c_reg != 3'd5);
                    cmd_is_ctrl   = (c_reg >= 3'd4);
                    cmd_no_wait   = (c_reg >= 3'd4);
                end
                3'd7: cmd_x87_valid = (c_reg != 3'd1);
            endcase
        end else begin
            case (cmd.esc_op)
                3'd0, 3'd4: cmd_x87_valid = 1'b1;
                3'd1: begin
                    if ((c_reg == 3'd0) || (c_reg == 3'd1) || (c_reg == 3'd3) || (c_reg >= 3'd6))
                        cmd_x87_valid = 1'b1;
                    else if (c_reg == 3'd2)
                        cmd_x87_valid = (c_rm == 3'd0);
                    else if (c_reg == 3'd4)
                        cmd_x87_valid = (c_rm == 3'd0) || (c_rm == 3'd1) || (c_rm == 3'd4) || (c_rm == 3'd5);
                    else
                        cmd_x87_valid = (c_rm != 3'd7);
                end
                3'd2: cmd_x87_valid = (cmd.modrm == 8'hE9);
                3'd3: begin
                    cmd_x87_valid = (cmd.modrm >= 8'hE0) && (cmd.modrm <= 8'hE4);
                    cmd_no_wait   = cmd_x87_valid;
                    cmd_is_ctrl   = cmd_x87_valid;
                end
                3'd5: cmd_x87_valid = (c_reg <= 3'd5);
                3'd6: cmd_x87_valid = (c_reg != 3'd3) || (c_rm == 3'd1);
                3'd7: begin
                    cmd_x87_valid = (c_reg <= 3'd3) || ((c_reg == 3'd4) && (c_rm == 3'd0));
                    cmd_no_wait   = (c_reg == 3'd4);
                    cmd_is_ctrl   = (c_reg == 3'd4);
                end
            endcase
        end
    end

    always_comb begin
        logic [7:0] div_st_mask;
        logic       is_fnop_fstcw, is_ovl_alu, is_ovl_un, is_ovl_push;
        for (int i = 0; i < 8; i = i + 1) begin
            div_st_mask[i] = (st_phys_tbl[i] == div_active_phys_q);
        end

        is_fnop_fstcw = (!cmd.has_mem && (cmd.esc_op == 3'd1) && (cmd.modrm == 8'hD0)) ||
                        (cmd.has_mem  && (cmd.esc_op == 3'd1) && (c_reg == 3'd7));
        is_ovl_alu    = ((cmd.has_mem && !cmd.esc_op[0]) ||
                         (!cmd.has_mem && ((cmd.esc_op == 3'd0) || (cmd.esc_op == 3'd4)))) &&
                        ((c_reg <= 3'd2) || (c_reg == 3'd4) || (c_reg == 3'd5));
        is_ovl_un     = !cmd.has_mem && (cmd.esc_op == 3'd1) &&
                        ((cmd.modrm == 8'hE0) || (cmd.modrm == 8'hE1) || (cmd.modrm == 8'hE4));
        is_ovl_push   = (cmd.has_mem && (((cmd.esc_op == 3'd1 || cmd.esc_op == 3'd5) && c_reg == 3'd0) ||
                                         (cmd.esc_op == 3'd3 && (c_reg == 3'd0 || c_reg == 3'd5)) ||
                                         (cmd.esc_op == 3'd7 && (c_reg == 3'd0 || c_reg == 3'd5)))) ||
                        (!cmd.has_mem && (cmd.esc_op == 3'd1) && ((c_reg == 3'd0) || (c_reg == 3'd5 && c_rm != 3'd7)));

        div_hazard = 1'b0;
        if (cmd.valid && div_user_busy) begin
            if (cmd.is_fwait || cmd.is_mmx) begin
                div_hazard = 1'b1;
            end else if (is_fast_fxch || is_fnop_fstcw) begin
                div_hazard = 1'b0;
            end else if (is_ovl_alu) begin
                div_hazard = div_st_mask[0] || (!cmd.has_mem && div_st_mask[c_rm]);
            end else if (is_ovl_un) begin
                div_hazard = div_st_mask[0];
            end else if (is_ovl_push) begin
                div_hazard = div_st_mask[7] || (!cmd.has_mem && (c_reg == 3'd0) && div_st_mask[c_rm]);
            end else begin
                div_hazard = 1'b1;
            end
        end
    end

    always_comb begin
        cmd_fault_ud = 1'b0; cmd_fault_nm = 1'b0; cmd_fault_mf = 1'b0; cmd_ignne_stall = 1'b0;
        if (cmd.valid && (mst_q == M_IDLE)) begin
            if (cmd.is_fwait) begin
                if (cmd.cr0_ts && cmd.cr0_mp) cmd_fault_nm = 1'b1;
                else if (!div_user_busy && fsw_es) begin
                    if (cmd.cr0_ne) cmd_fault_mf = 1'b1;
                    else if (cmd.ignne_n) cmd_ignne_stall = 1'b1;
                end
            end else if (cmd.is_mmx) begin
                if (cmd.cr0_em || !cmd_mmx_valid) cmd_fault_ud = 1'b1;
                else if (cmd.cr0_ts)              cmd_fault_nm = 1'b1;
                else if (!div_user_busy && fsw_es) begin
                    if (cmd.cr0_ne) cmd_fault_mf = 1'b1;
                    else if (cmd.ignne_n) cmd_ignne_stall = 1'b1;
                end
            end else begin
                if (cmd.cr0_em || cmd.cr0_ts) cmd_fault_nm = 1'b1;
                else if (!cmd_x87_valid)      cmd_fault_ud = 1'b1;
                else if (!cmd_no_wait && !div_hazard && fsw_es) begin
                    if (cmd.cr0_ne) cmd_fault_mf = 1'b1;
                    else if (cmd.ignne_n) cmd_ignne_stall = 1'b1;
                end
            end
        end
    end

    wire can_accept = !main_busy && !div_hazard && !div_retire_pend && !cmd.env_wr_valid && !cmd_ignne_stall;
    wire issue_now  = cmd.valid && can_accept && !cmd_fault_ud && !cmd_fault_nm && !cmd_fault_mf;

    wire cmd_is_x87_div  = !cmd.is_mmx && !cmd.is_fwait && (
                           (cmd.has_mem  && !cmd.esc_op[0] && (c_reg[2:1] == 2'b11)) ||
                           (!cmd.has_mem && ((cmd.esc_op == 3'd0) || (cmd.esc_op == 3'd4) || (cmd.esc_op == 3'd6)) &&
                            (cmd.modrm[5:4] == 2'b11)) ||
                           (!cmd.has_mem && (cmd.esc_op == 3'd1) && (cmd.modrm == 8'hFA)));
    wire cmd_is_x87_st   = !cmd.is_mmx && !cmd.is_fwait && cmd.has_mem && (
                           (((cmd.esc_op == 3'd1) || (cmd.esc_op == 3'd5)) && (c_reg[2:1] == 2'b01)) ||
                           (((cmd.esc_op == 3'd3) || (cmd.esc_op == 3'd7)) &&
                            ((c_reg[2:1] == 2'b01) || (c_reg[2:1] == 2'b11))));
    wire cmd_is_mmx_sync = cmd.is_mmx && ((cmd.mmx_op == 8'h77) || (cmd.mmx_op == 8'h7E) ||
                                          (cmd.has_mem && (cmd.mmx_op == 8'h7F)));
    wire cmd_early_ack   = DOS_ULTIMATE && !cmd.is_fwait && !fire_fast_fxch && !cmd_is_ctrl &&
                           !cmd_is_x87_div && !cmd_is_x87_st && !cmd_is_mmx_sync;
    logic m_early_acked_q;

    // Stack overflow/underflow in M_DEC via 1-bit st_empty and rf_rd_*_empty
    logic stack_ovf, stack_unf;
    always_comb begin
        stack_ovf = 1'b0; stack_unf = 1'b0;
        if ((mst_q == M_DEC) && !m_is_mmx_q) begin
            if (dec_is_push && (dec_xop != XOP_FXTRACT) &&
                !(dec_xop == XOP_TRANS && (dec_trans_op == 4'd2 || dec_trans_op == 4'd3))) begin
                stack_ovf = ~st_empty[7];
            end
            if ((dec_xop == XOP_FXTRACT) ||
                (dec_xop == XOP_TRANS && (dec_trans_op == 4'd2 || dec_trans_op == 4'd3))) begin
                if (rf_rd_a_empty) stack_unf = 1'b1;
                else               stack_ovf = ~st_empty[7];
            end else begin
                if (dec_need_st0 && rf_rd_a_empty) stack_unf = 1'b1;
                if (dec_need_sti && rf_rd_b_empty) stack_unf = 1'b1;
            end
        end
    end

    // Single Shared 64-bit Conditional Two's-Complement Negator (FILD, FIST, TwoProd lo)
    logic [63:0] s64_mem_ext, raw_tail_mul, neg64_in, neg64_out;
    logic        neg64_en;

    always_comb begin
        s64_mem_ext  = DOS_ULTIMATE
                       ? ((m_mem_int_sz_q == 2'd0) ? {{48{m_op_b_q[15]}}, m_op_b_q[15:0]} :
                          (m_mem_int_sz_q == 2'd1) ? {{32{m_op_b_q[31]}}, m_op_b_q[31:0]} : m_op_b_q[63:0])
                       : ((dec_src == SRC_M16INT)  ? {{48{m_op_b_q[15]}}, m_op_b_q[15:0]} :
                          (dec_src == SRC_M32INT)  ? {{32{m_op_b_q[31]}}, m_op_b_q[31:0]} : m_op_b_q[63:0]);
        raw_tail_mul = DOS_ULTIMATE
                       ? tplo_tail_q
                       : (mul_prod_out[127] ? mul_prod_out[63:0] : {mul_prod_out[62:0], 1'b0});

        if (mst_q == M_WAIT_RINT) begin
            neg64_in = rnd_fp80[63:0];
            neg64_en = rnd_fp80[79];
        end else if (mst_q == M_WAIT_TRANS) begin
            neg64_in = raw_tail_mul;
            neg64_en = rnd_c1;
        end else begin
            neg64_in = s64_mem_ext;
            neg64_en = s64_mem_ext[63];
        end
        neg64_out = DOS_ULTIMATE
                    ? ((neg64_in ^ {64{neg64_en}}) + {63'd0, neg64_en})
                    : (neg64_en ? (64'd0 - neg64_in) : neg64_in);
    end

    // Shared Unit Feeds
    logic u_add_req, u_add_sub, u_mul_req, u_div_req, u_div_sqrt, u_div_pop;
    logic [2:0] u_div_dst;

    always_comb begin
        mul_out_pre         = '0;
        mul_out_pre.sign    = (mul_spec_q == 2'd3) ? m_op_a_q[79] : mul_sign_q;
        mul_out_pre.exp     = (mul_spec_q == 2'd3) ? {3'd0, m_op_a_q[78:64]} :
                                                     (mul_exp_q + (mul_norm_exp_inc ? 18'sd1 : 18'sd0));
        mul_out_pre.sig     = (mul_spec_q == 2'd3) ? m_op_a_q[63:0] : mul_norm_sig;
        mul_out_pre.g       = (mul_spec_q == 2'd0) && mul_norm_g;
        mul_out_pre.r       = (mul_spec_q == 2'd0) && mul_norm_r;
        mul_out_pre.s       = (mul_spec_q == 2'd0) && mul_norm_s;
        mul_out_pre.is_zero = (mul_spec_q == 2'd1);
        mul_out_pre.is_inf  = (mul_spec_q == 2'd2);
        mul_out_pre.is_nan  = (mul_spec_q == 2'd3);
        mul_out_pre.exc     = mul_exc_q;
    end

    wire tmul_raw_fire   = (mst_q == M_WAIT_TRANS) && t_mul_req && t_mul_raw;
    wire tmul_fp_fire    = (mst_q == M_WAIT_TRANS) && (((t_mul_req && !t_mul_raw) && !fmul_has_den) ||
                                                       (tmul_pend_q && m_de_q));
    wire fmul_prep_fire  = DOS_ULTIMATE && (mst_q == M_PREP) && (m_xop_q == XOP_FMUL);
    wire fmul_fire_now   = tmul_raw_fire || tmul_fp_fire || u_mul_req;
    wire fmul_meta_latch = DOS_ULTIMATE
                           ? (tmul_raw_fire || tmul_fp_fire ||
                              ((mst_q == M_EXEC) && (m_xop_q == XOP_FMUL) && !m_stk_fault_q && (m_de_q || !fmul_has_den)))
                           : fmul_fire_now;
    assign mul_req_mux   = fmul_fire_now || fmul_prep_fire;

    // Single swap point for FSUBR / FDIVR (m_op_a_q / m_op_b_q shared directly with fpu_trans)
    wire        is_rev_op    = (mst_q == M_EXEC) && (DOS_ULTIMATE ? m_is_rev_q : ((m_xop_q == XOP_FSUBR) || (m_xop_q == XOP_FDIVR)));
    wire        fast_div_rev = !cmd.esc_op[0] && cmd.modrm[3];
    wire [79:0] shared_a     = is_rev_op ? m_op_b_q : m_op_a_q;
    wire [79:0] shared_b     = is_rev_op ? m_op_a_q : m_op_b_q;

    assign add_req_mux      = (mst_q == M_WAIT_TRANS) ? t_add_req : u_add_req;
    assign add_a_mux        = shared_a;
    assign add_b_mux        = shared_b;
    assign add_is_sub_mux   = (mst_q == M_WAIT_TRANS) ? t_add_sub : u_add_sub;
    assign add_rc_mux       = (mst_q == M_WAIT_TRANS) ? RC_RN     : fcw_q[11:10];

    assign div_req_mux      = (mst_q == M_WAIT_TRANS) ? t_div_req : u_div_req;
    assign div_is_sqrt_mux  = (mst_q == M_WAIT_TRANS) ? 1'b0      : u_div_sqrt;
    assign div_a_mux        = DOS_ULTIMATE
                              ? (fast_div_rd_q ? rf_rd_a_data : shared_a)
                              : ((mst_q == M_IDLE) ? (fast_div_rev ? rf_rd_b_data : rf_rd_a_data) : shared_a);
    assign div_b_mux        = DOS_ULTIMATE
                              ? (fast_div_rd_q ? rf_rd_b_data : shared_b)
                              : ((mst_q == M_IDLE) ? (fast_div_rev ? rf_rd_a_data : rf_rd_b_data) : shared_b);
    assign div_pc_mux       = (mst_q == M_WAIT_TRANS) ? PC_64     : fcw_q[9:8];
    assign div_rc_mux       = (mst_q == M_WAIT_TRANS) ? RC_RN     : fcw_q[11:10];
    assign div_dst_phys_mux = (mst_q == M_WAIT_TRANS) ? 3'd0      : u_div_dst;
    assign div_do_pop_mux   = (mst_q == M_WAIT_TRANS) ? 1'b0      : u_div_pop;
    assign div_is_int_mux   = (mst_q == M_WAIT_TRANS);

    wire frnd_fast = any_nan_a || (cls_a == CLS_INF) || (cls_a == CLS_ZERO) ||
                     ((cls_a == CLS_NORMAL) && (DOS_ULTIMATE ? a_ge_16447_q : (m_op_a_q[78:64] >= 15'd16447)));

    // Lightweight exec_pre for FST / RINT / FSCALE
    logic         exec_rnd_fire;
    rnd_tag_e     exec_rnd_tag;
    logic [1:0]   exec_rnd_fmt, exec_rnd_rc, exec_rnd_pc;

    always_comb begin
        logic               use_b, a_unsup;
        fp_class_e          cs;
        logic signed [17:0] sc_i;

        exec_pre      = '0;
        exec_rnd_fire = 1'b0;
        exec_rnd_tag  = RT_NONE;
        exec_rnd_fmt  = FMT_EXT80;
        exec_rnd_rc   = fcw_q[11:10];
        exec_rnd_pc   = fcw_q[9:8];

        use_b   = ((DOS_ULTIMATE ? m_is_fscale_q : (m_xop_q == XOP_FSCALE)) && mst_q == M_EXEC);
        cs      = use_b ? cls_b : cls_a;
        a_unsup = (mst_q == M_EXEC) && !use_b && !m_de_q && (cls_a == CLS_UNSUP);
        sc_i    = 18'sd0;

        exec_pre.sig = use_b   ? m_op_b_q[63:0] :
                       a_unsup ? 64'hC000_0000_0000_0000 :
                                 {m_op_a_q[63], ((mst_q == M_EXEC && !m_de_q && any_nan_a) ? 1'b1 : m_op_a_q[62]), m_op_a_q[61:0]};

        if (DOS_ULTIMATE) begin
            // Unconditionally pre-drive exec_pre / exec_rnd_fmt without exec_rnd_fire gating so
            // fpu_round Stage-0 s0_sh_raw_q never pays for exec_rnd_fire / frnd_fast decode cones.
            if (mst_q == M_FSCALE_GO) begin
                exec_rnd_fire = 1'b1;
                exec_rnd_tag  = RT_USER_REG;
                exec_rnd_fmt  = FMT_EXT80;
                exec_rnd_pc   = PC_64;
                if (m_fsc_spec_q == 2'd3) begin
                    exec_pre.is_nan = 1'b1;
                    exec_pre.sign   = m_op_a_q[79];
                    exec_pre.exp    = {3'd0, m_op_a_q[78:64]};
                    exec_pre.exc.ie = m_fsc_ie_q;
                end else if (m_fsc_spec_q == 2'd2) begin
                    exec_pre.is_inf = 1'b1; exec_pre.sign = m_fsc_sgn_q; exec_pre.exc.de = m_de_q;
                end else if (m_fsc_spec_q == 2'd1) begin
                    exec_pre.is_zero = 1'b1; exec_pre.sign = m_fsc_sgn_q; exec_pre.exc.de = m_de_q;
                end else begin
                    exec_pre.sign   = m_op_a_q[79];
                    exec_pre.exc.de = m_de_q;
                    exec_pre.exp    = m_fsc_exp_q;
                end
            end else begin
                exec_rnd_tag  = m_is_fst_q    ? RT_USER_FST : RT_USER_RINT;
                exec_rnd_fmt  = m_is_fst_q    ? m_fmt_q     : FMT_RINT;
                exec_rnd_pc   = m_is_fst_q    ? fcw_q[9:8]  : PC_64;
                exec_rnd_rc   = m_is_fscale_q ? RC_RZ       : fcw_q[11:10];
                exec_pre.sign = a_unsup ? 1'b1 : (use_b ? m_op_b_q[79] : m_op_a_q[79]);
                if (m_de_q && m_xop_q == XOP_FST) begin
                    exec_pre.exp    = m_ea_q;
                    exec_pre.exc.de = 1'b1;
                end else if (!use_b && any_nan_a) begin
                    exec_pre.is_nan = 1'b1;
                    exec_pre.exp    = 18'sd32767;
                    exec_pre.exc.ie = (cls_a == CLS_SNAN) || (cls_a == CLS_UNSUP);
                end else if (cs == CLS_INF) begin
                    exec_pre.is_inf = 1'b1;
                end else if (cs == CLS_ZERO) begin
                    exec_pre.is_zero = 1'b1;
                end else begin
                    exec_pre.exp    = (cs == CLS_DENORM) ? 18'sd1 : {3'd0, use_b ? m_op_b_q[78:64] : m_op_a_q[78:64]};
                    exec_pre.exc.de = (cs == CLS_DENORM);
                end
                exec_rnd_fire = (mst_q == M_EXEC) && !m_stk_fault_q &&
                                ((m_xop_q == XOP_FST && m_has_mem_q && (m_src_q != SRC_M80FP) && (cs != CLS_DENORM || m_de_q)) ||
                                 (m_xop_q == XOP_FIST) ||
                                 (m_xop_q == XOP_FRNDINT && !m_de_q && !frnd_fast) ||
                                 (m_xop_q == XOP_FSCALE && !(any_nan_a || any_nan_b || cls_a == CLS_INF || cls_b == CLS_INF || cls_a == CLS_ZERO)) ||
                                 (m_xop_q == XOP_TRANS && m_is_mem_q));
            end
        end else if ((mst_q == M_EXEC) && !m_stk_fault_q &&
            ((m_xop_q == XOP_FST && m_has_mem_q && (m_src_q != SRC_M80FP) && (cs != CLS_DENORM || m_de_q)) ||
             (m_xop_q == XOP_FIST) ||
             (m_xop_q == XOP_FRNDINT && !m_de_q && !frnd_fast) ||
             (m_xop_q == XOP_FSCALE && !(any_nan_a || any_nan_b || cls_a == CLS_INF || cls_b == CLS_INF || cls_a == CLS_ZERO)) ||
             (m_xop_q == XOP_TRANS && m_is_mem_q))) begin
            exec_rnd_fire = 1'b1;
            exec_rnd_tag  = (m_xop_q == XOP_FST) ? RT_USER_FST : RT_USER_RINT;
            exec_rnd_fmt  = (m_xop_q == XOP_FST) ? m_fmt_q     : FMT_RINT;
            exec_rnd_pc   = (m_xop_q == XOP_FST) ? fcw_q[9:8]  : PC_64;
            exec_rnd_rc   = (m_xop_q == XOP_FSCALE) ? RC_RZ    : fcw_q[11:10];

            exec_pre.sign = a_unsup ? 1'b1 : (use_b ? m_op_b_q[79] : m_op_a_q[79]);
            if (m_de_q && m_xop_q == XOP_FST) begin
                exec_pre.exp    = m_ea_q;
                exec_pre.exc.de = 1'b1;
            end else if (!use_b && any_nan_a) begin
                exec_pre.is_nan = 1'b1;
                exec_pre.exp    = 18'sd32767;
                exec_pre.exc.ie = (cls_a == CLS_SNAN) || (cls_a == CLS_UNSUP);
            end else if (cs == CLS_INF) begin
                exec_pre.is_inf = 1'b1;
            end else if (cs == CLS_ZERO) begin
                exec_pre.is_zero = 1'b1;
            end else begin
                exec_pre.exp    = (cs == CLS_DENORM) ? 18'sd1 : {3'd0, use_b ? m_op_b_q[78:64] : m_op_a_q[78:64]};
                exec_pre.exc.de = (cs == CLS_DENORM);
            end
        end else if (mst_q == M_FSCALE_GO) begin
            exec_rnd_fire = 1'b1;
            exec_rnd_tag  = RT_USER_REG;
            exec_rnd_fmt  = FMT_EXT80;
            exec_rnd_pc   = PC_64;
            if (m_fsc_spec_q == 2'd3) begin
                exec_pre.is_nan = 1'b1;
                exec_pre.sign   = m_op_a_q[79];
                exec_pre.exp    = {3'd0, m_op_a_q[78:64]};
                exec_pre.exc.ie = m_fsc_ie_q;
            end else if (m_fsc_spec_q == 2'd2) begin
                exec_pre.is_inf = 1'b1; exec_pre.sign = m_fsc_sgn_q; exec_pre.exc.de = m_de_q;
            end else if (m_fsc_spec_q == 2'd1) begin
                exec_pre.is_zero = 1'b1; exec_pre.sign = m_fsc_sgn_q; exec_pre.exc.de = m_de_q;
            end else begin
                exec_pre.sign   = m_op_a_q[79];
                exec_pre.exc.de = m_de_q;
                if (m_rint_ovf_q || (|m_op_b_q[63:17]) || (m_op_b_q[16] && (|m_op_b_q[15:0]))) begin
                    exec_pre.exp = m_ea_q + (m_rint_sgn_q ? -18'sd65536 : 18'sd65536);
                end else if (DOS_ULTIMATE) begin
                    exec_pre.exp = m_rint_sgn_q ? (m_ea_q - $signed({1'b0, m_op_b_q[16:0]}))
                                                : (m_ea_q + $signed({1'b0, m_op_b_q[16:0]}));
                end else begin
                    sc_i         = m_rint_sgn_q ? -$signed({1'b0, m_op_b_q[16:0]}) : $signed({1'b0, m_op_b_q[16:0]});
                    exec_pre.exp = m_ea_q + sc_i;
                end
            end
        end
    end

    // Fast 1-LUT exponent feed exclusively for fpu_round Stage-0 shift/tininess/rovf:
    // decoupled from any_nan_a / CLS_INF / CLS_ZERO / m_xop_q because in_tiny_c & in_rovf_c
    // already mask out NaN/Inf/Zero via in.is_nan / in.is_inf / in.is_zero.
    assign exec_sh_exp_c = (mst_q == M_FSCALE_GO) ? m_fsc_exp_q :
                           (m_is_fscale_q && (mst_q == M_EXEC))
                               ? {3'd0, m_op_b_q[78:65], m_op_b_q[64] | (cls_b_q == CLS_DENORM)}
                               : {3'd0, m_op_a_q[78:65], m_op_a_q[64] | (cls_a_q == CLS_DENORM)};

    // Pure-state 4:1 rnd_in mux into u_round
    rnd_tag_e     rnd_req_tag;
    always_comb begin
        rnd_req_valid  = 1'b0;
        rnd_req_tag    = RT_NONE;
        rnd_pc         = fcw_q[9:8];
        rnd_rc         = fcw_q[11:10];
        rnd_fmt        = FMT_EXT80;
        rnd_om_mask    = fcw_q[3];
        rnd_um_mask    = fcw_q[4];
        div_retire_req = 1'b0;

        if ((mst_q == M_EXEC) || (mst_q == M_FSCALE_GO)) begin
            rnd_src_sel = 2'd3;
            if (DOS_ULTIMATE) begin
                rnd_fmt = exec_rnd_fmt;
                rnd_rc  = exec_rnd_rc;
                rnd_pc  = exec_rnd_pc;
            end
            if (exec_rnd_fire) begin
                rnd_req_valid = 1'b1; rnd_req_tag = exec_rnd_tag;
                if (!DOS_ULTIMATE) begin
                    rnd_fmt = exec_rnd_fmt; rnd_rc = exec_rnd_rc; rnd_pc = exec_rnd_pc;
                end
            end
        end else if (mst_q == M_WAIT_TRANS) begin
            rnd_pc = PC_64; rnd_rc = RC_RN; rnd_fmt = FMT_EXT80; rnd_om_mask = 1'b1; rnd_um_mask = 1'b1;
            if (add_out_valid) begin
                rnd_req_valid = 1'b1; rnd_req_tag = RT_TRANS_ADD; rnd_src_sel = 2'd0;
            end else if (div_done_valid && div_res_is_int) begin
                rnd_req_valid = 1'b1; rnd_req_tag = RT_TRANS_DIV; rnd_src_sel = 2'd2;
            end else begin
                rnd_src_sel   = 2'd1;
                rnd_req_valid = mul_out_valid && !mul_is_raw_q;
                rnd_req_tag   = RT_TRANS_MUL;
            end
        end else if (mst_q == M_WAIT_RND) begin
            rnd_src_sel   = (DOS_ULTIMATE ? m_is_fmul_q : (m_xop_q == XOP_FMUL)) ? 2'd1 : 2'd0;
            rnd_req_valid = add_out_valid || mul_out_valid;
            rnd_req_tag   = RT_USER_REG;
        end else begin
            rnd_src_sel = 2'd2;
            rnd_pc      = div_res_pc;
            rnd_rc      = div_res_rc;
            // Launch background FDIV/FSQRT rounding only when mst_q is idle so div_wb_now
            // never preempts an overlapped instruction's register-file or unit action.
            if ((mst_q == M_IDLE) && !cmd.env_wr_valid &&
                div_done_valid && !div_res_is_int && !div_rnd_pipe) begin
                rnd_req_valid  = 1'b1; rnd_req_tag = RT_DIV_USER;
                div_retire_req = 1'b1;
            end
        end

        case (rnd_src_sel)
            2'd0:    rnd_in = add_out_pre;
            2'd1:    rnd_in = mul_out_pre;
            2'd2:    rnd_in = div_res_pre;
            default: rnd_in = exec_pre;
        endcase
    end

    assign div_done_ack   = ((mst_q == M_WAIT_TRANS) && div_done_valid && div_res_is_int) || div_retire_req;
    assign t_add_done     = (rnd_t2_q == RT_TRANS_ADD);
    assign t_raw_mul_done = (mst_q == M_WAIT_TRANS) && mul_out_valid && mul_is_raw_q;
    assign t_mul_hi_done  = (mst_q == M_WAIT_TRANS) && (rnd_t2_q == RT_TRANS_MUL);
    assign t_div_done     = (rnd_t2_q == RT_TRANS_DIV);

    // Compact FRSTOR write decode & 16-bit slice enables for m_op_a_q[63:0]
    logic       env_wr_is_reg, env_wr_hi32, env_hi16_to_s0, env_lo16_to_s1;
    logic [2:0] env_wr_reg_idx;
    logic [3:0] env_we16;

    always_comb begin
        env_wr_is_reg  = 1'b0; env_wr_hi32 = 1'b0; env_wr_reg_idx = 3'd0;
        env_we16       = 4'b0000; env_hi16_to_s0 = 1'b0; env_lo16_to_s1 = 1'b0;
        if (cmd.env_wr_valid) begin
            if (cmd.env_mode_32) begin
                case (cmd.env_idx)
                    5'd7, 5'd12, 5'd17, 5'd22:  env_we16 = 4'b0011;
                    5'd8, 5'd13, 5'd18, 5'd23:  env_we16 = 4'b1100;
                    5'd9:  begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd0; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd14: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd2; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd19: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd4; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd24: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd6; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd10, 5'd15, 5'd20, 5'd25: begin env_we16 = 4'b0110; env_lo16_to_s1 = 1'b1; end
                    5'd11: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd1; env_wr_hi32 = 1'b1; end
                    5'd16: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd3; env_wr_hi32 = 1'b1; end
                    5'd21: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd5; env_wr_hi32 = 1'b1; end
                    5'd26: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd7; env_wr_hi32 = 1'b1; end
                    default: ;
                endcase
            end else begin
                case (cmd.env_idx)
                    5'd3:                       begin env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd4, 5'd9, 5'd14, 5'd19:   begin env_we16 = 4'b0110; env_lo16_to_s1 = 1'b1; end
                    5'd5:  begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd0; env_wr_hi32 = 1'b1; end
                    5'd10: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd2; env_wr_hi32 = 1'b1; end
                    5'd15: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd4; env_wr_hi32 = 1'b1; end
                    5'd20: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd6; env_wr_hi32 = 1'b1; end
                    5'd6, 5'd11, 5'd16, 5'd21:  env_we16 = 4'b0011;
                    5'd7, 5'd12, 5'd17, 5'd22:  env_we16 = 4'b1100;
                    5'd8:  begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd1; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd13: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd3; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd18: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd5; env_we16 = 4'b0001; env_hi16_to_s0 = 1'b1; end
                    5'd23: begin env_wr_is_reg = 1'b1; env_wr_reg_idx = 3'd7; end
                    default: ;
                endcase
            end
        end
    end

    // FLD_CONST 4-bit RC adjustment on M10K trom_data (active only outside M_WAIT_TRANS)
    always_comb begin
        logic dn, up;
        dn = (fcw_q[11:10] == RC_RD) || (fcw_q[11:10] == RC_RZ);
        up = (fcw_q[11:10] == RC_RU);
        fld_const_adj = trom_data;
        if (mst_q != M_WAIT_TRANS) begin
            if (m_const_q == 3'd1 && up)
                fld_const_adj[3:0] = trom_data[3:0] + 4'd1;
            else if ((m_const_q >= 3'd2 && m_const_q <= 3'd5) && dn)
                fld_const_adj[3:0] = trom_data[3:0] - 4'd1;
        end
    end

    // Combinational Regfile & Unit Control
    logic        wb_valid_q, wb_mem_we_q, wb_gpr_we_q, wb_cc_we_q;
    fpu_mem_sz_e wb_mem_sz_q;
    logic [3:0]  wb_cc_q;
    logic        fault_ud_q, fault_nm_q, fault_mf_q;

    wire stk_is_masked_mem = (m_xop_q == XOP_FST && m_has_mem_q) ||
                             (m_xop_q == XOP_FIST) ||
                             (m_xop_q == XOP_TRANS && m_is_mem_q);

    wire dec_skip_prep = DOS_ULTIMATE && (
                         (dec_xop == XOP_FADD) || (dec_xop == XOP_FSUB)  || (dec_xop == XOP_FSUBR) ||
                         (dec_xop == XOP_FDIV) || (dec_xop == XOP_FDIVR) || (dec_xop == XOP_FSQRT) ||
                         (dec_xop == XOP_FST)  || (dec_xop == XOP_FIST)  ||
                         (dec_xop == XOP_FLD)  || (dec_xop == XOP_FCHS)  || (dec_xop == XOP_FABS)  ||
                         ((dec_xop == XOP_FLD_CONST) && ((dec_const_sel == 3'd0) || (dec_const_sel == 3'd6))));

    always_comb begin
        mmx_req        = 1'b0;
        u_add_req      = 1'b0;
        u_add_sub      = 1'b0;
        u_mul_req      = 1'b0;
        u_div_req      = 1'b0;
        u_div_sqrt     = 1'b0;
        u_div_pop      = 1'b0;
        u_div_dst      = m_dst_phys_q;
        trans_req      = DOS_ULTIMATE && (
                         ((mst_q == M_EXEC) && !m_stk_fault_q && (m_xop_q == XOP_TRANS) && !m_is_mem_q) ||
                         ((mst_q == M_WAIT_RINT) && (rnd_t2_q == RT_USER_RINT) && m_is_mem_q));
        trans_op       = (DOS_ULTIMATE && (mst_q == M_WAIT_RINT)) ? 4'd11 : m_trans_op_q;

        rf_fninit      = cmd.fninit_rst;
        rf_data_we     = 1'b0;
        rf_data_phys   = m_dst_phys_q;
        rf_empty_we    = 1'b0;
        rf_empty_phys  = m_st0_phys_q;
        rf_wr_indef    = 1'b0;
        rf_wsel        = 2'd0;
        rf_a_wsgn      = m_op_a_q[79];
        rf_a_qbit      = 1'b0;
        rf_wr_keep_tag = 1'b0;
        rf_fxch_en     = 1'b0;
        rf_fxch_a      = arch_st0;
        rf_fxch_b      = (mst_q == M_IDLE) ? fast_rm_arch : m_rd_b_arch_q;
        rf_fxch_st_b   = (mst_q == M_IDLE) ? c_rm         : m_rd_b_st_q;
        rf_mmx_touch   = 1'b0;
        rf_emms        = 1'b0;
        rf_top_we      = 1'b0;
        rf_ftw_we      = 1'b0;
        rf_ftw_wdata   = 16'hFFFF;
        rf_rename_rst  = 1'b0;

        // Precompute rf_top_wdata independently of deep rf_top_we enable qualifiers
        // so fpu_regfile st_phys_q[i] <= rename_q[top_wdata + i] sees a 2-LUT cone.
        if (cmd.env_wr_valid) begin
            rf_top_wdata = cmd.env_mode_32 ? cmd.env_wdata[13:11] : cmd.env_wdata[29:27];
        end else if (mst_q == M_PUSH2) begin
            rf_top_wdata = arch_push;
        end else if (mst_q == M_DEC) begin
            rf_top_wdata = (!m_is_mmx_q && ((DOS_ULTIMATE && dec_is_push) || (dec_xop == XOP_FDECSTP))) ? arch_push : (top_q + 3'd1);
        end else if (mst_q == M_WAIT_TRANS) begin
            rf_top_wdata = (!m_is_mem_q && m_is_push_q && (m_trans_op_q == 4'd10)) ? arch_push : (top_q + 3'd1);
        end else if (mst_q == M_EXEC) begin
            if (m_stk_fault_q ? m_stk_ovf_q
                              : ((m_xop_q == XOP_FLD) || (m_xop_q == XOP_FILD) || (m_xop_q == XOP_FLD_CONST))) begin
                rf_top_wdata = arch_push;
            end else if (m_pop_cnt_q[1]) begin
                rf_top_wdata = top_q + 3'd2;
            end else begin
                rf_top_wdata = top_q + 3'd1;
            end
        end else begin
            rf_top_wdata = top_q + 3'd1;
        end

        if (cmd.env_wr_valid) begin
            // Preserve FXCH rename_q bijection across FLDENV (header-only) and FRSTOR (header + ST(0..7)).
            if (cmd.env_mode_32 && cmd.env_idx == 5'd1) begin
                rf_top_we = 1'b1;
            end else if (cmd.env_mode_32 && cmd.env_idx == 5'd2) begin
                rf_ftw_we = 1'b1; rf_ftw_wdata = cmd.env_wdata[15:0];
            end else if (!cmd.env_mode_32 && cmd.env_idx == 5'd0) begin
                rf_top_we = 1'b1;
            end else if (!cmd.env_mode_32 && cmd.env_idx == 5'd1) begin
                rf_ftw_we = 1'b1; rf_ftw_wdata = cmd.env_wdata[15:0];
            end else if (env_wr_is_reg) begin
                rf_data_we = 1'b1; rf_wr_keep_tag = 1'b1; rf_data_phys = st_phys_tbl[env_wr_reg_idx]; rf_wsel = 2'd3;
            end
        end else if (cmd.env_rd_valid && fsave_pend_q && (cmd.env_idx == env_last_idx)) begin
            rf_fninit = 1'b1;
        end else if ((mst_q == M_WAIT_RND) && (rnd_t2_q == RT_USER_REG)) begin
            rf_wsel = 2'd0;
            if ((m_pop_cnt_q == 2'd1) && (m_dst_phys_q == m_st0_phys_q)) begin
                rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                rf_top_we   = 1'b1;
            end else begin
                rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q;
                if (m_pop_cnt_q == 2'd1) begin
                    if (DOS_ULTIMATE) begin
                        rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                    end
                    rf_top_we = 1'b1;
                end
            end
        end else if ((mst_q == M_WAIT_RND) && (rnd_t2_q == RT_USER_FST)) begin
            if (m_pop_cnt_q == 2'd1) begin
                rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                rf_top_we   = 1'b1;
            end
        end else if ((mst_q == M_WAIT_RINT) && (rnd_t2_q == RT_USER_RINT)) begin
            if (m_xop_q == XOP_FIST) begin
                if (m_pop_cnt_q == 2'd1) begin
                    rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                    rf_top_we   = 1'b1;
                end
            end else if ((m_xop_q == XOP_FRNDINT) && rnd_rint_ovf) begin
                rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd0;
            end else if (!DOS_ULTIMATE && (m_xop_q == XOP_TRANS)) begin
                trans_req = 1'b1; trans_op = 4'd11;
            end
        end else if (div_wb_now) begin
            if (div_wb_pop2_q) begin
                rf_empty_we = 1'b1; rf_empty_phys = div_wb_phys2_q;
            end else begin
                rf_data_we = 1'b1; rf_data_phys = div_wb_phys2_q; rf_wsel = 2'd0;
            end
        end else if (mst_q == M_DEC) begin
            if (m_is_mmx_q) begin
                if (DOS_ULTIMATE ? m_dec_emms_q : mmx_dec_emms) rf_emms = 1'b1;
            end else if (DOS_ULTIMATE && m_dec_ffree_q) begin
                rf_empty_we = 1'b1; rf_empty_phys = phys_sti;
                if (m_esc_op_q[1]) rf_top_we = 1'b1;
            end else begin
                case (dec_xop)
                    XOP_FDECSTP: rf_top_we = 1'b1;
                    XOP_FINCSTP: rf_top_we = 1'b1;
                    XOP_FFREE: if (!DOS_ULTIMATE) begin
                        rf_empty_we = 1'b1; rf_empty_phys = phys_sti;
                        if (dec_pop_cnt == 2'd1) rf_top_we = 1'b1;
                    end
                    XOP_FNINIT:  rf_fninit = 1'b1;
                    XOP_FNSAVE:  if (env_rd_saw_end_q) rf_fninit = 1'b1;
                    default: ;
                endcase
            end
        end else if (mst_q == M_EXEC) begin
            if (m_stk_fault_q) begin
                if (fcw_q[0]) begin
                    rf_wr_indef = 1'b1;
                    if (m_stk_ovf_q) begin
                        rf_data_we = 1'b1; rf_data_phys = phys_push;
                        rf_top_we  = 1'b1;
                    end else if (m_xop_q == XOP_FXCH) begin
                        rf_data_we   = 1'b1;
                        rf_data_phys = m_stk_a_emp_q ? m_st0_phys_q : m_sti_phys_q;
                        if (!(m_stk_a_emp_q && m_stk_b_emp_q)) begin
                            rf_fxch_en = 1'b1;
                        end
                    end else if ((m_xop_q == XOP_FCOM) || (m_xop_q == XOP_FUCOM) || (m_xop_q == XOP_FTST)) begin
                        if (m_pop_cnt_q != 2'd0) begin
                            rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                            rf_top_we   = 1'b1;
                        end
                    end else if (m_xop_q == XOP_FST && m_has_mem_q && m_src_q == SRC_M80FP) begin
                        rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                        rf_top_we   = 1'b1;
                    end else if (!stk_is_masked_mem) begin
                        if ((m_pop_cnt_q == 2'd1) && (m_dst_phys_q == m_st0_phys_q)) begin
                            rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                            rf_top_we   = 1'b1;
                        end else begin
                            rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q;
                            if (m_pop_cnt_q != 2'd0) begin
                                rf_top_we = 1'b1;
                                if (DOS_ULTIMATE && (m_pop_cnt_q == 2'd1) && !m_stk_ovf_q) begin
                                    rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                                end
                            end
                        end
                    end
                end
            end else begin
                case (m_xop_q)
                    XOP_FXCH: begin
                        rf_fxch_en = 1'b1;
                    end
                    XOP_FLD, XOP_FILD: begin
                        rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd1;
                        rf_top_we  = 1'b1;
                    end
                    XOP_FLD_CONST: begin
                        rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd3;
                        rf_top_we  = 1'b1;
                    end
                    XOP_FCHS: begin
                        rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd3; rf_a_wsgn = ~m_op_a_q[79];
                    end
                    XOP_FABS: begin
                        rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd3; rf_a_wsgn = 1'b0;
                    end
                    XOP_FST: begin
                        if (!m_has_mem_q) begin
                            if ((m_pop_cnt_q == 2'd1) && (m_dst_phys_q == m_st0_phys_q)) begin
                                rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                                rf_top_we   = 1'b1;
                            end else begin
                                rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd3;
                                if (m_pop_cnt_q == 2'd1) begin
                                    rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                                    rf_top_we   = 1'b1;
                                end
                            end
                        end else if (m_src_q == SRC_M80FP) begin
                            rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                            rf_top_we   = 1'b1;
                        end
                    end
                    XOP_FRNDINT: begin
                        if (m_de_q) begin
                            rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd1;
                        end else if (frnd_fast) begin
                            rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q;
                            rf_wr_indef = (cls_a == CLS_UNSUP); rf_wsel = 2'd3; rf_a_qbit = any_nan_a;
                        end
                    end
                    XOP_FXTRACT: begin
                        if (m_de_q) begin
                            rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd1;
                        end else if (any_nan_a) begin
                            rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q;
                            rf_wr_indef = (cls_a == CLS_UNSUP); rf_wsel = 2'd3; rf_a_qbit = 1'b1;
                        end
                    end
                    XOP_FCOM, XOP_FUCOM: begin
                        if (m_pop_cnt_q != 2'd0) begin
                            rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                            rf_top_we   = 1'b1;
                        end
                    end
                    XOP_FADD, XOP_FSUB, XOP_FSUBR: begin
                        u_add_req = 1'b1; u_add_sub = (m_xop_q != XOP_FADD);
                    end
                    XOP_FMUL: if (m_de_q || (!DOS_ULTIMATE && !fmul_has_den)) u_mul_req = 1'b1;
                    XOP_FDIV, XOP_FDIVR, XOP_FSQRT: begin
                        u_div_req  = 1'b1;
                        u_div_sqrt = (m_xop_q == XOP_FSQRT);
                        u_div_pop  = (m_pop_cnt_q == 2'd1) && (m_dst_phys_q == m_st0_phys_q);
                        if (m_pop_cnt_q == 2'd1) begin
                            rf_top_we = 1'b1;
                            if (m_dst_phys_q != m_st0_phys_q) begin
                                rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                            end
                        end
                    end
                    XOP_TRANS: if (!DOS_ULTIMATE && !m_is_mem_q) trans_req = 1'b1;
                    default: ;
                endcase
            end
        end else if ((mst_q == M_WAIT_TRANS) && trans_done) begin
            if (!trans_no_write && !m_is_mem_q) begin
                rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd3;
                if ((m_is_push_q && (m_trans_op_q == 4'd10)) || (m_pop_cnt_q == 2'd1)) rf_top_we = 1'b1;
                if (DOS_ULTIMATE && !trans_has_res1 && (m_pop_cnt_q == 2'd1) && (m_dst_phys_q != m_st0_phys_q)) begin
                    rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                end
            end else if (m_is_mem_q && (m_pop_cnt_q == 2'd1)) begin
                rf_empty_we = 1'b1; rf_empty_phys = m_st0_phys_q;
                rf_top_we   = 1'b1;
            end
        end else if (mst_q == M_PUSH2) begin
            if (m_pop_on_done_q) begin
                rf_empty_we = 1'b1; rf_empty_phys = m_dst_phys_q;
            end else begin
                rf_data_we  = 1'b1; rf_data_phys = phys_push;
                rf_wsel     = (m_xop_q == XOP_FXTRACT) ? 2'd3 : 2'd1;
                rf_top_we   = 1'b1;
            end
        end else if (mst_q == M_MMX_EXEC) begin
            mmx_req = 1'b1;
        end else if (mst_q == M_MMX_MUL) begin
            if (DOS_ULTIMATE) rf_wsel = 2'd2;
            if (mmx_mul_valid_q) begin
                rf_mmx_touch = 1'b1;
                if (mmx_ex_wr_mm_q) begin
                    rf_data_we = 1'b1; rf_data_phys = m_dst_phys_q; rf_wsel = 2'd2;
                end
            end
        end else if (fast_fxch_go) begin
            rf_fxch_en = 1'b1;
        end else if (DOS_ULTIMATE ? fast_div_go : ((mst_q == M_IDLE) && issue_now && fire_fast_div)) begin
            u_div_req  = 1'b1;
            u_div_sqrt = is_fast_sqrt;
            u_div_dst  = (is_fast_div && cmd.esc_op[2]) ? phys_fast_rm : phys_st0;
            u_div_pop  = is_fast_div && (cmd.esc_op == 3'd6) && (c_rm == 3'd0);
            if (is_fast_div && (cmd.esc_op == 3'd6)) begin
                rf_top_we = 1'b1;
                if (c_rm != 3'd0) begin
                    rf_empty_we = 1'b1; rf_empty_phys = phys_st0;
                end
            end
        end

        case (rf_wsel)
            2'd0:    rf_wr_data = rnd_fp80;
            2'd1:    rf_wr_data = m_op_b_q;
            2'd2:    rf_wr_data = {16'hFFFF, mmx_res};
            default: rf_wr_data = cmd.env_wr_valid
                                  ? (env_wr_hi32 ? {cmd.env_wdata, m_op_a_q[47:0]} : {cmd.env_wdata[15:0], m_op_a_q[63:0]})
                                  : ((DOS_ULTIMATE && (mst_q == M_EXEC) && (m_xop_q == XOP_FLD_CONST) && (m_const_q == 3'd0)) ? FP80_POS_ONE :
                                     (DOS_ULTIMATE && (mst_q == M_EXEC) && (m_xop_q == XOP_FLD_CONST) && (m_const_q == 3'd6)) ? FP80_POS_ZERO :
                                     {rf_a_wsgn, m_op_a_q[78:63], rf_a_qbit ? 1'b1 : m_op_a_q[62], m_op_a_q[61:0]});
        endcase
    end

    // Memory FP32 / FP64 unpack helpers (denormals unpack into 80-bit exp=0 format)
    wire [7:0]  mem_e32   = m_op_b_q[30:23];
    wire [22:0] mem_m32   = m_op_b_q[22:0];
    wire        mem_den32 = (mem_e32 == 8'h00) && (mem_m32 != 23'd0);
    wire [79:0] mem_cv32  = (mem_e32 == 8'h00) ? {m_op_b_q[31], 15'd0,    1'b0, mem_m32, 40'd0} :
                            (mem_e32 == 8'hFF) ? {m_op_b_q[31], 15'h7FFF, 1'b1, mem_m32, 40'd0} :
                                                 {m_op_b_q[31], {7'd0, mem_e32} + 15'd16256, 1'b1, mem_m32, 40'd0};

    wire [10:0] mem_e64   = m_op_b_q[62:52];
    wire [51:0] mem_m64   = m_op_b_q[51:0];
    wire        mem_den64 = (mem_e64 == 11'h000) && (mem_m64 != 52'd0);
    wire [79:0] mem_cv64  = (mem_e64 == 11'h000) ? {m_op_b_q[63], 15'd0,    1'b0, mem_m64, 11'd0} :
                            (mem_e64 == 11'h7FF) ? {m_op_b_q[63], 15'h7FFF, 1'b1, mem_m64, 11'd0} :
                                                   {m_op_b_q[63], {4'd0, mem_e64} + 15'd15360, 1'b1, mem_m64, 11'd0};

    wire        dec_has_mem_conv = DOS_ULTIMATE ? m_mem_conv_q : (m_has_mem_q && (dec_xop == XOP_FILD ||
                                   (dec_xop == XOP_FLD && dec_src != SRC_M80FP) ||
                                   dec_xop == XOP_FADD || dec_xop == XOP_FSUB || dec_xop == XOP_FSUBR ||
                                   dec_xop == XOP_FMUL || dec_xop == XOP_FDIV || dec_xop == XOP_FDIVR ||
                                   dec_xop == XOP_FCOM));

    wire signed [17:0] fxt_ue_w    = ((mst_q == M_NORM) ? norm_e_q : {3'd0, m_op_a_q[78:64]}) - 18'sd16383;
    wire [17:0]        fxt_ue_mag18 = fxt_ue_w[17] ? (18'd0 - fxt_ue_w) : fxt_ue_w;

    // In-place normalizer control on m_op_a_q[63:0] and m_op_b_q[63:0] (16-bit fast shift on m_op_b_q for FILD)
    wire        norm_on_a   = (nret_q == N_FMUL_A) || (nret_q == N_TMUL_A) ||
                              (nret_q == N_FST_A)  || (nret_q == N_FSC_A)  || (nret_q == N_FXT_A);
    wire        norm_msb    = norm_on_a ? m_op_a_q[63] : m_op_b_q[63];
    wire        norm_is_tplo = (nret_q == N_TPLO);
    wire        norm_tplo_u = norm_is_tplo && (DOS_ULTIMATE ? norm_tplo_le1_q : (norm_e_q <= 18'sd1)) && !m_op_b_q[63];
    wire        norm_done   = norm_msb || (norm_cnt_q == 6'd0) || norm_tplo_u;
    wire        norm_sh16   = !norm_on_a && (m_op_b_q[63:48] == 16'd0) &&
                              (norm_cnt_q >= 6'd16) && (!norm_is_tplo || (DOS_ULTIMATE ? norm_tplo_gt16_q : (norm_e_q > 18'sd16)));
    wire [5:0]  norm_sh     = norm_sh16 ? 6'd16 : 6'd1;
    wire [63:0] norm_sh_b   = norm_sh16 ? {m_op_b_q[47:0], 16'd0} : {m_op_b_q[62:0], 1'b0};

    // FIST range check on rnd_fp80 / dedicated 32-bit carry-select FIST negator under DOS_ULTIMATE
    (* maxfan = 16 *) logic fist_oor;
    logic [79:0] fist_wdata;
    logic [63:0] fist_val64_c;
    always_comb begin
        if (DOS_ULTIMATE) begin
            logic [31:0] inv_lo, inv_hi, lo_neg, hi_p0, hi_p1;
            logic        lo_nz;
            inv_lo       = rnd_fp80[31:0]  ^ {32{rnd_fp80[79]}};
            inv_hi       = rnd_fp80[63:32] ^ {32{rnd_fp80[79]}};
            lo_nz        = |rnd_fp80[31:0];
            lo_neg       = inv_lo + {31'd0, rnd_fp80[79]};
            hi_p0        = inv_hi;
            hi_p1        = inv_hi + 32'd1;
            fist_val64_c = {(rnd_fp80[79] && !lo_nz) ? hi_p1 : hi_p0, lo_neg};
        end else begin
            fist_val64_c = neg64_out;
        end
        case (m_mem_sz_q)
            FPU_MEM_16: begin
                fist_oor   = rnd_rint_ovf || (|rnd_fp80[63:16]) || (rnd_fp80[15] && (!rnd_fp80[79] || (|rnd_fp80[14:0])));
                fist_wdata = fist_oor ? 80'h0000_0000_0000_0000_8000 : {64'd0, fist_val64_c[15:0]};
            end
            FPU_MEM_32: begin
                fist_oor   = rnd_rint_ovf || (|rnd_fp80[63:32]) || (rnd_fp80[31] && (!rnd_fp80[79] || (|rnd_fp80[30:0])));
                fist_wdata = fist_oor ? 80'h0000_0000_0000_8000_0000 : {48'd0, fist_val64_c[31:0]};
            end
            default: begin
                fist_oor   = rnd_rint_ovf || (rnd_fp80[63] && (!rnd_fp80[79] || (|rnd_fp80[62:0])));
                fist_wdata = fist_oor ? 80'h0000_8000_0000_0000_0000 : {16'd0, fist_val64_c};
            end
        endcase
    end

    // Factored 2-stage datapath muxes for m_op_a_q and m_op_b_q
    (* maxfan = 32 *) logic opa_sig_we;
    logic        opa_hdr_we, opa_use_wb, opa_nan_indef, norm_exp_3fff;
    logic [1:0]  opa_asel, opa_bsel;
    (* maxfan = 32 *) logic opb_sig_we;
    logic        opb_hdr_we, opb_use_alt;
    logic [1:0]  opb_asel, opb_bsel;
    logic [79:0] opa_grp_a;
    logic [79:0] opa_grp_b;
    logic [79:0] opb_grp_a;
    logic [79:0] opb_grp_b;
    logic [79:0] opa_mux_d, opb_mux_d;

    // Pure 1-LUT one-hot decode of opa_asel (zero cls_a_q or case-override fanout)
    always_comb begin
        if (mst_q == M_DEC)
            opa_asel = 2'd1;
        else if ((mst_q == M_NORM) && !norm_done)
            opa_asel = 2'd2;
        else if ((mst_q == M_EXEC) || (mst_q == M_NORM) || t_opa_nan)
            opa_asel = 2'd3;
        else
            opa_asel = 2'd0;
    end

    always_comb begin
        opa_hdr_we    = 1'b0;
        opa_sig_we    = 1'b0;
        opa_use_wb    = 1'b0;
        opa_bsel      = 2'd0; // 0=dec_fbld_or_cwsw, 1=fist_wdata, 2=fst_32_64, 3=mmx_comb
        opa_nan_indef = 1'b0;
        norm_exp_3fff = 1'b0;

        opb_hdr_we    = 1'b0;
        opb_sig_we    = 1'b0;
        opb_use_alt   = 1'b0;
        opb_asel      = 2'd0; // 0=t_opb_wdata, 1=idle_cmd, 2=rf_rd_b, 3=shl1_or_norm_hdr
        opb_bsel      = 2'd0; // 0=mem_cv32_64, 1=neg64_or_tplo, 2=fxt_ue_or_spec, 3=rint_res

        if (mst_q == M_IDLE && !cmd.env_wr_valid) begin
            opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_asel = 2'd1;
        end

        case (mst_q)
            M_DEC: begin
                if (m_is_mmx_q) begin
                    if (!mmx_dec_emms) begin
                        opa_hdr_we = 1'b1; opa_sig_we = 1'b1;
                        if (!m_has_mem_q && (DOS_ULTIMATE ? !m_mmx_is_6e_q : (m_mmx_op_q != 8'h6E))) begin
                            opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_asel = 2'd2;
                        end
                    end
                end else if (|m_st_cwsw_q) begin
                    opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_use_wb = 1'b1; opa_bsel = 2'd0;
                end else begin
                    opa_hdr_we = 1'b1; opa_sig_we = 1'b1;

                    if (dec_has_mem_conv) begin
                        opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_use_alt = 1'b1;
                        opb_bsel   = (DOS_ULTIMATE ? m_mem_fp_q : ((dec_src == SRC_M32FP) || (dec_src == SRC_M64FP))) ? 2'd0 : 2'd1;
                    end else if (!m_has_mem_q) begin
                        opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_asel = 2'd2;
                    end
                end
            end

            M_NORM: begin
                if (!norm_done) begin
                    if (norm_on_a) opa_sig_we = 1'b1;
                    else           begin opb_sig_we = 1'b1; opb_asel = 2'd3; end
                end else begin
                    case (nret_q)
                        N_MEM_B, N_FXT_E, N_FRND: begin
                            opb_hdr_we = 1'b1; opb_asel = 2'd3;
                        end
                        N_FXT_A: begin
                            opa_hdr_we = 1'b1; norm_exp_3fff = 1'b1;
                            opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_use_alt = 1'b1; opb_bsel = 2'd2;
                        end
                        default: ;
                    endcase
                end
            end

            M_PREP: begin
                if (m_xop_q == XOP_FLD_CONST) begin
                    opa_hdr_we = 1'b1; opa_sig_we = 1'b1;
                end else if ((m_xop_q == XOP_TRANS) && (m_trans_op_q == 4'd10)) begin
                    opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_use_wb = 1'b1; opa_bsel = 2'd0;
                end
            end

            M_EXEC: begin
                if (m_stk_fault_q) begin
                    if (fcw_q[0] && stk_is_masked_mem) begin
                        opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_nan_indef = 1'b1;
                    end
                end else begin
                    case (m_xop_q)
                        XOP_FMUL: if (!m_de_q) begin
                            if (any_nan_a || any_nan_b) begin
                                opa_hdr_we = 1'b1; opa_sig_we = 1'b1;
                            end else if (((cls_a == CLS_ZERO) && (cls_b == CLS_INF)) ||
                                         ((cls_a == CLS_INF)  && (cls_b == CLS_ZERO))) begin
                                opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_nan_indef = 1'b1;
                            end
                        end
                        XOP_FSCALE: begin
                            if (any_nan_a || any_nan_b) begin
                                opa_hdr_we = 1'b1; opa_sig_we = 1'b1;
                            end else if (((cls_a == CLS_INF) && (cls_b == CLS_INF) && m_op_b_q[79]) ||
                                         ((cls_a == CLS_ZERO) && (cls_b == CLS_INF) && !m_op_b_q[79])) begin
                                opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_nan_indef = 1'b1;
                            end
                        end
                        XOP_FXTRACT: if (!m_de_q) begin
                            if (any_nan_a) begin
                                opa_hdr_we = 1'b1; opa_sig_we = 1'b1;
                            end else if (cls_a == CLS_ZERO || cls_a == CLS_INF) begin
                                opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_use_alt = 1'b1; opb_bsel = 2'd2;
                            end else if (cls_a != CLS_DENORM) begin
                                opa_hdr_we = 1'b1; norm_exp_3fff = 1'b1;
                                opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_use_alt = 1'b1; opb_bsel = 2'd2;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            M_WAIT_RINT: if (rnd_t2_q == RT_USER_RINT) begin
                if (m_xop_q == XOP_FIST) begin
                    opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_use_wb = 1'b1; opa_bsel = 2'd1;
                end else if (m_xop_q == XOP_FSCALE) begin
                    opb_sig_we = 1'b1; opb_use_alt = 1'b1; opb_bsel = 2'd3;
                end else begin
                    opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_use_alt = 1'b1; opb_bsel = 2'd3;
                end
            end

            M_WAIT_RND: if (rnd_t2_q == RT_USER_FST) begin
                opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_use_wb = 1'b1; opa_bsel = 2'd2;
            end

            M_WAIT_TRANS: begin
                if (t_opa_nan) begin
                    opa_hdr_we = 1'b1; opa_sig_we = 1'b1;
                end else begin
                    opa_hdr_we = t_opa_hdr_we;
                    opa_sig_we = t_opa_sig_we;
                end

                if (t_mul_hi_done && t_want_tplo) begin
                    opb_hdr_we = 1'b1; opb_sig_we = 1'b1; opb_use_alt = 1'b1; opb_bsel = 2'd1;
                end else begin
                    opb_hdr_we = t_opb_hdr_we;
                    opb_sig_we = t_opb_sig_we;
                    opb_asel   = 2'd0;
                end
            end

            M_MMX_MUL: if (mmx_mul_valid_q && (mmx_ex_wr_mem_q || mmx_ex_wr_gpr_q)) begin
                opa_hdr_we = 1'b1; opa_sig_we = 1'b1; opa_use_wb = 1'b1; opa_bsel = 2'd3;
            end

            default: ;
        endcase

        if (DOS_ULTIMATE) begin
            opa_bsel   = {(mst_q == M_WAIT_RND)  || (mst_q == M_MMX_MUL),
                          (mst_q == M_WAIT_RINT) || (mst_q == M_MMX_MUL)};
            opa_use_wb = (mst_q == M_WAIT_RINT) || (mst_q == M_WAIT_RND) || (mst_q == M_MMX_MUL) ||
                         ((mst_q == M_PREP) && (m_xop_q == XOP_TRANS)) ||
                         ((mst_q == M_DEC)  && !m_is_mmx_q && (|m_st_cwsw_q));
            if (mst_q == M_WAIT_RINT) begin
                opb_use_alt = 1'b1;
                opb_bsel    = 2'd3;
            end
        end

        case (opa_asel)
            2'd0:    opa_grp_a = (mst_q == M_PREP) ? fld_const_adj : t_wdata;
            2'd1:    opa_grp_a = rf_rd_a_data;
            2'd2:    opa_grp_a = {m_op_a_q[79:64], m_op_a_q[62:0], 1'b0};
            default: opa_grp_a = {norm_exp_3fff ? {m_op_a_q[79], 15'h3FFF}
                                                : (opa_nan_indef ? 16'hFFFF : nan_ab_val[79:64]),
                                  opa_nan_indef ? 64'hC000_0000_0000_0000 : nan_ab_val[63:0]};
        endcase

        case (opa_bsel)
            2'd0:    opa_grp_b = (mst_q == M_PREP) ? m_op_b_q :
                                 {64'd0, m_st_cwsw_q[0] ? fcw_q : fsw_arch};
            2'd1:    opa_grp_b = fist_wdata;
            2'd2:    opa_grp_b = (m_fmt_q == FMT_SGL32) ? {48'd0, rnd_fp32} : {16'd0, rnd_fp64};
            default: opa_grp_b = {16'd0, mmx_res};
        endcase

        opa_mux_d = opa_use_wb ? opa_grp_b : opa_grp_a;

        case (opb_asel)
            2'd0:    opb_grp_a = t_wdata;
            2'd1:    opb_grp_a = (cmd.is_mmx && !cmd.has_mem) ? {48'd0, cmd.gpr_rdata} : cmd.mem_rdata;
            2'd2:    opb_grp_a = rf_rd_b_data;
            default: opb_grp_a = {m_op_b_q[79], m_op_b_q[63] ? norm_e_q[14:0] : 15'd0, norm_sh_b};
        endcase

        begin
            logic signed [17:0] tplo_e;
            logic               tplo_z;
            tplo_e = DOS_ULTIMATE ? tplo_e_q : (mul_exp_q + (mul_norm_exp_inc ? 18'sd1 : 18'sd0));
            tplo_z = (mst_q == M_WAIT_TRANS) && (DOS_ULTIMATE ? tplo_z_q : ((mul_spec_q != 2'd0) || (tplo_e <= 18'sd64)));

            case (opb_bsel)
                2'd0: opb_grp_b = (DOS_ULTIMATE ? (!m_esc_op_q[2]) : (dec_src == SRC_M32FP)) ? mem_cv32 : mem_cv64;
                2'd1: opb_grp_b = tplo_z ? FP80_POS_ZERO :
                                  {(mst_q == M_WAIT_TRANS) ? (rnd_c1 ? ~mul_sign_q : mul_sign_q) : s64_mem_ext[63],
                                   15'd0, neg64_out};
                2'd2: begin
                    if ((mst_q == M_EXEC) && (cls_a == CLS_ZERO || cls_a == CLS_INF))
                        opb_grp_b = {(cls_a == CLS_ZERO), 15'h7FFF, 64'h8000_0000_0000_0000};
                    else
                        opb_grp_b = {fxt_ue_w[17], 15'd0, fxt_ue_mag18, 46'd0};
                end
                default: begin
                    opb_grp_b = {rnd_fp80[79], 12'd0, rnd_fp80[79], rnd_rint_ovf, rnd_exc.pe, rnd_fp80[63:0]};
                end
            endcase
        end

        opb_mux_d = opb_use_alt ? opb_grp_b : opb_grp_a;
    end

    // Block 1: Reset-free datapath & decoded-metadata registers
    wire [63:0] env_opa_w64 = {cmd.env_wdata[31:16],
                               env_lo16_to_s1  ? cmd.env_wdata[31:16] : cmd.env_wdata[15:0],
                               env_lo16_to_s1  ? cmd.env_wdata[15:0]  : cmd.env_wdata[31:16],
                               env_hi16_to_s0  ? cmd.env_wdata[31:16] : cmd.env_wdata[15:0]};
    wire [63:0] opa_sig_in  = (DOS_ULTIMATE && cmd.env_wr_valid) ? env_opa_w64 : opa_mux_d[63:0];

    always_ff @(posedge clk_cpu) begin
        if (opa_hdr_we) m_op_a_q[79:64] <= opa_mux_d[79:64];
        if (DOS_ULTIMATE) begin
            if (opa_sig_we || env_we16[0]) m_op_a_q[15:0]  <= opa_sig_in[15:0];
            if (opa_sig_we || env_we16[1]) m_op_a_q[31:16] <= opa_sig_in[31:16];
            if (opa_sig_we || env_we16[2]) m_op_a_q[47:32] <= opa_sig_in[47:32];
            if (opa_sig_we || env_we16[3]) m_op_a_q[63:48] <= opa_sig_in[63:48];
        end else if (opa_sig_we) begin
            m_op_a_q[63:0] <= opa_mux_d[63:0];
        end else begin
            if (env_we16[0]) m_op_a_q[15:0]  <= env_hi16_to_s0 ? cmd.env_wdata[31:16] : cmd.env_wdata[15:0];
            if (env_we16[1]) m_op_a_q[31:16] <= env_lo16_to_s1 ? cmd.env_wdata[15:0]  : cmd.env_wdata[31:16];
            if (env_we16[2]) m_op_a_q[47:32] <= env_lo16_to_s1 ? cmd.env_wdata[31:16] : cmd.env_wdata[15:0];
            if (env_we16[3]) m_op_a_q[63:48] <= cmd.env_wdata[31:16];
        end

        if (opb_hdr_we) m_op_b_q[79:64] <= opb_mux_d[79:64];
        if (opb_sig_we) m_op_b_q[63:0]  <= opb_mux_d[63:0];

        cls_a_q        <= (DOS_ULTIMATE && (mst_q == M_DEC)) ? rf_rd_a_cls : fp80_classify(m_op_a_q);
        cls_b_q        <= fp80_classify(m_op_b_q);
        mag_b_gt_a_q   <= mag_diff[79];
        mag_a_eq_b_q   <= (m_op_a_q[78:0] == m_op_b_q[78:0]);
        a_is_one_mag_q <= (m_op_a_q[78:0] == 79'h3FFF_8000000000000000);
        a_ge_16447_q   <= (DOS_ULTIMATE && (mst_q == M_DEC)) ? rf_rd_a_ge_16447
                                                             : (m_op_a_q[78:64] >= 15'd16447);

        if (DOS_ULTIMATE && (mst_q == M_WAIT_TRANS) && mul_out_valid && !mul_is_raw_q) begin
            logic signed [17:0] e_pre;
            e_pre       = mul_exp_q + (mul_norm_exp_inc ? 18'sd1 : 18'sd0);
            tplo_tail_q <= mul_prod_out[127] ? mul_prod_out[63:0] : {mul_prod_out[62:0], 1'b0};
            tplo_e_q    <= e_pre;
            tplo_z_q    <= (mul_spec_q != 2'd0) || (e_pre <= 18'sd64);
        end

        div_wb_phys0_q <= div_res_dst_phys;
        div_wb_phys1_q <= div_wb_phys0_q;
        div_wb_phys2_q <= div_wb_phys1_q;
        div_wb_pop0_q  <= div_res_do_pop;
        div_wb_pop1_q  <= div_wb_pop0_q;
        div_wb_pop2_q  <= div_wb_pop1_q;

        if (fmul_meta_latch) begin
            mul_is_raw_q <= tmul_raw_fire;
            mul_spec_q   <= 2'd0;
            mul_exc_q    <= '0;
            if (!tmul_raw_fire) begin
                mul_exc_q.de <= (mst_q != M_WAIT_TRANS) && m_mem_de_q;
                if (m_de_q) begin
                    mul_sign_q   <= m_op_a_q[79] ^ m_op_b_q[79];
                    mul_exp_q    <= m_ea_q + norm_e_q - 18'sd16383;
                    mul_exc_q.de <= 1'b1;
                end else if (any_nan_a || any_nan_b) begin
                    mul_spec_q   <= 2'd3;
                    mul_exc_q.ie <= nan_ab_ie;
                end else if (((cls_a == CLS_ZERO) && (cls_b == CLS_INF)) || ((cls_a == CLS_INF) && (cls_b == CLS_ZERO))) begin
                    mul_spec_q   <= 2'd3;
                    mul_exc_q.ie <= 1'b1;
                end else if ((cls_a == CLS_INF) || (cls_b == CLS_INF)) begin
                    mul_spec_q   <= 2'd2;
                    mul_sign_q   <= m_op_a_q[79] ^ m_op_b_q[79];
                    mul_exc_q.de <= ((mst_q != M_WAIT_TRANS) && m_mem_de_q) || (cls_a == CLS_DENORM) || (cls_b == CLS_DENORM);
                end else if ((cls_a == CLS_ZERO) || (cls_b == CLS_ZERO)) begin
                    mul_spec_q   <= 2'd1;
                    mul_sign_q   <= m_op_a_q[79] ^ m_op_b_q[79];
                    mul_exc_q.de <= ((mst_q != M_WAIT_TRANS) && m_mem_de_q) || (cls_a == CLS_DENORM) || (cls_b == CLS_DENORM);
                end else begin
                    mul_sign_q <= m_op_a_q[79] ^ m_op_b_q[79];
                    mul_exp_q  <= {3'd0, m_op_a_q[78:64]} + {3'd0, m_op_b_q[78:64]} - 18'sd16383;
                end
            end
        end

        pend_fip_q <= cmd.fip;
        pend_fcs_q <= cmd.fcs;
        pend_fdp_q <= cmd.fdp;
        pend_fds_q <= cmd.fds;
        pend_fop_q <= {cmd.esc_op, cmd.modrm};

        if (u_div_req) div_active_phys_q <= u_div_dst;

        if (mst_q == M_IDLE) begin
            m_is_mmx_q     <= cmd.is_mmx;
            m_has_mem_q    <= cmd.has_mem;
            m_mem_conv_q   <= !cmd.is_mmx && cmd.has_mem &&
                              (!cmd.esc_op[0] || (c_reg == 3'd0) || ((cmd.esc_op == 3'd7) && (c_reg == 3'd5)));
            m_mem_fp_q     <= !cmd.esc_op[1];
            m_mem_int_sz_q <= !cmd.esc_op[2] ? 2'd1 : (c_reg[2] ? 2'd2 : 2'd0);
            m_dec_ffree_q  <= !cmd.is_mmx && !cmd.has_mem && ((cmd.esc_op == 3'd5) || (cmd.esc_op == 3'd7)) && (c_reg == 3'd0);
            m_dec_emms_q   <= cmd.is_mmx && !cmd.has_mem && (cmd.mmx_op == 8'h77);
            m_mmx_is_6e_q  <= (cmd.mmx_op == 8'h6E);
            m_esc_op_q     <= cmd.esc_op;
            m_modrm_q      <= cmd.modrm;
            m_mmx_op_q     <= cmd.mmx_op;
            m_mem_sz_q     <= cmd.mem_sz;
            m_imm8_q       <= cmd.imm8;
            if (DOS_ULTIMATE && fire_fast_div && fast_div_rev) begin
                m_rd_a_phys_q <= st_phys_tbl[idle_st_idx];
                m_rd_b_phys_q <= phys_st0;
            end else begin
                m_rd_a_phys_q <= cmd.is_mmx ? rename_tbl[idle_mmx_a] : phys_st0;
                m_rd_b_phys_q <= cmd.is_mmx ? rename_tbl[idle_mmx_b] : st_phys_tbl[idle_st_idx];
            end
            m_rd_b_arch_q  <= top_q + idle_st_idx;
            m_rd_b_st_q    <= idle_st_idx;
            m_st_cwsw_q[0] <= !cmd.is_mmx && cmd.has_mem && (cmd.esc_op == 3'd1) && (c_reg == 3'd7);
            m_st_cwsw_q[1] <= !cmd.is_mmx && ((cmd.has_mem && (cmd.esc_op == 3'd5) && (c_reg == 3'd7)) ||
                                              (!cmd.has_mem && (cmd.esc_op == 3'd7) && (cmd.modrm == 8'hE0)));
        end

        if (mst_q == M_DEC) begin
            norm_cnt_q   <= 6'd63;
            m_fld_snan_q <= m_has_mem_q && (m_esc_op_q[2]
                            ? ((mem_e64 == 11'h7FF) && !mem_m64[51] && (mem_m64[50:0] != 51'd0))
                            : ((mem_e32 == 8'hFF)  && !mem_m32[22] && (mem_m32[21:0] != 22'd0)));
            if (m_is_mmx_q) begin
                m_dst_phys_q <= rf_rd_a_phys;
            end else begin
                m_xop_q       <= dec_xop;
                m_is_rev_q    <= (dec_xop == XOP_FSUBR) || (dec_xop == XOP_FDIVR);
                m_is_fscale_q <= (dec_xop == XOP_FSCALE);
                m_is_fst_q    <= (dec_xop == XOP_FST);
                m_is_fmul_q   <= (dec_xop == XOP_FMUL);
                m_src_q       <= dec_src;
                m_trans_op_q  <= dec_trans_op;
                m_const_q     <= dec_const_sel;
                m_st0_empty_q <= rf_rd_a_empty;
                m_dst_phys_q  <= (dec_xop == XOP_TRANS && dec_trans_op == 4'd10) ? phys_push :
                                 (dec_is_push && dec_xop != XOP_FXTRACT &&
                                  !(dec_xop == XOP_TRANS && (dec_trans_op == 4'd2 || dec_trans_op == 4'd3)))
                                 ? phys_push : (dec_dst_sti ? phys_sti : phys_st0);
                m_st0_phys_q  <= phys_st0;
                m_sti_phys_q  <= phys_sti;
                m_pop_cnt_q   <= dec_pop_cnt;
                m_is_push_q   <= dec_is_push;
                m_is_mem_q    <= (dec_xop == XOP_TRANS && dec_trans_op == 4'd11);
                m_stk_ovf_q   <= stack_ovf;
                m_stk_a_emp_q <= rf_rd_a_empty;
                m_stk_b_emp_q <= rf_rd_b_empty;

                if (dec_xop == XOP_FST && m_has_mem_q && dec_src != SRC_M80FP) begin
                    m_fmt_q    <= (dec_src == SRC_M32FP) ? FMT_SGL32 : FMT_DBL64;
                    m_mem_sz_q <= (dec_src == SRC_M32FP) ? FPU_MEM_32 : FPU_MEM_64;
                end else if (dec_xop == XOP_FIST) begin
                    m_mem_sz_q <= (dec_src == SRC_M16INT) ? FPU_MEM_16 :
                                  (dec_src == SRC_M32INT) ? FPU_MEM_32 : FPU_MEM_64;
                end

                if (dec_has_mem_conv) begin
                    nret_q <= N_MEM_B;
                    if (DOS_ULTIMATE) begin
                        norm_e_q <= m_mem_fp_q ? ((!m_esc_op_q[2]) ? 18'sd16257 : 18'sd15361) : 18'sd16446;
                    end else begin
                        case (dec_src)
                            SRC_M32FP: norm_e_q <= 18'sd16257;
                            SRC_M64FP: norm_e_q <= 18'sd15361;
                            default:   norm_e_q <= 18'sd16446;
                        endcase
                    end
                end
            end
        end else if (mst_q == M_NORM) begin
            if (!norm_done) begin
                logic signed [17:0] e_nxt;
                e_nxt            = norm_e_q - $signed({12'd0, norm_sh});
                norm_e_q         <= e_nxt;
                norm_tplo_le1_q  <= (e_nxt <= 18'sd1);
                norm_tplo_gt16_q <= (e_nxt >  18'sd16);
                norm_cnt_q       <= norm_cnt_q - norm_sh;
            end else begin
                norm_cnt_q <= 6'd63;
                case (nret_q)
                    N_FMUL_A, N_TMUL_A: begin
                        m_ea_q <= norm_e_q;
                        if (cls_b == CLS_DENORM) begin
                            norm_e_q <= 18'sd1;
                            nret_q   <= (nret_q == N_TMUL_A) ? N_TMUL_B : N_FMUL_B;
                        end else begin
                            norm_e_q <= {3'd0, m_op_b_q[78:64]};
                        end
                    end
                    N_FST_A, N_FSC_A: begin
                        m_ea_q <= norm_e_q;
                        if (DOS_ULTIMATE) begin
                            m_fsc_exp_q <= m_rint_big_q
                                           ? (norm_e_q + (m_rint_sgn_q ? -18'sd65536 : 18'sd65536))
                                           : (m_rint_sgn_q ? (norm_e_q - $signed({1'b0, m_op_b_q[16:0]}))
                                                           : (norm_e_q + $signed({1'b0, m_op_b_q[16:0]})));
                        end
                    end
                    N_FXT_A: begin
                        norm_e_q <= 18'sd16400;
                        nret_q   <= N_FXT_E;
                    end
                    default: ;
                endcase
            end
        end else if (mst_q == M_EXEC) begin
            norm_cnt_q <= 6'd63;
            if (m_stk_fault_q) begin
                if (fcw_q[0]) begin
                    if (m_xop_q == XOP_FXCH && m_stk_a_emp_q && m_stk_b_emp_q) begin
                        m_stk_a_emp_q <= 1'b0;
                    end else if (((m_xop_q == XOP_FCOM || m_xop_q == XOP_FUCOM) && m_pop_cnt_q == 2'd2) ||
                                 (!m_stk_ovf_q && m_xop_q != XOP_FXCH && m_xop_q != XOP_FCOM && m_xop_q != XOP_FUCOM &&
                                  m_xop_q != XOP_FTST && !stk_is_masked_mem && m_pop_cnt_q == 2'd1 && m_dst_phys_q != m_st0_phys_q)) begin
                        m_dst_phys_q    <= (m_pop_cnt_q == 2'd2) ? m_sti_phys_q : m_st0_phys_q;
                        m_pop_on_done_q <= 1'b1;
                    end
                end
            end else begin
                case (m_xop_q)
                    XOP_FLD_CONST: m_pop_on_done_q <= 1'b0;
                    XOP_FCOM, XOP_FUCOM: if (m_pop_cnt_q == 2'd2) begin
                        m_dst_phys_q <= m_sti_phys_q; m_pop_on_done_q <= 1'b1;
                    end
                    XOP_FMUL: if (!m_de_q && fmul_has_den) begin
                        norm_e_q <= 18'sd1;
                        if (cls_a == CLS_DENORM) begin
                            nret_q <= N_FMUL_A;
                        end else begin
                            m_ea_q <= {3'd0, m_op_a_q[78:64]};
                            nret_q <= N_FMUL_B;
                        end
                    end
                    XOP_FST: if (m_has_mem_q && (m_src_q != SRC_M80FP) && !m_de_q && (cls_a == CLS_DENORM)) begin
                        norm_e_q <= 18'sd1; nret_q <= N_FST_A;
                    end
                    XOP_FSCALE: begin
                        m_fsc_spec_q <= 2'd0; m_fsc_ie_q <= 1'b0; m_fsc_sgn_q <= m_op_a_q[79];
                        if (any_nan_a || any_nan_b) begin
                            m_fsc_spec_q <= 2'd3; m_fsc_ie_q <= nan_ab_ie;
                        end else if (((cls_a == CLS_INF) && (cls_b == CLS_INF) && m_op_b_q[79]) ||
                                     ((cls_a == CLS_ZERO) && (cls_b == CLS_INF) && !m_op_b_q[79])) begin
                            m_fsc_spec_q <= 2'd3; m_fsc_ie_q <= 1'b1;
                        end else if ((cls_a == CLS_ZERO) || ((cls_b == CLS_INF) && m_op_b_q[79])) begin
                            m_fsc_spec_q <= 2'd1;
                        end else if ((cls_a == CLS_INF) || ((cls_b == CLS_INF) && !m_op_b_q[79])) begin
                            m_fsc_spec_q <= 2'd2;
                        end else begin
                            m_ea_q <= {3'd0, m_op_a_q[78:64]};
                        end
                    end
                    XOP_FXTRACT: begin
                        if (m_de_q || any_nan_a) begin
                            m_pop_on_done_q <= 1'b0;
                        end else if (cls_a == CLS_DENORM) begin
                            norm_e_q <= 18'sd1; nret_q <= N_FXT_A;
                        end else if (cls_a != CLS_ZERO && cls_a != CLS_INF) begin
                            norm_e_q <= 18'sd16400; nret_q <= N_FXT_E;
                        end
                    end
                    default: ;
                endcase
            end
        end else if ((mst_q == M_WAIT_RINT) && (rnd_t2_q == RT_USER_RINT)) begin
            logic r_big;
            r_big        = rnd_rint_ovf || (|rnd_fp80[63:17]) || (rnd_fp80[16] && (|rnd_fp80[15:0]));
            norm_cnt_q   <= 6'd63;
            m_rint_sgn_q <= rnd_fp80[79];
            m_rint_ovf_q <= rnd_rint_ovf;
            m_rint_big_q <= r_big;
            if (DOS_ULTIMATE) begin
                m_fsc_exp_q <= r_big
                               ? (m_ea_q + (rnd_fp80[79] ? -18'sd65536 : 18'sd65536))
                               : (rnd_fp80[79] ? (m_ea_q - $signed({1'b0, rnd_fp80[16:0]}))
                                               : (m_ea_q + $signed({1'b0, rnd_fp80[16:0]})));
            end
            if ((m_xop_q == XOP_FRNDINT) && !rnd_rint_ovf) begin
                norm_e_q <= 18'sd16446; nret_q <= N_FRND;
            end else if ((m_xop_q == XOP_FSCALE) && (cls_a == CLS_DENORM)) begin
                norm_e_q <= 18'sd1; nret_q <= N_FSC_A;
            end
        end else if ((mst_q == M_WAIT_RND) && (rnd_t2_q == RT_USER_REG)) begin
            if ((m_pop_cnt_q == 2'd1) && (m_dst_phys_q != m_st0_phys_q)) begin
                m_dst_phys_q <= m_st0_phys_q; m_pop_on_done_q <= 1'b1;
            end
        end else if (mst_q == M_WAIT_TRANS) begin
            norm_cnt_q <= 6'd63;
            if ((t_mul_req && !t_mul_raw) && fmul_has_den) begin
                norm_e_q <= 18'sd1;
                if (cls_a == CLS_DENORM) begin
                    nret_q <= N_TMUL_A;
                end else begin
                    m_ea_q <= {3'd0, m_op_a_q[78:64]};
                    nret_q <= N_TMUL_B;
                end
            end else if (t_mul_hi_done && t_want_tplo) begin
                logic signed [17:0] e_eff, e_tplo;
                e_eff            = DOS_ULTIMATE ? tplo_e_q : (mul_exp_q + (mul_norm_exp_inc ? 18'sd1 : 18'sd0));
                e_tplo           = e_eff - 18'sd64;
                norm_e_q         <= e_tplo;
                norm_tplo_le1_q  <= (e_tplo <= 18'sd1);
                norm_tplo_gt16_q <= (e_tplo >  18'sd16);
                nret_q           <= N_TPLO;
            end else if (trans_done && !m_is_mem_q) begin
                if (trans_has_res1 && !trans_no_write) begin
                    m_pop_on_done_q <= 1'b0;
                end else if ((m_pop_cnt_q == 2'd1) && (m_dst_phys_q != m_st0_phys_q) && !trans_no_write) begin
                    m_dst_phys_q <= m_st0_phys_q; m_pop_on_done_q <= 1'b1;
                end
            end
        end else if (mst_q == M_PUSH2) begin
            m_pop_on_done_q <= 1'b0;
        end
    end

    // Shared FCOM / FUCOM / FTST / FXAM condition code computation (reuses mag_b_gt_a & mag_a_eq_b)
    logic [3:0] fxam_cc, fcom_cc;
    logic       fcom_ie, fcom_de;
    always_comb begin
        if (m_st0_empty_q) fxam_cc = {1'b1, 1'b0, m_op_a_q[79], 1'b1};
        else case (cls_a)
            CLS_QNAN, CLS_SNAN: fxam_cc = {1'b0, 1'b0, m_op_a_q[79], 1'b1};
            CLS_NORMAL:         fxam_cc = {1'b0, 1'b1, m_op_a_q[79], 1'b0};
            CLS_INF:            fxam_cc = {1'b0, 1'b1, m_op_a_q[79], 1'b1};
            CLS_ZERO:           fxam_cc = {1'b1, 1'b0, m_op_a_q[79], 1'b0};
            CLS_DENORM:         fxam_cc = {1'b1, 1'b1, m_op_a_q[79], 1'b0};
            default:            fxam_cc = {1'b0, 1'b0, m_op_a_q[79], 1'b0};
        endcase

        fcom_ie = 1'b0; fcom_de = 1'b0;
        if (m_xop_q == XOP_FTST) begin
            if (any_nan_a) begin
                fcom_cc = 4'b1101; fcom_ie = 1'b1;
            end else if (cls_a == CLS_ZERO) begin
                fcom_cc = 4'b1000;
            end else begin
                fcom_de = (cls_a == CLS_DENORM);
                fcom_cc = m_op_a_q[79] ? 4'b0001 : 4'b0000;
            end
        end else if (any_nan_a || any_nan_b) begin
            fcom_cc = 4'b1101;
            fcom_ie = (m_xop_q != XOP_FUCOM) || (cls_a == CLS_SNAN) || (cls_b == CLS_SNAN) ||
                      (cls_a == CLS_UNSUP) || (cls_b == CLS_UNSUP);
        end else begin
            fcom_de = (cls_a == CLS_DENORM) || (cls_b == CLS_DENORM);
            if ((cls_a == CLS_ZERO) && (cls_b == CLS_ZERO)) fcom_cc = 4'b1000;
            else if (m_op_a_q[79] != m_op_b_q[79])          fcom_cc = m_op_a_q[79] ? 4'b0001 : 4'b0000;
            else if (mag_a_eq_b)                            fcom_cc = 4'b1000;
            else                                            fcom_cc = (mag_b_gt_a ^ m_op_a_q[79]) ? 4'b0001 : 4'b0000;
        end
    end

    // Block 2: Single SCLR Architectural x87 State (rst || rf_fninit)
    wire arch_rst = rst || rf_fninit;
    always_ff @(posedge clk_cpu) begin
        if (arch_rst) begin
            fcw_q            <= 16'h037F;
            fsw_exc_q        <= 7'd0;
            fsw_cc_q         <= 4'd0;
            fip_q            <= 32'd0;
            fcs_q            <= 16'd0;
            fdp_q            <= 32'd0;
            fds_q            <= 16'd0;
            fop_q            <= 11'd0;
            fsave_pend_q     <= 1'b0;
            fstenv_pend_q    <= 1'b0;
            env_rd_saw_end_q <= 1'b0;
            env_rd_saw_env_q <= 1'b0;
        end else begin
            if (cmd.env_rd_valid) begin
                if (cmd.env_idx == env_last_idx)    env_rd_saw_end_q <= 1'b1;
                if (cmd.env_idx == env_hdr_last_idx) begin
                    if (fstenv_pend_q) begin fcw_q[5:0] <= 6'h3F; fstenv_pend_q <= 1'b0; env_rd_saw_env_q <= 1'b0; end
                    else env_rd_saw_env_q <= 1'b1;
                end
            end

            if (cmd.env_wr_valid) begin
                if (cmd.env_mode_32) begin
                    case (cmd.env_idx)
                        5'd0: fcw_q <= {3'b000, cmd.env_wdata[12:8], 2'b01, cmd.env_wdata[5:0]};
                        5'd1: begin fsw_exc_q <= cmd.env_wdata[6:0]; fsw_cc_q <= {cmd.env_wdata[14], cmd.env_wdata[10:8]}; end
                        5'd3: if (cmd.env_prot_mode) fip_q <= cmd.env_wdata; else fip_q[15:0] <= cmd.env_wdata[15:0];
                        5'd4: if (cmd.env_prot_mode) begin fcs_q <= cmd.env_wdata[15:0]; fop_q <= cmd.env_wdata[26:16]; end
                              else begin fop_q <= cmd.env_wdata[10:0]; fip_q[31:16] <= cmd.env_wdata[27:12]; end
                        5'd5: if (cmd.env_prot_mode) fdp_q <= cmd.env_wdata; else fdp_q[15:0] <= cmd.env_wdata[15:0];
                        5'd6: if (cmd.env_prot_mode) fds_q <= cmd.env_wdata[15:0]; else fdp_q[31:16] <= cmd.env_wdata[27:12];
                        default: ;
                    endcase
                end else begin
                    case (cmd.env_idx)
                        5'd0: begin
                            fcw_q     <= {3'b000, cmd.env_wdata[12:8], 2'b01, cmd.env_wdata[5:0]};
                            fsw_exc_q <= cmd.env_wdata[22:16]; fsw_cc_q <= {cmd.env_wdata[30], cmd.env_wdata[26:24]};
                        end
                        5'd1: fip_q[15:0] <= cmd.env_wdata[31:16];
                        5'd2: begin
                            fdp_q[15:0] <= cmd.env_wdata[31:16];
                            if (cmd.env_prot_mode) fcs_q <= cmd.env_wdata[15:0];
                            else begin fop_q <= cmd.env_wdata[10:0]; fip_q[19:16] <= cmd.env_wdata[15:12]; end
                        end
                        5'd3: if (cmd.env_prot_mode) fds_q <= cmd.env_wdata[15:0]; else fdp_q[19:16] <= cmd.env_wdata[15:12];
                        default: ;
                    endcase
                end
            end

            if (!cmd.flush) begin
                if (!cmd.env_wr_valid && pend_ptr_we_q) begin
                    fip_q <= pend_fip_q; fcs_q <= pend_fcs_q;
                    fdp_q <= pend_fdp_q; fds_q <= pend_fds_q;
                    fop_q <= pend_fop_q;
                end

                if (div_wb_now) begin
                    fsw_exc_q[5:0] <= fsw_exc_q[5:0] | rnd_exc;
                    fsw_cc_q[1]    <= rnd_c1;
                end

                case (mst_q)
                    M_IDLE: if (issue_now && !cmd.is_fwait && fire_fast_fxch) begin
                        fsw_cc_q[1] <= 1'b0;
                    end

                    M_DEC: if (!m_is_mmx_q && !(stack_ovf || stack_unf)) begin
                        case (dec_xop)
                            XOP_FDECSTP, XOP_FINCSTP: fsw_cc_q[1] <= 1'b0;
                            XOP_FLDCW:   fcw_q <= {3'b000, m_op_b_q[12:8], 2'b01, m_op_b_q[5:0]};
                            XOP_FNCLEX:  fsw_exc_q <= 7'd0;
                            XOP_FNSTENV: if (env_rd_saw_env_q) begin fcw_q[5:0] <= 6'h3F; env_rd_saw_env_q <= 1'b0; end
                                         else fstenv_pend_q <= 1'b1;
                            XOP_FNSAVE:  fsave_pend_q <= 1'b1;
                            default: ;
                        endcase
                    end

                    M_EXEC: begin
                        if (m_stk_fault_q) begin
                            fsw_exc_q[0] <= 1'b1; fsw_exc_q[6] <= 1'b1; fsw_cc_q[1] <= m_stk_ovf_q;
                            if ((m_xop_q == XOP_FCOM) || (m_xop_q == XOP_FUCOM) || (m_xop_q == XOP_FTST)) begin
                                fsw_cc_q <= 4'b1101;
                            end
                        end else begin
                            case (m_xop_q)
                                XOP_FXCH, XOP_FLD_CONST, XOP_FCHS, XOP_FABS: fsw_cc_q[1] <= 1'b0;
                                XOP_FLD, XOP_FILD: begin
                                    if (m_mem_de_q) fsw_exc_q[1] <= 1'b1;
                                    if ((m_xop_q == XOP_FLD) && (m_src_q != SRC_REG) && (m_src_q != SRC_M80FP) &&
                                        (DOS_ULTIMATE ? m_fld_snan_q : (cls_b == CLS_SNAN)))
                                        fsw_exc_q[0] <= 1'b1;
                                    fsw_cc_q[1] <= 1'b0;
                                end
                                XOP_FST: if (!m_has_mem_q || (m_src_q == SRC_M80FP)) fsw_cc_q[1] <= 1'b0;
                                XOP_FXAM: fsw_cc_q <= fxam_cc;
                                XOP_FCOM, XOP_FUCOM, XOP_FTST: begin
                                    fsw_cc_q     <= fcom_cc;
                                    fsw_exc_q[0] <= fsw_exc_q[0] | fcom_ie;
                                    fsw_exc_q[1] <= fsw_exc_q[1] | fcom_de | m_mem_de_q;
                                end
                                XOP_FADD, XOP_FSUB, XOP_FSUBR,
                                XOP_FDIV, XOP_FDIVR, XOP_FSQRT: if (m_mem_de_q) fsw_exc_q[1] <= 1'b1;
                                XOP_FMUL: if (m_de_q || m_mem_de_q) fsw_exc_q[1] <= 1'b1;
                                XOP_FRNDINT: if (!m_de_q && frnd_fast) begin
                                    fsw_cc_q[1] <= 1'b0;
                                    if ((cls_a == CLS_SNAN) || (cls_a == CLS_UNSUP)) fsw_exc_q[0] <= 1'b1;
                                end
                                XOP_FXTRACT: if (!m_de_q) begin
                                    fsw_cc_q[1] <= 1'b0;
                                    if (any_nan_a && ((cls_a == CLS_SNAN) || (cls_a == CLS_UNSUP))) fsw_exc_q[0] <= 1'b1;
                                    else if (cls_a == CLS_ZERO)   fsw_exc_q[2] <= 1'b1;
                                    else if (cls_a == CLS_DENORM) fsw_exc_q[1] <= 1'b1;
                                end
                                default: ;
                            endcase
                        end
                    end

                    M_WAIT_RINT: if (rnd_t2_q == RT_USER_RINT) begin
                        if (m_xop_q == XOP_FIST) begin
                            if (fist_oor) begin fsw_exc_q[0] <= 1'b1; fsw_cc_q[1] <= 1'b0; end
                            else          begin fsw_exc_q[5] <= fsw_exc_q[5] | rnd_exc.pe; fsw_cc_q[1] <= rnd_c1; end
                        end else if (m_xop_q == XOP_FRNDINT) begin
                            if (cls_a == CLS_DENORM) fsw_exc_q[1] <= 1'b1;
                            fsw_exc_q[5] <= fsw_exc_q[5] | rnd_exc.pe;
                            fsw_cc_q[1]  <= rnd_c1;
                        end
                    end

                    M_WAIT_RND: if ((rnd_t2_q == RT_USER_REG) || (rnd_t2_q == RT_USER_FST)) begin
                        fsw_exc_q[5:0] <= fsw_exc_q[5:0] | rnd_exc;
                        fsw_cc_q[1]    <= rnd_c1;
                    end

                    M_WAIT_TRANS: if (trans_done) begin
                        fsw_exc_q[5:0] <= fsw_exc_q[5:0] | trans_exc;
                        if (trans_cc_we) fsw_cc_q <= trans_cc_val;
                    end

                    default: ;
                endcase
            end
        end
    end

    // Block 3: Single SCLR Pipeline FSM & Handshake Control (rst || cmd.fninit_rst || cmd.flush)
    wire pipe_rst = rst || cmd.fninit_rst || cmd.flush;
    always_ff @(posedge clk_cpu) begin
        if (pipe_rst) begin
            mst_q           <= M_IDLE;
            rnd_t0_q        <= RT_NONE;
            rnd_t1_q        <= RT_NONE;
            rnd_t2_q        <= RT_NONE;
            tmul_pend_q     <= 1'b0;
            tp_done_q       <= 1'b0;
            m_stk_fault_q   <= 1'b0;
            m_de_q          <= 1'b0;
            m_mem_de_q      <= 1'b0;
            m_early_acked_q <= 1'b0;
            fast_div_rd_q   <= 1'b0;
            wb_valid_q      <= 1'b0;
            wb_mem_we_q   <= 1'b0;
            wb_gpr_we_q   <= 1'b0;
            wb_cc_we_q    <= 1'b0;
            wb_mem_sz_q   <= FPU_MEM_32;
            wb_cc_q       <= 4'd0;
            fault_ud_q    <= 1'b0;
            fault_nm_q    <= 1'b0;
            fault_mf_q    <= 1'b0;
            pend_ptr_we_q <= 1'b0;
        end else begin
            wb_valid_q    <= 1'b0;
            wb_mem_we_q   <= 1'b0;
            wb_gpr_we_q   <= 1'b0;
            wb_cc_we_q    <= 1'b0;
            fault_ud_q    <= 1'b0;
            fault_nm_q    <= 1'b0;
            fault_mf_q    <= 1'b0;
            tp_done_q     <= 1'b0;
            fast_div_rd_q <= DOS_ULTIMATE ? fast_div_go : ((mst_q == M_IDLE) && issue_now && fire_fast_div);
            pend_ptr_we_q <= (mst_q == M_IDLE) && issue_now && !cmd.is_fwait && !cmd.is_mmx && !cmd_is_ctrl;

            rnd_t0_q <= rnd_req_valid ? rnd_req_tag : RT_NONE;
            rnd_t1_q <= rnd_t0_q;
            rnd_t2_q <= rnd_t1_q;

            if ((mst_q == M_IDLE) && cmd.valid && (cmd_fault_ud || cmd_fault_nm || cmd_fault_mf)) begin
                fault_ud_q <= cmd_fault_ud;
                fault_nm_q <= cmd_fault_nm;
                fault_mf_q <= cmd_fault_mf;
            end

            if (div_wb_now && (mst_q == M_IDLE) && !(issue_now && !cmd.is_fwait && !fire_fast_fxch)) wb_valid_q <= 1'b1;

            case (mst_q)
                M_IDLE: if (issue_now) begin
                    m_early_acked_q <= cmd_early_ack;
                    if (cmd.is_fwait || fire_fast_fxch || cmd_early_ack) wb_valid_q <= 1'b1;
                    if (!cmd.is_fwait && !fire_fast_fxch && !fire_fast_div) mst_q <= M_DEC;
                end

                M_DEC: begin
                    m_de_q     <= 1'b0;
                    m_mem_de_q <= 1'b0;
                    if (m_is_mmx_q) begin
                        if (mmx_dec_emms) begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end
                        else                    mst_q      <= M_MMX_EXEC;
                    end else if (stack_ovf || stack_unf) begin
                        m_stk_fault_q <= 1'b1;
                        mst_q         <= M_EXEC;
                    end else begin
                        m_stk_fault_q <= 1'b0;
                        if (dec_has_mem_conv) begin
                            case (dec_src)
                                SRC_M32FP: if (mem_den32) begin m_mem_de_q <= 1'b1; mst_q <= M_NORM; end
                                           else           mst_q <= dec_skip_prep ? M_EXEC : M_PREP;
                                SRC_M64FP: if (mem_den64) begin m_mem_de_q <= 1'b1; mst_q <= M_NORM; end
                                           else           mst_q <= dec_skip_prep ? M_EXEC : M_PREP;
                                default:   mst_q <= M_NORM;
                            endcase
                        end else begin
                            case (dec_xop)
                                XOP_NOP, XOP_FFREE, XOP_FLDENV, XOP_FRSTOR,
                                XOP_FDECSTP, XOP_FINCSTP, XOP_FLDCW, XOP_FNCLEX,
                                XOP_FNINIT, XOP_FNSTENV, XOP_FNSAVE: begin
                                    wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                                end
                                XOP_FNSTCW, XOP_FNSTSW_M: begin
                                    wb_valid_q <= 1'b1; wb_mem_we_q <= 1'b1; wb_mem_sz_q <= FPU_MEM_16; mst_q <= M_IDLE;
                                end
                                XOP_FNSTSW_AX: begin
                                    wb_valid_q <= 1'b1; wb_gpr_we_q <= 1'b1; mst_q <= M_IDLE;
                                end
                                XOP_FXCH, XOP_FCHS, XOP_FABS: mst_q <= M_EXEC;
                                XOP_FLD: mst_q <= (DOS_ULTIMATE || !m_has_mem_q || (dec_src == SRC_M80FP)) ? M_EXEC : M_PREP;
                                XOP_FST: mst_q <= (DOS_ULTIMATE || !m_has_mem_q || (dec_src == SRC_M80FP)) ? M_EXEC : M_PREP;
                                default: mst_q <= dec_skip_prep ? M_EXEC : M_PREP;
                            endcase
                        end
                    end
                end

                M_PREP: mst_q <= M_EXEC;

                M_NORM: if (norm_done) begin
                    case (nret_q)
                        N_MEM_B: mst_q <= ((m_xop_q == XOP_FILD) ||
                                           (DOS_ULTIMATE && ((m_xop_q == XOP_FLD) ||
                                                             (m_xop_q == XOP_FADD) || (m_xop_q == XOP_FSUB)  || (m_xop_q == XOP_FSUBR) ||
                                                             (m_xop_q == XOP_FDIV) || (m_xop_q == XOP_FDIVR))))
                                          ? M_EXEC : M_PREP;
                        N_FMUL_A, N_TMUL_A: if (cls_b != CLS_DENORM) begin
                            m_de_q <= 1'b1; mst_q <= (nret_q == N_TMUL_A) ? M_WAIT_TRANS : M_EXEC;
                        end
                        N_FMUL_B, N_TMUL_B: begin
                            m_de_q <= 1'b1; mst_q <= (nret_q == N_TMUL_B) ? M_WAIT_TRANS : M_EXEC;
                        end
                        N_FST_A, N_FXT_E, N_FRND: begin m_de_q <= 1'b1; mst_q <= M_PREP; end
                        N_FSC_A: begin m_de_q <= 1'b1; mst_q <= M_FSCALE_GO; end
                        N_FXT_A: ;
                        N_TPLO:  begin tp_done_q <= 1'b1; mst_q <= M_WAIT_TRANS; end
                        default: mst_q <= M_IDLE;
                    endcase
                end

                M_EXEC: begin
                    if (m_stk_fault_q) begin
                        m_stk_fault_q <= 1'b0;
                        if ((m_xop_q == XOP_FCOM) || (m_xop_q == XOP_FUCOM) || (m_xop_q == XOP_FTST)) begin
                            wb_cc_we_q <= !m_early_acked_q; wb_cc_q <= 4'b1101;
                            if (fcw_q[0] && (m_pop_cnt_q == 2'd2)) mst_q <= M_PUSH2;
                            else begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end
                        end else if (fcw_q[0]) begin
                            if (m_xop_q == XOP_FXCH && m_stk_a_emp_q && m_stk_b_emp_q) begin
                                m_stk_fault_q <= 1'b1;
                            end else if (stk_is_masked_mem) begin
                                if (m_xop_q == XOP_FST && m_src_q == SRC_M80FP) begin
                                    wb_valid_q <= 1'b1; wb_mem_we_q <= 1'b1; wb_mem_sz_q <= FPU_MEM_80; mst_q <= M_IDLE;
                                end
                            end else if (!DOS_ULTIMATE && !m_stk_ovf_q && (m_xop_q != XOP_FXCH) &&
                                         (m_pop_cnt_q == 2'd1) && (m_dst_phys_q != m_st0_phys_q)) begin
                                mst_q <= M_PUSH2;
                            end else begin
                                wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                            end
                        end else begin
                            wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                        end
                    end else begin
                        case (m_xop_q)
                            XOP_FXCH, XOP_FLD, XOP_FILD, XOP_FLD_CONST, XOP_FCHS, XOP_FABS: begin
                                wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                            end
                            XOP_FXAM: begin
                                wb_cc_we_q <= !m_early_acked_q; wb_cc_q <= fxam_cc;
                                wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                            end
                            XOP_FCOM, XOP_FUCOM, XOP_FTST: begin
                                wb_cc_we_q <= !m_early_acked_q; wb_cc_q <= fcom_cc;
                                if (m_pop_cnt_q == 2'd2) mst_q <= M_PUSH2;
                                else begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end
                            end
                            XOP_FADD, XOP_FSUB, XOP_FSUBR: mst_q <= M_WAIT_RND;
                            XOP_FMUL: mst_q <= (!m_de_q && fmul_has_den) ? M_NORM : M_WAIT_RND;
                            XOP_FDIV, XOP_FDIVR, XOP_FSQRT: mst_q <= M_IDLE;
                            XOP_FST: begin
                                if (!m_has_mem_q) begin
                                    wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                                end else if (m_src_q == SRC_M80FP) begin
                                    wb_valid_q <= 1'b1; wb_mem_we_q <= 1'b1; wb_mem_sz_q <= FPU_MEM_80; mst_q <= M_IDLE;
                                end else begin
                                    mst_q <= (!m_de_q && (cls_a == CLS_DENORM)) ? M_NORM : M_WAIT_RND;
                                end
                            end
                            XOP_FSCALE: begin
                                if (any_nan_a || any_nan_b || cls_a == CLS_INF || cls_b == CLS_INF || cls_a == CLS_ZERO) begin
                                    if (!(any_nan_a || any_nan_b) &&
                                        !(((cls_a == CLS_INF) && (cls_b == CLS_INF) && m_op_b_q[79]) ||
                                          ((cls_a == CLS_ZERO) && (cls_b == CLS_INF) && !m_op_b_q[79]))) begin
                                        m_de_q <= (cls_b == CLS_DENORM);
                                    end
                                    mst_q <= M_FSCALE_GO;
                                end else begin
                                    m_de_q <= (cls_b == CLS_DENORM);
                                    mst_q  <= M_WAIT_RINT;
                                end
                            end
                            XOP_FIST:  mst_q <= M_WAIT_RINT;
                            XOP_TRANS: begin m_de_q <= 1'b0; mst_q <= m_is_mem_q ? M_WAIT_RINT : M_WAIT_TRANS; end
                            XOP_FRNDINT: begin
                                if (m_de_q || frnd_fast) begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end
                                else                           mst_q      <= M_WAIT_RINT;
                            end
                            XOP_FXTRACT: begin
                                if (m_de_q || any_nan_a)                mst_q  <= M_PUSH2;
                                else if (cls_a == CLS_ZERO || cls_a == CLS_INF) m_de_q <= 1'b1;
                                else                                    mst_q  <= M_NORM;
                            end
                            default: begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end
                        endcase
                    end
                end

                M_WAIT_RINT: if (rnd_t2_q == RT_USER_RINT) begin
                    if (m_xop_q == XOP_FIST) begin
                        wb_valid_q <= 1'b1; wb_mem_we_q <= 1'b1; wb_mem_sz_q <= m_mem_sz_q; mst_q <= M_IDLE;
                    end else if (m_xop_q == XOP_FRNDINT) begin
                        if (rnd_rint_ovf) begin
                            wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                        end else begin
                            mst_q <= M_NORM;
                        end
                    end else if (m_xop_q == XOP_FSCALE) begin
                        mst_q <= (cls_a == CLS_DENORM) ? M_NORM : M_FSCALE_GO;
                    end else begin
                        m_de_q <= 1'b0; mst_q <= M_WAIT_TRANS;
                    end
                end

                M_FSCALE_GO: mst_q <= M_WAIT_RND;

                M_WAIT_RND: begin
                    if (rnd_t2_q == RT_USER_REG) begin
                        if (!DOS_ULTIMATE && (m_pop_cnt_q == 2'd1) && (m_dst_phys_q != m_st0_phys_q)) mst_q <= M_PUSH2;
                        else begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end
                    end else if (rnd_t2_q == RT_USER_FST) begin
                        wb_valid_q <= 1'b1; wb_mem_we_q <= 1'b1; wb_mem_sz_q <= m_mem_sz_q; mst_q <= M_IDLE;
                    end
                end

                M_WAIT_TRANS: begin
                    if ((t_mul_req && !t_mul_raw) && fmul_has_den) begin
                        tmul_pend_q <= 1'b1; mst_q <= M_NORM;
                    end else if (tmul_pend_q && m_de_q) begin
                        tmul_pend_q <= 1'b0; m_de_q <= 1'b0;
                    end

                    if (t_mul_hi_done && t_want_tplo) begin
                        logic signed [17:0] e_eff;
                        e_eff = DOS_ULTIMATE ? tplo_e_q : (mul_exp_q + (mul_norm_exp_inc ? 18'sd1 : 18'sd0));
                        if ((DOS_ULTIMATE ? tplo_z_q : ((mul_spec_q != 2'd0) || (e_eff <= 18'sd64))) || neg64_out[63])
                            tp_done_q <= 1'b1;
                        else
                            mst_q <= M_NORM;
                    end

                    if (trans_done) begin
                        if (trans_cc_we) begin wb_cc_we_q <= !m_early_acked_q; wb_cc_q <= trans_cc_val; end
                        if (m_is_mem_q) begin
                            wb_valid_q <= 1'b1; wb_mem_we_q <= 1'b1; wb_mem_sz_q <= FPU_MEM_80; mst_q <= M_IDLE;
                        end else if (trans_has_res1 && !trans_no_write) begin
                            mst_q <= M_PUSH2;
                        end else if (!DOS_ULTIMATE && (m_pop_cnt_q == 2'd1) && (m_dst_phys_q != m_st0_phys_q) && !trans_no_write) begin
                            mst_q <= M_PUSH2;
                        end else begin
                            wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                        end
                    end
                end

                M_PUSH2: begin wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE; end

                M_MMX_EXEC: mst_q <= M_MMX_MUL;

                M_MMX_MUL: if (mmx_mul_valid_q) begin
                    wb_valid_q <= !m_early_acked_q; mst_q <= M_IDLE;
                    if (mmx_ex_wr_mem_q) begin
                        wb_mem_we_q <= 1'b1; wb_mem_sz_q <= mmx_ex_sz64_q ? FPU_MEM_64 : FPU_MEM_32;
                    end else if (mmx_ex_wr_gpr_q) begin
                        wb_gpr_we_q <= 1'b1;
                    end
                end

                default: mst_q <= M_IDLE;
            endcase
        end
    end

    // Output Response Struct
    always_comb begin
        rsp              = fpu_rsp_idle();
        rsp.ready        = can_accept;
        rsp.busy         = main_busy || div_user_busy || trans_busy;
        rsp.fwait_stall  = ((mst_q == M_IDLE) && cmd.valid && cmd.is_fwait && div_user_busy) ||
                           (main_busy && cmd.valid && cmd.is_fwait) || cmd_ignne_stall;
        rsp.wb_valid     = wb_valid_q;
        rsp.wb_mem_we    = wb_mem_we_q;
        rsp.wb_mem_sz    = wb_mem_sz_q;
        rsp.wb_wdata     = m_op_a_q;
        rsp.wb_gpr_we    = wb_gpr_we_q;
        rsp.wb_gpr_wdata = m_op_a_q[31:0];
        rsp.wb_cc_we     = wb_cc_we_q;
        rsp.wb_c3c2c1c0  = wb_cc_q;
        rsp.env_rdata    = env_rdata_comb;
        rsp.ferr_n       = ~fsw_es;
        rsp.fault_ud     = fault_ud_q;
        rsp.fault_nm     = fault_nm_q;
        rsp.fault_mf     = fault_mf_q;
    end

endmodule
