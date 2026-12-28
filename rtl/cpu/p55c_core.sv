// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Intel Pentium MMX (P55C) in-order single-issue integer core:
//   F1 -> F2A -> F2B -> D1A -> D1B -> D2 -> A1 -> M1 -> M2 -> EX -> WB
// Features: 16 KB 4-way L1I, 16 KB 4-way WB L1D, 32-entry M10K ITLB,
// 64-entry 4-way M10K DTLB, 4 MB CR4.PSE hardware PTW, 256-entry M10K BTB /
// 2-bit gselect BHT / 16-entry RAS, 2K x 64 M10K uROM, 0-cycle load-use latency,
// full Real / 16+32-bit PMode / V86+VME+PVI / SMM Rev 0x0002_0000 / x87+MMX handshake.
// Reference: Intel Pentium Processor Family Developer's Manual (241428 / 243192).

module p55c_core
    import host_bus_pkg::*, p55c_fpu_mmx_pkg::*, cpu_p55c_pkg::*;
#(
    parameter bit ALIGN_IO_BUS = 1'b0,
    parameter bit DOS_ULTIMATE = 1'b0,
    parameter int L1I_SIZE_KB  = 16,
    parameter int L1D_SIZE_KB  = 16,
    parameter int BTB_ENTRIES  = 512
) (
    input  logic          clk_cpu,
    input  logic          rst,
    input  logic [2:0]    cfg_cpu_throttle,
    output host_req_t     host_req,
    input  host_rsp_t     host_rsp,
    input  snoop_req_t    snoop_req,
    output snoop_rsp_t    snoop_rsp,
    input  cpu_sideband_t sideband,
    output fpu_cmd_t      fpu_cmd,
    input  fpu_rsp_t      fpu_rsp,
    output logic [31:0]   dbg_eip
);

    wire hard_rst  = rst || sideband.cpurst;
    wire soft_init = !sideband.init_n;

    // =========================================================================
    // Architectural Register & Control State
    // =========================================================================
    logic [31:0] gpr_q [0:7];      // EAX, ECX, EDX, EBX, ESP, EBP, ESI, EDI
    logic [31:0] tmp_q [0:7];      // T0..T7 microcode scratchpad
    logic [31:0] ckpt_esp_q;       // Committed pre-instruction ESP for precise fault rollback
    logic        cs_ss_mod_q;
    logic        rep_resume_q;
    logic [31:0] arch_eip_q;
    logic [31:0] dbg_eip_q;
    logic [31:0] eflags_q;
    (* dont_merge, maxfan = 8 *) logic eflags_if_fast_q;
    seg_desc_t   seg_q [0:7];      // ES, CS, SS, DS, FS, GS, LDTR, TR
    logic [7:0]  seg_flat_q;       // Cached 4 GB flat-segment flags (base==0 && limit==4G-1 && usable)
    logic [1:0]  cpl_q;
    logic [31:0] gdtr_base_q;
    logic [15:0] gdtr_lim_q;
    logic [31:0] idtr_base_q;
    logic [15:0] idtr_lim_q;

    logic [31:0] cr0_q, cr2_q, cr3_q, cr4_q;
    logic [31:0] dr6_q, dr7_q;
    logic [63:0] tsc_q;
    logic [31:0] cesr_q;
    logic [39:0] ctr0_q, ctr1_q;

    // Reset-free 8x64 M10K for serialized DR0..DR3 (slots 0..3) and TR12/MC MSRs (slots 4..5)
    (* ramstyle = "M10K" *) logic [63:0] sys_msr_dr_ram [0:7];
    logic [63:0] sys_msr_dr_q;
    logic        sys_ram_rst_q;
    logic [2:0]  sys_ram_rst_idx_q;
    logic        sys_ram_we_c;
    logic [2:0]  sys_ram_waddr_c;
    logic [63:0] sys_ram_wdata_c;

    // SMM, Interrupt, Exception, and Halt State
    logic        in_smm_q;
    logic [31:0] smbase_q;
    logic        halted_q;
    logic        smm_was_halt_q;
    logic [31:0] io_restart_eip_q;
    logic        shutdown_q;
    logic        int_shadow_q;
    logic        ss_shadow_q;
    logic        nmi_masked_q;
    logic        nmi_pend_q;
    logic        tf_trap_pend_q;
    logic        uops_start_tf_q;
    logic        nmi_prev_q;
    logic        smi_pend_q;
    logic        smi_prev_n_q;
    logic        init_pend_q;
    logic        init_prev_n_q;
    logic        intr_in_q;
    logic        smc_flush_q;
    logic        wb_smc_trig;
    logic        wb_smc_wait_q;
    logic        wb_in_uops_q;

    logic [7:0]  exc_vec_q;
    logic [15:0] exc_err_q;
    logic        exc_has_err_q;
    logic [31:0] exc_eip_q;
    logic        exc_is_sw_q;
    logic        in_exc_deliv_q;
    logic        in_df_deliv_q;
    logic        gate_is_32_q;
    logic        gate_is_int_q;
    logic [15:0] old_cs_save_q;
    logic        uzf_q;

    logic [31:0] fdp_q;
    logic [15:0] fds_q;

    wire pe_mode    = cr0_q[0];
    wire vm_mode    = eflags_q[FL_VM];
    wire default_32 = seg_q[SEG_CS].d_b && pe_mode && !vm_mode;
    logic default_32_dec_q;
    wire smiact_n   = ~in_smm_q;

    assign dbg_eip  = dbg_eip_q;

    // =========================================================================
    // Pipeline Control, Flush & Stall Wires
    // =========================================================================
    (* maxfan = 16 *) logic pipe_flush_wb;
    logic [31:0] redir_eip_wb;
    (* maxfan = 32 *) wire  front_flush     = pipe_flush_wb;
    wire  [31:0] front_redir_eip = redir_eip_wb;

    logic        m1_stall;
    logic        m1_stall_early;
    logic        m1_need_tlb_hit;
    logic        m2_stall;
    logic        m2_stall_early;
    logic        m2_need_hit;
    (* maxfan = 64 *) logic ex_stall;
    logic        wb_stall;
    logic        a1_ld_hazard;
    logic        d2_ret_stall;
    logic        tlb_flush_all;
    logic        invlpg_pulse;
    logic [31:0] invlpg_vaddr_r;
    logic        l1i_inv_all;

    (* maxfan = 64 *) logic stall_from_ex;
    logic                   m2_early_all;
    (* keep = 1 *) logic    stall_from_m2;
    (* keep = 1 *) logic    m1_early_all;
    (* keep = 1 *) logic    stall_from_m1;
    (* keep = 1 *) logic    d2_adv_early;
    (* keep = 1 *) logic    d2_hold;
    logic                   d2_early_all;
    (* keep = 1 *) logic    d2_stall;

    // =========================================================================
    // Submodule Interconnect Signals
    // =========================================================================
    logic        btb_lookup_en;
    logic [31:0] btb_lookup_pc;
    logic        btb_pred_taken;
    logic [31:0] btb_pred_target;
    logic [1:0]  btb_pred_btype;
    logic [4:0]  btb_pred_end_len;
    logic [3:0]  btb_pred_br_len;
    logic [3:0]  btb_spec_ras_tos;
    logic        btb_upd_valid, btb_upd_valid_q;
    logic        wb_ras_push, wb_ras_pop;
    logic [31:0] wb_ras_ret_eip_c;
    logic [31:0] btb_upd_pc, btb_upd_target;
    logic [31:0] btb_upd_pc_q, btb_upd_target_q;
    logic [3:0]  btb_upd_len4, btb_upd_len4_q;
    logic [1:0]  btb_upd_btype, btb_upd_btype_q;
    logic        btb_upd_taken, btb_upd_mispred, btb_upd_taken_q, btb_upd_mispred_q;
    logic        btb_upd_cs_d_q;
    logic        btb_cs_flush_q;
    localparam int BTB_IDX_W = $clog2(BTB_ENTRIES / 2);

    logic        btb_stale_flush, btb_stale_flush_q;
    logic [BTB_IDX_W-1:0] btb_stale_idx_q;
    logic        dma_snoop_act_q;
    logic        dma_btb_flush_q;
    logic [BTB_IDX_W-1:0] dma_btb_idx_q;
    logic        btb_dma_busy;
    snoop_rsp_t  l1d_snoop_rsp;
    logic        f1_seq_fall_q;
    logic        btb_f2_hold;
    logic [BTB_IDX_W-1:0] f2b_btb_idx_q, f2_pkt_btb_idx_q, iq_pred_btb_idx_q;
    logic [3:0]  f2b_prev_ras_q, f2_pkt_prev_ras_q, iq_prev_ras_q;
    logic        f2b_spec_call_push, f2b_spec_ret_pop;
    logic [31:0] f2b_spec_ret_pc;
    logic        dec_btb_recover;
    logic [31:0] dec_btb_redir_eip;

    logic        f1_itlb_en;
    logic [31:0] f1_itlb_vaddr, f2_itlb_paddr;
    logic        f2_itlb_hit, f2_itlb_hit_ok, f2_itlb_pcd, f2_itlb_perm_fault;
    logic [31:0] a1_dtlb_vaddr, m1_dtlb_vaddr, m1_dtlb_paddr;
    logic        m1_dtlb_write, m1_dtlb_user;
    logic        m1_dtlb_hit, m1_dtlb_pcd, m1_dtlb_perm_fault;
    logic        ptw_req_valid, ptw_req_is_inst, ptw_req_is_write, ptw_req_is_user;
    logic [31:0] ptw_req_vaddr;
    logic        ptw_busy, ptw_done, ptw_fault, ptw_pcd;
    logic [3:0]  ptw_fault_err;
    logic [31:0] ptw_paddr;
    logic        ptw_mem_valid, ptw_mem_we, ptw_mem_ready, ptw_mem_rvalid;
    logic [31:0] ptw_mem_paddr, ptw_mem_wdata, ptw_mem_rdata;

    logic        l1i_f1_valid;
    logic [31:0] l1i_f1_vaddr, l1i_f2_paddr;
    logic        l1i_f2_pcd;
    logic        l1i_f1_busy;
    logic        l1i_f2_hit;
    logic [127:0]l1i_f2_data;
    logic        l1i_fill_req_valid, l1i_fill_req_ready, l1i_fill_rsp_rvalid, l1i_fill_rsp_ken_n;
    logic [31:0] l1i_fill_req_paddr;
    logic [63:0] l1i_fill_rsp_rdata;
    logic        l1i_snoop_valid, l1i_snoop_is_smc, smc_hit_pulse;
    logic [31:5] l1i_snoop_line;

    logic        l1d_a1_rd_valid, l1d_m1_hold, l1d_m1_tlb_ok;
    logic        m2_st_fwd_hazard;
    logic [31:0] l1d_a1_vaddr, l1d_m1_paddr;
    logic        l1d_m1_pcd, l1d_a1_is_io, l1d_a1_lock;
    logic [7:0]  l1d_m1_be;
    logic        l1d_m1_hit;
    logic [63:0] l1d_m1_rdata;
    logic        wb_st_valid, wb_st_uncached, wb_st_is_io, wb_st_lock;
    logic [31:0] wb_st_paddr;
    logic [63:0] wb_st_wdata;
    logic [7:0]  wb_st_be;
    logic        sb_full, sb_empty;
    logic        spec_req_valid, spec_req_done;
    host_special_e spec_req_cyc;
    logic [7:0]  spec_inta_vec;

    // Flattened stall cones: under DOS_ULTIMATE=1, M1 skid + M2A->M2B stage split sever BOTH m1_dtlb_hit and l1d_m1_hit from upstream stalls!
    wire m1_tlb_miss_up_c = !DOS_ULTIMATE && (m1_need_tlb_hit && !m1_dtlb_hit);
    wire m1_tlb_hit_ok_c  = DOS_ULTIMATE ? 1'b1 : (!m1_need_tlb_hit || m1_dtlb_hit);
    wire m2_miss_c        = !DOS_ULTIMATE && (m2_need_hit && !l1d_m1_hit);
    wire m2_hit_ok_c      = DOS_ULTIMATE ? 1'b1 : (!m2_need_hit || l1d_m1_hit);
    assign stall_from_ex = ex_stall || wb_stall;
    assign m2_early_all  = ex_stall || wb_stall || m2_stall_early;
    assign stall_from_m2 = m2_early_all || m2_miss_c;
    assign m1_early_all  = ex_stall || wb_stall || m2_stall_early || m1_stall_early;
    assign stall_from_m1 = m1_early_all || m1_tlb_miss_up_c || m2_miss_c;
    assign d2_adv_early  = ex_stall || wb_stall || m2_stall_early || m1_stall_early || a1_ld_hazard;
    assign d2_hold       = d2_adv_early || m1_tlb_miss_up_c || m2_miss_c;
    assign d2_early_all  = ex_stall || wb_stall || m2_stall_early || m1_stall_early || a1_ld_hazard || d2_ret_stall;
    assign d2_stall      = d2_early_all || m1_tlb_miss_up_c || m2_miss_c;

    // =========================================================================
    // Instantiate BTB, TLB/PTW, L1I, L1D
    // =========================================================================
    logic [12:0] wb_stale_tail13_c;

    always_ff @(posedge clk_cpu) begin
        if (hard_rst) begin
            btb_stale_flush_q <= 1'b0;
            btb_upd_valid_q   <= 1'b0;
            dma_snoop_act_q   <= 1'b0;
            dma_btb_flush_q   <= 1'b0;
        end else begin
            btb_stale_flush_q <= btb_stale_flush;
            btb_upd_valid_q   <= btb_upd_valid;
            dma_snoop_act_q   <= snoop_req.valid;
            dma_btb_flush_q   <= snoop_req.valid && snoop_req.inv && !dma_snoop_act_q;
        end
        btb_stale_idx_q   <= wb_stale_tail13_c[4 +: BTB_IDX_W];
        if (snoop_req.valid && !dma_snoop_act_q) begin
            dma_btb_idx_q <= {snoop_req.addr[5 +: (BTB_IDX_W - 1)], 1'b0};
        end
        btb_upd_pc_q      <= btb_upd_pc;
        btb_upd_cs_d_q    <= default_32;
        btb_upd_target_q  <= btb_upd_target;
        btb_upd_len4_q    <= btb_upd_len4;
        btb_upd_btype_q   <= btb_upd_btype;
        btb_upd_taken_q   <= btb_upd_taken;
        btb_upd_mispred_q <= btb_upd_mispred;
    end

    p55c_btb #(
        .ENTRIES (BTB_ENTRIES)
    ) u_btb (
        .clk_cpu          (clk_cpu),
        .rst              (hard_rst),
        .flush_all        (tlb_flush_all || invlpg_pulse || l1i_inv_all || smc_flush_q || wb_smc_trig || btb_cs_flush_q),
        .inv_one_en       (dec_btb_recover || btb_stale_flush_q),
        .inv_one_idx      (dec_btb_recover ? iq_pred_btb_idx_q : btb_stale_idx_q),
        .inv_dma_en       (dma_btb_flush_q),
        .inv_dma_base_idx (dma_btb_idx_q),
        .dma_busy         (btb_dma_busy),
        .lookup_en        (btb_lookup_en),
        .f2_hold          (btb_f2_hold),
        .lookup_pc        (btb_lookup_pc),
        .lookup_cs_d      (default_32_dec_q),
        .lookup_seq_fall  (f1_seq_fall_q),
        .pred_taken       (btb_pred_taken),
        .pred_target      (btb_pred_target),
        .pred_btype       (btb_pred_btype),
        .pred_end_len     (btb_pred_end_len),
        .pred_br_len      (btb_pred_br_len),
        .spec_call_push   (f2b_spec_call_push),
        .spec_call_ret_pc (f2b_spec_ret_pc),
        .spec_ret_pop     (f2b_spec_ret_pop),
        .recover_ras_en   (dec_btb_recover),
        .recover_ras_tos  (iq_prev_ras_q),
        .spec_ras_tos     (btb_spec_ras_tos),
        .wb_flush         (front_flush),
        .wb_ras_push      (wb_ras_push),
        .wb_ras_pop       (wb_ras_pop),
        .wb_ras_ret_pc    (wb_ras_ret_eip_c),
        .upd_valid        (btb_upd_valid_q),
        .upd_pc           (btb_upd_pc_q),
        .upd_cs_d         (btb_upd_cs_d_q),
        .upd_target       (btb_upd_target_q),
        .upd_len4         (btb_upd_len4_q),
        .upd_btype        (btb_upd_btype_q),
        .upd_taken        (btb_upd_taken_q),
        .upd_mispred      (btb_upd_mispred_q)
    );

    p55c_tlb_ptw #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_tlb_ptw (
        .clk_cpu            (clk_cpu),
        .rst                (hard_rst),
        .cr0_pg             (cr0_q[31]),
        .cr0_wp             (cr0_q[16]),
        .cr3                (cr3_q),
        .cr4_pse            (cr4_q[4]),
        .a20m_n             (sideband.a20m_n),
        .flush_all          (tlb_flush_all),
        .invlpg_valid       (invlpg_pulse),
        .invlpg_vaddr       (invlpg_vaddr_r),
        .f1_itlb_en         (f1_itlb_en),
        .f1_itlb_vaddr      (f1_itlb_vaddr),
        .f1_itlb_user       (cpl_q == 2'd3),
        .f2_itlb_hit        (f2_itlb_hit),
        .f2_itlb_hit_ok     (f2_itlb_hit_ok),
        .f2_itlb_paddr      (f2_itlb_paddr),
        .f2_itlb_pcd        (f2_itlb_pcd),
        .f2_itlb_perm_fault (f2_itlb_perm_fault),
        .a1_dtlb_vaddr      (a1_dtlb_vaddr),
        .m1_dtlb_vaddr      (m1_dtlb_vaddr),
        .m1_dtlb_write      (m1_dtlb_write),
        .m1_dtlb_user       (m1_dtlb_user),
        .m1_dtlb_hit        (m1_dtlb_hit),
        .m1_dtlb_paddr      (m1_dtlb_paddr),
        .m1_dtlb_pcd        (m1_dtlb_pcd),
        .m1_dtlb_perm_fault (m1_dtlb_perm_fault),
        .ptw_req_valid      (ptw_req_valid),
        .ptw_req_is_inst    (ptw_req_is_inst),
        .ptw_req_is_write   (ptw_req_is_write),
        .ptw_req_is_user    (ptw_req_is_user),
        .ptw_req_vaddr      (ptw_req_vaddr),
        .ptw_busy           (ptw_busy),
        .ptw_done           (ptw_done),
        .ptw_fault          (ptw_fault),
        .ptw_fault_err      (ptw_fault_err),
        .ptw_paddr          (ptw_paddr),
        .ptw_pcd            (ptw_pcd),
        .mem_req_valid      (ptw_mem_valid),
        .mem_req_we         (ptw_mem_we),
        .mem_req_paddr      (ptw_mem_paddr),
        .mem_req_wdata      (ptw_mem_wdata),
        .mem_rsp_ready      (ptw_mem_ready),
        .mem_rsp_rvalid     (ptw_mem_rvalid),
        .mem_rsp_rdata      (ptw_mem_rdata)
    );

    p55c_l1i #(
        .L1I_SIZE_KB  (L1I_SIZE_KB),
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_l1i (
        .clk_cpu         (clk_cpu),
        .rst             (hard_rst),
        .inv_all         (l1i_inv_all),
        .cache_disable   (cr0_q[30]),
        .f1_valid        (l1i_f1_valid),
        .f2_flush        (front_flush || dec_btb_recover),
        .f2_cancel       (1'b0),
        .f1_vaddr        (l1i_f1_vaddr),
        .f2_paddr        (l1i_f2_paddr),
        .f2_pcd          (l1i_f2_pcd),
        .f1_busy         (l1i_f1_busy),
        .f2_hit          (l1i_f2_hit),
        .f2_data         (l1i_f2_data),
        .fill_req_valid  (l1i_fill_req_valid),
        .fill_req_paddr  (l1i_fill_req_paddr),
        .fill_req_ready  (l1i_fill_req_ready),
        .fill_rsp_rvalid (l1i_fill_rsp_rvalid),
        .fill_rsp_rdata  (l1i_fill_rsp_rdata),
        .fill_rsp_ken_n  (l1i_fill_rsp_ken_n),
        .snoop_inv_valid (l1i_snoop_valid),
        .snoop_inv_line  (l1i_snoop_line),
        .snoop_is_smc    (l1i_snoop_is_smc),
        .smc_hit_pulse   (smc_hit_pulse)
    );

    p55c_l1d #(
        .ALIGN_IO_BUS (ALIGN_IO_BUS),
        .L1D_SIZE_KB  (L1D_SIZE_KB),
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_l1d (
        .clk_cpu          (clk_cpu),
        .rst              (hard_rst),
        .cache_disable    (cr0_q[30]),
        .smiact_n         (smiact_n),
        .a1_rd_valid      (l1d_a1_rd_valid),
        .m1_flush         (front_flush),
        .m1_hold          (l1d_m1_hold),
        .m1_tlb_ok        (l1d_m1_tlb_ok),
        .a1_vaddr         (l1d_a1_vaddr),
        .m1_paddr         (l1d_m1_paddr),
        .m1_pcd           (l1d_m1_pcd),
        .a1_is_io         (l1d_a1_is_io),
        .a1_lock          (l1d_a1_lock),
        .m1_be            (l1d_m1_be),
        .m1_hit           (l1d_m1_hit),
        .m1_rdata         (l1d_m1_rdata),
        .wb_st_valid      (wb_st_valid),
        .wb_st_paddr      (wb_st_paddr),
        .wb_st_wdata      (wb_st_wdata),
        .wb_st_be         (wb_st_be),
        .wb_st_uncached   (wb_st_uncached),
        .wb_st_is_io      (wb_st_is_io),
        .wb_st_lock       (wb_st_lock),
        .sb_full          (sb_full),
        .sb_empty         (sb_empty),
        .spec_req_valid   (spec_req_valid),
        .spec_req_cyc     (spec_req_cyc),
        .spec_req_done    (spec_req_done),
        .spec_inta_vec    (spec_inta_vec),
        .ptw_req_valid    (ptw_mem_valid),
        .ptw_req_we       (ptw_mem_we),
        .ptw_req_paddr    (ptw_mem_paddr),
        .ptw_req_wdata    (ptw_mem_wdata),
        .ptw_rsp_ready    (ptw_mem_ready),
        .ptw_rsp_rvalid   (ptw_mem_rvalid),
        .ptw_rsp_rdata    (ptw_mem_rdata),
        .l1i_req_valid    (l1i_fill_req_valid),
        .l1i_req_paddr    (l1i_fill_req_paddr),
        .l1i_req_ready    (l1i_fill_req_ready),
        .l1i_rsp_rvalid   (l1i_fill_rsp_rvalid),
        .l1i_rsp_rdata    (l1i_fill_rsp_rdata),
        .l1i_rsp_ken_n    (l1i_fill_rsp_ken_n),
        .l1i_snoop_valid  (l1i_snoop_valid),
        .l1i_snoop_line   (l1i_snoop_line),
        .l1i_snoop_is_smc (l1i_snoop_is_smc),
        .host_req         (host_req),
        .host_rsp         (host_rsp),
        .snoop_req        (snoop_req),
        .snoop_rsp        (l1d_snoop_rsp)
    );

    always_comb begin
        snoop_rsp       = l1d_snoop_rsp;
        snoop_rsp.ready = l1d_snoop_rsp.ready && !dma_btb_flush_q && !btb_dma_busy;
    end

    // =========================================================================
    // Stage F1 -> F2A (ITLB + BTB Resolve & L1I Launch) -> F2B (L1I Tag Match) -> f2_pkt_q
    // =========================================================================
    logic [31:0]  f1_eip_q;
    logic         f1_itlb_ptw_q;
    logic         f1_itlb_ptw_req_q;

    logic         f2a_val_q;
    logic         f2a_cs_gp_q;
    logic [31:0]  f2a_eip_q;
    logic [31:0]  f2a_lin_q;
    logic [3:0]   f2a_off_q;

    logic         f2b_val_q;
    logic [31:0]  f2b_paddr_q;
    logic         f2b_pcd_q;
    logic [31:0]  f2b_eip_q;
    logic [3:0]   f2b_off_q;
    logic         f2b_pred_ok_q;
    logic [4:0]   f2b_push_len_q;
    logic [3:0]   f2b_btb_br_len_q;
    logic [31:0]  f2b_rel_tgt_q;

    logic         f2_pkt_val_q;
    logic [127:0] f2_pkt_data_q;
    logic [3:0]   f2_pkt_off_q;
    logic [4:0]   f2_pkt_len_q;
    logic [3:0]   f2_pkt_br_len_q;
    logic [31:0]  f2_pkt_eip_q;
    logic         f2_pkt_pred_t_q;
    logic [31:0]  f2_pkt_pred_tgt_q;
    logic         f2_pkt_pf_q;
    logic         f2_pkt_gp_q;
    logic [3:0]   f2_pkt_pf_err_q;

    logic         iq_can_push;
    logic         m1_needs_ptw;

    wire        f2_pkt_free    = !f2_pkt_val_q || iq_can_push;
    wire [31:0] f1_lin         = seg_q[SEG_CS].base + f1_eip_q;
    wire        f1_cs_gp       = !seg_q[SEG_CS].usable || (f1_eip_q > seg_q[SEG_CS].limit);
    wire        f1_can_run     = !halted_q && !shutdown_q && !f2a_val_q && !f1_itlb_ptw_q &&
                                 (DOS_ULTIMATE ? 1'b1 : (!f1_cs_gp || (!f2b_val_q && f2_pkt_free)));

    assign f1_itlb_vaddr = f1_lin;
    assign f1_itlb_en    = DOS_ULTIMATE ? f1_can_run : (f1_can_run && !f1_cs_gp);
    assign btb_lookup_pc = f1_lin;
    assign btb_lookup_en = DOS_ULTIMATE ? f1_can_run : (f1_can_run && !f1_cs_gp);

    wire        f2a_gp_act_c   = DOS_ULTIMATE && f2a_cs_gp_q;
    wire        f2a_pred_ok_c  = btb_pred_taken;
    wire [4:0]  f2a_seq_len_c  = 5'd16 - {1'b0, f2a_off_q};
    wire [4:0]  f2a_push_len_c = f2a_pred_ok_c ? btb_pred_end_len : f2a_seq_len_c;
    wire [26:0] f2a_eip_hi_p1  = f2a_eip_q[31:5] + 27'd1;
    wire [5:0]  f2a_fall_lo6   = {1'b0, f2a_eip_q[4:0]} + {1'b0, f2a_seq_len_c};
    wire [5:0]  f2a_ret_lo6    = {1'b0, f2a_eip_q[4:0]} + {1'b0, btb_pred_end_len};
    wire [31:0] f2a_fall_eip_c = {f2a_fall_lo6[5] ? f2a_eip_hi_p1 : f2a_eip_q[31:5], f2a_fall_lo6[4:0]};
    wire        f2a_go_f2b_c   = f2a_val_q && !f2a_gp_act_c && !f2b_val_q && f2_pkt_free &&
                                 f2_itlb_hit_ok && !l1i_f1_busy;
    wire        f2a_go_pf_c    = f2a_val_q && !f2a_gp_act_c && !f2b_val_q && f2_pkt_free &&
                                 f2_itlb_hit && f2_itlb_perm_fault;
    wire        f2a_go_ptw_c   = f2a_val_q && !f2a_gp_act_c && !f2b_val_q && f2_pkt_free && !f2_itlb_hit &&
                                 (DOS_ULTIMATE ? 1'b1 : (!ptw_busy && !m1_needs_ptw));
    wire        f2a_go_gp_c    = f2a_val_q && f2a_gp_act_c && !f2b_val_q && f2_pkt_free;
    assign      btb_f2_hold    = f2a_val_q && !f2a_go_f2b_c && !f2a_go_pf_c && !f2a_go_ptw_c && !f2a_go_gp_c;

    // p55c_btb already prioritizes flush_all / wb_flush (front_flush) / recover_ras_en (dec_btb_recover)
    // ahead of spec_call_push / spec_ret_pop, so gating them here is redundant and adds 2 LUTs after ITLB.
    wire        f2a_hit_pred_c = f2a_go_f2b_c && f2a_pred_ok_c;
    assign      f2b_spec_call_push = f2a_hit_pred_c && (btb_pred_btype == 2'd2);
    assign      f2b_spec_ret_pop   = f2a_hit_pred_c && (btb_pred_btype == 2'd3);
    assign      f2b_spec_ret_pc    = {f2a_ret_lo6[5] ? f2a_eip_hi_p1 : f2a_eip_q[31:5], f2a_ret_lo6[4:0]};

    assign l1i_f1_vaddr  = f2a_lin_q;
    assign l1i_f1_valid  = f2a_go_f2b_c;
    assign l1i_f2_paddr  = f2b_paddr_q;
    assign l1i_f2_pcd    = f2b_pcd_q;

    (* maxfan = 16 *) logic pipe_flush_ex_wb_c;
    generate
        if (DOS_ULTIMATE) begin : gen_f2_pkt_ult
            always_ff @(posedge clk_cpu) begin
                if (f2b_val_q && l1i_f2_hit) begin
                    f2_pkt_data_q     <= l1i_f2_data;
                    f2_pkt_off_q      <= f2b_off_q;
                    f2_pkt_len_q      <= f2b_push_len_q;
                    f2_pkt_br_len_q   <= f2b_btb_br_len_q;
                    f2_pkt_btb_idx_q  <= f2b_btb_idx_q;
                    f2_pkt_prev_ras_q <= f2b_prev_ras_q;
                end
            end
        end
    endgenerate

    always_ff @(posedge clk_cpu) begin
        if (hard_rst) begin
            f1_eip_q          <= 32'h0000_FFF0;
            f1_seq_fall_q     <= 1'b0;
            f1_itlb_ptw_q     <= 1'b0;
            f1_itlb_ptw_req_q <= 1'b0;
            f2a_val_q         <= 1'b0;
            f2a_cs_gp_q       <= 1'b0;
            f2a_eip_q         <= 32'h0000_FFF0;
            f2a_lin_q         <= 32'hFFFF_FFF0;
            f2a_off_q         <= 4'd0;
            f2b_val_q         <= 1'b0;
            f2b_paddr_q       <= 32'd0;
            f2b_pcd_q         <= 1'b0;
            f2b_eip_q         <= 32'd0;
            f2b_off_q         <= 4'd0;
            f2b_pred_ok_q     <= 1'b0;
            f2b_push_len_q    <= 5'd0;
            f2b_btb_br_len_q  <= 4'd0;
            f2b_rel_tgt_q     <= 32'd0;
            f2b_btb_idx_q     <= '0;
            f2b_prev_ras_q    <= 4'd0;
            f2_pkt_val_q      <= 1'b0;
            f2_pkt_pred_t_q   <= 1'b0;
            iq_pred_btb_idx_q <= '0;
            iq_prev_ras_q     <= 4'd0;
            f2_pkt_pf_q       <= 1'b0;
            f2_pkt_gp_q       <= 1'b0;
            f2_pkt_pf_err_q   <= 4'd0;
        end else if (front_flush) begin
            f1_eip_q          <= front_redir_eip;
            f1_seq_fall_q     <= 1'b0;
            f1_itlb_ptw_q     <= 1'b0;
            f1_itlb_ptw_req_q <= 1'b0;
            f2a_val_q         <= 1'b0;
            f2b_val_q         <= 1'b0;
            f2_pkt_val_q      <= 1'b0;
            f2_pkt_pf_q       <= 1'b0;
            f2_pkt_gp_q       <= 1'b0;
        end else if (dec_btb_recover) begin
            f1_eip_q          <= dec_btb_redir_eip;
            f1_seq_fall_q     <= 1'b0;
            f1_itlb_ptw_q     <= 1'b0;
            f1_itlb_ptw_req_q <= 1'b0;
            f2a_val_q         <= 1'b0;
            f2b_val_q         <= 1'b0;
            f2_pkt_val_q      <= 1'b0;
            f2_pkt_pf_q       <= 1'b0;
            f2_pkt_gp_q       <= 1'b0;
        end else begin
            if (f2_pkt_val_q && iq_can_push) begin
                f2_pkt_val_q <= 1'b0;
                f2_pkt_pf_q  <= 1'b0;
                f2_pkt_gp_q  <= 1'b0;
                if (f2_pkt_pred_t_q) begin
                    iq_pred_btb_idx_q <= f2_pkt_btb_idx_q;
                    iq_prev_ras_q     <= f2_pkt_prev_ras_q;
                end
            end

            // F2B -> f2_pkt_q (f2_pkt_val_q is guaranteed 0 here because F2A->F2B required f2_pkt_free).
            if (f2b_val_q && l1i_f2_hit) begin
                f2b_val_q         <= 1'b0;
                f2_pkt_val_q      <= 1'b1;
                f2_pkt_eip_q      <= f2b_eip_q;
                f2_pkt_pred_t_q   <= f2b_pred_ok_q;
                f2_pkt_pred_tgt_q <= f2b_rel_tgt_q;
                f2_pkt_pf_q       <= 1'b0;
                f2_pkt_gp_q       <= 1'b0;
            end

            // F2A -> F2B / PTW / #PF / #GP (strictly after any in-flight F2B finishes).
            if (f2a_val_q && !f2b_val_q) begin
                if (f2a_go_gp_c) begin
                    f2a_val_q       <= 1'b0;
                    f2a_cs_gp_q     <= 1'b0;
                    f2_pkt_val_q    <= 1'b1;
                    f2_pkt_pred_t_q <= 1'b0;
                    f2_pkt_eip_q    <= f2a_eip_q;
                    f2_pkt_pf_q     <= 1'b0;
                    f2_pkt_gp_q     <= 1'b1;
                end else if (f2a_go_ptw_c) begin
                    f2a_val_q         <= 1'b0;
                    f1_itlb_ptw_q     <= 1'b1;
                    f1_itlb_ptw_req_q <= 1'b1;
                end else if (f2a_go_pf_c) begin
                    f2a_val_q         <= 1'b0;
                    f2_pkt_val_q      <= 1'b1;
                    f2_pkt_pred_t_q   <= 1'b0;
                    f2_pkt_eip_q      <= f2a_eip_q;
                    f2_pkt_pf_q       <= 1'b1;
                    f2_pkt_gp_q       <= 1'b0;
                    f2_pkt_pf_err_q   <= {1'b0, (cpl_q == 2'd3), 1'b0, 1'b1};
                    f2_pkt_pred_tgt_q <= f2a_lin_q;
                end else if (f2a_go_f2b_c) begin
                    f2a_val_q        <= 1'b0;
                    f2b_val_q        <= 1'b1;
                    f2b_paddr_q      <= f2_itlb_paddr;
                    f2b_pcd_q        <= f2_itlb_pcd;
                    f2b_eip_q        <= f2a_eip_q;
                    f2b_off_q        <= f2a_off_q;
                    f2b_pred_ok_q    <= f2a_pred_ok_c;
                    f2b_push_len_q   <= f2a_push_len_c;
                    f2b_btb_br_len_q <= btb_pred_br_len;
                    f2b_rel_tgt_q    <= btb_pred_target;
                    f2b_btb_idx_q    <= f2a_lin_q[4 +: BTB_IDX_W];
                    f2b_prev_ras_q   <= btb_spec_ras_tos;
                    if (f2a_pred_ok_c) begin
                        f1_eip_q      <= btb_pred_target;
                        f1_seq_fall_q <= 1'b0;
                    end else begin
                        f1_eip_q      <= f2a_fall_eip_c;
                        f1_seq_fall_q <= 1'b1;
                    end
                end
            end

            // F1 -> F2A (runs in parallel with F2B once F1 EIP has advanced in F2A).
            if (f1_itlb_ptw_q) begin
                if (f1_itlb_ptw_req_q) begin
                    if (!ptw_busy && !m1_needs_ptw) f1_itlb_ptw_req_q <= 1'b0;
                end else if (ptw_done) begin
                    f1_itlb_ptw_q <= 1'b0;
                    if (ptw_fault) begin
                        f2_pkt_val_q      <= 1'b1;
                        f2_pkt_pred_t_q   <= 1'b0;
                        f2_pkt_eip_q      <= f1_eip_q;
                        f2_pkt_pf_q       <= 1'b1;
                        f2_pkt_gp_q       <= 1'b0;
                        f2_pkt_pf_err_q   <= ptw_fault_err;
                        f2_pkt_pred_tgt_q <= f2a_lin_q;
                    end
                end
            end else if (f1_can_run) begin
                if (!DOS_ULTIMATE && f1_cs_gp) begin
                    f2_pkt_val_q    <= 1'b1;
                    f2_pkt_pred_t_q <= 1'b0;
                    f2_pkt_eip_q    <= f1_eip_q;
                    f2_pkt_pf_q     <= 1'b0;
                    f2_pkt_gp_q     <= 1'b1;
                end else begin
                    f2a_val_q   <= 1'b1;
                    f2a_cs_gp_q <= DOS_ULTIMATE && f1_cs_gp;
                    f2a_eip_q   <= f1_eip_q;
                    f2a_lin_q   <= f1_lin;
                    f2a_off_q   <= f1_lin[3:0];
                end
            end
        end
    end

    // =========================================================================
    // Stage D1: Instruction Queue, Decoder & Registered 2K x 64 M10K uROM Sequencer
    // =========================================================================
    logic        dec_valid, dec_use_urom, dec_is_0f, dec_is_mem;
    logic [10:0] dec_urom_entry;
    uop_t        dec_fast_uop;
    logic [31:0] dec_eip, dec_disp, dec_imm, dec_pred_target;
    logic [3:0]  dec_inst_len;
    logic [7:0]  dec_opcode, dec_modrm;
    logic [2:0]  dec_base_reg, dec_idx_reg, dec_seg;
    logic        dec_has_base, dec_has_idx, dec_op32, dec_ad32, dec_lock;
    logic [1:0]  dec_scale, dec_rep;
    op_sz_e      dec_opsz;
    logic        dec_hi8_reg, dec_hi8_rm;
    alu_op_e     dec_rmw_alu;
    logic [3:0]  dec_cc, dec_pf_err;
    logic        dec_pred_taken, dec_fault_ud, dec_fault_gp, dec_fault_pf;
    logic        dec_is_fpu, dec_is_mmx, dec_is_fwait, dec_fpu_mem_rd;
    fpu_mem_sz_e dec_fpu_mem_sz;

    (* keep = 1 *) logic d1_stall_early_c;
    (* keep = 1 *) logic d1_stall;
    logic        urom_active_q;
    logic        urom_fetch_q;
    logic        urom_latch_q;
    logic        urom_stream_q;
    logic        urom_wait_q;
    logic [10:0] urom_pc_q;
    logic [10:0] urom_fallthru_q;
    logic [10:0] urom_br_tgt_q;
    br_op_e      urom_br_op_q;
    logic        fstr_active_q;
    logic        fstr_init_q;
    logic        fstr_run_q;
    logic        fstr_zero_q;
    logic        fstr_ovlap_q;
    logic        fstr_phase_q;
    logic [1:0]  fstr_tmp_q;
    logic [31:0] fstr_si_q;
    logic [31:0] fstr_di_q;
    logic [31:0] fstr_cx_q;
    logic        d2_fstr_use_ea_q;
    logic [31:0] d2_fstr_ea_q;
    logic        d2_fstr_step_q;
    logic        d2_fstr_yield_q;
    logic        serial_wait_q;
    logic        inject_urom_wb;
    logic [10:0] inject_urom_entry_wb;
    logic [31:0] inject_eip_wb;

    typedef struct packed {
        logic [31:0] eip;
        logic [3:0]  inst_len;
        logic [7:0]  opcode;
        logic        is_0f;
        logic [7:0]  modrm;
        logic        is_mem;
        logic [2:0]  base_reg;
        logic        has_base;
        logic [2:0]  idx_reg;
        logic        has_idx;
        logic [1:0]  scale;
        logic [31:0] disp;
        logic [31:0] imm;
        logic        op32;
        logic        ad32;
        op_sz_e      opsz;
        logic [2:0]  seg;
        logic [1:0]  rep;
        logic        lock;
        logic        hi8_reg;
        logic        hi8_rm;
        alu_op_e     rmw_alu;
        logic [3:0]  cc;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic        is_fpu;
        logic        is_mmx;
        logic        is_fwait;
        fpu_mem_sz_e fpu_mem_sz;
        logic        fpu_mem_rd;
    } inst_ctx_t;

    inst_ctx_t   d2_ctx_q;
    logic        d2_val_q;
    logic        d2_is_urom_q;
    uop_t        d2_uop_q;
    logic        d2_fault_ud_q, d2_fault_gp_q, d2_fault_pf_q;
    logic [3:0]  d2_pf_err_q;

    p55c_decode #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_decode (
        .clk_cpu             (clk_cpu),
        .rst                 (hard_rst),
        .flush               (front_flush),
        .d1_stall_early      (d1_stall_early_c),
        .d1_m2_need_hit      (DOS_ULTIMATE ? 1'b0 : m2_need_hit),
        .d1_l1d_m1_hit       (l1d_m1_hit),
        .default_32          (default_32_dec_q),
        .iq_push_valid       (f2_pkt_val_q),
        .iq_push_data        (f2_pkt_data_q),
        .iq_push_off         (f2_pkt_off_q),
        .iq_push_len         (f2_pkt_len_q),
        .iq_push_br_len      (f2_pkt_br_len_q),
        .iq_push_eip         (f2_pkt_eip_q),
        .iq_push_pred_taken  (f2_pkt_pred_t_q),
        .iq_push_pred_target (f2_pkt_pred_tgt_q),
        .iq_push_fault_pf    (f2_pkt_pf_q),
        .iq_push_fault_gp    (f2_pkt_gp_q),
        .iq_push_pf_err      (f2_pkt_pf_err_q),
        .iq_can_push         (iq_can_push),
        .dec_btb_recover     (dec_btb_recover),
        .dec_btb_redir_eip   (dec_btb_redir_eip),
        .dec_valid           (dec_valid),
        .dec_use_urom        (dec_use_urom),
        .dec_urom_entry      (dec_urom_entry),
        .dec_fast_uop        (dec_fast_uop),
        .dec_eip             (dec_eip),
        .dec_inst_len        (dec_inst_len),
        .dec_opcode          (dec_opcode),
        .dec_is_0f           (dec_is_0f),
        .dec_modrm           (dec_modrm),
        .dec_is_mem          (dec_is_mem),
        .dec_base_reg        (dec_base_reg),
        .dec_has_base        (dec_has_base),
        .dec_idx_reg         (dec_idx_reg),
        .dec_has_idx         (dec_has_idx),
        .dec_scale           (dec_scale),
        .dec_disp            (dec_disp),
        .dec_imm             (dec_imm),
        .dec_op32            (dec_op32),
        .dec_ad32            (dec_ad32),
        .dec_opsz            (dec_opsz),
        .dec_seg             (dec_seg),
        .dec_rep             (dec_rep),
        .dec_lock            (dec_lock),
        .dec_hi8_reg         (dec_hi8_reg),
        .dec_hi8_rm          (dec_hi8_rm),
        .dec_rmw_alu         (dec_rmw_alu),
        .dec_cc              (dec_cc),
        .dec_pred_taken      (dec_pred_taken),
        .dec_pred_target     (dec_pred_target),
        .dec_fault_ud        (dec_fault_ud),
        .dec_fault_gp        (dec_fault_gp),
        .dec_fault_pf        (dec_fault_pf),
        .dec_pf_err          (dec_pf_err),
        .dec_is_fpu          (dec_is_fpu),
        .dec_is_mmx          (dec_is_mmx),
        .dec_is_fwait        (dec_is_fwait),
        .dec_fpu_mem_sz      (dec_fpu_mem_sz),
        .dec_fpu_mem_rd      (dec_fpu_mem_rd)
    );

    logic [10:0] urom_addr_c;
    uop_t        urom_raw_q, urom_skid_q, urom_q;
    logic        urom_skid_val_q;

    assign urom_q = urom_skid_val_q ? urom_skid_q : urom_raw_q;

    p55c_urom u_urom (
        .clk_cpu (clk_cpu),
        .addr    (urom_addr_c),
        .uop_q   (urom_raw_q)
    );

    // =========================================================================
    // Compact Pipeline Stage Structs (D2->A1, A1->M1, M1->M2, M2->EX, EX->WB)
    // =========================================================================
    typedef struct packed {
        logic        u_end;
        logic [4:0]  src_a;
        logic [4:0]  src_b;
        logic [2:0]  seg_sel;
        mem_op_e     mem_op;
        logic [1:0]  flag_mode;
        br_op_e      br_op;
        agu_mode_e   agu_mode;
        logic [3:0]  aux_op;
        logic [10:0] u_imm;
    } pipe_uop_t;

    typedef struct packed {
        logic [31:0] eip;
        logic [3:0]  inst_len;
        logic        pred_tgt_ok;
        logic        pred_taken;
        logic [7:0]  opcode;
        logic [7:0]  modrm;
        logic [7:0]  imm8;
        logic        is_0f;
        logic        op32;
        logic        ad32;
        logic [3:0]  cc;
        logic        is_mem;
        logic        is_mmx;
        logic        is_fwait;
        fpu_mem_sz_e fpu_mem_sz;
        logic [1:0]  rep;
        logic        fstr_step;
        logic        fstr_yield;
    } exec_meta_t;

    typedef struct packed {
        logic        valid;
        logic        is_urom;
        pipe_uop_t   uop;
        exec_meta_t  meta;
        alu_op_e     eff_alu;
        op_sz_e      eff_sz;
        logic [3:0]  mem_bytes;
        logic [4:0]  dst_id;
        logic [4:0]  src_a_id;
        logic [4:0]  src_b_id;
        logic        dst_hi8;
        logic        src_a_hi8;
        logic        src_b_hi8;
        logic [31:0] lit_val;
        logic [16:0] pop_inc;
        logic [4:0]  agu_base_id;
        logic [4:0]  agu_idx_id;
        logic        need_b;
        logic        need_i;
        logic [31:0] agu_base_val;
        logic [31:0] agu_idx_val;
        logic [1:0]  agu_scale;
        logic [31:0] agu_disp;
        logic [31:0] lin_disp32;
        logic [2:0]  eff_seg;
        logic [2:0]  target_seg;
        logic [31:16] eff_sb_hi;
        logic [31:16] eff_sb_hi_p1;
        logic        base_is_esp;
        logic        use_ea16;
        logic [2:0]  seg_ar321;
        logic        seg_db;
        logic        seg_usable;
        logic        seg_flat;
        logic        eff_lock;
        logic        fault_valid;
        logic [7:0]  fault_vec;
        logic [3:0]  fault_err;
        logic        fault_has_err;
    } d2_a1_t;

    typedef struct packed {
        logic        valid;
        logic        is_urom;
        pipe_uop_t   uop;
        exec_meta_t  meta;
        alu_op_e     eff_alu;
        op_sz_e      eff_sz;
        logic [4:0]  dst_id;
        logic [4:0]  src_a_id;
        logic [4:0]  src_b_id;
        logic        dst_hi8;
        logic        src_a_hi8;
        logic        src_b_hi8;
        logic [31:0] lit_val;
        logic [2:0]  eff_seg;
        logic [2:0]  target_seg;
        logic        eff_lock;
        logic [31:0] ea;
        logic [31:0] lin_addr;
        logic        cross_8b;
        logic        seg_chk_lim;
        logic        seg_exp_dn;
        logic        seg_db;
        logic        mem_is_rd;
        logic        mem_is_wr;
        logic        mem_is_io;
        logic        mem_is_lin;
        logic        mem_is_phys;
        logic [3:0]  mem_bytes;
        logic        valid_ok;
        logic [31:0] esp_after_op;
        logic        esp_upd;
        logic        fault_valid;
        logic [7:0]  fault_vec;
        logic [3:0]  fault_err;
        logic        fault_has_err;
    } a1_m1_t;

    typedef struct packed {
        logic        valid;
        logic        is_urom;
        pipe_uop_t   uop;
        exec_meta_t  meta;
        alu_op_e     eff_alu;
        op_sz_e      eff_sz;
        logic [4:0]  dst_id;
        logic [4:0]  src_a_id;
        logic [4:0]  src_b_id;
        logic        dst_hi8;
        logic        src_a_hi8;
        logic        src_b_hi8;
        logic [31:0] lit_val;
        logic [2:0]  eff_seg;
        logic [2:0]  target_seg;
        logic        eff_lock;
        logic [31:0] ea;
        logic [2:0]  pa_off;
        logic [31:0] paddr_hi;
        logic        cross_8b;
        logic        pcd;
        logic        mem_is_rd;
        logic        mem_is_wr;
        logic        mem_is_io;
        logic [3:0]  mem_bytes;
        logic        valid_ok;
        logic [31:0] esp_after_op;
        logic        esp_upd;
        logic        fault_valid;
        logic [7:0]  fault_vec;
        logic [3:0]  fault_err;
        logic        fault_has_err;
    } m1_m2_t;

    typedef struct packed {
        logic        valid;
        logic        is_urom;
        pipe_uop_t   uop;
        exec_meta_t  meta;
        alu_op_e     eff_alu;
        op_sz_e      eff_sz;
        logic        src_a_zero_hi24;
        logic        src_a_zero_hi16;
        logic        src_a_pick_hi8;
        logic        src_b_zero_hi24;
        logic        src_b_zero_hi16;
        logic        src_b_pick_hi8;
        logic        fast_r_is_mul_hi;
        logic        fast_r_is_efl;
        logic        dst_keep_hi16;
        logic        dst_keep_mid8;
        logic        dst_mid8_lo8;
        logic        dst_keep_lo8;
        logic        is_str_step;
        logic        fpu_keep_hi64;
        logic        alu_is_sub;
        logic        alu_is_inc_dec;
        logic        alu_is_neg;
        logic        alu_is_logic;
        logic        alu_is_shift;
        logic        alu_is_shl;
        logic        alu_is_sar;
        logic [1:0]  alu_logic_sel;
        logic        is_multi_op;
        logic        is_md_uop;
        logic        is_fpu_op;
        logic        fpu_no_cmd;
        logic        is_desc_chk;
        logic        is_sys_exec_op;
        logic [1:0]  slow_r_sel;
        logic        wb_dst_id_match;
        logic        src_a_is_esp;
        logic        src_b_is_esp;
        logic        src_a_is_mem;
        logic        src_b_is_mem;
        logic        src_a_is_efl;
        logic        src_b_is_efl;
        logic [4:0]  dst_id;
        logic [4:0]  src_a_id;
        logic [4:0]  src_b_id;
        logic        dst_hi8;
        logic [31:0] val_a;
        logic [31:0] val_b;
        logic [2:0]  eff_seg;
        logic [2:0]  target_seg;
        logic        eff_lock;
        logic [31:0] ea;
        logic [31:0] paddr;
        logic [31:0] paddr_hi;
        logic        cross_8b;
        logic        pcd;
        logic        mem_is_wr;
        logic        mem_is_io;
        logic [3:0]  mem_bytes;
        logic [31:0] mem_rdata;
        logic        valid_ok;
        logic [31:0] esp_after_op;
        logic        esp_upd;
        logic        fault_valid;
        logic [7:0]  fault_vec;
        logic [3:0]  fault_err;
        logic        fault_has_err;
    } m2_ex_t;

    typedef struct packed {
        logic        valid;
        logic        u_end;
        logic [31:0] inst_eip;
        logic [31:0] next_eip;
        logic [3:0]  inst_len;
        logic        dst_we;
        logic [4:0]  dst_id;
        logic [31:0] dst_val;
        logic        esp_we;
        logic [31:0] esp_val;
        logic [31:0] aux_val;
        logic        edx_we;
        logic        cpuid_we;
        logic        cpuid_leaf0;
        logic        str_upd_en;
        logic        str_si_we;
        logic        str_di_we;
        logic        str_cx_we;
        logic        rep_yield;
        logic        flags_we;
        logic [31:0] flags_val;
        logic        uzf_we;
        logic        uzf_val;
        logic        set_int_shadow;
        logic        mem_wr;
        logic        mem_is_io;
        logic        mem_uncached;
        logic        mem_lock;
        logic [31:0] mem_paddr;
        logic [31:0] mem_paddr_hi;
        logic        mem_cross_8b;
        logic        st_two_beats;
        logic [3:0]  mem_bytes;
        logic [63:0] mem_wdata;
        // System updates
        logic        seg_we;
        logic [2:0]  seg_idx;
        seg_desc_t   seg_val;
        logic        cpl_we;
        logic [1:0]  cpl_val;
        logic        scrub_segs;
        logic        zero_v86_segs;
        logic        save_old_cs;
        logic        t2_we;
        logic        gate_meta_we;
        logic        gate_meta_is32;
        logic        gate_meta_isint;
        logic        sw_int_setup;
        logic [7:0]  sw_int_vec;
        logic        tss_install;
        logic        sys_wr_en;
        logic [4:0]  sys_wr_id;
        logic [2:0]  sys_wr_reg;
        logic        wrmsr_en;
        logic [4:0]  wrmsr_idx;
        logic        cache_op_en;
        logic [2:0]  cache_op_sub;
        logic        smm_op_en;
        logic [2:0]  smm_op_sub;
        logic        tlb_flush;
        logic        serial_flush;
        logic        br_is_arch;
        logic        br_is_urom;
        logic        br_taken;
        logic        br_mispred;
        logic        br_flush;
        logic [1:0]  br_btype;
        logic [31:0] br_target;
        logic        record_io_eip;
        logic        fault_valid;
        logic [7:0]  fault_vec;
        logic [15:0] fault_err;
        logic        fault_has_err;
    } ex_wb_t;

    d2_a1_t      d2_a1_q;
    a1_m1_t      a1_m1_q;
    a1_m1_t      a1_m1_skid_q;
    logic        m1_skid_hold_q;
    m1_m2_t      m1_m2_q;
    logic [31:0] m1_m2_cr2_q;
    m1_m2_t      m2a_skid_q;
    logic [31:0] m2a_skid_cr2_q;
    logic [31:0] m2a_skid_pa_q;
    logic [31:0] m2a_skid_lin_q;
    logic        m2a_hold_q;
    m1_m2_t      m2b_q;
    logic [31:0] m2b_paddr_q;
    logic [63:0] m2b_raw_rdata_q;
    logic [63:0] m2b_lo_save_q;
    logic        m2b_b2_rd_q;
    m1_m2_t      m2_in;
    m2_ex_t      m2_ex_q;
    ex_wb_t      ex_wb_q;

    assign wb_stale_tail13_c = seg_q[SEG_CS].base[12:0] + ex_wb_q.next_eip[12:0] - 13'd1;
    assign wb_ras_ret_eip_c  = ex_wb_q.next_eip;

    wire pipe_empty = !d2_val_q && !d2_a1_q.valid &&
                      !(DOS_ULTIMATE && a1_m1_skid_q.valid) && !a1_m1_q.valid &&
                      !(DOS_ULTIMATE && m2a_skid_q.valid) && !m1_m2_q.valid &&
                      !(DOS_ULTIMATE && m2b_q.valid) && !m2_ex_q.valid && !ex_wb_q.valid;

    function automatic logic is_serial_uop(input uop_t u);
        if (u.br_op == BR_UBR_Z || u.br_op == BR_UBR_NZ || u.mem_op == MEM_IO ||
            (u.mem_op == MEM_WR_SEG && u.aux_op == 4'd14)) return 1'b1;
        if (u.alu_op == ALU_FPU_MMX) return (u.u_imm != 11'd0);
        case (u.alu_op)
            ALU_SEG_LD, ALU_DESC_CHK, ALU_SYS_WR, ALU_FLAG_OP,
            ALU_CACHE_OP, ALU_SMM_OP, ALU_EXC_RAISE,
            ALU_STR_STEP, ALU_CPUID, ALU_RDTSC, ALU_RDPMC, ALU_RDMSR, ALU_WRMSR,
            ALU_DIV_U, ALU_DIV_S, ALU_AAM, ALU_AAD, ALU_CX8_CHK: return 1'b1;
            default: return 1'b0;
        endcase
    endfunction

    // Single-LUT 2-way WB forwarding bypass (dst_we/esp_we are pre-qualified with valid & !fault_valid).
    function automatic logic [31:0] bypass_wb_2way(
        input logic [4:0]  id,
        input logic [31:0] cur_v,
        input ex_wb_t      wb
    );
        logic [31:0] v;
        v = cur_v;
        if (wb.esp_we && (id == R_ESP))     v = wb.esp_val;
        if (wb.dst_we && (wb.dst_id == id)) v = wb.dst_val;
        return v;
    endfunction

    function automatic logic [31:0] read_reg_2way(
        input logic [4:0]  id,
        input logic [31:0] g [0:7],
        input logic [31:0] t [0:7],
        input ex_wb_t      wb
    );
        logic [31:0] raw;
        if (id < 5'd8)       raw = g[id[2:0]];
        else if (id < 5'd16) raw = t[id[2:0]];
        else                 raw = 32'd0;
        return bypass_wb_2way(id, raw, wb);
    endfunction

    function automatic logic [31:0] read_idx_reg_2way(
        input logic [4:0]  id,
        input logic [31:0] g [0:7],
        input logic [31:0] t0,
        input ex_wb_t      wb
    );
        logic [31:0] raw;
        if (id < 5'd8)       raw = g[id[2:0]];
        else if (id == R_T0) raw = t0;
        else                 raw = 32'd0;
        return bypass_wb_2way(id, raw, wb);
    endfunction

    function automatic logic [31:0] merge_reg_val(
        input logic [31:0] old_v,
        input logic [31:0] new_v,
        input op_sz_e      sz,
        input logic        hi8
    );
        case (sz)
            OSZ_8:   return hi8 ? {old_v[31:16], new_v[7:0], old_v[7:0]} : {old_v[31:8], new_v[7:0]};
            OSZ_16:  return {old_v[31:16], new_v[15:0]};
            default: return new_v;
        endcase
    endfunction

    function automatic logic [31:0] extract_reg_val(
        input logic [31:0] v,
        input op_sz_e      sz,
        input logic        hi8
    );
        case (sz)
            OSZ_8:   return hi8 ? {24'd0, v[15:8]} : {24'd0, v[7:0]};
            OSZ_16:  return {16'd0, v[15:0]};
            default: return v;
        endcase
    endfunction

    function automatic logic [2:0] get_target_seg(input inst_ctx_t c);
        if (!c.is_0f) begin
            case (c.opcode)
                8'h06, 8'h07, 8'hC4: return SEG_ES;
                8'h0E:               return SEG_CS;
                8'h16, 8'h17:        return SEG_SS;
                8'h1E, 8'h1F, 8'hC5: return SEG_DS;
                8'h8C, 8'h8E:        return c.modrm[5:3];
                default:             return c.seg;
            endcase
        end else begin
            case (c.opcode)
                8'hA0, 8'hA1, 8'hB4: return SEG_FS;
                8'hA8, 8'hA9, 8'hB5: return SEG_GS;
                8'hB2:               return SEG_SS;
                default:             return c.seg;
            endcase
        end
    endfunction

    // =========================================================================
    // D1 Microcode & Fast-Path Issue Control
    // =========================================================================
    wire wb_async_pend;
    wire wb_any_async_c;
    logic [2:0] cfg_cpu_throttle_q;
    logic [2:0] throttle_acc_q;
    logic       throttle_hold_q;
    (* maxfan = 32 *) logic soft_init_go_q;

    always_ff @(posedge clk_cpu) begin
        cfg_cpu_throttle_q <= cfg_cpu_throttle;
        if (hard_rst) begin
            throttle_acc_q  <= 3'd0;
            throttle_hold_q <= 1'b0;
        end else if (DOS_ULTIMATE && (cfg_cpu_throttle_q != 3'd0) && !wb_any_async_c) begin
            logic [3:0] th_sum;
            th_sum          = {1'b0, throttle_acc_q} + {1'b0, cfg_cpu_throttle_q};
            throttle_acc_q  <= th_sum[2:0];
            throttle_hold_q <= th_sum[3];
        end else begin
            throttle_hold_q <= 1'b0;
        end
    end

    (* keep = 1 *) wire d1_mode_hold = urom_active_q || fstr_active_q || serial_wait_q || halted_q || shutdown_q ||
                                       wb_async_pend || (DOS_ULTIMATE && (throttle_hold_q || soft_init_go_q));
    (* keep = 1 *) wire d1_nonex_hold_c = wb_stall || m2_stall_early || m1_stall_early || a1_ld_hazard || d2_ret_stall || d1_mode_hold;

    assign d1_stall_early_c = ex_stall || d1_nonex_hold_c || m1_tlb_miss_up_c;
    assign d1_stall         = d1_stall_early_c || m2_miss_c;

    wire        urom_cur_serial_c = is_serial_uop(urom_q);
    wire [10:0] urom_seq_next_c   = (urom_q.br_op == BR_UBR_ALW) ? urom_q.u_target : (urom_pc_q + 11'd1);
    wire [10:0] urom_wait_next_c  = ((urom_br_op_q == BR_UBR_Z && uzf_q) ||
                                     (urom_br_op_q == BR_UBR_NZ && !uzf_q)) ? urom_br_tgt_q : urom_fallthru_q;
    wire        fstr_is_movs_c    = !d2_ctx_q.opcode[3];
    wire        fstr_can_issue_c  = !(fstr_is_movs_c && !fstr_phase_q && fstr_ovlap_q && !pipe_empty);
    wire        urom_adv_stream_c = (urom_latch_q || urom_stream_q) &&
                                    !urom_q.u_end && !urom_cur_serial_c;

    always_comb begin
        if (!urom_active_q)                     urom_addr_c = dec_urom_entry;
        else if (urom_wait_q && pipe_empty)     urom_addr_c = urom_wait_next_c;
        else if (urom_adv_stream_c)             urom_addr_c = urom_seq_next_c;
        else                                    urom_addr_c = urom_pc_q;
    end

    wire fstr_cand_c = !dec_fault_ud && !dec_fault_gp && !dec_fault_pf &&
                       !eflags_q[FL_TF] && (dr7_q[7:0] == 8'd0) && !dec_is_0f &&
                       ((dec_opcode[7:1] == 7'b1010_010) || (dec_opcode[7:1] == 7'b1010_101));

    uop_t        fstr_uop_c;
    logic [31:0] fstr_nsi_c, fstr_ndi_c, fstr_ncx_c;
    logic        fstr_rem_nz_c, fstr_do_yield_c, fstr_is_end_c;
    wire         fstr_irq_now_c = (smi_pend_q && !in_smm_q) || (nmi_pend_q && !nmi_masked_q && !in_smm_q) ||
                                  (intr_in_q && eflags_if_fast_q && !int_shadow_q);

    always_comb begin
        logic [31:0] step_b, nsi_raw, ndi_raw;
        step_b  = (d2_ctx_q.opsz == OSZ_8) ? 32'd1 : (d2_ctx_q.opsz == OSZ_16) ? 32'd2 : 32'd4;
        nsi_raw = eflags_q[FL_DF] ? (fstr_si_q - step_b) : (fstr_si_q + step_b);
        ndi_raw = eflags_q[FL_DF] ? (fstr_di_q - step_b) : (fstr_di_q + step_b);
        fstr_nsi_c      = d2_ctx_q.ad32 ? nsi_raw : {fstr_si_q[31:16], nsi_raw[15:0]};
        fstr_ndi_c      = d2_ctx_q.ad32 ? ndi_raw : {fstr_di_q[31:16], ndi_raw[15:0]};
        fstr_ncx_c      = d2_ctx_q.ad32 ? (fstr_cx_q - 32'd1) : {fstr_cx_q[31:16], (fstr_cx_q[15:0] - 16'd1)};
        fstr_rem_nz_c   = (d2_ctx_q.rep != 2'd0) && ((d2_ctx_q.ad32 ? fstr_ncx_c : {16'd0, fstr_ncx_c[15:0]}) != 32'd0);
        fstr_do_yield_c = fstr_rem_nz_c && fstr_irq_now_c;
        fstr_is_end_c   = !fstr_rem_nz_c || fstr_do_yield_c;

        fstr_uop_c = '0;
        if (fstr_zero_q) begin
            fstr_uop_c.u_end  = 1'b1;
            fstr_uop_c.alu_op = ALU_NOP;
            fstr_uop_c.dst    = R_NONE;
        end else if (fstr_is_movs_c && !fstr_phase_q) begin
            fstr_uop_c.u_end    = 1'b0;
            fstr_uop_c.alu_op   = ALU_PASS_B;
            fstr_uop_c.dst      = {3'b010, fstr_tmp_q};
            fstr_uop_c.src_b    = R_MEM;
            fstr_uop_c.seg_sel  = SEG_DS;
            fstr_uop_c.mem_op   = MEM_RD_SEG;
            fstr_uop_c.agu_mode = AGU_STR_SI;
        end else begin
            fstr_uop_c.u_end    = fstr_is_end_c;
            fstr_uop_c.alu_op   = ALU_PASS_B;
            fstr_uop_c.dst      = R_NONE;
            fstr_uop_c.src_b    = fstr_is_movs_c ? {3'b010, fstr_tmp_q} : R_EAX;
            fstr_uop_c.seg_sel  = SEG_ES;
            fstr_uop_c.mem_op   = MEM_WR_SEG;
            fstr_uop_c.agu_mode = AGU_STR_DI;
        end
    end

    wire d2_force_ctx = hard_rst || inject_urom_wb;
    (* keep = 1 *) wire d2_ctx_issue_early = !front_flush && !d2_early_all && !d1_mode_hold && dec_valid;
    (* keep = 1 *) wire d2_ctx_en_0 = d2_force_ctx || (DOS_ULTIMATE ? (!d2_early_all && !d1_mode_hold && dec_valid) : (d2_ctx_issue_early && m1_tlb_hit_ok_c && m2_hit_ok_c));
    (* keep = 1 *) wire d2_ctx_en_2 = d2_force_ctx || (DOS_ULTIMATE ? (!d2_early_all && !d1_mode_hold && dec_valid) : (d2_ctx_issue_early && m1_tlb_hit_ok_c && m2_hit_ok_c));
    (* keep = 1 *) wire d2_ctx_en_3 = d2_force_ctx || (DOS_ULTIMATE ? (!d2_early_all && !d1_mode_hold && dec_valid) : (d2_ctx_issue_early && m1_tlb_hit_ok_c && m2_hit_ok_c));
    (* keep = 1 *) wire d2_ctx_en_4 = d2_force_ctx || (DOS_ULTIMATE ? (!d2_early_all && !d1_mode_hold && dec_valid) : (d2_ctx_issue_early && m1_tlb_hit_ok_c && m2_hit_ok_c));
    (* keep = 1 *) wire d2_ctx_en_5 = d2_force_ctx || (DOS_ULTIMATE ? (!d2_early_all && !d1_mode_hold && dec_valid) : (d2_ctx_issue_early && m1_tlb_hit_ok_c && m2_hit_ok_c));
    // Drop !front_flush from d2_uop_q clock enables (d2_val_q clears on front_flush) and keep
    // late l1d_m1_hit at one single final 4-LUT driving |ena directly (hard_rst folded in).
    (* keep = 1 *) wire d2_uop_fast_early = !inject_urom_wb && !d2_early_all && !d1_mode_hold && dec_valid && !dec_use_urom && !fstr_cand_c;
    wire d2_uop_urom_go_c = !inject_urom_wb && urom_active_q && !urom_fetch_q;
    wire d2_uop_fstr_go_c = !inject_urom_wb && fstr_active_q && fstr_run_q && fstr_can_issue_c;
    (* keep = 1 *) wire d2_uop_no_hit_c   = hard_rst || (d2_uop_urom_go_c && urom_latch_q) || (d2_uop_fstr_go_c && !d2_val_q);
    (* keep = 1 *) wire d2_uop_need_hit_c = (d2_uop_fast_early || (!d2_early_all && ((d2_uop_urom_go_c && urom_stream_q) || d2_uop_fstr_go_c))) &&
                                            m1_tlb_hit_ok_c;
    wire d2_uop_ult_go_c = (!inject_urom_wb && !d1_mode_hold && dec_valid && !dec_use_urom && !fstr_cand_c) ||
                           (d2_uop_urom_go_c && urom_stream_q) || d2_uop_fstr_go_c;
    (* keep = 1 *) wire d2_uop_en_0 = d2_uop_no_hit_c || (DOS_ULTIMATE ? (!d2_early_all && d2_uop_ult_go_c) : (d2_uop_need_hit_c && m2_hit_ok_c));
    (* keep = 1 *) wire d2_uop_en_1 = d2_uop_no_hit_c || (DOS_ULTIMATE ? (!d2_early_all && d2_uop_ult_go_c) : (d2_uop_need_hit_c && m2_hit_ok_c));
    wire fstr_init_ld_c    = fstr_active_q && fstr_init_q && pipe_empty;
    wire fstr_step_early_c = fstr_active_q && fstr_run_q && fstr_can_issue_c &&
                             !fstr_zero_q && (!fstr_is_movs_c || fstr_phase_q);
    (* keep = 1 *) wire fstr_step_no_hit_c   = fstr_init_ld_c || (fstr_step_early_c && !d2_val_q);
    (* keep = 1 *) wire fstr_step_need_hit_c = fstr_step_early_c && !d2_early_all && m1_tlb_hit_ok_c;
    (* keep = 1 *) wire fstr_step_en_si      = fstr_step_no_hit_c || (fstr_step_need_hit_c && m2_hit_ok_c);
    (* keep = 1 *) wire fstr_step_en_di      = fstr_step_no_hit_c || (fstr_step_need_hit_c && m2_hit_ok_c);
    (* keep = 1 *) wire fstr_step_en_cx      = fstr_step_no_hit_c || (fstr_step_need_hit_c && m2_hit_ok_c);

    always_ff @(posedge clk_cpu) begin
        if (fstr_step_en_si) fstr_si_q <= fstr_init_q ? gpr_q[6] : fstr_nsi_c;
        if (fstr_step_en_di) fstr_di_q <= fstr_init_q ? gpr_q[7] : fstr_ndi_c;
        if (fstr_step_en_cx) fstr_cx_q <= fstr_init_q ? gpr_q[1] : fstr_ncx_c;
    end

    inst_ctx_t dec_ctx_c;
    always_comb begin
        dec_ctx_c.eip         = dec_eip;
        dec_ctx_c.inst_len    = dec_inst_len;
        dec_ctx_c.opcode      = dec_opcode;
        dec_ctx_c.is_0f       = dec_is_0f;
        dec_ctx_c.modrm       = dec_modrm;
        dec_ctx_c.is_mem      = dec_is_mem;
        dec_ctx_c.base_reg    = dec_base_reg;
        dec_ctx_c.has_base    = dec_has_base;
        dec_ctx_c.idx_reg     = dec_idx_reg;
        dec_ctx_c.has_idx     = dec_has_idx;
        dec_ctx_c.scale       = dec_scale;
        dec_ctx_c.disp        = dec_disp;
        dec_ctx_c.imm         = dec_imm;
        dec_ctx_c.op32        = dec_op32;
        dec_ctx_c.ad32        = dec_ad32;
        dec_ctx_c.opsz        = dec_opsz;
        dec_ctx_c.seg         = dec_seg;
        dec_ctx_c.rep         = dec_rep;
        dec_ctx_c.lock        = dec_lock;
        dec_ctx_c.hi8_reg     = dec_hi8_reg;
        dec_ctx_c.hi8_rm      = dec_hi8_rm;
        dec_ctx_c.rmw_alu     = dec_rmw_alu;
        dec_ctx_c.cc          = dec_cc;
        dec_ctx_c.pred_taken  = dec_pred_taken;
        dec_ctx_c.pred_target = dec_pred_target;
        dec_ctx_c.is_fpu      = dec_is_fpu;
        dec_ctx_c.is_mmx      = dec_is_mmx;
        dec_ctx_c.is_fwait    = dec_is_fwait;
        dec_ctx_c.fpu_mem_sz  = dec_fpu_mem_sz;
        dec_ctx_c.fpu_mem_rd  = dec_fpu_mem_rd;
    end

    logic [31:0] d2_next_eip_q;
    logic [31:0] d2_rel_tgt_q;
    wire  [31:0] dec_next_eip_c = dec_ctx_c.eip + {28'd0, dec_ctx_c.inst_len};

    always_ff @(posedge clk_cpu) begin
        if (d2_ctx_en_0) begin
            d2_ctx_q.eip <= hard_rst ? 32'd0 : (inject_urom_wb ? inject_eip_wb : dec_ctx_c.eip);
            if (DOS_ULTIMATE) begin
                d2_next_eip_q <= hard_rst ? 32'd0 : (inject_urom_wb ? inject_eip_wb : dec_next_eip_c);
            end
        end
        if (d2_ctx_en_2) begin
            d2_ctx_q.disp <= d2_force_ctx ? 32'd0 : dec_ctx_c.disp;
        end
        if (d2_ctx_en_3) begin
            d2_ctx_q.imm <= d2_force_ctx ? 32'd0 : dec_ctx_c.imm;
            if (DOS_ULTIMATE) begin
                d2_rel_tgt_q <= d2_force_ctx ? 32'd0 : (dec_next_eip_c + dec_ctx_c.imm);
            end
        end
        if (d2_ctx_en_4) begin
            d2_ctx_q.pred_target <= d2_force_ctx ? 32'd0 : dec_ctx_c.pred_target;
        end
        if (d2_ctx_en_5) begin
            if (hard_rst) begin
                d2_ctx_q.inst_len   <= 4'd0;
                d2_ctx_q.opcode     <= 8'd0;
                d2_ctx_q.is_0f      <= 1'b0;
                d2_ctx_q.modrm      <= 8'd0;
                d2_ctx_q.is_mem     <= 1'b0;
                d2_ctx_q.base_reg   <= 3'd0;
                d2_ctx_q.has_base   <= 1'b0;
                d2_ctx_q.idx_reg    <= 3'd0;
                d2_ctx_q.has_idx    <= 1'b0;
                d2_ctx_q.scale      <= 2'd0;
                d2_ctx_q.op32       <= 1'b0;
                d2_ctx_q.ad32       <= 1'b0;
                d2_ctx_q.opsz       <= OSZ_8;
                d2_ctx_q.seg        <= 3'd0;
                d2_ctx_q.rep        <= 2'd0;
                d2_ctx_q.lock       <= 1'b0;
                d2_ctx_q.hi8_reg    <= 1'b0;
                d2_ctx_q.hi8_rm     <= 1'b0;
                d2_ctx_q.rmw_alu    <= ALU_NOP;
                d2_ctx_q.cc         <= 4'd0;
                d2_ctx_q.pred_taken <= 1'b0;
                d2_ctx_q.is_fpu     <= 1'b0;
                d2_ctx_q.is_mmx     <= 1'b0;
                d2_ctx_q.is_fwait   <= 1'b0;
                d2_ctx_q.fpu_mem_sz <= FPU_MEM_16;
                d2_ctx_q.fpu_mem_rd <= 1'b0;
            end else begin
                d2_ctx_q.inst_len   <= inject_urom_wb ? 4'd0         : dec_ctx_c.inst_len;
                d2_ctx_q.opcode     <= inject_urom_wb ? 8'd0         : dec_ctx_c.opcode;
                d2_ctx_q.is_0f      <= inject_urom_wb ? 1'b0         : dec_ctx_c.is_0f;
                d2_ctx_q.modrm      <= inject_urom_wb ? 8'd0         : dec_ctx_c.modrm;
                d2_ctx_q.is_mem     <= inject_urom_wb ? 1'b0         : dec_ctx_c.is_mem;
                d2_ctx_q.base_reg   <= inject_urom_wb ? 3'd0         : dec_ctx_c.base_reg;
                d2_ctx_q.has_base   <= inject_urom_wb ? 1'b0         : dec_ctx_c.has_base;
                d2_ctx_q.idx_reg    <= inject_urom_wb ? 3'd0         : dec_ctx_c.idx_reg;
                d2_ctx_q.has_idx    <= inject_urom_wb ? 1'b0         : dec_ctx_c.has_idx;
                d2_ctx_q.scale      <= inject_urom_wb ? 2'd0         : dec_ctx_c.scale;
                d2_ctx_q.op32       <= inject_urom_wb ? default_32   : dec_ctx_c.op32;
                d2_ctx_q.ad32       <= inject_urom_wb ? default_32   : dec_ctx_c.ad32;
                d2_ctx_q.opsz       <= inject_urom_wb ? (default_32 ? OSZ_32 : OSZ_16) : dec_ctx_c.opsz;
                d2_ctx_q.seg        <= inject_urom_wb ? 3'd0         : dec_ctx_c.seg;
                d2_ctx_q.rep        <= inject_urom_wb ? 2'd0         : dec_ctx_c.rep;
                d2_ctx_q.lock       <= inject_urom_wb ? 1'b0         : dec_ctx_c.lock;
                d2_ctx_q.hi8_reg    <= inject_urom_wb ? 1'b0         : dec_ctx_c.hi8_reg;
                d2_ctx_q.hi8_rm     <= inject_urom_wb ? 1'b0         : dec_ctx_c.hi8_rm;
                d2_ctx_q.rmw_alu    <= inject_urom_wb ? ALU_NOP      : dec_ctx_c.rmw_alu;
                d2_ctx_q.cc         <= inject_urom_wb ? 4'd0         : dec_ctx_c.cc;
                d2_ctx_q.pred_taken <= inject_urom_wb ? 1'b0         : dec_ctx_c.pred_taken;
                d2_ctx_q.is_fpu     <= inject_urom_wb ? 1'b0         : dec_ctx_c.is_fpu;
                d2_ctx_q.is_mmx     <= inject_urom_wb ? 1'b0         : dec_ctx_c.is_mmx;
                d2_ctx_q.is_fwait   <= inject_urom_wb ? 1'b0         : dec_ctx_c.is_fwait;
                d2_ctx_q.fpu_mem_sz <= inject_urom_wb ? FPU_MEM_16   : dec_ctx_c.fpu_mem_sz;
                d2_ctx_q.fpu_mem_rd <= inject_urom_wb ? 1'b0         : dec_ctx_c.fpu_mem_rd;
            end
        end
    end

    logic d2_uop_is_serial_q;

    uop_t d2_next_uop_c, d2_next_uop_rst_c;
    assign d2_next_uop_c     = fstr_active_q ? fstr_uop_c : (urom_active_q ? urom_q : dec_fast_uop);
    assign d2_next_uop_rst_c = hard_rst ? '0 : d2_next_uop_c;

    always_ff @(posedge clk_cpu) begin
        if (d2_uop_en_0) begin
            d2_uop_q.u_end     <= d2_next_uop_rst_c.u_end;
            d2_uop_q.alu_op    <= d2_next_uop_rst_c.alu_op;
            d2_uop_q.dst       <= d2_next_uop_rst_c.dst;
            d2_uop_q.src_a     <= d2_next_uop_rst_c.src_a;
            d2_uop_q.src_b     <= d2_next_uop_rst_c.src_b;
            d2_uop_q.seg_sel   <= d2_next_uop_rst_c.seg_sel;
            d2_uop_q.mem_op    <= d2_next_uop_rst_c.mem_op;
            d2_uop_q.sz_mode   <= d2_next_uop_rst_c.sz_mode;
            d2_uop_q.flag_mode <= d2_next_uop_rst_c.flag_mode;
            d2_uop_q.br_op     <= d2_next_uop_rst_c.br_op;
            d2_uop_q.agu_mode  <= d2_next_uop_rst_c.agu_mode;
            d2_uop_is_serial_q <= hard_rst ? 1'b0 : (fstr_active_q ? 1'b0 : is_serial_uop(d2_next_uop_c));
        end
        if (d2_uop_en_1) begin
            d2_uop_q.aux_op    <= d2_next_uop_rst_c.aux_op;
            d2_uop_q.u_target  <= d2_next_uop_rst_c.u_target;
            d2_uop_q.u_imm     <= d2_next_uop_rst_c.u_imm;
        end
    end

    // Dedicated single-final-LUT d2_val_q register (late m1_dtlb_hit & l1d_m1_hit enter at 1 LUT6,
    // eliminating the multi-level d2_stall + d1_stall -> d2_val_q full-chip critical path).
    (* keep = 1 *) wire d2_val_hold_c = d2_val_q ||
        (fstr_active_q && !fstr_init_q && fstr_run_q && fstr_can_issue_c) ||
        (urom_active_q && !urom_fetch_q && urom_latch_q);
    (* keep = 1 *) wire d2_val_adv_c = fstr_active_q ?
        (fstr_init_q ? d2_val_q : (fstr_run_q && fstr_can_issue_c)) :
        urom_active_q ?
        ((urom_fetch_q || (!urom_latch_q && !urom_stream_q && urom_wait_q)) ? d2_val_q : (urom_latch_q || urom_stream_q)) :
        (!d1_mode_hold && dec_valid && !fstr_cand_c && !dec_use_urom);
    (* keep = 1 *) wire d2_adv_ok_m1_c = !d2_early_all && m1_tlb_hit_ok_c;

    always_ff @(posedge clk_cpu) begin
        if (hard_rst || inject_urom_wb || front_flush) begin
            d2_val_q <= 1'b0;
        end else begin
            d2_val_q <= (d2_adv_ok_m1_c && m2_hit_ok_c) ? d2_val_adv_c : d2_val_hold_c;
        end
    end

    // Dedicated flattened serial_wait_q FF so late m1_dtlb_hit / l1d_m1_hit enter only the final LUT.
    (* keep = 1 *) wire serial_set_early_c = !d2_early_all && (
        (fstr_active_q && !fstr_init_q && !fstr_run_q && d2_val_q) ||
        (!fstr_active_q && urom_active_q && !urom_fetch_q && !urom_latch_q &&
         !urom_stream_q && !urom_wait_q && d2_val_q && d2_uop_q.u_end && d2_uop_is_serial_q) ||
        (!fstr_active_q && !urom_active_q && !d1_mode_hold && dec_valid &&
         !fstr_cand_c && !dec_use_urom &&
         (dec_fault_ud || dec_fault_gp || dec_fault_pf || is_serial_uop(dec_fast_uop)))
    );
    always_ff @(posedge clk_cpu) begin
        if (hard_rst || inject_urom_wb || front_flush) begin
            serial_wait_q <= 1'b0;
        end else if (serial_wait_q) begin
            if (pipe_empty) serial_wait_q <= 1'b0;
        end else if (serial_set_early_c && m1_tlb_hit_ok_c && m2_hit_ok_c) begin
            serial_wait_q <= 1'b1;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (hard_rst) begin
            urom_active_q    <= 1'b0;
            urom_fetch_q     <= 1'b0;
            urom_latch_q     <= 1'b0;
            urom_stream_q    <= 1'b0;
            urom_skid_val_q  <= 1'b0;
            urom_wait_q      <= 1'b0;
            urom_pc_q        <= 11'd0;
            urom_fallthru_q  <= 11'd0;
            urom_br_tgt_q    <= 11'd0;
            urom_br_op_q     <= BR_NONE;
            fstr_active_q    <= 1'b0;
            fstr_init_q      <= 1'b0;
            fstr_run_q       <= 1'b0;
            fstr_zero_q      <= 1'b0;
            fstr_ovlap_q     <= 1'b0;
            fstr_phase_q     <= 1'b0;
            fstr_tmp_q       <= 2'd0;
            d2_fstr_use_ea_q <= 1'b0;
            d2_fstr_ea_q     <= 32'd0;
            d2_fstr_step_q   <= 1'b0;
            d2_fstr_yield_q  <= 1'b0;
            d2_is_urom_q     <= 1'b0;
            d2_fault_ud_q    <= 1'b0;
            d2_fault_gp_q    <= 1'b0;
            d2_fault_pf_q    <= 1'b0;
            d2_pf_err_q      <= 4'd0;
        end else if (inject_urom_wb) begin
            urom_active_q    <= 1'b1;
            urom_fetch_q     <= 1'b1;
            urom_latch_q     <= 1'b0;
            urom_stream_q    <= 1'b0;
            urom_skid_val_q  <= 1'b0;
            urom_wait_q      <= 1'b0;
            urom_pc_q        <= inject_urom_entry_wb;
            fstr_active_q    <= 1'b0;
            fstr_init_q      <= 1'b0;
            fstr_run_q       <= 1'b0;
            d2_fstr_use_ea_q <= 1'b0;
            d2_fstr_step_q   <= 1'b0;
            d2_fstr_yield_q  <= 1'b0;
            d2_is_urom_q     <= 1'b1;
            d2_fault_ud_q    <= 1'b0;
            d2_fault_gp_q    <= 1'b0;
            d2_fault_pf_q    <= 1'b0;
        end else if (front_flush) begin
            urom_active_q    <= 1'b0;
            urom_fetch_q     <= 1'b0;
            urom_latch_q     <= 1'b0;
            urom_stream_q    <= 1'b0;
            urom_skid_val_q  <= 1'b0;
            urom_wait_q      <= 1'b0;
            urom_pc_q        <= dec_urom_entry;
            fstr_active_q    <= 1'b0;
            fstr_init_q      <= 1'b0;
            fstr_run_q       <= 1'b0;
            d2_fstr_use_ea_q <= 1'b0;
            d2_fstr_step_q   <= 1'b0;
            d2_fstr_yield_q  <= 1'b0;
        end else begin
            if (fstr_active_q) begin
                if (fstr_init_q) begin
                    if (pipe_empty) begin
                        automatic logic [11:0] lsi12 = seg_q[d2_ctx_q.seg].base[11:0] + gpr_q[6][11:0];
                        automatic logic [11:0] ldi12 = seg_q[SEG_ES].base[11:0] + gpr_q[7][11:0];
                        automatic logic [11:0] ldf12 = ldi12 - lsi12;
                        fstr_init_q  <= 1'b0;
                        fstr_run_q   <= 1'b1;
                        fstr_phase_q <= 1'b0;
                        fstr_tmp_q   <= 2'd0;
                        fstr_ovlap_q <= !d2_ctx_q.ad32 || (ldf12 <= 12'd32) || (ldf12 >= 12'hFE0);
                        fstr_zero_q  <= (d2_ctx_q.rep != 2'd0) &&
                                        ((d2_ctx_q.ad32 ? gpr_q[1] : {16'd0, gpr_q[1][15:0]}) == 32'd0);
                    end
                end else if (fstr_run_q) begin
                    if (!fstr_can_issue_c) begin
                        if (d2_val_q && !d2_stall) begin
                            d2_fstr_use_ea_q <= 1'b0;
                            d2_fstr_step_q   <= 1'b0;
                            d2_fstr_yield_q  <= 1'b0;
                        end
                    end else if (!d2_val_q || !d2_stall) begin
                        d2_is_urom_q <= 1'b1;
                        if (fstr_zero_q) begin
                            d2_fstr_use_ea_q <= 1'b0;
                            d2_fstr_step_q   <= 1'b0;
                            d2_fstr_yield_q  <= 1'b0;
                            fstr_run_q       <= 1'b0;
                        end else if (fstr_is_movs_c && !fstr_phase_q) begin
                            d2_fstr_use_ea_q <= 1'b1;
                            d2_fstr_ea_q     <= fstr_si_q;
                            d2_fstr_step_q   <= 1'b0;
                            d2_fstr_yield_q  <= 1'b0;
                            fstr_phase_q     <= 1'b1;
                        end else begin
                            d2_fstr_use_ea_q <= 1'b1;
                            d2_fstr_ea_q     <= fstr_di_q;
                            d2_fstr_step_q   <= 1'b1;
                            d2_fstr_yield_q  <= fstr_do_yield_c;
                            fstr_tmp_q       <= fstr_tmp_q + 2'd1;
                            fstr_phase_q     <= 1'b0;
                            if (fstr_is_end_c) fstr_run_q <= 1'b0;
                        end
                    end
                end else if (d2_val_q && !d2_stall) begin
                    fstr_active_q    <= 1'b0;
                    d2_fstr_use_ea_q <= 1'b0;
                    d2_fstr_step_q   <= 1'b0;
                    d2_fstr_yield_q  <= 1'b0;
                end
            end else if (urom_active_q) begin
                if (urom_fetch_q) begin
                    urom_fetch_q <= 1'b0;
                    urom_latch_q <= 1'b1;
                end else if (urom_latch_q) begin
                    urom_latch_q <= 1'b0;
                    d2_is_urom_q <= 1'b1;
                    if (!urom_q.u_end && !urom_cur_serial_c) begin
                        urom_pc_q     <= urom_seq_next_c;
                        urom_stream_q <= 1'b1;
                    end else begin
                        urom_stream_q <= 1'b0;
                    end
                end else if (urom_stream_q) begin
                    if (!d2_stall) begin
                        d2_is_urom_q    <= 1'b1;
                        urom_skid_val_q <= 1'b0;
                        if (!urom_q.u_end && !urom_cur_serial_c) begin
                            urom_pc_q     <= urom_seq_next_c;
                            urom_stream_q <= 1'b1;
                        end else begin
                            urom_stream_q <= 1'b0;
                        end
                    end else if (!urom_skid_val_q) begin
                        urom_skid_val_q <= 1'b1;
                        urom_skid_q     <= urom_raw_q;
                    end
                end else if (urom_wait_q) begin
                    if (pipe_empty) begin
                        urom_wait_q  <= 1'b0;
                        urom_latch_q <= 1'b1;
                        urom_pc_q    <= urom_wait_next_c;
                    end
                end else if (d2_val_q && !d2_stall) begin
                    if (d2_uop_q.u_end) begin
                        urom_active_q <= 1'b0;
                    end else if (d2_uop_is_serial_q) begin
                        urom_wait_q     <= 1'b1;
                        urom_fallthru_q <= urom_pc_q + 11'd1;
                        urom_br_tgt_q   <= d2_uop_q.u_target;
                        urom_br_op_q    <= d2_uop_q.br_op;
                    end else begin
                        urom_pc_q    <= (d2_uop_q.br_op == BR_UBR_ALW) ? d2_uop_q.u_target : (urom_pc_q + 11'd1);
                        urom_fetch_q <= 1'b1;
                    end
                end
            end else begin
                urom_pc_q        <= dec_urom_entry;
                d2_fstr_use_ea_q <= 1'b0;
                d2_fstr_step_q   <= 1'b0;
                d2_fstr_yield_q  <= 1'b0;
                if (!d1_stall && dec_valid) begin
                    if (fstr_cand_c) begin
                        fstr_active_q <= 1'b1;
                        fstr_init_q   <= 1'b1;
                        fstr_run_q    <= 1'b0;
                        d2_is_urom_q  <= 1'b1;
                        d2_fault_ud_q <= 1'b0;
                        d2_fault_gp_q <= 1'b0;
                        d2_fault_pf_q <= 1'b0;
                    end else if (dec_use_urom) begin
                        urom_active_q   <= 1'b1;
                        urom_fetch_q    <= 1'b0;
                        urom_latch_q    <= 1'b1;
                        urom_stream_q   <= 1'b0;
                        urom_skid_val_q <= 1'b0;
                        urom_wait_q     <= 1'b0;
                        d2_is_urom_q    <= 1'b1;
                        d2_fault_ud_q   <= 1'b0;
                        d2_fault_gp_q   <= 1'b0;
                        d2_fault_pf_q   <= 1'b0;
                    end else begin
                        d2_is_urom_q  <= 1'b0;
                        d2_fault_ud_q <= dec_fault_ud;
                        d2_fault_gp_q <= dec_fault_gp;
                        d2_fault_pf_q <= dec_fault_pf;
                        d2_pf_err_q   <= dec_pf_err;
                    end
                end
            end
        end
    end

    // =========================================================================
    // Stage D2: Symbolic Operand Resolve, 2-Port AGU Register Read & Seg Latch
    // =========================================================================
    logic [31:0] ret_pred_tgt_q;
    wire         d2_raw_is_ret = d2_val_q && (d2_uop_q.br_op == BR_ARCH_RET);
    wire         ret_in_pipe   = (d2_a1_q.valid && (d2_a1_q.uop.br_op == BR_ARCH_RET)) ||
                                 (DOS_ULTIMATE && a1_m1_skid_q.valid && (a1_m1_skid_q.uop.br_op == BR_ARCH_RET)) ||
                                 (a1_m1_q.valid && (a1_m1_q.uop.br_op == BR_ARCH_RET)) ||
                                 (DOS_ULTIMATE && m2a_skid_q.valid && (m2a_skid_q.uop.br_op == BR_ARCH_RET)) ||
                                 (m1_m2_q.valid && (m1_m2_q.uop.br_op == BR_ARCH_RET)) ||
                                 (DOS_ULTIMATE && m2b_q.valid && (m2b_q.uop.br_op == BR_ARCH_RET)) ||
                                 (m2_ex_q.valid && (m2_ex_q.uop.br_op == BR_ARCH_RET));
    assign       d2_ret_stall  = d2_raw_is_ret && ret_in_pipe;

    d2_a1_t d2_out_c;

    always_comb begin
        uop_t        u;
        inst_ctx_t   c;
        logic        in_val, is_ur, is_rel_br, fpu_ud_d2, fpu_nm_d2;
        logic        sys_pm_d2, sys_ud_d2, sys_gp_d2;
        logic        f_ud, f_gp, f_pf;
        logic [3:0]  f_pferr, mbytes_d2;
        logic [4:0]  sa, sb, sd;
        logic        sa_hi, sb_hi, sd_hi;
        op_sz_e      esz;
        alu_op_e     ealu;
        mem_op_e     emem;
        logic [31:0] uimm_sext, d2_next_eip_c, rel_tgt_c;
        logic [2:0]  tseg, eseg;
        logic [2:0]  reg_f, rm_f;
        seg_desc_t   sdsc;
        logic        is_seg_d2, is_lin_ph_d2;

        c       = d2_ctx_q;
        in_val  = d2_val_q;
        is_ur   = d2_is_urom_q;
        u       = d2_uop_q;
        f_ud    = d2_fault_ud_q;
        f_gp    = d2_fault_gp_q;
        f_pf    = d2_fault_pf_q;
        f_pferr = d2_pf_err_q;

        reg_f = (!c.is_0f && c.opcode >= 8'h91 && c.opcode <= 8'h97) ? 3'd0 : c.modrm[5:3];
        rm_f  = (!c.is_0f && c.opcode >= 8'h91 && c.opcode <= 8'h97) ? c.opcode[2:0] : c.modrm[2:0];
        tseg  = get_target_seg(c);

        case (u.sz_mode)
            2'd1:    esz = OSZ_8;
            2'd2:    esz = OSZ_16;
            2'd3:    esz = ((u.aux_op == 4'd7) && !c.op32) ? OSZ_16 : OSZ_32;
            default: esz = (u.aux_op == 4'd10 && u.alu_op != ALU_SEG_LD) ? (gate_is_32_q ? OSZ_32 : OSZ_16) :
                           (u.aux_op == 4'd11 && u.alu_op != ALU_SEG_LD) ? (seg_q[SEG_SS].d_b ? OSZ_32 : OSZ_16) : c.opsz;
        endcase

        ealu = u.alu_op;
        emem = u.mem_op;
        sa   = u.src_a;
        sb   = u.src_b;
        sd   = u.dst;

        if (u.alu_op != ALU_SEG_LD && u.alu_op != ALU_DESC_CHK && u.alu_op != ALU_FLAG_OP &&
            u.alu_op != ALU_SYS_RD && u.alu_op != ALU_SYS_WR) begin
            if (u.aux_op == 4'd15) begin
                ealu = c.rmw_alu;
                if (!c.is_0f && (c.opcode == 8'h80 || c.opcode == 8'h81 || c.opcode == 8'h82 ||
                                 c.opcode == 8'h83 || c.opcode == 8'hC0 || c.opcode == 8'hC1)) begin
                    sb = R_INST_IMM;
                end else if (!c.is_0f && (c.opcode == 8'hD0 || c.opcode == 8'hD1)) begin
                    sb      = R_UIMM;
                    u.u_imm = 11'd1;
                end else if (!c.is_0f && (c.opcode == 8'hD2 || c.opcode == 8'hD3)) begin
                    sb = R_ECX;
                end else if (c.is_0f && (c.opcode == 8'hBA || c.opcode == 8'hA4 || c.opcode == 8'hAC)) begin
                    sb = R_INST_IMM;
                end else if (c.is_0f && (c.opcode == 8'hA5 || c.opcode == 8'hAD)) begin
                    sb = R_ECX;
                end
            end
            if (u.aux_op == 4'd2 && !c.is_mem) begin
                emem = MEM_NONE;
                if (u.mem_op == MEM_RD_SEG) sb = R_INST_RM;
            end
            if (u.aux_op == 4'd3 && c.opsz == OSZ_8) sd = R_NONE;
            if (u.aux_op == 4'd4 && c.is_0f && c.opcode == 8'hAF) sb = R_INST_REG;
        end

        sys_pm_d2 = cr0_q[0] && !eflags_q[FL_VM];
        sys_ud_d2 = !in_exc_deliv_q && (
                    (!sys_pm_d2 && ((!c.is_0f && (c.opcode == 8'h63)) ||
                                    (c.is_0f  && (c.opcode == 8'h00 || c.opcode == 8'h02 || c.opcode == 8'h03)))) ||
                    (cr4_q[3] && c.is_0f && (c.opcode == 8'h21 || c.opcode == 8'h23) &&
                     (c.modrm[5:3] == 3'd4 || c.modrm[5:3] == 3'd5)));
        sys_gp_d2 = !in_exc_deliv_q && !sys_ud_d2 && (
                    ((cpl_q != 2'd0) && c.is_0f && (
                        (c.opcode == 8'h00 && (c.modrm[5:4] == 2'b01)) ||
                        (c.opcode == 8'h01 && ((c.modrm[5:4] == 2'b01) || (c.modrm[5:3] == 3'd6))))) ||
                    (eflags_q[FL_VM] && (eflags_q[13:12] != 2'b11) && (!cr4_q[0] || c.op32) &&
                     !c.is_0f && (c.opcode == 8'h9D)));

        fpu_ud_d2 = (d2_uop_q.alu_op == ALU_FPU_MMX) && c.is_mmx && cr0_q[2];
        fpu_nm_d2 = (d2_uop_q.alu_op == ALU_FPU_MMX) && !fpu_ud_d2 && (
                    (c.is_mmx && cr0_q[3]) ||
                    (c.is_fwait && cr0_q[1] && cr0_q[3]) ||
                    (!c.is_mmx && !c.is_fwait && (cr0_q[2] || cr0_q[3])));
        if (fpu_ud_d2 || fpu_nm_d2 || sys_ud_d2 || sys_gp_d2) begin
            emem = MEM_NONE;
        end else if (d2_uop_q.alu_op == ALU_FPU_MMX && d2_uop_q.u_imm == 11'd0) begin
            if (c.is_mem) begin
                emem = c.fpu_mem_rd ? MEM_RD_SEG : MEM_WR_SEG;
            end else if (!c.is_mmx && c.opcode == 8'hDF && c.modrm == 8'hE0) begin
                sd = R_EAX;
            end else if (c.is_mmx && c.opcode == 8'h7E) begin
                sd = R_INST_RM;
            end
        end

        uimm_sext = {{21{u.u_imm[10]}}, u.u_imm};
        if (u.alu_op != ALU_SEG_LD && u.alu_op != ALU_DESC_CHK && u.alu_op != ALU_FLAG_OP &&
            u.alu_op != ALU_SYS_RD && u.alu_op != ALU_SYS_WR) begin
            if (u.aux_op == 4'd5 && !c.op32) uimm_sext = 32'd2;
            if (u.aux_op == 4'd12)           uimm_sext = 32'hFFFF_FDFF;
            if (u.aux_op == 4'd13)           uimm_sext = 32'h0000_FE00;
            if (u.aux_op == 4'd11 && c.opcode != 8'hCA && c.opcode != 8'hC8) sb = R_ZERO;
        end

        is_rel_br = (ealu == ALU_ADD) &&
                    (u.br_op == BR_ARCH_JMP || u.br_op == BR_ARCH_JCC || u.br_op == BR_ARCH_CALL);
        if (is_rel_br) begin
            sa = R_ZERO;
            sb = R_UIMM;
        end
        d2_next_eip_c = DOS_ULTIMATE ? d2_next_eip_q : (c.eip + {28'd0, c.inst_len});
        rel_tgt_c     = DOS_ULTIMATE ? d2_rel_tgt_q  : (d2_next_eip_c + c.imm);

        is_lin_ph_d2 = (d2_uop_q.mem_op == MEM_RD_LIN  || d2_uop_q.mem_op == MEM_WR_LIN ||
                        d2_uop_q.mem_op == MEM_RD_PHYS || d2_uop_q.mem_op == MEM_WR_PHYS);
        is_seg_d2    = !is_lin_ph_d2 && (d2_uop_q.mem_op != MEM_IO);
        eseg = (is_seg_d2 && d2_uop_q.seg_sel == SEG_DS &&
                d2_uop_q.agu_mode != AGU_PUSH && d2_uop_q.agu_mode != AGU_POP &&
                d2_uop_q.agu_mode != AGU_STR_DI) ? c.seg : d2_uop_q.seg_sel;
        sdsc = seg_q[eseg];

        case (esz)
            OSZ_8:   mbytes_d2 = 4'd1;
            OSZ_16:  mbytes_d2 = 4'd2;
            OSZ_32:  mbytes_d2 = 4'd4;
            default: mbytes_d2 = 4'd8;
        endcase
        if (d2_uop_q.alu_op == ALU_MOVZX8 || d2_uop_q.alu_op == ALU_MOVSX8) begin
            mbytes_d2 = 4'd1;
        end else if (d2_uop_q.alu_op == ALU_MOVZX16 || d2_uop_q.alu_op == ALU_MOVSX16) begin
            mbytes_d2 = 4'd2;
        end else if (d2_uop_q.alu_op == ALU_FPU_MMX &&
                     (d2_uop_q.u_imm == 11'd5 || d2_uop_q.u_imm == 11'd7 || d2_uop_q.u_imm == 11'd8)) begin
            mbytes_d2 = 4'd8;
        end else if (d2_uop_q.alu_op == ALU_FPU_MMX && d2_uop_q.u_imm == 11'd0 && c.is_mem) begin
            case (c.fpu_mem_sz)
                FPU_MEM_16: mbytes_d2 = 4'd2;
                FPU_MEM_32: mbytes_d2 = 4'd4;
                default:    mbytes_d2 = 4'd8;
            endcase
        end

        d2_out_c                = '0;
        d2_out_c.valid          = in_val;
        d2_out_c.is_urom        = is_ur;
        d2_out_c.uop.u_end      = u.u_end;
        d2_out_c.uop.src_a      = sa;
        d2_out_c.uop.src_b      = sb;
        d2_out_c.uop.seg_sel    = u.seg_sel;
        d2_out_c.uop.mem_op     = emem;
        d2_out_c.uop.flag_mode  = u.flag_mode;
        d2_out_c.uop.br_op      = u.br_op;
        d2_out_c.uop.agu_mode   = u.agu_mode;
        d2_out_c.uop.aux_op     = u.aux_op;
        d2_out_c.uop.u_imm      = u.u_imm;
        d2_out_c.eff_alu        = ealu;
        d2_out_c.eff_sz         = esz;
        d2_out_c.mem_bytes      = mbytes_d2;
        d2_out_c.target_seg     = tseg;
        d2_out_c.eff_seg        = eseg;
        d2_out_c.seg_ar321      = sdsc.ar[3:1];
        d2_out_c.seg_db         = sdsc.d_b;
        d2_out_c.seg_usable     = sdsc.usable;
        d2_out_c.seg_flat       = seg_flat_q[eseg];
        d2_out_c.eff_lock       = c.lock || (is_ur && (u.aux_op == 4'd1) &&
                                             (emem == MEM_RD_SEG || emem == MEM_WR_SEG));

        d2_out_c.meta.eip         = c.eip;
        d2_out_c.meta.inst_len    = c.inst_len;
        d2_out_c.meta.pred_tgt_ok = (((esz == OSZ_16) ? {16'd0, rel_tgt_c[15:0]} : rel_tgt_c) == c.pred_target);
        d2_out_c.meta.pred_taken  = c.pred_taken;
        d2_out_c.meta.opcode      = c.opcode;
        d2_out_c.meta.modrm       = c.modrm;
        d2_out_c.meta.imm8        = c.imm[7:0];
        d2_out_c.meta.is_0f       = c.is_0f;
        d2_out_c.meta.op32        = c.op32;
        d2_out_c.meta.ad32        = c.ad32;
        d2_out_c.meta.cc          = c.cc;
        d2_out_c.meta.is_mem      = c.is_mem;
        d2_out_c.meta.is_mmx      = c.is_mmx;
        d2_out_c.meta.is_fwait    = c.is_fwait;
        d2_out_c.meta.fpu_mem_sz  = c.fpu_mem_sz;
        d2_out_c.meta.rep         = c.rep;
        d2_out_c.meta.fstr_step   = d2_fstr_step_q;
        d2_out_c.meta.fstr_yield  = d2_fstr_yield_q;

        d2_out_c.pop_inc = {13'd0, mbytes_d2} + ((u.br_op == BR_ARCH_RET && u.aux_op[0]) ? {1'b0, c.imm[15:0]} : 17'd0);

        // Destination register ID
        sd_hi = 1'b0;
        if (sd == R_INST_REG) begin
            sd_hi           = c.hi8_reg && (esz == OSZ_8);
            d2_out_c.dst_id = {2'b00, sd_hi ? {1'b0, reg_f[1:0]} : reg_f};
        end else if (sd == R_INST_RM) begin
            sd_hi           = c.hi8_rm && (esz == OSZ_8);
            d2_out_c.dst_id = {2'b00, sd_hi ? {1'b0, rm_f[1:0]} : rm_f};
        end else if (sd < 5'd16) begin
            sd_hi           = (u.aux_op[0] && !c.is_0f && (c.opcode >= 8'hB0 && c.opcode <= 8'hB7));
            d2_out_c.dst_id = sd;
        end else begin
            d2_out_c.dst_id = R_NONE;
        end
        d2_out_c.dst_hi8 = sd_hi;

        // Source A & B register IDs (register values read in M2; literals packed into lit_val).
        sa_hi = 1'b0;
        if (sa == R_INST_REG) begin
            sa_hi             = c.hi8_reg && (esz == OSZ_8);
            d2_out_c.src_a_id = {2'b00, sa_hi ? {1'b0, reg_f[1:0]} : reg_f};
        end else if (sa == R_INST_RM) begin
            sa_hi             = c.hi8_rm && (esz == OSZ_8);
            d2_out_c.src_a_id = {2'b00, sa_hi ? {1'b0, rm_f[1:0]} : rm_f};
        end else if (sa < 5'd16) begin
            d2_out_c.src_a_id = sa;
        end else begin
            d2_out_c.src_a_id = R_NONE;
        end
        d2_out_c.src_a_hi8 = sa_hi;

        sb_hi = 1'b0;
        if (sb == R_INST_REG) begin
            sb_hi             = c.hi8_reg && (esz == OSZ_8);
            d2_out_c.src_b_id = {2'b00, sb_hi ? {1'b0, reg_f[1:0]} : reg_f};
        end else if (sb == R_INST_RM) begin
            sb_hi             = c.hi8_rm && ((esz == OSZ_8) || ealu == ALU_MOVZX8 || ealu == ALU_MOVSX8);
            d2_out_c.src_b_id = {2'b00, sb_hi ? {1'b0, rm_f[1:0]} : rm_f};
        end else if (sb < 5'd16) begin
            d2_out_c.src_b_id = sb;
        end else begin
            d2_out_c.src_b_id = R_NONE;
        end
        d2_out_c.src_b_hi8 = sb_hi;

        // Compact literal operand mux (R_SEG_* reads moved to EX s1_seg_dsc_o).
        if (DOS_ULTIMATE) begin
            automatic logic rel_br_fast, use_neip_fast, rmw_imm_c, rmw_one_c, not_sys_c, use_imm_fast;
            automatic logic [31:0] uimm_fast;
            rel_br_fast   = (d2_uop_q.alu_op == ALU_ADD) &&
                            (d2_uop_q.br_op == BR_ARCH_JMP || d2_uop_q.br_op == BR_ARCH_JCC || d2_uop_q.br_op == BR_ARCH_CALL);
            use_neip_fast = (d2_uop_q.src_a == R_NEXT_EIP) || (d2_uop_q.src_b == R_NEXT_EIP);
            rmw_imm_c     = (!c.is_0f && (c.opcode == 8'h80 || c.opcode == 8'h81 || c.opcode == 8'h82 ||
                                          c.opcode == 8'h83 || c.opcode == 8'hC0 || c.opcode == 8'hC1)) ||
                            (c.is_0f  && (c.opcode == 8'hBA || c.opcode == 8'hA4 || c.opcode == 8'hAC));
            rmw_one_c     = !c.is_0f && (c.opcode == 8'hD0 || c.opcode == 8'hD1);
            not_sys_c     = (d2_uop_q.alu_op != ALU_SEG_LD) && (d2_uop_q.alu_op != ALU_DESC_CHK) &&
                            (d2_uop_q.alu_op != ALU_FLAG_OP) && (d2_uop_q.alu_op != ALU_SYS_RD) &&
                            (d2_uop_q.alu_op != ALU_SYS_WR);
            use_imm_fast  = (d2_uop_q.src_a == R_INST_IMM) ||
                            ((not_sys_c && (d2_uop_q.aux_op == 4'd15)) ? rmw_imm_c : (d2_uop_q.src_b == R_INST_IMM));
            if (not_sys_c && (d2_uop_q.aux_op == 4'd15) && rmw_one_c)      uimm_fast = 32'd1;
            else if (not_sys_c && (d2_uop_q.aux_op == 4'd5) && !c.op32)    uimm_fast = 32'd2;
            else if (not_sys_c && (d2_uop_q.aux_op == 4'd12))              uimm_fast = 32'hFFFF_FDFF;
            else if (not_sys_c && (d2_uop_q.aux_op == 4'd13))              uimm_fast = 32'h0000_FE00;
            else                                                           uimm_fast = {{21{d2_uop_q.u_imm[10]}}, d2_uop_q.u_imm};

            if (f_pf)               d2_out_c.lit_val = c.pred_target;
            else if (rel_br_fast)   d2_out_c.lit_val = rel_tgt_c;
            else if (use_neip_fast) d2_out_c.lit_val = d2_next_eip_c;
            else if (use_imm_fast)  d2_out_c.lit_val = (not_sys_c && (d2_uop_q.aux_op == 4'd11)) ? {16'd0, c.imm[15:0]} : c.imm;
            else                    d2_out_c.lit_val = uimm_fast;
        end else begin
            if (f_pf)                                        d2_out_c.lit_val = c.pred_target;
            else if (is_rel_br)                              d2_out_c.lit_val = rel_tgt_c;
            else if (sa == R_NEXT_EIP || sb == R_NEXT_EIP)   d2_out_c.lit_val = d2_next_eip_c;
            else if (sa == R_INST_IMM || sb == R_INST_IMM)   d2_out_c.lit_val = (u.aux_op == 4'd11 && u.alu_op != ALU_SEG_LD) ? {16'd0, c.imm[15:0]} : c.imm;
            else if (sa == R_UIMM || sb == R_UIMM)           d2_out_c.lit_val = uimm_sext;
            else                                             d2_out_c.lit_val = 32'd0;
        end

        // AGU operand ID selection decoded directly from registered d2_uop_q & d2_ctx_q.
        d2_out_c.agu_base_id = R_NONE;
        d2_out_c.agu_idx_id  = R_NONE;
        d2_out_c.agu_scale   = 2'd0;
        d2_out_c.agu_disp    = 32'd0;

        case (d2_uop_q.agu_mode)
            AGU_INST_EA: begin
                if (c.has_base) d2_out_c.agu_base_id = {2'b00, c.base_reg};
                if (c.has_idx)  d2_out_c.agu_idx_id  = {2'b00, c.idx_reg};
                d2_out_c.agu_scale = c.scale;
                d2_out_c.agu_disp  = c.disp;
            end
            AGU_A_IMM: begin
                d2_out_c.agu_base_id = (d2_uop_q.src_a < 5'd16) ? d2_uop_q.src_a : R_NONE;
                d2_out_c.agu_disp    = uimm_sext;
            end
            AGU_A_B: begin
                d2_out_c.agu_base_id = (d2_uop_q.src_a < 5'd16) ? d2_uop_q.src_a : R_NONE;
                d2_out_c.agu_idx_id  = (d2_uop_q.aux_op == 4'd9) ? R_T0 :
                                       (d2_uop_q.src_b < 5'd16)   ? d2_uop_q.src_b : R_NONE;
            end
            AGU_PUSH: begin
                d2_out_c.agu_base_id = R_ESP;
                d2_out_c.agu_disp    = (esz == OSZ_16) ? 32'hFFFF_FFFE : 32'hFFFF_FFFC;
            end
            AGU_POP:    d2_out_c.agu_base_id = R_ESP;
            AGU_STR_SI: d2_out_c.agu_base_id = d2_fstr_use_ea_q ? R_NONE : R_ESI;
            AGU_STR_DI: d2_out_c.agu_base_id = d2_fstr_use_ea_q ? R_NONE : R_EDI;
            AGU_PORT: begin
                if (!c.is_0f && (c.opcode[7:2] == 6'b1110_01)) begin
                    d2_out_c.agu_disp = {24'd0, c.imm[7:0]};
                end else begin
                    d2_out_c.agu_base_id = R_EDX;
                end
            end
        endcase

        d2_out_c.eff_sb_hi    = is_seg_d2 ? sdsc.base[31:16] : 16'd0;
        d2_out_c.eff_sb_hi_p1 = d2_out_c.eff_sb_hi + 16'd1;
        d2_out_c.lin_disp32   = d2_out_c.agu_disp + (is_seg_d2 ? sdsc.base : 32'd0);
        d2_out_c.need_b       = (d2_out_c.agu_base_id < 5'd16);
        d2_out_c.need_i       = (d2_out_c.agu_idx_id  < 5'd16);
        d2_out_c.base_is_esp  = (d2_out_c.agu_base_id == R_ESP);
        d2_out_c.use_ea16     = ((d2_uop_q.agu_mode == AGU_PUSH || d2_uop_q.agu_mode == AGU_POP) && !seg_q[SEG_SS].d_b) ||
                                (d2_uop_q.agu_mode == AGU_A_IMM && !is_lin_ph_d2 &&
                                 ((d2_uop_q.seg_sel == SEG_SS) ? !seg_q[SEG_SS].d_b : !c.ad32)) ||
                                (d2_uop_q.agu_mode == AGU_PORT) ||
                                ((d2_uop_q.agu_mode == AGU_INST_EA || d2_uop_q.agu_mode == AGU_STR_SI ||
                                  d2_uop_q.agu_mode == AGU_STR_DI  || d2_uop_q.agu_mode == AGU_A_B) &&
                                 !c.ad32 && !is_lin_ph_d2);

        begin
            automatic logic [31:0] base_reg_v = d2_out_c.agu_base_id[3] ?
                                                tmp_q[d2_uop_q.src_a[2:0]] :
                                                gpr_q[d2_out_c.agu_base_id[2:0]];
            automatic logic [31:0] base_raw   = d2_fstr_use_ea_q ? d2_fstr_ea_q :
                                                (d2_out_c.need_b ? base_reg_v : 32'd0);
            d2_out_c.agu_base_val = bypass_wb_2way(d2_out_c.agu_base_id, base_raw, ex_wb_q);
        end
        begin
            // Share one 8:1 GPR read for agu_idx and decouple AGU_INST_EA (<< c.scale) from
            // AGU_A_B (aux_op==9 / src_b) so d2_uop_q.aux_op never serializes ahead of << scale.
            automatic logic [2:0]  idx_gpr_sel = (d2_uop_q.agu_mode == AGU_INST_EA) ? c.idx_reg : d2_uop_q.src_b[2:0];
            automatic logic [31:0] idx_gpr_v   = gpr_q[idx_gpr_sel];
            automatic logic [4:0]  ea_idx_id   = c.has_idx ? {2'b00, c.idx_reg} : R_NONE;
            automatic logic [31:0] ea_idx_v    = bypass_wb_2way(ea_idx_id, c.has_idx ? idx_gpr_v : 32'd0, ex_wb_q) << c.scale;
            automatic logic        ab_use_t0   = (d2_uop_q.aux_op == 4'd9) || (d2_uop_q.src_b == R_T0);
            automatic logic [4:0]  ab_gpr_id   = (d2_uop_q.src_b < 5'd16) ? d2_uop_q.src_b : R_NONE;
            automatic logic [31:0] ab_t0_v     = bypass_wb_2way(R_T0, tmp_q[0], ex_wb_q);
            automatic logic [31:0] ab_gpr_v    = bypass_wb_2way(ab_gpr_id, (d2_uop_q.src_b < 5'd8) ? idx_gpr_v : 32'd0, ex_wb_q);
            automatic logic [31:0] ab_idx_v    = ab_use_t0 ? ab_t0_v : ab_gpr_v;
            d2_out_c.agu_idx_val = (d2_uop_q.agu_mode == AGU_INST_EA) ? ea_idx_v :
                                   (d2_uop_q.agu_mode == AGU_A_B)     ? ab_idx_v : 32'd0;
        end

        if (f_pf) begin
            d2_out_c.fault_valid   = 1'b1;
            d2_out_c.fault_vec     = EXC_PF;
            d2_out_c.fault_err     = f_pferr;
            d2_out_c.fault_has_err = 1'b1;
        end else if (f_gp) begin
            d2_out_c.fault_valid   = 1'b1;
            d2_out_c.fault_vec     = EXC_GP;
            d2_out_c.fault_err     = 4'd0;
            d2_out_c.fault_has_err = 1'b1;
        end else if (f_ud || sys_ud_d2 || fpu_ud_d2) begin
            d2_out_c.fault_valid   = 1'b1;
            d2_out_c.fault_vec     = EXC_UD;
            d2_out_c.fault_err     = 4'd0;
            d2_out_c.fault_has_err = 1'b0;
        end else if (sys_gp_d2) begin
            d2_out_c.fault_valid   = 1'b1;
            d2_out_c.fault_vec     = EXC_GP;
            d2_out_c.fault_err     = 4'd0;
            d2_out_c.fault_has_err = 1'b1;
        end else if (fpu_nm_d2) begin
            d2_out_c.fault_valid   = 1'b1;
            d2_out_c.fault_vec     = EXC_NM;
            d2_out_c.fault_err     = 4'd0;
            d2_out_c.fault_has_err = 1'b0;
        end
    end

    function automatic logic [15:0] dst_mask16(input logic vok, input logic [4:0] did);
        return (vok && !did[4]) ? (16'h0001 << did[3:0]) : 16'h0000;
    endfunction

    logic        a1_snarf_base_en_q, a1_snarf_idx_en_q;
    logic [31:0] a1_snarf_base_val_q, a1_snarf_idx_val_q;
    logic [15:0] a1_bi_noesp_mask_q;
    logic        a1_idx_is_esp_q;
    logic [15:0] a1_m1_skid_mask_q, a1_m1_mask_q, m2a_skid_mask_q, m1_m2_mask_q, ex_wb_dst_mask_q;
    wire         a1_wb_base_dst_hit = ex_wb_q.dst_we && (ex_wb_q.dst_id == d2_a1_q.agu_base_id);
    wire         a1_wb_base_snarf   = a1_wb_base_dst_hit ||
                                      (ex_wb_q.esp_we && (d2_a1_q.agu_base_id == R_ESP));
    wire [31:0]  a1_wb_base_data    = a1_wb_base_dst_hit ? ex_wb_q.dst_val : ex_wb_q.esp_val;
    wire         a1_wb_idx_snarf    = ex_wb_q.dst_we && (ex_wb_q.dst_id == d2_a1_q.agu_idx_id);
    wire [31:0]  a1_wb_idx_sh_c     = ex_wb_q.dst_val << d2_a1_q.agu_scale;

    always_ff @(posedge clk_cpu) begin
        if (!wb_stall && a1_wb_base_snarf) a1_snarf_base_val_q <= a1_wb_base_data;
        if (!wb_stall && a1_wb_idx_snarf)  a1_snarf_idx_val_q  <= a1_wb_idx_sh_c;

        if (hard_rst || front_flush || !d2_hold) begin
            a1_snarf_base_en_q <= 1'b0;
            a1_snarf_idx_en_q  <= 1'b0;
        end else if (!wb_stall) begin
            if (a1_wb_base_snarf) a1_snarf_base_en_q <= 1'b1;
            if (a1_wb_idx_snarf)  a1_snarf_idx_en_q  <= 1'b1;
        end

        if (hard_rst || front_flush) begin
            d2_a1_q.valid       <= 1'b0;
            d2_a1_q.fault_valid <= 1'b0;
            a1_bi_noesp_mask_q  <= 16'd0;
            a1_idx_is_esp_q     <= 1'b0;
        end else if (!d2_hold) begin
            if (d2_ret_stall) begin
                d2_a1_q.valid      <= 1'b0;
                a1_bi_noesp_mask_q <= 16'd0;
                a1_idx_is_esp_q    <= 1'b0;
            end else begin
                d2_a1_q <= d2_out_c;
                if (DOS_ULTIMATE) begin
                    a1_bi_noesp_mask_q <= ((d2_out_c.need_b && !d2_out_c.base_is_esp) ? (16'h0001 << d2_out_c.agu_base_id[3:0]) : 16'h0000) |
                                          ((d2_out_c.need_i && (d2_out_c.agu_idx_id != R_ESP)) ? (16'h0001 << d2_out_c.agu_idx_id[3:0]) : 16'h0000);
                    a1_idx_is_esp_q    <= d2_out_c.need_i && (d2_out_c.agu_idx_id == R_ESP);
                end
                if (d2_raw_is_ret) ret_pred_tgt_q <= d2_ctx_q.pred_target;
            end
        end
    end

    // =========================================================================
    // Stage A1: AGI Check, 3-Input AGU & Linear Address Generation -> DTLB Launch
    // =========================================================================
    (* maxfan = 16 *) logic a1_esp_mid_v_q;
    logic [31:0]            a1_esp_mid_val_q;
    logic [15:0]            a1_sb_mid_mask_q;

    wire a1_pipe_esp_any_c = (DOS_ULTIMATE && a1_m1_skid_q.esp_upd) ||
                             a1_m1_q.esp_upd ||
                             (DOS_ULTIMATE && m2a_skid_q.esp_upd) ||
                             m1_m2_q.esp_upd ||
                             (DOS_ULTIMATE ? a1_esp_mid_v_q : m2_ex_q.esp_upd);
    wire a1_pipe_esp_ov_c  = d2_a1_q.base_is_esp && a1_pipe_esp_any_c;

    always_comb begin
        if (DOS_ULTIMATE) begin
            logic [15:0] all6_mask;
            logic        pipe5_esp_dst, esp_b_haz, esp_i_haz;
            all6_mask     = a1_m1_skid_mask_q | a1_m1_mask_q | m2a_skid_mask_q |
                            m1_m2_mask_q | a1_sb_mid_mask_q | ex_wb_dst_mask_q;
            pipe5_esp_dst = a1_m1_skid_mask_q[4] | a1_m1_mask_q[4] | m2a_skid_mask_q[4] |
                            m1_m2_mask_q[4] | a1_sb_mid_mask_q[4];
            esp_b_haz     = d2_a1_q.base_is_esp && (pipe5_esp_dst || (ex_wb_dst_mask_q[4] && !a1_pipe_esp_any_c));
            esp_i_haz     = a1_idx_is_esp_q && (pipe5_esp_dst || ex_wb_dst_mask_q[4] || a1_pipe_esp_any_c);
            a1_ld_hazard  = d2_a1_q.valid && ((|(a1_bi_noesp_mask_q & all6_mask)) || esp_b_haz || esp_i_haz);
        end else begin
            logic       need_b, need_i;
            logic       m1_b_haz, m2_b_haz, mid_b_haz;
            logic       m1_i_haz, m2_i_haz, mid_i_haz, esp_i_haz;
            logic [4:0] bid, iid;

            bid       = d2_a1_q.agu_base_id;
            need_b    = d2_a1_q.need_b;
            m1_b_haz  = need_b && a1_m1_q.valid_ok && (a1_m1_q.dst_id == bid);
            m2_b_haz  = need_b && m1_m2_q.valid_ok && (m1_m2_q.dst_id == bid);
            mid_b_haz = need_b && (m2_ex_q.valid_ok && (m2_ex_q.dst_id == bid));

            iid       = d2_a1_q.agu_idx_id;
            need_i    = d2_a1_q.need_i;
            m1_i_haz  = need_i && a1_m1_q.valid_ok && (a1_m1_q.dst_id == iid);
            m2_i_haz  = need_i && m1_m2_q.valid_ok && (m1_m2_q.dst_id == iid);
            mid_i_haz = need_i && (m2_ex_q.valid_ok && (m2_ex_q.dst_id == iid));
            esp_i_haz = need_i && (iid == R_ESP) && (a1_m1_q.esp_upd || m1_m2_q.esp_upd || m2_ex_q.esp_upd);

            a1_ld_hazard = d2_a1_q.valid && (m1_b_haz || m2_b_haz || mid_b_haz ||
                                             m1_i_haz || m2_i_haz || mid_i_haz || esp_i_haz);
        end
    end

    a1_m1_t      a1_out_c;
    logic [15:0] a1_fast_lin16;

    (* keep = 1 *) logic [2:0] a1_idx_disp_lo3;
    (* keep = 1 *) logic       a1_cross_m2_c, a1_cross_m4_c, a1_cross_m8_c;

    always_comb begin
        logic [31:0] base_pre_wb, base_v, idx_sh, ea_raw, pop_inc, ea_c, lin32_fast, lin_c, esp_next_c;
        logic [2:0]  lin_lo3_fast;
        logic        wb_base_hit, wb_idx_hit, pipe_esp_ov, carry16, esp_do_c, seg_ar_err, is_ss_err_c;
        logic        is_seg_c, is_lin_c, is_phys_c, is_io_c, is_rd_c, is_wr_c;
        logic [3:0]  mbytes_c;
        logic        flat_ok;

        pop_inc  = 32'd0;
        mbytes_c = d2_a1_q.mem_bytes;

        is_seg_c  = (d2_a1_q.uop.mem_op == MEM_RD_SEG  || d2_a1_q.uop.mem_op == MEM_WR_SEG);
        is_lin_c  = (d2_a1_q.uop.mem_op == MEM_RD_LIN  || d2_a1_q.uop.mem_op == MEM_WR_LIN);
        is_phys_c = (d2_a1_q.uop.mem_op == MEM_RD_PHYS || d2_a1_q.uop.mem_op == MEM_WR_PHYS);
        is_io_c   = (d2_a1_q.uop.mem_op == MEM_IO);
        is_rd_c   = (d2_a1_q.uop.mem_op == MEM_RD_SEG  || d2_a1_q.uop.mem_op == MEM_RD_LIN ||
                     d2_a1_q.uop.mem_op == MEM_RD_PHYS || (is_io_c && !d2_a1_q.uop.aux_op[0]));
        is_wr_c   = (d2_a1_q.uop.mem_op == MEM_WR_SEG  || d2_a1_q.uop.mem_op == MEM_WR_LIN ||
                     d2_a1_q.uop.mem_op == MEM_WR_PHYS || (is_io_c && d2_a1_q.uop.aux_op[0]));

        base_pre_wb = a1_snarf_base_en_q ? a1_snarf_base_val_q : d2_a1_q.agu_base_val;
        if (d2_a1_q.base_is_esp) begin
            if (DOS_ULTIMATE && a1_m1_skid_q.esp_upd)    base_pre_wb = a1_m1_skid_q.esp_after_op;
            else if (a1_m1_q.esp_upd)                    base_pre_wb = a1_m1_q.esp_after_op;
            else if (DOS_ULTIMATE && m2a_skid_q.esp_upd) base_pre_wb = m2a_skid_q.esp_after_op;
            else if (m1_m2_q.esp_upd)                    base_pre_wb = m1_m2_q.esp_after_op;
            else if (DOS_ULTIMATE && a1_esp_mid_v_q)     base_pre_wb = a1_esp_mid_val_q;
            else if (!DOS_ULTIMATE && m2_ex_q.esp_upd)   base_pre_wb = m2_ex_q.esp_after_op;
            else if (ex_wb_q.esp_we)                     base_pre_wb = ex_wb_q.esp_val;
        end
        wb_base_hit = ex_wb_q.dst_we && (ex_wb_q.dst_id == d2_a1_q.agu_base_id);
        pipe_esp_ov = a1_pipe_esp_ov_c;
        base_v      = (!DOS_ULTIMATE && wb_base_hit && !pipe_esp_ov) ? ex_wb_q.dst_val : base_pre_wb;

        wb_idx_hit  = ex_wb_q.dst_we && (ex_wb_q.dst_id == d2_a1_q.agu_idx_id);
        idx_sh      = (!DOS_ULTIMATE && wb_idx_hit) ? (ex_wb_q.dst_val << d2_a1_q.agu_scale) :
                      (a1_snarf_idx_en_q ? a1_snarf_idx_val_q : d2_a1_q.agu_idx_val);

        a1_idx_disp_lo3 = idx_sh[2:0] + d2_a1_q.lin_disp32[2:0];
        lin_lo3_fast    = base_v[2:0] + a1_idx_disp_lo3;
        a1_cross_m2_c   = (lin_lo3_fast == 3'd7);
        a1_cross_m4_c   = (lin_lo3_fast >= 3'd5);
        a1_cross_m8_c   = (lin_lo3_fast != 3'd0);
        lin32_fast      = base_v + idx_sh + d2_a1_q.lin_disp32;
        a1_fast_lin16   = lin32_fast[15:0];
        ea_raw          = base_v + idx_sh + d2_a1_q.agu_disp;

        ea_c    = d2_a1_q.use_ea16 ? {16'd0, ea_raw[15:0]} : ea_raw;
        carry16 = lin32_fast[16] ^ ea_raw[16] ^ d2_a1_q.eff_sb_hi[16];
        lin_c   = d2_a1_q.use_ea16 ? {(carry16 ? d2_a1_q.eff_sb_hi_p1 : d2_a1_q.eff_sb_hi), lin32_fast[15:0]} :
                                     lin32_fast;

        esp_do_c   = 1'b0;
        esp_next_c = base_v;
        if (d2_a1_q.uop.agu_mode == AGU_PUSH) begin
            esp_do_c   = 1'b1;
            esp_next_c = seg_q[SEG_SS].d_b ? ea_raw : {base_v[31:16], ea_raw[15:0]};
        end else if (d2_a1_q.uop.agu_mode == AGU_POP) begin
            esp_do_c   = 1'b1;
            pop_inc    = {15'd0, d2_a1_q.pop_inc};
            esp_next_c = seg_q[SEG_SS].d_b ? (base_v + pop_inc) : {base_v[31:16], (base_v[15:0] + pop_inc[15:0])};
        end

        flat_ok     = d2_a1_q.seg_flat && (!(cr0_q[0] && !(eflags_q[17] && (cpl_q == 2'd3)) && !in_smm_q) || !is_wr_c || (!d2_a1_q.seg_ar321[2] && d2_a1_q.seg_ar321[0]));
        is_ss_err_c = (d2_a1_q.eff_seg == SEG_SS);

        // Access-rights check applies only in Protected Mode (CR0.PE=1 && !(EFLAGS.VM && CPL==3) && !SMM); limit check runs in M1.
        seg_ar_err  = (cr0_q[0] && !(eflags_q[17] && (cpl_q == 2'd3)) && !in_smm_q) && is_seg_c && !flat_ok && !d2_a1_q.fault_valid && (
                      !d2_a1_q.seg_usable ||
                      (is_wr_c && (d2_a1_q.seg_ar321[2] || !d2_a1_q.seg_ar321[0])) ||
                      (is_rd_c &&  d2_a1_q.seg_ar321[2] && !d2_a1_q.seg_ar321[0]));

        a1_out_c               = '0;
        a1_out_c.valid         = d2_a1_q.valid && !a1_ld_hazard;
        a1_out_c.is_urom       = d2_a1_q.is_urom;
        a1_out_c.uop           = d2_a1_q.uop;
        a1_out_c.meta          = d2_a1_q.meta;
        a1_out_c.eff_alu       = d2_a1_q.eff_alu;
        a1_out_c.eff_sz        = d2_a1_q.eff_sz;
        a1_out_c.dst_id        = d2_a1_q.dst_id;
        a1_out_c.src_a_id      = d2_a1_q.src_a_id;
        a1_out_c.src_b_id      = d2_a1_q.src_b_id;
        a1_out_c.dst_hi8       = d2_a1_q.dst_hi8;
        a1_out_c.src_a_hi8     = d2_a1_q.src_a_hi8;
        a1_out_c.src_b_hi8     = d2_a1_q.src_b_hi8;
        a1_out_c.lit_val       = d2_a1_q.lit_val;
        a1_out_c.eff_seg       = d2_a1_q.eff_seg;
        a1_out_c.target_seg    = d2_a1_q.target_seg;
        a1_out_c.eff_lock      = d2_a1_q.eff_lock;
        a1_out_c.ea            = ea_c;
        a1_out_c.lin_addr      = lin_c;
        a1_out_c.cross_8b      = !is_io_c && (is_rd_c || is_wr_c) &&
                                 ((mbytes_c[1] && a1_cross_m2_c) ||
                                  (mbytes_c[2] && a1_cross_m4_c) ||
                                  (mbytes_c[3] && a1_cross_m8_c) ||
                                  (mbytes_c[3] && mbytes_c[1]));
        a1_out_c.seg_chk_lim   = is_seg_c && !flat_ok && !seg_ar_err && !d2_a1_q.fault_valid;
        a1_out_c.seg_exp_dn    = (cr0_q[0] && !(eflags_q[17] && (cpl_q == 2'd3)) && !in_smm_q) &&
                                 !d2_a1_q.seg_ar321[2] && d2_a1_q.seg_ar321[1];
        a1_out_c.seg_db        = d2_a1_q.seg_db;
        a1_out_c.mem_is_rd     = is_rd_c;
        a1_out_c.mem_is_wr     = is_wr_c;
        a1_out_c.mem_is_io     = is_io_c;
        a1_out_c.mem_is_lin    = is_lin_c;
        a1_out_c.mem_is_phys   = is_phys_c;
        a1_out_c.mem_bytes     = mbytes_c;
        a1_out_c.esp_after_op  = esp_next_c;
        a1_out_c.fault_valid   = d2_a1_q.fault_valid || seg_ar_err;
        a1_out_c.esp_upd       = a1_out_c.valid && !a1_out_c.fault_valid && esp_do_c;
        a1_out_c.valid_ok      = a1_out_c.valid && !a1_out_c.fault_valid;
        a1_out_c.fault_vec     = (!d2_a1_q.fault_valid && seg_ar_err) ? (is_ss_err_c ? EXC_SS : EXC_GP) : d2_a1_q.fault_vec;
        a1_out_c.fault_err     = (!d2_a1_q.fault_valid && seg_ar_err) ? 4'd0 : d2_a1_q.fault_err;
        a1_out_c.fault_has_err = (!d2_a1_q.fault_valid && seg_ar_err) ? 1'b1 : d2_a1_q.fault_has_err;
    end

    always_ff @(posedge clk_cpu) begin
        if (DOS_ULTIMATE && !m1_skid_hold_q && !m1_early_all) begin
            a1_m1_skid_q <= a1_out_c;
        end
        if (hard_rst || front_flush) begin
            a1_m1_q.valid            <= 1'b0;
            a1_m1_q.valid_ok         <= 1'b0;
            a1_m1_q.esp_upd          <= 1'b0;
            a1_m1_q.fault_valid      <= 1'b0;
            a1_m1_mask_q             <= 16'd0;
            a1_m1_skid_q.valid       <= 1'b0;
            a1_m1_skid_q.valid_ok    <= 1'b0;
            a1_m1_skid_q.esp_upd     <= 1'b0;
            a1_m1_skid_q.fault_valid <= 1'b0;
            a1_m1_skid_mask_q        <= 16'd0;
            m1_skid_hold_q           <= 1'b0;
        end else if (DOS_ULTIMATE) begin
            if (m1_skid_hold_q) begin
                if (!stall_from_m2 && !m1_stall) begin
                    m1_skid_hold_q           <= 1'b0;
                    a1_m1_q                  <= a1_m1_skid_q;
                    a1_m1_mask_q             <= a1_m1_skid_mask_q;
                    a1_m1_skid_q.valid       <= 1'b0;
                    a1_m1_skid_q.valid_ok    <= 1'b0;
                    a1_m1_skid_q.esp_upd     <= 1'b0;
                    a1_m1_skid_q.fault_valid <= 1'b0;
                    a1_m1_skid_mask_q        <= 16'd0;
                end
            end else if (!m1_early_all) begin
                if (m1_need_tlb_hit && !m1_dtlb_hit) begin
                    m1_skid_hold_q    <= 1'b1;
                    a1_m1_skid_mask_q <= dst_mask16(a1_out_c.valid_ok, a1_out_c.dst_id);
                end else begin
                    a1_m1_skid_q.valid       <= 1'b0;
                    a1_m1_skid_q.valid_ok    <= 1'b0;
                    a1_m1_skid_q.esp_upd     <= 1'b0;
                    a1_m1_skid_q.fault_valid <= 1'b0;
                    a1_m1_skid_mask_q        <= 16'd0;
                    a1_m1_q                  <= a1_out_c;
                    a1_m1_mask_q             <= dst_mask16(a1_out_c.valid_ok, a1_out_c.dst_id);
                end
            end else if (!stall_from_m2 && !m1_stall) begin
                a1_m1_q.valid       <= 1'b0;
                a1_m1_q.valid_ok    <= 1'b0;
                a1_m1_q.esp_upd     <= 1'b0;
                a1_m1_q.fault_valid <= 1'b0;
                a1_m1_mask_q        <= 16'd0;
            end
        end else if (!stall_from_m1) begin
            a1_m1_q <= a1_out_c;
        end
    end

    // =========================================================================
    // Stage M1: Segment Limit Check, M10K DTLB + PTW Resolve & L1D Index Launch
    // =========================================================================
    typedef enum logic [2:0] {
        M1_NORM    = 3'd0,
        M1_PTW_WT  = 3'd1,
        M1_B2_PREP = 3'd2,
        M1_B2_TLB  = 3'd3,
        M1_B2_PTW  = 3'd4
    } m1_fsm_e;

    m1_fsm_e     m1_st_q;
    logic [31:0] m1_hi_lin_q;
    (* dont_merge, maxfan = 16 *) logic m1_in_b2_q;
    logic        m1_pa_ov_en_q;
    logic [31:0] m1_pa_ov_q;
    logic        m1_b2_ov_en_q;
    logic [31:0] m1_pa_hi_q;
    logic        m1_pcd_ov_q;
    logic        m1_ptw_pf_q;
    logic        m1_flt_done_q;
    logic [3:0]  m1_ptw_err_q;
    logic [31:0] m1_pf_cr2_q;

    // Segment limit comparison on registered a1_m1_q.ea & committed seg_q[a1_m1_q.eff_seg].limit.
    logic m1_seg_lim_err;
    always_comb begin
        logic [31:0] seg_lim_m1;
        logic [32:0] end_off, hi_lim;
        logic [3:0]  mb_m1;
        seg_lim_m1 = seg_q[a1_m1_q.eff_seg].limit;
        mb_m1      = a1_m1_q.mem_bytes - 4'd1;
        end_off    = {1'b0, a1_m1_q.ea} + {29'd0, mb_m1};
        hi_lim     = a1_m1_q.seg_db ? 33'h0_FFFF_FFFF : 33'h0_0000_FFFF;
        if (a1_m1_q.seg_chk_lim) begin
            if (a1_m1_q.seg_exp_dn) begin
                m1_seg_lim_err = ({1'b0, a1_m1_q.ea} <= {1'b0, seg_lim_m1}) || (end_off > hi_lim);
            end else begin
                m1_seg_lim_err = (end_off > {1'b0, seg_lim_m1});
            end
        end else begin
            m1_seg_lim_err = 1'b0;
        end
    end

    (* dont_merge *) logic dtlb_cpl_user_q;
    wire        m1_pre_fault = a1_m1_q.fault_valid || m1_seg_lim_err;
    wire        m1_is_paged  = (a1_m1_q.mem_is_rd || a1_m1_q.mem_is_wr) &&
                               !a1_m1_q.mem_is_io && !a1_m1_q.mem_is_phys;
    wire        m1_usr_acc   = dtlb_cpl_user_q && !a1_m1_q.mem_is_lin;
    wire        m1_in_b2     = (m1_st_q == M1_B2_TLB || m1_st_q == M1_B2_PTW);
    wire        m1_cross_8b  = a1_m1_q.cross_8b;

    // Duplicated registered m1_in_b2_q selects m1_dtlb_vaddr without m1_st_q enum decode or A1->M1 muxing.
    assign m1_dtlb_vaddr = m1_in_b2_q ? m1_hi_lin_q : a1_m1_q.lin_addr;
    assign m1_dtlb_write = a1_m1_q.mem_is_wr;
    assign m1_dtlb_user  = m1_usr_acc;

    always_comb begin
        if (m1_st_q == M1_B2_PREP) begin
            a1_dtlb_vaddr = m1_hi_lin_q;
        end else if (DOS_ULTIMATE && m1_skid_hold_q && !m1_in_b2 && (m1_st_q != M1_PTW_WT)) begin
            a1_dtlb_vaddr = a1_m1_skid_q.lin_addr;
        end else if (stall_from_m1) begin
            a1_dtlb_vaddr = m1_in_b2 ? m1_hi_lin_q : a1_m1_q.lin_addr;
        end else begin
            a1_dtlb_vaddr = {16'd0, a1_fast_lin16};
        end
    end

    wire [31:0] m1_phys_a20    = {a1_m1_q.lin_addr[31:21], (sideband.a20m_n ? a1_m1_q.lin_addr[20] : 1'b0), a1_m1_q.lin_addr[19:0]};
    wire [31:0] m1_hi_phys_a20 = {m1_hi_lin_q[31:21],      (sideband.a20m_n ? m1_hi_lin_q[20]      : 1'b0), m1_hi_lin_q[19:0]};

    wire [31:0] m1_pa_b1 = m1_pa_ov_en_q       ? m1_pa_ov_q :
                           a1_m1_q.mem_is_phys ? m1_phys_a20 :
                           a1_m1_q.mem_is_io   ? a1_m1_q.ea : m1_dtlb_paddr;

    wire [31:0] m1_pa_b2 = m1_b2_ov_en_q       ? m1_pa_hi_q :
                           a1_m1_q.mem_is_phys ? m1_hi_phys_a20 : m1_dtlb_paddr;

    wire        m1_pcd_eff = m1_pa_ov_en_q ? m1_pcd_ov_q :
                             (a1_m1_q.mem_is_phys || a1_m1_q.mem_is_io) ? 1'b0 : m1_dtlb_pcd;

    wire        m1_b1_tlb_miss = m1_is_paged && !m1_pa_ov_en_q && !m1_dtlb_hit;
    wire        m1_b1_tlb_pf   = m1_is_paged && !m1_pa_ov_en_q && m1_dtlb_hit && m1_dtlb_perm_fault;
    wire        m1_b2_tlb_miss = m1_is_paged && !m1_b2_ov_en_q && !m1_dtlb_hit;
    wire        m1_b2_tlb_pf   = m1_is_paged && !m1_b2_ov_en_q && m1_dtlb_hit && m1_dtlb_perm_fault;

    wire        m1_any_pf = m1_ptw_pf_q ||
                            (m1_st_q == M1_NORM   && m1_b1_tlb_pf) ||
                            (m1_st_q == M1_B2_TLB && m1_b2_tlb_pf);

    logic        m1_ptw_req_q;
    logic        m1_ptw_b2_q;

    assign m1_needs_ptw = DOS_ULTIMATE
                          ? ((m1_st_q == M1_PTW_WT) || (m1_st_q == M1_B2_PTW))
                          : (a1_m1_q.valid && !m1_pre_fault && !m1_ptw_pf_q &&
                             ((m1_st_q == M1_NORM   && m1_b1_tlb_miss) ||
                              (m1_st_q == M1_B2_TLB && m1_b2_tlb_miss) ||
                              (m1_st_q == M1_PTW_WT) || (m1_st_q == M1_B2_PTW)));

    // PTW request arbitration: M1 DTLB has priority over F2A ITLB.
    // Under DOS_ULTIMATE=1, m1_ptw_req_q registers M1 DTLB miss by 1 cycle, eliminating
    // m1_seg_lim_err + m1_dtlb_hit M10K Tco completely from u_tlb_ptw.ptw_req_*.
    always_comb begin
        ptw_req_valid    = 1'b0;
        ptw_req_is_inst  = 1'b0;
        ptw_req_is_write = 1'b0;
        ptw_req_is_user  = 1'b0;
        ptw_req_vaddr    = 32'd0;

        if (DOS_ULTIMATE) begin
            if (m1_ptw_req_q && !ptw_busy && !front_flush) begin
                ptw_req_valid    = 1'b1;
                ptw_req_is_write = a1_m1_q.mem_is_wr;
                ptw_req_is_user  = m1_usr_acc;
                ptw_req_vaddr    = m1_ptw_b2_q ? m1_hi_lin_q : a1_m1_q.lin_addr;
            end else if (f1_itlb_ptw_req_q && !m1_needs_ptw && !ptw_busy && !front_flush && !dec_btb_recover) begin
                ptw_req_valid    = 1'b1;
                ptw_req_is_inst  = 1'b1;
                ptw_req_is_user  = (cpl_q == 2'd3);
                ptw_req_vaddr    = f2a_lin_q;
            end
        end else if (a1_m1_q.valid && !m1_pre_fault && !m1_ptw_pf_q && !ptw_busy && !front_flush &&
                     (m1_st_q == M1_NORM) && m1_b1_tlb_miss) begin
            ptw_req_valid    = 1'b1;
            ptw_req_is_write = a1_m1_q.mem_is_wr;
            ptw_req_is_user  = m1_usr_acc;
            ptw_req_vaddr    = a1_m1_q.lin_addr;
        end else if (a1_m1_q.valid && !m1_pre_fault && !m1_ptw_pf_q && !ptw_busy && !front_flush &&
                     (m1_st_q == M1_B2_TLB) && m1_b2_tlb_miss) begin
            ptw_req_valid    = 1'b1;
            ptw_req_is_write = a1_m1_q.mem_is_wr;
            ptw_req_is_user  = m1_usr_acc;
            ptw_req_vaddr    = m1_hi_lin_q;
        end else if (f1_itlb_ptw_req_q && !m1_needs_ptw && !ptw_busy && !front_flush && !dec_btb_recover) begin
            ptw_req_valid    = 1'b1;
            ptw_req_is_inst  = 1'b1;
            ptw_req_is_user  = (cpl_q == 2'd3);
            ptw_req_vaddr    = f2a_lin_q;
        end
    end

    // m1_stall depends strictly on registered flags + 1 late DTLB hit signal (zero LessThan20 / perm_fault).
    wire m1_stall_act         = a1_m1_q.valid && !a1_m1_q.fault_valid && !m1_flt_done_q;
    wire m1_local_stall_early = m1_stall_act && ((m1_st_q == M1_NORM && m1_cross_8b) ||
                                                 m1_st_q == M1_PTW_WT ||
                                                 m1_st_q == M1_B2_PREP ||
                                                 m1_st_q == M1_B2_PTW);
    assign m1_stall_early  = m1_local_stall_early ||
                             (DOS_ULTIMATE && ((m1_stall_act && (m1_st_q == M1_B2_TLB)) ||
                                               m1_skid_hold_q || a1_m1_skid_q.valid));
    assign m1_need_tlb_hit = m1_stall_act && m1_is_paged &&
                             ((m1_st_q == M1_NORM   && !m1_pa_ov_en_q) ||
                              (m1_st_q == M1_B2_TLB && !m1_b2_ov_en_q));
    assign m1_stall        = m1_local_stall_early || (m1_need_tlb_hit && !m1_dtlb_hit);

    m1_m2_t      m1_out_c;
    logic [31:0] m1_cr2_cand_c;
    always_comb begin
        logic [3:0] pf_err_eff;
        logic       seg_only_flt;
        pf_err_eff    = m1_ptw_pf_q ? m1_ptw_err_q : {1'b0, m1_usr_acc, a1_m1_q.mem_is_wr, 1'b1};
        seg_only_flt  = !a1_m1_q.fault_valid && m1_seg_lim_err;
        m1_cr2_cand_c = a1_m1_q.fault_valid    ? a1_m1_q.lit_val :
                        m1_ptw_pf_q            ? m1_pf_cr2_q     :
                        (m1_st_q == M1_B2_TLB) ? m1_hi_lin_q     : a1_m1_q.lin_addr;

        m1_out_c               = '0;
        m1_out_c.valid         = a1_m1_q.valid;
        m1_out_c.is_urom       = a1_m1_q.is_urom;
        m1_out_c.uop           = a1_m1_q.uop;
        m1_out_c.meta          = a1_m1_q.meta;
        m1_out_c.eff_alu       = a1_m1_q.eff_alu;
        m1_out_c.eff_sz        = a1_m1_q.eff_sz;
        m1_out_c.dst_id        = a1_m1_q.dst_id;
        m1_out_c.src_a_id      = a1_m1_q.src_a_id;
        m1_out_c.src_b_id      = a1_m1_q.src_b_id;
        m1_out_c.dst_hi8       = a1_m1_q.dst_hi8;
        m1_out_c.src_a_hi8     = a1_m1_q.src_a_hi8;
        m1_out_c.src_b_hi8     = a1_m1_q.src_b_hi8;
        m1_out_c.lit_val       = a1_m1_q.lit_val;
        m1_out_c.eff_seg       = a1_m1_q.eff_seg;
        m1_out_c.target_seg    = a1_m1_q.target_seg;
        m1_out_c.eff_lock      = a1_m1_q.eff_lock;
        m1_out_c.ea            = a1_m1_q.ea;
        m1_out_c.pa_off        = m1_pa_b1[2:0];
        m1_out_c.paddr_hi      = m1_pa_b2;
        m1_out_c.cross_8b      = m1_cross_8b;
        m1_out_c.pcd           = m1_pcd_eff;
        m1_out_c.mem_is_rd     = a1_m1_q.mem_is_rd;
        m1_out_c.mem_is_wr     = a1_m1_q.mem_is_wr;
        m1_out_c.mem_is_io     = a1_m1_q.mem_is_io;
        m1_out_c.mem_bytes     = a1_m1_q.mem_bytes;
        m1_out_c.valid_ok      = a1_m1_q.valid && !(m1_pre_fault || m1_any_pf);
        m1_out_c.esp_after_op  = a1_m1_q.esp_after_op;
        m1_out_c.esp_upd       = !(m1_pre_fault || m1_any_pf) && a1_m1_q.esp_upd;
        m1_out_c.fault_valid   = m1_pre_fault || m1_any_pf;
        if (a1_m1_q.fault_valid) begin
            m1_out_c.fault_vec     = a1_m1_q.fault_vec;
            m1_out_c.fault_err     = a1_m1_q.fault_err;
            m1_out_c.fault_has_err = a1_m1_q.fault_has_err;
        end else if (seg_only_flt) begin
            m1_out_c.fault_vec     = (a1_m1_q.eff_seg == SEG_SS) ? EXC_SS : EXC_GP;
            m1_out_c.fault_err     = 4'd0;
            m1_out_c.fault_has_err = 1'b1;
        end else begin
            m1_out_c.fault_vec     = EXC_PF;
            m1_out_c.fault_err     = pf_err_eff;
            m1_out_c.fault_has_err = 1'b1;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (DOS_ULTIMATE && !m2a_hold_q && !m2_early_all) begin
            m2a_skid_q     <= m1_out_c;
            m2a_skid_cr2_q <= m1_cr2_cand_c;
            m2a_skid_pa_q  <= m1_pa_b1;
            m2a_skid_lin_q <= a1_m1_q.lin_addr;
        end
        if (DOS_ULTIMATE && !stall_from_m2 && !(m2_need_hit && (!l1d_m1_hit || m2_st_fwd_hazard))) begin
            m1_m2_q     <= m1_out_c;
            m1_m2_cr2_q <= m1_cr2_cand_c;
        end
        if (hard_rst || front_flush) begin
            m1_st_q             <= M1_NORM;
            m1_in_b2_q          <= 1'b0;
            m1_hi_lin_q         <= 32'd0;
            m1_pa_ov_en_q       <= 1'b0;
            m1_pa_ov_q          <= 32'd0;
            m1_b2_ov_en_q       <= 1'b0;
            m1_pa_hi_q          <= 32'd0;
            m1_pcd_ov_q         <= 1'b0;
            m1_ptw_pf_q         <= 1'b0;
            m1_flt_done_q       <= 1'b0;
            m1_ptw_err_q        <= 4'd0;
            m1_ptw_req_q        <= 1'b0;
            m1_ptw_b2_q         <= 1'b0;
            m1_m2_q.valid       <= 1'b0;
            m1_m2_q.valid_ok    <= 1'b0;
            m1_m2_q.esp_upd     <= 1'b0;
            m1_m2_q.fault_valid <= 1'b0;
            m1_m2_mask_q        <= 16'd0;
            m2a_skid_q.valid       <= 1'b0;
            m2a_skid_q.valid_ok    <= 1'b0;
            m2a_skid_q.esp_upd     <= 1'b0;
            m2a_skid_q.fault_valid <= 1'b0;
            m2a_skid_mask_q        <= 16'd0;
            if (!DOS_ULTIMATE) begin
                m1_m2_cr2_q    <= 32'd0;
                m2a_skid_cr2_q <= 32'd0;
                m2a_skid_pa_q  <= 32'd0;
                m2a_skid_lin_q <= 32'd0;
            end
            m2a_hold_q             <= 1'b0;
        end else begin
            if (DOS_ULTIMATE && m1_ptw_req_q && !ptw_busy) begin
                m1_ptw_req_q <= 1'b0;
            end

            if (!stall_from_m2) begin
                if (m1_stall) begin
                    if (!DOS_ULTIMATE || !(m2_need_hit && (!l1d_m1_hit || m2_st_fwd_hazard))) begin
                        m1_m2_q.valid    <= 1'b0;
                        m1_m2_q.valid_ok <= 1'b0;
                        m1_m2_q.esp_upd  <= 1'b0;
                        if (DOS_ULTIMATE) m1_m2_q.fault_valid <= 1'b0;
                        m1_m2_mask_q     <= 16'd0;
                    end
                    if (a1_m1_q.valid && (m1_pre_fault || m1_any_pf)) m1_flt_done_q <= 1'b1;
                end else begin
                    if (!DOS_ULTIMATE) begin
                        m1_m2_q      <= m1_out_c;
                        m1_m2_cr2_q  <= m1_cr2_cand_c;
                        m1_m2_mask_q <= dst_mask16(m1_out_c.valid_ok, m1_out_c.dst_id);
                    end else if (!(m2_need_hit && (!l1d_m1_hit || m2_st_fwd_hazard))) begin
                        m1_m2_mask_q <= a1_m1_mask_q;
                    end
                    m1_st_q       <= M1_NORM;
                    m1_in_b2_q    <= 1'b0;
                    m1_pa_ov_en_q <= 1'b0;
                    m1_b2_ov_en_q <= 1'b0;
                    m1_ptw_pf_q   <= 1'b0;
                    m1_flt_done_q <= 1'b0;
                end
            end else if (a1_m1_q.valid && (m1_pre_fault || m1_any_pf) && m1_stall) begin
                m1_flt_done_q <= 1'b1;
            end

            if (DOS_ULTIMATE) begin
                if (m2a_hold_q) begin
                    if (!stall_from_ex && !m2_stall) begin
                        m2a_hold_q <= 1'b0;
                        if (m2a_skid_q.valid) begin
                            m1_m2_q                <= m2a_skid_q;
                            m1_m2_cr2_q            <= m2a_skid_cr2_q;
                            m1_m2_mask_q           <= m2a_skid_mask_q;
                            m2a_skid_q.valid       <= 1'b0;
                            m2a_skid_q.valid_ok    <= 1'b0;
                            m2a_skid_q.esp_upd     <= 1'b0;
                            m2a_skid_q.fault_valid <= 1'b0;
                            m2a_skid_mask_q        <= 16'd0;
                        end else begin
                            m1_m2_q.valid       <= 1'b0;
                            m1_m2_q.valid_ok    <= 1'b0;
                            m1_m2_q.esp_upd     <= 1'b0;
                            m1_m2_q.fault_valid <= 1'b0;
                            m1_m2_mask_q        <= 16'd0;
                        end
                    end
                end else if (!m2_early_all) begin
                    if (m2_need_hit && (!l1d_m1_hit || m2_st_fwd_hazard)) begin
                        m2a_hold_q <= 1'b1;
                        if (!m1_stall && a1_m1_q.valid) begin
                            m2a_skid_mask_q <= a1_m1_mask_q;
                        end else begin
                            m2a_skid_q.valid       <= 1'b0;
                            m2a_skid_q.valid_ok    <= 1'b0;
                            m2a_skid_q.esp_upd     <= 1'b0;
                            m2a_skid_q.fault_valid <= 1'b0;
                            m2a_skid_mask_q        <= 16'd0;
                        end
                    end else begin
                        m2a_skid_q.valid       <= 1'b0;
                        m2a_skid_q.valid_ok    <= 1'b0;
                        m2a_skid_q.esp_upd     <= 1'b0;
                        m2a_skid_q.fault_valid <= 1'b0;
                        m2a_skid_mask_q        <= 16'd0;
                    end
                end
            end

            // Latch M1 PA/PCD override payloads purely from local M1 state (decoupled from stall_from_m2).
            if (m1_st_q == M1_NORM && !m1_pa_ov_en_q) begin
                m1_pa_ov_q  <= m1_pa_b1;
                m1_pcd_ov_q <= m1_pcd_eff;
            end else if (m1_st_q == M1_PTW_WT && (!DOS_ULTIMATE || !m1_ptw_req_q) && ptw_done && !ptw_fault) begin
                m1_pa_ov_q  <= ptw_paddr;
                m1_pcd_ov_q <= ptw_pcd;
            end
            if (m1_st_q == M1_B2_TLB && !m1_b2_ov_en_q) begin
                m1_pa_hi_q <= m1_pa_b2;
            end else if (m1_st_q == M1_B2_PTW && (!DOS_ULTIMATE || !m1_ptw_req_q) && ptw_done && !ptw_fault) begin
                m1_pa_hi_q <= ptw_paddr;
            end

            if (!m1_ptw_pf_q) begin
                m1_pf_cr2_q <= (m1_st_q == M1_B2_PTW) ? m1_hi_lin_q : a1_m1_q.lin_addr;
            end

            // Multi-cycle M1 PTW & Beat-2 TLB state transitions.
            case (m1_st_q)
                M1_NORM: begin
                    if (a1_m1_q.valid && !m1_pre_fault && !m1_any_pf) begin
                        if (m1_b1_tlb_miss) begin
                            if (DOS_ULTIMATE) begin
                                m1_ptw_req_q <= 1'b1;
                                m1_ptw_b2_q  <= 1'b0;
                                m1_st_q      <= M1_PTW_WT;
                            end else if (!ptw_busy) begin
                                m1_st_q <= M1_PTW_WT;
                            end
                        end else begin
                            if ((m1_cross_8b || stall_from_m2) && !m1_pa_ov_en_q) begin
                                m1_pa_ov_en_q <= 1'b1;
                            end
                            if (m1_cross_8b) begin
                                m1_hi_lin_q <= {a1_m1_q.lin_addr[31:3] + 29'd1, 3'b000};
                                m1_st_q     <= M1_B2_PREP;
                            end
                        end
                    end
                end

                M1_PTW_WT: begin
                    if ((!DOS_ULTIMATE || !m1_ptw_req_q) && ptw_done) begin
                        if (ptw_fault) begin
                            m1_ptw_pf_q   <= 1'b1;
                            m1_flt_done_q <= 1'b1;
                            m1_ptw_err_q  <= ptw_fault_err;
                            m1_st_q       <= M1_NORM;
                            m1_in_b2_q    <= 1'b0;
                        end else begin
                            m1_pa_ov_en_q <= 1'b1;
                            if (m1_cross_8b) begin
                                m1_hi_lin_q <= {a1_m1_q.lin_addr[31:3] + 29'd1, 3'b000};
                                m1_st_q     <= M1_B2_PREP;
                            end else begin
                                m1_st_q <= M1_NORM;
                            end
                        end
                    end
                end

                M1_B2_PREP: begin
                    m1_st_q    <= M1_B2_TLB;
                    m1_in_b2_q <= 1'b1;
                end

                M1_B2_TLB: begin
                    if (a1_m1_q.valid && !m1_pre_fault && !m1_any_pf) begin
                        if (m1_b2_tlb_miss) begin
                            if (DOS_ULTIMATE) begin
                                m1_ptw_req_q <= 1'b1;
                                m1_ptw_b2_q  <= 1'b1;
                                m1_st_q      <= M1_B2_PTW;
                            end else if (!ptw_busy) begin
                                m1_st_q <= M1_B2_PTW;
                            end
                        end else if (stall_from_m2 && !m1_b2_ov_en_q) begin
                            m1_b2_ov_en_q <= 1'b1;
                        end
                    end
                end

                M1_B2_PTW: begin
                    if ((!DOS_ULTIMATE || !m1_ptw_req_q) && ptw_done) begin
                        if (ptw_fault) begin
                            m1_ptw_pf_q   <= 1'b1;
                            m1_flt_done_q <= 1'b1;
                            m1_ptw_err_q  <= ptw_fault_err;
                            m1_st_q       <= M1_NORM;
                            m1_in_b2_q    <= 1'b0;
                        end else begin
                            m1_b2_ov_en_q <= 1'b1;
                            m1_st_q       <= M1_B2_TLB;
                        end
                    end
                end

                default: ;
            endcase
        end
    end

    // =========================================================================
    // Stage M2: Registered-PA L1D Tag Match, SB CAM Bypass, Rotator & 2-Port Reg Read
    // =========================================================================
    typedef enum logic [1:0] {
        M2_NORM    = 2'd0,
        M2_B2_PREP = 2'd1,
        M2_B2_RD   = 2'd2
    } m2_fsm_e;

    m2_fsm_e     m2_st_q;
    logic [63:0] m2_lo_save_q;
    (* maxfan = 16 *) logic [31:0] m2_cur_pa_q;

    wire m2_can_relaunch  = !m2_st_fwd_hazard && !stall_from_ex;
    wire m2_b2_norm_cross = m1_m2_q.valid && !m1_m2_q.fault_valid && m1_m2_q.mem_is_rd &&
                            (m2_st_q == M2_NORM) && m1_m2_q.cross_8b;

    // L1D synchronous M10K read launch driven purely by registered addresses.
    always_comb begin
        if (m2_st_q == M2_B2_PREP) begin
            l1d_a1_vaddr    = m2_cur_pa_q;
            l1d_m1_hold     = !m2_can_relaunch;
            l1d_a1_rd_valid = m2_can_relaunch;
            l1d_a1_is_io    = 1'b0;
            l1d_a1_lock     = m1_m2_q.eff_lock;
        end else if (DOS_ULTIMATE && m2a_hold_q) begin
            l1d_m1_hold  = m2_st_fwd_hazard || stall_from_ex;
            if (m2a_skid_q.valid) begin
                l1d_a1_vaddr    = ((L1D_SIZE_KB == 32) && !m2a_skid_q.fault_valid && !m2a_skid_q.mem_is_io)
                                  ? {m2a_skid_lin_q[31:13], m2a_skid_pa_q[12], m2a_skid_lin_q[11:0]}
                                  : m2a_skid_lin_q;
                l1d_a1_rd_valid = !m2a_skid_q.fault_valid && m2a_skid_q.mem_is_rd;
                l1d_a1_is_io    = m2a_skid_q.mem_is_io;
                l1d_a1_lock     = m2a_skid_q.eff_lock;
            end else begin
                l1d_a1_vaddr    = a1_m1_q.lin_addr;
                l1d_a1_rd_valid = 1'b0;
                l1d_a1_is_io    = m1_m2_q.mem_is_io;
                l1d_a1_lock     = m1_m2_q.eff_lock;
            end
        end else if (m2_early_all) begin
            l1d_a1_vaddr    = m2_b2_norm_cross ? m2_cur_pa_q : a1_m1_q.lin_addr;
            l1d_m1_hold     = m2_st_fwd_hazard || stall_from_ex;
            l1d_a1_rd_valid = 1'b0;
            l1d_a1_is_io    = m1_m2_q.mem_is_io;
            l1d_a1_lock     = m1_m2_q.eff_lock;
        end else begin
            l1d_a1_vaddr    = a1_m1_q.lin_addr;
            l1d_m1_hold     = DOS_ULTIMATE && m2_need_hit && m2_st_fwd_hazard;
            l1d_a1_rd_valid = a1_m1_q.valid && a1_m1_q.mem_is_rd;
            l1d_a1_is_io    = a1_m1_q.mem_is_io;
            l1d_a1_lock     = a1_m1_q.eff_lock;
        end
    end

    wire [7:0] m2_raw_be = (m1_m2_q.mem_bytes == 4'd1) ? 8'h01 :
                           (m1_m2_q.mem_bytes == 4'd2) ? 8'h03 :
                           (m1_m2_q.mem_bytes == 4'd4) ? 8'h0F : 8'hFF;

    wire m2_rd_act       = m1_m2_q.valid && !m1_m2_q.fault_valid && m1_m2_q.mem_is_rd;
    assign m2_need_hit   = m2_rd_act && (m2_st_q == M2_NORM || m2_st_q == M2_B2_RD);
    assign l1d_m1_paddr  = m2_cur_pa_q;
    assign l1d_m1_pcd    = m1_m2_q.pcd;
    assign l1d_m1_be     = (m2_st_q == M2_B2_RD) ? 8'hFF :
                           m1_m2_q.mem_is_io     ? m2_raw_be : (m2_raw_be << m1_m2_q.pa_off);
    assign l1d_m1_tlb_ok = m2_need_hit;

    // 9-bit page-offset qword [11:3] store-forwarding hazard check (includes M2B under DOS_ULTIMATE=1).
    wire [11:3] m2_chk_qaddr = m2_cur_pa_q[11:3];
    assign m2_st_fwd_hazard  = !m1_m2_q.mem_is_io && (
        (DOS_ULTIMATE && m2b_q.valid && !m2b_q.fault_valid && m2b_q.mem_is_wr && !m2b_q.mem_is_io &&
         ((m2b_paddr_q[11:3] == m2_chk_qaddr) || (m2b_q.cross_8b && (m2b_q.paddr_hi[11:3] == m2_chk_qaddr)))) ||
        (m2_ex_q.valid && !m2_ex_q.fault_valid && m2_ex_q.mem_is_wr && !m2_ex_q.mem_is_io &&
         ((m2_ex_q.paddr[11:3] == m2_chk_qaddr) || (m2_ex_q.cross_8b && (m2_ex_q.paddr_hi[11:3] == m2_chk_qaddr)))) ||
        (ex_wb_q.mem_wr && !ex_wb_q.mem_is_io &&
         ((ex_wb_q.mem_paddr[11:3] == m2_chk_qaddr) || (ex_wb_q.mem_cross_8b && (ex_wb_q.mem_paddr_hi[11:3] == m2_chk_qaddr))))
    );

    wire m2_local_stall_early = m2_rd_act && ((m2_st_q == M2_B2_PREP) ||
                                              (m2_st_q == M2_NORM && m1_m2_q.cross_8b) ||
                                              (!DOS_ULTIMATE && m2_need_hit && m2_st_fwd_hazard));
    assign m2_stall_early = m2_local_stall_early || (DOS_ULTIMATE && (m2a_hold_q || m2a_skid_q.valid));
    assign m2_stall       = m2_local_stall_early || (m2_need_hit && (!l1d_m1_hit || m2_st_fwd_hazard));

    // Stage M2B inputs (registered from M2A under DOS_ULTIMATE=1, direct from M2 under DOS_ULTIMATE=0).
    assign m2_in = DOS_ULTIMATE ? m2b_q : m1_m2_q;
    wire [31:0] m2_pa_in    = DOS_ULTIMATE ? m2b_paddr_q     : (m1_m2_q.fault_valid ? m1_m2_cr2_q : m2_cur_pa_q);
    wire [63:0] m2_rdata_in = DOS_ULTIMATE ? m2b_raw_rdata_q : l1d_m1_rdata;
    wire [63:0] m2_lo_in    = DOS_ULTIMATE ? m2b_lo_save_q   : m2_lo_save_q;
    wire        m2_b2_in    = DOS_ULTIMATE ? m2b_b2_rd_q     : (m2_st_q == M2_B2_RD);
    wire        m2_blk_in   = DOS_ULTIMATE ? 1'b0            : m2_stall;

    logic [31:0] m2_rotated_lo_c;
    logic [2:0]  m2_rot_sh_c;
    logic [63:0] m2_ex_raw_rdata_q;
    logic [31:0] m2_ex_lo_save_hi_q;
    logic [2:0]  m2_ex_rot_sh_q;
    logic        m2_ex_b2_rd_q;

    always_comb begin
        logic [55:0] r4_lo;
        logic [31:0] rot_lo;
        logic [3:0]  keep_lo;

        m2_rot_sh_c = m2_in.mem_is_io ? 3'd0 : m2_in.pa_off;

        case ({m2_b2_in, m2_rot_sh_c[2]})
            2'b00:   r4_lo = m2_rdata_in[55:0];
            2'b01:   r4_lo = {24'd0, m2_rdata_in[63:32]};
            2'b10:   r4_lo = m2_lo_in[55:0];
            default: r4_lo = {m2_rdata_in[23:0], m2_lo_in[63:32]};
        endcase

        case (m2_rot_sh_c[1:0])
            2'd0:    rot_lo = r4_lo[0  +: 32];
            2'd1:    rot_lo = r4_lo[8  +: 32];
            2'd2:    rot_lo = r4_lo[16 +: 32];
            default: rot_lo = r4_lo[24 +: 32];
        endcase

        case (m2_in.mem_bytes)
            4'd1:    keep_lo = 4'b0001;
            4'd2:    keep_lo = 4'b0011;
            default: keep_lo = 4'b1111;
        endcase

        for (int b = 0; b < 4; b = b + 1) begin
            m2_rotated_lo_c[b*8 +: 8] = keep_lo[b] ? rot_lo[b*8 +: 8] : 8'h00;
        end
    end

    logic [31:0] m2_val_a_c, m2_val_b_c;
    logic [1:0]  m2_src_a_sel_c, m2_src_b_sel_c;
    always_comb begin
        logic [31:0] reg_a, reg_b, fl_cur;
        reg_a        = read_reg_2way(m2_in.src_a_id, gpr_q, tmp_q, ex_wb_q);
        reg_b        = read_reg_2way(m2_in.src_b_id, gpr_q, tmp_q, ex_wb_q);
        fl_cur       = ex_wb_q.flags_we ? ex_wb_q.flags_val : eflags_q;

        if (DOS_ULTIMATE && (m2_in.uop.src_a == R_MEM)) m2_val_a_c = m2_rotated_lo_c;
        else if (m2_in.src_a_id < 5'd16)                m2_val_a_c = reg_a;
        else if (m2_in.uop.src_a == R_EA)               m2_val_a_c = m2_in.ea;
        else if (m2_in.uop.src_a == R_EIP)              m2_val_a_c = m2_in.meta.eip;
        else if (m2_in.uop.src_a == R_EFLAGS)           m2_val_a_c = fl_cur;
        else if (m2_in.uop.src_a == R_ZERO)             m2_val_a_c = 32'd0;
        else                                            m2_val_a_c = m2_in.lit_val;

        if (DOS_ULTIMATE && (m2_in.uop.src_b == R_MEM)) m2_val_b_c = m2_rotated_lo_c;
        else if (m2_in.src_b_id < 5'd16)                m2_val_b_c = reg_b;
        else if (m2_in.uop.src_b == R_EIP)              m2_val_b_c = m2_in.meta.eip;
        else if (m2_in.uop.src_b == R_EFLAGS)           m2_val_b_c = fl_cur;
        else if (m2_in.uop.src_b == R_ZERO)             m2_val_b_c = 32'd0;
        else                                            m2_val_b_c = m2_in.lit_val;

        if (m2_in.uop.src_a == R_MEM)         m2_src_a_sel_c = 2'd2;
        else if (m2_in.uop.src_a == R_EFLAGS) m2_src_a_sel_c = 2'd3;
        else if (m2_in.src_a_id < 5'd16)      m2_src_a_sel_c = 2'd1;
        else                                  m2_src_a_sel_c = 2'd0;

        if (m2_in.uop.src_b == R_MEM)         m2_src_b_sel_c = 2'd2;
        else if (m2_in.uop.src_b == R_EFLAGS) m2_src_b_sel_c = 2'd3;
        else if (m2_in.src_b_id < 5'd16)      m2_src_b_sel_c = 2'd1;
        else                                  m2_src_b_sel_c = 2'd0;
    end

    function automatic logic is_fast_ex_op(input alu_op_e op, input logic [4:0] sb);
        if (op == ALU_PASS_B && (sb >= R_SEG_SEL && sb <= R_SEG_AR)) return 1'b0;
        case (op)
            ALU_NOP, ALU_PASS_A, ALU_PASS_B,
            ALU_ADD, ALU_OR, ALU_ADC, ALU_SBB, ALU_AND, ALU_SUB, ALU_XOR,
            ALU_CMP, ALU_TEST, ALU_INC, ALU_DEC, ALU_NEG, ALU_NOT,
            ALU_SHL, ALU_SHR, ALU_SAR,
            ALU_BSWAP, ALU_MOVZX8, ALU_MOVZX16, ALU_MOVSX8, ALU_MOVSX16, ALU_SETCC,
            ALU_MUL_HI, ALU_EXC_RAISE: return 1'b1;
            default: return 1'b0;
        endcase
    endfunction

    (* maxfan = 16 *) logic m2_ex_wb_a_match_q;
    (* maxfan = 16 *) logic m2_ex_wb_b_match_q;
    logic   m2_ex_md_signed_q;
    logic   m2_ex_md_aad_q;
    op_sz_e m2_ex_md_sz_q;

    always_ff @(posedge clk_cpu) begin
        if (DOS_ULTIMATE && !stall_from_ex) begin
            m2b_q           <= m1_m2_q;
            m2b_paddr_q     <= m1_m2_q.fault_valid ? m1_m2_cr2_q : m2_cur_pa_q;
            m2b_raw_rdata_q <= l1d_m1_rdata;
            m2b_lo_save_q   <= m2_lo_save_q;
            m2b_b2_rd_q     <= (m2_st_q == M2_B2_RD);
        end
        if (hard_rst || front_flush) begin
            m2_st_q                 <= M2_NORM;
            a1_esp_mid_v_q          <= 1'b0;
            a1_sb_mid_mask_q        <= 16'd0;
            m2b_q.valid             <= 1'b0;
            m2b_q.valid_ok          <= 1'b0;
            m2b_q.esp_upd           <= 1'b0;
            m2b_q.fault_valid       <= 1'b0;
            if (!DOS_ULTIMATE) begin
                m2b_paddr_q     <= 32'd0;
                m2b_raw_rdata_q <= 64'd0;
                m2b_lo_save_q   <= 64'd0;
                m2b_b2_rd_q     <= 1'b0;
            end
            m2_ex_q.valid           <= 1'b0;
            m2_ex_q.valid_ok        <= 1'b0;
            m2_ex_q.esp_upd         <= 1'b0;
            m2_ex_q.fault_valid     <= 1'b0;
            m2_ex_wb_a_match_q      <= 1'b0;
            m2_ex_wb_b_match_q      <= 1'b0;
            m2_ex_q.wb_dst_id_match <= 1'b0;
            m2_ex_q.src_a_is_esp    <= 1'b0;
            m2_ex_q.src_b_is_esp    <= 1'b0;
        end else begin
            if (DOS_ULTIMATE) begin
                if (m2a_hold_q) begin
                    if (!stall_from_ex && !m2_stall && m2a_skid_q.valid) begin
                        m2_cur_pa_q <= m2a_skid_pa_q;
                    end
                end else if (!m2_early_all && !m1_stall && !(m2_need_hit && (!l1d_m1_hit || m2_st_fwd_hazard))) begin
                    m2_cur_pa_q <= m1_pa_b1;
                end

                if (!stall_from_ex) begin
                    a1_esp_mid_v_q   <= m1_m2_q.esp_upd || m2b_q.esp_upd;
                    a1_esp_mid_val_q <= m1_m2_q.esp_upd ? m1_m2_q.esp_after_op : m2b_q.esp_after_op;
                    for (int r = 0; r < 16; r = r + 1) begin
                        a1_sb_mid_mask_q[r] <= (m1_m2_q.valid_ok && (m1_m2_q.dst_id == r[4:0])) ||
                                               (m2b_q.valid_ok   && (m2b_q.dst_id   == r[4:0]));
                    end
                    if (m2_stall) begin
                        m2b_q.valid       <= 1'b0;
                        m2b_q.valid_ok    <= 1'b0;
                        m2b_q.esp_upd     <= 1'b0;
                        m2b_q.fault_valid <= 1'b0;
                    end else begin
                        m2_st_q <= M2_NORM;
                    end
                end
            end else if (!stall_from_m2 && !m1_stall) begin
                m2_cur_pa_q <= m1_pa_b1;
            end

            if (!stall_from_ex) begin
                m2_ex_q.mem_rdata       <= m2_rotated_lo_c;
                m2_ex_raw_rdata_q       <= m2_rdata_in;
                m2_ex_lo_save_hi_q      <= m2_lo_in[63:32];
                m2_ex_rot_sh_q          <= m2_rot_sh_c;
                m2_ex_b2_rd_q           <= m2_b2_in;
                m2_ex_wb_a_match_q      <= (m2_src_a_sel_c == 2'd1) && (m2_in.src_a_id == m2_ex_q.dst_id);
                m2_ex_wb_b_match_q      <= (m2_src_b_sel_c == 2'd1) && (m2_in.src_b_id == m2_ex_q.dst_id);
                m2_ex_q.wb_dst_id_match <= ({2'b00, m2_in.dst_id[2:0]} == m2_ex_q.dst_id);
                m2_ex_q.src_a_is_esp    <= (m2_src_a_sel_c == 2'd1) && (m2_in.src_a_id == R_ESP);
                m2_ex_q.src_b_is_esp    <= (m2_src_b_sel_c == 2'd1) && (m2_in.src_b_id == R_ESP);
                if (m2_blk_in) begin
                    m2_ex_q.valid    <= 1'b0;
                    m2_ex_q.valid_ok <= 1'b0;
                    m2_ex_q.esp_upd  <= 1'b0;
                end else begin
                    m2_ex_q.valid         <= m2_in.valid;
                    m2_ex_q.is_urom       <= m2_in.is_urom;
                    m2_ex_q.uop           <= m2_in.uop;
                    m2_ex_q.meta          <= m2_in.meta;
                    m2_ex_q.eff_alu       <= m2_in.eff_alu;
                    m2_ex_q.eff_sz        <= m2_in.eff_sz;
                    m2_ex_q.src_a_zero_hi24 <= (m2_src_a_sel_c == 2'd1) && (m2_in.eff_sz == OSZ_8);
                    m2_ex_q.src_a_zero_hi16 <= (m2_src_a_sel_c == 2'd1) && (m2_in.eff_sz != OSZ_32);
                    m2_ex_q.src_a_pick_hi8  <= (m2_src_a_sel_c == 2'd1) && (m2_in.eff_sz == OSZ_8) && m2_in.src_a_hi8;
                    m2_ex_q.src_b_zero_hi24 <= (m2_src_b_sel_c == 2'd1) &&
                                               ((m2_in.eff_alu == ALU_MOVZX8 || m2_in.eff_alu == ALU_MOVSX8) ||
                                                (m2_in.eff_sz == OSZ_8));
                    m2_ex_q.src_b_zero_hi16 <= (m2_src_b_sel_c == 2'd1) &&
                                               ((m2_in.eff_alu == ALU_MOVZX8 || m2_in.eff_alu == ALU_MOVSX8) ||
                                                (m2_in.eff_sz != OSZ_32));
                    m2_ex_q.src_b_pick_hi8  <= (m2_src_b_sel_c == 2'd1) && m2_in.src_b_hi8 &&
                                               ((m2_in.eff_alu == ALU_MOVZX8 || m2_in.eff_alu == ALU_MOVSX8) ||
                                                (m2_in.eff_sz == OSZ_8));
                    m2_ex_q.fast_r_is_mul_hi <= (m2_in.eff_alu == ALU_MUL_HI);
                    m2_ex_q.fast_r_is_efl    <= ((m2_in.eff_alu == ALU_PASS_A) && (m2_src_a_sel_c == 2'd3)) ||
                                                ((m2_in.eff_alu == ALU_PASS_B) && (m2_src_b_sel_c == 2'd3));
                    begin
                        automatic logic   dst_is_gpr_m2;
                        automatic op_sz_e merge_sz_m2;
                        dst_is_gpr_m2 = (m2_in.dst_id < 5'd8);
                        merge_sz_m2   = ((m2_in.eff_sz == OSZ_8) &&
                                         (m2_in.eff_alu == ALU_MUL_U || m2_in.eff_alu == ALU_MUL_S ||
                                          m2_in.eff_alu == ALU_DIV_U || m2_in.eff_alu == ALU_DIV_S)) ? OSZ_16 : m2_in.eff_sz;
                        m2_ex_q.dst_keep_hi16 <= dst_is_gpr_m2 && (merge_sz_m2 != OSZ_32);
                        m2_ex_q.dst_keep_mid8 <= dst_is_gpr_m2 && (merge_sz_m2 == OSZ_8) && !m2_in.dst_hi8;
                        m2_ex_q.dst_mid8_lo8  <= dst_is_gpr_m2 && (merge_sz_m2 == OSZ_8) &&  m2_in.dst_hi8;
                        m2_ex_q.dst_keep_lo8  <= dst_is_gpr_m2 && (merge_sz_m2 == OSZ_8) &&  m2_in.dst_hi8;
                    end
                    m2_ex_q.is_str_step   <= (m2_in.eff_alu == ALU_STR_STEP);
                    m2_ex_q.fpu_keep_hi64 <= (m2_in.mem_bytes >= 4'd8);
                    m2_ex_q.alu_is_sub    <= (m2_in.eff_alu == ALU_SUB || m2_in.eff_alu == ALU_SBB ||
                                              m2_in.eff_alu == ALU_CMP || m2_in.eff_alu == ALU_DEC ||
                                              m2_in.eff_alu == ALU_NEG);
                    m2_ex_q.alu_is_inc_dec<= (m2_in.eff_alu == ALU_INC || m2_in.eff_alu == ALU_DEC);
                    m2_ex_q.alu_is_neg    <= (m2_in.eff_alu == ALU_NEG);
                    m2_ex_q.alu_is_logic  <= (m2_in.eff_alu == ALU_AND || m2_in.eff_alu == ALU_TEST ||
                                              m2_in.eff_alu == ALU_OR  || m2_in.eff_alu == ALU_XOR);
                    m2_ex_q.alu_is_shift  <= (m2_in.eff_alu == ALU_SHL || m2_in.eff_alu == ALU_SHR ||
                                              m2_in.eff_alu == ALU_SAR);
                    m2_ex_q.alu_is_shl    <= (m2_in.eff_alu == ALU_SHL);
                    m2_ex_q.alu_is_sar    <= (m2_in.eff_alu == ALU_SAR);
                    m2_ex_q.alu_logic_sel <= (m2_in.eff_alu == ALU_OR)  ? 2'd1 :
                                             (m2_in.eff_alu == ALU_XOR) ? 2'd2 : 2'd0;
                    m2_ex_q.is_multi_op   <= !is_fast_ex_op(m2_in.eff_alu, m2_in.uop.src_b);
                    m2_ex_q.is_md_uop     <= (m2_in.eff_alu == ALU_MUL_U || m2_in.eff_alu == ALU_MUL_S ||
                                              m2_in.eff_alu == ALU_DIV_U || m2_in.eff_alu == ALU_DIV_S ||
                                              m2_in.eff_alu == ALU_AAM   || m2_in.eff_alu == ALU_AAD);
                    m2_ex_md_signed_q     <= (m2_in.eff_alu == ALU_MUL_S || m2_in.eff_alu == ALU_DIV_S);
                    m2_ex_md_aad_q        <= (m2_in.eff_alu == ALU_AAD);
                    m2_ex_md_sz_q         <= (m2_in.eff_alu == ALU_AAM   || m2_in.eff_alu == ALU_AAD) ? OSZ_8 : m2_in.eff_sz;
                    m2_ex_q.is_fpu_op     <= (m2_in.eff_alu == ALU_FPU_MMX);
                    m2_ex_q.fpu_no_cmd    <= (m2_in.uop.u_imm == 11'd1 || m2_in.uop.u_imm == 11'd2 ||
                                              m2_in.uop.u_imm == 11'd4 || m2_in.uop.u_imm == 11'd6 ||
                                              m2_in.uop.u_imm == 11'd8);
                    m2_ex_q.is_desc_chk     <= (m2_in.eff_alu == ALU_DESC_CHK);
                    m2_ex_q.is_sys_exec_op  <= (m2_in.eff_alu == ALU_SEG_LD ||
                                                m2_in.eff_alu == ALU_DESC_CHK ||
                                                m2_in.eff_alu == ALU_FLAG_OP);
                    m2_ex_q.slow_r_sel      <= (m2_in.eff_alu == ALU_SEG_LD ||
                                                m2_in.eff_alu == ALU_DESC_CHK ||
                                                m2_in.eff_alu == ALU_FLAG_OP) ? 2'd1 :
                                               (m2_in.eff_alu == ALU_FPU_MMX) ? 2'd2 :
                                               ((m2_in.eff_alu >= ALU_ROL  && m2_in.eff_alu <= ALU_RCR) ||
                                                (m2_in.eff_alu >= ALU_SHLD && m2_in.eff_alu <= ALU_BSR) ||
                                                (m2_in.eff_alu >= ALU_DAA  && m2_in.eff_alu <= ALU_AAS)) ? 2'd3 : 2'd0;
                    m2_ex_q.src_a_is_mem    <= !DOS_ULTIMATE && (m2_src_a_sel_c == 2'd2);
                    m2_ex_q.src_b_is_mem    <= !DOS_ULTIMATE && (m2_src_b_sel_c == 2'd2);
                    m2_ex_q.src_a_is_efl    <= (m2_src_a_sel_c == 2'd3);
                    m2_ex_q.src_b_is_efl    <= (m2_src_b_sel_c == 2'd3);
                    m2_ex_q.dst_id        <= m2_in.dst_id;
                    m2_ex_q.src_a_id      <= m2_in.src_a_id;
                    m2_ex_q.src_b_id      <= m2_in.src_b_id;
                    m2_ex_q.dst_hi8       <= m2_in.dst_hi8;
                    m2_ex_q.val_a         <= m2_val_a_c;
                    m2_ex_q.val_b         <= m2_val_b_c;
                    m2_ex_q.eff_seg       <= m2_in.eff_seg;
                    m2_ex_q.target_seg    <= m2_in.target_seg;
                    m2_ex_q.eff_lock      <= m2_in.eff_lock;
                    m2_ex_q.ea            <= m2_in.ea;
                    m2_ex_q.paddr         <= m2_pa_in;
                    m2_ex_q.paddr_hi      <= m2_in.paddr_hi;
                    m2_ex_q.cross_8b      <= m2_in.cross_8b;
                    m2_ex_q.pcd           <= m2_in.pcd;
                    m2_ex_q.mem_is_wr     <= m2_in.mem_is_wr;
                    m2_ex_q.mem_is_io     <= m2_in.mem_is_io;
                    m2_ex_q.mem_bytes     <= m2_in.mem_bytes;
                    m2_ex_q.valid_ok      <= m2_in.valid && !m2_in.fault_valid;
                    m2_ex_q.esp_after_op  <= m2_in.esp_after_op;
                    m2_ex_q.esp_upd       <= !m2_in.fault_valid && m2_in.esp_upd;
                    m2_ex_q.fault_valid   <= m2_in.fault_valid;
                    m2_ex_q.fault_vec     <= m2_in.fault_vec;
                    m2_ex_q.fault_err     <= m2_in.fault_err;
                    m2_ex_q.fault_has_err <= m2_in.fault_has_err;
                    if (!DOS_ULTIMATE) m2_st_q <= M2_NORM;
                end
            end else if (!wb_stall) begin
                m2_ex_q.val_a           <= bypass_wb_2way(m2_ex_q.src_a_id, m2_ex_q.val_a, ex_wb_q);
                m2_ex_q.val_b           <= bypass_wb_2way(m2_ex_q.src_b_id, m2_ex_q.val_b, ex_wb_q);
                m2_ex_wb_a_match_q      <= 1'b0;
                m2_ex_wb_b_match_q      <= 1'b0;
                m2_ex_q.wb_dst_id_match <= 1'b0;
                m2_ex_q.src_a_is_esp    <= 1'b0;
                m2_ex_q.src_b_is_esp    <= 1'b0;
            end

            if (m2_rd_act) begin
                case (m2_st_q)
                    M2_NORM: begin
                        if (!m2_st_fwd_hazard && l1d_m1_hit && m1_m2_q.cross_8b) begin
                            m2_lo_save_q <= l1d_m1_rdata;
                            m2_cur_pa_q  <= m1_m2_q.paddr_hi;
                            m2_st_q      <= M2_B2_PREP;
                        end
                    end
                    M2_B2_PREP: begin
                        if (m2_can_relaunch) m2_st_q <= M2_B2_RD;
                    end
                    default: ;
                endcase
            end
        end
    end

    // =========================================================================
    // Stage EX: 1-Cycle Fast ALU + 2-Cycle Pipelined Shifter/Sys/MulDiv/FPU
    // =========================================================================
    wire  is_multi_ex = m2_ex_q.valid && !m2_ex_q.fault_valid && m2_ex_q.is_multi_op;
    (* maxfan = 64 *) logic ex_s1_done_q;
    wire  ex_s1_latch = !ex_s1_done_q;

    logic [31:0] ex_op_a_raw, ex_sys_op_a, ex_op_b_raw, ex_sys_op_b, ex_dst_old_raw, ex_shd_s1;
    logic [31:0] ex_op_a, ex_op_b, alu_op_a, alu_op_b, ex_flags_in;
    logic [4:0]  ex_sh_cnt_c;
    logic [31:0] sys_s1_op_a, sys_s1_op_b;
    (* preserve *) logic ex_wb_dst_we_fast_q;
    (* preserve *) logic ex_wb_esp_we_fast_q;
    (* dont_merge *) logic ex_wb_dst_we_a_q;
    (* dont_merge *) logic ex_wb_esp_we_a_q;
    (* dont_merge *) logic ex_wb_dst_we_b_q;
    (* dont_merge *) logic ex_wb_esp_we_b_q;
    logic ex_wb_a_hit, ex_esp_a_hit, ex_wb_b_hit, ex_esp_b_hit;
    logic [31:0] ex_base_a_nowb, ex_base_b_nowb;

    always_comb begin
        logic [31:0] base_a_raw, base_b_raw, ex_gpr_byp;
        logic [7:0]  val_a_lo8, wb_a_lo8, esp_a_lo8;
        logic [7:0]  val_b_lo8, wb_b_lo8, esp_b_lo8;
        logic [2:0]  ex_gpr_idx;
        logic        ex_rd_shd, ex_gpr_wb_hit;

        ex_rd_shd      = !ex_s1_done_q && m2_ex_q.is_multi_op;
        ex_gpr_idx     = ex_rd_shd ? m2_ex_q.meta.modrm[5:3] : m2_ex_q.dst_id[2:0];
        ex_gpr_wb_hit  = ex_rd_shd ? (ex_wb_q.dst_id == {2'b00, m2_ex_q.meta.modrm[5:3]})
                                   : m2_ex_q.wb_dst_id_match;
        ex_gpr_byp     = (ex_wb_dst_we_fast_q && ex_gpr_wb_hit) ? ex_wb_q.dst_val :
                         (ex_wb_esp_we_fast_q && ({2'b00, ex_gpr_idx} == R_ESP)) ? ex_wb_q.esp_val :
                         gpr_q[ex_gpr_idx];
        ex_shd_s1      = ex_gpr_byp;
        ex_dst_old_raw = ex_gpr_byp;
        ex_flags_in    = ex_wb_q.flags_we ? ex_wb_q.flags_val : eflags_q;

        ex_wb_a_hit    = ex_wb_dst_we_a_q && m2_ex_wb_a_match_q;
        ex_esp_a_hit   = ex_wb_esp_we_a_q && m2_ex_q.src_a_is_esp;
        ex_base_a_nowb = m2_ex_q.src_a_is_mem ? m2_ex_q.mem_rdata[31:0] : m2_ex_q.val_a;
        val_a_lo8      = m2_ex_q.src_a_is_mem ? m2_ex_q.mem_rdata[7:0] :
                         (m2_ex_q.src_a_pick_hi8 ? m2_ex_q.val_a[15:8] : m2_ex_q.val_a[7:0]);
        wb_a_lo8       = m2_ex_q.src_a_pick_hi8 ? ex_wb_q.dst_val[15:8] : ex_wb_q.dst_val[7:0];
        esp_a_lo8      = m2_ex_q.src_a_pick_hi8 ? ex_wb_q.esp_val[15:8] : ex_wb_q.esp_val[7:0];
        alu_op_a[31:16] = m2_ex_q.src_a_zero_hi16 ? 16'd0 :
                          (ex_wb_a_hit ? ex_wb_q.dst_val[31:16] :
                           ex_esp_a_hit ? ex_wb_q.esp_val[31:16] : ex_base_a_nowb[31:16]);
        alu_op_a[15:8]  = m2_ex_q.src_a_zero_hi24 ? 8'd0 :
                          (ex_wb_a_hit ? ex_wb_q.dst_val[15:8] :
                           ex_esp_a_hit ? ex_wb_q.esp_val[15:8] : ex_base_a_nowb[15:8]);
        alu_op_a[7:0]   = ex_wb_a_hit ? wb_a_lo8 : ex_esp_a_hit ? esp_a_lo8 : val_a_lo8;
        ex_op_a         = m2_ex_q.src_a_is_efl ? ex_flags_in : alu_op_a;

        base_a_raw      = m2_ex_q.src_a_is_efl ? ex_flags_in : ex_base_a_nowb;
        ex_op_a_raw     = ex_wb_a_hit ? ex_wb_q.dst_val : ex_esp_a_hit ? ex_wb_q.esp_val : base_a_raw;
        // u_sys_exec never consumes forwarded EFLAGS on op_a (imm=10 uses committed .eflags).
        ex_sys_op_a     = ex_wb_a_hit ? ex_wb_q.dst_val : ex_esp_a_hit ? ex_wb_q.esp_val : ex_base_a_nowb;

        ex_wb_b_hit    = ex_wb_dst_we_b_q && m2_ex_wb_b_match_q;
        ex_esp_b_hit   = ex_wb_esp_we_b_q && m2_ex_q.src_b_is_esp;
        ex_base_b_nowb = m2_ex_q.src_b_is_mem ? m2_ex_q.mem_rdata[31:0] : m2_ex_q.val_b;
        val_b_lo8      = m2_ex_q.src_b_is_mem ? m2_ex_q.mem_rdata[7:0] :
                         (m2_ex_q.src_b_pick_hi8 ? m2_ex_q.val_b[15:8] : m2_ex_q.val_b[7:0]);
        wb_b_lo8       = m2_ex_q.src_b_pick_hi8 ? ex_wb_q.dst_val[15:8] : ex_wb_q.dst_val[7:0];
        esp_b_lo8      = m2_ex_q.src_b_pick_hi8 ? ex_wb_q.esp_val[15:8] : ex_wb_q.esp_val[7:0];
        alu_op_b[31:16] = m2_ex_q.src_b_zero_hi16 ? 16'd0 :
                          (ex_wb_b_hit ? ex_wb_q.dst_val[31:16] :
                           ex_esp_b_hit ? ex_wb_q.esp_val[31:16] : ex_base_b_nowb[31:16]);
        alu_op_b[15:8]  = m2_ex_q.src_b_zero_hi24 ? 8'd0 :
                          (ex_wb_b_hit ? ex_wb_q.dst_val[15:8] :
                           ex_esp_b_hit ? ex_wb_q.esp_val[15:8] : ex_base_b_nowb[15:8]);
        alu_op_b[7:0]   = ex_wb_b_hit ? wb_b_lo8 : ex_esp_b_hit ? esp_b_lo8 : val_b_lo8;
        // Shift count is always CL (R_ECX) or immediate, never ESP -> single 4-LUT bypass.
        ex_sh_cnt_c     = ex_wb_b_hit ? ex_wb_q.dst_val[4:0] : m2_ex_q.val_b[4:0];
        ex_op_b         = m2_ex_q.src_b_is_efl ? ex_flags_in : alu_op_b;

        base_b_raw      = m2_ex_q.src_b_is_efl ? ex_flags_in : ex_base_b_nowb;
        ex_op_b_raw     = ex_wb_b_hit ? ex_wb_q.dst_val : ex_esp_b_hit ? ex_wb_q.esp_val : base_b_raw;
        ex_sys_op_b     = ex_wb_b_hit ? ex_wb_q.dst_val : ex_esp_b_hit ? ex_wb_q.esp_val : ex_base_b_nowb;
    end

    logic [31:0] alu_fast_res, alu_fast_flags, alu_slow_res, alu_slow_flags;
    logic        alu_fast_uzf, alu_slow_uzf;

    p55c_alu #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_alu (
        .clk_cpu      (clk_cpu),
        .rst          (hard_rst),
        .s1_latch     (ex_s1_latch),
        .op           (m2_ex_q.eff_alu),
        .sz           (m2_ex_q.eff_sz),
        .is_sub_i     (m2_ex_q.alu_is_sub),
        .is_inc_dec_i (m2_ex_q.alu_is_inc_dec),
        .is_neg_i     (m2_ex_q.alu_is_neg),
        .is_logic_i   (m2_ex_q.alu_is_logic),
        .is_shift_i   (m2_ex_q.alu_is_shift),
        .is_shl_i     (m2_ex_q.alu_is_shl),
        .is_sar_i     (m2_ex_q.alu_is_sar),
        .logic_sel_i  (m2_ex_q.alu_logic_sel),
        .a            (alu_op_a),
        .b            (alu_op_b),
        .sh_cnt_i     (ex_sh_cnt_c),
        .shd_src      (ex_shd_s1),
        .flags_in     (ex_flags_in),
        .cc           (m2_ex_q.meta.cc),
        .fast_res     (alu_fast_res),
        .fast_flags   (alu_fast_flags),
        .fast_uzf     (alu_fast_uzf),
        .slow_res     (alu_slow_res),
        .slow_flags   (alu_slow_flags),
        .slow_uzf     (alu_slow_uzf)
    );

    // Mul/Div runs on Cycle 2+ (after ex_s1_done_q drains WB into gpr_q).
    logic        md_start, md_is_div, md_is_signed, md_busy, md_done, md_div_err, md_cf_of;
    logic [31:0] md_res_lo, md_res_hi;
    logic [31:0] md_hi_save_q;
    logic        md_started_q;

    wire is_md_op = m2_ex_q.valid && !m2_ex_q.fault_valid && m2_ex_q.is_md_uop;
    assign md_start     = is_md_op && ex_s1_done_q && !md_started_q && !md_busy;
    assign md_is_div    = (m2_ex_q.eff_alu == ALU_DIV_U || m2_ex_q.eff_alu == ALU_DIV_S || m2_ex_q.eff_alu == ALU_AAM);
    assign md_is_signed = DOS_ULTIMATE ? m2_ex_md_signed_q : (m2_ex_q.eff_alu == ALU_MUL_S || m2_ex_q.eff_alu == ALU_DIV_S);
    op_sz_e      md_sz;
    assign md_sz        = DOS_ULTIMATE ? m2_ex_md_sz_q     : ((m2_ex_q.eff_alu == ALU_AAM || m2_ex_q.eff_alu == ALU_AAD) ? OSZ_8 : m2_ex_q.eff_sz);
    wire [31:0] md_mul_a_s1 = DOS_ULTIMATE ? (m2_ex_md_aad_q ? {24'd0, alu_op_a[15:8]} : alu_op_a)
                                           : ((m2_ex_q.eff_alu == ALU_AAD) ? {24'd0, ex_op_a[15:8]} : ex_op_a);
    wire [31:0] md_mul_b_s1 = DOS_ULTIMATE ? alu_op_b : ex_op_b;
    wire [31:0] md_lo_in    = (m2_ex_q.eff_alu == ALU_AAM) ? {24'd0, sys_s1_op_a[7:0]} :
                              (m2_ex_q.eff_alu == ALU_AAD) ? {24'd0, sys_s1_op_a[15:8]} :
                              md_is_div ? gpr_q[0] : sys_s1_op_a;
    wire [31:0] md_hi_in    = (m2_ex_q.eff_alu == ALU_AAM) ? 32'd0 : gpr_q[2];

    p55c_muldiv #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_muldiv (
        .clk_cpu   (clk_cpu),
        .rst       (hard_rst),
        .flush     (pipe_flush_wb),
        .s1_latch  (ex_s1_latch),
        .start     (md_start),
        .is_div    (md_is_div),
        .is_signed (md_is_signed),
        .sz        (md_sz),
        .mul_a_s1  (md_mul_a_s1),
        .mul_b_s1  (md_mul_b_s1),
        .op_lo     (md_lo_in),
        .op_hi     (md_hi_in),
        .op_b      (sys_s1_op_b),
        .busy      (md_busy),
        .done      (md_done),
        .div_err   (md_div_err),
        .res_lo    (md_res_lo),
        .res_hi    (md_res_hi),
        .mul_cf_of (md_cf_of)
    );

    wire [2:0] ex_rd_seg_idx = (m2_ex_q.uop.aux_op == 4'd8 || (!m2_ex_q.meta.is_0f && m2_ex_q.meta.opcode == 8'h8C)) ?
                               m2_ex_q.target_seg : m2_ex_q.uop.seg_sel;

    seg_desc_t   sys_s1_seg;
    logic [31:0] sys_res, sys_t2_val, sys_flags_val;
    logic [15:0] sys_fault_err;
    logic        sys_uzf, sys_fault_val, sys_fault_has_err;
    logic [7:0]  sys_fault_vec, sys_sw_int_vec;
    logic        sys_seg_we, sys_cpl_we, sys_scrub_segs, sys_zero_v86, sys_save_cs;
    logic [2:0]  sys_seg_idx;
    seg_desc_t   sys_seg_val;
    logic [1:0]  sys_cpl_val;
    logic        sys_t2_we, sys_gate_we, sys_gate_32, sys_gate_int, sys_flags_we;
    logic        sys_int_shdw, sys_sw_int_en, sys_tss_en;

    p55c_sys_exec #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_sys_exec (
        .clk_cpu          (clk_cpu),
        .rst              (hard_rst),
        .s1_latch         (ex_s1_latch),
        .alu_op           (m2_ex_q.eff_alu),
        .is_desc_chk_i    (m2_ex_q.is_desc_chk),
        .sz               (m2_ex_q.eff_sz),
        .aux_op           (m2_ex_q.uop.aux_op),
        .u_imm            (m2_ex_q.uop.u_imm),
        .uop_seg          (m2_ex_q.uop.seg_sel),
        .dec_target_seg   (m2_ex_q.target_seg),
        .rd_seg_idx       (ex_rd_seg_idx),
        .dec_opcode       (m2_ex_q.meta.opcode),
        .dec_modrm        (m2_ex_q.meta.modrm),
        .dec_op32         (m2_ex_q.meta.op32),
        .dec_imm8         (m2_ex_q.meta.imm8),
        .op_a             (ex_sys_op_a),
        .op_b             (DOS_ULTIMATE ? ex_sys_op_b : ex_op_b_raw),
        .bnd_lo           (ex_wb_a_hit ? ex_wb_q.dst_val : m2_ex_q.val_a),
        .bnd_hi           (ex_wb_b_hit ? ex_wb_q.dst_val : m2_ex_q.val_b),
        .tmp_t2           (tmp_q[2]),
        .tmp_t5           (tmp_q[5]),
        .inst_reg_val     (ex_shd_s1),
        .port_addr        (m2_ex_q.ea),
        .cr0              (cr0_q),
        .cr4              (cr4_q),
        .eflags           (eflags_q),
        .cpl              (cpl_q),
        .gdtr_base        (gdtr_base_q),
        .gdtr_lim         (gdtr_lim_q),
        .idtr_base        (idtr_base_q),
        .idtr_lim         (idtr_lim_q),
        .segs             (seg_q),
        .gate_is_32_q     (gate_is_32_q),
        .gate_is_int_q    (gate_is_int_q),
        .exc_is_sw_q      (exc_is_sw_q),
        .s1_op_a_o        (sys_s1_op_a),
        .s1_op_b_o        (sys_s1_op_b),
        .s1_seg_dsc_o     (sys_s1_seg),
        .res              (sys_res),
        .uzf              (sys_uzf),
        .fault_valid      (sys_fault_val),
        .fault_vec        (sys_fault_vec),
        .fault_err        (sys_fault_err),
        .fault_has_err    (sys_fault_has_err),
        .seg_wr_en        (sys_seg_we),
        .seg_wr_idx       (sys_seg_idx),
        .seg_wr_val       (sys_seg_val),
        .cpl_wr_en        (sys_cpl_we),
        .cpl_wr_val       (sys_cpl_val),
        .scrub_segs_en    (sys_scrub_segs),
        .zero_v86_segs_en (sys_zero_v86),
        .save_old_cs_en   (sys_save_cs),
        .t2_wr_en         (sys_t2_we),
        .t2_wr_val        (sys_t2_val),
        .gate_meta_we     (sys_gate_we),
        .gate_meta_is32   (sys_gate_32),
        .gate_meta_isint  (sys_gate_int),
        .flags_wr_en      (sys_flags_we),
        .flags_wr_val     (sys_flags_val),
        .set_int_shadow   (sys_int_shdw),
        .sw_int_setup_en  (sys_sw_int_en),
        .sw_int_vec       (sys_sw_int_vec),
        .tss_install_en   (sys_tss_en)
    );

    // FPU / MMX Handshake in EX: command control and opcode fields are registered on the
    // EX Cycle 1 -> Cycle 2 edge so fpu_cmd crosses core->fpu directly from FF outputs.
    logic        fpu_issued_q;
    logic        fpu_div_launched_q;
    logic        fpu_ignne_wait_q;
    logic        ex_s1_msr_ok_q;
    logic        ex_s1_pmc_ok_q;
    logic [4:0]  ex_s1_ecx_lo_q;
    logic [2:0]  ex_s1_msr_sel_q;
    logic [4:0]  ex_s1_sid_q;
    logic        ex_s1_bypass_q;
    logic [31:0] ex_s1_cr_val_q;
    logic [63:32] ex_fpu_mem_hi_q, ex_fpu_mem_hi_c;
    logic        ex_fpu_cmd_val_q;
    logic        ex_fpu_fast_s1_q;
    logic        ex_fpu_mem_nctrl_q;
    logic        ex_fpu_env_rd_q;
    logic        ex_fpu_env_wr_q;
    (* preserve *) logic [4:0] ex_fpu_env_idx_q;
    logic        ex_fpu_ld80_q;
    logic        ex_fpu_is_mmx_q;
    logic        ex_fpu_is_fwait_q;
    logic [2:0]  ex_fpu_esc_op_q;
    logic [7:0]  ex_fpu_modrm_q;
    logic [7:0]  ex_fpu_mmx_op_q;
    logic        ex_fpu_has_mem_q;
    fpu_mem_sz_e ex_fpu_mem_sz_q;
    logic [7:0]  ex_fpu_imm8_q;
    logic [31:0] ex_fpu_fip_q;
    logic [31:0] ex_fpu_fdp_q;
    logic [15:0] ex_fpu_fds_q;

    wire        is_fpu_uop      = m2_ex_q.valid && !m2_ex_q.fault_valid && m2_ex_q.is_fpu_op;
    wire        ex_fpu_wait_smc = is_fpu_uop && ex_wb_q.valid && ex_wb_q.mem_wr && !ex_wb_q.mem_is_io;
    wire        fpu_no_cmd      = is_fpu_uop && m2_ex_q.fpu_no_cmd;
    wire        is_x87_div_uop  = is_fpu_uop && (m2_ex_q.uop.u_imm == 11'd0) &&
                                  !m2_ex_q.meta.is_mmx && !m2_ex_q.meta.is_fwait && (
                                  (((m2_ex_q.meta.opcode[1:0] == 2'b00) ||
                                    (m2_ex_q.meta.is_mem && !m2_ex_q.meta.opcode[0]) ||
                                    (m2_ex_q.meta.opcode[2:0] == 3'd6)) && (m2_ex_q.meta.modrm[5:4] == 2'b11)) ||
                                  (!m2_ex_q.meta.is_mem && (m2_ex_q.meta.opcode[2:0] == 3'd1) && (m2_ex_q.meta.modrm == 8'hFA)));
    (* keep = 1 *) wire fpu_fault_any_c = fpu_rsp.fault_ud || fpu_rsp.fault_nm || fpu_rsp.fault_mf;
    wire        fpu_done_c      = is_fpu_uop && ex_s1_done_q && (
                                  fpu_no_cmd ||
                                  (fpu_issued_q && (fpu_rsp.wb_valid || fpu_div_launched_q)) ||
                                  ((fpu_issued_q || ex_fpu_cmd_val_q) && fpu_fault_any_c));

    generate
        if (!DOS_ULTIMATE) begin : gen_f2_pkt_std
            always_ff @(posedge clk_cpu) begin
                if (hard_rst) begin
                    f2_pkt_data_q     <= 128'd0;
                    f2_pkt_off_q      <= 4'd0;
                    f2_pkt_len_q      <= 5'd0;
                    f2_pkt_br_len_q   <= 4'd0;
                    f2_pkt_btb_idx_q  <= '0;
                    f2_pkt_prev_ras_q <= 4'd0;
                end else if (!front_flush && !dec_btb_recover && f2b_val_q && l1i_f2_hit) begin
                    f2_pkt_data_q     <= l1i_f2_data;
                    f2_pkt_off_q      <= f2b_off_q;
                    f2_pkt_len_q      <= f2b_push_len_q;
                    f2_pkt_br_len_q   <= f2b_btb_br_len_q;
                    f2_pkt_btb_idx_q  <= f2b_btb_idx_q;
                    f2_pkt_prev_ras_q <= f2b_prev_ras_q;
                end
            end
        end
    endgenerate

    wire        ex_hold_fpu_s1_c = m2_ex_q.valid && !m2_ex_q.fault_valid && m2_ex_q.is_fpu_op && !ex_s1_done_q;
    wire [31:0] fpu_fip_eip_c    = ex_hold_fpu_s1_c ? m2_ex_q.meta.eip : m2_in.meta.eip;
    wire [31:0] fpu_fdp_ea_c     = ex_hold_fpu_s1_c ? m2_ex_q.ea       : m2_in.ea;
    wire [2:0]  fpu_fdp_seg_c    = ex_hold_fpu_s1_c ? m2_ex_q.eff_seg  : m2_in.eff_seg;
    wire [31:0] fpu_fip_ex_lin_c = (pe_mode && !vm_mode) ? m2_ex_q.meta.eip : (seg_q[SEG_CS].base + m2_ex_q.meta.eip);
    wire [31:0] fpu_fip_in_lin_c = (pe_mode && !vm_mode) ? m2_in.meta.eip   : (seg_q[SEG_CS].base + m2_in.meta.eip);
    wire [31:0] fpu_fdp_ex_lin_c = (pe_mode && !vm_mode) ? m2_ex_q.ea       : (seg_q[m2_ex_q.eff_seg].base + m2_ex_q.ea);
    wire [31:0] fpu_fdp_in_lin_c = (pe_mode && !vm_mode) ? m2_in.ea         : (seg_q[m2_in.eff_seg].base   + m2_in.ea);
    wire [31:0] fpu_fip_next_c   = DOS_ULTIMATE
                                   ? (ex_hold_fpu_s1_c ? fpu_fip_ex_lin_c : fpu_fip_in_lin_c)
                                   : ((pe_mode && !vm_mode) ? fpu_fip_eip_c : (seg_q[SEG_CS].base + fpu_fip_eip_c));
    wire [31:0] fpu_fdp_next_c   = DOS_ULTIMATE
                                   ? (ex_hold_fpu_s1_c ? fpu_fdp_ex_lin_c : fpu_fdp_in_lin_c)
                                   : ((pe_mode && !vm_mode) ? fpu_fdp_ea_c  : (seg_q[fpu_fdp_seg_c].base + fpu_fdp_ea_c));
    wire        fpu_mem_nctrl    = m2_ex_q.meta.is_mem && !m2_ex_q.meta.is_mmx && !m2_ex_q.meta.is_fwait &&
                                   !((m2_ex_q.meta.opcode[2:0] == 3'd1 || m2_ex_q.meta.opcode[2:0] == 3'd5) &&
                                     m2_ex_q.meta.modrm[5]);
    wire        m2_fpu_mem_nctrl_c = m2_in.meta.is_mem && !m2_in.meta.is_mmx && !m2_in.meta.is_fwait &&
                                     !((m2_in.meta.opcode[2:0] == 3'd1 || m2_in.meta.opcode[2:0] == 3'd5) &&
                                       m2_in.meta.modrm[5]);
    logic       wb_snoop_d1_q;
    logic       m2_fpu_pre_cand_c, m2_fpu_pre_go_c;

    always_comb begin
        logic [55:0] r4_hi;
        logic [31:0] rot_hi;

        case ({m2_ex_b2_rd_q, m2_ex_rot_sh_q[2]})
            2'b00:   r4_hi = {24'd0, m2_ex_raw_rdata_q[63:32]};
            2'b01:   r4_hi = 56'd0;
            2'b10:   r4_hi = {m2_ex_raw_rdata_q[23:0], m2_ex_lo_save_hi_q};
            default: r4_hi = m2_ex_raw_rdata_q[55:0];
        endcase

        case (m2_ex_rot_sh_q[1:0])
            2'd0:    rot_hi = r4_hi[0  +: 32];
            2'd1:    rot_hi = r4_hi[8  +: 32];
            2'd2:    rot_hi = r4_hi[16 +: 32];
            default: rot_hi = r4_hi[24 +: 32];
        endcase

        ex_fpu_mem_hi_c = m2_ex_q.fpu_keep_hi64 ? rot_hi : 32'd0;
    end

    always_comb begin
        fpu_cmd               = FPU_CMD_IDLE;
        fpu_cmd.valid         = ex_fpu_cmd_val_q;
        fpu_cmd.is_mmx        = ex_fpu_is_mmx_q;
        fpu_cmd.is_fwait      = ex_fpu_is_fwait_q;
        fpu_cmd.esc_op        = ex_fpu_esc_op_q;
        fpu_cmd.modrm         = ex_fpu_modrm_q;
        fpu_cmd.mmx_op        = ex_fpu_mmx_op_q;
        fpu_cmd.has_mem       = ex_fpu_has_mem_q;
        fpu_cmd.mem_sz        = ex_fpu_mem_sz_q;
        // ex_fpu_fast_s1_q only fires on u_imm==0 (<=64-bit loads, never 80-bit FLD tbyte),
        // keeping m2_ex_q.mem_bytes / rot_hi[47:32] completely off the m_op_b_q[79:64] path.
        fpu_cmd.mem_rdata     = {ex_fpu_ld80_q ? sys_s1_op_a[15:0] : 16'd0,
                                 (ex_fpu_fast_s1_q ? ex_fpu_mem_hi_c : ex_fpu_mem_hi_q),
                                 m2_ex_q.mem_rdata[31:0]};
        fpu_cmd.gpr_rdata     = sys_s1_op_b;
        fpu_cmd.imm8          = ex_fpu_imm8_q;
        fpu_cmd.cr0_em        = cr0_q[2];
        fpu_cmd.cr0_ts        = cr0_q[3];
        fpu_cmd.cr0_mp        = cr0_q[1];
        fpu_cmd.cr0_ne        = cr0_q[5];
        fpu_cmd.ignne_n       = sideband.ignne_n;
        fpu_cmd.fninit_rst    = hard_rst;
        fpu_cmd.flush         = 1'b0;
        fpu_cmd.env_mode_32   = m2_ex_q.meta.op32;
        fpu_cmd.env_prot_mode = pe_mode && !vm_mode;
        fpu_cmd.fip           = ex_fpu_fip_q;
        fpu_cmd.fcs           = seg_q[SEG_CS].sel;
        fpu_cmd.fdp           = ex_fpu_mem_nctrl_q ? ex_fpu_fdp_q : fdp_q;
        fpu_cmd.fds           = ex_fpu_mem_nctrl_q ? ex_fpu_fds_q : fds_q;
        fpu_cmd.env_rd_valid  = ex_fpu_env_rd_q;
        fpu_cmd.env_wr_valid  = ex_fpu_env_wr_q;
        fpu_cmd.env_idx       = ex_fpu_env_idx_q;
        fpu_cmd.env_wdata     = sys_s1_op_b;
    end

    assign ex_stall = (is_multi_ex && !ex_s1_done_q) ||
                      (is_md_op    && !md_done)      ||
                      (is_fpu_uop  && !fpu_done_c);

    ex_wb_t ex_out_c;
    (* keep = 1 *) logic        ex_flt_other_c;
    (* keep = 1 *) logic        ex_ret_tgt_ok_c;
    (* keep = 1 *) logic [31:0] ex_slow_r_early_c;
    (* keep = 1 *) logic [31:0] ex_dst_nonfast_c;
    (* keep = 1 *) logic        ex_use_fast_hi16_c, ex_use_fast_mid8_c, ex_use_fast_mid8_lo_c, ex_use_fast_lo8_c;

    always_comb begin
        logic [31:0] fast_r, slow_r, fpu_slow_r, aux_v, esp_v, ex_next_eip_c;
        logic        dst_do, fl_do;
        logic [31:0] slow_fl, fl_v;
        logic        uzf_do, slow_uz, uzf_v;
        logic        flt_v, flt_has, raw_mem_wr, tgt_ok;
        logic [7:0]  flt_vec;
        logic [15:0] flt_err;
        logic        br_is_arch, br_tkn;
        logic [31:0] br_raw, br_tgt;
        logic [1:0]  br_tp;
        logic [7:0]  aad_al;
        logic        eq64, bypass, cx_is_zero, cond_cont, nz, rep_irq_now;
        logic [39:0] pval;
        logic [63:0] mval;
        op_sz_e      wb_merge_sz;
        logic [4:0]  sid, max_idx;
        logic [2:0]  dreg;
        logic        wb_str_byp;
        logic [31:0] cx_full, step_sz, cur_cx, next_cx, cur_si, cur_di, nsi, ndi, nsi_arch, ndi_arch;

        eq64        = 1'b0;
        bypass      = 1'b0;
        cond_cont   = 1'b0;
        nz          = 1'b0;
        rep_irq_now = (smi_pend_q && !in_smm_q) || (nmi_pend_q && !nmi_masked_q && !in_smm_q) ||
                      (intr_in_q && eflags_if_fast_q && !int_shadow_q);
        pval        = 40'd0;
        mval        = 64'd0;
        sid         = 5'd0;
        max_idx     = 5'd0;
        dreg        = 3'd0;
        wb_str_byp  = ex_wb_q.valid && !ex_wb_q.fault_valid && ex_wb_q.str_upd_en;
        cx_full     = (wb_str_byp && ex_wb_q.str_cx_we) ? ex_wb_q.esp_val :
                      bypass_wb_2way(R_ECX, gpr_q[1], ex_wb_q);
        step_sz     = (m2_ex_q.eff_sz == OSZ_8)  ? 32'd1 :
                      (m2_ex_q.eff_sz == OSZ_16) ? 32'd2 : 32'd4;
        cur_cx      = m2_ex_q.meta.ad32 ? cx_full : {16'd0, cx_full[15:0]};
        cur_si      = (wb_str_byp && ex_wb_q.str_si_we) ? ex_wb_q.dst_val :
                      bypass_wb_2way(R_ESI, gpr_q[6], ex_wb_q);
        cur_di      = (wb_str_byp && ex_wb_q.str_di_we) ? ex_wb_q.aux_val :
                      bypass_wb_2way(R_EDI, gpr_q[7], ex_wb_q);
        nsi         = ex_flags_in[FL_DF] ? (cur_si - step_sz) : (cur_si + step_sz);
        ndi         = ex_flags_in[FL_DF] ? (cur_di - step_sz) : (cur_di + step_sz);
        nsi_arch    = m2_ex_q.meta.ad32 ? nsi : {cur_si[31:16], nsi[15:0]};
        ndi_arch    = m2_ex_q.meta.ad32 ? ndi : {cur_di[31:16], ndi[15:0]};
        cx_is_zero  = (cur_cx == 32'd0);
        next_cx     = m2_ex_q.meta.ad32 ? (cur_cx - 32'd1) : {cx_full[31:16], (cx_full[15:0] - 16'd1)};
        aad_al      = 8'd0;

        ex_next_eip_c      = m2_ex_q.meta.eip + {28'd0, m2_ex_q.meta.inst_len};
        ex_out_c           = '0;
        ex_out_c.valid     = m2_ex_q.valid;
        ex_out_c.u_end     = m2_ex_q.uop.u_end;
        ex_out_c.inst_eip  = m2_ex_q.meta.eip;
        ex_out_c.next_eip  = ex_next_eip_c;
        ex_out_c.inst_len  = m2_ex_q.meta.inst_len;

        fast_r  = (m2_ex_q.eff_alu == ALU_MUL_HI)                      ? md_hi_save_q :
                  (m2_ex_q.eff_alu == ALU_PASS_A && m2_ex_q.src_a_is_efl) ? ex_flags_in  :
                  (m2_ex_q.eff_alu == ALU_PASS_B && m2_ex_q.src_b_is_efl) ? ex_flags_in  :
                                                                            alu_fast_res;
        ex_slow_r_early_c = 32'd0;
        case (m2_ex_q.uop.u_imm[2:0])
            3'd0:    fpu_slow_r = fpu_rsp.wb_gpr_wdata;
            3'd1:    fpu_slow_r = fpu_rsp.env_rdata;
            3'd7:    fpu_slow_r = {16'd0, fpu_rsp.wb_wdata[79:64]};
            default: fpu_slow_r = sys_s1_op_a;
        endcase
        slow_fl = alu_slow_flags;
        slow_uz = 1'b0;
        aux_v   = 32'd0;
        esp_v   = m2_ex_q.esp_after_op;
        dst_do  = (m2_ex_q.dst_id < 5'd16);
        fl_do   = (m2_ex_q.uop.flag_mode == 2'd1 || m2_ex_q.uop.flag_mode == 2'd3);
        uzf_do  = (m2_ex_q.uop.flag_mode == 2'd2 || m2_ex_q.uop.flag_mode == 2'd3);
        flt_v   = m2_ex_q.fault_valid;
        flt_vec = m2_ex_q.fault_vec;
        flt_err = {12'd0, m2_ex_q.fault_err};
        flt_has = m2_ex_q.fault_has_err;

        raw_mem_wr            = (m2_ex_q.eff_alu == ALU_FPU_MMX || m2_ex_q.uop.aux_op == 4'd14) ? 1'b0 : m2_ex_q.mem_is_wr;
        ex_out_c.mem_is_io    = m2_ex_q.mem_is_io;
        ex_out_c.mem_uncached = m2_ex_q.pcd || m2_ex_q.mem_is_io;
        ex_out_c.mem_lock     = m2_ex_q.eff_lock;
        ex_out_c.mem_paddr    = m2_ex_q.paddr;
        ex_out_c.mem_paddr_hi = m2_ex_q.paddr_hi;
        ex_out_c.mem_cross_8b = m2_ex_q.cross_8b;
        ex_out_c.st_two_beats = !m2_ex_q.mem_is_io && m2_ex_q.cross_8b;
        ex_out_c.mem_bytes    = m2_ex_q.mem_bytes;
        if (m2_ex_q.mem_is_io) ex_out_c.record_io_eip = 1'b1;

        if (!flt_v && m2_ex_q.valid) begin
            if (!ex_s1_done_q) begin
                if (m2_ex_q.eff_alu == ALU_EXC_RAISE) begin
                    flt_v   = 1'b1;
                    flt_vec = m2_ex_q.uop.u_imm[7:0];
                    flt_err = 16'd0;
                    flt_has = (flt_vec == EXC_GP || flt_vec == EXC_SS || flt_vec == EXC_NP ||
                               flt_vec == EXC_TS || flt_vec == EXC_PF || flt_vec == EXC_DF);
                end
            end else begin
                // Cycle 2+: WB is empty, so gpr_q/tmp_q/eflags_q hold exact architectural state.
                case (m2_ex_q.eff_alu)
                    ALU_PASS_B: begin
                        case (m2_ex_q.uop.src_b)
                            R_SEG_SEL:  ex_slow_r_early_c = {16'd0, sys_s1_seg.sel};
                            R_SEG_BASE: ex_slow_r_early_c = sys_s1_seg.base;
                            R_SEG_LIM:  ex_slow_r_early_c = sys_s1_seg.limit;
                            R_SEG_AR:   ex_slow_r_early_c = {21'd0, sys_s1_seg.usable, sys_s1_seg.g, sys_s1_seg.d_b, sys_s1_seg.ar};
                            default:    ex_slow_r_early_c = sys_s1_op_b;
                        endcase
                    end

                    ALU_AAM: begin
                        ex_slow_r_early_c = {sys_s1_op_a[31:16], md_res_lo[7:0], md_res_lo[15:8]};
                        if (md_done && md_div_err) begin
                            flt_v = 1'b1; flt_vec = EXC_DE; flt_has = 1'b0;
                        end else begin
                            slow_fl         = eflags_q;
                            slow_fl[FL_ZF]  = (md_res_lo[15:8] == 8'd0);
                            slow_fl[FL_SF]  = md_res_lo[15];
                            slow_fl[FL_PF]  = ~(^md_res_lo[15:8]);
                            fl_do           = 1'b1;
                        end
                    end

                    ALU_AAD: begin
                        aad_al            = sys_s1_op_a[7:0] + md_res_lo[7:0];
                        ex_slow_r_early_c = {sys_s1_op_a[31:16], 8'd0, aad_al};
                        slow_fl           = eflags_q;
                        slow_fl[FL_ZF]    = (aad_al == 8'd0);
                        slow_fl[FL_SF]    = aad_al[7];
                        slow_fl[FL_PF]    = ~(^aad_al);
                        fl_do             = 1'b1;
                    end

                    ALU_MUL_U, ALU_MUL_S: begin
                        ex_slow_r_early_c = md_res_lo;
                        slow_fl           = eflags_q;
                        slow_fl[FL_CF]    = md_cf_of;
                        slow_fl[FL_OF]    = md_cf_of;
                        fl_do             = 1'b1;
                    end

                    ALU_DIV_U, ALU_DIV_S: begin
                        ex_slow_r_early_c = md_res_lo;
                        if (md_done && md_div_err) begin
                            flt_v = 1'b1; flt_vec = EXC_DE; flt_has = 1'b0;
                        end
                    end

                    ALU_CX8_CHK: begin
                        eq64           = (sys_s1_op_a == gpr_q[0]) && (sys_s1_op_b == gpr_q[2]);
                        slow_fl        = eflags_q;
                        slow_fl[FL_ZF] = eq64;
                        fl_do          = 1'b1;
                        uzf_do         = 1'b1;
                        slow_uz        = eq64;
                    end

                    ALU_CPUID: begin
                        ex_out_c.cpuid_we    = 1'b1;
                        ex_out_c.cpuid_leaf0 = (sys_s1_op_a == 32'd0);
                        dst_do               = 1'b0;
                    end

                    ALU_RDTSC: begin
                        ex_slow_r_early_c = tsc_q[31:0];
                        if (cr4_q[2] && cpl_q != 2'd0) begin
                            flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                        end else begin
                            ex_out_c.edx_we = 1'b1;
                            aux_v           = tsc_q[63:32];
                        end
                    end

                    ALU_RDPMC: begin
                        pval              = ex_s1_ecx_lo_q[0] ? ctr1_q : ctr0_q;
                        ex_slow_r_early_c = pval[31:0];
                        if ((!cr4_q[8] && cpl_q != 2'd0) || !ex_s1_pmc_ok_q) begin
                            flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                        end else begin
                            ex_out_c.edx_we = 1'b1;
                            aux_v           = {24'd0, pval[39:32]};
                        end
                    end

                    ALU_RDMSR: begin
                        case (ex_s1_msr_sel_q)
                            3'd0:    mval = tsc_q;
                            3'd1:    mval = {32'd0, cesr_q};
                            3'd2:    mval = {24'd0, ctr0_q};
                            3'd3:    mval = {24'd0, ctr1_q};
                            default: mval = sys_msr_dr_q;
                        endcase
                        ex_slow_r_early_c = mval[31:0];
                        if (cpl_q != 2'd0 || !ex_s1_msr_ok_q) begin
                            flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                        end else begin
                            ex_out_c.edx_we = 1'b1;
                            aux_v           = mval[63:32];
                        end
                    end

                    ALU_WRMSR: begin
                        ex_slow_r_early_c = gpr_q[0];
                        if (cpl_q != 2'd0 || !ex_s1_msr_ok_q) begin
                            flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                        end else begin
                            ex_out_c.wrmsr_en  = 1'b1;
                            ex_out_c.wrmsr_idx = ex_s1_ecx_lo_q;
                            aux_v              = gpr_q[2];
                        end
                    end

                    ALU_SYS_RD: begin
                        sid = ex_s1_sid_q;
                        case (sid)
                            SYS_CR0:         ex_slow_r_early_c = cr0_q;
                            SYS_CR2:         ex_slow_r_early_c = cr2_q;
                            SYS_CR3:         ex_slow_r_early_c = cr3_q;
                            SYS_CR4:         ex_slow_r_early_c = cr4_q;
                            SYS_GDTR_BASE:   ex_slow_r_early_c = gdtr_base_q;
                            SYS_GDTR_LIM:    ex_slow_r_early_c = {16'd0, gdtr_lim_q};
                            SYS_IDTR_BASE:   ex_slow_r_early_c = idtr_base_q;
                            SYS_IDTR_LIM:    ex_slow_r_early_c = {16'd0, idtr_lim_q};
                            SYS_LDTR_SEL:    ex_slow_r_early_c = {16'd0, seg_q[SEG_LDTR].sel};
                            SYS_LDTR_BASE:   ex_slow_r_early_c = seg_q[SEG_LDTR].base;
                            SYS_LDTR_LIM:    ex_slow_r_early_c = seg_q[SEG_LDTR].limit;
                            SYS_TR_SEL:      ex_slow_r_early_c = {16'd0, seg_q[SEG_TR].sel};
                            SYS_TR_BASE:     ex_slow_r_early_c = seg_q[SEG_TR].base;
                            SYS_TR_LIM:      ex_slow_r_early_c = seg_q[SEG_TR].limit;
                            SYS_TR_AR:       ex_slow_r_early_c = {24'd0, seg_q[SEG_TR].ar};
                            SYS_SMBASE:      ex_slow_r_early_c = smbase_q;
                            SYS_CPL:         ex_slow_r_early_c = {30'd0, cpl_q};
                            SYS_EXC_VEC:     ex_slow_r_early_c = {24'd0, exc_vec_q};
                            SYS_EXC_ERR:     ex_slow_r_early_c = {16'd0, exc_err_q};
                            SYS_EXC_HAS_ERR: begin ex_slow_r_early_c = {31'd0, exc_has_err_q}; slow_uz = !exc_has_err_q; end
                            SYS_EXC_EIP:     ex_slow_r_early_c = exc_eip_q;
                            SYS_EXC_IS_SW:   ex_slow_r_early_c = {31'd0, exc_is_sw_q};
                            SYS_DR6:         ex_slow_r_early_c = dr6_q;
                            SYS_DR7:         ex_slow_r_early_c = dr7_q;
                            SYS_SMM_HALT:    ex_slow_r_early_c = {15'd0, smm_was_halt_q, 16'd0};
                            SYS_IO_RESTART:  ex_slow_r_early_c = io_restart_eip_q;
                            SYS_SMM_REV:     ex_slow_r_early_c = P55C_SMM_REV_ID;
                            SYS_MODE_FLAGS:  ex_slow_r_early_c = {25'd0, seg_q[SEG_SS].d_b, seg_q[SEG_CS].d_b,
                                                                  in_smm_q, cr4_q[1], cr4_q[0], vm_mode, pe_mode};
                            SYS_SMSW_LMSW:   ex_slow_r_early_c = {16'd0, cr0_q[15:0]};
                            SYS_INST_META: begin
                                case (m2_ex_q.uop.aux_op)
                                    4'd1: ex_slow_r_early_c = {27'd0, d2_ctx_q.disp[4:0]};
                                    4'd2: begin
                                        ex_slow_r_early_c = {31'd0, (m2_ex_q.meta.opcode == 8'hEA || m2_ex_q.meta.opcode == 8'h9A)};
                                        slow_uz           = (m2_ex_q.meta.opcode == 8'hEA || m2_ex_q.meta.opcode == 8'h9A);
                                    end
                                    4'd3: ex_slow_r_early_c = {16'd0, d2_ctx_q.disp[15:0]};
                                    4'd4: ex_slow_r_early_c = {16'd0, old_cs_save_q};
                                    default: ex_slow_r_early_c = 32'd0;
                                endcase
                            end
                            SYS_CR_BY_REG: begin
                                ex_slow_r_early_c = ex_s1_cr_val_q;
                                if (m2_ex_q.meta.modrm[5:3] == 3'd1 || m2_ex_q.meta.modrm[5:3] >= 3'd5) begin
                                    flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                                end else if (cpl_q != 2'd0) begin
                                    flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                                end
                            end
                            SYS_DR_BY_REG: begin
                                dreg = m2_ex_q.meta.modrm[5:3];
                                case (dreg)
                                    3'd0, 3'd1,
                                    3'd2, 3'd3: ex_slow_r_early_c = sys_msr_dr_q[31:0];
                                    3'd4,
                                    3'd6:       ex_slow_r_early_c = dr6_q;
                                    default:    ex_slow_r_early_c = dr7_q;
                                endcase
                                if (cr4_q[3] && (dreg == 3'd4 || dreg == 3'd5)) begin
                                    flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                                end else if (cpl_q != 2'd0) begin
                                    flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                                end else if (dr7_q[13]) begin
                                    flt_v = 1'b1; flt_vec = EXC_DB; flt_has = 1'b0;
                                end
                            end
                            default: ex_slow_r_early_c = 32'd0;
                        endcase
                    end

                    ALU_SYS_WR: begin
                        sid    = ex_s1_sid_q;
                        bypass = ex_s1_bypass_q;
                        if ((sid == SYS_CR_BY_REG) && (m2_ex_q.meta.modrm[5:3] == 3'd1 || m2_ex_q.meta.modrm[5:3] >= 3'd5)) begin
                            flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                        end else if ((sid == SYS_DR_BY_REG) && cr4_q[3] && (m2_ex_q.meta.modrm[5:3] == 3'd4 || m2_ex_q.meta.modrm[5:3] == 3'd5)) begin
                            flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                        end else if (!bypass && cpl_q != 2'd0) begin
                            flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                        end else if (sid == SYS_CR_BY_REG) begin
                            case (m2_ex_q.meta.modrm[5:3])
                                3'd0: begin
                                    if ((sys_s1_op_a[31] && !sys_s1_op_a[0]) || (sys_s1_op_a[29] && !sys_s1_op_a[30])) begin
                                        flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                                    end else begin
                                        ex_out_c.sys_wr_en = 1'b1;
                                        ex_out_c.sys_wr_id = SYS_CR0;
                                        aux_v              = (sys_s1_op_a & 32'hE005_003F) | 32'h0000_0010;
                                    end
                                end
                                3'd2: begin ex_out_c.sys_wr_en = 1'b1; ex_out_c.sys_wr_id = SYS_CR2; aux_v = sys_s1_op_a; end
                                3'd3: begin ex_out_c.sys_wr_en = 1'b1; ex_out_c.sys_wr_id = SYS_CR3; aux_v = sys_s1_op_a; end
                                3'd4: begin
                                    if ((sys_s1_op_a & ~P55C_CR4_MASK) != 32'd0) begin
                                        flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                                    end else begin
                                        ex_out_c.sys_wr_en = 1'b1;
                                        ex_out_c.sys_wr_id = SYS_CR4;
                                        aux_v              = sys_s1_op_a;
                                    end
                                end
                                default: begin flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0; end
                            endcase
                        end else if (sid == SYS_DR_BY_REG) begin
                            dreg = m2_ex_q.meta.modrm[5:3];
                            if (cr4_q[3] && (dreg == 3'd4 || dreg == 3'd5)) begin
                                flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                            end else if (dr7_q[13]) begin
                                flt_v = 1'b1; flt_vec = EXC_DB; flt_has = 1'b0;
                            end else begin
                                ex_out_c.sys_wr_en  = 1'b1;
                                ex_out_c.sys_wr_id  = SYS_DR_BY_REG;
                                ex_out_c.sys_wr_reg = (dreg == 3'd4) ? 3'd6 : (dreg == 3'd5) ? 3'd7 : dreg;
                                aux_v               = sys_s1_op_a;
                            end
                        end else begin
                            ex_out_c.sys_wr_en = 1'b1;
                            ex_out_c.sys_wr_id = sid;
                            aux_v              = ((sid == SYS_GDTR_BASE || sid == SYS_IDTR_BASE) && !bypass && !m2_ex_q.meta.op32) ?
                                                 (sys_s1_op_a & 32'h00FF_FFFF) : sys_s1_op_a;
                        end
                    end

                    ALU_SEG_LD, ALU_DESC_CHK, ALU_FLAG_OP: begin
                        flt_vec                  = sys_fault_vec;
                        flt_err                  = sys_fault_err;
                        flt_has                  = sys_fault_has_err;
                        ex_out_c.seg_we          = sys_seg_we;
                        ex_out_c.seg_idx         = sys_seg_idx;
                        ex_out_c.seg_val         = sys_seg_val;
                        ex_out_c.cpl_we          = sys_cpl_we;
                        ex_out_c.cpl_val         = sys_cpl_val;
                        ex_out_c.scrub_segs      = sys_scrub_segs;
                        ex_out_c.zero_v86_segs   = sys_zero_v86;
                        ex_out_c.save_old_cs     = sys_save_cs;
                        ex_out_c.t2_we           = sys_t2_we;
                        aux_v                    = sys_t2_val;
                        ex_out_c.gate_meta_we    = sys_gate_we;
                        ex_out_c.gate_meta_is32  = sys_gate_32;
                        ex_out_c.gate_meta_isint = sys_gate_int;
                        ex_out_c.set_int_shadow  = sys_int_shdw;
                        ex_out_c.sw_int_setup    = sys_sw_int_en;
                        ex_out_c.sw_int_vec      = sys_sw_int_vec;
                        ex_out_c.tss_install     = sys_tss_en;
                        if (sys_flags_we) begin
                            fl_do   = 1'b1;
                            slow_fl = sys_flags_val;
                        end
                    end

                    ALU_CACHE_OP: begin
                        if (cpl_q != 2'd0) begin
                            flt_v = 1'b1; flt_vec = EXC_GP; flt_err = 16'd0; flt_has = 1'b1;
                        end else begin
                            ex_out_c.cache_op_en  = 1'b1;
                            ex_out_c.cache_op_sub = m2_ex_q.uop.u_imm[2:0];
                            aux_v                 = sys_s1_seg.base + sys_s1_op_a;
                        end
                    end

                    ALU_SMM_OP: begin
                        if (m2_ex_q.uop.u_imm[2:0] == 3'd1)      ex_slow_r_early_c = 32'h0000_8000;
                        else if (m2_ex_q.uop.u_imm[2:0] == 3'd3) ex_slow_r_early_c = (sys_s1_op_b[15:0] == 16'h00FF) ? io_restart_eip_q : sys_s1_op_a;
                        if (m2_ex_q.uop.u_imm[2:0] == 3'd2 && !in_smm_q) begin
                            flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                        end else begin
                            ex_out_c.smm_op_en  = 1'b1;
                            ex_out_c.smm_op_sub = m2_ex_q.uop.u_imm[2:0];
                            aux_v               = sys_s1_op_b;
                        end
                    end

                    ALU_STR_STEP: begin
                        dst_do            = 1'b0;

                        case (m2_ex_q.uop.aux_op)
                            4'd0: slow_uz = (m2_ex_q.meta.rep != 2'd0) && cx_is_zero;
                            4'd1, 4'd2, 4'd3, 4'd4, 4'd5: begin
                                ex_out_c.str_upd_en = 1'b1;
                                if (m2_ex_q.uop.aux_op == 4'd1 || m2_ex_q.uop.aux_op == 4'd3 || m2_ex_q.uop.aux_op == 4'd4) begin
                                    ex_out_c.str_si_we = 1'b1;
                                end
                                if (m2_ex_q.uop.aux_op == 4'd1 || m2_ex_q.uop.aux_op == 4'd2 ||
                                    m2_ex_q.uop.aux_op == 4'd4 || m2_ex_q.uop.aux_op == 4'd5) begin
                                    ex_out_c.str_di_we = 1'b1;
                                    aux_v              = ndi_arch;
                                end
                                if (m2_ex_q.meta.rep != 2'd0) begin
                                    ex_out_c.str_cx_we = 1'b1;
                                    esp_v              = next_cx;
                                    cond_cont = ((m2_ex_q.meta.ad32 ? next_cx : {16'd0, next_cx[15:0]}) != 32'd0);
                                    if (m2_ex_q.uop.aux_op == 4'd4 || m2_ex_q.uop.aux_op == 4'd5) begin
                                        cond_cont = cond_cont && ((m2_ex_q.meta.rep == 2'd2) ? ex_flags_in[FL_ZF] : !ex_flags_in[FL_ZF]);
                                    end
                                    if (cond_cont && rep_irq_now) begin
                                        slow_uz            = 1'b0;
                                        ex_out_c.rep_yield = 1'b1;
                                    end else begin
                                        slow_uz = cond_cont;
                                    end
                                end else begin
                                    slow_uz = 1'b0;
                                end
                            end
                            4'd6: begin
                                ex_out_c.str_upd_en = 1'b1;
                                ex_out_c.str_cx_we  = 1'b1;
                                esp_v               = next_cx;
                                nz = ((m2_ex_q.meta.ad32 ? next_cx : {16'd0, next_cx[15:0]}) != 32'd0);
                                if (m2_ex_q.meta.opcode == 8'hE2)      slow_uz = nz;
                                else if (m2_ex_q.meta.opcode == 8'hE1) slow_uz = nz && ex_flags_in[FL_ZF];
                                else                                   slow_uz = nz && !ex_flags_in[FL_ZF];
                            end
                            4'd7: slow_uz = cx_is_zero;
                            default: ;
                        endcase
                    end

                    ALU_FPU_MMX: begin
                        max_idx = (m2_ex_q.meta.opcode == 8'hDD) ? (m2_ex_q.meta.op32 ? 5'd26 : 5'd23) :
                                                                   (m2_ex_q.meta.op32 ? 5'd6  : 5'd3);
                        case (m2_ex_q.uop.u_imm[3:0])
                            4'd1: begin
                                slow_uz = (ex_fpu_env_idx_q == max_idx);
                            end
                            4'd2: begin
                                slow_uz = (ex_fpu_env_idx_q == (max_idx - 5'd1));
                            end
                            4'd4, 4'd6, 4'd8: begin
                            end
                            default: begin
                                if (fpu_rsp.fault_nm) begin
                                    flt_v = 1'b1; flt_vec = EXC_NM; flt_has = 1'b0;
                                end else if (fpu_rsp.fault_ud) begin
                                    flt_v = 1'b1; flt_vec = EXC_UD; flt_has = 1'b0;
                                end else if (fpu_rsp.fault_mf) begin
                                    flt_v = 1'b1; flt_vec = EXC_MF; flt_has = 1'b0;
                                end else if (m2_ex_q.uop.u_imm[3:0] == 4'd7) begin
                                    if (fpu_rsp.wb_mem_we) begin
                                        raw_mem_wr         = 1'b1;
                                        ex_out_c.mem_wdata = fpu_rsp.wb_wdata[63:0];
                                        slow_uz            = 1'b0;
                                    end else begin
                                        slow_uz            = 1'b1;
                                    end
                                end else if (m2_ex_q.uop.u_imm[3:0] == 4'd0) begin
                                    dst_do = (m2_ex_q.dst_id < 5'd16) && fpu_rsp.wb_gpr_we;
                                    if (fpu_rsp.wb_mem_we) begin
                                        raw_mem_wr         = 1'b1;
                                        ex_out_c.mem_wdata = fpu_rsp.wb_wdata[63:0];
                                    end
                                end
                            end
                        endcase
                    end

                    default: ;
                endcase
            end
        end

        // Single 4:1 slow_r mux (registered slow_r_sel) + 2:1 fast/slow mux.
        case (m2_ex_q.slow_r_sel)
            2'd1:    slow_r = sys_res;
            2'd2:    slow_r = fpu_slow_r;
            2'd3:    slow_r = alu_slow_res;
            default: slow_r = ex_slow_r_early_c;
        endcase
        fl_v  = ex_s1_done_q ? slow_fl : alu_fast_flags;
        uzf_v = ex_s1_done_q ? (m2_ex_q.is_sys_exec_op ? sys_uzf : slow_uz) : alu_fast_uzf;

        ex_flt_other_c = flt_v;
        flt_v = ex_flt_other_c || (ex_s1_done_q && m2_ex_q.valid && m2_ex_q.is_sys_exec_op && sys_fault_val);

        // WB strictly guards GPR/ESP commits with !ex_wb_q.fault_valid and flushes younger stages
        // on fault, so dst_we/esp_we never need to serialize after the EX fault OR-tree (flt_v).
        ex_out_c.dst_we = m2_ex_q.valid && dst_do;
        ex_out_c.esp_we = m2_ex_q.valid && m2_ex_q.esp_upd;
        ex_out_c.mem_wr = m2_ex_q.valid && raw_mem_wr && !ex_flt_other_c;
        ex_out_c.dst_id = m2_ex_q.dst_id;
        // Pre-merge all non-alu_fast_res sources in parallel so alu_fast_res enters ex_wb_q.dst_val
        // through a single final LUT instead of 4 serial LUTs (fast_r -> res_v -> merge -> fstr).
        begin
            automatic logic [31:0] nonfast_res;
            automatic logic        use_alu_fast, use_nsi_dst;
            nonfast_res  = ex_s1_done_q ? slow_r :
                           m2_ex_q.fast_r_is_mul_hi ? md_hi_save_q : ex_flags_in;
            use_nsi_dst  = m2_ex_q.meta.fstr_step || (ex_s1_done_q && m2_ex_q.is_str_step);
            use_alu_fast = !m2_ex_q.meta.fstr_step && !ex_s1_done_q &&
                           !m2_ex_q.fast_r_is_mul_hi && !m2_ex_q.fast_r_is_efl;

            ex_dst_nonfast_c[31:16] = use_nsi_dst           ? nsi_arch[31:16] :
                                      m2_ex_q.dst_keep_hi16 ? ex_dst_old_raw[31:16] : nonfast_res[31:16];
            ex_dst_nonfast_c[15:8]  = use_nsi_dst           ? nsi_arch[15:8]  :
                                      m2_ex_q.dst_keep_mid8 ? ex_dst_old_raw[15:8]  :
                                      m2_ex_q.dst_mid8_lo8  ? nonfast_res[7:0]      : nonfast_res[15:8];
            ex_dst_nonfast_c[7:0]   = use_nsi_dst           ? nsi_arch[7:0]   :
                                      m2_ex_q.dst_keep_lo8  ? ex_dst_old_raw[7:0]   : nonfast_res[7:0];

            ex_use_fast_hi16_c    = use_alu_fast && !m2_ex_q.dst_keep_hi16;
            ex_use_fast_mid8_lo_c = use_alu_fast &&  m2_ex_q.dst_mid8_lo8;
            ex_use_fast_mid8_c    = use_alu_fast && !m2_ex_q.dst_keep_mid8 && !m2_ex_q.dst_mid8_lo8;
            ex_use_fast_lo8_c     = use_alu_fast && !m2_ex_q.dst_keep_lo8;

            ex_out_c.dst_val[31:16] = ex_use_fast_hi16_c ? alu_fast_res[31:16] : ex_dst_nonfast_c[31:16];
            ex_out_c.dst_val[15:8]  = ex_use_fast_mid8_lo_c ? alu_fast_res[7:0] :
                                      ex_use_fast_mid8_c    ? alu_fast_res[15:8] : ex_dst_nonfast_c[15:8];
            ex_out_c.dst_val[7:0]   = ex_use_fast_lo8_c  ? alu_fast_res[7:0]   : ex_dst_nonfast_c[7:0];
        end
        ex_out_c.esp_val       = m2_ex_q.meta.fstr_step ? next_cx  : esp_v;
        ex_out_c.aux_val       = m2_ex_q.meta.fstr_step ? ndi_arch : aux_v;
        if (m2_ex_q.valid && !flt_v && m2_ex_q.meta.fstr_step) begin
            ex_out_c.str_upd_en = 1'b1;
            ex_out_c.str_si_we  = !m2_ex_q.meta.opcode[3];
            ex_out_c.str_di_we  = 1'b1;
            ex_out_c.str_cx_we  = (m2_ex_q.meta.rep != 2'd0);
            ex_out_c.rep_yield  = m2_ex_q.meta.fstr_yield;
        end
        ex_out_c.flags_we      = m2_ex_q.valid && fl_do && !flt_v;
        ex_out_c.flags_val     = fl_v;
        ex_out_c.uzf_we        = uzf_do && !flt_v;
        ex_out_c.uzf_val       = uzf_v;
        ex_out_c.fault_valid   = flt_v;
        ex_out_c.fault_vec     = flt_vec;
        ex_out_c.fault_err     = flt_err;
        ex_out_c.fault_has_err = flt_has;

        // WB already guards tlb_flush, serial_flush, and all br_* outputs with !ex_wb_q.fault_valid.
        ex_out_c.tlb_flush =
            (ex_out_c.smm_op_en && ex_out_c.smm_op_sub == 3'd3) ||
            (ex_out_c.sys_wr_en && (ex_out_c.sys_wr_id == SYS_CR0 ||
                                    ex_out_c.sys_wr_id == SYS_CR3 ||
                                    ex_out_c.sys_wr_id == SYS_CR4)) ||
            ex_out_c.tss_install;
        ex_out_c.serial_flush = ex_out_c.u_end && (
            ex_out_c.tlb_flush ||
            (ex_out_c.cache_op_en && (ex_out_c.cache_op_sub <= 3'd2)) ||
            (ex_out_c.sys_wr_en   && (ex_out_c.sys_wr_id == SYS_SMSW_LMSW ||
                                      ex_out_c.sys_wr_id == SYS_DR7 ||
                                      ex_out_c.sys_wr_id == SYS_DR_BY_REG))
        );

        if (m2_ex_q.uop.br_op == BR_ARCH_CALL) begin
            ex_out_c.mem_wdata = {32'd0, ex_next_eip_c};
        end else if (m2_ex_q.mem_is_wr && (!ex_s1_done_q || m2_ex_q.eff_alu != ALU_FPU_MMX)) begin
            if (ex_s1_done_q) begin
                if (m2_ex_q.eff_alu == ALU_SYS_RD) begin
                    case (m2_ex_q.uop.u_imm[4:0])
                        SYS_LDTR_SEL: ex_out_c.mem_wdata = {48'd0, seg_q[SEG_LDTR].sel};
                        SYS_TR_SEL:   ex_out_c.mem_wdata = {48'd0, seg_q[SEG_TR].sel};
                        default:      ex_out_c.mem_wdata = {48'd0, cr0_q[15:0]};
                    endcase
                end else begin
                    ex_out_c.mem_wdata = {48'd0, sys_s1_seg.sel};
                end
            end else begin
                case (m2_ex_q.eff_alu)
                    ALU_PASS_A: ex_out_c.mem_wdata = {32'd0, ex_op_a};
                    ALU_SETCC:  ex_out_c.mem_wdata = {63'd0, eval_cc(m2_ex_q.meta.cc, ex_flags_in)};
                    default:    ex_out_c.mem_wdata = {32'd0, ex_op_b};
                endcase
            end
        end

        // Fast branch target & direction resolution (decoupled from ALU/Sys/MulDiv/Faults;
        // WB stage strictly gates all br_* actions and BTB updates with !ex_wb_q.fault_valid).
        br_is_arch = m2_ex_q.valid &&
                     (m2_ex_q.uop.br_op == BR_ARCH_JMP  || m2_ex_q.uop.br_op == BR_ARCH_JCC ||
                      m2_ex_q.uop.br_op == BR_ARCH_CALL || m2_ex_q.uop.br_op == BR_ARCH_RET);
        br_raw     = (m2_ex_q.uop.br_op == BR_ARCH_RET) ? m2_ex_q.mem_rdata[31:0] :
                     (m2_ex_q.eff_alu   == ALU_ADD)     ? m2_ex_q.val_b : ex_op_a_raw;
        br_tgt     = (m2_ex_q.eff_sz == OSZ_16) ? {16'd0, br_raw[15:0]} : br_raw;
        br_tkn     = 1'b0;
        br_tp      = 2'd0;

        if (br_is_arch) begin
            case (m2_ex_q.uop.br_op)
                BR_ARCH_JMP:  begin br_tkn = 1'b1; br_tp = 2'd0; end
                BR_ARCH_JCC:  begin br_tkn = eval_cc(m2_ex_q.meta.cc, ex_flags_in); br_tp = 2'd1; end
                BR_ARCH_CALL: begin br_tkn = 1'b1; br_tp = 2'd2; end
                BR_ARCH_RET:  begin br_tkn = 1'b1; br_tp = 2'd3; end
                default: ;
            endcase
        end

        ex_ret_tgt_ok_c     = (((m2_ex_q.eff_sz == OSZ_16) ? {16'd0, m2_ex_q.mem_rdata[15:0]} :
                                                             m2_ex_q.mem_rdata[31:0]) == ret_pred_tgt_q);
        tgt_ok              = (m2_ex_q.uop.br_op == BR_ARCH_RET) ? ex_ret_tgt_ok_c : m2_ex_q.meta.pred_tgt_ok;

        ex_out_c.br_is_arch = br_is_arch;
        ex_out_c.br_is_urom = m2_ex_q.is_urom;
        ex_out_c.br_btype   = br_tp;
        ex_out_c.br_target  = br_tgt;
        ex_out_c.br_taken   = br_tkn;
        ex_out_c.br_mispred = (br_tkn != m2_ex_q.meta.pred_taken) || (br_tkn && !tgt_ok);
        ex_out_c.br_flush   = (br_is_arch && (m2_ex_q.is_urom ? br_tkn : ex_out_c.br_mispred)) ||
                              (m2_ex_q.valid && !br_is_arch &&
                               ex_out_c.u_end && m2_ex_q.meta.pred_taken);
    end

    wire [31:0] ex_s1_ecx_c = bypass_wb_2way(R_ECX, gpr_q[1], ex_wb_q);
    wire [2:0]  sys_ram_raddr_c = (m2_ex_q.eff_alu == ALU_RDMSR)
                                  ? ((ex_s1_ecx_c[4:0] == 5'h0E) ? 3'd4 : 3'd5)
                                  : {1'b0, m2_ex_q.meta.modrm[4:3]};

    always_ff @(posedge clk_cpu) begin
        if (sys_ram_we_c) sys_msr_dr_ram[sys_ram_waddr_c] <= sys_ram_wdata_c;
        if (ex_s1_latch)  sys_msr_dr_q <= sys_msr_dr_ram[sys_ram_raddr_c];
    end

    (* dont_merge *) logic ex_wb_if_we_q;
    logic                  ex_wb_is_ss_shd_q;
    logic                  ex_wb_is_rsm_q;

    always_ff @(posedge clk_cpu) begin
        if (ex_s1_latch || ex_fpu_fast_s1_q) begin
            ex_fpu_mem_hi_q <= ex_fpu_mem_hi_c;
        end
        if (ex_hold_fpu_s1_c || !stall_from_ex) begin
            ex_fpu_ld80_q      <= ex_hold_fpu_s1_c && (m2_ex_q.uop.u_imm == 11'd5);
            ex_fpu_mem_nctrl_q <= ex_hold_fpu_s1_c ? fpu_mem_nctrl          : m2_fpu_mem_nctrl_c;
            ex_fpu_fip_q       <= fpu_fip_next_c;
            ex_fpu_fdp_q       <= fpu_fdp_next_c;
            ex_fpu_fds_q       <= seg_q[fpu_fdp_seg_c].sel;
            ex_fpu_is_mmx_q    <= ex_hold_fpu_s1_c ? m2_ex_q.meta.is_mmx      : m2_in.meta.is_mmx;
            ex_fpu_is_fwait_q  <= ex_hold_fpu_s1_c ? m2_ex_q.meta.is_fwait    : m2_in.meta.is_fwait;
            ex_fpu_esc_op_q    <= ex_hold_fpu_s1_c ? m2_ex_q.meta.opcode[2:0] : m2_in.meta.opcode[2:0];
            ex_fpu_modrm_q     <= ex_hold_fpu_s1_c ? m2_ex_q.meta.modrm       : m2_in.meta.modrm;
            ex_fpu_mmx_op_q    <= ex_hold_fpu_s1_c ? m2_ex_q.meta.opcode      : m2_in.meta.opcode;
            ex_fpu_has_mem_q   <= ex_hold_fpu_s1_c ? m2_ex_q.meta.is_mem      : m2_in.meta.is_mem;
            ex_fpu_mem_sz_q    <= ex_hold_fpu_s1_c ? m2_ex_q.meta.fpu_mem_sz  : m2_in.meta.fpu_mem_sz;
            ex_fpu_imm8_q      <= ex_hold_fpu_s1_c ? m2_ex_q.meta.imm8        : m2_in.meta.imm8;
        end
    end

    (* dont_merge, maxfan = 16 *) logic ex_wb_fault_fast_q;

    // Load ex_wb_q payload gated only by !wb_stall so ~660 payload FFs never sit on a
    // high-fanout !(hard_rst || pipe_flush_wb) && !ex_stall clock-enable tree; only the
    // small control subset is cleared on hard_rst / pipe_flush_wb / ex_stall.
    always_ff @(posedge clk_cpu) begin
        if (!wb_stall) begin
            ex_wb_q <= ex_out_c;
        end
        if (hard_rst || (DOS_ULTIMATE ? pipe_flush_ex_wb_c : pipe_flush_wb)) begin
            ex_wb_q.valid        <= 1'b0;
            ex_wb_q.dst_we       <= 1'b0;
            ex_wb_q.esp_we       <= 1'b0;
            ex_wb_q.flags_we     <= 1'b0;
            ex_wb_if_we_q        <= 1'b0;
            ex_wb_is_ss_shd_q    <= 1'b0;
            ex_wb_is_rsm_q       <= 1'b0;
            ex_wb_q.mem_wr       <= 1'b0;
            ex_wb_q.tlb_flush    <= 1'b0;
            ex_wb_q.serial_flush <= 1'b0;
            ex_wb_q.br_flush     <= 1'b0;
            ex_wb_q.fault_valid  <= 1'b0;
            ex_wb_fault_fast_q   <= 1'b0;
            ex_wb_dst_we_fast_q  <= 1'b0;
            ex_wb_esp_we_fast_q  <= 1'b0;
            ex_wb_dst_we_a_q     <= 1'b0;
            ex_wb_esp_we_a_q     <= 1'b0;
            ex_wb_dst_we_b_q     <= 1'b0;
            ex_wb_esp_we_b_q     <= 1'b0;
            ex_wb_dst_mask_q     <= 16'd0;
            ex_s1_done_q         <= 1'b0;
            ex_s1_msr_ok_q       <= 1'b0;
            ex_s1_pmc_ok_q       <= 1'b0;
            ex_s1_ecx_lo_q       <= 5'd0;
            ex_s1_msr_sel_q      <= 3'd0;
            ex_s1_sid_q          <= 5'd0;
            ex_s1_bypass_q       <= 1'b0;
            ex_s1_cr_val_q       <= 32'd0;
            md_started_q         <= 1'b0;
            fpu_issued_q         <= 1'b0;
            fpu_div_launched_q   <= 1'b0;
            fpu_ignne_wait_q     <= 1'b0;
            ex_fpu_cmd_val_q     <= 1'b0;
            ex_fpu_fast_s1_q     <= 1'b0;
            ex_fpu_env_rd_q      <= 1'b0;
            ex_fpu_env_wr_q      <= 1'b0;
            ex_fpu_env_idx_q     <= 5'd0;
            if (hard_rst) begin
                fdp_q <= 32'd0;
                fds_q <= 16'd0;
            end
        end else begin
            if (ex_s1_latch) begin
                logic [31:0] s1_ecx;
                s1_ecx           = ex_s1_ecx_c;
                ex_fpu_env_idx_q <= ex_op_a[4:0];
                ex_s1_msr_ok_q  <= p55c_msr_valid(s1_ecx);
                ex_s1_pmc_ok_q  <= (s1_ecx[31:1] == 31'd0);
                ex_s1_ecx_lo_q  <= s1_ecx[4:0];
                ex_s1_bypass_q  <= (m2_ex_q.uop.aux_op == 4'd14);
                if (m2_ex_q.uop.aux_op == 4'd6 && m2_ex_q.meta.modrm[3]) begin
                    ex_s1_sid_q <= (m2_ex_q.uop.u_imm[4:0] == SYS_GDTR_LIM) ? SYS_IDTR_LIM : SYS_IDTR_BASE;
                end else begin
                    ex_s1_sid_q <= m2_ex_q.uop.u_imm[4:0];
                end
                case (m2_ex_q.meta.modrm[5:3])
                    3'd0:    ex_s1_cr_val_q <= cr0_q;
                    3'd2:    ex_s1_cr_val_q <= cr2_q;
                    3'd3:    ex_s1_cr_val_q <= cr3_q;
                    default: ex_s1_cr_val_q <= cr4_q;
                endcase
                case (s1_ecx[4:0])
                    5'h10:   ex_s1_msr_sel_q <= 3'd0;
                    5'h11:   ex_s1_msr_sel_q <= 3'd1;
                    5'h12:   ex_s1_msr_sel_q <= 3'd2;
                    5'h13:   ex_s1_msr_sel_q <= 3'd3;
                    5'h0E:   ex_s1_msr_sel_q <= 3'd4;
                    default: ex_s1_msr_sel_q <= 3'd5;
                endcase
            end

            ex_fpu_fast_s1_q <= (!wb_stall && !ex_stall) ? m2_fpu_pre_go_c : 1'b0;
            if (!wb_stall) begin
                if (is_multi_ex && !ex_s1_done_q && !ex_fpu_wait_smc) begin
                    ex_s1_done_q     <= 1'b1;
                    ex_fpu_env_rd_q  <= is_fpu_uop && (m2_ex_q.uop.u_imm == 11'd1);
                    ex_fpu_env_wr_q  <= is_fpu_uop && (m2_ex_q.uop.u_imm == 11'd2);
                    ex_fpu_cmd_val_q <= is_fpu_uop && !fpu_no_cmd;
                end else if (!ex_stall) begin
                    ex_s1_done_q     <= m2_fpu_pre_go_c;
                    ex_fpu_cmd_val_q <= m2_fpu_pre_go_c;
                    ex_fpu_env_rd_q  <= 1'b0;
                    ex_fpu_env_wr_q  <= 1'b0;
                end else if (ex_s1_done_q) begin
                    ex_fpu_env_rd_q  <= 1'b0;
                    ex_fpu_env_wr_q  <= 1'b0;
                end
            end

            if (md_start) md_started_q <= 1'b1;
            if (md_done) begin
                md_started_q <= 1'b0;
                md_hi_save_q <= md_res_hi;
            end
            fpu_ignne_wait_q <= ex_fpu_cmd_val_q && fpu_rsp.fwait_stall && !fpu_rsp.busy;
            if (is_fpu_uop && fpu_done_c) begin
                if (!wb_stall) begin
                    fpu_issued_q       <= 1'b0;
                    fpu_div_launched_q <= 1'b0;
                end else begin
                    ex_fpu_cmd_val_q   <= 1'b0;
                end
            end else begin
                if (ex_fpu_cmd_val_q && fpu_rsp.ready) begin
                    fpu_issued_q     <= 1'b1;
                    ex_fpu_cmd_val_q <= 1'b0;
                end
                if (is_x87_div_uop && ex_s1_done_q && fpu_issued_q && fpu_rsp.ready) fpu_div_launched_q <= 1'b1;
            end
            if (!wb_stall && is_fpu_uop && fpu_done_c && ex_fpu_mem_nctrl_q &&
                !(!m2_ex_q.fpu_no_cmd && (fpu_rsp.fault_nm || fpu_rsp.fault_ud || fpu_rsp.fault_mf))) begin
                fdp_q <= ex_fpu_fdp_q;
                fds_q <= ex_fpu_fds_q;
            end

            if (!wb_stall) begin
                if (ex_stall) begin
                    ex_wb_q.valid        <= 1'b0;
                    ex_wb_q.dst_we       <= 1'b0;
                    ex_wb_dst_we_fast_q  <= 1'b0;
                    ex_wb_dst_we_a_q     <= 1'b0;
                    ex_wb_dst_we_b_q     <= 1'b0;
                    ex_wb_q.esp_we       <= 1'b0;
                    ex_wb_esp_we_fast_q  <= 1'b0;
                    ex_wb_esp_we_a_q     <= 1'b0;
                    ex_wb_esp_we_b_q     <= 1'b0;
                    ex_wb_dst_mask_q     <= 16'd0;
                    ex_wb_q.flags_we     <= 1'b0;
                    ex_wb_if_we_q        <= 1'b0;
                    ex_wb_is_ss_shd_q    <= 1'b0;
                    ex_wb_is_rsm_q       <= 1'b0;
                    ex_wb_q.mem_wr       <= 1'b0;
                    ex_wb_q.tlb_flush    <= 1'b0;
                    ex_wb_q.serial_flush <= 1'b0;
                    ex_wb_q.br_flush     <= 1'b0;
                    ex_wb_q.fault_valid  <= 1'b0;
                    ex_wb_fault_fast_q   <= 1'b0;
                end else begin
                    ex_wb_fault_fast_q  <= ex_out_c.fault_valid;
                    ex_wb_dst_we_fast_q <= ex_out_c.dst_we;
                    ex_wb_esp_we_fast_q <= ex_out_c.esp_we;
                    ex_wb_dst_we_a_q    <= ex_out_c.dst_we;
                    ex_wb_esp_we_a_q    <= ex_out_c.esp_we;
                    ex_wb_dst_we_b_q    <= ex_out_c.dst_we;
                    ex_wb_esp_we_b_q    <= ex_out_c.esp_we;
                    ex_wb_dst_mask_q    <= dst_mask16(ex_out_c.dst_we, m2_ex_q.dst_id);
                    ex_wb_if_we_q       <= ex_out_c.flags_we;
                    ex_wb_is_ss_shd_q   <= ex_out_c.seg_we && (sys_seg_idx == SEG_SS) && ex_out_c.set_int_shadow;
                    ex_wb_is_rsm_q      <= ex_out_c.smm_op_en && (ex_out_c.smm_op_sub == 3'd3);
                end
            end
        end
    end

    // =========================================================================
    // Stage WB: Precise Retirement, ESP Rollback, Interruptible REP, SMM/IRQ/EXC
    // =========================================================================
    typedef enum logic [2:0] {
        WB_IDLE      = 3'd0,
        WB_ST_BEAT2  = 3'd1,
        WB_SPEC_WAIT = 3'd2,
        WB_INTA_WAIT = 3'd3,
        WB_SMM_ACK   = 3'd4,
        WB_IO_DRAIN  = 3'd5
    } wb_fsm_e;

    (* maxfan = 16 *) wb_fsm_e wb_st_q;
    host_special_e wb_spec_cyc_q;
    logic          wb_spec_is_halt_q;
    logic          wb_spec_is_shut_q;

    // Single 64-bit 2-stage circular byte rotator shared across Beat 1, Beat 2, and I/O stores.
    logic [63:0] st_cur_data;
    logic [7:0]  st_lo_be, st_hi_be;
    always_comb begin
        logic [63:0] st_r4;
        logic [15:0] sh_be;
        logic [7:0]  base_be;
        logic [2:0]  st_sh;

        case (ex_wb_q.mem_bytes)
            4'd1:    base_be = 8'h01;
            4'd2:    base_be = 8'h03;
            4'd4:    base_be = 8'h0F;
            default: base_be = 8'hFF;
        endcase

        st_sh = ex_wb_q.mem_is_io ? 3'd0 : ex_wb_q.mem_paddr[2:0];
        st_r4 = st_sh[2] ? {ex_wb_q.mem_wdata[31:0], ex_wb_q.mem_wdata[63:32]}
                         : ex_wb_q.mem_wdata;
        case (st_sh[1:0])
            2'd0:    st_cur_data = st_r4;
            2'd1:    st_cur_data = {st_r4[55:0], st_r4[63:56]};
            2'd2:    st_cur_data = {st_r4[47:0], st_r4[63:48]};
            default: st_cur_data = {st_r4[39:0], st_r4[63:40]};
        endcase

        if (ex_wb_q.mem_is_io) begin
            st_lo_be = base_be;
            st_hi_be = 8'h00;
        end else begin
            sh_be    = {8'h00, base_be} << ex_wb_q.mem_paddr[2:0];
            st_lo_be = sh_be[7:0];
            st_hi_be = sh_be[15:8];
        end
    end

    wire take_smi    = smi_pend_q && !in_smm_q && !ss_shadow_q;
    wire take_tf_db  = !take_smi && tf_trap_pend_q && !in_smm_q && !ss_shadow_q;
    wire take_nmi    = !take_smi && !take_tf_db && nmi_pend_q && !nmi_masked_q && !in_smm_q && !ss_shadow_q;
    wire take_intr   = !take_smi && !take_tf_db && !take_nmi && intr_in_q && eflags_if_fast_q && !int_shadow_q;
    assign wb_any_async_c = init_pend_q ||
                            (!in_smm_q && !ss_shadow_q && (smi_pend_q || tf_trap_pend_q || (nmi_pend_q && !nmi_masked_q))) ||
                            (intr_in_q && eflags_if_fast_q && !int_shadow_q);
    assign wb_smc_trig = (smc_flush_q || (smc_hit_pulse && !in_exc_deliv_q)) && !wb_in_uops_q;
    assign wb_async_pend = !urom_active_q && !fstr_active_q && wb_any_async_c;

    // 1-M10K (128 x 32-bit = 4,096 4KB pages) inclusive L1I code-residence bitmap filter.
    // Read is launched on M2->EX from registered m2_cur_pa_q[31:12] and bit-selected in EX into
    // a 1-bit ex_wb_smc_wait_q FF so WB sees a single-LUT pure-FF flag with zero M10K Tco.
    (* ramstyle = "M10K, no_rw_check" *) logic [31:0] smc_bmap_ram [0:127];
    logic [31:0] smc_bmap_rdata_q;
    logic        smc_sweep_q, smc_inv_pend_q, l1i_fill_req_d_q;
    logic [6:0]  smc_sweep_idx_q;
    logic        smc_fill_pend_q, smc_fill_rd_q, smc_fill_wr_q;
    logic [11:0] smc_fill_idx_q;
    logic [4:0]  m2_ex_smc_bit_q;
    logic        m2_ex_smc_byp_q, ex_smc_held_q, ex_smc_hit_hold_q, ex_wb_smc_wait_q;

    function automatic logic [11:0] smc_fold12(input logic [19:0] pfn);
        return pfn[11:0] ^ {4'd0, pfn[19:12]};
    endfunction

    wire [11:0] m2_smc_fold_c      = smc_fold12(DOS_ULTIMATE ? m2b_paddr_q[31:12] : m2_cur_pa_q[31:12]);
    wire        smc_bmap_busy_c    = smc_sweep_q || smc_inv_pend_q || smc_fill_pend_q ||
                                     smc_fill_rd_q || smc_fill_wr_q || l1i_fill_req_valid;
    wire        smc_bmap_we_c      = smc_sweep_q || smc_fill_wr_q;
    wire [6:0]  smc_bmap_waddr_c   = smc_sweep_q ? smc_sweep_idx_q : smc_fill_idx_q[11:5];
    wire [31:0] smc_bmap_wdata_c   = smc_sweep_q ? 32'd0 : (smc_bmap_rdata_q | (32'h0000_0001 << smc_fill_idx_q[4:0]));
    wire [6:0]  smc_bmap_raddr_c   = smc_fill_rd_q ? smc_fill_idx_q[11:5] : m2_smc_fold_c[11:5];
    wire        ex_smc_raw_hit_c   = m2_ex_smc_byp_q || smc_bmap_busy_c || smc_bmap_rdata_q[m2_ex_smc_bit_q];
    wire        ex_smc_need_wait_c = ex_smc_held_q ? (ex_smc_hit_hold_q || smc_bmap_busy_c) : ex_smc_raw_hit_c;
    wire        wb_need_smc_wait_c = ex_wb_smc_wait_q || smc_bmap_busy_c;

    always_ff @(posedge clk_cpu) begin
        if (smc_bmap_we_c) smc_bmap_ram[smc_bmap_waddr_c] <= smc_bmap_wdata_c;
        smc_bmap_rdata_q <= smc_bmap_ram[smc_bmap_raddr_c];
    end

    always_ff @(posedge clk_cpu) begin
        if (hard_rst) begin
            smc_sweep_q       <= 1'b1;
            smc_sweep_idx_q   <= 7'd0;
            smc_inv_pend_q    <= 1'b0;
            l1i_fill_req_d_q  <= 1'b0;
            smc_fill_pend_q   <= 1'b0;
            smc_fill_rd_q     <= 1'b0;
            smc_fill_wr_q     <= 1'b0;
            smc_fill_idx_q    <= 12'd0;
            m2_ex_smc_bit_q   <= 5'd0;
            m2_ex_smc_byp_q   <= 1'b1;
            ex_smc_held_q     <= 1'b0;
            ex_smc_hit_hold_q <= 1'b1;
            ex_wb_smc_wait_q  <= 1'b1;
            wb_snoop_d1_q     <= 1'b0;
        end else begin
            l1i_fill_req_d_q <= l1i_fill_req_valid && !l1i_inv_all;
            wb_snoop_d1_q    <= wb_st_valid && !sb_full && !wb_st_is_io;

            if (l1i_inv_all) begin
                smc_inv_pend_q  <= 1'b1;
                smc_sweep_q     <= 1'b0;
                smc_fill_pend_q <= 1'b0;
                smc_fill_rd_q   <= 1'b0;
                smc_fill_wr_q   <= 1'b0;
            end else if (smc_inv_pend_q) begin
                if (!l1i_fill_req_valid) begin
                    smc_inv_pend_q  <= 1'b0;
                    smc_sweep_q     <= 1'b1;
                    smc_sweep_idx_q <= 7'd0;
                end
            end else begin
                if (l1i_fill_req_valid && !l1i_fill_req_d_q) begin
                    smc_fill_pend_q <= 1'b1;
                    smc_fill_idx_q  <= smc_fold12(l1i_fill_req_paddr[31:12]);
                end
                if (smc_sweep_q) begin
                    if (smc_sweep_idx_q == 7'd127) smc_sweep_q <= 1'b0;
                    else                           smc_sweep_idx_q <= smc_sweep_idx_q + 7'd1;
                end else if (smc_fill_wr_q) begin
                    smc_fill_wr_q <= 1'b0;
                end else if (smc_fill_rd_q) begin
                    smc_fill_rd_q <= 1'b0;
                    smc_fill_wr_q <= 1'b1;
                end else if (smc_fill_pend_q) begin
                    smc_fill_pend_q <= 1'b0;
                    smc_fill_rd_q   <= 1'b1;
                end
            end

            if (pipe_flush_wb) begin
                ex_smc_held_q     <= 1'b0;
                ex_smc_hit_hold_q <= 1'b1;
                m2_ex_smc_byp_q   <= 1'b1;
                ex_wb_smc_wait_q  <= 1'b1;
            end else begin
                if (stall_from_ex) begin
                    ex_smc_held_q     <= 1'b1;
                    ex_smc_hit_hold_q <= ex_smc_need_wait_c;
                end else begin
                    ex_smc_held_q   <= 1'b0;
                    m2_ex_smc_bit_q <= m2_smc_fold_c[4:0];
                    m2_ex_smc_byp_q <= smc_bmap_busy_c;
                end
                if (!wb_stall) begin
                    ex_wb_smc_wait_q <= ex_smc_need_wait_c;
                end else if (smc_bmap_busy_c) begin
                    ex_wb_smc_wait_q <= 1'b1;
                end
            end
        end
    end

    wire m2_fpu_no_async_c = !init_pend_q && sideband.init_n &&
                             !smi_pend_q  && sideband.smi_n  &&
                             !nmi_pend_q  && !sideband.nmi   &&
                             !intr_in_q   && !sideband.intr  &&
                             !tf_trap_pend_q && !uops_start_tf_q && !eflags_q[FL_TF] && !ex_wb_if_we_q;
    wire m2_fpu_wb_clean_c = (wb_st_q == WB_IDLE) && !wb_smc_wait_q && !smc_flush_q &&
                             !smc_hit_pulse && !wb_snoop_d1_q && !fpu_ignne_wait_q &&
                             !rep_resume_q && !ex_wb_q.mem_wr && m2_fpu_no_async_c;
    wire m2_fpu_ex_clean_c = !m2_ex_q.valid || (
                             !m2_ex_q.fault_valid && !m2_ex_q.mem_is_wr &&
                             (m2_ex_q.uop.br_op == BR_NONE) && !m2_ex_q.meta.pred_taken &&
                             !m2_ex_q.meta.fstr_step && (
                                 (!m2_ex_q.is_multi_op && (m2_ex_q.eff_alu != ALU_EXC_RAISE)) ||
                                 (m2_ex_q.is_fpu_op && !m2_ex_q.fpu_no_cmd &&
                                  !fpu_rsp.fault_nm && !fpu_rsp.fault_ud && !fpu_rsp.fault_mf)
                             ));
    (* keep = 1 *) wire m2_fpu_pre_early_c = m2_fpu_pre_cand_c && (DOS_ULTIMATE ? 1'b1 : !m2_stall_early) &&
                                             m2_fpu_wb_clean_c && m2_fpu_ex_clean_c;
    always_comb begin
        m2_fpu_pre_cand_c = m2_in.valid && !m2_in.fault_valid &&
                            (m2_in.eff_alu == ALU_FPU_MMX) && (m2_in.uop.u_imm == 11'd0) &&
                            !(m2_in.meta.is_mmx && !m2_in.meta.is_mem && (m2_in.meta.opcode == 8'h6E));
        m2_fpu_pre_go_c   = m2_fpu_pre_early_c && m2_hit_ok_c;
    end

    wire wb_next_if     = ex_wb_if_we_q ? ex_wb_q.flags_val[FL_IF] : eflags_q[FL_IF];
    wire inst_start_tf  = wb_in_uops_q ? uops_start_tf_q : eflags_q[FL_TF];
    wire inst_end_tf    = ex_wb_if_we_q ? ex_wb_q.flags_val[FL_TF] : eflags_q[FL_TF];
    wire wb_tf_trap     = inst_start_tf && inst_end_tf;
    wire wb_next_shd       = ex_wb_q.set_int_shadow;
    wire wb_next_in_smm    = in_smm_q && !ex_wb_is_rsm_q;
    wire wb_trap_smi_nmi_c = (tf_trap_pend_q || wb_tf_trap || smi_pend_q || (nmi_pend_q && !nmi_masked_q)) &&
                             !wb_next_in_smm && !ex_wb_is_ss_shd_q;
    wire async_after_wb    = !shutdown_q && (
        init_pend_q ||
        wb_trap_smi_nmi_c ||
        (intr_in_q && wb_next_if && !wb_next_shd)
    );

    always_comb begin
        wb_stall             = 1'b0;
        wb_st_valid          = 1'b0;
        wb_st_paddr          = ex_wb_q.mem_paddr;
        wb_st_wdata          = st_cur_data;
        wb_st_be             = st_lo_be;
        wb_st_uncached       = ex_wb_q.mem_uncached;
        wb_st_is_io          = ex_wb_q.mem_is_io;
        wb_st_lock           = ex_wb_q.mem_lock;

        spec_req_valid       = 1'b0;
        spec_req_cyc         = wb_spec_cyc_q;

        tlb_flush_all        = 1'b0;
        invlpg_pulse         = 1'b0;
        invlpg_vaddr_r       = ex_wb_q.aux_val;
        l1i_inv_all          = 1'b0;

        pipe_flush_wb        = 1'b0;
        pipe_flush_ex_wb_c   = 1'b0;
        redir_eip_wb         = arch_eip_q;
        inject_urom_wb       = 1'b0;
        inject_urom_entry_wb = UROM_EXC_ENTRY;
        inject_eip_wb        = arch_eip_q;

        case (wb_st_q)
            WB_IDLE: begin
                if (wb_smc_trig) begin
                    pipe_flush_wb      = 1'b1;
                    pipe_flush_ex_wb_c = 1'b1;
                    redir_eip_wb       = arch_eip_q;
                end else if (wb_smc_wait_q) begin
                    wb_stall = 1'b1;
                end else if (ex_wb_q.valid && (DOS_ULTIMATE ? ex_wb_fault_fast_q : ex_wb_q.fault_valid)) begin
                    if (in_df_deliv_q) begin
                        wb_stall = 1'b1;
                    end else begin
                        pipe_flush_wb        = 1'b1;
                        pipe_flush_ex_wb_c   = 1'b1;
                        inject_urom_wb       = 1'b1;
                        inject_urom_entry_wb = UROM_EXC_ENTRY;
                        inject_eip_wb        = in_exc_deliv_q ? arch_eip_q : ex_wb_q.inst_eip;
                    end
                end else if (ex_wb_q.valid) begin
                    if (ex_wb_q.mem_wr) begin
                        if (sb_full) begin
                            wb_stall = 1'b1;
                        end else begin
                            wb_st_valid = 1'b1;
                            if (ex_wb_q.st_two_beats || ex_wb_q.mem_is_io) begin
                                wb_stall = 1'b1;
                            end
                        end
                    end

                    if (ex_wb_q.cache_op_en) begin
                        case (ex_wb_q.cache_op_sub)
                            3'd0: begin l1i_inv_all = 1'b1; wb_stall = 1'b1; end
                            3'd1: begin l1i_inv_all = 1'b1; wb_stall = 1'b1; end
                            3'd2: begin invlpg_pulse = 1'b1; end
                            3'd3: begin wb_stall = 1'b1; end
                            default: ;
                        endcase
                    end

                    if (ex_wb_q.smm_op_en && ex_wb_q.smm_op_sub == 3'd0) wb_stall = 1'b1;
                    tlb_flush_all = ex_wb_q.tlb_flush;

                    if (!wb_stall) begin
                        if (ex_wb_q.u_end && (rep_resume_q || ex_wb_q.rep_yield)) begin
                            pipe_flush_wb      = 1'b1;
                            pipe_flush_ex_wb_c = 1'b1;
                            redir_eip_wb       = ex_wb_q.inst_eip;
                        end else if (ex_wb_q.br_flush) begin
                            pipe_flush_wb      = 1'b1;
                            pipe_flush_ex_wb_c = 1'b1;
                            redir_eip_wb       = ex_wb_q.br_taken ? ex_wb_q.br_target : ex_wb_q.next_eip;
                        end else if (ex_wb_q.serial_flush || (ex_wb_q.u_end && async_after_wb)) begin
                            pipe_flush_wb      = 1'b1;
                            pipe_flush_ex_wb_c = 1'b1;
                            redir_eip_wb       = ex_wb_q.br_taken ? ex_wb_q.br_target : ex_wb_q.next_eip;
                        end
                    end
                end else if (!wb_in_uops_q && fpu_ignne_wait_q && wb_async_pend && !shutdown_q) begin
                    pipe_flush_wb      = 1'b1;
                    pipe_flush_ex_wb_c = 1'b1;
                    redir_eip_wb       = arch_eip_q;
                end else if (DOS_ULTIMATE && soft_init_go_q) begin
                    pipe_flush_wb      = 1'b1;
                    pipe_flush_ex_wb_c = 1'b1;
                    redir_eip_wb       = 32'h0000_FFF0;
                end else if (pipe_empty && !urom_active_q && sb_empty && (!shutdown_q || init_pend_q)) begin
                    if (init_pend_q) begin
                        if (!DOS_ULTIMATE) begin
                            pipe_flush_wb = 1'b1;
                            redir_eip_wb  = 32'h0000_FFF0;
                        end
                    end else if (take_smi) begin
                        pipe_flush_wb        = 1'b1;
                        inject_urom_wb       = 1'b1;
                        inject_urom_entry_wb = UROM_SMM_ENTER;
                        inject_eip_wb        = arch_eip_q;
                    end else if (take_tf_db || take_nmi) begin
                        pipe_flush_wb        = 1'b1;
                        inject_urom_wb       = 1'b1;
                        inject_urom_entry_wb = UROM_EXC_ENTRY;
                        inject_eip_wb        = arch_eip_q;
                    end else if (take_intr) begin
                        if (!DOS_ULTIMATE) wb_stall = 1'b1;
                    end
                end
            end

            WB_ST_BEAT2: begin
                wb_st_paddr = ex_wb_q.mem_paddr_hi;
                wb_st_wdata = st_cur_data;
                wb_st_be    = st_hi_be;
                if (sb_full) begin
                    wb_stall = 1'b1;
                end else begin
                    wb_st_valid = 1'b1;
                    if (ex_wb_q.u_end && (rep_resume_q || ex_wb_q.rep_yield)) begin
                        pipe_flush_wb      = 1'b1;
                        pipe_flush_ex_wb_c = 1'b1;
                        redir_eip_wb       = ex_wb_q.inst_eip;
                    end else if (ex_wb_q.br_flush || (ex_wb_q.u_end && async_after_wb)) begin
                        pipe_flush_wb      = 1'b1;
                        pipe_flush_ex_wb_c = 1'b1;
                        redir_eip_wb       = ex_wb_q.br_taken ? ex_wb_q.br_target : ex_wb_q.next_eip;
                    end
                end
            end

            WB_SPEC_WAIT: begin
                spec_req_valid = 1'b1;
                spec_req_cyc   = wb_spec_cyc_q;
                if (!spec_req_done) begin
                    wb_stall = 1'b1;
                end else if (!wb_spec_is_halt_q && !wb_spec_is_shut_q &&
                             (ex_wb_q.br_flush || ex_wb_q.serial_flush || (ex_wb_q.u_end && async_after_wb))) begin
                    pipe_flush_wb      = 1'b1;
                    pipe_flush_ex_wb_c = 1'b1;
                    redir_eip_wb       = ex_wb_q.next_eip;
                end
            end

            WB_INTA_WAIT: begin
                spec_req_valid = 1'b1;
                spec_req_cyc   = HOST_SPEC_INTA;
                if (spec_req_done) begin
                    pipe_flush_wb        = 1'b1;
                    pipe_flush_ex_wb_c   = 1'b1;
                    inject_urom_wb       = 1'b1;
                    inject_urom_entry_wb = UROM_EXC_ENTRY;
                    inject_eip_wb        = arch_eip_q;
                end else begin
                    wb_stall = 1'b1;
                end
            end

            WB_SMM_ACK: begin
                spec_req_valid = 1'b1;
                spec_req_cyc   = HOST_SPEC_SMIACK;
                if (!spec_req_done) wb_stall = 1'b1;
            end

            WB_IO_DRAIN: begin
                if (!sb_empty) begin
                    wb_stall = 1'b1;
                end else if (ex_wb_q.br_flush || (ex_wb_q.u_end && async_after_wb)) begin
                    pipe_flush_wb      = 1'b1;
                    pipe_flush_ex_wb_c = 1'b1;
                    redir_eip_wb       = ex_wb_q.next_eip;
                end
            end

            default: ;
        endcase

        btb_stale_flush = ex_wb_q.valid && !ex_wb_q.fault_valid && !ex_wb_q.br_is_arch && ex_wb_q.br_flush &&
                          ((wb_st_q == WB_IDLE && !wb_stall) ||
                           (wb_st_q == WB_ST_BEAT2 && !sb_full) ||
                           (wb_st_q == WB_IO_DRAIN && sb_empty) ||
                           (wb_st_q == WB_SPEC_WAIT && spec_req_done));

        begin
            automatic logic wb_arch_br_done;
            wb_arch_br_done = !wb_smc_trig && ex_wb_q.valid && !ex_wb_q.fault_valid &&
                              ex_wb_q.br_is_arch &&
                              ((wb_st_q == WB_IDLE && !wb_stall) ||
                               (wb_st_q == WB_ST_BEAT2 && !sb_full));
            wb_ras_push     = wb_arch_br_done && (ex_wb_q.br_btype == 2'd2) && ex_wb_q.br_taken;
            wb_ras_pop      = wb_arch_br_done && (ex_wb_q.br_btype == 2'd3) && ex_wb_q.br_taken;
            btb_upd_valid   = wb_arch_br_done && !ex_wb_q.br_is_urom;
            btb_upd_len4    = ex_wb_q.inst_len;
        end
        btb_upd_pc      = seg_q[SEG_CS].base + ex_wb_q.inst_eip;
        btb_upd_target  = ex_wb_q.br_target;
        btb_upd_btype   = ex_wb_q.br_btype;
        btb_upd_taken   = ex_wb_q.br_taken;
        btb_upd_mispred = ex_wb_q.br_mispred;
    end

    wire wb_commit_ok = !hard_rst && (wb_st_q == WB_IDLE) && !wb_smc_trig && !wb_smc_wait_q &&
                        ex_wb_q.valid && !ex_wb_q.fault_valid &&
                        !(ex_wb_q.mem_wr && !sb_full && (ex_wb_q.st_two_beats || ex_wb_q.mem_is_io)) &&
                        !(ex_wb_q.cache_op_en && (ex_wb_q.cache_op_sub == 3'd0 ||
                                                  ex_wb_q.cache_op_sub == 3'd1 ||
                                                  ex_wb_q.cache_op_sub == 3'd3)) &&
                        !(ex_wb_q.smm_op_en && ex_wb_q.smm_op_sub == 3'd0) &&
                        !wb_stall;
    wire wb_b2_commit_c = !hard_rst && (wb_st_q == WB_ST_BEAT2) && !sb_full;
    (* keep = 1 *) wire wb_arch_commit_c = wb_commit_ok || wb_b2_commit_c;

    always_comb begin
        logic is_dr_wr, is_msr_wr;
        is_dr_wr  = ex_wb_q.sys_wr_en && (ex_wb_q.sys_wr_id == SYS_DR_BY_REG) && (ex_wb_q.sys_wr_reg <= 3'd3);
        is_msr_wr = ex_wb_q.wrmsr_en && (ex_wb_q.wrmsr_idx != 5'h10) && (ex_wb_q.wrmsr_idx != 5'h11) &&
                    (ex_wb_q.wrmsr_idx != 5'h12) && (ex_wb_q.wrmsr_idx != 5'h13);

        if (!hard_rst && sys_ram_rst_q) begin
            sys_ram_we_c    = 1'b1;
            sys_ram_waddr_c = sys_ram_rst_idx_q;
            sys_ram_wdata_c = 64'd0;
        end else begin
            sys_ram_we_c    = wb_commit_ok && (is_dr_wr || is_msr_wr);
            sys_ram_waddr_c = is_dr_wr ? {1'b0, ex_wb_q.sys_wr_reg[1:0]} :
                                         ((ex_wb_q.wrmsr_idx == 5'h0E) ? 3'd4 : 3'd5);
            sys_ram_wdata_c = is_dr_wr ? {32'd0, ex_wb_q.aux_val} :
                                         {ex_wb_q.aux_val, ex_wb_q.dst_val};
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (hard_rst) begin
            for (int i = 0; i < 8; i = i + 1) begin
                gpr_q[i] <= 32'd0;
                tmp_q[i] <= 32'd0;
            end
            gpr_q[2]          <= P55C_CPUID_EAX1;
            ckpt_esp_q        <= 32'd0;
            cs_ss_mod_q       <= 1'b0;
            rep_resume_q      <= 1'b0;
            dr6_q             <= 32'hFFFF_0FF0;
            dr7_q             <= 32'h0000_0400;
            sys_ram_rst_q     <= 1'b1;
            sys_ram_rst_idx_q <= 3'd0;
            arch_eip_q        <= 32'h0000_FFF0;
            dbg_eip_q         <= 32'hFFFF_FFF0;
            eflags_q          <= 32'h0000_0002;
            eflags_if_fast_q  <= 1'b0;
            seg_q[SEG_ES]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h93, 1'b0);
            seg_q[SEG_CS]     <= make_real_seg(16'hF000, 32'hFFFF_0000, 32'h0000_FFFF, 8'h9B, 1'b0);
            seg_q[SEG_SS]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h93, 1'b0);
            seg_q[SEG_DS]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h93, 1'b0);
            seg_q[SEG_FS]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h93, 1'b0);
            seg_q[SEG_GS]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h93, 1'b0);
            seg_q[SEG_LDTR]   <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h82, 1'b0);
            seg_q[SEG_TR]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h8B, 1'b0);
            seg_flat_q        <= 8'h00;
            default_32_dec_q  <= 1'b0;
            cpl_q             <= 2'd0;
            dtlb_cpl_user_q   <= 1'b0;
            gdtr_base_q       <= 32'd0;
            gdtr_lim_q        <= 16'hFFFF;
            idtr_base_q       <= 32'd0;
            idtr_lim_q        <= 16'hFFFF;
            cr0_q             <= P55C_CR0_RESET;
            cr2_q             <= 32'd0;
            cr3_q             <= 32'd0;
            cr4_q             <= 32'd0;
            tsc_q             <= 64'd0;
            cesr_q            <= 32'd0;
            ctr0_q            <= 40'd0;
            ctr1_q            <= 40'd0;
            in_smm_q          <= 1'b0;
            smbase_q          <= P55C_SMBASE_RESET;
            halted_q          <= 1'b0;
            smm_was_halt_q    <= 1'b0;
            io_restart_eip_q  <= 32'd0;
            shutdown_q        <= 1'b0;
            int_shadow_q      <= 1'b0;
            ss_shadow_q       <= 1'b0;
            nmi_masked_q      <= 1'b0;
            nmi_pend_q        <= 1'b0;
            tf_trap_pend_q    <= 1'b0;
            uops_start_tf_q   <= 1'b0;
            nmi_prev_q        <= 1'b0;
            smi_pend_q        <= 1'b0;
            smi_prev_n_q      <= 1'b1;
            init_pend_q       <= 1'b0;
            init_prev_n_q     <= 1'b1;
            soft_init_go_q    <= 1'b0;
            intr_in_q         <= 1'b0;
            smc_flush_q       <= 1'b0;
            btb_cs_flush_q    <= 1'b0;
            wb_smc_wait_q     <= 1'b0;
            wb_in_uops_q      <= 1'b0;
            exc_vec_q         <= 8'd0;
            exc_err_q         <= 16'd0;
            exc_has_err_q     <= 1'b0;
            exc_eip_q         <= 32'd0;
            exc_is_sw_q       <= 1'b0;
            in_exc_deliv_q    <= 1'b0;
            in_df_deliv_q     <= 1'b0;
            gate_is_32_q      <= 1'b0;
            gate_is_int_q     <= 1'b0;
            old_cs_save_q     <= 16'd0;
            uzf_q             <= 1'b0;
            wb_st_q           <= WB_IDLE;
            wb_spec_cyc_q     <= HOST_SPEC_NONE;
            wb_spec_is_halt_q <= 1'b0;
            wb_spec_is_shut_q <= 1'b0;
        end else begin
            if (sys_ram_rst_q) begin
                if (sys_ram_rst_idx_q == 3'd7) sys_ram_rst_q <= 1'b0;
                else                           sys_ram_rst_idx_q <= sys_ram_rst_idx_q + 3'd1;
            end
            dbg_eip_q <= seg_q[SEG_CS].base + arch_eip_q;
            tsc_q <= tsc_q + 64'd1;
            default_32_dec_q <= default_32;
            if (cesr_q[7:6] != 2'b00) begin
                if (cesr_q[5:0] == 6'h16 && ex_wb_q.valid && ex_wb_q.u_end && !ex_wb_q.fault_valid && !wb_stall)
                    ctr0_q <= ctr0_q + 40'd1;
                else if (cesr_q[5:0] != 6'h16)
                    ctr0_q <= ctr0_q + 40'd1;
            end
            if (cesr_q[23:22] != 2'b00) begin
                if (cesr_q[21:16] == 6'h16 && ex_wb_q.valid && ex_wb_q.u_end && !ex_wb_q.fault_valid && !wb_stall)
                    ctr1_q <= ctr1_q + 40'd1;
                else if (cesr_q[21:16] != 6'h16)
                    ctr1_q <= ctr1_q + 40'd1;
            end

            nmi_prev_q    <= sideband.nmi;
            smi_prev_n_q  <= sideband.smi_n;
            init_prev_n_q <= sideband.init_n;
            intr_in_q     <= (spec_req_valid && (spec_req_cyc == HOST_SPEC_INTA)) ? 1'b0 : sideband.intr;
            if (sideband.nmi && !nmi_prev_q)     nmi_pend_q  <= 1'b1;
            if (!sideband.smi_n && smi_prev_n_q) smi_pend_q  <= 1'b1;
            if (soft_init && init_prev_n_q)      init_pend_q <= 1'b1;

            if (fpu_ignne_wait_q && !ss_shadow_q) begin
                int_shadow_q <= 1'b0;
            end
            wb_smc_wait_q  <= 1'b0;
            btb_cs_flush_q <= 1'b0;
            if (wb_st_q == WB_IDLE && wb_smc_trig) begin
                smc_flush_q <= 1'b0;
            end else if (smc_hit_pulse && !in_exc_deliv_q) begin
                smc_flush_q <= 1'b1;
            end

            begin
                logic do_smm_seg_init, do_soft_init;
                do_smm_seg_init = 1'b0;
                do_soft_init    = 1'b0;

                case (wb_st_q)
                    WB_IDLE: begin
                        if (wb_smc_trig) begin
                            wb_in_uops_q <= 1'b0;
                        end else if (wb_smc_wait_q) begin
                            // 1-cycle wait after non-flushing u_end memory store for L1I snoop tag check.
                        end else if (ex_wb_q.valid && (DOS_ULTIMATE ? ex_wb_fault_fast_q : ex_wb_q.fault_valid)) begin
                            wb_in_uops_q <= 1'b0;
                            rep_resume_q <= 1'b0;
                            cs_ss_mod_q    <= 1'b0;
                            int_shadow_q   <= 1'b0;
                            ss_shadow_q    <= 1'b0;
                            tf_trap_pend_q <= 1'b0;
                            if (!in_exc_deliv_q && !cs_ss_mod_q) begin
                                gpr_q[4] <= ckpt_esp_q;
                            end
                            if (in_df_deliv_q) begin
                                wb_spec_cyc_q     <= HOST_SPEC_SHUTDOWN;
                                wb_spec_is_shut_q <= 1'b1;
                                wb_st_q           <= WB_SPEC_WAIT;
                            end else if (in_exc_deliv_q) begin
                                exc_vec_q     <= EXC_DF;
                                exc_err_q     <= 16'd0;
                                exc_has_err_q <= 1'b1;
                                exc_eip_q     <= arch_eip_q;
                                exc_is_sw_q   <= 1'b0;
                                in_df_deliv_q <= 1'b1;
                            end else begin
                                exc_vec_q      <= ex_wb_q.fault_vec;
                                exc_err_q      <= ex_wb_q.fault_err;
                                exc_has_err_q  <= ex_wb_q.fault_has_err;
                                exc_eip_q      <= ex_wb_q.inst_eip;
                                exc_is_sw_q    <= 1'b0;
                                in_exc_deliv_q <= 1'b1;
                                if (ex_wb_q.fault_vec == EXC_PF) cr2_q <= ex_wb_q.mem_paddr;
                                if (ex_wb_q.fault_vec == EXC_DB) begin
                                    dr6_q[13] <= 1'b1;
                                    dr7_q[13] <= 1'b0;
                                end
                            end
                        end else if (ex_wb_q.valid) begin
                            if (ex_wb_q.mem_wr && !sb_full && ex_wb_q.st_two_beats) begin
                                wb_st_q <= WB_ST_BEAT2;
                            end else if (ex_wb_q.mem_wr && !sb_full && ex_wb_q.mem_is_io) begin
                                wb_st_q <= WB_IO_DRAIN;
                            end else if (ex_wb_q.cache_op_en && (ex_wb_q.cache_op_sub == 3'd0 ||
                                                                 ex_wb_q.cache_op_sub == 3'd1 ||
                                                                 ex_wb_q.cache_op_sub == 3'd3)) begin
                                wb_spec_cyc_q     <= (ex_wb_q.cache_op_sub == 3'd0) ? HOST_SPEC_FLUSH :
                                                     (ex_wb_q.cache_op_sub == 3'd1) ? HOST_SPEC_WB : HOST_SPEC_HALT;
                                wb_spec_is_halt_q <= (ex_wb_q.cache_op_sub == 3'd3);
                                wb_st_q           <= WB_SPEC_WAIT;
                            end else if (ex_wb_q.smm_op_en && ex_wb_q.smm_op_sub == 3'd0) begin
                                in_smm_q <= 1'b1;
                                wb_st_q  <= WB_SMM_ACK;
                            end
                        end else if (DOS_ULTIMATE && soft_init_go_q) begin
                            do_soft_init      = 1'b1;
                            soft_init_go_q    <= 1'b0;
                            wb_in_uops_q      <= 1'b0;
                            init_pend_q       <= 1'b0;
                            tf_trap_pend_q    <= 1'b0;
                            uops_start_tf_q   <= 1'b0;
                            halted_q          <= 1'b0;
                            shutdown_q        <= 1'b0;
                            in_smm_q          <= 1'b0;
                            nmi_masked_q      <= 1'b0;
                            in_exc_deliv_q    <= 1'b0;
                            in_df_deliv_q     <= 1'b0;
                            arch_eip_q        <= 32'h0000_FFF0;
                            eflags_q          <= 32'h0000_0002;
                            eflags_if_fast_q  <= 1'b0;
                            cpl_q             <= 2'd0;
                            dtlb_cpl_user_q   <= 1'b0;
                            gdtr_base_q       <= 32'd0;
                            gdtr_lim_q        <= 16'hFFFF;
                            idtr_base_q       <= 32'd0;
                            idtr_lim_q        <= 16'hFFFF;
                            seg_q[SEG_LDTR]   <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h82, 1'b0);
                            seg_q[SEG_TR]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h8B, 1'b0);
                            cr0_q             <= (cr0_q & 32'h6000_0000) | 32'h0000_0010;
                            cr2_q             <= 32'd0;
                            cr3_q             <= 32'd0;
                            cr4_q             <= 32'd0;
                            dr6_q             <= 32'hFFFF_0FF0;
                            dr7_q             <= 32'h0000_0400;
                            gpr_q[0]          <= 32'd0;
                            gpr_q[1]          <= 32'd0;
                            gpr_q[2]          <= P55C_CPUID_EAX1;
                            gpr_q[3]          <= 32'd0;
                            gpr_q[4]          <= 32'd0;
                            gpr_q[5]          <= 32'd0;
                            gpr_q[6]          <= 32'd0;
                            gpr_q[7]          <= 32'd0;
                            ckpt_esp_q        <= 32'd0;
                            cs_ss_mod_q       <= 1'b0;
                        end else if (pipe_empty && !urom_active_q && !fstr_active_q && sb_empty && (!shutdown_q || init_pend_q)) begin
                            if (init_pend_q) begin
                                if (DOS_ULTIMATE) begin
                                    soft_init_go_q <= 1'b1;
                                end else begin
                                    do_soft_init      = 1'b1;
                                    wb_in_uops_q      <= 1'b0;
                                    init_pend_q       <= 1'b0;
                                    tf_trap_pend_q    <= 1'b0;
                                    uops_start_tf_q   <= 1'b0;
                                    halted_q          <= 1'b0;
                                    shutdown_q        <= 1'b0;
                                    in_smm_q          <= 1'b0;
                                    nmi_masked_q      <= 1'b0;
                                    in_exc_deliv_q    <= 1'b0;
                                    in_df_deliv_q     <= 1'b0;
                                    arch_eip_q        <= 32'h0000_FFF0;
                                    eflags_q          <= 32'h0000_0002;
                                    eflags_if_fast_q  <= 1'b0;
                                    cpl_q             <= 2'd0;
                                    dtlb_cpl_user_q   <= 1'b0;
                                    gdtr_base_q       <= 32'd0;
                                    gdtr_lim_q        <= 16'hFFFF;
                                    idtr_base_q       <= 32'd0;
                                    idtr_lim_q        <= 16'hFFFF;
                                    seg_q[SEG_LDTR]   <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h82, 1'b0);
                                    seg_q[SEG_TR]     <= make_real_seg(16'h0000, 32'h0000_0000, 32'h0000_FFFF, 8'h8B, 1'b0);
                                    cr0_q             <= (cr0_q & 32'h6000_0000) | 32'h0000_0010;
                                    cr2_q             <= 32'd0;
                                    cr3_q             <= 32'd0;
                                    cr4_q             <= 32'd0;
                                    dr6_q             <= 32'hFFFF_0FF0;
                                    dr7_q             <= 32'h0000_0400;
                                    gpr_q[0]          <= 32'd0;
                                    gpr_q[1]          <= 32'd0;
                                    gpr_q[2]          <= P55C_CPUID_EAX1;
                                    gpr_q[3]          <= 32'd0;
                                    gpr_q[4]          <= 32'd0;
                                    gpr_q[5]          <= 32'd0;
                                    gpr_q[6]          <= 32'd0;
                                    gpr_q[7]          <= 32'd0;
                                    ckpt_esp_q        <= 32'd0;
                                    cs_ss_mod_q       <= 1'b0;
                                end
                            end else if (take_smi) begin
                                wb_in_uops_q   <= 1'b0;
                                smi_pend_q     <= 1'b0;
                                tf_trap_pend_q <= 1'b0;
                                smm_was_halt_q <= halted_q;
                                halted_q       <= 1'b0;
                                exc_eip_q      <= arch_eip_q;
                            end else if (take_tf_db) begin
                                wb_in_uops_q    <= 1'b0;
                                tf_trap_pend_q  <= 1'b0;
                                halted_q        <= 1'b0;
                                dr6_q[14]       <= 1'b1;
                                eflags_q[FL_RF] <= 1'b0;
                                exc_vec_q       <= EXC_DB;
                                exc_err_q       <= 16'd0;
                                exc_has_err_q   <= 1'b0;
                                exc_eip_q       <= arch_eip_q;
                                exc_is_sw_q     <= 1'b0;
                                in_exc_deliv_q  <= 1'b1;
                            end else if (take_nmi) begin
                                wb_in_uops_q   <= 1'b0;
                                nmi_pend_q     <= 1'b0;
                                nmi_masked_q   <= 1'b1;
                                halted_q       <= 1'b0;
                                exc_vec_q      <= EXC_NMI;
                                exc_err_q      <= 16'd0;
                                exc_has_err_q  <= 1'b0;
                                exc_eip_q      <= arch_eip_q;
                                exc_is_sw_q    <= 1'b0;
                            end else if (take_intr) begin
                                halted_q <= 1'b0;
                                wb_st_q  <= WB_INTA_WAIT;
                            end
                        end
                    end

                    WB_ST_BEAT2: begin
                        if (!sb_full) begin
                            wb_st_q <= WB_IDLE;
                        end
                    end

                    WB_SPEC_WAIT: begin
                        if (spec_req_done) begin
                            wb_in_uops_q <= !ex_wb_q.u_end && !wb_spec_is_shut_q && !pipe_flush_wb;
                            if (!wb_in_uops_q && !ex_wb_q.u_end && !wb_spec_is_shut_q && !pipe_flush_wb) begin
                                uops_start_tf_q <= eflags_q[FL_TF];
                            end
                            if (ex_wb_q.u_end) begin
                                int_shadow_q <= 1'b0;
                                ss_shadow_q  <= 1'b0;
                                if (wb_tf_trap && !wb_spec_is_shut_q) tf_trap_pend_q <= 1'b1;
                            end
                            if (wb_spec_is_halt_q) begin
                                halted_q          <= 1'b1;
                                wb_spec_is_halt_q <= 1'b0;
                                arch_eip_q        <= ex_wb_q.next_eip;
                            end else if (wb_spec_is_shut_q) begin
                                shutdown_q        <= 1'b1;
                                wb_spec_is_shut_q <= 1'b0;
                            end else if (ex_wb_q.u_end) begin
                                arch_eip_q <= ex_wb_q.next_eip;
                            end
                            wb_st_q <= WB_IDLE;
                        end
                    end

                    WB_INTA_WAIT: begin
                        if (spec_req_done) begin
                            wb_in_uops_q   <= 1'b0;
                            exc_vec_q      <= spec_inta_vec;
                            exc_err_q      <= 16'd0;
                            exc_has_err_q  <= 1'b0;
                            exc_eip_q      <= arch_eip_q;
                            exc_is_sw_q    <= 1'b0;
                            wb_st_q        <= WB_IDLE;
                        end
                    end

                    WB_SMM_ACK: begin
                        if (spec_req_done) begin
                            wb_in_uops_q <= !ex_wb_q.u_end;
                            wb_st_q      <= WB_IDLE;
                        end
                    end

                    WB_IO_DRAIN: begin
                        if (sb_empty) begin
                            wb_in_uops_q <= !ex_wb_q.u_end && !pipe_flush_wb;
                            if (ex_wb_q.record_io_eip) io_restart_eip_q <= ex_wb_q.inst_eip;
                            if (ex_wb_q.u_end) begin
                                int_shadow_q <= 1'b0;
                                ss_shadow_q  <= 1'b0;
                                if (wb_tf_trap) tf_trap_pend_q <= 1'b1;
                                arch_eip_q   <= ex_wb_q.next_eip;
                            end
                            wb_st_q <= WB_IDLE;
                        end
                    end

                    default: wb_st_q <= WB_IDLE;
                endcase

                if (wb_arch_commit_c) begin
                    logic [31:0] new_esp;
                    new_esp = (ex_wb_q.dst_we && ex_wb_q.dst_id == R_ESP) ? ex_wb_q.dst_val :
                              ex_wb_q.esp_we                              ? ex_wb_q.esp_val : gpr_q[4];

                    wb_in_uops_q <= !ex_wb_q.u_end && !pipe_flush_wb;
                    if (!wb_in_uops_q && !ex_wb_q.u_end && !pipe_flush_wb) begin
                        uops_start_tf_q <= eflags_q[FL_TF];
                    end
                    if (ex_wb_q.u_end && ex_wb_q.mem_wr && !ex_wb_q.mem_is_io &&
                        !pipe_flush_wb && (wb_b2_commit_c || wb_need_smc_wait_c)) begin
                        wb_smc_wait_q <= 1'b1;
                    end

                    if (ex_wb_q.esp_we) gpr_q[4] <= ex_wb_q.esp_val;
                    if (ex_wb_q.dst_we) begin
                        if (ex_wb_q.dst_id < 5'd8)       gpr_q[ex_wb_q.dst_id[2:0]] <= ex_wb_q.dst_val;
                        else if (ex_wb_q.dst_id < 5'd16) tmp_q[ex_wb_q.dst_id[2:0]] <= ex_wb_q.dst_val;
                    end
                    if (ex_wb_q.str_upd_en) begin
                        if (ex_wb_q.str_si_we) gpr_q[6] <= ex_wb_q.dst_val;
                        if (ex_wb_q.str_di_we) gpr_q[7] <= ex_wb_q.aux_val;
                        if (ex_wb_q.str_cx_we) gpr_q[1] <= ex_wb_q.esp_val;
                    end
                    if (ex_wb_q.rep_yield) rep_resume_q <= 1'b1;
                    if (ex_wb_q.uzf_we)    uzf_q        <= ex_wb_q.uzf_val;

                    if (ex_wb_q.u_end) begin
                        ckpt_esp_q     <= new_esp;
                        cs_ss_mod_q    <= 1'b0;
                        int_shadow_q   <= ex_wb_q.set_int_shadow;
                        ss_shadow_q    <= ex_wb_is_ss_shd_q;
                        if (wb_tf_trap && !ex_wb_is_ss_shd_q && !(ex_wb_q.smm_op_en && ex_wb_q.smm_op_sub == 3'd1)) begin
                            tf_trap_pend_q <= 1'b1;
                        end
                        in_exc_deliv_q <= 1'b0;
                        in_df_deliv_q  <= 1'b0;
                        if (rep_resume_q || ex_wb_q.rep_yield) begin
                            rep_resume_q <= 1'b0;
                            arch_eip_q   <= ex_wb_q.inst_eip;
                        end else begin
                            arch_eip_q   <= ex_wb_q.br_taken ? ex_wb_q.br_target : ex_wb_q.next_eip;
                        end
                    end
                end

                if (wb_commit_ok) begin
                    if (ex_wb_q.edx_we) gpr_q[2] <= ex_wb_q.aux_val;
                    if (ex_wb_q.cpuid_we) begin
                        gpr_q[0] <= ex_wb_q.cpuid_leaf0 ? 32'h0000_0001 : P55C_CPUID_EAX1;
                        gpr_q[3] <= ex_wb_q.cpuid_leaf0 ? 32'h756E_6547 : 32'd0;
                        gpr_q[1] <= ex_wb_q.cpuid_leaf0 ? 32'h6C65_746E : 32'd0;
                        gpr_q[2] <= ex_wb_q.cpuid_leaf0 ? 32'h4965_6E69 : P55C_CPUID_EDX1;
                    end
                    if (ex_wb_q.flags_we) begin
                        eflags_q         <= ex_wb_q.flags_val;
                        eflags_if_fast_q <= ex_wb_q.flags_val[FL_IF];
                    end
                    if (ex_wb_q.t2_we)       tmp_q[2]      <= ex_wb_q.aux_val;
                    if (ex_wb_q.save_old_cs) old_cs_save_q <= seg_q[SEG_CS].sel;
                    if (ex_wb_q.seg_we) begin
                        seg_q[ex_wb_q.seg_idx]      <= ex_wb_q.seg_val;
                        seg_flat_q[ex_wb_q.seg_idx] <= (ex_wb_q.seg_val.base == 32'd0) &&
                                                       (ex_wb_q.seg_val.limit == 32'hFFFF_FFFF) &&
                                                       ex_wb_q.seg_val.usable;
                        if ((ex_wb_q.seg_idx == SEG_CS) &&
                            ((ex_wb_q.seg_val.base != seg_q[SEG_CS].base) ||
                             (ex_wb_q.seg_val.limit != seg_q[SEG_CS].limit))) begin
                            btb_cs_flush_q <= 1'b1;
                        end
                        if (!ex_wb_q.u_end && (ex_wb_q.seg_idx == SEG_CS || ex_wb_q.seg_idx == SEG_SS)) begin
                            cs_ss_mod_q <= 1'b1;
                        end
                    end
                    if (ex_wb_q.cpl_we) begin
                        cpl_q           <= ex_wb_q.cpl_val;
                        dtlb_cpl_user_q <= (ex_wb_q.cpl_val == 2'd3);
                    end
                    if (ex_wb_q.scrub_segs || ex_wb_q.zero_v86_segs) begin
                        for (int s = 0; s < 6; s = s + 1) begin
                            if (s[2:0] != SEG_CS && s[2:0] != SEG_SS) begin
                                if (ex_wb_q.zero_v86_segs ||
                                    (seg_q[s].usable && !(seg_q[s].ar[3] && seg_q[s].ar[2]) &&
                                     (seg_q[s].ar[6:5] < ex_wb_q.cpl_val))) begin
                                    seg_q[s].sel    <= 16'd0;
                                    seg_q[s].usable <= 1'b0;
                                    seg_flat_q[s]   <= 1'b0;
                                end
                            end
                        end
                    end
                    if (ex_wb_q.gate_meta_we) begin
                        gate_is_32_q  <= ex_wb_q.gate_meta_is32;
                        gate_is_int_q <= ex_wb_q.gate_meta_isint;
                    end
                    if (ex_wb_q.sw_int_setup) begin
                        exc_vec_q     <= ex_wb_q.sw_int_vec;
                        exc_err_q     <= 16'd0;
                        exc_has_err_q <= 1'b0;
                        exc_eip_q     <= ex_wb_q.next_eip;
                        exc_is_sw_q   <= 1'b1;
                    end
                    if (ex_wb_q.tss_install) begin
                        cr0_q[3] <= 1'b1;
                    end
                    if (ex_wb_q.cache_op_en && ex_wb_q.cache_op_sub == 3'd4) begin
                        cr0_q[3] <= 1'b0;
                    end
                    if (ex_wb_q.sys_wr_en) begin
                        case (ex_wb_q.sys_wr_id)
                            SYS_CR0:        cr0_q            <= (ex_wb_q.aux_val & 32'hE005_003F) | 32'h0000_0010;
                            SYS_CR2:        cr2_q            <= ex_wb_q.aux_val;
                            SYS_CR3:        cr3_q            <= ex_wb_q.aux_val;
                            SYS_CR4:        cr4_q            <= ex_wb_q.aux_val & P55C_CR4_MASK;
                            SYS_GDTR_BASE:  gdtr_base_q      <= ex_wb_q.aux_val;
                            SYS_GDTR_LIM:   gdtr_lim_q       <= ex_wb_q.aux_val[15:0];
                            SYS_IDTR_BASE:  idtr_base_q      <= ex_wb_q.aux_val;
                            SYS_IDTR_LIM:   idtr_lim_q       <= ex_wb_q.aux_val[15:0];
                            SYS_SMBASE:     smbase_q         <= ex_wb_q.aux_val;
                            SYS_CPL: begin
                                cpl_q           <= ex_wb_q.aux_val[1:0];
                                dtlb_cpl_user_q <= (ex_wb_q.aux_val[1:0] == 2'd3);
                            end
                            SYS_DR6:        dr6_q            <= ex_wb_q.aux_val;
                            SYS_DR7:        dr7_q            <= ex_wb_q.aux_val;
                            SYS_IO_RESTART: io_restart_eip_q <= ex_wb_q.aux_val;
                            SYS_DR_BY_REG: begin
                                if (ex_wb_q.sys_wr_reg == 3'd6)      dr6_q <= ex_wb_q.aux_val;
                                else if (ex_wb_q.sys_wr_reg >= 3'd4) dr7_q <= ex_wb_q.aux_val;
                            end
                            SYS_SMSW_LMSW:  cr0_q[3:0]       <= {ex_wb_q.aux_val[3:1], cr0_q[0] | ex_wb_q.aux_val[0]};
                            default: ;
                        endcase
                    end
                    if (ex_wb_q.wrmsr_en) begin
                        case (ex_wb_q.wrmsr_idx)
                            5'h10: tsc_q  <= {ex_wb_q.aux_val, ex_wb_q.dst_val};
                            5'h11: cesr_q <= ex_wb_q.dst_val;
                            5'h12: ctr0_q <= {ex_wb_q.aux_val[7:0], ex_wb_q.dst_val};
                            5'h13: ctr1_q <= {ex_wb_q.aux_val[7:0], ex_wb_q.dst_val};
                            default: ;
                        endcase
                    end
                    if (ex_wb_q.smm_op_en) begin
                        if (ex_wb_q.smm_op_sub == 3'd1) begin
                            do_smm_seg_init = 1'b1;
                            cr0_q            <= cr0_q & ~(32'h8000_000D);
                            eflags_q         <= 32'h0000_0002;
                            eflags_if_fast_q <= 1'b0;
                            dr7_q           <= 32'h0000_0400;
                            cpl_q           <= 2'd0;
                            dtlb_cpl_user_q <= 1'b0;
                        end else if (ex_wb_q.smm_op_sub == 3'd3) begin
                            in_smm_q <= 1'b0;
                            if (smm_was_halt_q && ex_wb_q.aux_val[16]) halted_q <= 1'b1;
                            smm_was_halt_q <= 1'b0;
                        end
                    end
                    if (ex_wb_q.record_io_eip) io_restart_eip_q <= ex_wb_q.inst_eip;
                    if (ex_wb_q.u_end && ex_wb_q.br_taken && nmi_masked_q && !in_smm_q && ex_wb_q.br_is_urom) begin
                        nmi_masked_q <= 1'b0;
                    end
                end

                // Shared bulk segment cache init for SMM entry (4 GB flat) and soft INIT (64 KB real).
                if (do_smm_seg_init || do_soft_init) begin
                    logic [31:0] bulk_lim;
                    bulk_lim         = do_smm_seg_init ? 32'hFFFF_FFFF : 32'h0000_FFFF;
                    btb_cs_flush_q   <= 1'b1;
                    default_32_dec_q <= 1'b0;
                    seg_q[SEG_CS] <= make_real_seg(do_smm_seg_init ? smbase_q[19:4] : 16'hF000,
                                                   do_smm_seg_init ? smbase_q       : 32'hFFFF_0000,
                                                   bulk_lim, 8'h9B, 1'b0);
                    seg_q[SEG_ES] <= make_real_seg(16'h0000, 32'h0000_0000, bulk_lim, 8'h93, 1'b0);
                    seg_q[SEG_SS] <= make_real_seg(16'h0000, 32'h0000_0000, bulk_lim, 8'h93, 1'b0);
                    seg_q[SEG_DS] <= make_real_seg(16'h0000, 32'h0000_0000, bulk_lim, 8'h93, 1'b0);
                    seg_q[SEG_FS] <= make_real_seg(16'h0000, 32'h0000_0000, bulk_lim, 8'h93, 1'b0);
                    seg_q[SEG_GS] <= make_real_seg(16'h0000, 32'h0000_0000, bulk_lim, 8'h93, 1'b0);
                    seg_flat_q[SEG_CS] <= do_smm_seg_init && (smbase_q == 32'd0);
                    seg_flat_q[SEG_ES] <= do_smm_seg_init;
                    seg_flat_q[SEG_SS] <= do_smm_seg_init;
                    seg_flat_q[SEG_DS] <= do_smm_seg_init;
                    seg_flat_q[SEG_FS] <= do_smm_seg_init;
                    seg_flat_q[SEG_GS] <= do_smm_seg_init;
                end
            end
        end
    end

endmodule
