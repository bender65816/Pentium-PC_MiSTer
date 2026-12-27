// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 32-entry synchronous M10K ITLB (F1->F2), 64-entry 4-way synchronous M10K DTLB
// (A1->M1), 2-entry 4 MB PSE CAM, and hardware PTW
// (CR0.PG, CR0.WP, CR3, CR4.PSE, A/D updates, INVLPG).
// Reference: Intel Pentium Processor Family Developer's Manual (243192 Ch. 3-4).

module p55c_tlb_ptw #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,

    // Control state
    input  logic        cr0_pg,
    input  logic        cr0_wp,
    input  logic [31:0] cr3,
    input  logic        cr4_pse,
    input  logic        a20m_n,
    input  logic        flush_all,
    input  logic        invlpg_valid,
    input  logic [31:0] invlpg_vaddr,

    // Synchronous ITLB lookup (F1 address -> F2 result, parallel with L1I)
    input  logic        f1_itlb_en,
    input  logic [31:0] f1_itlb_vaddr,
    input  logic        f1_itlb_user,
    output logic        f2_itlb_hit,
    output logic        f2_itlb_hit_ok,
    output logic [31:0] f2_itlb_paddr,
    output logic        f2_itlb_pcd,
    output logic        f2_itlb_perm_fault,

    // Synchronous DTLB lookup (A1 read address -> M1 tag/perm result, parallel with VIPT L1D)
    input  logic [31:0] a1_dtlb_vaddr,
    input  logic [31:0] m1_dtlb_vaddr,
    input  logic        m1_dtlb_write,
    input  logic        m1_dtlb_user,
    output logic        m1_dtlb_hit,
    output logic [31:0] m1_dtlb_paddr,
    output logic        m1_dtlb_pcd,
    output logic        m1_dtlb_perm_fault,

    // PTW request interface
    input  logic        ptw_req_valid,
    input  logic        ptw_req_is_inst,
    input  logic        ptw_req_is_write,
    input  logic        ptw_req_is_user,
    input  logic [31:0] ptw_req_vaddr,
    output logic        ptw_busy,
    output logic        ptw_done,
    output logic        ptw_fault,
    output logic [3:0]  ptw_fault_err,
    output logic [31:0] ptw_paddr,
    output logic        ptw_pcd,

    // Physical memory port to BIU (32-bit aligned reads/writes)
    output logic        mem_req_valid,
    output logic        mem_req_we,
    output logic [31:0] mem_req_paddr,
    output logic [31:0] mem_req_wdata,
    input  logic        mem_rsp_ready,
    input  logic        mem_rsp_rvalid,
    input  logic [31:0] mem_rsp_rdata
);

    function automatic logic [31:0] apply_a20(input logic [31:0] pa, input logic a20_n);
        logic [31:0] r;
        r = pa;
        if (!a20_n) r[20] = 1'b0;
        return r;
    endfunction

    // ITLB: 32 entries = 8 sets x 4 ways in reset-free M10Ks.
    // Entry: {tag[16:0], ppn[19:0], u, pcd} = 39 bits (1 M10K per way).
    (* ramstyle = "M10K" *) logic [38:0] itlb_w0 [0:7];
    (* ramstyle = "M10K" *) logic [38:0] itlb_w1 [0:7];
    (* ramstyle = "M10K" *) logic [38:0] itlb_w2 [0:7];
    (* ramstyle = "M10K" *) logic [38:0] itlb_w3 [0:7];
    logic [38:0] itlb_r0_q, itlb_r1_q, itlb_r2_q, itlb_r3_q;
    logic [3:0]  itlb_valid_q [0:7];
    logic [1:0]  itlb_rr_q;

    logic [3:0]  itlb_we_c;
    logic [38:0] itlb_wdata_c;

    // Registered F2 ITLB lookup context.
    logic [31:0] f2_va_q;
    logic        f2_usr_q;
    logic [2:0]  f2_iidx_q;

    // DTLB: 64 entries = 16 sets x 4 ways in reset-free M10Ks.
    // Entry: {tag[15:0], ppn[19:0], u, w, d, pcd} = 40 bits (1 M10K per way).
    (* ramstyle = "M10K" *) logic [39:0] dtlb_w0 [0:15];
    (* ramstyle = "M10K" *) logic [39:0] dtlb_w1 [0:15];
    (* ramstyle = "M10K" *) logic [39:0] dtlb_w2 [0:15];
    (* ramstyle = "M10K" *) logic [39:0] dtlb_w3 [0:15];
    logic [39:0] dtlb_r0_q, dtlb_r1_q, dtlb_r2_q, dtlb_r3_q;
    logic [3:0]  dtlb_valid_q [0:15];
    logic [1:0]  dtlb_rr_q;

    logic [3:0]  dtlb_we_c;
    logic [39:0] dtlb_wdata_c;
    logic [3:0]  m1_didx_q;

    // 2-entry fully-associative 4 MB PSE large-page TLB.
    typedef struct packed {
        logic       valid;
        logic [9:0] vpn10;
        logic [9:0] ppn10;
        logic       u;
        logic       w;
        logic       d;
        logic       pcd;
    } pse_entry_t;

    pse_entry_t pse_q [0:1];
    logic       pse_rr_q;

    typedef enum logic [3:0] {
        PTW_IDLE    = 4'd0,
        PTW_PDE_ISS = 4'd1,
        PTW_PDE_WT  = 4'd2,
        PTW_PDE_CHK = 4'd3,
        PTW_PDE_AD  = 4'd4,
        PTW_PTE_ISS = 4'd5,
        PTW_PTE_WT  = 4'd6,
        PTW_PTE_CHK = 4'd7,
        PTW_PTE_AD  = 4'd8,
        PTW_INSTALL = 4'd9
    } ptw_state_e;

    ptw_state_e  ptw_st_q;
    logic        req_inst_q, req_wr_q, req_usr_q;
    logic [31:0] req_va_q;
    logic [31:0] pde_q, pte_q;
    logic [31:0] pde_pa_q, pte_pa_q;
    logic        is_4m_q;
    logic        ptw_kill_q;

    wire ptw_hijack_c = (ptw_st_q == PTW_PTE_CHK) || (ptw_st_q == PTW_PTE_AD) ||
                        ((ptw_st_q == PTW_INSTALL) && !is_4m_q);
    wire [2:0] i_idx = (ptw_hijack_c &&  req_inst_q) ? req_va_q[14:12] :
                       (f1_itlb_en                   ? f1_itlb_vaddr[14:12] : f2_va_q[14:12]);
    wire [3:0] d_idx = (ptw_hijack_c && !req_inst_q) ? req_va_q[15:12] : a1_dtlb_vaddr[15:12];

    // Reset-free Single-Port Write-Through M10K ITLB & DTLB blocks.
    always_ff @(posedge clk_cpu) begin
        if (itlb_we_c[0]) begin itlb_w0[i_idx] <= itlb_wdata_c; itlb_r0_q <= itlb_wdata_c; end else itlb_r0_q <= itlb_w0[i_idx];
        if (itlb_we_c[1]) begin itlb_w1[i_idx] <= itlb_wdata_c; itlb_r1_q <= itlb_wdata_c; end else itlb_r1_q <= itlb_w1[i_idx];
        if (itlb_we_c[2]) begin itlb_w2[i_idx] <= itlb_wdata_c; itlb_r2_q <= itlb_wdata_c; end else itlb_r2_q <= itlb_w2[i_idx];
        if (itlb_we_c[3]) begin itlb_w3[i_idx] <= itlb_wdata_c; itlb_r3_q <= itlb_wdata_c; end else itlb_r3_q <= itlb_w3[i_idx];

        if (dtlb_we_c[0]) begin dtlb_w0[d_idx] <= dtlb_wdata_c; dtlb_r0_q <= dtlb_wdata_c; end else dtlb_r0_q <= dtlb_w0[d_idx];
        if (dtlb_we_c[1]) begin dtlb_w1[d_idx] <= dtlb_wdata_c; dtlb_r1_q <= dtlb_wdata_c; end else dtlb_r1_q <= dtlb_w1[d_idx];
        if (dtlb_we_c[2]) begin dtlb_w2[d_idx] <= dtlb_wdata_c; dtlb_r2_q <= dtlb_wdata_c; end else dtlb_r2_q <= dtlb_w2[d_idx];
        if (dtlb_we_c[3]) begin dtlb_w3[d_idx] <= dtlb_wdata_c; dtlb_r3_q <= dtlb_wdata_c; end else dtlb_r3_q <= dtlb_w3[d_idx];
    end

    // F2 ITLB tag match from registered M10K outputs + 4 MB PSE CAM (flat per-way hit_ok).
    wire [3:0] f2_ival_c = (f2_iidx_q == f2_va_q[14:12]) ? itlb_valid_q[f2_iidx_q] : 4'b0000;
    always_comb begin
        logic [3:0]  im, i_ok;
        logic [1:0]  pm, p_ok;
        logic [21:0] isel;

        im[0]   = f2_ival_c[0] && (itlb_r0_q[38:22] == f2_va_q[31:15]);
        im[1]   = f2_ival_c[1] && (itlb_r1_q[38:22] == f2_va_q[31:15]);
        im[2]   = f2_ival_c[2] && (itlb_r2_q[38:22] == f2_va_q[31:15]);
        im[3]   = f2_ival_c[3] && (itlb_r3_q[38:22] == f2_va_q[31:15]);

        i_ok[0] = im[0] && !(f2_usr_q && !itlb_r0_q[1]);
        i_ok[1] = im[1] && !(f2_usr_q && !itlb_r1_q[1]);
        i_ok[2] = im[2] && !(f2_usr_q && !itlb_r2_q[1]);
        i_ok[3] = im[3] && !(f2_usr_q && !itlb_r3_q[1]);

        pm[0]   = pse_q[0].valid && (pse_q[0].vpn10 == f2_va_q[31:22]);
        pm[1]   = pse_q[1].valid && (pse_q[1].vpn10 == f2_va_q[31:22]);
        p_ok[0] = pm[0] && !(f2_usr_q && !pse_q[0].u);
        p_ok[1] = pm[1] && !(f2_usr_q && !pse_q[1].u);

        isel  = ({22{im[0]}} & itlb_r0_q[21:0]) |
                ({22{im[1]}} & itlb_r1_q[21:0]) |
                ({22{im[2]}} & itlb_r2_q[21:0]) |
                ({22{im[3]}} & itlb_r3_q[21:0]);

        f2_itlb_hit        = !cr0_pg || (|im) || (cr4_pse && (|pm));
        f2_itlb_hit_ok     = !cr0_pg || (|i_ok) || (!(|im) && cr4_pse && (|p_ok));
        f2_itlb_paddr      = apply_a20(f2_va_q, a20m_n);
        f2_itlb_pcd        = 1'b0;
        f2_itlb_perm_fault = 1'b0;

        if (!cr0_pg) begin
        end else if (|im) begin
            f2_itlb_paddr      = apply_a20({isel[21:2], f2_va_q[11:0]}, a20m_n);
            f2_itlb_pcd        = isel[0];
            f2_itlb_perm_fault = f2_usr_q && !isel[1];
        end else if (cr4_pse) begin
            for (int p = 0; p < 2; p = p + 1) begin
                if (pm[p]) begin
                    f2_itlb_paddr      = apply_a20({pse_q[p].ppn10, f2_va_q[21:0]}, a20m_n);
                    f2_itlb_pcd        = pse_q[p].pcd;
                    f2_itlb_perm_fault = f2_usr_q && !pse_q[p].u;
                end
            end
        end
    end

    // M1 DTLB tag match from registered M10K outputs + 4 MB PSE CAM (3-level flat hit tree).
    wire [3:0] m1_dval_c = (m1_didx_q == m1_dtlb_vaddr[15:12]) ? dtlb_valid_q[m1_didx_q] : 4'b0000;
    always_comb begin
        logic [3:0]  wm, w_dok, w_pf;
        logic [1:0]  pm, p_dok, p_pf;
        logic [23:0] wsel;
        logic [13:0] psel;

        wm[0] = m1_dval_c[0] && (dtlb_r0_q[39:24] == m1_dtlb_vaddr[31:16]);
        wm[1] = m1_dval_c[1] && (dtlb_r1_q[39:24] == m1_dtlb_vaddr[31:16]);
        wm[2] = m1_dval_c[2] && (dtlb_r2_q[39:24] == m1_dtlb_vaddr[31:16]);
        wm[3] = m1_dval_c[3] && (dtlb_r3_q[39:24] == m1_dtlb_vaddr[31:16]);

        w_pf[0]  = (m1_dtlb_user && !dtlb_r0_q[3]) || (m1_dtlb_write && !dtlb_r0_q[2] && (m1_dtlb_user || cr0_wp));
        w_pf[1]  = (m1_dtlb_user && !dtlb_r1_q[3]) || (m1_dtlb_write && !dtlb_r1_q[2] && (m1_dtlb_user || cr0_wp));
        w_pf[2]  = (m1_dtlb_user && !dtlb_r2_q[3]) || (m1_dtlb_write && !dtlb_r2_q[2] && (m1_dtlb_user || cr0_wp));
        w_pf[3]  = (m1_dtlb_user && !dtlb_r3_q[3]) || (m1_dtlb_write && !dtlb_r3_q[2] && (m1_dtlb_user || cr0_wp));

        w_dok[0] = !m1_dtlb_write || dtlb_r0_q[1] || w_pf[0];
        w_dok[1] = !m1_dtlb_write || dtlb_r1_q[1] || w_pf[1];
        w_dok[2] = !m1_dtlb_write || dtlb_r2_q[1] || w_pf[2];
        w_dok[3] = !m1_dtlb_write || dtlb_r3_q[1] || w_pf[3];

        wsel  = ({24{wm[0]}} & dtlb_r0_q[23:0]) |
                ({24{wm[1]}} & dtlb_r1_q[23:0]) |
                ({24{wm[2]}} & dtlb_r2_q[23:0]) |
                ({24{wm[3]}} & dtlb_r3_q[23:0]);

        pm[0]    = cr4_pse && pse_q[0].valid && (pse_q[0].vpn10 == m1_dtlb_vaddr[31:22]);
        pm[1]    = cr4_pse && pse_q[1].valid && (pse_q[1].vpn10 == m1_dtlb_vaddr[31:22]);

        p_pf[0]  = (m1_dtlb_user && !pse_q[0].u) || (m1_dtlb_write && !pse_q[0].w && (m1_dtlb_user || cr0_wp));
        p_pf[1]  = (m1_dtlb_user && !pse_q[1].u) || (m1_dtlb_write && !pse_q[1].w && (m1_dtlb_user || cr0_wp));
        p_dok[0] = !m1_dtlb_write || pse_q[0].d || p_pf[0];
        p_dok[1] = !m1_dtlb_write || pse_q[1].d || p_pf[1];

        psel  = ({14{pm[0]}} & {pse_q[0].ppn10, pse_q[0].u, pse_q[0].w, pse_q[0].d, pse_q[0].pcd}) |
                ({14{pm[1]}} & {pse_q[1].ppn10, pse_q[1].u, pse_q[1].w, pse_q[1].d, pse_q[1].pcd});

        m1_dtlb_hit        = !cr0_pg || (|(wm & w_dok)) || (|(pm & p_dok));
        m1_dtlb_perm_fault = cr0_pg && ((|(wm & w_pf)) || (!(|wm) && (|(pm & p_pf))));

        if (!cr0_pg) begin
            m1_dtlb_paddr = apply_a20(m1_dtlb_vaddr, a20m_n);
            m1_dtlb_pcd   = 1'b0;
        end else if (|wm) begin
            m1_dtlb_paddr = apply_a20({wsel[23:4], m1_dtlb_vaddr[11:0]}, a20m_n);
            m1_dtlb_pcd   = wsel[0];
        end else begin
            m1_dtlb_paddr = apply_a20({psel[13:4], m1_dtlb_vaddr[21:0]}, a20m_n);
            m1_dtlb_pcd   = psel[0];
        end
    end

    // PTW M10K install signals & physical memory interface.
    assign ptw_busy = (ptw_st_q != PTW_IDLE);

    wire ptw_can_install_c = !ptw_kill_q && !flush_all && !invlpg_valid;

    logic [1:0] ptw_iway_c, ptw_dway_c;
    logic       ptw_ihit_c, ptw_dhit_c;
    always_comb begin
        logic eff_u, eff_w, eff_d, eff_pcd;
        logic [3:0] ov_iv, ov_dv;
        eff_u   = pde_q[2] & pte_q[2];
        eff_w   = pde_q[1] & pte_q[1];
        eff_d   = pte_q[6] | req_wr_q;
        eff_pcd = pte_q[4];

        ov_iv      = itlb_valid_q[req_va_q[14:12]];
        ptw_iway_c = itlb_rr_q;
        ptw_ihit_c = 1'b0;
        if (ov_iv[0] && (itlb_r0_q[38:22] == req_va_q[31:15])) begin ptw_iway_c = 2'd0; ptw_ihit_c = 1'b1; end
        if (ov_iv[1] && (itlb_r1_q[38:22] == req_va_q[31:15])) begin ptw_iway_c = 2'd1; ptw_ihit_c = 1'b1; end
        if (ov_iv[2] && (itlb_r2_q[38:22] == req_va_q[31:15])) begin ptw_iway_c = 2'd2; ptw_ihit_c = 1'b1; end
        if (ov_iv[3] && (itlb_r3_q[38:22] == req_va_q[31:15])) begin ptw_iway_c = 2'd3; ptw_ihit_c = 1'b1; end

        ov_dv      = dtlb_valid_q[req_va_q[15:12]];
        ptw_dway_c = dtlb_rr_q;
        ptw_dhit_c = 1'b0;
        if (ov_dv[0] && (dtlb_r0_q[39:24] == req_va_q[31:16])) begin ptw_dway_c = 2'd0; ptw_dhit_c = 1'b1; end
        if (ov_dv[1] && (dtlb_r1_q[39:24] == req_va_q[31:16])) begin ptw_dway_c = 2'd1; ptw_dhit_c = 1'b1; end
        if (ov_dv[2] && (dtlb_r2_q[39:24] == req_va_q[31:16])) begin ptw_dway_c = 2'd2; ptw_dhit_c = 1'b1; end
        if (ov_dv[3] && (dtlb_r3_q[39:24] == req_va_q[31:16])) begin ptw_dway_c = 2'd3; ptw_dhit_c = 1'b1; end

        itlb_we_c    = 4'b0000;
        itlb_wdata_c = {req_va_q[31:15], pte_q[31:12], eff_u, eff_pcd};

        dtlb_we_c    = 4'b0000;
        dtlb_wdata_c = {req_va_q[31:16], pte_q[31:12], eff_u, eff_w, eff_d, eff_pcd};

        if (ptw_st_q == PTW_INSTALL && !is_4m_q && ptw_can_install_c) begin
            if (req_inst_q) itlb_we_c = 4'b0001 << ptw_iway_c;
            else            dtlb_we_c = 4'b0001 << ptw_dway_c;
        end

        mem_req_valid = 1'b0;
        mem_req_we    = 1'b0;
        mem_req_paddr = 32'd0;
        mem_req_wdata = 32'd0;

        case (ptw_st_q)
            PTW_PDE_ISS: begin
                mem_req_valid = 1'b1;
                mem_req_paddr = pde_pa_q;
            end
            PTW_PDE_AD: begin
                mem_req_valid = 1'b1;
                mem_req_we    = 1'b1;
                mem_req_paddr = pde_pa_q;
                mem_req_wdata = pde_q | 32'h0000_0020 | ((is_4m_q && req_wr_q) ? 32'h0000_0040 : 32'd0);
            end
            PTW_PTE_ISS: begin
                mem_req_valid = 1'b1;
                mem_req_paddr = pte_pa_q;
            end
            PTW_PTE_AD: begin
                mem_req_valid = 1'b1;
                mem_req_we    = 1'b1;
                mem_req_paddr = pte_pa_q;
                mem_req_wdata = pte_q | 32'h0000_0020 | (req_wr_q ? 32'h0000_0040 : 32'd0);
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            ptw_st_q      <= PTW_IDLE;
            ptw_done      <= 1'b0;
            ptw_fault     <= 1'b0;
            ptw_fault_err <= 4'd0;
            ptw_paddr     <= 32'd0;
            ptw_pcd       <= 1'b0;
            f2_va_q       <= 32'd0;
            f2_usr_q      <= 1'b0;
            f2_iidx_q     <= 3'd0;
            m1_didx_q     <= 4'd0;
            itlb_rr_q     <= 2'd0;
            dtlb_rr_q     <= 2'd0;
            pse_rr_q      <= 1'b0;
            req_inst_q    <= 1'b0;
            req_wr_q      <= 1'b0;
            req_usr_q     <= 1'b0;
            req_va_q      <= 32'd0;
            pde_q         <= 32'd0;
            pte_q         <= 32'd0;
            pde_pa_q      <= 32'd0;
            pte_pa_q      <= 32'd0;
            is_4m_q       <= 1'b0;
            ptw_kill_q    <= 1'b0;
            for (int i = 0; i < 8; i = i + 1)  itlb_valid_q[i] <= 4'b0000;
            for (int j = 0; j < 16; j = j + 1) dtlb_valid_q[j] <= 4'b0000;
            for (int k = 0; k < 2; k = k + 1)  pse_q[k]        <= '0;
        end else begin
            ptw_done <= 1'b0;
            ptw_fault<= 1'b0;

            if (f1_itlb_en) begin
                f2_va_q  <= f1_itlb_vaddr;
                f2_usr_q <= f1_itlb_user;
            end

            f2_iidx_q <= i_idx;
            m1_didx_q <= d_idx;

            if (flush_all) begin
                if (ptw_st_q != PTW_IDLE) ptw_kill_q <= 1'b1;
                for (int i = 0; i < 8; i = i + 1)  itlb_valid_q[i] <= 4'b0000;
                for (int j = 0; j < 16; j = j + 1) dtlb_valid_q[j] <= 4'b0000;
                for (int k = 0; k < 2; k = k + 1)  pse_q[k].valid  <= 1'b0;
            end else if (invlpg_valid) begin
                if (ptw_st_q != PTW_IDLE) ptw_kill_q <= 1'b1;
                itlb_valid_q[invlpg_vaddr[14:12]] <= 4'b0000;
                dtlb_valid_q[invlpg_vaddr[15:12]] <= 4'b0000;
                for (int k = 0; k < 2; k = k + 1) begin
                    if (pse_q[k].vpn10 == invlpg_vaddr[31:22]) begin
                        pse_q[k].valid <= 1'b0;
                    end
                end
            end

            case (ptw_st_q)
                PTW_IDLE: begin
                    ptw_kill_q <= 1'b0;
                    if (ptw_req_valid && !flush_all && !invlpg_valid) begin
                        req_inst_q <= ptw_req_is_inst;
                        req_wr_q   <= ptw_req_is_write;
                        req_usr_q  <= ptw_req_is_user;
                        req_va_q   <= ptw_req_vaddr;
                        pde_pa_q   <= apply_a20({cr3[31:12], ptw_req_vaddr[31:22], 2'b00}, a20m_n);
                        is_4m_q    <= 1'b0;
                        ptw_st_q   <= PTW_PDE_ISS;
                    end
                end

                PTW_PDE_ISS: begin
                    if (mem_rsp_ready) begin
                        if (mem_rsp_rvalid) begin
                            pde_q    <= mem_rsp_rdata;
                            ptw_st_q <= PTW_PDE_CHK;
                        end else begin
                            ptw_st_q <= PTW_PDE_WT;
                        end
                    end
                end

                PTW_PDE_WT: begin
                    if (mem_rsp_rvalid) begin
                        pde_q    <= mem_rsp_rdata;
                        ptw_st_q <= PTW_PDE_CHK;
                    end
                end

                PTW_PDE_CHK: begin
                    if (!pde_q[0]) begin
                        ptw_done      <= 1'b1;
                        ptw_fault     <= 1'b1;
                        ptw_fault_err <= {1'b0, req_usr_q, req_wr_q, 1'b0};
                        ptw_st_q      <= PTW_IDLE;
                    end else if (cr4_pse && pde_q[7]) begin
                        is_4m_q <= 1'b1;
                        if (pde_q[21:13] != 9'd0) begin
                            ptw_done      <= 1'b1;
                            ptw_fault     <= 1'b1;
                            ptw_fault_err <= {1'b1, req_usr_q, req_wr_q, 1'b1};
                            ptw_st_q      <= PTW_IDLE;
                        end else if ((req_usr_q && !pde_q[2]) ||
                                     (req_wr_q && !pde_q[1] && (req_usr_q || cr0_wp))) begin
                            ptw_done      <= 1'b1;
                            ptw_fault     <= 1'b1;
                            ptw_fault_err <= {1'b0, req_usr_q, req_wr_q, 1'b1};
                            ptw_st_q      <= PTW_IDLE;
                        end else if (!pde_q[5] || (req_wr_q && !pde_q[6])) begin
                            ptw_st_q <= PTW_PDE_AD;
                        end else begin
                            ptw_st_q <= PTW_INSTALL;
                        end
                    end else begin
                        is_4m_q  <= 1'b0;
                        pte_pa_q <= apply_a20({pde_q[31:12], req_va_q[21:12], 2'b00}, a20m_n);
                        if (!pde_q[5]) begin
                            ptw_st_q <= PTW_PDE_AD;
                        end else begin
                            ptw_st_q <= PTW_PTE_ISS;
                        end
                    end
                end

                PTW_PDE_AD: begin
                    if (mem_rsp_ready) begin
                        pde_q <= pde_q | 32'h0000_0020 | ((is_4m_q && req_wr_q) ? 32'h0000_0040 : 32'd0);
                        if (is_4m_q) ptw_st_q <= PTW_INSTALL;
                        else         ptw_st_q <= PTW_PTE_ISS;
                    end
                end

                PTW_PTE_ISS: begin
                    if (mem_rsp_ready) begin
                        if (mem_rsp_rvalid) begin
                            pte_q    <= mem_rsp_rdata;
                            ptw_st_q <= PTW_PTE_CHK;
                        end else begin
                            ptw_st_q <= PTW_PTE_WT;
                        end
                    end
                end

                PTW_PTE_WT: begin
                    if (mem_rsp_rvalid) begin
                        pte_q    <= mem_rsp_rdata;
                        ptw_st_q <= PTW_PTE_CHK;
                    end
                end

                PTW_PTE_CHK: begin
                    logic eff_u, eff_w;
                    eff_u = pde_q[2] & pte_q[2];
                    eff_w = pde_q[1] & pte_q[1];
                    if (!pte_q[0]) begin
                        ptw_done      <= 1'b1;
                        ptw_fault     <= 1'b1;
                        ptw_fault_err <= {1'b0, req_usr_q, req_wr_q, 1'b0};
                        ptw_st_q      <= PTW_IDLE;
                    end else if ((req_usr_q && !eff_u) ||
                                 (req_wr_q && !eff_w && (req_usr_q || cr0_wp))) begin
                        ptw_done      <= 1'b1;
                        ptw_fault     <= 1'b1;
                        ptw_fault_err <= {1'b0, req_usr_q, req_wr_q, 1'b1};
                        ptw_st_q      <= PTW_IDLE;
                    end else if (!pte_q[5] || (req_wr_q && !pte_q[6])) begin
                        ptw_st_q <= PTW_PTE_AD;
                    end else begin
                        ptw_st_q <= PTW_INSTALL;
                    end
                end

                PTW_PTE_AD: begin
                    if (mem_rsp_ready) begin
                        pte_q    <= pte_q | 32'h0000_0020 | (req_wr_q ? 32'h0000_0040 : 32'd0);
                        ptw_st_q <= PTW_INSTALL;
                    end
                end

                PTW_INSTALL: begin
                    ptw_done   <= 1'b1;
                    ptw_fault  <= 1'b0;
                    ptw_kill_q <= 1'b0;
                    if (is_4m_q) begin
                        ptw_paddr <= apply_a20({pde_q[31:22], req_va_q[21:0]}, a20m_n);
                        ptw_pcd   <= pde_q[4];
                        if (ptw_can_install_c) begin
                            logic slot;
                            logic pse_hit;
                            slot    = pse_rr_q;
                            pse_hit = 1'b0;
                            for (int k = 0; k < 2; k = k + 1) begin
                                if (pse_q[k].valid && pse_q[k].vpn10 == req_va_q[31:22]) begin
                                    slot    = k[0];
                                    pse_hit = 1'b1;
                                end
                            end
                            pse_q[slot].valid <= 1'b1;
                            pse_q[slot].vpn10 <= req_va_q[31:22];
                            pse_q[slot].ppn10 <= pde_q[31:22];
                            pse_q[slot].u     <= pde_q[2];
                            pse_q[slot].w     <= pde_q[1];
                            pse_q[slot].d     <= pde_q[6] | req_wr_q;
                            pse_q[slot].pcd   <= pde_q[4];
                            if (!pse_hit) pse_rr_q <= ~pse_rr_q;
                        end
                    end else begin
                        ptw_paddr <= apply_a20({pte_q[31:12], req_va_q[11:0]}, a20m_n);
                        ptw_pcd   <= pte_q[4];
                        if (ptw_can_install_c) begin
                            if (req_inst_q) begin
                                itlb_valid_q[req_va_q[14:12]][ptw_iway_c] <= 1'b1;
                                if (!ptw_ihit_c) itlb_rr_q <= itlb_rr_q + 2'd1;
                            end else begin
                                dtlb_valid_q[req_va_q[15:12]][ptw_dway_c] <= 1'b1;
                                if (!ptw_dhit_c) dtlb_rr_q <= dtlb_rr_q + 2'd1;
                            end
                        end
                    end
                    ptw_st_q <= PTW_IDLE;
                end

                default: ptw_st_q <= PTW_IDLE;
            endcase
        end
    end

endmodule
