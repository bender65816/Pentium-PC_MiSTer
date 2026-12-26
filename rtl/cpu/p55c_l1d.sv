// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 16 KB 4-way Write-Back M10K L1D (512x16 byte-enabled lanes + 128x11 M10K
// valid/dirty/PLRU metadata), 4-entry x 64-bit Store Buffer with byte-granular
// CAM bypass, single 4-entry x 64-bit LFB (evict-before-fill), Host BIU arbiter,
// and DMA snoop.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module p55c_l1d
    import host_bus_pkg::*;
#(
    parameter bit ALIGN_IO_BUS = 1'b0,
    parameter int L1D_SIZE_KB  = 16,
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         cache_disable,  // CR0.CD
    input  logic         smiact_n,

    // M1 index launch / M2 physical tag check & result (64-bit aligned qword)
    input  logic         a1_rd_valid,
    input  logic         m1_flush,
    input  logic         m1_hold,
    input  logic         m1_tlb_ok,
    input  logic [31:0]  a1_vaddr,
    input  logic [31:0]  m1_paddr,
    input  logic         m1_pcd,
    input  logic         a1_is_io,
    input  logic         a1_lock,
    input  logic [7:0]   m1_be,
    output logic         m1_hit,
    output logic [63:0]  m1_rdata,

    // WB Store Buffer enqueue (64-bit aligned qword store)
    input  logic         wb_st_valid,
    input  logic [31:0]  wb_st_paddr,
    input  logic [63:0]  wb_st_wdata,
    input  logic [7:0]   wb_st_be,
    input  logic         wb_st_uncached,
    input  logic         wb_st_is_io,
    input  logic         wb_st_lock,
    output logic         sb_full,
    output logic         sb_empty,

    // Special / cache maintenance commands from WB
    input  logic         spec_req_valid,
    input  host_special_e spec_req_cyc,
    output logic         spec_req_done,
    output logic [7:0]   spec_inta_vec,

    // PTW physical memory port
    input  logic         ptw_req_valid,
    input  logic         ptw_req_we,
    input  logic [31:0]  ptw_req_paddr,
    input  logic [31:0]  ptw_req_wdata,
    output logic         ptw_rsp_ready,
    output logic         ptw_rsp_rvalid,
    output logic [31:0]  ptw_rsp_rdata,

    // L1I refill port
    input  logic         l1i_req_valid,
    input  logic [31:0]  l1i_req_paddr,
    output logic         l1i_req_ready,
    output logic         l1i_rsp_rvalid,
    output logic [63:0]  l1i_rsp_rdata,
    output logic         l1i_rsp_ken_n,

    // Snoop invalidation out to L1I (SMC + DMA)
    output logic         l1i_snoop_valid,
    output logic [31:5]  l1i_snoop_line,
    output logic         l1i_snoop_is_smc,

    // Host bus (to L2 cache) & DMA snoop
    output host_req_t    host_req,
    input  host_rsp_t    host_rsp,
    input  snoop_req_t   snoop_req,
    output snoop_rsp_t   snoop_rsp
);

    localparam int SETS     = (L1D_SIZE_KB == 32) ? 256 : 128;
    localparam int SET_BITS = $clog2(SETS);
    localparam int D_DEPTH  = SETS * 4;
    localparam int D_ABITS  = SET_BITS + 2;

    // 16 KB (128 sets) or 32 KB (256 sets) x 4 ways x 4 qwords x 64 bits (reset-free M10K reads).
    (* ramstyle = "M10K" *) logic [1:0][7:0] w0_l0 [0:D_DEPTH-1], w0_l1 [0:D_DEPTH-1], w0_l2 [0:D_DEPTH-1], w0_l3 [0:D_DEPTH-1];
    (* ramstyle = "M10K" *) logic [1:0][7:0] w1_l0 [0:D_DEPTH-1], w1_l1 [0:D_DEPTH-1], w1_l2 [0:D_DEPTH-1], w1_l3 [0:D_DEPTH-1];
    (* ramstyle = "M10K" *) logic [1:0][7:0] w2_l0 [0:D_DEPTH-1], w2_l1 [0:D_DEPTH-1], w2_l2 [0:D_DEPTH-1], w2_l3 [0:D_DEPTH-1];
    (* ramstyle = "M10K" *) logic [1:0][7:0] w3_l0 [0:D_DEPTH-1], w3_l1 [0:D_DEPTH-1], w3_l2 [0:D_DEPTH-1], w3_l3 [0:D_DEPTH-1];

    // 4 ways x (SETS x 20-bit) single-read-port tag M10Ks = 4 M10Ks.
    (* ramstyle = "M10K" *) logic [19:0] tag_w0 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [19:0] tag_w1 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [19:0] tag_w2 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [19:0] tag_w3 [0:SETS-1];

    // Packed metadata M10K (SETS x 11): {plru[2:0], dirty[3:0], valid[3:0]} = 1 M10K.
    (* ramstyle = "M10K" *) logic [10:0] meta_ram [0:SETS-1];

    logic [63:0] rd_w0_q, rd_w1_q, rd_w2_q, rd_w3_q;
    logic [19:0] t0_q, t1_q, t2_q, t3_q;
    logic [10:0] meta_q;
    wire  [3:0]  meta_v = meta_q[3:0];
    wire  [3:0]  meta_d = meta_q[7:4];

    // 2-entry x 64-bit Shift-Down Store Buffer (sb_q[0] is oldest, sb_q[1] is newest).
    typedef struct packed {
        logic        valid;
        logic [31:0] paddr;
        logic [63:0] data;
        logic [7:0]  be;
        logic        uncached;
        logic        is_io;
        logic        lock;
        logic        smiact_n;
        logic        is_vga;
        logic        bypass_tag;
    } sb_entry_t;

    sb_entry_t  sb_q [0:1];
    logic [7:0] sb_mem_be_q [0:1];
    logic [1:0] sb_idx_eq_q;
    logic [1:0] sb_cnt_q;
    sb_entry_t  sb_head_e;
    assign sb_head_e = sb_q[0];

    assign sb_full  = (sb_cnt_q == 2'd2);
    assign sb_empty = (sb_cnt_q == 2'd0);

    // Shared 4-entry x 64-bit M10K line buffer (evict-before-fill reuses lfb_ram[0:3]).
    (* ramstyle = "M10K, no_rw_check" *) logic [63:0] lfb_ram [0:3];
    logic        lfb_we;
    logic [1:0]  lfb_waddr, lfb_raddr;
    logic [63:0] lfb_wdata, lfb_rdata_q;

    // Read pipeline registers for launched index lookup (reprobed to PIPT physical bit 12 on 32 KB color mismatch).
    logic                m1_val_q;
    logic                m1_recheck_q;
    logic [SET_BITS-1:0] m1_set_q;
    logic [1:0]          m1_qw_q;
    logic                m1_io_q;
    logic                m1_lock_q;
    wire                 m1_color_mism_c = (L1D_SIZE_KB == 32) && m1_val_q && m1_tlb_ok && !m1_io_q &&
                                           (m1_set_q[SET_BITS-1] != m1_paddr[12]);
    logic [SET_BITS-1:0] m1_phys_set_c;
    generate
        if (L1D_SIZE_KB == 32) begin : gen_m1_phys_32k
            assign m1_phys_set_c = {m1_paddr[12], m1_set_q[6:0]};
        end else begin : gen_m1_phys_16k
            assign m1_phys_set_c = m1_set_q;
        end
    endgenerate

    typedef enum logic [5:0] {
        D_RST_SWEEP   = 6'd0,
        D_IDLE        = 6'd1,
        D_EVICT_PRE   = 6'd2,
        D_EVICT_RD    = 6'd3,
        D_EVICT_WR    = 6'd4,
        D_FILL_ISS    = 6'd5,
        D_FILL_WT     = 6'd6,
        D_FILL_WR     = 6'd7,
        D_UC_RD_ISS   = 6'd8,
        D_UC_RD_WT    = 6'd9,
        D_UC_RDY      = 6'd10,
        D_SB_RD_TAG   = 6'd11,
        D_SB_TAG      = 6'd12,
        D_SB_WR_HIT   = 6'd13,
        D_SB_UC_WR    = 6'd14,
        D_PTW_RD_TAG  = 6'd15,
        D_PTW_TAG     = 6'd16,
        D_PTW_HIT     = 6'd17,
        D_PTW_ISS     = 6'd18,
        D_PTW_WT      = 6'd19,
        D_L1I_ISS     = 6'd20,
        D_L1I_WT      = 6'd21,
        D_SNP_RD_TAG  = 6'd22,
        D_SNP_TAG     = 6'd23,
        D_SNP_INV     = 6'd24,
        D_SNP_RD      = 6'd25,
        D_SNP_WR      = 6'd26,
        D_SPEC_RD_TAG = 6'd27,
        D_SPEC_LATCH  = 6'd28,
        D_SPEC_SWEEP  = 6'd29,
        D_SPEC_EV_RD  = 6'd30,
        D_SPEC_EV_WR  = 6'd31,
        D_SPEC_ISS    = 6'd32,
        D_SPEC_INTA   = 6'd33,
        D_L1I_RD_TAG  = 6'd34,
        D_L1I_TAG     = 6'd35
    } l1d_state_e;

    (* syn_encoding = "one-hot" *) l1d_state_e st_q;

    logic         rst_sweep_q;
    logic [31:0]  cur_pa_q;
    logic         cur_we_q;
    logic [31:0]  cur_wdata_q;
    logic [31:0]  ptw_rdata_q;
    logic [1:0]   cur_way_q;
    logic [10:0]  cur_meta_q;
    logic [1:0]   beat_q;
    logic [19:0]         evict_tag_q;
    logic [SET_BITS-1:0] evict_set_q;
    logic         fill_ken_n_q;
    logic         fill_aborted_q;
    logic         uc_rdy_q;
    logic [63:0]  uc_rdata_q;
    logic [31:0]  uc_pa_q;
    logic         uc_hold_io_q;
    logic         uc_is_io_q;
    logic [7:0]   uc_be_q;
    logic         uc_lock_q;
    logic         l1i_wb_q;
    logic         sb_pop;

    // Snoop registers.
    logic [31:5]  snp_addr_q;
    logic         snp_inv_q;
    logic         snp_done_q;
    logic         snp_hit_dirty_q;
    logic         snp_wb_done_q;

    // WBINVD / special sweep registers.
    host_special_e       spec_cyc_q;
    logic [SET_BITS-1:0] wb_set_q;
    logic [1:0]   wb_way_q;
    logic         spec_done_q;
    logic [7:0]   inta_vec_q;

    assign spec_req_done = spec_done_q;
    assign spec_inta_vec = inta_vec_q;

    function automatic logic [2:0] plru_upd(input logic [2:0] p, input logic [1:0] w);
        logic [2:0] n;
        n = p;
        case (w)
            2'd0: begin n[0] = 1'b1; n[1] = 1'b1; end
            2'd1: begin n[0] = 1'b1; n[1] = 1'b0; end
            2'd2: begin n[0] = 1'b0; n[2] = 1'b1; end
            default: begin n[0] = 1'b0; n[2] = 1'b0; end
        endcase
        return n;
    endfunction

    function automatic logic [19:0] sel_tag20(
        input logic [1:0]  w,
        input logic [19:0] t0, input logic [19:0] t1,
        input logic [19:0] t2, input logic [19:0] t3
    );
        case (w)
            2'd0: return t0;
            2'd1: return t1;
            2'd2: return t2;
            default: return t3;
        endcase
    endfunction

    function automatic logic [1:0] pick_victim(input logic [3:0] v, input logic [2:0] p);
        if (!v[0])      return 2'd0;
        else if (!v[1]) return 2'd1;
        else if (!v[2]) return 2'd2;
        else if (!v[3]) return 2'd3;
        else if (!p[0]) return p[1] ? 2'd1 : 2'd0;
        else            return p[2] ? 2'd3 : 2'd2;
    endfunction

    // Tag compare used only to latch cur_way_q/cur_meta_q in D_SB_TAG, D_PTW_TAG, D_L1I_TAG, D_SNP_TAG.
    logic [19:0] tb_cmp_tag_q;
    logic [3:0]  tb_hit_vec;
    logic [1:0]  tb_hit_way;
    always_comb begin
        tb_hit_vec[0] = meta_q[0] && (t0_q == tb_cmp_tag_q);
        tb_hit_vec[1] = meta_q[1] && (t1_q == tb_cmp_tag_q);
        tb_hit_vec[2] = meta_q[2] && (t2_q == tb_cmp_tag_q);
        tb_hit_vec[3] = meta_q[3] && (t3_q == tb_cmp_tag_q);

        if (tb_hit_vec[0])      tb_hit_way = 2'd0;
        else if (tb_hit_vec[1]) tb_hit_way = 2'd1;
        else if (tb_hit_vec[2]) tb_hit_way = 2'd2;
        else                    tb_hit_way = 2'd3;
    end

    logic [D_ABITS-1:0]  d_addr;
    logic [3:0]          d_we;
    logic [7:0]          d_be;
    logic [63:0]         d_wdata;
    logic [SET_BITS-1:0] t_addr;
    logic [3:0]  t_we;
    logic [19:0] t_wdata;
    logic        m_we;
    logic [10:0] m_wdata;

    wire [3:0] cur_way_mask = 4'b0001 << cur_way_q;
    wire [3:0] cur_mv       = cur_meta_q[3:0];
    wire [3:0] cur_md       = cur_meta_q[7:4];

    logic [63:0] cur_way_rdata;
    always_comb begin
        case (cur_way_q)
            2'd0: cur_way_rdata = rd_w0_q;
            2'd1: cur_way_rdata = rd_w1_q;
            2'd2: cur_way_rdata = rd_w2_q;
            default: cur_way_rdata = rd_w3_q;
        endcase
    end

    always_ff @(posedge clk_cpu) begin
        if (lfb_we) lfb_ram[lfb_waddr] <= lfb_wdata;
        lfb_rdata_q <= lfb_ram[lfb_raddr];
    end

    always_comb begin
        lfb_we    = 1'b0;
        lfb_waddr = beat_q;
        lfb_wdata = cur_way_rdata;
        lfb_raddr = 2'd0;

        case (st_q)
            D_EVICT_RD, D_SNP_RD, D_SPEC_EV_RD: begin
                lfb_we    = 1'b1;
                lfb_waddr = beat_q;
                lfb_wdata = cur_way_rdata;
                lfb_raddr = 2'd0;
            end
            D_EVICT_WR, D_SNP_WR, D_SPEC_EV_WR: begin
                lfb_raddr = host_rsp.ready ? (beat_q + 2'd1) : beat_q;
            end
            D_FILL_WT: begin
                lfb_raddr = cur_pa_q[4:3];
                if (host_rsp.rvalid) begin
                    lfb_we    = 1'b1;
                    lfb_waddr = cur_pa_q[4:3] ^ beat_q;
                    lfb_wdata = host_rsp.rdata;
                end
            end
            D_FILL_WR: begin
                lfb_raddr = cur_pa_q[4:3] ^ (beat_q + 2'd1);
            end
            default: ;
        endcase
    end

    always_comb begin
        d_addr   = a1_vaddr[3 +: D_ABITS];
        d_we     = 4'b0000;
        d_be     = 8'h00;
        d_wdata  = 64'd0;
        t_addr   = a1_vaddr[5 +: SET_BITS];
        t_we     = 4'b0000;
        t_wdata  = cur_pa_q[31:12];
        m_we     = 1'b0;
        m_wdata  = 11'd0;

        case (st_q)
            D_RST_SWEEP: begin
                t_addr  = wb_set_q;
                m_we    = 1'b1;
                m_wdata = 11'd0;
            end
            D_IDLE: begin
                if (m1_val_q && (m1_hold || (!(DOS_ULTIMATE && uc_rdy_q) && (m1_recheck_q || m1_color_mism_c) && m1_tlb_ok))) begin
                    d_addr = {m1_phys_set_c, m1_qw_q};
                    t_addr = m1_phys_set_c;
                end
            end
            D_EVICT_PRE: begin
                d_addr = {evict_set_q, 2'd0};
            end
            D_EVICT_RD, D_SNP_RD, D_SPEC_EV_RD: begin
                d_addr = {evict_set_q, beat_q + 2'd1};
            end
            D_EVICT_WR: begin
                if (host_rsp.ready && beat_q == 2'd3) begin
                    t_addr  = evict_set_q;
                    m_we    = 1'b1;
                    m_wdata = {cur_meta_q[10:8],
                               cur_meta_q[7:4] & ~cur_way_mask,
                               cur_meta_q[3:0] & ~cur_way_mask};
                end
            end
            D_FILL_WR: begin
                d_addr  = {cur_pa_q[5 +: SET_BITS], cur_pa_q[4:3] ^ beat_q};
                d_we    = cur_way_mask;
                d_be    = 8'hFF;
                d_wdata = lfb_rdata_q;
                if (beat_q == 2'd3) begin
                    t_addr  = cur_pa_q[5 +: SET_BITS];
                    t_we    = cur_way_mask;
                    m_we    = 1'b1;
                    m_wdata = {plru_upd(cur_meta_q[10:8], cur_way_q),
                               cur_meta_q[7:4] & ~cur_way_mask,
                               cur_meta_q[3:0] |  cur_way_mask};
                end
            end
            D_SB_RD_TAG: begin
                t_addr = sb_head_e.paddr[5 +: SET_BITS];
            end
            D_SB_WR_HIT: begin
                d_addr  = sb_head_e.paddr[3 +: D_ABITS];
                d_we    = cur_way_mask;
                d_be    = sb_head_e.be;
                d_wdata = sb_head_e.data;
                t_addr  = sb_head_e.paddr[5 +: SET_BITS];
                m_we    = 1'b1;
                m_wdata = {plru_upd(cur_meta_q[10:8], cur_way_q),
                           cur_meta_q[7:4] | cur_way_mask,
                           cur_meta_q[3:0]};
            end
            D_PTW_RD_TAG, D_PTW_TAG: begin
                t_addr = cur_pa_q[5 +: SET_BITS];
                d_addr = cur_pa_q[3 +: D_ABITS];
            end
            D_L1I_RD_TAG: begin
                t_addr = l1i_req_paddr[5 +: SET_BITS];
            end
            D_L1I_TAG: begin
                t_addr = cur_pa_q[5 +: SET_BITS];
                d_addr = {cur_pa_q[5 +: SET_BITS], 2'd0};
            end
            D_PTW_HIT: begin
                t_addr = cur_pa_q[5 +: SET_BITS];
                d_addr = cur_pa_q[3 +: D_ABITS];
                if (cur_we_q) begin
                    d_we    = cur_way_mask;
                    d_be    = cur_pa_q[2] ? 8'hF0 : 8'h0F;
                    d_wdata = cur_pa_q[2] ? {cur_wdata_q, 32'd0} : {32'd0, cur_wdata_q};
                    m_we    = 1'b1;
                    m_wdata = {cur_meta_q[10:8], cur_meta_q[7:4] | cur_way_mask, cur_meta_q[3:0]};
                end
            end
            D_SNP_RD_TAG: begin
                t_addr = snp_addr_q[5 +: SET_BITS];
            end
            D_SNP_TAG: begin
                t_addr = snp_addr_q[5 +: SET_BITS];
                d_addr = {snp_addr_q[5 +: SET_BITS], 2'd0};
            end
            D_SNP_INV: begin
                t_addr  = snp_addr_q[5 +: SET_BITS];
                m_we    = 1'b1;
                m_wdata = {cur_meta_q[10:8], cur_meta_q[7:4], cur_meta_q[3:0] & ~cur_way_mask};
            end
            D_SNP_WR: begin
                if (host_rsp.ready && beat_q == 2'd3) begin
                    t_addr  = evict_set_q;
                    m_we    = 1'b1;
                    m_wdata = {cur_meta_q[10:8],
                               cur_meta_q[7:4] & ~cur_way_mask,
                               snp_inv_q ? (cur_meta_q[3:0] & ~cur_way_mask) : cur_meta_q[3:0]};
                end
            end
            D_SPEC_RD_TAG: begin
                t_addr = wb_set_q;
            end
            D_SPEC_LATCH: begin
                t_addr = wb_set_q;
                d_addr = {wb_set_q, 2'd0};
            end
            D_SPEC_SWEEP: begin
                t_addr = wb_set_q;
                d_addr = {wb_set_q, 2'd0};
                if (!(cur_mv[wb_way_q] && cur_md[wb_way_q]) && (wb_way_q == 2'd3)) begin
                    m_we    = 1'b1;
                    m_wdata = 11'd0;
                end
            end
            D_SPEC_EV_WR: begin
                if (host_rsp.ready && beat_q == 2'd3) begin
                    t_addr  = evict_set_q;
                    m_we    = 1'b1;
                    m_wdata = {cur_meta_q[10:8],
                               cur_meta_q[7:4] & ~cur_way_mask,
                               cur_meta_q[3:0] & ~cur_way_mask};
                end
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk_cpu) begin
        if (d_we[0]) begin
            if (d_be[0]) w0_l0[d_addr][0] <= d_wdata[7:0];
            if (d_be[1]) w0_l0[d_addr][1] <= d_wdata[15:8];
            if (d_be[2]) w0_l1[d_addr][0] <= d_wdata[23:16];
            if (d_be[3]) w0_l1[d_addr][1] <= d_wdata[31:24];
            if (d_be[4]) w0_l2[d_addr][0] <= d_wdata[39:32];
            if (d_be[5]) w0_l2[d_addr][1] <= d_wdata[47:40];
            if (d_be[6]) w0_l3[d_addr][0] <= d_wdata[55:48];
            if (d_be[7]) w0_l3[d_addr][1] <= d_wdata[63:56];
        end
        if (d_we[1]) begin
            if (d_be[0]) w1_l0[d_addr][0] <= d_wdata[7:0];
            if (d_be[1]) w1_l0[d_addr][1] <= d_wdata[15:8];
            if (d_be[2]) w1_l1[d_addr][0] <= d_wdata[23:16];
            if (d_be[3]) w1_l1[d_addr][1] <= d_wdata[31:24];
            if (d_be[4]) w1_l2[d_addr][0] <= d_wdata[39:32];
            if (d_be[5]) w1_l2[d_addr][1] <= d_wdata[47:40];
            if (d_be[6]) w1_l3[d_addr][0] <= d_wdata[55:48];
            if (d_be[7]) w1_l3[d_addr][1] <= d_wdata[63:56];
        end
        if (d_we[2]) begin
            if (d_be[0]) w2_l0[d_addr][0] <= d_wdata[7:0];
            if (d_be[1]) w2_l0[d_addr][1] <= d_wdata[15:8];
            if (d_be[2]) w2_l1[d_addr][0] <= d_wdata[23:16];
            if (d_be[3]) w2_l1[d_addr][1] <= d_wdata[31:24];
            if (d_be[4]) w2_l2[d_addr][0] <= d_wdata[39:32];
            if (d_be[5]) w2_l2[d_addr][1] <= d_wdata[47:40];
            if (d_be[6]) w2_l3[d_addr][0] <= d_wdata[55:48];
            if (d_be[7]) w2_l3[d_addr][1] <= d_wdata[63:56];
        end
        if (d_we[3]) begin
            if (d_be[0]) w3_l0[d_addr][0] <= d_wdata[7:0];
            if (d_be[1]) w3_l0[d_addr][1] <= d_wdata[15:8];
            if (d_be[2]) w3_l1[d_addr][0] <= d_wdata[23:16];
            if (d_be[3]) w3_l1[d_addr][1] <= d_wdata[31:24];
            if (d_be[4]) w3_l2[d_addr][0] <= d_wdata[39:32];
            if (d_be[5]) w3_l2[d_addr][1] <= d_wdata[47:40];
            if (d_be[6]) w3_l3[d_addr][0] <= d_wdata[55:48];
            if (d_be[7]) w3_l3[d_addr][1] <= d_wdata[63:56];
        end
        rd_w0_q <= {w0_l3[d_addr], w0_l2[d_addr], w0_l1[d_addr], w0_l0[d_addr]};
        rd_w1_q <= {w1_l3[d_addr], w1_l2[d_addr], w1_l1[d_addr], w1_l0[d_addr]};
        rd_w2_q <= {w2_l3[d_addr], w2_l2[d_addr], w2_l1[d_addr], w2_l0[d_addr]};
        rd_w3_q <= {w3_l3[d_addr], w3_l2[d_addr], w3_l1[d_addr], w3_l0[d_addr]};
    end

    always_ff @(posedge clk_cpu) begin
        if (t_we[0]) tag_w0[t_addr] <= t_wdata;
        if (t_we[1]) tag_w1[t_addr] <= t_wdata;
        if (t_we[2]) tag_w2[t_addr] <= t_wdata;
        if (t_we[3]) tag_w3[t_addr] <= t_wdata;
        t0_q <= tag_w0[t_addr];
        t1_q <= tag_w1[t_addr];
        t2_q <= tag_w2[t_addr];
        t3_q <= tag_w3[t_addr];

        if (m_we) meta_ram[t_addr] <= m_wdata;
        meta_q <= meta_ram[t_addr];
    end

    // Physical tag compare + parallel 6-LUT Store Buffer byte-granular CAM bypass.
    logic [3:0]              m1_hit_vec;
    (* keep = 1 *) logic     m1_cache_qual;
    (* keep = 1 *) logic     m1_uc_hit;
    logic                    host_bwr_act_q;
    logic [63:0]             m1_merged_data;
    (* keep *) logic [1:0]   sb_pa_eq;

    always_comb begin
        logic        is_uc_rdy, use_01;
        logic [63:0] w01_data, w23_data;

        m1_hit_vec[0] = meta_q[0] && (t0_q == m1_paddr[31:12]);
        m1_hit_vec[1] = meta_q[1] && (t1_q == m1_paddr[31:12]);
        m1_hit_vec[2] = meta_q[2] && (t2_q == m1_paddr[31:12]);
        m1_hit_vec[3] = meta_q[3] && (t3_q == m1_paddr[31:12]);

        is_uc_rdy     = uc_rdy_q;
        m1_cache_qual = m1_val_q && m1_tlb_ok && !m1_recheck_q && !m1_color_mism_c && !m1_io_q && !m1_pcd &&
                        !(m1_paddr[31:17] == 15'h0005) && (st_q == D_IDLE);
        m1_uc_hit     = m1_val_q && m1_tlb_ok && is_uc_rdy &&
                        !fill_aborted_q &&
                        (m1_paddr == (DOS_ULTIMATE ? uc_pa_q : cur_pa_q)) &&
                        (m1_io_q == (DOS_ULTIMATE ? uc_hold_io_q : uc_is_io_q));

        w01_data = m1_hit_vec[0] ? rd_w0_q : rd_w1_q;
        w23_data = m1_hit_vec[2] ? rd_w2_q : rd_w3_q;
        use_01   = m1_hit_vec[0] || m1_hit_vec[1];

        for (int k = 0; k < 2; k = k + 1) begin
            logic g0, g1, g2, g3, g4, g5, g6;
            g0 = (sb_q[k].paddr[14:12] == m1_paddr[14:12]);
            g1 = (sb_q[k].paddr[17:15] == m1_paddr[17:15]);
            g2 = (sb_q[k].paddr[20:18] == m1_paddr[20:18]);
            g3 = (sb_q[k].paddr[23:21] == m1_paddr[23:21]);
            g4 = (sb_q[k].paddr[26:24] == m1_paddr[26:24]);
            g5 = (sb_q[k].paddr[29:27] == m1_paddr[29:27]);
            g6 = (sb_q[k].paddr[31:30] == m1_paddr[31:30]) && sb_idx_eq_q[k] && !m1_io_q;
            sb_pa_eq[k] = (g0 && g1 && g2 && g3) && (g4 && g5 && g6);
        end

        for (int b = 0; b < 8; b = b + 1) begin
            logic       h1, h0, ov_en;
            logic [7:0] ov_byte;
            h1      = sb_pa_eq[1] && sb_mem_be_q[1][b];
            h0      = sb_pa_eq[0] && sb_mem_be_q[0][b];
            ov_en   = h1 || h0 || is_uc_rdy;
            ov_byte = h1 ? sb_q[1].data[b*8 +: 8] :
                      (h0 ? sb_q[0].data[b*8 +: 8] : uc_rdata_q[b*8 +: 8]);
            m1_merged_data[b*8 +: 8] = ov_en ? ov_byte :
                                       (use_01 ? w01_data[b*8 +: 8] : w23_data[b*8 +: 8]);
        end

        m1_hit   = m1_uc_hit || (m1_cache_qual && (|m1_hit_vec));
        m1_rdata = m1_merged_data;
    end

    wire [63:0] ptw_wdata_c   = cur_pa_q[2] ? {cur_wdata_q, 32'd0} : {32'd0, cur_wdata_q};
    wire [63:0] sb_uc_wdata_c = (ALIGN_IO_BUS && sb_head_e.is_io)
                                ? ({32'd0, sb_head_e.data[31:0]} << {sb_head_e.paddr[2:0], 3'b000})
                                : sb_head_e.data;
    wire [7:0]  sb_uc_be_c    = (ALIGN_IO_BUS && sb_head_e.is_io)
                                ? (sb_head_e.be << sb_head_e.paddr[2:0])
                                : sb_head_e.be;

    always_comb begin
        host_req          = host_req_idle();
        host_req.smiact_n = smiact_n;
        host_req.wdata    = host_bwr_act_q ? lfb_rdata_q :
                            ((st_q == D_PTW_ISS) ? ptw_wdata_c : sb_uc_wdata_c);

        ptw_rsp_ready  = 1'b0;
        ptw_rsp_rvalid = 1'b0;
        ptw_rsp_rdata  = 32'd0;

        l1i_req_ready  = 1'b0;
        l1i_rsp_rvalid = 1'b0;
        l1i_rsp_rdata  = host_rsp.rdata;
        l1i_rsp_ken_n  = host_rsp.ken_n;

        snoop_rsp           = SNOOP_RSP_IDLE;
        snoop_rsp.ready     = snp_done_q && snoop_req.valid;
        snoop_rsp.hit_dirty = snp_hit_dirty_q;
        snoop_rsp.wb_done   = snp_wb_done_q;

        l1i_snoop_valid  = 1'b0;
        l1i_snoop_line   = wb_st_paddr[31:5];
        l1i_snoop_is_smc = 1'b0;
        if (wb_st_valid && !sb_full && !wb_st_is_io) begin
            l1i_snoop_valid  = 1'b1;
            l1i_snoop_line   = wb_st_paddr[31:5];
            l1i_snoop_is_smc = 1'b1;
        end else if (snoop_req.valid && snoop_req.inv && !snp_done_q) begin
            l1i_snoop_valid  = 1'b1;
            l1i_snoop_line   = snoop_req.addr;
            l1i_snoop_is_smc = 1'b0;
        end

        // Direct 6-state OR/mux for host_req control/be (avoids deep 36-state decoder into L2 state_q).
        begin
            automatic logic h_fill  = (st_q == D_FILL_ISS);
            automatic logic h_ucrd  = (st_q == D_UC_RD_ISS);
            automatic logic h_sbwr  = (st_q == D_SB_UC_WR);
            automatic logic h_ptw   = (st_q == D_PTW_ISS);
            automatic logic h_l1i   = (st_q == D_L1I_ISS);
            automatic logic h_bwr   = host_bwr_act_q;

            host_req.valid    = h_bwr || h_fill || h_ucrd || h_sbwr || h_ptw || h_l1i;
            host_req.we       = h_bwr || (!h_bwr && (h_sbwr || (h_ptw && cur_we_q)));
            host_req.burst4   = h_bwr || (!h_bwr && (h_fill || h_l1i));
            host_req.is_io    = !h_bwr && ((h_ucrd && uc_is_io_q) || (h_sbwr && sb_head_e.is_io));
            host_req.is_code  = !h_bwr && h_l1i;
            host_req.lock     = !h_bwr && ((h_ucrd && uc_lock_q) || (h_sbwr && sb_head_e.lock));
            host_req.smiact_n = (!h_bwr && h_sbwr) ? sb_head_e.smiact_n : smiact_n;
            host_req.addr     = h_bwr  ? {evict_tag_q, evict_set_q[6:0], beat_q, 3'b000} :
                                h_sbwr ? (sb_head_e.is_io ? sb_head_e.paddr : {sb_head_e.paddr[31:3], 3'b000}) :
                                (h_ucrd && uc_is_io_q) ? cur_pa_q : {cur_pa_q[31:3], 3'b000};
            host_req.be       = (h_bwr || h_fill || h_l1i) ? 8'hFF :
                                h_ucrd ? uc_be_q :
                                h_sbwr ? sb_uc_be_c :
                                (cur_pa_q[2] ? 8'hF0 : 8'h0F);
        end

        if (!host_bwr_act_q) case (st_q)
            D_PTW_HIT: begin
                ptw_rsp_ready  = 1'b1;
                ptw_rsp_rvalid = !cur_we_q;
                ptw_rsp_rdata  = ptw_rdata_q;
            end

            D_PTW_ISS: begin
                ptw_rsp_ready   = host_rsp.ready;
            end

            D_PTW_WT: begin
                if (host_rsp.rvalid) begin
                    ptw_rsp_rvalid = 1'b1;
                    ptw_rsp_rdata  = cur_pa_q[2] ? host_rsp.rdata[63:32] : host_rsp.rdata[31:0];
                end
            end

            D_L1I_ISS: begin
                l1i_req_ready    = host_rsp.ready;
            end

            D_L1I_WT: begin
                l1i_rsp_rvalid = host_rsp.rvalid;
            end

            D_SPEC_ISS: begin
                host_req.valid       = 1'b1;
                host_req.is_special  = 1'b1;
                host_req.special_cyc = spec_cyc_q;
                host_req.we          = (spec_cyc_q != HOST_SPEC_INTA);
            end

            default: ;
        endcase
    end

    always_comb begin
        sb_entry_t e_pop;
        e_pop  = sb_head_e;
        sb_pop = 1'b0;
        if (st_q == D_SB_WR_HIT) begin
            if (!(e_pop.is_io || e_pop.uncached || e_pop.lock || cache_disable || e_pop.is_vga)) begin
                sb_pop = 1'b1;
            end
        end else if (st_q == D_SB_UC_WR) begin
            if (host_rsp.ready) begin
                sb_pop = 1'b1;
            end
        end
    end

    sb_entry_t  sb_next_e  [0:1];
    logic [7:0] sb_next_be [0:1];
    logic [1:0] sb_next_cnt_c;
    logic [1:0] sb_idx_eq_next_c;
    logic       m1_latch_c;

    always_comb begin
        logic       do_push;
        logic       do_merge;
        logic       merge_region_ok;
        logic [1:0] eff_cnt;
        logic       cmp_q0_a1, cmp_q1_a1, cmp_nw_a1;
        logic       cmp_nw_m1;
        logic       cmp_q0, cmp_q1, cmp_nw;
        sb_entry_t  new_e;
        sb_entry_t  merged_e;

        do_push       = wb_st_valid && !sb_full;
        m1_latch_c    = !m1_flush && !m1_hold && !(m1_val_q && m1_tlb_ok && !m1_hit);
        cmp_q0_a1     = sb_q[0].valid && !sb_q[0].is_io && (sb_q[0].paddr[11:3] == a1_vaddr[11:3]);
        cmp_q1_a1     = sb_q[1].valid && !sb_q[1].is_io && (sb_q[1].paddr[11:3] == a1_vaddr[11:3]);
        cmp_nw_a1     = !wb_st_is_io && (wb_st_paddr[11:3] == a1_vaddr[11:3]);
        cmp_nw_m1     = !wb_st_is_io && (wb_st_paddr[11:3] == {m1_set_q[6:0], m1_qw_q});
        cmp_q0        = m1_latch_c ? cmp_q0_a1 : sb_idx_eq_q[0];
        cmp_q1        = m1_latch_c ? cmp_q1_a1 : sb_idx_eq_q[1];
        cmp_nw        = m1_latch_c ? cmp_nw_a1 : cmp_nw_m1;

        new_e.valid      = 1'b1;
        new_e.paddr      = wb_st_paddr;
        new_e.data       = wb_st_wdata;
        new_e.be         = wb_st_be;
        new_e.uncached   = wb_st_uncached;
        new_e.is_io      = wb_st_is_io;
        new_e.lock       = wb_st_lock;
        new_e.smiact_n   = smiact_n;
        new_e.is_vga     = (wb_st_paddr[31:17] == 15'h0005);
        new_e.bypass_tag = wb_st_is_io || new_e.is_vga ||
                           ((wb_st_paddr[31:28] != 4'h0) &&
                            (wb_st_paddr[31:17] != 15'h7F6D) &&
                            (wb_st_paddr[31:16] != 16'hFFFF));

        merge_region_ok  = (!wb_st_uncached && !new_e.is_vga) ||
                           (((wb_st_be & sb_q[0].be) == 8'h00) &&
                            ((wb_st_paddr[31:16] == 16'h000A) ||
                             ((wb_st_paddr[31:28] >= 4'hC) && (wb_st_paddr[31:28] != 4'hF) &&
                              (wb_st_paddr[21:8] != 14'h3FFF))));
        do_merge         = DOS_ULTIMATE && do_push && (sb_cnt_q == 2'd1) && !sb_pop &&
                           (st_q != D_SB_WR_HIT) && (st_q != D_SB_UC_WR) &&
                           !wb_st_is_io && !sb_q[0].is_io && !wb_st_lock && !sb_q[0].lock &&
                           (wb_st_uncached == sb_q[0].uncached) && (smiact_n == sb_q[0].smiact_n) &&
                           (sb_q[0].paddr[31:3] == wb_st_paddr[31:3]) && merge_region_ok;

        merged_e         = sb_q[0];
        merged_e.be      = sb_q[0].be | wb_st_be;
        for (int b = 0; b < 8; b = b + 1) begin
            merged_e.data[b*8 +: 8] = wb_st_be[b] ? wb_st_wdata[b*8 +: 8] : sb_q[0].data[b*8 +: 8];
        end

        eff_cnt       = sb_pop ? (sb_cnt_q - 2'd1) : sb_cnt_q;
        sb_next_cnt_c = do_merge ? 2'd1 : (eff_cnt + (do_push ? 2'd1 : 2'd0));

        if (do_merge) begin
            sb_next_e[0]        = merged_e;
            sb_next_be[0]       = (sb_q[0].is_io || sb_q[0].is_vga) ? 8'h00 : (sb_mem_be_q[0] | wb_st_be);
            sb_idx_eq_next_c[0] = cmp_q0;
            sb_next_e[1]        = sb_q[1];
            sb_next_be[1]       = sb_mem_be_q[1];
            sb_idx_eq_next_c[1] = cmp_q1;
        end else begin
            for (int i = 0; i < 2; i = i + 1) begin
                if (do_push && (eff_cnt == i[1:0])) begin
                    sb_next_e[i]        = new_e;
                    sb_next_be[i]       = (wb_st_is_io || new_e.is_vga) ? 8'h00 : wb_st_be;
                    sb_idx_eq_next_c[i] = cmp_nw;
                end else if (sb_pop) begin
                    if (i == 0) begin
                        sb_next_e[0]        = sb_q[1];
                        sb_next_be[0]       = sb_mem_be_q[1];
                        sb_idx_eq_next_c[0] = cmp_q1;
                    end else begin
                        sb_next_e[1]        = sb_q[1];
                        sb_next_e[1].valid  = 1'b0;
                        sb_next_be[1]       = 8'h00;
                        sb_idx_eq_next_c[1] = 1'b0;
                    end
                end else begin
                    sb_next_e[i]        = sb_q[i];
                    sb_next_be[i]       = sb_mem_be_q[i];
                    sb_idx_eq_next_c[i] = (i == 0) ? cmp_q0 : cmp_q1;
                end
            end
        end
    end

    // Pre-factored D_IDLE priority predicates so late m1_hold/m1_flush enter at the final LUT level.
    wire idle_p1_snp_c    = snoop_req.valid && !snp_done_q;
    wire idle_p2_spec_c   = spec_req_valid && !spec_done_q && sb_empty;
    wire idle_p3_ptw_c    = ptw_req_valid && sb_empty;
    wire idle_p4_rechk_c  = !(DOS_ULTIMATE && uc_rdy_q) && m1_val_q && m1_tlb_ok && (m1_recheck_q || m1_color_mism_c);
    (* keep = 1 *) wire idle_hi_block_c  = idle_p1_snp_c || idle_p2_spec_c || idle_p3_ptw_c || idle_p4_rechk_c;
    (* keep = 1 *) wire idle_sb_early_c  = sb_full || l1i_req_valid || !(m1_val_q && m1_tlb_ok && m1_hit);
    (* keep = 1 *) wire idle_m1_miss_c   = sb_empty && m1_val_q && m1_tlb_ok && !m1_hit;
    (* keep = 1 *) wire idle_m1_uc_c     = m1_io_q || m1_lock_q || m1_pcd || cache_disable ||
                                           (m1_paddr[31:17] == 15'h0005);

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            st_q            <= D_RST_SWEEP;
            rst_sweep_q     <= 1'b1;
            sb_cnt_q        <= 2'd0;
            sb_idx_eq_q     <= 2'd0;
            m1_val_q        <= 1'b0;
            m1_recheck_q    <= 1'b0;
            m1_set_q        <= '0;
            m1_qw_q         <= 2'd0;
            m1_io_q         <= 1'b0;
            m1_lock_q       <= 1'b0;
            cur_pa_q        <= 32'd0;
            cur_we_q        <= 1'b0;
            cur_wdata_q     <= 32'd0;
            ptw_rdata_q     <= 32'd0;
            cur_way_q       <= 2'd0;
            cur_meta_q      <= 11'd0;
            beat_q          <= 2'd0;
            evict_tag_q     <= 20'd0;
            tb_cmp_tag_q    <= 20'd0;
            host_bwr_act_q  <= 1'b0;
            evict_set_q     <= '0;
            fill_ken_n_q    <= 1'b1;
            fill_aborted_q  <= 1'b0;
            uc_rdy_q        <= 1'b0;
            uc_rdata_q      <= 64'd0;
            uc_pa_q         <= 32'd0;
            uc_hold_io_q    <= 1'b0;
            uc_is_io_q      <= 1'b0;
            uc_be_q         <= 8'h00;
            uc_lock_q       <= 1'b0;
            l1i_wb_q        <= 1'b0;
            snp_addr_q      <= 27'd0;
            snp_inv_q       <= 1'b0;
            snp_done_q      <= 1'b0;
            snp_hit_dirty_q <= 1'b0;
            snp_wb_done_q   <= 1'b0;
            spec_cyc_q      <= HOST_SPEC_NONE;
            wb_set_q        <= '0;
            wb_way_q        <= 2'd0;
            spec_done_q     <= 1'b0;
            inta_vec_q      <= 8'd0;
            for (int i = 0; i < 2; i = i + 1) begin
                sb_q[i]        <= '0;
                sb_mem_be_q[i] <= 8'h00;
            end
        end else begin
            spec_done_q <= 1'b0;

            if (!snoop_req.valid) begin
                snp_done_q      <= 1'b0;
                snp_hit_dirty_q <= 1'b0;
                snp_wb_done_q   <= 1'b0;
            end

            if (DOS_ULTIMATE && sb_pop && uc_rdy_q && !uc_hold_io_q && (sb_q[0].paddr[31:3] == uc_pa_q[31:3])) begin
                for (int b = 0; b < 8; b = b + 1) begin
                    if (sb_mem_be_q[0][b]) uc_rdata_q[b*8 +: 8] <= sb_q[0].data[b*8 +: 8];
                end
            end

            if (m1_flush) begin
                m1_val_q     <= 1'b0;
                m1_recheck_q <= 1'b0;
                uc_rdy_q     <= 1'b0;
                if (st_q != D_IDLE) fill_aborted_q <= 1'b1;
            end else if (!m1_hold && !(m1_val_q && m1_tlb_ok && !m1_hit)) begin
                if (DOS_ULTIMATE || (uc_rdy_q && m1_uc_hit)) uc_rdy_q <= 1'b0;
                m1_val_q     <= a1_rd_valid;
                m1_recheck_q <= a1_rd_valid && (st_q != D_IDLE);
                m1_set_q     <= a1_vaddr[5 +: SET_BITS];
                m1_qw_q      <= a1_vaddr[4:3];
                m1_io_q      <= a1_is_io;
                m1_lock_q    <= a1_lock;
            end else begin
                if (DOS_ULTIMATE && uc_rdy_q && (!m1_val_q || !m1_tlb_ok || !m1_uc_hit)) begin
                    uc_rdy_q <= 1'b0;
                end
                if (st_q != D_IDLE && !uc_rdy_q) begin
                    m1_recheck_q <= 1'b1;
                end else if (st_q == D_IDLE && !(DOS_ULTIMATE && uc_rdy_q) && (m1_recheck_q || m1_color_mism_c) && m1_tlb_ok) begin
                    m1_recheck_q <= 1'b0;
                    if (L1D_SIZE_KB == 32) m1_set_q[SET_BITS-1] <= m1_paddr[12];
                end
            end

            case (st_q)
                D_RST_SWEEP: begin
                    if (wb_set_q == SET_BITS'(SETS - 1)) begin
                        wb_set_q    <= '0;
                        rst_sweep_q <= 1'b0;
                        st_q        <= rst_sweep_q ? D_IDLE : D_SPEC_ISS;
                    end else begin
                        wb_set_q <= wb_set_q + SET_BITS'(1);
                    end
                end

                D_IDLE: begin
                    beat_q      <= 2'd0;
                    if (!DOS_ULTIMATE) uc_rdy_q <= 1'b0;
                    cur_pa_q    <= (ptw_req_valid && sb_empty) ? ptw_req_paddr : m1_paddr;
                    cur_we_q    <= ptw_req_we;
                    cur_wdata_q <= ptw_req_wdata;
                    cur_meta_q  <= meta_q;
                    uc_is_io_q  <= m1_io_q;
                    uc_be_q     <= (ALIGN_IO_BUS && m1_io_q) ? (m1_be << m1_paddr[2:0]) : m1_be;
                    uc_lock_q   <= m1_lock_q;
                    evict_tag_q <= sel_tag20(pick_victim(meta_q[3:0], meta_q[10:8]), t0_q, t1_q, t2_q, t3_q);
                    if (idle_hi_block_c) begin
                        if (idle_p1_snp_c) begin
                            if (DOS_ULTIMATE && snoop_req.inv && !uc_hold_io_q && (snoop_req.addr == uc_pa_q[31:5])) begin
                                uc_rdy_q <= 1'b0;
                            end
                            snp_addr_q <= snoop_req.addr;
                            snp_inv_q  <= snoop_req.inv;
                            st_q       <= D_SNP_RD_TAG;
                        end else if (idle_p2_spec_c) begin
                            spec_cyc_q <= spec_req_cyc;
                            if (spec_req_cyc == HOST_SPEC_FLUSH) begin
                                wb_set_q    <= '0;
                                rst_sweep_q <= 1'b0;
                                st_q        <= D_RST_SWEEP;
                            end else if (spec_req_cyc == HOST_SPEC_WB) begin
                                wb_set_q <= '0;
                                wb_way_q <= 2'd0;
                                st_q     <= D_SPEC_RD_TAG;
                            end else begin
                                st_q <= D_SPEC_ISS;
                            end
                        end else if (idle_p3_ptw_c) begin
                            if (DOS_ULTIMATE && ptw_req_we && !uc_hold_io_q && (ptw_req_paddr[31:3] == uc_pa_q[31:3])) begin
                                uc_rdy_q <= 1'b0;
                            end
                            st_q <= D_PTW_RD_TAG;
                        end else begin
                            st_q <= D_IDLE;
                        end
                    end else if (!sb_empty && (idle_sb_early_c || m1_hold)) begin
                        st_q <= sb_head_e.bypass_tag ? D_SB_UC_WR : D_SB_RD_TAG;
                    end else if (idle_m1_miss_c && !m1_hold && !m1_flush) begin
                        fill_aborted_q <= 1'b0;
                        if (DOS_ULTIMATE) begin
                            uc_rdy_q     <= 1'b0;
                            uc_pa_q      <= m1_paddr;
                            uc_hold_io_q <= m1_io_q;
                        end
                        if (idle_m1_uc_c) begin
                            st_q <= D_UC_RD_ISS;
                        end else begin
                            logic [1:0] vw;
                            vw          = pick_victim(meta_q[3:0], meta_q[10:8]);
                            cur_way_q   <= vw;
                            evict_set_q <= m1_set_q;
                            l1i_wb_q    <= 1'b0;
                            if (meta_v[vw] && meta_d[vw]) st_q <= D_EVICT_PRE;
                            else                          st_q <= D_FILL_ISS;
                        end
                    end else if (sb_empty && l1i_req_valid) begin
                        st_q <= D_L1I_RD_TAG;
                    end
                end

                D_EVICT_PRE: begin
                    beat_q <= 2'd0;
                    st_q   <= D_EVICT_RD;
                end

                D_EVICT_RD: begin
                    if (beat_q == 2'd3) begin
                        beat_q         <= 2'd0;
                        host_bwr_act_q <= 1'b1;
                        st_q           <= D_EVICT_WR;
                    end else begin
                        beat_q <= beat_q + 2'd1;
                    end
                end

                D_EVICT_WR: begin
                    if (host_rsp.ready) begin
                        if (beat_q == 2'd3) begin
                            beat_q         <= 2'd0;
                            host_bwr_act_q <= 1'b0;
                            cur_meta_q <= {cur_meta_q[10:8],
                                           cur_meta_q[7:4] & ~cur_way_mask,
                                           cur_meta_q[3:0] & ~cur_way_mask};
                            l1i_wb_q   <= 1'b0;
                            st_q       <= l1i_wb_q ? D_L1I_ISS : D_FILL_ISS;
                        end else begin
                            beat_q <= beat_q + 2'd1;
                        end
                    end
                end

                D_FILL_ISS: begin
                    if (host_rsp.ready) begin
                        beat_q <= 2'd0;
                        st_q   <= D_FILL_WT;
                    end
                end

                D_FILL_WT: begin
                    if (host_rsp.rvalid) begin
                        if (beat_q == 2'd0) begin
                            fill_ken_n_q <= host_rsp.ken_n;
                            uc_rdata_q   <= host_rsp.rdata;
                            if (!fill_aborted_q && !m1_flush) uc_rdy_q <= 1'b1;
                        end
                        if (beat_q == 2'd3) begin
                            beat_q <= 2'd0;
                            if (fill_ken_n_q) begin
                                st_q <= (DOS_ULTIMATE || fill_aborted_q || m1_flush || !uc_rdy_q ||
                                         (uc_rdy_q && !m1_hold && m1_uc_hit)) ? D_IDLE : D_UC_RDY;
                            end else begin
                                st_q <= D_FILL_WR;
                            end
                        end else begin
                            beat_q <= beat_q + 2'd1;
                        end
                    end
                end

                D_FILL_WR: begin
                    if (beat_q == 2'd3) begin
                        beat_q <= 2'd0;
                        st_q   <= (DOS_ULTIMATE || fill_aborted_q || m1_flush || !uc_rdy_q ||
                                   (uc_rdy_q && !m1_hold && m1_uc_hit)) ? D_IDLE : D_UC_RDY;
                    end else begin
                        beat_q <= beat_q + 2'd1;
                    end
                end

                D_UC_RD_ISS: begin
                    if (host_rsp.ready) begin
                        if (host_rsp.rvalid) begin
                            uc_rdata_q <= host_rsp.rdata;
                            if (!fill_aborted_q && !m1_flush) begin
                                uc_rdy_q <= 1'b1;
                                st_q     <= DOS_ULTIMATE ? D_IDLE : D_UC_RDY;
                            end else begin
                                st_q <= D_IDLE;
                            end
                        end else begin
                            st_q <= D_UC_RD_WT;
                        end
                    end
                end

                D_UC_RD_WT: begin
                    if (host_rsp.rvalid) begin
                        uc_rdata_q <= host_rsp.rdata;
                        if (!fill_aborted_q && !m1_flush) begin
                            uc_rdy_q <= 1'b1;
                            st_q     <= DOS_ULTIMATE ? D_IDLE : D_UC_RDY;
                        end else begin
                            st_q <= D_IDLE;
                        end
                    end
                end

                D_UC_RDY: begin
                    if (!m1_hold || m1_flush || fill_aborted_q || !m1_val_q) begin
                        uc_rdy_q <= 1'b0;
                        st_q     <= D_IDLE;
                    end
                end

                D_SB_RD_TAG: begin
                    tb_cmp_tag_q <= sb_head_e.paddr[31:12];
                    st_q         <= D_SB_TAG;
                end

                D_SB_TAG: begin
                    if (!sb_head_e.is_io && (|tb_hit_vec)) begin
                        cur_way_q  <= tb_hit_way;
                        cur_meta_q <= meta_q;
                        st_q       <= D_SB_WR_HIT;
                    end else begin
                        st_q <= D_SB_UC_WR;
                    end
                end

                D_SB_WR_HIT: begin
                    sb_entry_t e;
                    logic      can_chain, sb1_cache_ok;
                    e            = sb_head_e;
                    can_chain    = (sb_cnt_q == 2'd2) && !(snoop_req.valid && !snp_done_q) &&
                                   !spec_req_valid && !ptw_req_valid && !a1_rd_valid && !m1_val_q && !l1i_req_valid;
                    sb1_cache_ok = !sb_q[1].is_io && !sb_q[1].uncached && !sb_q[1].lock &&
                                   !cache_disable && !sb_q[1].is_vga;
                    if (e.is_io || e.uncached || e.lock || cache_disable || e.is_vga) begin
                        st_q <= D_SB_UC_WR;
                    end else if (can_chain && sb1_cache_ok && (sb_q[1].paddr[31:5] == e.paddr[31:5])) begin
                        cur_meta_q <= {plru_upd(cur_meta_q[10:8], cur_way_q),
                                       cur_meta_q[7:4] | cur_way_mask,
                                       cur_meta_q[3:0]};
                        st_q       <= D_SB_WR_HIT;
                    end else if (can_chain) begin
                        st_q <= sb_q[1].bypass_tag ? D_SB_UC_WR : D_SB_RD_TAG;
                    end else begin
                        st_q <= D_IDLE;
                    end
                end

                D_SB_UC_WR: begin
                    if (host_rsp.ready) begin
                        automatic logic no_hi_req = !(snoop_req.valid && !snp_done_q) &&
                                                    !spec_req_valid && !ptw_req_valid &&
                                                    !a1_rd_valid && !m1_val_q && !l1i_req_valid;
                        automatic logic push_uc_chain = DOS_ULTIMATE && (sb_cnt_q == 2'd1) &&
                                                        wb_st_valid && !wb_st_is_io &&
                                                        ((wb_st_paddr[31:17] == 15'h0005) ||
                                                         ((wb_st_paddr[31:28] >= 4'hC) && (wb_st_paddr[31:28] != 4'hF)));
                        if (no_hi_req && (sb_cnt_q == 2'd2)) begin
                            st_q <= sb_q[1].bypass_tag ? D_SB_UC_WR : D_SB_RD_TAG;
                        end else if (no_hi_req && push_uc_chain) begin
                            st_q <= D_SB_UC_WR;
                        end else begin
                            st_q <= D_IDLE;
                        end
                    end
                end

                D_PTW_RD_TAG: begin
                    tb_cmp_tag_q <= cur_pa_q[31:12];
                    st_q         <= D_PTW_TAG;
                end

                D_PTW_TAG: begin
                    if (|tb_hit_vec) begin
                        logic [63:0] pline;
                        case (tb_hit_way)
                            2'd0: pline = rd_w0_q;
                            2'd1: pline = rd_w1_q;
                            2'd2: pline = rd_w2_q;
                            default: pline = rd_w3_q;
                        endcase
                        cur_way_q   <= tb_hit_way;
                        cur_meta_q  <= meta_q;
                        ptw_rdata_q <= cur_pa_q[2] ? pline[63:32] : pline[31:0];
                        st_q        <= D_PTW_HIT;
                    end else begin
                        st_q <= D_PTW_ISS;
                    end
                end

                D_PTW_HIT: begin
                    st_q <= D_IDLE;
                end

                D_PTW_ISS: begin
                    if (host_rsp.ready) begin
                        if (cur_we_q) st_q <= D_IDLE;
                        else          st_q <= D_PTW_WT;
                    end
                end

                D_PTW_WT: begin
                    if (host_rsp.rvalid) begin
                        st_q <= D_IDLE;
                    end
                end

                D_L1I_RD_TAG: begin
                    cur_pa_q     <= l1i_req_paddr;
                    tb_cmp_tag_q <= l1i_req_paddr[31:12];
                    st_q         <= D_L1I_TAG;
                end

                D_L1I_TAG: begin
                    if ((|tb_hit_vec) && meta_d[tb_hit_way]) begin
                        cur_way_q   <= tb_hit_way;
                        cur_meta_q  <= meta_q;
                        evict_set_q <= cur_pa_q[5 +: SET_BITS];
                        evict_tag_q <= cur_pa_q[31:12];
                        beat_q      <= 2'd0;
                        l1i_wb_q    <= 1'b1;
                        st_q        <= D_EVICT_RD;
                    end else begin
                        st_q <= D_L1I_ISS;
                    end
                end

                D_L1I_ISS: begin
                    if (host_rsp.ready) begin
                        beat_q <= 2'd0;
                        st_q   <= D_L1I_WT;
                    end
                end

                D_L1I_WT: begin
                    if (host_rsp.rvalid) begin
                        if (beat_q == 2'd3) begin
                            beat_q <= 2'd0;
                            st_q   <= D_IDLE;
                        end else begin
                            beat_q <= beat_q + 2'd1;
                        end
                    end
                end

                D_SNP_RD_TAG: begin
                    tb_cmp_tag_q <= snp_addr_q[31:12];
                    st_q         <= D_SNP_TAG;
                end

                D_SNP_TAG: begin
                    if ((|tb_hit_vec) && meta_d[tb_hit_way]) begin
                        cur_way_q   <= tb_hit_way;
                        cur_meta_q  <= meta_q;
                        evict_set_q <= snp_addr_q[5 +: SET_BITS];
                        evict_tag_q <= snp_addr_q[31:12];
                        beat_q      <= 2'd0;
                        st_q        <= D_SNP_RD;
                    end else if ((|tb_hit_vec) && snp_inv_q) begin
                        cur_way_q   <= tb_hit_way;
                        cur_meta_q  <= meta_q;
                        st_q        <= D_SNP_INV;
                    end else begin
                        snp_done_q      <= 1'b1;
                        snp_hit_dirty_q <= 1'b0;
                        snp_wb_done_q   <= 1'b0;
                        st_q            <= D_IDLE;
                    end
                end

                D_SNP_INV: begin
                    snp_done_q      <= 1'b1;
                    snp_hit_dirty_q <= 1'b0;
                    snp_wb_done_q   <= 1'b0;
                    st_q            <= D_IDLE;
                end

                D_SNP_RD: begin
                    if (beat_q == 2'd3) begin
                        beat_q         <= 2'd0;
                        host_bwr_act_q <= 1'b1;
                        st_q           <= D_SNP_WR;
                    end else begin
                        beat_q <= beat_q + 2'd1;
                    end
                end

                D_SNP_WR: begin
                    if (host_rsp.ready) begin
                        if (beat_q == 2'd3) begin
                            beat_q          <= 2'd0;
                            host_bwr_act_q  <= 1'b0;
                            snp_done_q      <= 1'b1;
                            snp_hit_dirty_q <= 1'b1;
                            snp_wb_done_q   <= 1'b1;
                            st_q            <= D_IDLE;
                        end else begin
                            beat_q <= beat_q + 2'd1;
                        end
                    end
                end

                D_SPEC_RD_TAG: begin
                    st_q <= D_SPEC_LATCH;
                end

                D_SPEC_LATCH: begin
                    cur_meta_q <= meta_q;
                    st_q       <= D_SPEC_SWEEP;
                end

                D_SPEC_SWEEP: begin
                    if (cur_mv[wb_way_q] && cur_md[wb_way_q]) begin
                        cur_way_q   <= wb_way_q;
                        evict_set_q <= wb_set_q;
                        evict_tag_q <= sel_tag20(wb_way_q, t0_q, t1_q, t2_q, t3_q);
                        beat_q      <= 2'd0;
                        st_q        <= D_SPEC_EV_RD;
                    end else begin
                        if (wb_way_q == 2'd3) begin
                            wb_way_q <= 2'd0;
                            if (wb_set_q == SET_BITS'(SETS - 1)) begin
                                st_q <= D_SPEC_ISS;
                            end else begin
                                wb_set_q <= wb_set_q + SET_BITS'(1);
                                st_q     <= D_SPEC_RD_TAG;
                            end
                        end else begin
                            wb_way_q <= wb_way_q + 2'd1;
                        end
                    end
                end

                D_SPEC_EV_RD: begin
                    if (beat_q == 2'd3) begin
                        beat_q         <= 2'd0;
                        host_bwr_act_q <= 1'b1;
                        st_q           <= D_SPEC_EV_WR;
                    end else begin
                        beat_q <= beat_q + 2'd1;
                    end
                end

                D_SPEC_EV_WR: begin
                    if (host_rsp.ready) begin
                        if (beat_q == 2'd3) begin
                            beat_q         <= 2'd0;
                            host_bwr_act_q <= 1'b0;
                            st_q   <= D_SPEC_RD_TAG;
                        end else begin
                            beat_q <= beat_q + 2'd1;
                        end
                    end
                end

                D_SPEC_ISS: begin
                    if (host_rsp.ready) begin
                        if (spec_cyc_q == HOST_SPEC_INTA) begin
                            if (host_rsp.rvalid) begin
                                inta_vec_q  <= host_rsp.rdata[7:0];
                                spec_done_q <= 1'b1;
                                st_q        <= D_IDLE;
                            end else begin
                                st_q <= D_SPEC_INTA;
                            end
                        end else begin
                            spec_done_q <= 1'b1;
                            st_q        <= D_IDLE;
                        end
                    end
                end

                D_SPEC_INTA: begin
                    if (host_rsp.rvalid) begin
                        inta_vec_q  <= host_rsp.rdata[7:0];
                        spec_done_q <= 1'b1;
                        st_q        <= D_IDLE;
                    end
                end

                default: st_q <= D_IDLE;
            endcase

            // 2-entry Shift-down Store Buffer FIFO update + pre-compared [11:3] flags.
            sb_cnt_q <= sb_next_cnt_c;
            for (int i = 0; i < 2; i = i + 1) begin
                sb_q[i]        <= sb_next_e[i];
                sb_mem_be_q[i] <= sb_next_be[i];
                sb_idx_eq_q[i] <= sb_idx_eq_next_c[i];
            end
        end
    end

endmodule
