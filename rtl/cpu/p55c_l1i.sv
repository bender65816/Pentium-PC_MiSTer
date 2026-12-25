// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 16 KB 4-way VIPT 128-bit M10K L1 Instruction Cache with F2 ITLB tag match
// and dual-port tag/meta snoop for self-modifying code (SMC) and DMA write invalidation.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module p55c_l1i #(
    parameter int L1I_SIZE_KB  = 16,
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic         clk_cpu,
    input  logic         rst,
    input  logic         inv_all,       // INVD / WBINVD / reset invalidation
    input  logic         cache_disable, // CR0.CD

    // F1 launch / F2 physical tag check & result
    input  logic         f1_valid,
    input  logic         f2_flush,
    input  logic         f2_cancel,     // Asserted on F2 ITLB miss / fault
    input  logic [31:0]  f1_vaddr,
    input  logic [31:0]  f2_paddr,
    input  logic         f2_pcd,
    output logic         f1_busy,
    output logic         f2_hit,
    output logic [127:0] f2_data,       // 16-byte aligned half-line

    // Refill interface from BIU (4 x 64-bit Intel XOR burst beats)
    output logic         fill_req_valid,
    output logic [31:0]  fill_req_paddr,
    input  logic         fill_req_ready,
    input  logic         fill_rsp_rvalid,
    input  logic [63:0]  fill_rsp_rdata,
    input  logic         fill_rsp_ken_n,

    // SMC (store commit) & DMA invalidate snoop port
    input  logic         snoop_inv_valid,
    input  logic [31:5]  snoop_inv_line,
    input  logic         snoop_is_smc,
    output logic         smc_hit_pulse
);

    localparam int SETS     = (L1I_SIZE_KB == 32) ? 256 : 128;
    localparam int SET_BITS = $clog2(SETS);
    localparam int D_DEPTH  = SETS * 2;
    localparam int D_ABITS  = SET_BITS + 1;

    // 16 KB (128 sets) or 32 KB (256 sets) x 4 ways x 2 half-lines x 128 bits.
    (* ramstyle = "M10K" *) logic [31:0] d_w0_0 [0:D_DEPTH-1], d_w0_1 [0:D_DEPTH-1], d_w0_2 [0:D_DEPTH-1], d_w0_3 [0:D_DEPTH-1];
    (* ramstyle = "M10K" *) logic [31:0] d_w1_0 [0:D_DEPTH-1], d_w1_1 [0:D_DEPTH-1], d_w1_2 [0:D_DEPTH-1], d_w1_3 [0:D_DEPTH-1];
    (* ramstyle = "M10K" *) logic [31:0] d_w2_0 [0:D_DEPTH-1], d_w2_1 [0:D_DEPTH-1], d_w2_2 [0:D_DEPTH-1], d_w2_3 [0:D_DEPTH-1];
    (* ramstyle = "M10K" *) logic [31:0] d_w3_0 [0:D_DEPTH-1], d_w3_1 [0:D_DEPTH-1], d_w3_2 [0:D_DEPTH-1], d_w3_3 [0:D_DEPTH-1];

    // Tags: 4 ways x (SETS x 20-bit) M10Ks (Port A: F1/fill, Port B: SMC/DMA snoop).
    (* ramstyle = "M10K" *) logic [19:0] tag_w0 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [19:0] tag_w1 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [19:0] tag_w2 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [19:0] tag_w3 [0:SETS-1];

    // Metadata M10K (SETS x 7): {plru[2:0], valid[3:0]}, reset-swept in SETS cycles.
    (* ramstyle = "M10K" *) logic [6:0]  meta_ram [0:SETS-1];

    // Reset-free M10K read outputs + 1-cycle same-set mixed-port write-bypass registers.
    logic [127:0] rd_w0_q, rd_w1_q, rd_w2_q, rd_w3_q;
    logic [19:0]  t_a0_q, t_a1_q, t_a2_q, t_a3_q;
    logic [19:0]  t_b0_raw_q, t_b1_raw_q, t_b2_raw_q, t_b3_raw_q;
    logic [6:0]   meta_a_raw_q, meta_b_raw_q;
    logic         byp_ma_q, byp_mb_q;
    logic [6:0]   byp_mdata_q;
    logic [3:0]   byp_tb_q;
    logic [19:0]  byp_tdata_q;
    wire  [6:0]   meta_a_q = byp_ma_q    ? byp_mdata_q : meta_a_raw_q;
    wire  [6:0]   meta_b_q = byp_mb_q    ? byp_mdata_q : meta_b_raw_q;
    wire  [19:0]  t_b0_q   = byp_tb_q[0] ? byp_tdata_q : t_b0_raw_q;
    wire  [19:0]  t_b1_q   = byp_tb_q[1] ? byp_tdata_q : t_b1_raw_q;
    wire  [19:0]  t_b2_q   = byp_tb_q[2] ? byp_tdata_q : t_b2_raw_q;
    wire  [19:0]  t_b3_q   = byp_tb_q[3] ? byp_tdata_q : t_b3_raw_q;

    typedef enum logic [2:0] {
        IF_RST_SWEEP = 3'd0,
        IF_IDLE      = 3'd1,
        IF_ISSUE     = 3'd2,
        IF_WAIT      = 3'd3,
        IF_WR0       = 3'd4,
        IF_WR1       = 3'd5,
        IF_UC_RDY    = 3'd6
    } ifill_e;

    ifill_e              fill_st_q;
    logic [SET_BITS-1:0] sweep_cnt_q;
    logic [31:0]  fill_pa_q;
    logic [1:0]   fill_way_q;
    logic [6:0]   fill_meta_q;
    logic [1:0]   fill_beat_q;
    (* ramstyle = "logic" *) logic [63:0] fill_buf_lo [0:1];
    (* ramstyle = "logic" *) logic [63:0] fill_buf_hi [0:1];
    logic [63:0]  fbuf_lo_q, fbuf_hi_q;
    logic         fill_ken_n_q;
    logic         fill_pcd_q;
    logic         fill_inv_q;
    logic         inv_pend_q;
    logic         fill_rvalid_q;
    logic [63:0]  fill_rdata_q;
    logic         fill_rken_n_q;
    logic         early_rdy_q;
    logic         early_done_q;

    assign f1_busy = (fill_st_q != IF_IDLE) || inv_all || inv_pend_q;

    // F2 pipeline registers for F1 virtual index (reprobed to PIPT physical bit 12 on 32 KB color mismatch).
    logic                f2_val_q;
    logic [SET_BITS-1:0] f2_set_q;
    logic                f2_half_q;
    wire                 f2_color_mism_c = (L1I_SIZE_KB == 32) && (f2_set_q[SET_BITS-1] != f2_paddr[12]);
    logic [SET_BITS-1:0] f2_phys_set_c;
    generate
        if (L1I_SIZE_KB == 32) begin : gen_f2_phys_32k
            assign f2_phys_set_c = {f2_paddr[12], f2_set_q[6:0]};
        end else begin : gen_f2_phys_16k
            assign f2_phys_set_c = f2_set_q;
        end
    endgenerate

    // Snoop pipeline registers (1 cycle for Port B tag/meta read, registered smc_hit_pulse_q).
    logic         snp_d1_q;
    logic         snp_smc_d1_q;
    logic [31:5]  snp_line_d1_q;
    logic [3:0]   snp_hit_vec;
    logic         snp_fill_hit;
    logic         smc_hit_pulse_q;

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

    always_comb begin
        snp_hit_vec[0] = snp_d1_q && (fill_st_q != IF_RST_SWEEP) && meta_b_q[0] && (t_b0_q == snp_line_d1_q[31:12]);
        snp_hit_vec[1] = snp_d1_q && (fill_st_q != IF_RST_SWEEP) && meta_b_q[1] && (t_b1_q == snp_line_d1_q[31:12]);
        snp_hit_vec[2] = snp_d1_q && (fill_st_q != IF_RST_SWEEP) && meta_b_q[2] && (t_b2_q == snp_line_d1_q[31:12]);
        snp_hit_vec[3] = snp_d1_q && (fill_st_q != IF_RST_SWEEP) && meta_b_q[3] && (t_b3_q == snp_line_d1_q[31:12]);
        snp_fill_hit   = snp_d1_q && (fill_st_q != IF_IDLE) && (fill_st_q != IF_RST_SWEEP) &&
                         (fill_pa_q[31:5] == snp_line_d1_q[31:5]);
    end

    assign smc_hit_pulse = smc_hit_pulse_q;

    wire snp_wr_hit    = snp_d1_q && (|snp_hit_vec);
    wire snp_wr1_stall = DOS_ULTIMATE ? snp_d1_q : snp_wr_hit;

    wire fbuf_widx  = fill_pa_q[4] ^ fill_beat_q[1];
    wire fbuf_we_lo = (fill_st_q == IF_WAIT) && fill_rvalid_q && !fill_beat_q[0];
    wire fbuf_we_hi = (fill_st_q == IF_WAIT) && fill_rvalid_q &&  fill_beat_q[0];
    wire fbuf_ridx  = ((fill_st_q == IF_WR0) || ((fill_st_q == IF_WR1) && snp_wr1_stall)) ?
                      ~fill_pa_q[4] : fill_pa_q[4];

    always_ff @(posedge clk_cpu) begin
        fill_rdata_q  <= fill_rsp_rdata;
        fill_rken_n_q <= fill_rsp_ken_n;
        if (fbuf_we_lo) fill_buf_lo[fbuf_widx] <= fill_rdata_q;
        if (fbuf_we_hi) fill_buf_hi[fbuf_widx] <= fill_rdata_q;
        fbuf_lo_q <= fill_buf_lo[fbuf_ridx];
        fbuf_hi_q <= ((fill_st_q == IF_WAIT) && fill_rvalid_q && (fill_beat_q == 2'd1)) ?
                     fill_rdata_q : fill_buf_hi[fbuf_ridx];
    end

    logic [D_ABITS-1:0]  d_addr;
    logic [3:0]          d_we;
    logic [127:0]        d_wdata;
    logic [SET_BITS-1:0] ta_addr;
    logic [3:0]          ta_we;
    logic [19:0]         ta_wdata;
    logic [SET_BITS-1:0] tb_addr;
    logic                meta_we;
    logic [SET_BITS-1:0] meta_waddr;
    logic [6:0]          meta_wdata;

    always_comb begin
        d_we       = 4'b0000;
        d_wdata    = {fbuf_hi_q, fbuf_lo_q};
        d_addr     = f2_val_q ? {f2_phys_set_c, f2_half_q} : f1_vaddr[4 +: D_ABITS];
        ta_addr    = f2_val_q ? f2_phys_set_c              : f1_vaddr[5 +: SET_BITS];
        ta_we      = 4'b0000;
        ta_wdata   = fill_pa_q[31:12];
        tb_addr    = snoop_inv_line[5 +: SET_BITS];
        meta_we    = 1'b0;
        meta_waddr = f1_vaddr[5 +: SET_BITS];
        meta_wdata = 7'd0;

        if (fill_st_q == IF_WR0) begin
            d_addr = {fill_pa_q[5 +: SET_BITS], fill_pa_q[4]};
            d_we   = 4'b0001 << fill_way_q;
        end else if (DOS_ULTIMATE && (fill_st_q == IF_WR1)) begin
            d_addr  = {fill_pa_q[5 +: SET_BITS], ~fill_pa_q[4]};
            ta_addr = fill_pa_q[5 +: SET_BITS];
            if (!snp_d1_q && !fill_inv_q && !inv_all && !inv_pend_q) begin
                d_we  = 4'b0001 << fill_way_q;
                ta_we = 4'b0001 << fill_way_q;
            end
        end else if (!DOS_ULTIMATE && (fill_st_q == IF_WR1) && !snp_wr_hit && !snp_fill_hit && !fill_inv_q && !inv_all && !inv_pend_q) begin
            d_addr  = {fill_pa_q[5 +: SET_BITS], ~fill_pa_q[4]};
            d_we    = 4'b0001 << fill_way_q;
            ta_addr = fill_pa_q[5 +: SET_BITS];
            ta_we   = 4'b0001 << fill_way_q;
        end

        if (fill_st_q == IF_RST_SWEEP) begin
            meta_we    = 1'b1;
            meta_waddr = sweep_cnt_q;
            meta_wdata = 7'd0;
        end else if (snp_wr_hit) begin
            meta_we    = 1'b1;
            meta_waddr = snp_line_d1_q[5 +: SET_BITS];
            meta_wdata = {meta_b_q[6:4], meta_b_q[3:0] & ~snp_hit_vec};
        end else if ((fill_st_q == IF_WR1) && (!DOS_ULTIMATE || !snp_d1_q)) begin
            // Complete cacheable line installation across pipeline flushes once IF_WR0 has modified d_w*;
            // if a snoop invalidated fill_pa_q during IF_WR0/IF_WR1, clear valid[fill_way_q].
            meta_we    = !inv_all && !inv_pend_q;
            meta_waddr = fill_pa_q[5 +: SET_BITS];
            meta_wdata = (fill_inv_q || (!DOS_ULTIMATE && snp_fill_hit)) ?
                         {fill_meta_q[6:4], fill_meta_q[3:0] & ~(4'b0001 << fill_way_q)} :
                         {plru_upd(fill_meta_q[6:4], fill_way_q),
                          fill_meta_q[3:0] | (4'b0001 << fill_way_q)};
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (d_we[0]) begin
            d_w0_0[d_addr] <= d_wdata[31:0];
            d_w0_1[d_addr] <= d_wdata[63:32];
            d_w0_2[d_addr] <= d_wdata[95:64];
            d_w0_3[d_addr] <= d_wdata[127:96];
        end
        if (d_we[1]) begin
            d_w1_0[d_addr] <= d_wdata[31:0];
            d_w1_1[d_addr] <= d_wdata[63:32];
            d_w1_2[d_addr] <= d_wdata[95:64];
            d_w1_3[d_addr] <= d_wdata[127:96];
        end
        if (d_we[2]) begin
            d_w2_0[d_addr] <= d_wdata[31:0];
            d_w2_1[d_addr] <= d_wdata[63:32];
            d_w2_2[d_addr] <= d_wdata[95:64];
            d_w2_3[d_addr] <= d_wdata[127:96];
        end
        if (d_we[3]) begin
            d_w3_0[d_addr] <= d_wdata[31:0];
            d_w3_1[d_addr] <= d_wdata[63:32];
            d_w3_2[d_addr] <= d_wdata[95:64];
            d_w3_3[d_addr] <= d_wdata[127:96];
        end
        rd_w0_q <= {d_w0_3[d_addr], d_w0_2[d_addr], d_w0_1[d_addr], d_w0_0[d_addr]};
        rd_w1_q <= {d_w1_3[d_addr], d_w1_2[d_addr], d_w1_1[d_addr], d_w1_0[d_addr]};
        rd_w2_q <= {d_w2_3[d_addr], d_w2_2[d_addr], d_w2_1[d_addr], d_w2_0[d_addr]};
        rd_w3_q <= {d_w3_3[d_addr], d_w3_2[d_addr], d_w3_1[d_addr], d_w3_0[d_addr]};
    end

    always_ff @(posedge clk_cpu) begin
        if (ta_we[0]) tag_w0[ta_addr] <= ta_wdata;
        if (ta_we[1]) tag_w1[ta_addr] <= ta_wdata;
        if (ta_we[2]) tag_w2[ta_addr] <= ta_wdata;
        if (ta_we[3]) tag_w3[ta_addr] <= ta_wdata;
        t_a0_q <= tag_w0[ta_addr];
        t_a1_q <= tag_w1[ta_addr];
        t_a2_q <= tag_w2[ta_addr];
        t_a3_q <= tag_w3[ta_addr];
    end

    always_ff @(posedge clk_cpu) begin
        t_b0_raw_q <= tag_w0[tb_addr];
        t_b1_raw_q <= tag_w1[tb_addr];
        t_b2_raw_q <= tag_w2[tb_addr];
        t_b3_raw_q <= tag_w3[tb_addr];
    end

    always_ff @(posedge clk_cpu) begin
        if (meta_we) meta_ram[meta_waddr] <= meta_wdata;
        meta_a_raw_q <= meta_ram[ta_addr];
    end

    always_ff @(posedge clk_cpu) begin
        meta_b_raw_q <= meta_ram[tb_addr];
    end

    // F2 hit check against ITLB physical tag.
    logic [3:0] hit_vec;
    logic       cache_hit;
    logic [1:0] hit_way;
    logic [1:0] vic_way;
    logic       uc_hit;

    always_comb begin
        hit_vec[0] = meta_a_q[0] && (t_a0_q == f2_paddr[31:12]);
        hit_vec[1] = meta_a_q[1] && (t_a1_q == f2_paddr[31:12]);
        hit_vec[2] = meta_a_q[2] && (t_a2_q == f2_paddr[31:12]);
        hit_vec[3] = meta_a_q[3] && (t_a3_q == f2_paddr[31:12]);
        cache_hit  = f2_val_q && !f2_cancel && !f2_pcd && !cache_disable && !f2_color_mism_c &&
                     (|hit_vec) && (fill_st_q == IF_IDLE) && !inv_all && !inv_pend_q &&
                     !(snp_d1_q && (snp_line_d1_q == {f2_paddr[31:12], f2_set_q[6:0]}));
        uc_hit     = f2_val_q && !f2_cancel && !fill_inv_q && !snp_fill_hit &&
                     !inv_all && !inv_pend_q && ((fill_st_q == IF_UC_RDY) || early_rdy_q);

        if (hit_vec[0])      hit_way = 2'd0;
        else if (hit_vec[1]) hit_way = 2'd1;
        else if (hit_vec[2]) hit_way = 2'd2;
        else                 hit_way = 2'd3;

        if (!meta_a_q[0])      vic_way = 2'd0;
        else if (!meta_a_q[1]) vic_way = 2'd1;
        else if (!meta_a_q[2]) vic_way = 2'd2;
        else if (!meta_a_q[3]) vic_way = 2'd3;
        else if (!meta_a_q[4]) vic_way = meta_a_q[5] ? 2'd1 : 2'd0;
        else                   vic_way = meta_a_q[6] ? 2'd3 : 2'd2;

        f2_hit = cache_hit || uc_hit;
        if (uc_hit) begin
            f2_data = {fbuf_hi_q, fbuf_lo_q};
        end else begin
            case (hit_way)
                2'd0: f2_data = rd_w0_q;
                2'd1: f2_data = rd_w1_q;
                2'd2: f2_data = rd_w2_q;
                default: f2_data = rd_w3_q;
            endcase
        end
    end

    assign fill_req_valid = (fill_st_q == IF_ISSUE);
    assign fill_req_paddr = {fill_pa_q[31:3], 3'b000};

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            fill_st_q      <= IF_RST_SWEEP;
            sweep_cnt_q    <= '0;
            fill_pa_q      <= 32'd0;
            fill_way_q     <= 2'd0;
            fill_meta_q    <= 7'd0;
            fill_beat_q    <= 2'd0;
            fill_ken_n_q   <= 1'b1;
            fill_pcd_q     <= 1'b0;
            fill_inv_q     <= 1'b0;
            inv_pend_q     <= 1'b0;
            fill_rvalid_q  <= 1'b0;
            early_rdy_q    <= 1'b0;
            early_done_q   <= 1'b0;
            f2_val_q       <= 1'b0;
            f2_set_q       <= '0;
            f2_half_q      <= 1'b0;
            snp_d1_q        <= 1'b0;
            snp_smc_d1_q    <= 1'b0;
            snp_line_d1_q   <= 27'd0;
            smc_hit_pulse_q <= 1'b0;
            byp_ma_q        <= 1'b0;
            byp_mb_q        <= 1'b0;
            byp_mdata_q     <= 7'd0;
            byp_tb_q        <= 4'b0000;
            byp_tdata_q     <= 20'd0;
        end else begin
            byp_ma_q        <= meta_we && (meta_waddr == ta_addr);
            byp_mb_q        <= meta_we && (meta_waddr == tb_addr);
            byp_mdata_q     <= meta_wdata;
            byp_tb_q        <= (ta_addr == tb_addr) ? ta_we : 4'b0000;
            byp_tdata_q     <= ta_wdata;
            fill_rvalid_q   <= fill_rsp_rvalid;
            early_rdy_q     <= 1'b0;
            if (early_rdy_q && uc_hit && !f2_flush) early_done_q <= 1'b1;
            snp_d1_q        <= snoop_inv_valid;
            snp_smc_d1_q    <= snoop_is_smc;
            snp_line_d1_q   <= snoop_inv_line;
            smc_hit_pulse_q <= snp_d1_q && snp_smc_d1_q && ((|snp_hit_vec) || snp_fill_hit);
            if (snp_fill_hit || inv_all) fill_inv_q <= 1'b1;
            if (snp_wr_hit && (fill_st_q != IF_IDLE) && (fill_st_q != IF_RST_SWEEP) &&
                (snp_line_d1_q[5 +: SET_BITS] == fill_pa_q[5 +: SET_BITS])) begin
                fill_meta_q[3:0] <= fill_meta_q[3:0] & ~snp_hit_vec;
            end
            if (inv_all) inv_pend_q <= 1'b1;

            if (f2_flush || f2_cancel) begin
                f2_val_q <= 1'b0;
            end else if ((L1I_SIZE_KB == 32) && f2_val_q && f2_color_mism_c && (fill_st_q == IF_IDLE) && !inv_all && !inv_pend_q) begin
                f2_set_q[SET_BITS-1] <= f2_paddr[12];
            end else if (f1_valid && (fill_st_q == IF_IDLE) && !inv_all && !inv_pend_q) begin
                f2_val_q  <= 1'b1;
                f2_set_q  <= f1_vaddr[5 +: SET_BITS];
                f2_half_q <= f1_vaddr[4];
            end else if (f2_val_q && f2_hit) begin
                f2_val_q  <= 1'b0;
            end

            case (fill_st_q)
                IF_RST_SWEEP: begin
                    inv_pend_q <= 1'b0;
                    if (sweep_cnt_q == SET_BITS'(SETS - 1)) begin
                        sweep_cnt_q <= '0;
                        fill_st_q   <= IF_IDLE;
                    end else begin
                        sweep_cnt_q <= sweep_cnt_q + SET_BITS'(1);
                    end
                end

                IF_IDLE: begin
                    fill_inv_q   <= 1'b0;
                    early_done_q <= 1'b0;
                    if (inv_all || inv_pend_q) begin
                        inv_pend_q  <= 1'b0;
                        sweep_cnt_q <= '0;
                        fill_st_q   <= IF_RST_SWEEP;
                    end else if (!f2_flush && !f2_cancel && f2_val_q && !f2_color_mism_c && !cache_hit) begin
                        fill_pa_q   <= {f2_paddr[31:12], f2_set_q[6:0], f2_half_q, 4'b0000};
                        fill_way_q  <= vic_way;
                        fill_meta_q <= (snp_wr_hit && (snp_line_d1_q[5 +: SET_BITS] == f2_set_q)) ?
                                       {meta_a_q[6:4], meta_a_q[3:0] & ~snp_hit_vec} : meta_a_q;
                        fill_beat_q <= 2'd0;
                        fill_pcd_q  <= f2_pcd || cache_disable;
                        fill_st_q   <= IF_ISSUE;
                    end
                end

                IF_ISSUE: begin
                    if (fill_req_ready) begin
                        fill_beat_q <= 2'd0;
                        fill_st_q   <= IF_WAIT;
                    end
                end

                IF_WAIT: begin
                    if (fill_rvalid_q) begin
                        if (fill_beat_q == 2'd0) begin
                            fill_ken_n_q <= fill_rken_n_q;
                        end
                        if ((fill_beat_q == 2'd1) && !fill_inv_q && !snp_fill_hit &&
                            !inv_all && !inv_pend_q && f2_val_q && !f2_flush && !f2_cancel) begin
                            early_rdy_q <= 1'b1;
                        end
                        if (fill_beat_q == 2'd3) begin
                            if (fill_inv_q || snp_fill_hit || inv_all || inv_pend_q) begin
                                fill_inv_q <= 1'b0;
                                fill_st_q  <= IF_IDLE;
                            end else if (cache_disable || fill_pcd_q || fill_ken_n_q) begin
                                fill_st_q <= (early_done_q || !f2_val_q || f2_flush) ? IF_IDLE : IF_UC_RDY;
                            end else begin
                                fill_st_q <= IF_WR0;
                            end
                        end else begin
                            fill_beat_q <= fill_beat_q + 2'd1;
                        end
                    end
                end

                IF_WR0: begin
                    fill_st_q <= IF_WR1;
                end

                IF_WR1: begin
                    if (!snp_wr1_stall) begin
                        if (fill_inv_q || snp_fill_hit || inv_all || inv_pend_q ||
                            early_done_q || !f2_val_q || f2_flush) begin
                            fill_inv_q <= 1'b0;
                            fill_st_q  <= IF_IDLE;
                        end else begin
                            fill_st_q <= IF_UC_RDY;
                        end
                    end
                end

                IF_UC_RDY: begin
                    fill_st_q <= IF_IDLE;
                end

                default: fill_st_q <= IF_IDLE;
            endcase
        end
    end

endmodule
