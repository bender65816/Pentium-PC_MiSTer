// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 256 KB (configurable 128/256 KB) 4-way 64-bit unified write-back M10K L2 cache.
// 32-byte lines, Intel Pentium XOR burst order, 256-cycle hardware reset sweep,
// coherent DMA snoop invalidate/write-back, and registered downstream mem_req.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module l2_cache
    import host_bus_pkg::*;
#(
    parameter int L2_SIZE_KB   = 256,
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic       clk_cpu,
    input  logic       rst,
    input  host_req_t  cpu_req,
    output host_rsp_t  cpu_rsp,
    output host_req_t  mem_req,
    input  host_rsp_t  mem_rsp,
    input  snoop_req_t snoop_req,
    output snoop_rsp_t snoop_rsp
);

    localparam int WAYS        = 4;
    localparam int LINE_BYTES  = 32;
    localparam int SETS        = (L2_SIZE_KB * 1024) / (WAYS * LINE_BYTES);
    localparam int SET_BITS    = $clog2(SETS);
    localparam int TAG_BITS    = 32 - 5 - SET_BITS;
    localparam int SWEEP_DEPTH = SETS / 8;
    localparam int SWEEP_BITS  = $clog2(SWEEP_DEPTH);
    localparam int DATA_DEPTH  = WAYS * SETS * 4;
    localparam int DATA_ADDR_W = 2 + SET_BITS + 2;

    typedef enum logic [4:0] {
        ST_RST_SWEEP   = 5'd0,
        ST_IDLE        = 5'd1,
        ST_REQ_DEC     = 5'd2,
        ST_RX_BURST    = 5'd3,
        ST_LOOKUP      = 5'd4,
        ST_HIT_RD      = 5'd5,
        ST_HIT_WR      = 5'd6,
        ST_FILL_ISSUE  = 5'd7,
        ST_FILL_WAIT   = 5'd8,
        ST_EVICT_RD    = 5'd9,
        ST_EVICT_WR    = 5'd10,
        ST_FILL_WR     = 5'd11,
        ST_PASS_RD_ISS = 5'd12,
        ST_PASS_RD_WT  = 5'd13,
        ST_PASS_WR     = 5'd14,
        ST_PASS_BWR    = 5'd15,
        ST_SNP_TAG     = 5'd16,
        ST_SNP_CMP     = 5'd17,
        ST_SNP_RD      = 5'd18,
        ST_SNP_WR      = 5'd19,
        ST_FLUSH_SWEEP = 5'd20,
        ST_WB_RD       = 5'd21,
        ST_WB_LATCH    = 5'd22,
        ST_WB_CHECK    = 5'd23,
        ST_WB_TAG_WT   = 5'd24,
        ST_WB_DATA_RD  = 5'd25,
        ST_WB_DATA_WR  = 5'd26,
        ST_HIT_RD_PRE  = 5'd27,
        ST_EVICT_PRE   = 5'd28,
        ST_SNP_RD_PRE  = 5'd29,
        ST_SNP_INV     = 5'd30,
        ST_FILL_PRE    = 5'd31
    } l2_state_e;

    (* syn_encoding = "user", maxfan = 64 *) l2_state_e state_q;

    // 8 independent 1-D byte-lane M10Ks (32K x 8 = 32 M10Ks each -> 256 M10Ks total).
    (* ramstyle = "M10K" *) logic [7:0] data_b0 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b1 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b2 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b3 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b4 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b5 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b6 [0:DATA_DEPTH-1];
    (* ramstyle = "M10K" *) logic [7:0] data_b7 [0:DATA_DEPTH-1];

    // 4 way tag M10Ks (2048 x 16 = 4 M10Ks each -> 16 M10Ks total).
    (* ramstyle = "M10K" *) logic [TAG_BITS-1:0] tag_w0 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [TAG_BITS-1:0] tag_w1 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [TAG_BITS-1:0] tag_w2 [0:SETS-1];
    (* ramstyle = "M10K" *) logic [TAG_BITS-1:0] tag_w3 [0:SETS-1];

    // Packed metadata M10Ks: 8 consecutive sets per row (cleared in 256 cycles).
    (* ramstyle = "M10K" *) logic [31:0] valid_ram [0:SWEEP_DEPTH-1];
    (* ramstyle = "M10K" *) logic [31:0] dirty_ram [0:SWEEP_DEPTH-1];
    (* ramstyle = "M10K" *) logic [23:0] plru_ram  [0:SWEEP_DEPTH-1];

    // Reset-free M10K read outputs.
    logic [7:0]          data_r0_q, data_r1_q, data_r2_q, data_r3_q;
    logic [7:0]          data_r4_q, data_r5_q, data_r6_q, data_r7_q;
    logic [63:0]         data_rdata_q;
    logic [TAG_BITS-1:0] tag_r0_q, tag_r1_q, tag_r2_q, tag_r3_q;
    logic [31:0]         valid_r_q;
    logic [31:0]         dirty_r_q;
    logic [23:0]         plru_r_q;

    logic [DATA_ADDR_W-1:0] data_addr;
    logic                   data_we;
    logic [7:0]             data_be;
    (* preserve, maxfan = 8 *) logic [7:0] data_we_b_q;
    // Per-byte-bank way registers so each 32-M10K bank builds its own local way decoder
    // instead of a single shared rden_decode fanning out across 64+ M10Ks die-wide.
    (* preserve, dont_merge *) logic [1:0] data_way_q [0:7];
    logic [63:0]            data_wdata;

    logic [SET_BITS-1:0]    tag_addr;
    logic [3:0]             tag_we;
    logic [TAG_BITS-1:0]    tag_wdata;

    logic [SWEEP_BITS-1:0]  meta_addr;
    logic                   valid_we;
    logic [31:0]            valid_wdata;
    logic                   dirty_we;
    logic [31:0]            dirty_wdata;
    logic                   plru_we;
    logic [23:0]            plru_wdata;

    wire [DATA_ADDR_W-3:0] data_addr_lo = data_addr[DATA_ADDR_W-3:0];

    always_ff @(posedge clk_cpu) begin
        if (data_we_b_q[0]) begin data_b0[{data_way_q[0], data_addr_lo}] <= data_wdata[7:0];   data_r0_q <= data_wdata[7:0];   end else data_r0_q <= data_b0[{data_way_q[0], data_addr_lo}];
        if (data_we_b_q[1]) begin data_b1[{data_way_q[1], data_addr_lo}] <= data_wdata[15:8];  data_r1_q <= data_wdata[15:8];  end else data_r1_q <= data_b1[{data_way_q[1], data_addr_lo}];
        if (data_we_b_q[2]) begin data_b2[{data_way_q[2], data_addr_lo}] <= data_wdata[23:16]; data_r2_q <= data_wdata[23:16]; end else data_r2_q <= data_b2[{data_way_q[2], data_addr_lo}];
        if (data_we_b_q[3]) begin data_b3[{data_way_q[3], data_addr_lo}] <= data_wdata[31:24]; data_r3_q <= data_wdata[31:24]; end else data_r3_q <= data_b3[{data_way_q[3], data_addr_lo}];
        if (data_we_b_q[4]) begin data_b4[{data_way_q[4], data_addr_lo}] <= data_wdata[39:32]; data_r4_q <= data_wdata[39:32]; end else data_r4_q <= data_b4[{data_way_q[4], data_addr_lo}];
        if (data_we_b_q[5]) begin data_b5[{data_way_q[5], data_addr_lo}] <= data_wdata[47:40]; data_r5_q <= data_wdata[47:40]; end else data_r5_q <= data_b5[{data_way_q[5], data_addr_lo}];
        if (data_we_b_q[6]) begin data_b6[{data_way_q[6], data_addr_lo}] <= data_wdata[55:48]; data_r6_q <= data_wdata[55:48]; end else data_r6_q <= data_b6[{data_way_q[6], data_addr_lo}];
        if (data_we_b_q[7]) begin data_b7[{data_way_q[7], data_addr_lo}] <= data_wdata[63:56]; data_r7_q <= data_wdata[63:56]; end else data_r7_q <= data_b7[{data_way_q[7], data_addr_lo}];
    end

    assign data_rdata_q = {data_r7_q, data_r6_q, data_r5_q, data_r4_q,
                           data_r3_q, data_r2_q, data_r1_q, data_r0_q};

    always_ff @(posedge clk_cpu) begin
        if (tag_we[0]) begin tag_w0[tag_addr] <= tag_wdata; tag_r0_q <= tag_wdata; end else tag_r0_q <= tag_w0[tag_addr];
        if (tag_we[1]) begin tag_w1[tag_addr] <= tag_wdata; tag_r1_q <= tag_wdata; end else tag_r1_q <= tag_w1[tag_addr];
        if (tag_we[2]) begin tag_w2[tag_addr] <= tag_wdata; tag_r2_q <= tag_wdata; end else tag_r2_q <= tag_w2[tag_addr];
        if (tag_we[3]) begin tag_w3[tag_addr] <= tag_wdata; tag_r3_q <= tag_wdata; end else tag_r3_q <= tag_w3[tag_addr];
    end

    always_ff @(posedge clk_cpu) begin
        if (valid_we) begin valid_ram[meta_addr] <= valid_wdata; valid_r_q <= valid_wdata; end else valid_r_q <= valid_ram[meta_addr];
        if (dirty_we) begin dirty_ram[meta_addr] <= dirty_wdata; dirty_r_q <= dirty_wdata; end else dirty_r_q <= dirty_ram[meta_addr];
        if (plru_we)  begin plru_ram[meta_addr]  <= plru_wdata;  plru_r_q  <= plru_wdata;  end else plru_r_q  <= plru_ram[meta_addr];
    end

    // Latched request, registered mem_req_q, M10K line buffer, victim & sweep state.
    // Slots 0..3 hold fill/burst-write beats; slots 4..7 hold dirty-victim beats read
    // in the background during ST_FILL_ISSUE/ST_FILL_WAIT (0 extra M10Ks: still 2x M10K).
    (* maxfan = 64 *) host_req_t             req_q;
    host_req_t             mem_req_q;
    (* ramstyle = "M10K, no_rw_check" *) logic [63:0] line_buf_ram [0:7];
    logic                  lbuf_we;
    logic [2:0]            lbuf_waddr, lbuf_raddr;
    logic [63:0]           lbuf_wdata, lbuf_rdata_q;
    logic [7:0]            wb_be_q    [0:3];
    logic                  fill_ken_n_q;
    logic                  fill_is_wb_alloc_q;
    logic                  pend_evict_q;
    logic                  ev_rd_pend_q;
    logic                  ev_rd_dval_q;
    logic [1:0]            ev_rd_idx_q;
    logic                  mrsp_rvalid_q;
    logic [63:0]           mrsp_rdata_q;
    logic                  mrsp_ken_n_q;
    (* preserve *) logic [63:0] hit_rd_data_q;
    (* maxfan = 64 *) logic [2:0]            beat_q;
    (* maxfan = 64 *) logic [1:0]            active_way_q;
    logic [TAG_BITS-1:0]   evict_tag_q;
    (* maxfan = 64 *) logic [SET_BITS-1:0]   evict_set_q;
    logic [31:0]           meta_valid_q;
    logic [31:0]           meta_dirty_q;
    logic [23:0]           meta_plru_q;
    (* maxfan = 64 *) logic [SWEEP_BITS-1:0] sweep_cnt_q;
    logic [31:0]           wb_mask_q;
    (* maxfan = 64 *) logic [2:0]            wb_sub_q;

    // Snoop state.
    logic [31:5]           snp_addr_q;
    logic                  snp_inv_q;
    logic                  snp_hold_q;
    logic                  snp_done_q;
    logic                  snp_hit_dirty_q;
    logic                  snp_wb_done_q;
    logic                  snp_clean_hit_q;
    logic [1:0]            snp_hit_way_q;
    logic [2:0]            cmp_sub_q;
    logic [TAG_BITS-1:0]   cmp_tag_q;

    // Next-line hardware stream prefetcher state (DOS_ULTIMATE=1, 0 extra M10Ks).
    logic                  pf_pend_q;
    logic                  pf_active_q;
    logic [31:5]           pf_line_q;
    logic [31:5]           pf_last_line_q;
    logic [31:5]           stream_prev_line_q;
    logic                  stream_prev_val_q;

    wire pass_wr_chain_rdy = DOS_ULTIMATE && (state_q == ST_PASS_WR) &&
                             mem_rsp.ready && !snp_hold_q && !snp_done_q;

    assign mem_req = mem_req_q;

    wire [SET_BITS-1:0] req_set = req_q.addr[5 +: SET_BITS];
    wire [TAG_BITS-1:0] req_tag = req_q.addr[5 + SET_BITS +: TAG_BITS];
    wire [2:0]          req_sub = req_set[2:0];
    wire [1:0]          req_qw  = req_q.addr[4:3];
    wire [SET_BITS-1:0] snp_set = snp_addr_q[5 +: SET_BITS];
    wire [TAG_BITS-1:0] snp_tag = snp_addr_q[5 + SET_BITS +: TAG_BITS];
    wire [2:0]          snp_sub = snp_set[2:0];

    // Locked memory cycles look up L2 coherently so dirty WB lines are never bypassed.
    // High PCI MMIO (>=256 MB, excluding 0xFEDA_0000 HSMRAM and 0xFFFF_0000 ROM) is uncacheable.
    wire cpu_mmio_win    = (cpu_req.addr[31:17] == 15'h0005) ||
                           ((cpu_req.addr[31:28] != 4'h0) &&
                            (cpu_req.addr[31:17] != 15'h7F6D) &&
                            (cpu_req.addr[31:16] != 16'hFFFF));
    wire cpu_bypass      = cpu_req.is_io || cpu_mmio_win ||
                           (snp_done_q && cpu_req.we && (cpu_req.addr[31:5] == snp_addr_q));
    wire req_mmio_win    = (req_q.addr[31:17] == 15'h0005) ||
                           ((req_q.addr[31:28] != 4'h0) &&
                            (req_q.addr[31:17] != 15'h7F6D) &&
                            (req_q.addr[31:16] != 16'hFFFF));
    wire req_bypass      = req_q.is_io || req_q.is_special ||
                           req_mmio_win || (snp_done_q && req_q.we && (req_q.addr[31:5] == snp_addr_q));
    wire req_all_full_be = (wb_be_q[0] == 8'hFF) && (wb_be_q[1] == 8'hFF) &&
                           (wb_be_q[2] == 8'hFF) && (wb_be_q[3] == 8'hFF);
    wire ev_bg_active    = (state_q == ST_FILL_ISSUE) || (state_q == ST_FILL_WAIT) ||
                           ((state_q == ST_EVICT_PRE) && ev_rd_pend_q);
    wire ev_commit       = ev_bg_active && ev_rd_pend_q && ev_rd_dval_q &&
                           !((state_q == ST_FILL_WAIT) && mrsp_rvalid_q);

    logic [3:0] cur_valid;
    logic [3:0] cur_dirty;
    logic [2:0] cur_plru;
    logic [3:0] hit_vec;
    logic       is_hit;
    logic [1:0] hit_way;
    logic [1:0] victim_way;

    always_comb begin
        cur_valid = valid_r_q[{cmp_sub_q, 2'b00} +: 4];
        cur_dirty = dirty_r_q[{cmp_sub_q, 2'b00} +: 4];
        cur_plru  = plru_r_q[cmp_sub_q * 3 +: 3];

        hit_vec[0] = cur_valid[0] && (tag_r0_q == cmp_tag_q);
        hit_vec[1] = cur_valid[1] && (tag_r1_q == cmp_tag_q);
        hit_vec[2] = cur_valid[2] && (tag_r2_q == cmp_tag_q);
        hit_vec[3] = cur_valid[3] && (tag_r3_q == cmp_tag_q);
        is_hit     = |hit_vec;

        if (hit_vec[0])      hit_way = 2'd0;
        else if (hit_vec[1]) hit_way = 2'd1;
        else if (hit_vec[2]) hit_way = 2'd2;
        else                 hit_way = 2'd3;

        if (!cur_valid[0])      victim_way = 2'd0;
        else if (!cur_valid[1]) victim_way = 2'd1;
        else if (!cur_valid[2]) victim_way = 2'd2;
        else if (!cur_valid[3]) victim_way = 2'd3;
        else if (!cur_plru[0])  victim_way = cur_plru[1] ? 2'd1 : 2'd0;
        else                    victim_way = cur_plru[2] ? 2'd3 : 2'd2;
    end

    function automatic logic [2:0] plru_update(input logic [2:0] old_p, input logic [1:0] w);
        logic [2:0] p;
        p = old_p;
        case (w)
            2'd0: begin p[0] = 1'b1; p[1] = 1'b1; end
            2'd1: begin p[0] = 1'b1; p[1] = 1'b0; end
            2'd2: begin p[0] = 1'b0; p[2] = 1'b1; end
            2'd3: begin p[0] = 1'b0; p[2] = 1'b0; end
        endcase
        return p;
    endfunction

    function automatic logic [TAG_BITS-1:0] sel_tag(
        input logic [1:0] w,
        input logic [TAG_BITS-1:0] t0,
        input logic [TAG_BITS-1:0] t1,
        input logic [TAG_BITS-1:0] t2,
        input logic [TAG_BITS-1:0] t3
    );
        case (w)
            2'd0: return t0;
            2'd1: return t1;
            2'd2: return t2;
            default: return t3;
        endcase
    endfunction

    function automatic logic [2:0] ctz8(input logic [7:0] b);
        if (b[0])      return 3'd0;
        else if (b[1]) return 3'd1;
        else if (b[2]) return 3'd2;
        else if (b[3]) return 3'd3;
        else if (b[4]) return 3'd4;
        else if (b[5]) return 3'd5;
        else if (b[6]) return 3'd6;
        else           return 3'd7;
    endfunction

    logic [4:0] wb_first_bit;
    always_comb begin
        if (|wb_mask_q[7:0])        wb_first_bit = {2'd0, ctz8(wb_mask_q[7:0])};
        else if (|wb_mask_q[15:8])  wb_first_bit = {2'd1, ctz8(wb_mask_q[15:8])};
        else if (|wb_mask_q[23:16]) wb_first_bit = {2'd2, ctz8(wb_mask_q[23:16])};
        else                        wb_first_bit = {2'd3, ctz8(wb_mask_q[31:24])};
    end

    wire        is_snp_meta   = (state_q == ST_SNP_INV || state_q == ST_SNP_WR || state_q == ST_PASS_BWR || state_q == ST_PASS_WR);
    wire [2:0]  meta_sub_sel  = is_snp_meta ? snp_sub : req_sub;
    wire [1:0]  meta_way_sel  = (state_q == ST_PASS_BWR || state_q == ST_PASS_WR) ? snp_hit_way_q : active_way_q;
    wire [31:0] meta_bit_mask = 32'd1 << {meta_sub_sel, meta_way_sel};
    logic [23:0] plru_upd_vec;

    always_comb begin
        plru_upd_vec = meta_plru_q;
        plru_upd_vec[req_sub * 3 +: 3] = plru_update(meta_plru_q[req_sub * 3 +: 3], active_way_q);
    end

    wire [1:0]  fill_qw          = fill_is_wb_alloc_q ? beat_q[1:0] : (req_qw ^ beat_q[1:0]);
    wire [1:0]  fill_next_qw     = fill_is_wb_alloc_q ? (beat_q[1:0] + 2'd1) : (req_qw ^ (beat_q[1:0] + 2'd1));
    wire        lookup_vic_dirty = cur_valid[victim_way] && cur_dirty[victim_way];

    always_ff @(posedge clk_cpu) begin
        if (lbuf_we) line_buf_ram[lbuf_waddr] <= lbuf_wdata;
        lbuf_rdata_q <= line_buf_ram[lbuf_raddr];
    end

    always_comb begin
        lbuf_we    = 1'b0;
        lbuf_waddr = {1'b0, beat_q[1:0]};
        lbuf_wdata = data_rdata_q;
        lbuf_raddr = 3'd0;

        case (state_q)
            ST_IDLE: begin
                lbuf_waddr = 3'd0;
                lbuf_wdata = cpu_req.wdata;
                if (!snp_hold_q && cpu_req.valid && cpu_req.we && cpu_req.burst4) begin
                    lbuf_we = 1'b1;
                end
            end
            ST_PASS_WR: begin
                lbuf_waddr = 3'd0;
                lbuf_wdata = cpu_req.wdata;
                if (pass_wr_chain_rdy && cpu_req.valid && cpu_req.we && cpu_req.burst4) begin
                    lbuf_we = 1'b1;
                end
            end
            ST_RX_BURST: begin
                lbuf_waddr = {1'b0, beat_q[1:0]};
                lbuf_wdata = cpu_req.wdata;
                if (cpu_req.valid) begin
                    lbuf_we = 1'b1;
                    if ((beat_q == 3'd3) && req_bypass) lbuf_raddr = 3'd1;
                end
            end
            ST_LOOKUP: begin
                if (!is_hit && req_q.we && req_q.burst4 && !(req_all_full_be && !lookup_vic_dirty))
                    lbuf_raddr = 3'd1;
                else
                    lbuf_raddr = 3'd0;
            end
            ST_HIT_WR: begin
                lbuf_raddr = {1'b0, beat_q[1:0] + 2'd1};
            end
            ST_FILL_ISSUE: begin
                if (ev_commit) begin
                    lbuf_we    = 1'b1;
                    lbuf_waddr = {1'b1, ev_rd_idx_q};
                    lbuf_wdata = data_rdata_q;
                end
            end
            ST_FILL_WAIT: begin
                // Keep lbuf_raddr != 3'd3 so M10K no_rw_check never collides on beat 3 write;
                // when req_qw == 2'd3, 1-cycle ST_FILL_PRE prefetches line_buf_ram[3'd3].
                lbuf_raddr = (req_qw == 2'd3) ? 3'd0 : {1'b0, req_qw};
                if (mrsp_rvalid_q) begin
                    lbuf_we    = 1'b1;
                    lbuf_waddr = {1'b0, beat_q[1:0]};
                    lbuf_wdata = mrsp_rdata_q;
                end else if (ev_commit) begin
                    lbuf_we    = 1'b1;
                    lbuf_waddr = {1'b1, ev_rd_idx_q};
                    lbuf_wdata = data_rdata_q;
                end
            end
            ST_FILL_PRE: begin
                lbuf_raddr = 3'd3;
            end
            ST_FILL_WR: begin
                lbuf_raddr = (pend_evict_q && (beat_q == 3'd3)) ? 3'd4 : {1'b0, fill_next_qw};
            end
            ST_EVICT_PRE: begin
                if (ev_rd_pend_q) begin
                    lbuf_raddr = {1'b0, req_qw};
                    if (ev_commit) begin
                        lbuf_we    = 1'b1;
                        lbuf_waddr = {1'b1, ev_rd_idx_q};
                        lbuf_wdata = data_rdata_q;
                    end
                end else begin
                    lbuf_raddr = 3'd5;
                end
            end
            ST_EVICT_RD, ST_SNP_RD, ST_WB_DATA_RD: begin
                lbuf_we    = 1'b1;
                lbuf_waddr = {1'b0, beat_q[1:0]};
                lbuf_wdata = data_rdata_q;
                lbuf_raddr = (beat_q == 3'd3) ? 3'd1 : 3'd0;
            end
            ST_EVICT_WR: begin
                lbuf_raddr = {1'b1, mem_rsp.ready ? (beat_q[1:0] + 2'd2) : (beat_q[1:0] + 2'd1)};
            end
            ST_PASS_BWR, ST_SNP_WR, ST_WB_DATA_WR: begin
                lbuf_raddr = {1'b0, mem_rsp.ready ? (beat_q[1:0] + 2'd2) : (beat_q[1:0] + 2'd1)};
            end
            default: ;
        endcase
    end

    always_comb begin
        data_addr   = {active_way_q, req_set, req_qw};
        data_we     = 1'b0;
        data_be     = 8'h00;
        data_wdata  = 64'd0;

        tag_addr    = req_set;
        tag_we      = 4'b0000;
        tag_wdata   = req_tag;

        meta_addr   = req_set[SET_BITS-1:3];
        valid_we    = 1'b0;
        valid_wdata = meta_valid_q;
        dirty_we    = 1'b0;
        dirty_wdata = meta_dirty_q;
        plru_we     = 1'b0;
        plru_wdata  = plru_upd_vec;

        cpu_rsp     = host_rsp_idle();

        snoop_rsp           = SNOOP_RSP_IDLE;
        snoop_rsp.ready     = snp_done_q && snoop_req.valid;
        snoop_rsp.hit_dirty = snp_hit_dirty_q;
        snoop_rsp.wb_done   = snp_wb_done_q;

        case (state_q)
            ST_RST_SWEEP, ST_FLUSH_SWEEP: begin
                meta_addr   = sweep_cnt_q;
                valid_we    = 1'b1;
                valid_wdata = 32'd0;
                dirty_we    = 1'b1;
                dirty_wdata = 32'd0;
                plru_we     = 1'b1;
                plru_wdata  = 24'd0;
            end

            ST_IDLE: begin
                cpu_rsp.ready = !snp_hold_q;
                if (snp_hold_q) begin
                    tag_addr  = snoop_req.addr[5 +: SET_BITS];
                    meta_addr = snoop_req.addr[8 +: SWEEP_BITS];
                end else if (DOS_ULTIMATE && !cpu_req.valid && !snoop_req.valid && pf_pend_q) begin
                    tag_addr  = pf_line_q[5 +: SET_BITS];
                    meta_addr = pf_line_q[8 +: SWEEP_BITS];
                end else begin
                    tag_addr  = cpu_req.addr[5 +: SET_BITS];
                    meta_addr = cpu_req.addr[8 +: SWEEP_BITS];
                end
            end

            ST_REQ_DEC, ST_RX_BURST, ST_LOOKUP: begin
                cpu_rsp.ready = (state_q == ST_RX_BURST);
                tag_addr      = req_set;
                meta_addr     = req_set[SET_BITS-1:3];
            end

            ST_HIT_RD_PRE: begin
                meta_addr = req_set[SET_BITS-1:3];
                plru_we   = 1'b1;
                data_addr = {active_way_q, req_set, req_qw};
            end

            ST_HIT_RD: begin
                if (DOS_ULTIMATE) begin
                    if (beat_q != 3'd0) begin
                        cpu_rsp.rvalid = 1'b1;
                        cpu_rsp.rdata  = hit_rd_data_q;
                        cpu_rsp.ken_n  = 1'b0;
                    end
                    data_addr = {active_way_q, req_set, req_qw ^ (beat_q[1:0] + 2'd1)};
                end else begin
                    cpu_rsp.rvalid = 1'b1;
                    cpu_rsp.rdata  = data_rdata_q;
                    cpu_rsp.ken_n  = 1'b0;
                    data_addr      = {active_way_q, req_set, req_qw ^ (beat_q[1:0] + 2'd1)};
                end
            end

            ST_HIT_WR: begin
                data_addr  = {active_way_q, req_set, req_q.burst4 ? beat_q[1:0] : req_qw};
                data_we    = 1'b1;
                data_be    = req_q.burst4 ? wb_be_q[beat_q[1:0]] : req_q.be;
                data_wdata = req_q.burst4 ? lbuf_rdata_q : req_q.wdata;
                if (beat_q == 3'd0) begin
                    meta_addr   = req_set[SET_BITS-1:3];
                    dirty_we    = 1'b1;
                    dirty_wdata = meta_dirty_q | meta_bit_mask;
                    plru_we     = 1'b1;
                end
            end

            ST_FILL_ISSUE: begin
                if (ev_rd_pend_q) begin
                    data_addr = {active_way_q, evict_set_q, ev_commit ? (ev_rd_idx_q + 2'd1) : ev_rd_idx_q};
                end
            end

            ST_FILL_WAIT: begin
                if (ev_rd_pend_q) begin
                    data_addr = {active_way_q, evict_set_q, ev_commit ? (ev_rd_idx_q + 2'd1) : ev_rd_idx_q};
                end
                if (mrsp_rvalid_q && (req_qw == 2'b00) && !pf_active_q) begin
                    cpu_rsp.rvalid = 1'b1;
                    cpu_rsp.rdata  = mrsp_rdata_q;
                    cpu_rsp.ken_n  = mrsp_ken_n_q;
                end
            end

            ST_EVICT_PRE: begin
                if (ev_rd_pend_q) begin
                    data_addr = {active_way_q, evict_set_q, ev_commit ? (ev_rd_idx_q + 2'd1) : ev_rd_idx_q};
                end
            end

            ST_SNP_RD_PRE: begin
                data_addr = {active_way_q, evict_set_q, 2'd0};
            end

            ST_EVICT_RD, ST_SNP_RD, ST_WB_DATA_RD: begin
                data_addr = {active_way_q, evict_set_q, beat_q[1:0] + 2'd1};
            end

            ST_FILL_WR: begin
                if (!fill_is_wb_alloc_q && (req_qw != 2'b00) && !pf_active_q) begin
                    cpu_rsp.rvalid = 1'b1;
                    cpu_rsp.rdata  = lbuf_rdata_q;
                    cpu_rsp.ken_n  = fill_ken_n_q;
                end
                if (!fill_ken_n_q || fill_is_wb_alloc_q) begin
                    data_addr  = {active_way_q, req_set, fill_qw};
                    data_we    = 1'b1;
                    data_be    = 8'hFF;
                    data_wdata = lbuf_rdata_q;
                    if (beat_q == 3'd3) begin
                        tag_addr    = req_set;
                        tag_we      = 4'b0001 << active_way_q;
                        tag_wdata   = req_tag;
                        meta_addr   = req_set[SET_BITS-1:3];
                        valid_we    = 1'b1;
                        valid_wdata = meta_valid_q | meta_bit_mask;
                        dirty_we    = 1'b1;
                        dirty_wdata = fill_is_wb_alloc_q ? (meta_dirty_q | meta_bit_mask) :
                                                           (meta_dirty_q & ~meta_bit_mask);
                        plru_we     = 1'b1;
                    end
                end
            end

            ST_PASS_RD_WT: begin
                if (mrsp_rvalid_q) begin
                    cpu_rsp.rvalid = 1'b1;
                    cpu_rsp.rdata  = mrsp_rdata_q;
                    cpu_rsp.ken_n  = 1'b1;
                end
            end

            ST_PASS_WR, ST_PASS_BWR: begin
                if (pass_wr_chain_rdy) begin
                    cpu_rsp.ready = 1'b1;
                    tag_addr      = cpu_req.addr[5 +: SET_BITS];
                    meta_addr     = cpu_req.addr[8 +: SWEEP_BITS];
                end else if (beat_q == 3'd0 && snp_done_q && snp_clean_hit_q && (req_q.addr[31:5] == snp_addr_q)) begin
                    meta_addr   = snp_set[SET_BITS-1:3];
                    valid_we    = 1'b1;
                    valid_wdata = meta_valid_q & ~meta_bit_mask;
                end
            end

            ST_SNP_TAG, ST_SNP_CMP: begin
                tag_addr  = snp_set;
                meta_addr = snp_set[SET_BITS-1:3];
            end

            ST_SNP_INV: begin
                meta_addr   = snp_set[SET_BITS-1:3];
                valid_we    = 1'b1;
                valid_wdata = meta_valid_q & ~meta_bit_mask;
            end

            ST_SNP_WR: begin
                if (mem_rsp.ready && beat_q == 3'd3) begin
                    meta_addr   = snp_set[SET_BITS-1:3];
                    dirty_we    = 1'b1;
                    dirty_wdata = meta_dirty_q & ~meta_bit_mask;
                    if (snp_inv_q) begin
                        valid_we    = 1'b1;
                        valid_wdata = meta_valid_q & ~meta_bit_mask;
                    end
                end
            end

            ST_WB_RD, ST_WB_LATCH: begin
                meta_addr = sweep_cnt_q;
            end

            ST_WB_CHECK: begin
                meta_addr = sweep_cnt_q;
                if (wb_mask_q == 32'd0) begin
                    valid_we    = 1'b1;
                    valid_wdata = 32'd0;
                    dirty_we    = 1'b1;
                    dirty_wdata = 32'd0;
                    plru_we     = 1'b1;
                    plru_wdata  = 24'd0;
                end else begin
                    tag_addr = {sweep_cnt_q, wb_first_bit[4:2]};
                end
            end

            ST_WB_TAG_WT: begin
                tag_addr  = {sweep_cnt_q, wb_sub_q};
                data_addr = {active_way_q, sweep_cnt_q, wb_sub_q, 2'd0};
            end

            default: ;
        endcase
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            state_q            <= ST_RST_SWEEP;
            data_we_b_q        <= 8'h00;
            sweep_cnt_q        <= '0;
            req_q              <= host_req_idle();
            mem_req_q          <= host_req_idle();
            beat_q             <= 3'd0;
            active_way_q       <= 2'd0;
            for (int b = 0; b < 8; b = b + 1) data_way_q[b] <= 2'd0;
            evict_tag_q        <= '0;
            evict_set_q        <= '0;
            fill_ken_n_q       <= 1'b1;
            fill_is_wb_alloc_q <= 1'b0;
            pend_evict_q       <= 1'b0;
            ev_rd_pend_q       <= 1'b0;
            ev_rd_dval_q       <= 1'b0;
            ev_rd_idx_q        <= 2'd0;
            mrsp_rvalid_q      <= 1'b0;
            mrsp_rdata_q       <= 64'd0;
            mrsp_ken_n_q       <= 1'b1;
            meta_valid_q       <= 32'd0;
            meta_dirty_q       <= 32'd0;
            meta_plru_q        <= 24'd0;
            wb_mask_q          <= 32'd0;
            wb_sub_q           <= 3'd0;
            snp_addr_q         <= '0;
            snp_inv_q          <= 1'b0;
            snp_hold_q         <= 1'b0;
            snp_done_q         <= 1'b0;
            snp_hit_dirty_q    <= 1'b0;
            snp_wb_done_q      <= 1'b0;
            snp_clean_hit_q    <= 1'b0;
            snp_hit_way_q      <= 2'd0;
            cmp_sub_q          <= 3'd0;
            cmp_tag_q          <= '0;
            pf_pend_q          <= 1'b0;
            pf_active_q        <= 1'b0;
            pf_line_q          <= '0;
            pf_last_line_q     <= '0;
            stream_prev_line_q <= '0;
            stream_prev_val_q  <= 1'b0;
        end else begin
            mrsp_rvalid_q <= mem_rsp.rvalid;
            if (mem_rsp.rvalid) begin
                mrsp_rdata_q <= mem_rsp.rdata;
                mrsp_ken_n_q <= mem_rsp.ken_n;
            end
            if (ev_bg_active && ev_rd_pend_q) begin
                if (ev_commit) begin
                    if (ev_rd_idx_q == 2'd3) begin
                        ev_rd_pend_q <= 1'b0;
                        ev_rd_dval_q <= 1'b0;
                    end else begin
                        ev_rd_idx_q  <= ev_rd_idx_q + 2'd1;
                        ev_rd_dval_q <= 1'b1;
                    end
                end else begin
                    ev_rd_dval_q <= 1'b1;
                end
            end
            if (!snoop_req.valid) begin
                snp_hold_q      <= 1'b0;
                snp_done_q      <= 1'b0;
                snp_hit_dirty_q <= 1'b0;
                snp_wb_done_q   <= 1'b0;
                snp_clean_hit_q <= 1'b0;
            end else if (snp_done_q) begin
                snp_hold_q <= 1'b0;
            end else if ((state_q != ST_SNP_TAG) && (state_q != ST_SNP_CMP) &&
                         (state_q != ST_SNP_INV) && (state_q != ST_SNP_RD_PRE) &&
                         (state_q != ST_SNP_RD)  && (state_q != ST_SNP_WR)) begin
                snp_hold_q <= 1'b1;
            end

            data_we_b_q <= 8'h00;
            case (state_q)
                ST_RST_SWEEP: begin
                    if (sweep_cnt_q == SWEEP_BITS'(SWEEP_DEPTH - 1)) begin
                        sweep_cnt_q <= '0;
                        state_q     <= ST_IDLE;
                    end else begin
                        sweep_cnt_q <= sweep_cnt_q + SWEEP_BITS'(1);
                    end
                end

                ST_IDLE: begin
                    beat_q       <= 3'd0;
                    pend_evict_q <= 1'b0;
                    ev_rd_pend_q <= 1'b0;
                    ev_rd_dval_q <= 1'b0;
                    ev_rd_idx_q  <= 2'd0;
                    if (snp_hold_q && snoop_req.valid) begin
                        snp_hold_q <= 1'b0;
                        snp_addr_q <= snoop_req.addr;
                        snp_inv_q  <= snoop_req.inv;
                        cmp_sub_q  <= snoop_req.addr[7:5];
                        cmp_tag_q  <= snoop_req.addr[5 + SET_BITS +: TAG_BITS];
                        if (pf_pend_q && (snoop_req.addr == pf_line_q)) pf_pend_q <= 1'b0;
                        state_q    <= ST_SNP_CMP;
                    end else if (!snp_hold_q && cpu_req.valid) begin
                        pf_active_q <= 1'b0;
                        req_q     <= cpu_req;
                        cmp_sub_q <= cpu_req.addr[7:5];
                        cmp_tag_q <= cpu_req.addr[5 + SET_BITS +: TAG_BITS];
                        if (cpu_req.we && cpu_req.burst4) begin
                            wb_be_q[0] <= cpu_req.be;
                            beat_q     <= 3'd1;
                            state_q    <= ST_RX_BURST;
                        end else if (cpu_req.is_special) begin
                            pf_pend_q         <= 1'b0;
                            stream_prev_val_q <= 1'b0;
                            state_q           <= ST_REQ_DEC;
                        end else if (cpu_bypass) begin
                            mem_req_q       <= cpu_req;
                            mem_req_q.valid <= 1'b1;
                            state_q         <= cpu_req.we ? ST_PASS_WR : ST_PASS_RD_ISS;
                        end else begin
                            mem_req_q       <= cpu_req;
                            mem_req_q.valid <= 1'b0;
                            state_q         <= ST_LOOKUP;
                        end
                    end else if (DOS_ULTIMATE && !snp_hold_q && !snoop_req.valid && pf_pend_q) begin
                        pf_pend_q          <= 1'b0;
                        pf_active_q        <= 1'b1;
                        req_q              <= host_req_idle();
                        req_q.valid        <= 1'b1;
                        req_q.burst4       <= 1'b1;
                        req_q.smiact_n     <= 1'b1;
                        req_q.addr         <= {pf_line_q, 5'b00000};
                        mem_req_q          <= host_req_idle();
                        mem_req_q.burst4   <= 1'b1;
                        mem_req_q.smiact_n <= 1'b1;
                        mem_req_q.addr     <= {pf_line_q, 5'b00000};
                        cmp_sub_q          <= pf_line_q[7:5];
                        cmp_tag_q          <= pf_line_q[5 + SET_BITS +: TAG_BITS];
                        state_q            <= ST_LOOKUP;
                    end
                end

                ST_REQ_DEC: begin
                    mem_req_q       <= req_q;
                    mem_req_q.valid <= 1'b0;
                    if (req_q.is_special && req_q.special_cyc == HOST_SPEC_FLUSH) begin
                        sweep_cnt_q <= '0;
                        state_q     <= ST_FLUSH_SWEEP;
                    end else if (req_q.is_special && req_q.special_cyc == HOST_SPEC_WB) begin
                        sweep_cnt_q <= '0;
                        wb_mask_q   <= 32'd0;
                        state_q     <= ST_WB_RD;
                    end else if (req_bypass) begin
                        mem_req_q.valid <= 1'b1;
                        state_q         <= req_q.we ? ST_PASS_WR : ST_PASS_RD_ISS;
                    end else begin
                        state_q <= ST_LOOKUP;
                    end
                end

                ST_RX_BURST: begin
                    if (cpu_req.valid) begin
                        wb_be_q[beat_q[1:0]] <= cpu_req.be;
                        if (beat_q == 3'd3) begin
                            beat_q           <= 3'd0;
                            mem_req_q        <= req_q;
                            mem_req_q.we     <= 1'b1;
                            mem_req_q.burst4 <= 1'b1;
                            mem_req_q.addr   <= {req_q.addr[31:5], 2'd0, 3'b000};
                            mem_req_q.wdata  <= lbuf_rdata_q;
                            mem_req_q.be     <= wb_be_q[0];
                            if (req_bypass) begin
                                mem_req_q.valid <= 1'b1;
                                state_q         <= ST_PASS_BWR;
                            end else begin
                                mem_req_q.valid <= 1'b0;
                                state_q         <= ST_LOOKUP;
                            end
                        end else begin
                            beat_q <= beat_q + 3'd1;
                        end
                    end
                end

                ST_LOOKUP: begin
                    meta_valid_q <= valid_r_q;
                    meta_dirty_q <= dirty_r_q;
                    meta_plru_q  <= plru_r_q;
                    if (is_hit) begin
                        if (DOS_ULTIMATE && pf_active_q) begin
                            pf_active_q <= 1'b0;
                            state_q     <= ST_IDLE;
                        end else begin
                            active_way_q <= hit_way;
                            for (int b = 0; b < 8; b = b + 1) data_way_q[b] <= hit_way;
                            beat_q       <= 3'd0;
                            if (!req_q.we) begin
                                if (DOS_ULTIMATE && req_q.burst4 && (req_q.addr[31:5] == pf_last_line_q) &&
                                    (req_q.addr[11:5] != 7'h7F)) begin
                                    pf_pend_q <= 1'b1;
                                    pf_line_q <= {req_q.addr[31:12], req_q.addr[11:5] + 7'd1};
                                end
                                state_q <= ST_HIT_RD_PRE;
                            end else begin
                                state_q     <= ST_HIT_WR;
                                data_we_b_q <= req_q.burst4 ? wb_be_q[0] : req_q.be;
                            end
                        end
                    end else begin
                        logic vic_dirty;
                        vic_dirty    = cur_valid[victim_way] && cur_dirty[victim_way];
                        active_way_q <= victim_way;
                        for (int b = 0; b < 8; b = b + 1) data_way_q[b] <= victim_way;
                        evict_set_q  <= req_set;
                        evict_tag_q  <= sel_tag(victim_way, tag_r0_q, tag_r1_q, tag_r2_q, tag_r3_q);
                        beat_q       <= 3'd0;
                        if (!req_q.we && req_q.burst4) begin
                            fill_is_wb_alloc_q  <= 1'b0;
                            pend_evict_q        <= vic_dirty;
                            ev_rd_pend_q        <= vic_dirty;
                            ev_rd_dval_q        <= 1'b0;
                            ev_rd_idx_q         <= 2'd0;
                            mem_req_q.valid     <= 1'b1;
                            mem_req_q.we        <= 1'b0;
                            mem_req_q.burst4    <= 1'b1;
                            mem_req_q.addr[4:0] <= 5'b00000;
                            state_q             <= ST_FILL_ISSUE;
                        end else if (!req_q.we && !req_q.burst4) begin
                            mem_req_q.valid <= 1'b1;
                            state_q         <= ST_PASS_RD_ISS;
                        end else if (req_q.we && req_q.burst4 && req_all_full_be && !vic_dirty) begin
                            fill_is_wb_alloc_q <= 1'b1;
                            state_q            <= ST_FILL_WR;
                            data_we_b_q        <= 8'hFF;
                        end else if (req_q.we && req_q.burst4) begin
                            mem_req_q.valid <= 1'b1;
                            state_q         <= ST_PASS_BWR;
                        end else begin
                            mem_req_q.valid <= 1'b1;
                            state_q         <= ST_PASS_WR;
                        end
                    end
                end

                ST_HIT_RD_PRE: begin
                    beat_q  <= 3'd0;
                    state_q <= ST_HIT_RD;
                end

                ST_HIT_RD: begin
                    if (DOS_ULTIMATE) begin
                        hit_rd_data_q <= data_rdata_q;
                        if ((!req_q.burst4 && beat_q == 3'd1) || beat_q == 3'd4) state_q <= ST_IDLE;
                        else                                                      beat_q  <= beat_q + 3'd1;
                    end else begin
                        if (!req_q.burst4 || beat_q == 3'd3) state_q <= ST_IDLE;
                        else                                 beat_q  <= beat_q + 3'd1;
                    end
                end

                ST_HIT_WR: begin
                    if (!req_q.burst4 || beat_q == 3'd3) state_q <= ST_IDLE;
                    else begin
                        beat_q      <= beat_q + 3'd1;
                        data_we_b_q <= wb_be_q[beat_q[1:0] + 2'd1];
                    end
                end

                ST_FILL_ISSUE: begin
                    if (mem_rsp.ready) begin
                        mem_req_q.valid <= 1'b0;
                        beat_q          <= 3'd0;
                        state_q         <= ST_FILL_WAIT;
                    end
                end

                ST_FILL_WAIT: begin
                    if (mrsp_rvalid_q) begin
                        if (beat_q == 3'd0) begin
                            fill_ken_n_q <= mrsp_ken_n_q;
                            if (mrsp_ken_n_q) begin
                                pend_evict_q <= 1'b0;
                                ev_rd_pend_q <= 1'b0;
                                ev_rd_dval_q <= 1'b0;
                            end
                        end
                        if (beat_q == 3'd3) begin
                            beat_q  <= 3'd0;
                            if (!fill_ken_n_q && ev_rd_pend_q) begin
                                state_q <= ST_EVICT_PRE;
                            end else if (req_qw == 2'd3) begin
                                state_q <= ST_FILL_PRE;
                            end else if (fill_ken_n_q && (req_qw == 2'b00)) begin
                                pf_active_q <= 1'b0;
                                state_q     <= ST_IDLE;
                            end else begin
                                state_q     <= ST_FILL_WR;
                                data_we_b_q <= !fill_ken_n_q ? 8'hFF : 8'h00;
                            end
                        end else begin
                            beat_q <= beat_q + 3'd1;
                        end
                    end
                end

                ST_FILL_PRE: begin
                    beat_q      <= 3'd0;
                    state_q     <= ST_FILL_WR;
                    data_we_b_q <= (!fill_ken_n_q || fill_is_wb_alloc_q) ? 8'hFF : 8'h00;
                end

                ST_EVICT_PRE: begin
                    if (ev_rd_pend_q) begin
                        if (ev_commit && (ev_rd_idx_q == 2'd3)) begin
                            beat_q      <= 3'd0;
                            state_q     <= ST_FILL_WR;
                            data_we_b_q <= (!fill_ken_n_q || fill_is_wb_alloc_q) ? 8'hFF : 8'h00;
                        end
                    end else begin
                        pend_evict_q     <= 1'b0;
                        beat_q           <= 3'd0;
                        mem_req_q        <= host_req_idle();
                        mem_req_q.valid  <= 1'b1;
                        mem_req_q.we     <= 1'b1;
                        mem_req_q.burst4 <= 1'b1;
                        mem_req_q.addr   <= {evict_tag_q, evict_set_q, 2'd0, 3'b000};
                        mem_req_q.wdata  <= lbuf_rdata_q;
                        mem_req_q.be     <= 8'hFF;
                        state_q          <= ST_EVICT_WR;
                    end
                end

                ST_EVICT_RD: begin
                    state_q <= ST_IDLE;
                end

                ST_EVICT_WR: begin
                    if (mem_rsp.ready) begin
                        if (beat_q == 3'd3) begin
                            mem_req_q.valid <= 1'b0;
                            beat_q          <= 3'd0;
                            pf_active_q     <= 1'b0;
                            state_q         <= ST_IDLE;
                        end else begin
                            logic [1:0] nb;
                            nb              = beat_q[1:0] + 2'd1;
                            beat_q          <= beat_q + 3'd1;
                            mem_req_q.addr  <= {evict_tag_q, evict_set_q, nb, 3'b000};
                            mem_req_q.wdata <= lbuf_rdata_q;
                        end
                    end
                end

                ST_FILL_WR: begin
                    if (beat_q == 3'd3) begin
                        beat_q <= 3'd0;
                        if (DOS_ULTIMATE && !fill_is_wb_alloc_q && !fill_ken_n_q) begin
                            if (pf_active_q) begin
                                pf_last_line_q <= req_q.addr[31:5];
                            end else begin
                                if (stream_prev_val_q &&
                                    (req_q.addr[31:12] == stream_prev_line_q[31:12]) &&
                                    (req_q.addr[11:5] == (stream_prev_line_q[11:5] + 7'd1)) &&
                                    (req_q.addr[11:5] != 7'h7F)) begin
                                    pf_pend_q <= 1'b1;
                                    pf_line_q <= {req_q.addr[31:12], req_q.addr[11:5] + 7'd1};
                                end
                                stream_prev_line_q <= req_q.addr[31:5];
                                stream_prev_val_q  <= 1'b1;
                            end
                        end
                        if (pend_evict_q) begin
                            state_q <= ST_EVICT_PRE;
                        end else begin
                            pf_active_q <= 1'b0;
                            state_q     <= ST_IDLE;
                        end
                    end else begin
                        beat_q      <= beat_q + 3'd1;
                        data_we_b_q <= (!fill_ken_n_q || fill_is_wb_alloc_q) ? 8'hFF : 8'h00;
                    end
                end

                ST_PASS_RD_ISS: begin
                    if (mem_rsp.ready) begin
                        mem_req_q.valid <= 1'b0;
                        beat_q          <= 3'd0;
                        state_q         <= ST_PASS_RD_WT;
                    end
                end

                ST_PASS_RD_WT: begin
                    if (mrsp_rvalid_q) begin
                        if (!req_q.burst4 || beat_q == 3'd3) state_q <= ST_IDLE;
                        else                                 beat_q  <= beat_q + 3'd1;
                    end
                end

                ST_PASS_WR: begin
                    if (pass_wr_chain_rdy && cpu_req.valid) begin
                        pf_active_q <= 1'b0;
                        req_q       <= cpu_req;
                        cmp_sub_q   <= cpu_req.addr[7:5];
                        cmp_tag_q   <= cpu_req.addr[5 + SET_BITS +: TAG_BITS];
                        if (cpu_req.we && cpu_req.burst4) begin
                            mem_req_q.valid <= 1'b0;
                            wb_be_q[0]      <= cpu_req.be;
                            beat_q          <= 3'd1;
                            state_q         <= ST_RX_BURST;
                        end else if (cpu_req.is_special) begin
                            mem_req_q.valid   <= 1'b0;
                            pf_pend_q         <= 1'b0;
                            stream_prev_val_q <= 1'b0;
                            state_q           <= ST_REQ_DEC;
                        end else if (cpu_bypass) begin
                            mem_req_q       <= cpu_req;
                            mem_req_q.valid <= 1'b1;
                            state_q         <= cpu_req.we ? ST_PASS_WR : ST_PASS_RD_ISS;
                        end else begin
                            mem_req_q       <= cpu_req;
                            mem_req_q.valid <= 1'b0;
                            state_q         <= ST_LOOKUP;
                        end
                    end else if (mem_rsp.ready) begin
                        mem_req_q.valid <= 1'b0;
                        state_q         <= ST_IDLE;
                    end
                end

                ST_PASS_BWR: begin
                    if (mem_rsp.ready) begin
                        if (beat_q == 3'd3) begin
                            mem_req_q.valid <= 1'b0;
                            beat_q          <= 3'd0;
                            pf_active_q     <= 1'b0;
                            state_q         <= ST_IDLE;
                        end else begin
                            logic [1:0] nb;
                            nb              = beat_q[1:0] + 2'd1;
                            beat_q          <= beat_q + 3'd1;
                            mem_req_q.addr  <= {req_q.addr[31:5], nb, 3'b000};
                            mem_req_q.wdata <= lbuf_rdata_q;
                            mem_req_q.be    <= wb_be_q[nb];
                        end
                    end
                end

                ST_SNP_TAG: begin
                    state_q <= ST_SNP_CMP;
                end

                ST_SNP_CMP: begin
                    meta_valid_q <= valid_r_q;
                    meta_dirty_q <= dirty_r_q;
                    if (is_hit && cur_dirty[hit_way]) begin
                        active_way_q <= hit_way;
                        for (int b = 0; b < 8; b = b + 1) data_way_q[b] <= hit_way;
                        evict_set_q  <= snp_set;
                        evict_tag_q  <= snp_tag;
                        beat_q       <= 3'd0;
                        state_q      <= ST_SNP_RD_PRE;
                    end else if (is_hit && snp_inv_q) begin
                        active_way_q <= hit_way;
                        for (int b = 0; b < 8; b = b + 1) data_way_q[b] <= hit_way;
                        state_q      <= ST_SNP_INV;
                    end else begin
                        snp_done_q      <= 1'b1;
                        snp_hit_dirty_q <= 1'b0;
                        snp_wb_done_q   <= 1'b0;
                        snp_clean_hit_q <= is_hit && !snp_inv_q;
                        snp_hit_way_q   <= hit_way;
                        state_q         <= ST_IDLE;
                    end
                end

                ST_SNP_INV: begin
                    snp_done_q      <= 1'b1;
                    snp_hit_dirty_q <= 1'b0;
                    snp_wb_done_q   <= 1'b0;
                    snp_clean_hit_q <= 1'b0;
                    state_q         <= ST_IDLE;
                end

                ST_SNP_RD_PRE: begin
                    beat_q  <= 3'd0;
                    state_q <= ST_SNP_RD;
                end

                ST_SNP_RD: begin
                    if (beat_q == 3'd3) begin
                        beat_q           <= 3'd0;
                        mem_req_q        <= host_req_idle();
                        mem_req_q.valid  <= 1'b1;
                        mem_req_q.we     <= 1'b1;
                        mem_req_q.burst4 <= 1'b1;
                        mem_req_q.addr   <= {evict_tag_q, evict_set_q, 2'd0, 3'b000};
                        mem_req_q.wdata  <= lbuf_rdata_q;
                        mem_req_q.be     <= 8'hFF;
                        state_q          <= ST_SNP_WR;
                    end else begin
                        beat_q <= beat_q + 3'd1;
                    end
                end

                ST_SNP_WR: begin
                    if (mem_rsp.ready) begin
                        if (beat_q == 3'd3) begin
                            mem_req_q.valid <= 1'b0;
                            beat_q          <= 3'd0;
                            snp_done_q      <= 1'b1;
                            snp_hit_dirty_q <= 1'b1;
                            snp_wb_done_q   <= 1'b1;
                            snp_clean_hit_q <= 1'b0;
                            state_q         <= ST_IDLE;
                        end else begin
                            logic [1:0] nb;
                            nb              = beat_q[1:0] + 2'd1;
                            beat_q          <= beat_q + 3'd1;
                            mem_req_q.addr  <= {evict_tag_q, evict_set_q, nb, 3'b000};
                            mem_req_q.wdata <= lbuf_rdata_q;
                        end
                    end
                end

                ST_FLUSH_SWEEP: begin
                    if (sweep_cnt_q == SWEEP_BITS'(SWEEP_DEPTH - 1)) begin
                        sweep_cnt_q     <= '0;
                        mem_req_q       <= req_q;
                        mem_req_q.valid <= 1'b1;
                        state_q         <= ST_PASS_WR;
                    end else begin
                        sweep_cnt_q <= sweep_cnt_q + SWEEP_BITS'(1);
                    end
                end

                ST_WB_RD: begin
                    state_q <= ST_WB_LATCH;
                end

                ST_WB_LATCH: begin
                    wb_mask_q <= valid_r_q & dirty_r_q;
                    state_q   <= ST_WB_CHECK;
                end

                ST_WB_CHECK: begin
                    if (wb_mask_q == 32'd0) begin
                        if (sweep_cnt_q == SWEEP_BITS'(SWEEP_DEPTH - 1)) begin
                            sweep_cnt_q     <= '0;
                            mem_req_q       <= req_q;
                            mem_req_q.valid <= 1'b1;
                            state_q         <= ST_PASS_WR;
                        end else begin
                            sweep_cnt_q <= sweep_cnt_q + SWEEP_BITS'(1);
                            state_q     <= ST_WB_RD;
                        end
                    end else begin
                        wb_mask_q    <= wb_mask_q & ~(32'd1 << wb_first_bit);
                        wb_sub_q     <= wb_first_bit[4:2];
                        active_way_q <= wb_first_bit[1:0];
                        for (int b = 0; b < 8; b = b + 1) data_way_q[b] <= wb_first_bit[1:0];
                        evict_set_q  <= {sweep_cnt_q, wb_first_bit[4:2]};
                        state_q      <= ST_WB_TAG_WT;
                    end
                end

                ST_WB_TAG_WT: begin
                    evict_tag_q <= sel_tag(active_way_q, tag_r0_q, tag_r1_q, tag_r2_q, tag_r3_q);
                    beat_q      <= 3'd0;
                    state_q     <= ST_WB_DATA_RD;
                end

                ST_WB_DATA_RD: begin
                    if (beat_q == 3'd3) begin
                        beat_q           <= 3'd0;
                        mem_req_q        <= host_req_idle();
                        mem_req_q.valid  <= 1'b1;
                        mem_req_q.we     <= 1'b1;
                        mem_req_q.burst4 <= 1'b1;
                        mem_req_q.addr   <= {evict_tag_q, evict_set_q, 2'd0, 3'b000};
                        mem_req_q.wdata  <= lbuf_rdata_q;
                        mem_req_q.be     <= 8'hFF;
                        state_q          <= ST_WB_DATA_WR;
                    end else begin
                        beat_q <= beat_q + 3'd1;
                    end
                end

                ST_WB_DATA_WR: begin
                    if (mem_rsp.ready) begin
                        if (beat_q == 3'd3) begin
                            mem_req_q.valid <= 1'b0;
                            beat_q          <= 3'd0;
                            state_q         <= ST_WB_CHECK;
                        end else begin
                            logic [1:0] nb;
                            nb              = beat_q[1:0] + 2'd1;
                            beat_q          <= beat_q + 3'd1;
                            mem_req_q.addr  <= {evict_tag_q, evict_set_q, nb, 3'b000};
                            mem_req_q.wdata <= lbuf_rdata_q;
                        end
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

endmodule
