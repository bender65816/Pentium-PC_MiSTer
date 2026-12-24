// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 2-Way 512-Entry 16B Fetch-Chunk Branch Target Buffer (4 M10Ks, Simple Dual-Port),
// Per-Slot 2-Bit Bimodal BHT + Way Directory MLAB, 16B-Straddling Tail Predictor,
// Targeted DMA/Decode Set Invalidation, and Speculative F2/WB 16-Entry MLAB RAS.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module p55c_btb (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        flush_all,

    // Targeted set invalidation (preserves unaffected BTB sets and RAS)
    input  logic        inv_one_en,
    input  logic [7:0]  inv_one_idx,
    input  logic        inv_dma_en,
    input  logic [7:0]  inv_dma_base_idx,

    // F1 lookup
    input  logic        lookup_en,
    input  logic        f2_hold,
    input  logic [31:0] lookup_pc,
    input  logic        lookup_cs_d,
    input  logic        lookup_seq_fall,
    output logic        pred_taken,
    output logic [31:0] pred_target,
    output logic [1:0]  pred_btype,
    output logic [4:0]  pred_end_len,
    output logic [3:0]  pred_br_len,

    // F2B speculative RAS push/pop & D1A BTB-mismatch RAS rollback
    input  logic        spec_call_push,
    input  logic [31:0] spec_call_ret_pc,
    input  logic        spec_ret_pop,
    input  logic        recover_ras_en,
    input  logic [3:0]  recover_ras_tos,
    output logic [3:0]  spec_ras_tos,

    // Cycle-T WB architectural RAS commit & flush restore
    input  logic        wb_flush,
    input  logic        wb_ras_push,
    input  logic        wb_ras_pop,
    input  logic [31:0] wb_ras_ret_pc,
    input  logic [31:0] wb_pre_pc,
    input  logic [31:0] wb_pre_ret_pc,

    // Cycle-T+1 registered WB BTB/BHT resolution update
    input  logic        upd_valid,
    input  logic [31:0] upd_pc,
    input  logic        upd_cs_d,
    input  logic [31:0] upd_target,
    input  logic [31:0] upd_ret_pc,
    input  logic [1:0]  upd_btype,   // 0=JMP, 1=JCC, 2=CALL, 3=RET
    input  logic        upd_taken,
    input  logic        upd_mispred
);

    // 2 ways x 256 sets x 72-bit SDP M10K BTB (4 M10Ks total):
    // {3'd0, epoch[2:0], bht[1:0], is_tail, cs_d, off_or_tail[3:0], len[3:0], btype[1:0], tag[19:0], target[31:0]}
    (* ramstyle = "M10K, no_rw_check" *) logic [71:0] btb_w0 [0:255];
    (* ramstyle = "M10K, no_rw_check" *) logic [71:0] btb_w1 [0:255];
    logic [71:0] btb_r0_raw_q, btb_r1_raw_q;
    logic        byp_w0_q, byp_w1_q;
    logic [71:0] byp_wdata_q;

    // 256 x 24-bit WB Way-Match & BHT Directory MLAB (12 bits/way: {ep3[2:0], is_tail, off[3:0], tag2[1:0], bht[1:0]}).
    // Uses 1-cycle deferred write + combinational bypass for zero fast-corner portaaddr hold paths.
    (* ramstyle = "MLAB, no_rw_check" *) logic [23:0] dir_mlab [0:255];
    logic        dir_wr_en_q;
    logic [7:0]  dir_wr_idx_q;
    logic [23:0] dir_wr_val_q;
    logic [23:0] dir_pre_q;

    // 16-entry x 32-bit MLAB Return Address Stack with speculative F2 TOS + architectural WB TOS + 1-slot victim save.
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ras_ram [0:15];
    logic        ras_wr_en_q;
    logic [3:0]  ras_wr_idx_q;
    logic [31:0] ras_wr_val_q;
    logic [3:0]  spec_ras_tos_q;
    logic [3:0]  arch_ras_tos_q;
    logic        ras_bak_en_q;
    logic [3:0]  ras_bak_idx_q;
    logic [31:0] ras_bak_val_q;

    assign spec_ras_tos = spec_ras_tos_q;

    logic [2:0]  epoch_q;
    logic        sweeping_q;
    logic [7:0]  sweep_idx_q;
    logic [1:0]  dma_inv_cnt_q;
    logic [7:0]  dma_inv_idx_q;
    logic        repl_rr_q;

    // Cycle-T directory pre-read for WB branch (purely from registered CS.base + ex_wb_q EIPs).
    wire [31:0] pre_diff_c    = wb_pre_ret_pc - wb_pre_pc;
    wire [3:0]  pre_len4_c    = (pre_diff_c >= 32'd1 && pre_diff_c <= 32'd15) ? pre_diff_c[3:0] : 4'd0;
    wire        pre_in_16b_c  = (pre_len4_c != 4'd0) && (({1'b0, wb_pre_pc[3:0]} + {1'b0, pre_len4_c}) <= 5'd16);
    wire        pre_is_tail_c = (pre_len4_c >= 4'd2) && !pre_in_16b_c && (wb_pre_ret_pc[3:0] != 4'd0);
    wire [31:0] pre_tail_pc_c = wb_pre_ret_pc - 32'd1;
    wire [7:0]  pre_set_c     = pre_is_tail_c ? pre_tail_pc_c[11:4] : wb_pre_pc[11:4];

    // Cycle-T+1 registered WB update geometry & way selection.
    wire [31:0] upd_diff_c    = upd_ret_pc - upd_pc;
    wire [3:0]  upd_len4_c    = (upd_diff_c >= 32'd1 && upd_diff_c <= 32'd15) ? upd_diff_c[3:0] : 4'd0;
    wire        upd_in_16b_c  = (upd_len4_c != 4'd0) && (({1'b0, upd_pc[3:0]} + {1'b0, upd_len4_c}) <= 5'd16);
    wire        upd_is_tail_c = (upd_len4_c >= 4'd2) && !upd_in_16b_c && (upd_ret_pc[3:0] != 4'd0);
    wire        upd_ok_c      = upd_in_16b_c || upd_is_tail_c;
    wire [31:0] upd_tail_pc_c = upd_ret_pc - 32'd1;
    wire [7:0]  upd_set_c     = upd_is_tail_c ? upd_tail_pc_c[11:4] : upd_pc[11:4];
    wire [19:0] upd_tag_c     = upd_is_tail_c ? upd_tail_pc_c[31:12] : upd_pc[31:12];
    wire [3:0]  upd_off_c     = upd_is_tail_c ? upd_ret_pc[3:0] : upd_pc[3:0];

    wire [7:0]  f1_idx        = lookup_pc[11:4];
    wire [23:0] dir_pre_raw_c = (dir_wr_en_q && (dir_wr_idx_q == pre_set_c)) ? dir_wr_val_q : dir_mlab[pre_set_c];
    wire [23:0] dir_upd_c     = (dir_wr_en_q && (dir_wr_idx_q == upd_set_c)) ? dir_wr_val_q : dir_pre_q;

    wire [11:0] d0 = dir_upd_c[11:0];
    wire [11:0] d1 = dir_upd_c[23:12];
    wire        w0_val_c   = (d0[11:9] == epoch_q) && (epoch_q != 3'd0);
    wire        w1_val_c   = (d1[11:9] == epoch_q) && (epoch_q != 3'd0);
    wire        w0_match_c = w0_val_c && (d0[8] == upd_is_tail_c) && (d0[7:4] == upd_off_c) && (d0[3:2] == upd_tag_c[1:0]);
    wire        w1_match_c = w1_val_c && (d1[8] == upd_is_tail_c) && (d1[7:4] == upd_off_c) && (d1[3:2] == upd_tag_c[1:0]);

    logic       upd_do_wr_c;
    logic       upd_way_c;
    logic [1:0] upd_bht_c;

    always_comb begin
        logic [1:0] old_bht;
        old_bht     = 2'b11;
        upd_do_wr_c = 1'b0;
        upd_way_c   = 1'b0;
        upd_bht_c   = 2'b11;

        if (upd_valid && upd_ok_c) begin
            if (w0_match_c || w1_match_c) begin
                upd_do_wr_c = 1'b1;
                upd_way_c   = w1_match_c && !w0_match_c;
                old_bht     = upd_way_c ? d1[1:0] : d0[1:0];
                if (upd_btype == 2'd1) begin
                    if (upd_taken) upd_bht_c = (old_bht != 2'b11) ? (old_bht + 2'b01) : 2'b11;
                    else           upd_bht_c = (old_bht != 2'b00) ? (old_bht - 2'b01) : 2'b00;
                end else begin
                    upd_bht_c = 2'b11;
                end
            end else if (upd_taken) begin
                upd_do_wr_c = 1'b1;
                upd_bht_c   = (upd_btype == 2'd1) ? 2'b10 : 2'b11;
                if (!w0_val_c)                           upd_way_c = 1'b0;
                else if (!w1_val_c)                      upd_way_c = 1'b1;
                else if (!d0[1] && d1[1])                upd_way_c = 1'b0;
                else if (!d1[1] && d0[1])                upd_way_c = 1'b1;
                else                                     upd_way_c = repl_rr_q;
            end
        end
    end

    wire        clr_both_c  = sweeping_q || inv_one_en || (dma_inv_cnt_q != 2'd0);
    wire [7:0]  clr_idx_c   = sweeping_q    ? sweep_idx_q :
                              inv_one_en    ? inv_one_idx : dma_inv_idx_q;
    wire        btb_we0_c   = clr_both_c || (upd_do_wr_c && !upd_way_c);
    wire        btb_we1_c   = clr_both_c || (upd_do_wr_c &&  upd_way_c);
    wire [7:0]  btb_waddr_c = clr_both_c ? clr_idx_c : upd_set_c;
    wire [71:0] btb_wdata_c = clr_both_c ? 72'd0 :
                              {3'd0, epoch_q, upd_bht_c, upd_is_tail_c, upd_cs_d,
                               upd_off_c, upd_len4_c, upd_btype, upd_tag_c, upd_target};
    wire [11:0] upd_dir12_c = {epoch_q, upd_is_tail_c, upd_off_c, upd_tag_c[1:0], upd_bht_c};
    wire [23:0] dir_wval_c  = clr_both_c ? 24'd0 :
                              (upd_way_c ? {upd_dir12_c, d0} : {d1, upd_dir12_c});

    wire [31:0] ras_rd_val  = (ras_wr_en_q && (ras_wr_idx_q == spec_ras_tos_q)) ? ras_wr_val_q : ras_ram[spec_ras_tos_q];

    logic        f2_en_q;
    logic [7:0]  f2_idx_q;
    logic [19:0] f2_tag_q;
    logic [3:0]  f2_off_q;
    logic        f2_cs_d_q;
    logic        f2_seq_fall_q;
    logic [2:0]  f2_epoch_q;
    logic [31:0] f2_ras_top_q;

    wire [7:0]  btb_raddr_c   = f2_hold ? f2_idx_q : f1_idx;

    // Reset-free Simple Dual-Port M10Ks + 1-cycle deferred MLAB writes.
    always_ff @(posedge clk_cpu) begin
        if (btb_we0_c) btb_w0[btb_waddr_c] <= btb_wdata_c;
        if (btb_we1_c) btb_w1[btb_waddr_c] <= btb_wdata_c;
        btb_r0_raw_q <= btb_w0[btb_raddr_c];
        btb_r1_raw_q <= btb_w1[btb_raddr_c];
        byp_w0_q     <= btb_we0_c && (btb_waddr_c == btb_raddr_c);
        byp_w1_q     <= btb_we1_c && (btb_waddr_c == btb_raddr_c);
        byp_wdata_q  <= btb_wdata_c;

        if (dir_wr_en_q) dir_mlab[dir_wr_idx_q] <= dir_wr_val_q;
        dir_pre_q <= dir_pre_raw_c;

        if (ras_wr_en_q) ras_ram[ras_wr_idx_q] <= ras_wr_val_q;
    end

    wire [3:0] arch_ras_next_c = wb_ras_push ? (arch_ras_tos_q + 4'd1) :
                                 wb_ras_pop  ? (arch_ras_tos_q - 4'd1) : arch_ras_tos_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            epoch_q        <= 3'd1;
            sweeping_q     <= 1'b1;
            sweep_idx_q    <= 8'd0;
            dma_inv_cnt_q  <= 2'd0;
            dma_inv_idx_q  <= 8'd0;
            repl_rr_q      <= 1'b0;
            spec_ras_tos_q <= 4'd0;
            arch_ras_tos_q <= 4'd0;
            ras_bak_en_q   <= 1'b0;
            ras_bak_idx_q  <= 4'd0;
            ras_bak_val_q  <= 32'd0;
            f2_en_q        <= 1'b0;
            f2_idx_q       <= 8'd0;
            f2_tag_q       <= 20'd0;
            f2_off_q       <= 4'd0;
            f2_cs_d_q      <= 1'b0;
            f2_seq_fall_q  <= 1'b0;
            f2_epoch_q     <= 3'd1;
            f2_ras_top_q   <= 32'd0;
            dir_wr_en_q    <= 1'b0;
            dir_wr_idx_q   <= 8'd0;
            dir_wr_val_q   <= 24'd0;
            ras_wr_en_q    <= 1'b0;
            ras_wr_idx_q   <= 4'd0;
            ras_wr_val_q   <= 32'd0;
        end else begin
            dir_wr_en_q <= 1'b0;
            ras_wr_en_q <= 1'b0;

            if (inv_dma_en) begin
                dma_inv_cnt_q <= 2'd3;
                dma_inv_idx_q <= inv_dma_base_idx;
            end else if (!sweeping_q && !inv_one_en && (dma_inv_cnt_q != 2'd0)) begin
                dma_inv_cnt_q <= dma_inv_cnt_q - 2'd1;
                dma_inv_idx_q <= dma_inv_idx_q + 8'd1;
            end

            // Architectural + speculative RAS management (survives targeted set invalidations).
            arch_ras_tos_q <= arch_ras_next_c;
            if (flush_all) begin
                spec_ras_tos_q <= 4'd0;
                arch_ras_tos_q <= 4'd0;
                ras_bak_en_q   <= 1'b0;
            end else if (wb_flush) begin
                spec_ras_tos_q <= arch_ras_next_c;
                if (wb_ras_push) begin
                    ras_wr_en_q  <= 1'b1;
                    ras_wr_idx_q <= arch_ras_next_c;
                    ras_wr_val_q <= wb_ras_ret_pc;
                    ras_bak_en_q <= 1'b0;
                end else if (ras_bak_en_q && !wb_ras_pop && (ras_bak_idx_q == arch_ras_next_c)) begin
                    ras_wr_en_q  <= 1'b1;
                    ras_wr_idx_q <= ras_bak_idx_q;
                    ras_wr_val_q <= ras_bak_val_q;
                    ras_bak_en_q <= 1'b0;
                end else begin
                    ras_bak_en_q <= 1'b0;
                end
            end else if (recover_ras_en) begin
                spec_ras_tos_q <= recover_ras_tos;
                if (ras_bak_en_q && (ras_bak_idx_q == recover_ras_tos)) begin
                    ras_wr_en_q  <= 1'b1;
                    ras_wr_idx_q <= ras_bak_idx_q;
                    ras_wr_val_q <= ras_bak_val_q;
                    ras_bak_en_q <= 1'b0;
                end
            end else begin
                if (wb_ras_pop && ras_bak_en_q && (ras_bak_idx_q == arch_ras_tos_q)) begin
                    ras_bak_en_q <= 1'b0;
                end
                if (spec_call_push) begin
                    spec_ras_tos_q <= spec_ras_tos_q + 4'd1;
                    ras_wr_en_q    <= 1'b1;
                    ras_wr_idx_q   <= spec_ras_tos_q + 4'd1;
                    ras_wr_val_q   <= spec_call_ret_pc;
                end else if (spec_ret_pop) begin
                    spec_ras_tos_q <= spec_ras_tos_q - 4'd1;
                    if (!ras_bak_en_q || (spec_ras_tos_q >= ras_bak_idx_q)) begin
                        ras_bak_en_q  <= 1'b1;
                        ras_bak_idx_q <= spec_ras_tos_q;
                        ras_bak_val_q <= f2_ras_top_q;
                    end
                end
            end

            // BTB epoch / sweep / directory update & F1->F2 pipeline latch.
            if (sweeping_q) begin
                f2_en_q      <= 1'b0;
                dir_wr_en_q  <= 1'b1;
                dir_wr_idx_q <= sweep_idx_q;
                dir_wr_val_q <= 24'd0;
                if (sweep_idx_q == 8'd255) begin
                    sweeping_q  <= 1'b0;
                    sweep_idx_q <= 8'd0;
                    epoch_q     <= 3'd1;
                end else begin
                    sweep_idx_q <= sweep_idx_q + 8'd1;
                end
            end else if (flush_all) begin
                f2_en_q <= 1'b0;
                if (epoch_q == 3'd7) begin
                    sweeping_q  <= 1'b1;
                    sweep_idx_q <= 8'd0;
                end else begin
                    epoch_q <= epoch_q + 3'd1;
                end
            end else begin
                if (wb_flush || recover_ras_en) begin
                    f2_en_q <= 1'b0;
                end else if (!f2_hold) begin
                    f2_en_q       <= lookup_en;
                    f2_idx_q      <= f1_idx;
                    f2_tag_q      <= lookup_pc[31:12];
                    f2_off_q      <= lookup_pc[3:0];
                    f2_cs_d_q     <= lookup_cs_d;
                    f2_seq_fall_q <= lookup_seq_fall;
                    f2_epoch_q    <= epoch_q;
                    f2_ras_top_q  <= ras_rd_val;
                end

                if (clr_both_c || upd_do_wr_c) begin
                    dir_wr_en_q  <= 1'b1;
                    dir_wr_idx_q <= btb_waddr_c;
                    dir_wr_val_q <= dir_wval_c;
                end
                if (upd_do_wr_c && !w0_match_c && !w1_match_c) begin
                    repl_rr_q <= ~upd_way_c;
                end
            end
        end
    end

    wire [71:0] w0_q = byp_w0_q ? byp_wdata_q : btb_r0_raw_q;
    wire [71:0] w1_q = byp_w1_q ? byp_wdata_q : btb_r1_raw_q;

    // Way 0 unpack & match
    wire [2:0]  w0_ep      = w0_q[68:66];
    wire [1:0]  w0_bht     = w0_q[65:64];
    wire        w0_tail    = w0_q[63];
    wire        w0_csd     = w0_q[62];
    wire [3:0]  w0_off     = w0_q[61:58];
    wire [3:0]  w0_len     = w0_q[57:54];
    wire [1:0]  w0_btp     = w0_q[53:52];
    wire [19:0] w0_tag     = w0_q[51:32];
    wire [31:0] w0_tgt     = w0_q[31:0];
    wire        w0_pos_ok  = w0_tail ? ((f2_off_q == 4'd0) && f2_seq_fall_q && (w0_off != 4'd0) && (w0_off < w0_len))
                                     : ((w0_off >= f2_off_q) && (({1'b0, w0_off} + {1'b0, w0_len}) <= 5'd16));
    wire        w0_hit     = f2_en_q && !sweeping_q && (w0_ep == f2_epoch_q) && (w0_csd == f2_cs_d_q) &&
                             (w0_len != 4'd0) && (w0_tag == f2_tag_q) && w0_pos_ok;
    wire        w0_tkn     = w0_hit && ((w0_btp == 2'd1) ? w0_bht[1] : 1'b1);
    wire [4:0]  w0_end_len = w0_tail ? {1'b0, w0_off} : (({1'b0, w0_off} + {1'b0, w0_len}) - {1'b0, f2_off_q});
    wire [4:0]  w0_ord_key = w0_tail ? {1'b0, w0_off} : (5'd16 + {1'b0, w0_off});

    // Way 1 unpack & match
    wire [2:0]  w1_ep      = w1_q[68:66];
    wire [1:0]  w1_bht     = w1_q[65:64];
    wire        w1_tail    = w1_q[63];
    wire        w1_csd     = w1_q[62];
    wire [3:0]  w1_off     = w1_q[61:58];
    wire [3:0]  w1_len     = w1_q[57:54];
    wire [1:0]  w1_btp     = w1_q[53:52];
    wire [19:0] w1_tag     = w1_q[51:32];
    wire [31:0] w1_tgt     = w1_q[31:0];
    wire        w1_pos_ok  = w1_tail ? ((f2_off_q == 4'd0) && f2_seq_fall_q && (w1_off != 4'd0) && (w1_off < w1_len))
                                     : ((w1_off >= f2_off_q) && (({1'b0, w1_off} + {1'b0, w1_len}) <= 5'd16));
    wire        w1_hit     = f2_en_q && !sweeping_q && (w1_ep == f2_epoch_q) && (w1_csd == f2_cs_d_q) &&
                             (w1_len != 4'd0) && (w1_tag == f2_tag_q) && w1_pos_ok;
    wire        w1_tkn     = w1_hit && ((w1_btp == 2'd1) ? w1_bht[1] : 1'b1);
    wire [4:0]  w1_end_len = w1_tail ? {1'b0, w1_off} : (({1'b0, w1_off} + {1'b0, w1_len}) - {1'b0, f2_off_q});
    wire [4:0]  w1_ord_key = w1_tail ? {1'b0, w1_off} : (5'd16 + {1'b0, w1_off});

    // Select earliest predicted-taken branch in the 16B fetch chunk.
    wire        use_w1_c   = w1_tkn && (!w0_tkn || (w1_ord_key < w0_ord_key));

    always_comb begin
        pred_taken   = w0_tkn || w1_tkn;
        pred_btype   = use_w1_c ? w1_btp     : w0_btp;
        pred_br_len  = use_w1_c ? w1_len     : w0_len;
        pred_end_len = use_w1_c ? w1_end_len : w0_end_len;
        if (use_w1_c) begin
            pred_target = (w1_btp == 2'd3) ? f2_ras_top_q : w1_tgt;
        end else begin
            pred_target = (w0_btp == 2'd3) ? f2_ras_top_q : w0_tgt;
        end
    end

endmodule
