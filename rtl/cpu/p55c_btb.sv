// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 2-Way 512-Entry 16B Fetch-Chunk Branch Target Buffer (4 M10Ks, Simple Dual-Port),
// Synchronous M10K Way/BHT Directory (1 M10K), 16B-Straddling Tail Predictor,
// Targeted DMA/Decode Set Invalidation, and Speculative F2/WB 16-Entry MLAB RAS.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module p55c_btb #(
    parameter int ENTRIES = 512
) (
    input  logic                 clk_cpu,
    input  logic                 rst,
    input  logic                 flush_all,

    // Targeted set invalidation (preserves unaffected BTB sets and RAS)
    input  logic                 inv_one_en,
    input  logic [$clog2(ENTRIES/2)-1:0] inv_one_idx,
    input  logic                 inv_dma_en,
    input  logic [$clog2(ENTRIES/2)-1:0] inv_dma_base_idx,
    output logic                 dma_busy,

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

    // Cycle-T+1 registered WB BTB/BHT resolution update (2-stage M10K read->write)
    input  logic        upd_valid,
    input  logic [31:0] upd_pc,
    input  logic        upd_cs_d,
    input  logic [31:0] upd_target,
    input  logic [3:0]  upd_len4,
    input  logic [1:0]  upd_btype,   // 0=JMP, 1=JCC, 2=CALL, 3=RET
    input  logic        upd_taken,
    input  logic        upd_mispred
);

    localparam int SETS     = ENTRIES / 2;
    localparam int IDX_BITS = $clog2(SETS);
    localparam bit BIG_BTB  = (ENTRIES > 512);
    localparam int DIR_HALF = BIG_BTB ? 10 : 12;
    localparam int DIR_W    = DIR_HALF * 2;

    // 2 ways x SETS x 72-bit SDP M10K BTB (4 M10Ks @ 512 entries, 8 M10Ks @ 1024 entries):
    // {end4[3:0], epoch[1:0], bht[1:0], is_tail, cs_d, off_or_tail[3:0], len[3:0], btype[1:0], tag[19:0], target_eip[31:0]}
    (* ramstyle = "M10K, no_rw_check" *) logic [71:0] btb_w0 [0:SETS-1];
    (* ramstyle = "M10K, no_rw_check" *) logic [71:0] btb_w1 [0:SETS-1];
    logic [71:0] btb_r0_raw_q, btb_r1_raw_q;
    logic        byp_conflict_q;

    // SETS x DIR_W SDP M10K Way-Match & BHT Directory (1 M10K at both 256x24 and 512x20!).
    (* ramstyle = "M10K, no_rw_check" *) logic [DIR_W-1:0] dir_ram [0:SETS-1];
    logic [DIR_W-1:0] dir_rd_raw_q;
    logic             dir_byp_en_q;
    logic [DIR_W-1:0] dir_byp_val_q;

    // 16-entry x 32-bit MLAB Return Address Stack with registered read address (OUTCLOCK) & 1-slot victim backup.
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

    logic [1:0]          epoch_q;
    logic                sweeping_q;
    logic [IDX_BITS-1:0] sweep_idx_q;
    logic [2:0]          dma_inv_cnt_q;
    logic [IDX_BITS-1:0] dma_inv_idx_q;
    logic                repl_rr_q;

    assign dma_busy = (dma_inv_cnt_q != 3'd0);

    // Stage U1 (Cycle T+1): decode branch geometry & launch synchronous dir_ram M10K read.
    wire [4:0]          u1_end5_c    = {1'b0, upd_pc[3:0]} + {1'b0, upd_len4};
    wire                u1_in_16b_c  = (upd_len4 != 4'd0) && (u1_end5_c <= 5'd16);
    wire                u1_is_tail_c = (upd_len4 >= 4'd2) && (u1_end5_c > 5'd16);
    wire                u1_ok_c      = u1_in_16b_c || u1_is_tail_c;
    wire [27:0]         u1_tail_ln_c = upd_pc[31:4] + 28'd1;
    wire [IDX_BITS-1:0] u1_set_c     = u1_is_tail_c ? u1_tail_ln_c[IDX_BITS-1:0] : upd_pc[4 +: IDX_BITS];
    wire [19:0]         u1_tag_c     = u1_is_tail_c ? u1_tail_ln_c[27:8]         : upd_pc[31:12];
    wire [3:0]          u1_off_c     = u1_is_tail_c ? u1_end5_c[3:0]             : upd_pc[3:0];
    wire [3:0]          u1_end4_c    = u1_end5_c[3:0];

    // Stage U2 (Cycle T+2): registered branch update fields aligned with dir_rd_raw_q.
    logic                u2_valid_q;
    logic [IDX_BITS-1:0] u2_set_q;
    logic [19:0]         u2_tag_q;
    logic [3:0]          u2_off_q;
    logic [3:0]          u2_end4_q;
    logic [3:0]          u2_len4_q;
    logic                u2_is_tail_q;
    logic                u2_cs_d_q;
    logic [31:0]         u2_target_q;
    logic [1:0]          u2_btype_q;
    logic                u2_taken_q;

    // Stage U3 (Cycle T+3): registered M10K write stage decoupling dir_ram readout from M10K write setup.
    logic                u3_we0_q;
    logic                u3_we1_q;
    logic                u3_dir_we_q;
    logic [IDX_BITS-1:0] u3_waddr_q;
    logic [71:0]         u3_wdata_q;
    logic [DIR_W-1:0]    u3_dir_wval_q;

    wire [DIR_W-1:0]    dir_upd_c = (u3_dir_we_q && (u3_waddr_q == u2_set_q)) ? u3_dir_wval_q :
                                    (dir_byp_en_q ? dir_byp_val_q : dir_rd_raw_q);
    wire [DIR_HALF-1:0] d0        = dir_upd_c[0        +: DIR_HALF];
    wire [DIR_HALF-1:0] d1        = dir_upd_c[DIR_HALF +: DIR_HALF];
    logic               w0_val_c, w1_val_c, w0_match_c, w1_match_c;
    generate
        if (!BIG_BTB) begin : gen_dir_256
            assign w0_val_c   = (d0[10:9] == epoch_q) && (epoch_q != 2'd0);
            assign w1_val_c   = (d1[10:9] == epoch_q) && (epoch_q != 2'd0);
            assign w0_match_c = w0_val_c && (d0[8] == u2_is_tail_q) && (d0[7:4] == u2_off_q) && (d0[3:2] == u2_tag_q[1:0]);
            assign w1_match_c = w1_val_c && (d1[8] == u2_is_tail_q) && (d1[7:4] == u2_off_q) && (d1[3:2] == u2_tag_q[1:0]);
        end else begin : gen_dir_512
            assign w0_val_c   = (d0[9:8] == epoch_q) && (epoch_q != 2'd0);
            assign w1_val_c   = (d1[9:8] == epoch_q) && (epoch_q != 2'd0);
            assign w0_match_c = w0_val_c && (d0[7] == u2_is_tail_q) && (d0[6:3] == u2_off_q) && (d0[2] == u2_tag_q[1]);
            assign w1_match_c = w1_val_c && (d1[7] == u2_is_tail_q) && (d1[6:3] == u2_off_q) && (d1[2] == u2_tag_q[1]);
        end
    endgenerate

    logic       upd_do_wr_c;
    logic       upd_way_c;
    logic [1:0] upd_bht_c;

    always_comb begin
        logic [1:0] old_bht;
        old_bht     = 2'b11;
        upd_do_wr_c = 1'b0;
        upd_way_c   = 1'b0;
        upd_bht_c   = 2'b11;

        if (u2_valid_q) begin
            if (w0_match_c || w1_match_c) begin
                upd_do_wr_c = 1'b1;
                upd_way_c   = w1_match_c && !w0_match_c;
                old_bht     = upd_way_c ? d1[1:0] : d0[1:0];
                if (u2_btype_q == 2'd1) begin
                    if (u2_taken_q) upd_bht_c = (old_bht != 2'b11) ? (old_bht + 2'b01) : 2'b11;
                    else            upd_bht_c = (old_bht != 2'b00) ? (old_bht - 2'b01) : 2'b00;
                end else begin
                    upd_bht_c = 2'b11;
                end
            end else if (u2_taken_q) begin
                upd_do_wr_c = 1'b1;
                upd_bht_c   = (u2_btype_q == 2'd1) ? 2'b10 : 2'b11;
                if (!w0_val_c)            upd_way_c = 1'b0;
                else if (!w1_val_c)       upd_way_c = 1'b1;
                else if (!d0[1] && d1[1]) upd_way_c = 1'b0;
                else if (!d1[1] && d0[1]) upd_way_c = 1'b1;
                else                      upd_way_c = repl_rr_q;
            end
        end
    end

    wire                clr_both_c    = sweeping_q || inv_one_en || (dma_inv_cnt_q != 3'd0);
    wire [IDX_BITS-1:0] clr_idx_c     = sweeping_q ? sweep_idx_q :
                                        inv_one_en ? inv_one_idx : dma_inv_idx_q;
    wire [71:0]         u2_wdata_c    = {u2_end4_q, epoch_q, upd_bht_c, u2_is_tail_q, u2_cs_d_q,
                                         u2_off_q, u2_len4_q, u2_btype_q, u2_tag_q, u2_target_q};
    logic [DIR_HALF-1:0] upd_dir_half_c;
    generate
        if (!BIG_BTB) begin : gen_upd_dir_256
            assign upd_dir_half_c = {1'b0, epoch_q, u2_is_tail_q, u2_off_q, u2_tag_q[1:0], upd_bht_c};
        end else begin : gen_upd_dir_512
            assign upd_dir_half_c = {epoch_q, u2_is_tail_q, u2_off_q, u2_tag_q[1], upd_bht_c};
        end
    endgenerate
    wire [DIR_W-1:0]    u2_dir_wval_c = upd_way_c ? {upd_dir_half_c, d0} : {d1, upd_dir_half_c};

    wire                btb_we0_c     = clr_both_c || u3_we0_q;
    wire                btb_we1_c     = clr_both_c || u3_we1_q;
    wire                dir_we_c      = clr_both_c || u3_dir_we_q;
    wire [IDX_BITS-1:0] btb_waddr_c   = clr_both_c ? clr_idx_c : u3_waddr_q;
    wire [71:0]         btb_wdata_c   = clr_both_c ? 72'd0     : u3_wdata_q;
    wire [DIR_W-1:0]    dir_wval_c    = clr_both_c ? '0        : u3_dir_wval_q;

    wire [IDX_BITS-1:0] f1_idx      = lookup_pc[4 +: IDX_BITS];
    wire [31:0]         ras_rd_val  = (ras_wr_en_q && (ras_wr_idx_q == spec_ras_tos_q)) ? ras_wr_val_q : ras_ram[spec_ras_tos_q];

    logic                f2_en_q;
    logic [IDX_BITS-1:0] f2_idx_q;
    logic [19:0]         f2_tag_q;
    logic [3:0]          f2_off_q;
    logic                f2_cs_d_q;
    logic                f2_seq_fall_q;
    logic [1:0]          f2_epoch_q;
    logic [31:0]         f2_ras_top_q;

    wire [IDX_BITS-1:0] btb_raddr_c = f2_en_q ? f2_idx_q : f1_idx;

    // Reset-free Simple Dual-Port M10Ks + registered-read MLAB RAS.
    always_ff @(posedge clk_cpu) begin
        if (btb_we0_c) btb_w0[btb_waddr_c] <= btb_wdata_c;
        if (btb_we1_c) btb_w1[btb_waddr_c] <= btb_wdata_c;
        btb_r0_raw_q   <= btb_w0[btb_raddr_c];
        btb_r1_raw_q   <= btb_w1[btb_raddr_c];
        byp_conflict_q <= (btb_we0_c || btb_we1_c) && (btb_waddr_c == btb_raddr_c);

        if (dir_we_c) dir_ram[btb_waddr_c] <= dir_wval_c;
        dir_rd_raw_q  <= dir_ram[u1_set_c];
        dir_byp_en_q  <= dir_we_c && (btb_waddr_c == u1_set_c);
        dir_byp_val_q <= dir_wval_c;

        if (ras_wr_en_q) ras_ram[ras_wr_idx_q] <= ras_wr_val_q;
    end

    wire [3:0] arch_ras_next_c = wb_ras_push ? (arch_ras_tos_q + 4'd1) :
                                 wb_ras_pop  ? (arch_ras_tos_q - 4'd1) : arch_ras_tos_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            epoch_q        <= 2'd1;
            sweeping_q     <= 1'b1;
            sweep_idx_q    <= '0;
            dma_inv_cnt_q  <= 3'd0;
            dma_inv_idx_q  <= '0;
            repl_rr_q      <= 1'b0;
            spec_ras_tos_q <= 4'd0;
            arch_ras_tos_q <= 4'd0;
            ras_bak_en_q   <= 1'b0;
            ras_bak_idx_q  <= 4'd0;
            ras_bak_val_q  <= 32'd0;
            f2_en_q        <= 1'b0;
            f2_idx_q       <= '0;
            f2_tag_q       <= 20'd0;
            f2_off_q       <= 4'd0;
            f2_cs_d_q      <= 1'b0;
            f2_seq_fall_q  <= 1'b0;
            f2_epoch_q     <= 2'd1;
            f2_ras_top_q   <= 32'd0;
            ras_wr_en_q    <= 1'b0;
            ras_wr_idx_q   <= 4'd0;
            ras_wr_val_q   <= 32'd0;
            u2_valid_q     <= 1'b0;
            u2_set_q       <= '0;
            u2_tag_q       <= 20'd0;
            u2_off_q       <= 4'd0;
            u2_end4_q      <= 4'd0;
            u2_len4_q      <= 4'd0;
            u2_is_tail_q   <= 1'b0;
            u2_cs_d_q      <= 1'b0;
            u2_target_q    <= 32'd0;
            u2_btype_q     <= 2'd0;
            u2_taken_q     <= 1'b0;
            u3_we0_q       <= 1'b0;
            u3_we1_q       <= 1'b0;
            u3_dir_we_q    <= 1'b0;
            u3_waddr_q     <= '0;
            u3_wdata_q     <= 72'd0;
            u3_dir_wval_q  <= '0;
        end else begin
            ras_wr_en_q <= 1'b0;

            if (sweeping_q || flush_all) begin
                dma_inv_cnt_q <= 3'd0;
            end else if (inv_dma_en) begin
                dma_inv_cnt_q <= BIG_BTB ? 3'd6 : 3'd3;
                dma_inv_idx_q <= BIG_BTB ? {1'b0, inv_dma_base_idx[IDX_BITS-2:0]} : inv_dma_base_idx;
            end else if (!inv_one_en && (dma_inv_cnt_q != 3'd0)) begin
                dma_inv_cnt_q <= dma_inv_cnt_q - 3'd1;
                dma_inv_idx_q <= dma_inv_idx_q + ((BIG_BTB && (dma_inv_cnt_q == 3'd4)) ? IDX_BITS'(254) : IDX_BITS'(1));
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

            // BTB epoch / sweep / U1->U2->U3 pipeline & F1->F2 pipeline latch.
            if (sweeping_q) begin
                f2_en_q     <= 1'b0;
                u2_valid_q  <= 1'b0;
                u3_we0_q    <= 1'b0;
                u3_we1_q    <= 1'b0;
                u3_dir_we_q <= 1'b0;
                if (sweep_idx_q == IDX_BITS'(SETS - 1)) begin
                    sweeping_q  <= 1'b0;
                    sweep_idx_q <= '0;
                    epoch_q     <= 2'd1;
                end else begin
                    sweep_idx_q <= sweep_idx_q + IDX_BITS'(1);
                end
            end else if (flush_all) begin
                f2_en_q     <= 1'b0;
                u2_valid_q  <= 1'b0;
                u3_we0_q    <= 1'b0;
                u3_we1_q    <= 1'b0;
                u3_dir_we_q <= 1'b0;
                if (epoch_q == 2'd3) begin
                    sweeping_q  <= 1'b1;
                    sweep_idx_q <= '0;
                end else begin
                    epoch_q <= epoch_q + 2'd1;
                end
            end else begin
                if (wb_flush || recover_ras_en) begin
                    f2_en_q <= 1'b0;
                end else if (lookup_en) begin
                    f2_en_q       <= 1'b1;
                    f2_idx_q      <= f1_idx;
                    f2_tag_q      <= lookup_pc[31:12];
                    f2_off_q      <= lookup_pc[3:0];
                    f2_cs_d_q     <= lookup_cs_d;
                    f2_seq_fall_q <= lookup_seq_fall;
                    f2_epoch_q    <= epoch_q;
                    f2_ras_top_q  <= ras_rd_val;
                end else if (!f2_hold) begin
                    f2_en_q       <= 1'b0;
                end

                u2_valid_q   <= upd_valid && u1_ok_c;
                u2_set_q     <= u1_set_c;
                u2_tag_q     <= u1_tag_c;
                u2_off_q     <= u1_off_c;
                u2_end4_q    <= u1_end4_c;
                u2_len4_q    <= upd_len4;
                u2_is_tail_q <= u1_is_tail_c;
                u2_cs_d_q    <= upd_cs_d;
                u2_target_q  <= upd_target;
                u2_btype_q   <= upd_btype;
                u2_taken_q   <= upd_taken;

                u3_we0_q      <= !clr_both_c && upd_do_wr_c && !upd_way_c;
                u3_we1_q      <= !clr_both_c && upd_do_wr_c &&  upd_way_c;
                u3_dir_we_q   <= !clr_both_c && upd_do_wr_c;
                u3_waddr_q    <= u2_set_q;
                u3_wdata_q    <= u2_wdata_c;
                u3_dir_wval_q <= u2_dir_wval_c;

                if (!clr_both_c && upd_do_wr_c && !w0_match_c && !w1_match_c) begin
                    repl_rr_q <= ~upd_way_c;
                end
            end
        end
    end

    wire [71:0] w0_q = btb_r0_raw_q;
    wire [71:0] w1_q = btb_r1_raw_q;

    // Way 0 unpack & match (pre-validated end4 + conflict mask eliminates readout mux & off+len adder)
    wire [3:0]  w0_end4    = w0_q[71:68];
    wire [1:0]  w0_ep      = w0_q[67:66];
    wire [1:0]  w0_bht     = w0_q[65:64];
    wire        w0_tail    = w0_q[63];
    wire        w0_csd     = w0_q[62];
    wire [3:0]  w0_off     = w0_q[61:58];
    wire [3:0]  w0_len     = w0_q[57:54];
    wire [1:0]  w0_btp     = w0_q[53:52];
    wire [19:0] w0_tag     = w0_q[51:32];
    wire [31:0] w0_tgt     = w0_q[31:0];
    wire [4:0]  w0_end5    = {(w0_end4 == 4'd0), w0_end4};
    wire        w0_pos_ok  = w0_tail ? ((f2_off_q == 4'd0) && f2_seq_fall_q) : (w0_off >= f2_off_q);
    wire        w0_hit     = f2_en_q && !byp_conflict_q && !sweeping_q && (w0_ep == f2_epoch_q) && (w0_csd == f2_cs_d_q) &&
                             (w0_len != 4'd0) && (w0_tag == f2_tag_q) && w0_pos_ok;
    wire        w0_tkn     = w0_hit && ((w0_btp == 2'd1) ? w0_bht[1] : 1'b1);
    wire [4:0]  w0_end_len = w0_end5 - {1'b0, f2_off_q};
    wire [4:0]  w0_ord_key = {~w0_tail, w0_off};

    // Way 1 unpack & match
    wire [3:0]  w1_end4    = w1_q[71:68];
    wire [1:0]  w1_ep      = w1_q[67:66];
    wire [1:0]  w1_bht     = w1_q[65:64];
    wire        w1_tail    = w1_q[63];
    wire        w1_csd     = w1_q[62];
    wire [3:0]  w1_off     = w1_q[61:58];
    wire [3:0]  w1_len     = w1_q[57:54];
    wire [1:0]  w1_btp     = w1_q[53:52];
    wire [19:0] w1_tag     = w1_q[51:32];
    wire [31:0] w1_tgt     = w1_q[31:0];
    wire [4:0]  w1_end5    = {(w1_end4 == 4'd0), w1_end4};
    wire        w1_pos_ok  = w1_tail ? ((f2_off_q == 4'd0) && f2_seq_fall_q) : (w1_off >= f2_off_q);
    wire        w1_hit     = f2_en_q && !byp_conflict_q && !sweeping_q && (w1_ep == f2_epoch_q) && (w1_csd == f2_cs_d_q) &&
                             (w1_len != 4'd0) && (w1_tag == f2_tag_q) && w1_pos_ok;
    wire        w1_tkn     = w1_hit && ((w1_btp == 2'd1) ? w1_bht[1] : 1'b1);
    wire [4:0]  w1_end_len = w1_end5 - {1'b0, f2_off_q};
    wire [4:0]  w1_ord_key = {~w1_tail, w1_off};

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
