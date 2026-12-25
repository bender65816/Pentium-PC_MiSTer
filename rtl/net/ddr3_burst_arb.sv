// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 4-port burst-locked 64-bit Avalon-MM HPS DDR3 arbiter with pipelined read
// burst routing, anti-starvation fairness, and ascal forbidden-range guard.
// Priority: P0 scan > P1 chipset > P2 draw > P3 nic.

// 2-entry registered Avalon-MM request skid buffer (0-LUT ready, 1 beat/cycle)
module ddr3_req_skid
    import ddr3_map_pkg::*;
(
    input  logic      clk_cpu,
    input  logic      rst,
    input  ddr3_req_t in_req,
    output logic      in_ready,
    output ddr3_req_t out_req,
    output logic      out_forbidden,
    output logic      out_cw_cand,
    output logic      out_cw_start,
    input  logic      out_ready
);

    ddr3_req_t pipe_q, skid_q;
    logic      skid_v_q;
    logic      pipe_forb_q, skid_forb_q;
    logic      pipe_cw_cand_q, skid_cw_cand_q;
    logic      pipe_cw_start_q, skid_cw_start_q;

    wire in_forb_c    = ddr3_addr_is_forbidden(in_req.addr);
    wire in_cw_cand_c = in_req.we && (in_req.burstcnt == 8'd1) && (in_req.be == 8'hFF);
    wire in_cw_st_c   = in_cw_cand_c && (in_req.addr[1:0] == 2'b00) && !in_forb_c;

    assign in_ready      = !skid_v_q;
    assign out_req       = pipe_q;
    assign out_forbidden = pipe_forb_q;
    assign out_cw_cand   = pipe_cw_cand_q;
    assign out_cw_start  = pipe_cw_start_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            pipe_q.valid    <= 1'b0;
            skid_v_q        <= 1'b0;
            pipe_forb_q     <= 1'b0;
            pipe_cw_cand_q  <= 1'b0;
            pipe_cw_start_q <= 1'b0;
        end else if (skid_v_q) begin
            if (out_ready) begin
                pipe_q          <= skid_q;
                pipe_forb_q     <= skid_forb_q;
                pipe_cw_cand_q  <= skid_cw_cand_q;
                pipe_cw_start_q <= skid_cw_start_q;
                skid_v_q        <= 1'b0;
            end
        end else if (!pipe_q.valid || out_ready) begin
            pipe_q.valid    <= in_req.valid;
            pipe_forb_q     <= in_forb_c;
            pipe_cw_cand_q  <= in_cw_cand_c;
            pipe_cw_start_q <= in_cw_st_c;
        end else if (in_req.valid) begin
            skid_v_q <= 1'b1;
        end

        if (!skid_v_q) begin
            if (!pipe_q.valid || out_ready) begin
                pipe_q.we       <= in_req.we;
                pipe_q.addr     <= in_req.addr;
                pipe_q.wdata    <= in_req.wdata;
                pipe_q.be       <= in_req.be;
                pipe_q.burstcnt <= in_req.burstcnt;
            end else if (in_req.valid) begin
                skid_q          <= in_req;
                skid_forb_q     <= in_forb_c;
                skid_cw_cand_q  <= in_cw_cand_c;
                skid_cw_start_q <= in_cw_st_c;
            end
        end
    end

endmodule

module ddr3_burst_arb
    import ddr3_map_pkg::*;
#(
    parameter int RDQ_DEPTH = 8
) (
    input  logic      clk_cpu,
    input  logic      rst,
    input  logic      soft_rst,

    input  ddr3_req_t req_scan,
    output ddr3_rsp_t rsp_scan,

    input  ddr3_req_t req_chipset,
    output ddr3_rsp_t rsp_chipset,

    input  ddr3_req_t req_draw,
    output ddr3_rsp_t rsp_draw,

    input  ddr3_req_t req_nic,
    output ddr3_rsp_t rsp_nic,

    output ddr3_req_t ddr3_req,
    input  ddr3_rsp_t ddr3_rsp
);

    // Isolate all four DDR3 master ports via 2-entry registered skid buffers
    wire       skid_rst = rst || soft_rst;
    ddr3_req_t scan_req_s, chip_skid_s, chip_req_s, draw_req_s, nic_req_s;
    logic      scan_in_ready, scan_pop, chip_in_ready, chip_skid_pop, chip_pop;
    logic      draw_in_ready, draw_pop, nic_in_ready, nic_pop;
    logic      scan_forb_s, chip_skid_forb_s, draw_forb_s, nic_forb_s;
    logic      chip_skid_cw_cand_s, chip_skid_cw_start_s;
    logic      scan_cw_cand_u, scan_cw_st_u, draw_cw_cand_u, draw_cw_st_u, nic_cw_cand_u, nic_cw_st_u;

    ddr3_req_skid u_scan_skid (
        .clk_cpu       (clk_cpu),
        .rst           (skid_rst),
        .in_req        (req_scan),
        .in_ready      (scan_in_ready),
        .out_req       (scan_req_s),
        .out_forbidden (scan_forb_s),
        .out_cw_cand   (scan_cw_cand_u),
        .out_cw_start  (scan_cw_st_u),
        .out_ready     (scan_pop)
    );

    ddr3_req_skid u_chip_skid (
        .clk_cpu       (clk_cpu),
        .rst           (skid_rst),
        .in_req        (req_chipset),
        .in_ready      (chip_in_ready),
        .out_req       (chip_skid_s),
        .out_forbidden (chip_skid_forb_s),
        .out_cw_cand   (chip_skid_cw_cand_s),
        .out_cw_start  (chip_skid_cw_start_s),
        .out_ready     (chip_skid_pop)
    );

    // 4-beat (32-byte) sequential chipset cache-line write packer:
    // Coalesces L2 dirty-victim / burst writebacks (4 x 64-bit full-BE beats at
    // addr[1:0] == 0..3) into a single burstcnt=4 Avalon-MM DDR3 write while
    // adding 0 latency to reads/unaligned writes and preserving strict FIFO order.
    logic [63:0] cw_buf_q [0:3];
    logic [26:0] cw_base_q;
    logic [2:0]  cw_cnt_q;
    logic [1:0]  cw_idx_q;
    logic [2:0]  cw_wait_q;
    logic        cw_drain_q;

    wire cw_start_ok = chip_skid_s.valid && chip_skid_cw_start_s;
    wire cw_match_nx = chip_skid_s.valid && chip_skid_cw_cand_s &&
                       (chip_skid_s.addr == {cw_base_q, cw_cnt_q[1:0]});

    always_comb begin
        chip_req_s    = chip_skid_s;
        chip_skid_pop = 1'b0;

        if (cw_drain_q) begin
            chip_req_s          = DDR3_REQ_IDLE;
            chip_req_s.valid    = 1'b1;
            chip_req_s.we       = 1'b1;
            chip_req_s.addr     = {cw_base_q, 2'b00};
            chip_req_s.wdata    = cw_buf_q[cw_idx_q];
            chip_req_s.be       = 8'hFF;
            chip_req_s.burstcnt = {5'd0, cw_cnt_q};
        end else if (cw_cnt_q != 3'd0) begin
            chip_req_s.valid = 1'b0;
            chip_skid_pop    = cw_match_nx;
        end else if (cw_start_ok) begin
            chip_req_s.valid = 1'b0;
            chip_skid_pop    = 1'b1;
        end else begin
            chip_req_s    = chip_skid_s;
            chip_skid_pop = chip_pop;
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (skid_rst) begin
            cw_base_q  <= 27'd0;
            cw_cnt_q   <= 3'd0;
            cw_idx_q   <= 2'd0;
            cw_wait_q  <= 3'd0;
            cw_drain_q <= 1'b0;
        end else if (cw_drain_q) begin
            if (chip_pop) begin
                if (({1'b0, cw_idx_q} + 3'd1) == cw_cnt_q) begin
                    cw_drain_q <= 1'b0;
                    cw_cnt_q   <= 3'd0;
                    cw_idx_q   <= 2'd0;
                end else begin
                    cw_idx_q <= cw_idx_q + 2'd1;
                end
            end
        end else if (cw_cnt_q != 3'd0) begin
            if (cw_match_nx) begin
                cw_buf_q[cw_cnt_q[1:0]] <= chip_skid_s.wdata;
                cw_cnt_q                <= cw_cnt_q + 3'd1;
                cw_wait_q               <= 3'd0;
                if (cw_cnt_q == 3'd3) begin
                    cw_drain_q <= 1'b1;
                    cw_idx_q   <= 2'd0;
                end
            end else if (chip_skid_s.valid || (cw_wait_q == 3'd5)) begin
                cw_drain_q <= 1'b1;
                cw_idx_q   <= 2'd0;
            end else begin
                cw_wait_q <= cw_wait_q + 3'd1;
            end
        end else if (cw_start_ok) begin
            cw_base_q    <= chip_skid_s.addr[28:2];
            cw_buf_q[0]  <= chip_skid_s.wdata;
            cw_cnt_q     <= 3'd1;
            cw_idx_q     <= 2'd0;
            cw_wait_q    <= 3'd0;
            cw_drain_q   <= 1'b0;
        end
    end

    ddr3_req_skid u_draw_skid (
        .clk_cpu       (clk_cpu),
        .rst           (skid_rst),
        .in_req        (req_draw),
        .in_ready      (draw_in_ready),
        .out_req       (draw_req_s),
        .out_forbidden (draw_forb_s),
        .out_cw_cand   (draw_cw_cand_u),
        .out_cw_start  (draw_cw_st_u),
        .out_ready     (draw_pop)
    );

    ddr3_req_skid u_nic_skid (
        .clk_cpu       (clk_cpu),
        .rst           (skid_rst),
        .in_req        (req_nic),
        .in_ready      (nic_in_ready),
        .out_req       (nic_req_s),
        .out_forbidden (nic_forb_s),
        .out_cw_cand   (nic_cw_cand_u),
        .out_cw_start  (nic_cw_st_u),
        .out_ready     (nic_pop)
    );

    // Register incoming sysmem read-return bus before fanning out across SoC masters
    logic        ddr3_rvalid_q;
    logic [63:0] ddr3_rdata_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) ddr3_rvalid_q <= 1'b0;
        else     ddr3_rvalid_q <= ddr3_rsp.rvalid;
        ddr3_rdata_q <= ddr3_rsp.rdata;
    end

    // Write-burst lock state (prevents interleaving multi-beat Avalon-MM writes)
    logic       wr_lock_q;
    logic       wr_drain_q;
    logic [1:0] wr_owner_q;
    logic [7:0] wr_rem_q;

    // Anti-starvation consecutive grant counters (P1 vs P2/P3, P2 vs P3)
    logic [2:0] p1_streak_q;
    logic [2:0] p2_streak_q;

    // In-flight pipelined read-burst tracking: active head + MLAB overflow FIFO
    logic        rd_act_q;
    logic        rd_act_poison_q;
    logic [4:0]  poison_bursts_q;
    logic [1:0]  rd_act_id_q;
    logic [7:0]  rd_act_rem_q;

    logic [9:0]  rdq_fifo_rdata;
    logic [4:0]  rdq_fifo_cnt;
    logic        rdq_fifo_empty;
    logic        rdq_fifo_full;
    logic        rdq_fifo_push;
    logic        rdq_fifo_pop;
    logic        rdq_almost_full_q;

    wire rdq_full  = rdq_almost_full_q;
    wire rdq_empty = !rd_act_q;

    wire p0_elig = scan_req_s.valid && (scan_req_s.we || !rdq_full);
    wire p1_elig = chip_req_s.valid && (chip_req_s.we || !rdq_full);
    wire p2_elig = draw_req_s.valid && (draw_req_s.we || !rdq_full);
    wire p3_elig = nic_req_s.valid  && (nic_req_s.we  || !rdq_full);

    // Master selection
    logic       sel_valid;
    logic [1:0] sel_id;
    ddr3_req_t  sel_req;
    logic       sel_forbidden;
    logic       sel_forb_pre;
    logic [7:0] sel_burst_eff;

    always_comb begin
        sel_valid = 1'b0;
        sel_id    = 2'd0;

        if (wr_drain_q) begin
            sel_valid = 1'b1;
            sel_id    = wr_owner_q;
        end else if (wr_lock_q) begin
            sel_id = wr_owner_q;
            case (wr_owner_q)
                2'd0: sel_valid = scan_req_s.valid;
                2'd1: sel_valid = chip_req_s.valid;
                2'd2: sel_valid = draw_req_s.valid;
                2'd3: sel_valid = nic_req_s.valid;
            endcase
        end else if (!soft_rst) begin
            if (p0_elig) begin
                sel_valid = 1'b1;
                sel_id    = 2'd0;
            end else if ((p1_streak_q >= 3'd4) && (p2_elig || p3_elig)) begin
                sel_valid = 1'b1;
                sel_id    = p2_elig ? 2'd2 : 2'd3;
            end else if (p1_elig) begin
                sel_valid = 1'b1;
                sel_id    = 2'd1;
            end else if ((p2_streak_q >= 3'd4) && p3_elig) begin
                sel_valid = 1'b1;
                sel_id    = 2'd3;
            end else if (p2_elig) begin
                sel_valid = 1'b1;
                sel_id    = 2'd2;
            end else if (p3_elig) begin
                sel_valid = 1'b1;
                sel_id    = 2'd3;
            end
        end

        case (sel_id)
            2'd0: begin sel_req = scan_req_s; sel_forb_pre = scan_forb_s; end
            2'd1: begin sel_req = chip_req_s; sel_forb_pre = cw_drain_q ? 1'b0 : chip_skid_forb_s; end
            2'd2: begin sel_req = draw_req_s; sel_forb_pre = draw_forb_s; end
            2'd3: begin sel_req = nic_req_s;  sel_forb_pre = nic_forb_s;  end
        endcase

        if (wr_drain_q) begin
            sel_forbidden     = 1'b0;
            sel_burst_eff     = 8'd1;
            ddr3_req          = '0;
            ddr3_req.valid    = 1'b1;
            ddr3_req.we       = 1'b1;
            ddr3_req.be       = 8'h00;
            ddr3_req.burstcnt = 8'd1;
        end else begin
            sel_forbidden     = sel_forb_pre;
            sel_burst_eff     = (sel_req.burstcnt == 8'd0) ? 8'd1 : sel_req.burstcnt;
            ddr3_req          = sel_req;
            ddr3_req.valid    = sel_valid && !sel_forbidden;
            ddr3_req.burstcnt = sel_burst_eff;
        end
    end

    wire req_accepted = ddr3_req.valid && ddr3_rsp.ready;
    wire rd_new       = req_accepted && !ddr3_req.we;
    wire rd_head_done = rd_act_q && ddr3_rvalid_q && (rd_act_rem_q == 8'd1);

    assign rdq_fifo_push = rd_new && rd_act_q && !(rd_head_done && rdq_fifo_empty);
    assign rdq_fifo_pop  = rd_head_done && !rdq_fifo_empty;

    sio_fifo_m10k #(
        .WIDTH (10)
    ) u_rdq_fifo (
        .clk         (clk_cpu),
        .rst         (rst),
        .clr         (1'b0),
        .single_mode (1'b0),
        .push        (rdq_fifo_push),
        .wdata       ({sel_id, sel_burst_eff}),
        .pop         (rdq_fifo_pop),
        .rdata       (rdq_fifo_rdata),
        .cnt         (rdq_fifo_cnt),
        .empty       (rdq_fifo_empty),
        .full        (rdq_fifo_full)
    );

    // Route ready and returning rvalid to owning master; broadcast registered rdata bus
    always_comb begin
        rsp_scan          = DDR3_RSP_IDLE;
        rsp_chipset       = DDR3_RSP_IDLE;
        rsp_draw          = DDR3_RSP_IDLE;
        rsp_nic           = DDR3_RSP_IDLE;
        rsp_scan.ready    = scan_in_ready;
        rsp_chipset.ready = chip_in_ready;
        rsp_draw.ready    = draw_in_ready;
        rsp_nic.ready     = nic_in_ready;
        scan_pop          = 1'b0;
        chip_pop          = 1'b0;
        draw_pop          = 1'b0;
        nic_pop           = 1'b0;

        rsp_scan.rdata    = ddr3_rdata_q;
        rsp_chipset.rdata = ddr3_rdata_q;
        rsp_draw.rdata    = ddr3_rdata_q;
        rsp_nic.rdata     = ddr3_rdata_q;

        if (req_accepted && !wr_drain_q) begin
            case (sel_id)
                2'd0: scan_pop = 1'b1;
                2'd1: chip_pop = 1'b1;
                2'd2: draw_pop = 1'b1;
                2'd3: nic_pop  = 1'b1;
            endcase
        end

        if (rd_act_q && !rd_act_poison_q && !soft_rst && ddr3_rvalid_q) begin
            case (rd_act_id_q)
                2'd0: rsp_scan.rvalid    = 1'b1;
                2'd1: rsp_chipset.rvalid = 1'b1;
                2'd2: rsp_draw.rvalid    = 1'b1;
                2'd3: rsp_nic.rvalid     = 1'b1;
            endcase
        end
    end

    // Sequential burst-lock, fairness, and read-queue tracking
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            wr_lock_q         <= 1'b0;
            wr_drain_q        <= 1'b0;
            wr_owner_q        <= 2'd0;
            wr_rem_q          <= 8'd0;
            p1_streak_q       <= 3'd0;
            p2_streak_q       <= 3'd0;
            rd_act_q          <= 1'b0;
            rd_act_poison_q   <= 1'b0;
            poison_bursts_q   <= 5'd0;
            rd_act_id_q       <= 2'd0;
            rd_act_rem_q      <= 8'd0;
            rdq_almost_full_q <= 1'b0;
        end else begin
            rdq_almost_full_q <= (rdq_fifo_cnt >= 5'd14);

            if (soft_rst) begin
                p1_streak_q <= 3'd0;
                p2_streak_q <= 3'd0;
                if (wr_lock_q && !(req_accepted && ddr3_req.we && (wr_rem_q <= 8'd1))) begin
                    wr_drain_q <= 1'b1;
                end
            end

            // Write-burst locking (with dummy-beat drain across soft_rst)
            if (req_accepted && ddr3_req.we) begin
                if (!wr_lock_q) begin
                    if (sel_burst_eff > 8'd1) begin
                        wr_lock_q  <= 1'b1;
                        wr_owner_q <= sel_id;
                        wr_rem_q   <= sel_burst_eff - 8'd1;
                    end
                end else begin
                    if (wr_rem_q <= 8'd1) begin
                        wr_lock_q  <= 1'b0;
                        wr_drain_q <= 1'b0;
                        wr_rem_q   <= 8'd0;
                    end else begin
                        wr_rem_q <= wr_rem_q - 8'd1;
                    end
                end
            end

            // Anti-starvation streak tracking on burst start
            if (!soft_rst && req_accepted && !wr_lock_q) begin
                case (sel_id)
                    2'd1: begin
                        if (p2_elig || p3_elig) begin
                            if (p1_streak_q != 3'd7) p1_streak_q <= p1_streak_q + 3'd1;
                        end else begin
                            p1_streak_q <= 3'd0;
                        end
                    end
                    2'd2: begin
                        p1_streak_q <= 3'd0;
                        if (p3_elig) begin
                            if (p2_streak_q != 3'd7) p2_streak_q <= p2_streak_q + 3'd1;
                        end else begin
                            p2_streak_q <= 3'd0;
                        end
                    end
                    2'd3: begin
                        p1_streak_q <= 3'd0;
                        p2_streak_q <= 3'd0;
                    end
                    default: ;
                endcase
            end

            // Active read-burst tracking head + soft_rst stale-beat poisoning
            if (soft_rst) begin
                if (rd_act_q) rd_act_poison_q <= 1'b1;
                poison_bursts_q <= rdq_fifo_pop ? (rdq_fifo_cnt - 5'd1) : rdq_fifo_cnt;
            end

            if (!rd_act_q) begin
                if (rd_new) begin
                    rd_act_q        <= 1'b1;
                    rd_act_poison_q <= 1'b0;
                    rd_act_id_q     <= sel_id;
                    rd_act_rem_q    <= sel_burst_eff;
                end
            end else if (ddr3_rvalid_q) begin
                if (rd_act_rem_q == 8'd1) begin
                    if (!rdq_fifo_empty) begin
                        {rd_act_id_q, rd_act_rem_q} <= rdq_fifo_rdata;
                        if (!soft_rst) begin
                            rd_act_poison_q <= (poison_bursts_q != 5'd0);
                            if (poison_bursts_q != 5'd0) poison_bursts_q <= poison_bursts_q - 5'd1;
                        end else begin
                            rd_act_poison_q <= 1'b1;
                        end
                    end else if (rd_new) begin
                        {rd_act_id_q, rd_act_rem_q} <= {sel_id, sel_burst_eff};
                        rd_act_poison_q             <= 1'b0;
                    end else begin
                        rd_act_q        <= 1'b0;
                        rd_act_poison_q <= 1'b0;
                    end
                end else begin
                    rd_act_rem_q <= rd_act_rem_q - 8'd1;
                end
            end
        end
    end

endmodule
