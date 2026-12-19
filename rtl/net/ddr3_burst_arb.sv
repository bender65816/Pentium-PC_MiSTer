// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 4-port burst-locked 64-bit Avalon-MM HPS DDR3 arbiter with pipelined read
// burst routing, anti-starvation fairness, and ascal forbidden-range guard.
// Priority: P0 scan > P1 chipset > P2 draw > P3 nic.

module ddr3_burst_arb
    import ddr3_map_pkg::*;
#(
    parameter int RDQ_DEPTH = 8
) (
    input  logic      clk_cpu,
    input  logic      rst,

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

    localparam int RDQ_AW = $clog2(RDQ_DEPTH);

    // Write-burst lock state (prevents interleaving multi-beat Avalon-MM writes)
    logic       wr_lock_q;
    logic [1:0] wr_owner_q;
    logic [7:0] wr_rem_q;

    // Anti-starvation consecutive grant counters (P1 vs P2/P3, P2 vs P3)
    logic [2:0] p1_streak_q;
    logic [2:0] p2_streak_q;

    // In-flight pipelined read-burst tracking FIFO: {master_id[1:0], rem_beats[7:0]}
    logic [1:0]        rdq_id_q  [0:RDQ_DEPTH-1];
    logic [7:0]        rdq_rem_q [0:RDQ_DEPTH-1];
    logic [RDQ_AW-1:0] rdq_wptr_q;
    logic [RDQ_AW-1:0] rdq_rptr_q;
    logic [RDQ_AW:0]   rdq_cnt_q;

    wire rdq_full  = (rdq_cnt_q == RDQ_DEPTH[RDQ_AW:0]);
    wire rdq_empty = (rdq_cnt_q == '0);

    wire p0_elig = req_scan.valid    && (req_scan.we    || !rdq_full);
    wire p1_elig = req_chipset.valid && (req_chipset.we || !rdq_full);
    wire p2_elig = req_draw.valid    && (req_draw.we    || !rdq_full);
    wire p3_elig = req_nic.valid     && (req_nic.we     || !rdq_full);

    // Master selection
    logic       sel_valid;
    logic [1:0] sel_id;
    ddr3_req_t  sel_req;
    logic       sel_forbidden;
    logic [7:0] sel_burst_eff;

    always_comb begin
        sel_valid = 1'b0;
        sel_id    = 2'd0;

        if (wr_lock_q) begin
            sel_id = wr_owner_q;
            case (wr_owner_q)
                2'd0: sel_valid = req_scan.valid;
                2'd1: sel_valid = req_chipset.valid;
                2'd2: sel_valid = req_draw.valid;
                2'd3: sel_valid = req_nic.valid;
            endcase
        end else if (p0_elig) begin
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

        case (sel_id)
            2'd0: sel_req = req_scan;
            2'd1: sel_req = req_chipset;
            2'd2: sel_req = req_draw;
            2'd3: sel_req = req_nic;
        endcase

        sel_forbidden = ddr3_addr_is_forbidden(sel_req.addr);
        sel_burst_eff = (sel_req.burstcnt == 8'd0) ? 8'd1 : sel_req.burstcnt;

        ddr3_req          = sel_req;
        ddr3_req.valid    = sel_valid && !sel_forbidden;
        ddr3_req.burstcnt = sel_burst_eff;
    end

    wire req_accepted = ddr3_req.valid && ddr3_rsp.ready;

    // Route ready and returning rvalid/rdata strictly to owning master
    wire [1:0] rd_head_id = rdq_id_q[rdq_rptr_q];

    always_comb begin
        rsp_scan    = DDR3_RSP_IDLE;
        rsp_chipset = DDR3_RSP_IDLE;
        rsp_draw    = DDR3_RSP_IDLE;
        rsp_nic     = DDR3_RSP_IDLE;

        if (ddr3_req.valid && ddr3_rsp.ready) begin
            case (sel_id)
                2'd0: rsp_scan.ready    = 1'b1;
                2'd1: rsp_chipset.ready = 1'b1;
                2'd2: rsp_draw.ready    = 1'b1;
                2'd3: rsp_nic.ready     = 1'b1;
            endcase
        end

        if (!rdq_empty && ddr3_rsp.rvalid) begin
            case (rd_head_id)
                2'd0: begin rsp_scan.rvalid    = 1'b1; rsp_scan.rdata    = ddr3_rsp.rdata; end
                2'd1: begin rsp_chipset.rvalid = 1'b1; rsp_chipset.rdata = ddr3_rsp.rdata; end
                2'd2: begin rsp_draw.rvalid    = 1'b1; rsp_draw.rdata    = ddr3_rsp.rdata; end
                2'd3: begin rsp_nic.rvalid     = 1'b1; rsp_nic.rdata     = ddr3_rsp.rdata; end
            endcase
        end
    end

    // Sequential burst-lock, fairness, and read-queue tracking
    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            wr_lock_q   <= 1'b0;
            wr_owner_q  <= 2'd0;
            wr_rem_q    <= 8'd0;
            p1_streak_q <= 3'd0;
            p2_streak_q <= 3'd0;
            rdq_wptr_q  <= '0;
            rdq_rptr_q  <= '0;
            rdq_cnt_q   <= '0;
            for (int i = 0; i < RDQ_DEPTH; i = i + 1) begin
                rdq_id_q[i]  <= 2'd0;
                rdq_rem_q[i] <= 8'd0;
            end
        end else begin
            automatic logic rdq_push = req_accepted && !ddr3_req.we;
            automatic logic rdq_pop  = !rdq_empty && ddr3_rsp.rvalid && (rdq_rem_q[rdq_rptr_q] == 8'd1);

            // Write-burst locking
            if (req_accepted && ddr3_req.we) begin
                if (!wr_lock_q) begin
                    if (sel_burst_eff > 8'd1) begin
                        wr_lock_q  <= 1'b1;
                        wr_owner_q <= sel_id;
                        wr_rem_q   <= sel_burst_eff - 8'd1;
                    end
                end else begin
                    if (wr_rem_q <= 8'd1) begin
                        wr_lock_q <= 1'b0;
                        wr_rem_q  <= 8'd0;
                    end else begin
                        wr_rem_q <= wr_rem_q - 8'd1;
                    end
                end
            end

            // Anti-starvation streak tracking on burst start
            if (req_accepted && !wr_lock_q) begin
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

            // Read-tracking queue push/decrement/pop
            if (rdq_push) begin
                rdq_id_q[rdq_wptr_q]  <= sel_id;
                rdq_rem_q[rdq_wptr_q] <= sel_burst_eff;
                rdq_wptr_q            <= rdq_wptr_q + {{(RDQ_AW-1){1'b0}}, 1'b1};
            end

            if (!rdq_empty && ddr3_rsp.rvalid) begin
                if (rdq_pop) begin
                    rdq_rptr_q <= rdq_rptr_q + {{(RDQ_AW-1){1'b0}}, 1'b1};
                end else begin
                    rdq_rem_q[rdq_rptr_q] <= rdq_rem_q[rdq_rptr_q] - 8'd1;
                end
            end

            if (rdq_push && !rdq_pop)      rdq_cnt_q <= rdq_cnt_q + {{RDQ_AW{1'b0}}, 1'b1};
            else if (!rdq_push && rdq_pop) rdq_cnt_q <= rdq_cnt_q - {{RDQ_AW{1'b0}}, 1'b1};
        end
    end

endmodule
