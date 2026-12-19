// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 16 KB 4-way VIPT 128-bit M10K L1 Instruction Cache with F2 ITLB tag match
// and dual-port tag/meta snoop for self-modifying code (SMC) and DMA write invalidation.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module p55c_l1i (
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

    // 16 KB = 128 sets x 4 ways x 2 half-lines x 128 bits.
    (* ramstyle = "M10K" *) logic [31:0] d_w0_0 [0:255], d_w0_1 [0:255], d_w0_2 [0:255], d_w0_3 [0:255];
    (* ramstyle = "M10K" *) logic [31:0] d_w1_0 [0:255], d_w1_1 [0:255], d_w1_2 [0:255], d_w1_3 [0:255];
    (* ramstyle = "M10K" *) logic [31:0] d_w2_0 [0:255], d_w2_1 [0:255], d_w2_2 [0:255], d_w2_3 [0:255];
    (* ramstyle = "M10K" *) logic [31:0] d_w3_0 [0:255], d_w3_1 [0:255], d_w3_2 [0:255], d_w3_3 [0:255];

    // Tags: 4 ways x (128 x 20-bit) M10Ks (Port A: F1/fill, Port B: SMC/DMA snoop).
    (* ramstyle = "M10K" *) logic [19:0] tag_w0 [0:127];
    (* ramstyle = "M10K" *) logic [19:0] tag_w1 [0:127];
    (* ramstyle = "M10K" *) logic [19:0] tag_w2 [0:127];
    (* ramstyle = "M10K" *) logic [19:0] tag_w3 [0:127];

    // Metadata M10K (128 x 7): {plru[2:0], valid[3:0]}, reset-swept in 128 cycles.
    (* ramstyle = "M10K" *) logic [6:0]  meta_ram [0:127];

    // Reset-free M10K read outputs.
    logic [127:0] rd_w0_q, rd_w1_q, rd_w2_q, rd_w3_q;
    logic [19:0]  t_a0_q, t_a1_q, t_a2_q, t_a3_q;
    logic [19:0]  t_b0_q, t_b1_q, t_b2_q, t_b3_q;
    logic [6:0]   meta_a_q, meta_b_q;

    typedef enum logic [2:0] {
        IF_RST_SWEEP = 3'd0,
        IF_IDLE      = 3'd1,
        IF_ISSUE     = 3'd2,
        IF_WAIT      = 3'd3,
        IF_WR0       = 3'd4,
        IF_WR1       = 3'd5,
        IF_UC_RDY    = 3'd6
    } ifill_e;

    ifill_e       fill_st_q;
    logic [6:0]   sweep_cnt_q;
    logic [31:0]  fill_pa_q;
    logic [1:0]   fill_way_q;
    logic [6:0]   fill_meta_q;
    logic [1:0]   fill_beat_q;
    (* ramstyle = "logic" *) logic [63:0] fill_buf_q [0:3];
    logic         fill_ken_n_q;
    logic         fill_pcd_q;
    logic         fill_aborted_q;
    logic         inv_pend_q;

    assign f1_busy = (fill_st_q != IF_IDLE) || inv_all || inv_pend_q;

    // F2 pipeline registers for F1 virtual index.
    logic         f2_val_q;
    logic [6:0]   f2_set_q;
    logic         f2_half_q;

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

    wire snp_wr_hit = snp_d1_q && (|snp_hit_vec);

    logic [7:0]   d_addr;
    logic [3:0]   d_we;
    logic [127:0] d_wdata;
    logic [6:0]   ta_addr;
    logic [3:0]   ta_we;
    logic [19:0]  ta_wdata;
    logic [6:0]   tb_addr;
    logic         meta_we;
    logic [6:0]   meta_waddr;
    logic [6:0]   meta_wdata;

    always_comb begin
        d_we       = 4'b0000;
        d_wdata    = 128'd0;
        d_addr     = f1_vaddr[11:4];
        ta_addr    = f1_vaddr[11:5];
        ta_we      = 4'b0000;
        ta_wdata   = fill_pa_q[31:12];
        tb_addr    = snoop_inv_line[11:5];
        meta_we    = 1'b0;
        meta_waddr = f1_vaddr[11:5];
        meta_wdata = 7'd0;

        if (fill_st_q == IF_WR0) begin
            d_addr  = {fill_pa_q[11:5], 1'b0};
            d_we    = 4'b0001 << fill_way_q;
            d_wdata = {fill_buf_q[1], fill_buf_q[0]};
        end else if (fill_st_q == IF_WR1 && !snp_wr_hit && !snp_fill_hit && !fill_aborted_q && !f2_flush) begin
            d_addr   = {fill_pa_q[11:5], 1'b1};
            d_we     = 4'b0001 << fill_way_q;
            d_wdata  = {fill_buf_q[3], fill_buf_q[2]};
            ta_addr  = fill_pa_q[11:5];
            ta_we    = 4'b0001 << fill_way_q;
        end

        if (fill_st_q == IF_RST_SWEEP) begin
            meta_we    = 1'b1;
            meta_waddr = sweep_cnt_q;
            meta_wdata = 7'd0;
        end else if (snp_wr_hit) begin
            meta_we    = 1'b1;
            meta_waddr = snp_line_d1_q[11:5];
            meta_wdata = {meta_b_q[6:4], meta_b_q[3:0] & ~snp_hit_vec};
        end else if (fill_st_q == IF_WR1) begin
            meta_we    = !inv_all && !inv_pend_q && !snp_fill_hit && !fill_aborted_q && !f2_flush;
            meta_waddr = fill_pa_q[11:5];
            meta_wdata = {plru_upd(fill_meta_q[6:4], fill_way_q),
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
        t_b0_q <= tag_w0[tb_addr];
        t_b1_q <= tag_w1[tb_addr];
        t_b2_q <= tag_w2[tb_addr];
        t_b3_q <= tag_w3[tb_addr];
    end

    always_ff @(posedge clk_cpu) begin
        if (meta_we) meta_ram[meta_waddr] <= meta_wdata;
        meta_a_q <= meta_ram[ta_addr];
    end

    always_ff @(posedge clk_cpu) begin
        meta_b_q <= meta_ram[tb_addr];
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
        cache_hit  = f2_val_q && !f2_cancel && !f2_pcd && !cache_disable &&
                     (|hit_vec) && (fill_st_q == IF_IDLE) && !inv_all && !inv_pend_q;
        uc_hit     = f2_val_q && !f2_cancel && !fill_aborted_q && !snp_fill_hit && (fill_st_q == IF_UC_RDY);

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
            f2_data = f2_half_q ? {fill_buf_q[3], fill_buf_q[2]} : {fill_buf_q[1], fill_buf_q[0]};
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
            sweep_cnt_q    <= 7'd0;
            fill_pa_q      <= 32'd0;
            fill_way_q     <= 2'd0;
            fill_meta_q    <= 7'd0;
            fill_beat_q    <= 2'd0;
            fill_ken_n_q   <= 1'b1;
            fill_pcd_q     <= 1'b0;
            fill_aborted_q <= 1'b0;
            inv_pend_q     <= 1'b0;
            f2_val_q       <= 1'b0;
            f2_set_q       <= 7'd0;
            f2_half_q      <= 1'b0;
            snp_d1_q        <= 1'b0;
            snp_smc_d1_q    <= 1'b0;
            snp_line_d1_q   <= 27'd0;
            smc_hit_pulse_q <= 1'b0;
        end else begin
            snp_d1_q        <= snoop_inv_valid;
            snp_smc_d1_q    <= snoop_is_smc;
            snp_line_d1_q   <= snoop_inv_line;
            smc_hit_pulse_q <= snp_d1_q && snp_smc_d1_q && ((|snp_hit_vec) || snp_fill_hit);
            if (snp_fill_hit) fill_aborted_q <= 1'b1;
            if (inv_all) inv_pend_q <= 1'b1;

            if (f2_flush || f2_cancel) begin
                f2_val_q <= 1'b0;
                if (fill_st_q != IF_IDLE && fill_st_q != IF_RST_SWEEP) begin
                    fill_aborted_q <= 1'b1;
                end
            end else if (f1_valid && (fill_st_q == IF_IDLE) && !inv_all && !inv_pend_q) begin
                f2_val_q  <= 1'b1;
                f2_set_q  <= f1_vaddr[11:5];
                f2_half_q <= f1_vaddr[4];
            end else if (f2_val_q && f2_hit) begin
                f2_val_q  <= 1'b0;
            end

            case (fill_st_q)
                IF_RST_SWEEP: begin
                    inv_pend_q <= 1'b0;
                    if (sweep_cnt_q == 7'd127) begin
                        sweep_cnt_q <= 7'd0;
                        fill_st_q   <= IF_IDLE;
                    end else begin
                        sweep_cnt_q <= sweep_cnt_q + 7'd1;
                    end
                end

                IF_IDLE: begin
                    fill_aborted_q <= 1'b0;
                    if (inv_all || inv_pend_q) begin
                        inv_pend_q  <= 1'b0;
                        sweep_cnt_q <= 7'd0;
                        f2_val_q    <= 1'b0;
                        fill_st_q   <= IF_RST_SWEEP;
                    end else if (!f2_flush && !f2_cancel && f2_val_q && !cache_hit) begin
                        fill_pa_q   <= {f2_paddr[31:12], f2_set_q, f2_half_q, 4'b0000};
                        fill_way_q  <= vic_way;
                        fill_meta_q <= meta_a_q;
                        fill_beat_q <= 2'd0;
                        fill_pcd_q  <= f2_pcd;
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
                    if (fill_rsp_rvalid) begin
                        fill_buf_q[fill_pa_q[4:3] ^ fill_beat_q] <= fill_rsp_rdata;
                        if (fill_beat_q == 2'd0) begin
                            fill_ken_n_q <= fill_rsp_ken_n;
                        end
                        if (fill_beat_q == 2'd3) begin
                            if (fill_aborted_q || snp_fill_hit || f2_flush) begin
                                fill_aborted_q <= 1'b0;
                                fill_st_q      <= IF_IDLE;
                            end else if (cache_disable || fill_pcd_q ||
                                         (fill_beat_q == 2'd0 ? fill_rsp_ken_n : fill_ken_n_q)) begin
                                fill_st_q <= IF_UC_RDY;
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
                    if (!snp_wr_hit) begin
                        if (fill_aborted_q || snp_fill_hit || f2_flush) begin
                            fill_aborted_q <= 1'b0;
                            fill_st_q      <= IF_IDLE;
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
