// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// F1 Branch Target Buffer (256-entry 16B fetch-line M10K with embedded 9-bit flush epoch),
// 64-entry 2-bit gselect logic BHT, and 16-entry MLAB RAS.
// 16B chunk indexing + branch start offset & length predict unaligned branches cleanly.
// Reference: Intel Pentium Processor Family Developer's Manual (241428).

module p55c_btb (
    input  logic        clk_cpu,
    input  logic        rst,
    input  logic        flush_all,

    // F1 lookup
    input  logic        lookup_en,
    input  logic [31:0] lookup_pc,
    input  logic        lookup_cs_d,
    output logic        pred_taken,
    output logic [31:0] pred_target,
    output logic [1:0]  pred_btype,
    output logic [4:0]  pred_end_len,
    output logic [3:0]  pred_br_len,

    // WB resolution update
    input  logic        upd_valid,
    input  logic [31:0] upd_pc,
    input  logic        upd_cs_d,
    input  logic [31:0] upd_target,
    input  logic [31:0] upd_ret_pc,
    input  logic [1:0]  upd_btype,   // 0=JMP, 1=JCC, 2=CALL, 3=RET
    input  logic        upd_taken,
    input  logic        upd_mispred
);

    // 256-entry M10K BTB: {epoch[8:0], cs_d, start_off[3:0], len[3:0], btype[1:0], tag[19:0], target[31:0]} = 72 bits (2 M10Ks).
    (* ramstyle = "M10K" *) logic [71:0] btb_ram [0:255];
    logic [71:0] btb_rdata_q;

    // 64-entry logic-FF gselect BHT (64x2, zero MLAB portaaddr hold path) and 16-entry MLAB RAS.
    (* ramstyle = "logic" *) logic [1:0]  bht_ram [0:63];
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ras_ram [0:15];
    logic [3:0]   ghr_q;
    logic [3:0]   ras_tos_q;
    logic [8:0]   epoch_q;
    logic         sweeping_q;
    logic [7:0]   sweep_idx_q;

    logic         bht_wr_en_q;
    logic [5:0]   bht_wr_idx_q;
    logic [1:0]   bht_wr_val_q;
    logic         ras_wr_en_q;
    logic [3:0]   ras_wr_idx_q;
    logic [31:0]  ras_wr_val_q;

    wire [7:0]  f1_idx      = lookup_pc[11:4];
    wire [7:0]  upd_idx     = upd_pc[11:4];
    wire [5:0]  f1_bht_idx  = lookup_pc[9:4] ^ {ghr_q, 2'b00};
    wire [5:0]  upd_bht_idx = upd_pc[9:4] ^ {ghr_q, 2'b00};
    wire [31:0] upd_diff    = upd_ret_pc - upd_pc;
    wire [3:0]  upd_len4    = (upd_diff >= 32'd1 && upd_diff <= 32'd15) ? upd_diff[3:0] : 4'd0;
    wire        upd_in_16b  = (upd_len4 != 4'd0) && (({1'b0, upd_pc[3:0]} + {1'b0, upd_len4}) <= 5'd16);

    wire [5:0]  bht_rd_idx  = (upd_valid && upd_btype == 2'd1) ? upd_bht_idx : f1_bht_idx;
    wire [1:0]  bht_rd_val  = (bht_wr_en_q && (bht_wr_idx_q == bht_rd_idx)) ? bht_wr_val_q : bht_ram[bht_rd_idx];
    wire [31:0] ras_rd_val  = (ras_wr_en_q && (ras_wr_idx_q == ras_tos_q))  ? ras_wr_val_q : ras_ram[ras_tos_q];

    wire        btb_we_c    = sweeping_q || (upd_valid && upd_taken && upd_in_16b);
    wire [7:0]  btb_waddr_c = sweeping_q ? sweep_idx_q : upd_idx;
    wire [7:0]  btb_idx_c   = btb_we_c ? btb_waddr_c : f1_idx;
    wire [71:0] btb_wdata_c = sweeping_q ? 72'd0 :
                              {epoch_q, upd_cs_d, upd_pc[3:0], upd_len4, upd_btype, upd_pc[31:12], upd_target};

    // Reset-free Single-Port Write-Through M10K BTB + logic/MLAB BHT/RAS.
    always_ff @(posedge clk_cpu) begin
        if (btb_we_c) begin
            btb_ram[btb_idx_c] <= btb_wdata_c;
            btb_rdata_q        <= btb_wdata_c;
        end else begin
            btb_rdata_q        <= btb_ram[btb_idx_c];
        end

        if (bht_wr_en_q) bht_ram[bht_wr_idx_q] <= bht_wr_val_q;
        if (ras_wr_en_q) ras_ram[ras_wr_idx_q] <= ras_wr_val_q;
    end

    // Pipeline F1 metadata to F2 to align with M10K synchronous read output.
    logic        f2_en_q;
    logic [19:0] f2_tag_q;
    logic [3:0]  f2_off_q;
    logic        f2_cs_d_q;
    logic [8:0]  f2_epoch_q;
    logic [1:0]  f2_bht_q;
    logic [31:0] f2_ras_top_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            epoch_q      <= 9'd1;
            sweeping_q   <= 1'b1;
            sweep_idx_q  <= 8'd0;
            ghr_q        <= 4'd0;
            ras_tos_q    <= 4'd0;
            f2_en_q      <= 1'b0;
            f2_tag_q     <= 20'd0;
            f2_off_q     <= 4'd0;
            f2_cs_d_q    <= 1'b0;
            f2_epoch_q   <= 9'd1;
            f2_bht_q     <= 2'b01;
            f2_ras_top_q <= 32'd0;
            bht_wr_en_q  <= 1'b0;
            bht_wr_idx_q <= 6'd0;
            bht_wr_val_q <= 2'b01;
            ras_wr_en_q  <= 1'b0;
            ras_wr_idx_q <= 4'd0;
            ras_wr_val_q <= 32'd0;
        end else begin
            bht_wr_en_q <= 1'b0;
            ras_wr_en_q <= 1'b0;

            if (sweeping_q) begin
                f2_en_q <= 1'b0;
                if (sweep_idx_q == 8'd255) begin
                    sweeping_q  <= 1'b0;
                    sweep_idx_q <= 8'd0;
                    epoch_q     <= 9'd1;
                end else begin
                    sweep_idx_q <= sweep_idx_q + 8'd1;
                end
            end else if (flush_all) begin
                ghr_q        <= 4'd0;
                ras_tos_q    <= 4'd0;
                f2_en_q      <= 1'b0;
                if (epoch_q == 9'h1FF) begin
                    sweeping_q  <= 1'b1;
                    sweep_idx_q <= 8'd0;
                end else begin
                    epoch_q <= epoch_q + 9'd1;
                end
            end else begin
                f2_en_q      <= lookup_en && (!btb_we_c || (btb_waddr_c == f1_idx));
                f2_tag_q     <= lookup_pc[31:12];
                f2_off_q     <= lookup_pc[3:0];
                f2_cs_d_q    <= lookup_cs_d;
                f2_epoch_q   <= epoch_q;
                f2_bht_q     <= bht_rd_val;
                f2_ras_top_q <= ras_rd_val;

                if (upd_valid) begin
                    if (upd_btype == 2'd1) begin
                        ghr_q        <= {ghr_q[2:0], upd_taken};
                        bht_wr_en_q  <= 1'b1;
                        bht_wr_idx_q <= upd_bht_idx;
                        if (upd_taken) begin
                            bht_wr_val_q <= (bht_rd_val != 2'b11) ? (bht_rd_val + 2'b01) : 2'b11;
                        end else begin
                            bht_wr_val_q <= (bht_rd_val != 2'b00) ? (bht_rd_val - 2'b01) : 2'b00;
                        end
                    end

                    if (upd_btype == 2'd2 && upd_taken) begin
                        ras_tos_q    <= ras_tos_q + 4'd1;
                        ras_wr_en_q  <= 1'b1;
                        ras_wr_idx_q <= ras_tos_q + 4'd1;
                        ras_wr_val_q <= upd_ret_pc;
                    end else if (upd_btype == 2'd3 && upd_taken) begin
                        ras_tos_q <= ras_tos_q - 4'd1;
                    end
                end
            end
        end
    end

    wire [8:0]  btb_epoch     = btb_rdata_q[71:63];
    wire        btb_cs_d      = btb_rdata_q[62];
    wire [3:0]  btb_start_off = btb_rdata_q[61:58];
    wire [3:0]  btb_len       = btb_rdata_q[57:54];
    wire [1:0]  btb_btype     = btb_rdata_q[53:52];
    wire [19:0] btb_tag       = btb_rdata_q[51:32];
    wire [31:0] btb_target    = btb_rdata_q[31:0];
    wire        btb_hit       = f2_en_q && !sweeping_q && (btb_epoch == f2_epoch_q) &&
                                (btb_cs_d == f2_cs_d_q) && (btb_len != 4'd0) &&
                                (btb_tag == f2_tag_q) && (btb_start_off >= f2_off_q);

    always_comb begin
        pred_btype   = btb_btype;
        pred_br_len  = btb_len;
        pred_end_len = ({1'b0, btb_start_off} + {1'b0, btb_len}) - {1'b0, f2_off_q};
        pred_target  = (btb_btype == 2'd3) ? f2_ras_top_q : btb_target;
        if (!btb_hit) begin
            pred_taken = 1'b0;
        end else if (btb_btype == 2'd1) begin
            pred_taken = f2_bht_q[1];
        end else begin
            pred_taken = 1'b1;
        end
    end

endmodule
