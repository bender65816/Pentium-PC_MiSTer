// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 16-entry reset-free synchronous M10K FWFT FIFO with same-cycle write bypass.
// Zero read-during-write hazard and zero Info 276007 M10K inference drops.

module sio_fifo_m10k #(
    parameter int WIDTH = 8
) (
    input  logic             clk,
    input  logic             rst,
    input  logic             clr,
    input  logic             single_mode, // 1 = 1-byte holding reg mode (16550 non-FIFO)
    input  logic             push,
    input  logic [WIDTH-1:0] wdata,
    input  logic             pop,
    output logic [WIDTH-1:0] rdata,
    output logic [4:0]       cnt,
    output logic             empty,
    output logic             full
);

    (* ramstyle = "M10K, no_rw_check" *) logic [WIDTH-1:0] mem [0:15];
    logic [WIDTH-1:0] ram_q;

    logic [3:0]       rptr_q, wptr_q;
    logic [4:0]       cnt_q;
    logic             byp_en_q;
    logic [WIDTH-1:0] byp_data_q;

    assign cnt   = cnt_q;
    assign empty = (cnt_q == 5'd0);
    assign full  = single_mode ? (cnt_q != 5'd0) : (cnt_q == 5'd16);

    wire do_pop  = !clr && pop && !empty;
    wire do_push = !clr && push && (single_mode || !full || do_pop);

    wire [3:0] next_rptr = do_pop ? (rptr_q + 4'd1) : rptr_q;
    wire [3:0] ram_waddr = single_mode ? 4'd0 : wptr_q;
    wire [3:0] ram_raddr = single_mode ? 4'd0 : next_rptr;

    // Dedicated reset-free synchronous M10K read/write block.
    always_ff @(posedge clk) begin
        if (do_push) begin
            mem[ram_waddr] <= wdata;
        end
        ram_q <= mem[ram_raddr];
    end

    assign rdata = byp_en_q ? byp_data_q : ram_q;

    always_ff @(posedge clk) begin
        if (rst || clr) begin
            rptr_q     <= 4'd0;
            wptr_q     <= 4'd0;
            cnt_q      <= 5'd0;
            byp_en_q   <= 1'b0;
            byp_data_q <= '0;
        end else if (single_mode) begin
            rptr_q <= 4'd0;
            if (do_push) begin
                wptr_q     <= 4'd1;
                cnt_q      <= 5'd1;
                byp_en_q   <= 1'b1;
                byp_data_q <= wdata;
            end else if (do_pop) begin
                wptr_q   <= 4'd0;
                cnt_q    <= 5'd0;
                byp_en_q <= 1'b0;
            end
        end else begin
            if (do_push && (ram_waddr == ram_raddr)) begin
                byp_en_q   <= 1'b1;
                byp_data_q <= wdata;
            end else begin
                byp_en_q <= 1'b0;
            end

            if (do_push) begin
                wptr_q <= wptr_q + 4'd1;
            end
            if (do_pop) begin
                rptr_q <= rptr_q + 4'd1;
            end
            case ({do_push, do_pop})
                2'b10:   cnt_q <= cnt_q + 5'd1;
                2'b01:   cnt_q <= cnt_q - 5'd1;
                default: ;
            endcase
        end
    end

endmodule
