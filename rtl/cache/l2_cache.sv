// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1A: 256 KB 4-way write-back M10K L2 cache.

module l2_cache
    import host_bus_pkg::*;
#(
    parameter int L2_SIZE_KB = 256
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

    logic snoop_ack_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            snoop_ack_q <= 1'b0;
        end else begin
            snoop_ack_q <= snoop_req.valid;
        end
    end

    always_comb begin
        mem_req         = cpu_req;
        cpu_rsp         = mem_rsp;
        snoop_rsp       = SNOOP_RSP_IDLE;
        snoop_rsp.ready = snoop_ack_q;
    end

endmodule
