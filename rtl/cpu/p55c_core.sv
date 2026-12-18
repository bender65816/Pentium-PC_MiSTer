// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1A: P55C integer pipeline, MMU & L1I/L1D.

module p55c_core
    import host_bus_pkg::*, p55c_fpu_mmx_pkg::*;
(
    input  logic          clk_cpu,
    input  logic          rst,
    output host_req_t     host_req,
    input  host_rsp_t     host_rsp,
    input  snoop_req_t    snoop_req,
    output snoop_rsp_t    snoop_rsp,
    input  cpu_sideband_t sideband,
    output fpu_cmd_t      fpu_cmd,
    input  fpu_rsp_t      fpu_rsp,
    output logic [31:0]   dbg_eip
);

    logic [31:0] eip_q;
    logic        snoop_ack_q;

    always_ff @(posedge clk_cpu) begin
        if (rst || sideband.cpurst) begin
            eip_q       <= 32'hFFFF_FFF0;
            snoop_ack_q <= 1'b0;
        end else begin
            snoop_ack_q <= snoop_req.valid;
            if (host_rsp.rvalid) begin
                eip_q <= eip_q + 32'd4;
            end
        end
    end

    always_comb begin
        host_req          = host_req_idle();
        host_req.valid    = 1'b0;
        host_req.addr     = eip_q;
        fpu_cmd           = FPU_CMD_IDLE;
        snoop_rsp         = SNOOP_RSP_IDLE;
        snoop_rsp.ready   = snoop_ack_q;
        dbg_eip           = eip_q;
    end

endmodule
