// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1D: Winbond W83977TF Super I/O & legacy ISA.

module superio_w83977tf
    import isa_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        pci_ce,
    input  logic        rst,
    input  isa_req_t    isa_req,
    output isa_rsp_t    isa_rsp,
    input  logic        awe_mfben,
    input  logic [10:0] ps2_key,
    input  logic [24:0] ps2_mouse,
    input  logic [15:0] ps2_mouse_ext,
    input  logic        uart_rxd,
    output logic        uart_txd
);

    logic [7:0] scratch_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            scratch_q <= 8'h00;
        end else if (pci_ce && isa_req.iow && !isa_req.aen && (isa_req.addr[15:0] == 16'h03FF)) begin
            scratch_q <= isa_req.wdata[7:0];
        end
    end

    always_comb begin
        isa_rsp = isa_rsp_idle();
        if (isa_req.ior && !isa_req.aen && (isa_req.addr[15:0] == 16'h03FF)) begin
            isa_rsp.claim = 1'b1;
            isa_rsp.rdata = {24'd0, scratch_q};
        end
        if (awe_mfben && isa_req.iow && !isa_req.aen &&
            ((isa_req.addr[15:0] == 16'h0330) || (isa_req.addr[15:0] == 16'h0331))) begin
            isa_rsp.iochk_n = 1'b0;
        end
        uart_txd = 1'b1;
    end

endmodule
