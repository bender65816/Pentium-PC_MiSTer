// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1B: True 80-bit x87 FPU & 64-bit MMX SIMD.

module p55c_fpu_mmx
    import p55c_fpu_mmx_pkg::*;
(
    input  logic     clk_cpu,
    input  logic     rst,
    input  fpu_cmd_t cmd,
    output fpu_rsp_t rsp
);

    logic        wb_valid_q;
    logic [79:0] wb_data_q;

    always_ff @(posedge clk_cpu) begin
        if (rst || cmd.fninit_rst || cmd.flush) begin
            wb_valid_q <= 1'b0;
            wb_data_q  <= 80'd0;
        end else begin
            wb_valid_q <= cmd.valid;
            if (cmd.valid) begin
                wb_data_q <= cmd.mem_rdata ^ {48'd0, cmd.gpr_rdata};
            end
        end
    end

    always_comb begin
        rsp          = fpu_rsp_idle();
        rsp.wb_valid = wb_valid_q;
        rsp.wb_wdata = wb_data_q;
    end

endmodule
