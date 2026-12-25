// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V 80 MHz STA wrapper for Track P2A (P55C + x87/MMX + 256 KB L2).

module p2a_sta_top #(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic       clk_cpu,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest
);
    import host_bus_pkg::*, p55c_fpu_mmx_pkg::*;

    localparam int IN_W  = $bits(host_rsp_t) + $bits(snoop_req_t) + $bits(cpu_sideband_t);
    localparam int OUT_W = $bits(host_req_t) + $bits(snoop_rsp_t) + $bits(snoop_rsp_t) + 32;

    logic [IN_W-1:0]  in_sr_q;
    host_rsp_t        mem_rsp;
    snoop_req_t       snoop_req;
    cpu_sideband_t    sideband;

    host_req_t        cpu_l2_req, mem_req;
    host_rsp_t        cpu_l2_rsp;
    snoop_rsp_t       cpu_snoop_rsp, l2_snoop_rsp;
    fpu_cmd_t         fpu_cmd;
    fpu_rsp_t         fpu_rsp;
    logic [31:0]      dbg_eip;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign {mem_rsp, snoop_req, sideband} = in_sr_q;

    p55c_core #(
        .DOS_ULTIMATE (DOS_ULTIMATE),
        .L1I_SIZE_KB  (DOS_ULTIMATE ? 32 : 16),
        .L1D_SIZE_KB  (DOS_ULTIMATE ? 32 : 16),
        .BTB_ENTRIES  (DOS_ULTIMATE ? 1024 : 512)
    ) u_p55c_core (
        .clk_cpu          (clk_cpu),
        .rst              (rst),
        .cfg_cpu_throttle (3'd0),
        .host_req         (cpu_l2_req),
        .host_rsp  (cpu_l2_rsp),
        .snoop_req (snoop_req),
        .snoop_rsp (cpu_snoop_rsp),
        .sideband  (sideband),
        .fpu_cmd   (fpu_cmd),
        .fpu_rsp   (fpu_rsp),
        .dbg_eip   (dbg_eip)
    );

    p55c_fpu_mmx #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_p55c_fpu_mmx (
        .clk_cpu (clk_cpu),
        .rst     (rst),
        .cmd     (fpu_cmd),
        .rsp     (fpu_rsp)
    );

    l2_cache #(
        .L2_SIZE_KB   (256),
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_l2_cache (
        .clk_cpu   (clk_cpu),
        .rst       (rst),
        .cpu_req   (cpu_l2_req),
        .cpu_rsp   (cpu_l2_rsp),
        .mem_req   (mem_req),
        .mem_rsp   (mem_rsp),
        .snoop_req (snoop_req),
        .snoop_rsp (l2_snoop_rsp)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {mem_req, cpu_snoop_rsp, l2_snoop_rsp, dbg_eip};

    always_comb begin
        out_fold = 8'd0;
        for (int i = 0; i < OUT_W; i = i + 1) begin
            out_fold[i & 7] ^= out_bus[i];
        end
    end

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            out_digest <= 8'd0;
        end else begin
            out_digest <= out_fold;
        end
    end

endmodule
