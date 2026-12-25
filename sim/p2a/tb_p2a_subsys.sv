// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Fused Track P2A simulation top: p55c_core + p55c_fpu_mmx + 256 KB l2_cache.

module tb_p2a_subsys
    import host_bus_pkg::*, p55c_fpu_mmx_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic          clk_cpu,
    input  logic          rst,

    // Backing memory / chipset bus (downstream of 256 KB L2)
    output logic          mem_req_valid,
    output logic          mem_req_is_io,
    output logic          mem_req_is_code,
    output logic          mem_req_is_special,
    output logic [2:0]    mem_req_special_cyc,
    output logic          mem_req_smiact_n,
    output logic          mem_req_we,
    output logic          mem_req_lock,
    output logic          mem_req_burst4,
    output logic [31:0]   mem_req_addr,
    output logic [63:0]   mem_req_wdata,
    output logic [7:0]    mem_req_be,

    input  logic          mem_rsp_ready,
    input  logic          mem_rsp_rvalid,
    input  logic [63:0]   mem_rsp_rdata,
    input  logic          mem_rsp_ken_n,

    // DMA snoop interface
    input  logic          snoop_req_valid,
    input  logic          snoop_req_inv,
    input  logic [26:0]   snoop_req_addr,
    output logic          snoop_rsp_ready,
    output logic          snoop_rsp_hit_dirty,
    output logic          snoop_rsp_wb_done,

    // Sideband pins
    input  logic          sb_intr,
    input  logic          sb_nmi,
    input  logic          sb_smi_n,
    input  logic          sb_init_n,
    input  logic          sb_a20m_n,
    input  logic          sb_ignne_n,
    input  logic          sb_stpclk_n,
    input  logic          sb_cpurst,

    // Debug & FPU sideband outputs
    output logic [31:0]   dbg_eip,
    output logic          cpu_req_lock,
    output logic          fpu_ferr_n,
    output logic          fpu_busy
);

    host_req_t     cpu_l2_req, l2_mem_req;
    host_rsp_t     cpu_l2_rsp, l2_mem_rsp;
    snoop_req_t    snoop_req;
    snoop_rsp_t    cpu_snoop_rsp, l2_snoop_rsp;
    cpu_sideband_t sideband;
    fpu_cmd_t      fpu_cmd;
    fpu_rsp_t      fpu_rsp;

    always_comb begin
        l2_mem_rsp.ready  = mem_rsp_ready;
        l2_mem_rsp.rvalid = mem_rsp_rvalid;
        l2_mem_rsp.rdata  = mem_rsp_rdata;
        l2_mem_rsp.ken_n  = mem_rsp_ken_n;

        snoop_req.valid   = snoop_req_valid;
        snoop_req.inv     = snoop_req_inv;
        snoop_req.addr    = snoop_req_addr;

        sideband.intr     = sb_intr;
        sideband.nmi      = sb_nmi;
        sideband.smi_n    = sb_smi_n;
        sideband.init_n   = sb_init_n;
        sideband.a20m_n   = sb_a20m_n;
        sideband.ignne_n  = sb_ignne_n;
        sideband.stpclk_n = sb_stpclk_n;
        sideband.cpurst   = sb_cpurst;
    end

    p55c_core #(
        .DOS_ULTIMATE (DOS_ULTIMATE),
        .L1I_SIZE_KB  (DOS_ULTIMATE ? 32 : 16),
        .L1D_SIZE_KB  (DOS_ULTIMATE ? 32 : 16),
        .BTB_ENTRIES  (DOS_ULTIMATE ? 1024 : 512)
    ) u_core (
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
    ) u_fpu_mmx (
        .clk_cpu (clk_cpu),
        .rst     (rst),
        .cmd     (fpu_cmd),
        .rsp     (fpu_rsp)
    );

    l2_cache #(
        .L2_SIZE_KB   (256),
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_l2 (
        .clk_cpu   (clk_cpu),
        .rst       (rst),
        .cpu_req   (cpu_l2_req),
        .cpu_rsp   (cpu_l2_rsp),
        .mem_req   (l2_mem_req),
        .mem_rsp   (l2_mem_rsp),
        .snoop_req (snoop_req),
        .snoop_rsp (l2_snoop_rsp)
    );

    assign mem_req_valid       = l2_mem_req.valid;
    assign mem_req_is_io       = l2_mem_req.is_io;
    assign mem_req_is_code     = l2_mem_req.is_code;
    assign mem_req_is_special  = l2_mem_req.is_special;
    assign mem_req_special_cyc = l2_mem_req.special_cyc;
    assign mem_req_smiact_n    = l2_mem_req.smiact_n;
    assign mem_req_we          = l2_mem_req.we;
    assign mem_req_lock        = l2_mem_req.lock;
    assign mem_req_burst4      = l2_mem_req.burst4;
    assign mem_req_addr        = l2_mem_req.addr;
    assign mem_req_wdata       = l2_mem_req.wdata;
    assign mem_req_be          = l2_mem_req.be;

    assign snoop_rsp_ready     = cpu_snoop_rsp.ready & l2_snoop_rsp.ready;
    assign snoop_rsp_hit_dirty = cpu_snoop_rsp.hit_dirty | l2_snoop_rsp.hit_dirty;
    assign snoop_rsp_wb_done   = cpu_snoop_rsp.wb_done | l2_snoop_rsp.wb_done;
    assign cpu_req_lock        = cpu_l2_req.valid && cpu_l2_req.lock;
    assign fpu_ferr_n          = fpu_rsp.ferr_n;
    assign fpu_busy            = fpu_rsp.busy;

endmodule
