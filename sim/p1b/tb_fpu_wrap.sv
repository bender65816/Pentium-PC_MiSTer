// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Simulation-only unpacked port wrapper for Verilator C++ oracle testbench.

module tb_fpu_wrap
    import p55c_fpu_mmx_pkg::*;
#(
    parameter bit DOS_ULTIMATE = 1'b0
) (
    input  logic        clk_cpu,
    input  logic        rst,

    input  logic        cmd_valid,
    input  logic        cmd_is_mmx,
    input  logic        cmd_is_fwait,
    input  logic [2:0]  cmd_esc_op,
    input  logic [7:0]  cmd_modrm,
    input  logic [7:0]  cmd_mmx_op,
    input  logic        cmd_has_mem,
    input  logic [1:0]  cmd_mem_sz,
    input  logic [63:0] cmd_mem_rdata_lo,
    input  logic [15:0] cmd_mem_rdata_hi,
    input  logic [31:0] cmd_gpr_rdata,
    input  logic [7:0]  cmd_imm8,
    input  logic        cmd_cr0_em,
    input  logic        cmd_cr0_ts,
    input  logic        cmd_cr0_mp,
    input  logic        cmd_cr0_ne,
    input  logic        cmd_ignne_n,
    input  logic        cmd_fninit_rst,
    input  logic        cmd_flush,
    input  logic        cmd_env_mode_32,
    input  logic        cmd_env_prot_mode,
    input  logic [31:0] cmd_fip,
    input  logic [15:0] cmd_fcs,
    input  logic [31:0] cmd_fdp,
    input  logic [15:0] cmd_fds,
    input  logic        cmd_env_rd_valid,
    input  logic        cmd_env_wr_valid,
    input  logic [4:0]  cmd_env_idx,
    input  logic [31:0] cmd_env_wdata,

    output logic        rsp_ready,
    output logic        rsp_busy,
    output logic        rsp_fwait_stall,
    output logic        rsp_wb_valid,
    output logic        rsp_wb_mem_we,
    output logic [1:0]  rsp_wb_mem_sz,
    output logic [63:0] rsp_wb_wdata_lo,
    output logic [15:0] rsp_wb_wdata_hi,
    output logic        rsp_wb_gpr_we,
    output logic [31:0] rsp_wb_gpr_wdata,
    output logic        rsp_wb_cc_we,
    output logic [3:0]  rsp_wb_c3c2c1c0,
    output logic [31:0] rsp_env_rdata,
    output logic        rsp_ferr_n,
    output logic        rsp_fault_ud,
    output logic        rsp_fault_nm,
    output logic        rsp_fault_mf
);

    fpu_cmd_t cmd;
    fpu_rsp_t rsp;

    always_comb begin
        cmd               = FPU_CMD_IDLE;
        cmd.valid         = cmd_valid;
        cmd.is_mmx        = cmd_is_mmx;
        cmd.is_fwait      = cmd_is_fwait;
        cmd.esc_op        = cmd_esc_op;
        cmd.modrm         = cmd_modrm;
        cmd.mmx_op        = cmd_mmx_op;
        cmd.has_mem       = cmd_has_mem;
        cmd.mem_sz        = fpu_mem_sz_e'(cmd_mem_sz);
        cmd.mem_rdata     = {cmd_mem_rdata_hi, cmd_mem_rdata_lo};
        cmd.gpr_rdata     = cmd_gpr_rdata;
        cmd.imm8          = cmd_imm8;
        cmd.cr0_em        = cmd_cr0_em;
        cmd.cr0_ts        = cmd_cr0_ts;
        cmd.cr0_mp        = cmd_cr0_mp;
        cmd.cr0_ne        = cmd_cr0_ne;
        cmd.ignne_n       = cmd_ignne_n;
        cmd.fninit_rst    = cmd_fninit_rst;
        cmd.flush         = cmd_flush;
        cmd.env_mode_32   = cmd_env_mode_32;
        cmd.env_prot_mode = cmd_env_prot_mode;
        cmd.fip           = cmd_fip;
        cmd.fcs           = cmd_fcs;
        cmd.fdp           = cmd_fdp;
        cmd.fds           = cmd_fds;
        cmd.env_rd_valid  = cmd_env_rd_valid;
        cmd.env_wr_valid  = cmd_env_wr_valid;
        cmd.env_idx       = cmd_env_idx;
        cmd.env_wdata     = cmd_env_wdata;
    end

    p55c_fpu_mmx #(
        .DOS_ULTIMATE (DOS_ULTIMATE)
    ) u_dut (
        .clk_cpu (clk_cpu),
        .rst     (rst),
        .cmd     (cmd),
        .rsp     (rsp)
    );

    assign rsp_ready        = rsp.ready;
    assign rsp_busy         = rsp.busy;
    assign rsp_fwait_stall  = rsp.fwait_stall;
    assign rsp_wb_valid     = rsp.wb_valid;
    assign rsp_wb_mem_we    = rsp.wb_mem_we;
    assign rsp_wb_mem_sz    = rsp.wb_mem_sz;
    assign rsp_wb_wdata_lo  = rsp.wb_wdata[63:0];
    assign rsp_wb_wdata_hi  = rsp.wb_wdata[79:64];
    assign rsp_wb_gpr_we    = rsp.wb_gpr_we;
    assign rsp_wb_gpr_wdata = rsp.wb_gpr_wdata;
    assign rsp_wb_cc_we     = rsp.wb_cc_we;
    assign rsp_wb_c3c2c1c0  = rsp.wb_c3c2c1c0;
    assign rsp_env_rdata    = rsp.env_rdata;
    assign rsp_ferr_n       = rsp.ferr_n;
    assign rsp_fault_ud     = rsp.fault_ud;
    assign rsp_fault_nm     = rsp.fault_nm;
    assign rsp_fault_mf     = rsp.fault_mf;

endmodule
