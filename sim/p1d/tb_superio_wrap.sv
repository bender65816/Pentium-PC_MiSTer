// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Thin Verilator harness wrapper flattening isa_pkg structs for tb_superio.cpp.

module tb_superio_wrap
    import isa_pkg::*;
#(
    parameter bit USE_MLAB = 1'b0
) (
    input  logic               clk_cpu,
    input  logic               pci_ce,
    input  logic               rst,

    // ISA request
    input  logic               isa_ior,
    input  logic               isa_iow,
    input  logic               isa_memr,
    input  logic               isa_memw,
    input  logic               isa_aen,
    input  logic [23:0]        isa_addr,
    input  logic [31:0]        isa_wdata,
    input  logic [3:0]         isa_be,
    input  logic [7:0]         isa_dack,
    input  logic               isa_tc,

    // ISA response
    output logic               isa_claim,
    output logic               isa_iochrdy,
    output logic               isa_iochk_n,
    output logic [31:0]        isa_rdata,
    output logic [15:0]        isa_irq,
    output logic [7:0]         isa_drq,

    // Floppy A & B HPS block channels
    input  logic [1:0]         fdd_img_mounted,
    input  logic [1:0]         fdd_img_readonly,
    input  logic [63:0]        fdd_img_size_0,
    input  logic [63:0]        fdd_img_size_1,
    input  logic [1:0]         fdd_sd_ack,
    input  logic [8:0]         fdd_sd_buff_addr,
    input  logic [15:0]        fdd_sd_buff_dout,
    input  logic               fdd_sd_buff_wr,

    output logic [31:0]        fdd_sd_lba_0,
    output logic [31:0]        fdd_sd_lba_1,
    output logic [5:0]         fdd_sd_blk_cnt_0,
    output logic [5:0]         fdd_sd_blk_cnt_1,
    output logic [1:0]         fdd_sd_rd,
    output logic [1:0]         fdd_sd_wr,
    output logic [15:0]        fdd_sd_buff_din_0,
    output logic [15:0]        fdd_sd_buff_din_1,

    // Sideband / I/O
    input  logic               awe_mfben,
    input  logic               game_io_en,
    input  logic [11:3]        game_io_base,
    input  logic               sb_claims_irq9,
    input  logic [10:0]        ps2_key,
    input  logic [24:0]        ps2_mouse,
    input  logic [15:0]        ps2_mouse_ext,
    input  logic [31:0]        uart_speed,
    input  logic               uart_rxd,
    output logic               uart_txd,
    input  logic               uart_cts,
    input  logic               uart_dsr,
    output logic               uart_rts,
    output logic               uart_dtr,
    input  logic               midi_rxd,
    output logic               midi_txd,
    input  logic [31:0]        joy0,
    input  logic [31:0]        joy1,
    input  logic [15:0]        joy_a0,
    input  logic [15:0]        joy_a1,
    output logic signed [15:0] aux_pcm_l,
    output logic signed [15:0] aux_pcm_r
);

    isa_req_t         isa_req;
    isa_rsp_t         isa_rsp;
    blk_hps_i_t [1:0] fdd_blk_i;
    blk_hps_o_t [1:0] fdd_blk_o;

    always_comb begin
        isa_req.ior   = isa_ior;
        isa_req.iow   = isa_iow;
        isa_req.memr  = isa_memr;
        isa_req.memw  = isa_memw;
        isa_req.aen   = isa_aen;
        isa_req.addr  = isa_addr;
        isa_req.wdata = isa_wdata;
        isa_req.be    = isa_be;
        isa_req.dack  = isa_dack;
        isa_req.tc    = isa_tc;

        fdd_blk_i[0].img_mounted  = fdd_img_mounted[0];
        fdd_blk_i[0].img_readonly = fdd_img_readonly[0];
        fdd_blk_i[0].img_size     = fdd_img_size_0;
        fdd_blk_i[0].sd_ack       = fdd_sd_ack[0];
        fdd_blk_i[0].sd_buff_addr = fdd_sd_buff_addr;
        fdd_blk_i[0].sd_buff_dout = fdd_sd_buff_dout;
        fdd_blk_i[0].sd_buff_wr   = fdd_sd_buff_wr;

        fdd_blk_i[1].img_mounted  = fdd_img_mounted[1];
        fdd_blk_i[1].img_readonly = fdd_img_readonly[1];
        fdd_blk_i[1].img_size     = fdd_img_size_1;
        fdd_blk_i[1].sd_ack       = fdd_sd_ack[1];
        fdd_blk_i[1].sd_buff_addr = fdd_sd_buff_addr;
        fdd_blk_i[1].sd_buff_dout = fdd_sd_buff_dout;
        fdd_blk_i[1].sd_buff_wr   = fdd_sd_buff_wr;
    end

    logic kbc_a20_gate_unused, kbc_a20_we_unused, kbc_rc_pulse_unused;

    superio_w83977tf #(
        .USE_MLAB (USE_MLAB)
    ) u_dut (
        .clk_cpu       (clk_cpu),
        .pci_ce        (pci_ce),
        .cfg_cpu_freq  (3'd0),
        .cfg_pci_div3  (1'b0),
        .rst           (rst),
        .por_rst       (rst),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp),
        .fdd_blk_i     (fdd_blk_i),
        .fdd_blk_o     (fdd_blk_o),
        .awe_mfben      (awe_mfben),
        .mpu_io_en      (1'b1),
        .mpu_io_base    (11'h198),
        .game_io_en     (game_io_en),
        .game_io_base   (game_io_base),
        .sb_claims_irq9 (sb_claims_irq9),
        .ps2_key        (ps2_key),
        .ps2_mouse     (ps2_mouse),
        .ps2_mouse_ext (ps2_mouse_ext),
        .uart_speed    (uart_speed),
        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd),
        .uart_cts      (uart_cts),
        .uart_dsr      (uart_dsr),
        .uart_rts      (uart_rts),
        .uart_dtr      (uart_dtr),
        .midi_rxd      (midi_rxd),
        .midi_txd      (midi_txd),
        .joy0          (joy0),
        .joy1          (joy1),
        .joy_a0        (joy_a0),
        .joy_a1        (joy_a1),
        .aux_pcm_l     (aux_pcm_l),
        .aux_pcm_r     (aux_pcm_r),
        .a20_state_i   (kbc_a20_gate_unused),
        .kbc_a20_gate  (kbc_a20_gate_unused),
        .kbc_a20_we    (kbc_a20_we_unused),
        .kbc_rc_pulse  (kbc_rc_pulse_unused)
    );

    assign isa_claim        = isa_rsp.claim;
    assign isa_iochrdy      = isa_rsp.iochrdy;
    assign isa_iochk_n      = isa_rsp.iochk_n;
    assign isa_rdata        = isa_rsp.rdata;
    assign isa_irq          = isa_rsp.irq;
    assign isa_drq          = isa_rsp.drq;

    assign fdd_sd_lba_0      = fdd_blk_o[0].sd_lba;
    assign fdd_sd_lba_1      = fdd_blk_o[1].sd_lba;
    assign fdd_sd_blk_cnt_0  = fdd_blk_o[0].sd_blk_cnt;
    assign fdd_sd_blk_cnt_1  = fdd_blk_o[1].sd_blk_cnt;
    assign fdd_sd_rd         = {fdd_blk_o[1].sd_rd, fdd_blk_o[0].sd_rd};
    assign fdd_sd_wr         = {fdd_blk_o[1].sd_wr, fdd_blk_o[0].sd_wr};
    assign fdd_sd_buff_din_0 = fdd_blk_o[0].sd_buff_din;
    assign fdd_sd_buff_din_1 = fdd_blk_o[1].sd_buff_din;

endmodule
