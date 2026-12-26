// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1F (AWE32 + GUS + SDRAM).

module p1f_syn_top
    import isa_pkg::*, aud_sdram_pkg::*;
(
    input  logic        clk_cpu,
    input  logic        clk_aud,
    input  logic        clk_sdram,
    input  logic        rst,
    input  logic        in_shift_en,
    input  logic [7:0]  in_data,
    input  logic [15:0] sdram_dq_i,
    output logic [7:0]  out_digest,
    output logic [7:0]  out_aud_digest,
    output logic [7:0]  out_sdr_digest
);

    localparam int IN_W  = 2 + $bits(isa_req_t) + $bits(aud_ioctl_rom_t);
    localparam int OUT_W = $bits(isa_rsp_t) + 2 + 12 + 11;

    logic [IN_W-1:0]  in_sr_q;
    logic [1:0]       aud_mode_bits;
    isa_req_t         isa_req;
    aud_ioctl_rom_t   ioctl_rom;

    isa_rsp_t         isa_rsp;
    logic             ioctl_wait, awe_mfben, mpu_io_en, game_io_en, sb_claims_irq9;
    logic [10:0]      mpu_io_base;
    logic [11:3]      game_io_base;
    aud_pcm_t         pcm_out;
    logic             cdda_need_unused, cdda_empty_unused;

    logic             sdram_cke, sdram_dq_oe, sdram_dqml, sdram_dqmh;
    logic             sdram_ncs, sdram_ncas, sdram_nras, sdram_nwe;
    logic [12:0]      sdram_a;
    logic [1:0]       sdram_ba;
    logic [15:0]      sdram_dq_o;
    logic [15:0]      sdram_dq_i_q;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    always_ff @(posedge clk_sdram) begin
        sdram_dq_i_q <= sdram_dq_i;
    end

    assign {aud_mode_bits, isa_req, ioctl_rom} = in_sr_q;

    audio_subsys #(
        .ENABLE_AWE32 (1'b1),
        .ENABLE_GUS   (1'b1)
    ) u_dut (
        .clk_cpu     (clk_cpu),
        .pci_ce      (1'b1),
        .clk_aud     (clk_aud),
        .clk_sdram   (clk_sdram),
        .rst         (rst),
        .soft_rst    (1'b0),
        .aud_mode    (aud_mode_e'(aud_mode_bits)),
        .isa_req     (isa_req),
        .isa_rsp     (isa_rsp),
        .ioctl_rom   (ioctl_rom),
        .ioctl_wait  (ioctl_wait),
        .awe_mfben      (awe_mfben),
        .mpu_io_en      (mpu_io_en),
        .mpu_io_base    (mpu_io_base),
        .game_io_en     (game_io_en),
        .game_io_base   (game_io_base),
        .sb_claims_irq9 (sb_claims_irq9),
        .cdda_in        (CDDA_STREAM_IDLE),
        .cdda_need_data (cdda_need_unused),
        .cdda_fifo_empty(cdda_empty_unused),
        .pcm_out        (pcm_out),
        .sdram_cke   (sdram_cke),
        .sdram_a     (sdram_a),
        .sdram_ba    (sdram_ba),
        .sdram_dq_o  (sdram_dq_o),
        .sdram_dq_oe (sdram_dq_oe),
        .sdram_dq_i  (sdram_dq_i_q),
        .sdram_dqml  (sdram_dqml),
        .sdram_dqmh  (sdram_dqmh),
        .sdram_ncs   (sdram_ncs),
        .sdram_ncas  (sdram_ncas),
        .sdram_nras  (sdram_nras),
        .sdram_nwe   (sdram_nwe)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {isa_rsp, ioctl_wait, awe_mfben, mpu_io_en, mpu_io_base,
                      game_io_en, game_io_base, sb_claims_irq9};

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

    always_ff @(posedge clk_aud) begin
        out_aud_digest <= pcm_out.left[23:16] ^ pcm_out.left[15:8] ^ pcm_out.left[7:0] ^
                          pcm_out.right[23:16] ^ pcm_out.right[15:8] ^ pcm_out.right[7:0] ^
                          {7'd0, pcm_out.valid_44k1};
    end

    always_ff @(posedge clk_sdram) begin
        out_sdr_digest <= sdram_dq_o[15:8] ^ sdram_dq_o[7:0] ^ sdram_a[7:0] ^
                          {sdram_a[12:8], sdram_ba, sdram_cke} ^
                          {1'b0, sdram_dq_oe, sdram_dqml, sdram_dqmh, sdram_ncs, sdram_ncas, sdram_nras, sdram_nwe};
    end

endmodule
