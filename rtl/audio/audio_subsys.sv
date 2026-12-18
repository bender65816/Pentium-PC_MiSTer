// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Phase 0 placeholder for Track P1F: AWE32 + GUS GF1 + 128 MB GPIO SDRAM.

module audio_subsys
    import isa_pkg::*, aud_sdram_pkg::*;
(
    input  logic           clk_cpu,
    input  logic           pci_ce,
    input  logic           clk_aud,
    input  logic           clk_sdram,
    input  logic           rst,
    input  aud_mode_e      aud_mode,
    input  isa_req_t       isa_req,
    output isa_rsp_t       isa_rsp,
    input  aud_ioctl_rom_t ioctl_rom,
    output logic           ioctl_wait,
    output logic           awe_mfben,
    output aud_pcm_t       pcm_out,
    output logic           sdram_cke,
    output logic [12:0]    sdram_a,
    output logic [1:0]     sdram_ba,
    output logic [15:0]    sdram_dq_o,
    output logic           sdram_dq_oe,
    input  logic [15:0]    sdram_dq_i,
    output logic           sdram_dqml,
    output logic           sdram_dqmh,
    output logic           sdram_ncs,
    output logic           sdram_ncas,
    output logic           sdram_nras,
    output logic           sdram_nwe
);

    logic [9:0] frame_cnt_q;
    logic       rst_aud_meta1, rst_aud_meta2;
    logic       rst_sdr_meta1, rst_sdr_meta2;
    logic       sdr_cke_q;

    always_ff @(posedge clk_aud) begin
        rst_aud_meta1 <= rst;
        rst_aud_meta2 <= rst_aud_meta1;
        if (rst_aud_meta2) begin
            frame_cnt_q <= 10'd0;
        end else begin
            frame_cnt_q <= frame_cnt_q + 10'd1;
        end
    end

    always_ff @(posedge clk_sdram) begin
        rst_sdr_meta1 <= rst;
        rst_sdr_meta2 <= rst_sdr_meta1;
        sdr_cke_q     <= ~rst_sdr_meta2;
    end

    always_comb begin
        isa_rsp            = isa_rsp_idle();
        ioctl_wait         = 1'b0;
        awe_mfben          = 1'b0;
        pcm_out            = AUD_PCM_IDLE;
        pcm_out.valid_44k1 = (frame_cnt_q == 10'd1023);

        sdram_cke          = sdr_cke_q;
        sdram_a            = 13'd0;
        sdram_ba           = 2'd0;
        sdram_dq_o         = 16'd0;
        sdram_dq_oe        = 1'b0;
        sdram_dqml         = 1'b1;
        sdram_dqmh         = 1'b1;
        sdram_ncs          = 1'b1;
        sdram_ncas         = 1'b1;
        sdram_nras         = 1'b1;
        sdram_nwe          = 1'b1;
    end

endmodule
