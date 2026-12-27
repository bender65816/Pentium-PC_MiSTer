// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Standalone Cyclone V synthesis/STA wrapper for Track P1D (W83977TF Super I/O).

module p1d_syn_top
    import isa_pkg::*;
(
    input  logic       clk_cpu,
    input  logic       rst,
    input  logic       in_shift_en,
    input  logic [7:0] in_data,
    output logic [7:0] out_digest
);

    localparam int IN_W  = 3 + $bits(isa_req_t) + 2*$bits(blk_hps_i_t) + 1 + 11 + 25 + 16 + 32 + 3 + 64 + 32;
    localparam int OUT_W = $bits(isa_rsp_t) + 2*$bits(blk_hps_o_t) + 4 + 32 + 3;

    logic [IN_W-1:0]      in_sr_q;
    logic [2:0]           cfg_cpu_freq;
    isa_req_t             isa_req;
    blk_hps_i_t [1:0]     fdd_blk_i;
    logic                 awe_mfben;
    logic [10:0]          ps2_key;
    logic [24:0]          ps2_mouse;
    logic [15:0]          ps2_mouse_ext;
    logic [31:0]          uart_speed;
    logic                 uart_rxd, uart_cts, uart_dsr;
    logic [31:0]          joy0, joy1;
    logic [15:0]          joy_a0, joy_a1;

    isa_rsp_t             isa_rsp;
    blk_hps_o_t [1:0]     fdd_blk_o;
    logic                 uart_txd, uart_rts, uart_dtr, midi_txd;
    logic signed [15:0]   aux_pcm_l, aux_pcm_r;
    logic                 kbc_a20_gate, kbc_a20_we, kbc_rc_pulse;

    always_ff @(posedge clk_cpu) begin
        if (rst) begin
            in_sr_q <= '0;
        end else if (in_shift_en) begin
            in_sr_q <= {in_sr_q[IN_W-9:0], in_data};
        end
    end

    assign {cfg_cpu_freq, isa_req, fdd_blk_i, awe_mfben, ps2_key, ps2_mouse, ps2_mouse_ext,
            uart_speed, uart_rxd, uart_cts, uart_dsr, joy0, joy1, joy_a0, joy_a1} = in_sr_q;

    superio_w83977tf u_dut (
        .clk_cpu       (clk_cpu),
        .pci_ce        (1'b1),
        .cfg_cpu_freq  (cfg_cpu_freq),
        .cfg_pci_div3  (1'b0),
        .rst           (rst),
        .por_rst       (rst),
        .isa_req       (isa_req),
        .isa_rsp       (isa_rsp),
        .fdd_blk_i     (fdd_blk_i),
        .fdd_blk_o     (fdd_blk_o),
        .awe_mfben      (awe_mfben),
        .mpu_io_en      (in_sr_q[0]),
        .mpu_io_base    (in_sr_q[11:1]),
        .game_io_en     (in_sr_q[12]),
        .game_io_base   (in_sr_q[21:13]),
        .sb_claims_irq9 (in_sr_q[22]),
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
        .midi_rxd      (in_sr_q[23]),
        .midi_txd      (midi_txd),
        .joy0          (joy0),
        .joy1          (joy1),
        .joy_a0        (joy_a0),
        .joy_a1        (joy_a1),
        .aux_pcm_l     (aux_pcm_l),
        .aux_pcm_r     (aux_pcm_r),
        .a20_state_i   (kbc_a20_gate),
        .kbc_a20_gate  (kbc_a20_gate),
        .kbc_a20_we    (kbc_a20_we),
        .kbc_rc_pulse  (kbc_rc_pulse)
    );

    logic [OUT_W-1:0] out_bus;
    logic [7:0]       out_fold;
    assign out_bus = {isa_rsp, fdd_blk_o, uart_txd, uart_rts, uart_dtr, midi_txd, aux_pcm_l, aux_pcm_r,
                      kbc_a20_gate, kbc_a20_we, kbc_rc_pulse};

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
