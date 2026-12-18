// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
`ifndef VERILATOR
`timescale 1ns/10ps
`endif

module pll_vga (
    input  wire refclk,
    input  wire rst,
    output wire outclk_0, // clk_vga: 108.0 MHz TVP3026 pixel scanout clock
    output wire locked
);
`ifdef VERILATOR
    assign outclk_0 = refclk;
    assign locked   = ~rst;
`else
    altera_pll #(
        .fractional_vco_multiplier("false"),
        .reference_clock_frequency("50.0 MHz"),
        .operation_mode("direct"),
        .number_of_clocks(1),
        .output_clock_frequency0("108.000000 MHz"),
        .phase_shift0("0 ps"),
        .duty_cycle0(50),
        .pll_type("General"),
        .pll_subtype("General")
    ) altera_pll_i (
        .rst      (rst),
        .outclk   (outclk_0),
        .locked   (locked),
        .fboutclk (),
        .fbclk    (1'b0),
        .refclk   (refclk)
    );
`endif
endmodule
