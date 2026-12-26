// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
`ifndef VERILATOR
`timescale 1ns/10ps
`endif

module pll_aud #(
    parameter [0:0] ENABLE_SDRAM_CLK = 1'b1
) (
    input  wire refclk,
    input  wire rst,
    output wire outclk_0, // clk_aud:       45.158400 MHz (1024 * 44.1 kHz)
    output wire outclk_1, // clk_sdram:     90.316800 MHz (2048 * 44.1 kHz)
    output wire outclk_2, // sdram_clk_pin: 90.316800 MHz (-2500 ps phase shift)
    output wire locked
);
`ifdef VERILATOR
    wire _unused_ok  = &{1'b0, ENABLE_SDRAM_CLK};
    assign outclk_0 = refclk;
    assign outclk_1 = ENABLE_SDRAM_CLK ? refclk : 1'b0;
    assign outclk_2 = ENABLE_SDRAM_CLK ? refclk : 1'b0;
    assign locked   = ~rst;
`else
    generate
        if (ENABLE_SDRAM_CLK) begin : gen_with_sdram
            altera_pll #(
                .fractional_vco_multiplier("true"),
                .reference_clock_frequency("108.000000 MHz"),
                .operation_mode("direct"),
                .number_of_clocks(3),
                .output_clock_frequency0("45.158400 MHz"),
                .phase_shift0("0 ps"),
                .duty_cycle0(50),
                .output_clock_frequency1("90.316800 MHz"),
                .phase_shift1("0 ps"),
                .duty_cycle1(50),
                .output_clock_frequency2("90.316800 MHz"),
                .phase_shift2("8535 ps"),
                .duty_cycle2(50),
                .pll_type("General"),
                .pll_subtype("General")
            ) altera_pll_i (
                .rst      (rst),
                .outclk   ({outclk_2, outclk_1, outclk_0}),
                .locked   (locked),
                .fboutclk (),
                .fbclk    (1'b0),
                .refclk   (refclk)
            );
        end else begin : gen_aud_only
            assign outclk_1 = 1'b0;
            assign outclk_2 = 1'b0;

            altera_pll #(
                .fractional_vco_multiplier("true"),
                .reference_clock_frequency("108.000000 MHz"),
                .operation_mode("direct"),
                .number_of_clocks(1),
                .output_clock_frequency0("45.158400 MHz"),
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
        end
    endgenerate
`endif
endmodule
