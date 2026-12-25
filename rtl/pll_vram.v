// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Dedicated Cyclone V integer PLL (120.000 MHz default, 1200 MHz VCO, zero DSM
// jitter) + matched IOE altddio_out SDRAM_CLK pad forwarder for ET6000 MDRAM.
// Reference: Cyclone V Handbook, Volume 1 (CV-5V2).
`ifndef VERILATOR
`timescale 1ns/10ps
`endif

module pll_vram #(
    parameter        FREQ_MHZ       = "120.000000 MHz",
    parameter        PHASE_SHIFT_PS = "4167 ps",
    parameter [0:0]  ENABLE_DDIO    = 1'b1
) (
    input  wire refclk,   // 50.0 MHz CLK_50M
    input  wire rst,
    output wire outclk_0, // clk_vram:  120.000000 MHz (0 ps, fabric + IOE regs)
    output wire outclk_1, // SDRAM_CLK: 120.000000 MHz (+4167 ps = +180 deg, altddio_out pad)
    output wire locked
);
`ifdef VERILATOR
    wire _unused_ok = &{1'b0, ENABLE_DDIO, FREQ_MHZ[0], PHASE_SHIFT_PS[0]};
    assign outclk_0 = refclk;
    assign outclk_1 = refclk;
    assign locked   = ~rst;
`else
    wire pll_clk_1;

    altera_pll #(
        .fractional_vco_multiplier("false"),
        .reference_clock_frequency("50.0 MHz"),
        .operation_mode("direct"),
        .number_of_clocks(2),
        .output_clock_frequency0(FREQ_MHZ),
        .phase_shift0("0 ps"),
        .duty_cycle0(50),
        .output_clock_frequency1(FREQ_MHZ),
        .phase_shift1(PHASE_SHIFT_PS),
        .duty_cycle1(50),
        .pll_type("General"),
        .pll_subtype("General")
    ) altera_pll_i (
        .rst      (rst),
        .outclk   ({pll_clk_1, outclk_0}),
        .locked   (locked),
        .fboutclk (),
        .fbclk    (1'b0),
        .refclk   (refclk)
    );

    generate
        if (ENABLE_DDIO) begin : gen_ddio_clk
            altddio_out #(
                .extend_oe_disable("OFF"),
                .intended_device_family("Cyclone V"),
                .invert_output("OFF"),
                .lpm_hint("UNUSED"),
                .lpm_type("altddio_out"),
                .oe_reg("UNREGISTERED"),
                .power_up_high("OFF"),
                .width(1)
            ) sdram_clk_ddr (
                .datain_h   (1'b1),
                .datain_l   (1'b0),
                .outclock   (pll_clk_1),
                .dataout    (outclk_1),
                .aclr       (1'b0),
                .aset       (1'b0),
                .oe         (1'b1),
                .outclocken (1'b1),
                .sclr       (1'b0),
                .sset       (1'b0)
            );
        end else begin : gen_direct_clk
            assign outclk_1 = pll_clk_1;
        end
    endgenerate
`endif
endmodule
