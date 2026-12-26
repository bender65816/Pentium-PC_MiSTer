// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Dedicated Cyclone V integer PLL (120.000 MHz SDRAM + optional 108.000 MHz VGA
// sharing a single 1080 MHz VCO, zero DSM jitter, zero cascade jitter) + matched
// IOE altddio_out SDRAM_CLK pad forwarder for ET6000 MDRAM.
// Reference: Cyclone V Handbook, Volume 1 (CV-5V2).
`ifndef VERILATOR
`timescale 1ns/10ps
`endif

module pll_vram #(
    parameter        FREQ_MHZ           = "120.000000 MHz",
    parameter        PHASE_SHIFT_PS     = "4167 ps",
    parameter        VGA_FREQ_MHZ       = "108.000000 MHz",
    parameter        CAP_PHASE_SHIFT_PS = "1620 ps",
    parameter [0:0]  ENABLE_DDIO        = 1'b1,
    parameter [0:0]  ENABLE_VGA_CLK     = 1'b0
) (
    input  wire refclk,   // 50.0 MHz CLK_50M
    input  wire rst,
    output wire outclk_0, // clk_vram:     120.000000 MHz (0 ps, fabric + IOE output regs)
    output wire outclk_1, // SDRAM_CLK:    120.000000 MHz (+4167 ps = +180 deg, altddio_out pad)
    output wire outclk_2, // clk_vga:      108.000000 MHz (0 ps, when ENABLE_VGA_CLK=1)
    output wire outclk_3, // clk_vram_cap: 120.000000 MHz (+1389 ps = +60 deg, DQ IOE input regs)
    output wire locked
);
`ifdef VERILATOR
    wire _unused_ok = &{1'b0, ENABLE_DDIO, ENABLE_VGA_CLK, FREQ_MHZ[0], PHASE_SHIFT_PS[0], VGA_FREQ_MHZ[0], CAP_PHASE_SHIFT_PS[0]};
    assign outclk_0 = refclk;
    assign outclk_1 = refclk;
    assign outclk_2 = ENABLE_VGA_CLK ? refclk : 1'b0;
    assign outclk_3 = refclk;
    assign locked   = ~rst;
`else
    wire pll_clk_1;

    generate
        if (ENABLE_VGA_CLK) begin : gen_with_vga
            altera_pll #(
                .fractional_vco_multiplier("false"),
                .reference_clock_frequency("50.0 MHz"),
                .operation_mode("direct"),
                .number_of_clocks(4),
                .output_clock_frequency0(FREQ_MHZ),
                .phase_shift0("0 ps"),
                .duty_cycle0(50),
                .output_clock_frequency1(FREQ_MHZ),
                .phase_shift1(PHASE_SHIFT_PS),
                .duty_cycle1(50),
                .output_clock_frequency2(VGA_FREQ_MHZ),
                .phase_shift2("0 ps"),
                .duty_cycle2(50),
                .output_clock_frequency3(FREQ_MHZ),
                .phase_shift3(CAP_PHASE_SHIFT_PS),
                .duty_cycle3(50),
                .pll_type("General"),
                .pll_subtype("General")
            ) altera_pll_i (
                .rst      (rst),
                .outclk   ({outclk_3, outclk_2, pll_clk_1, outclk_0}),
                .locked   (locked),
                .fboutclk (),
                .fbclk    (1'b0),
                .refclk   (refclk)
            );
        end else begin : gen_vram_only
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
            assign outclk_2 = 1'b0;
            assign outclk_3 = outclk_0;
        end
    endgenerate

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
