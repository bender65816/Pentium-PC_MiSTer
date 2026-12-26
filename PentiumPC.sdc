derive_pll_clocks
derive_clock_uncertainty

# Core PLLs are asynchronous to MiSTer framework clocks (pll_hdmi, pll_audio,
# spi_sck, hdmi_sck, h2f_user0_clk, FPGA_CLK*_50) and to each other.
# Single-group -asynchronous decouples each domain from every other clock.
set_clock_groups -asynchronous -group [get_clocks {emu|pll_sys_inst|*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pll_aud_inst|*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pll_vga_inst|*|divclk}]

set_false_path -to [get_keepers {*_meta1*}]

# Dedicated 120.000 MHz ET6000 MDRAM integer PLL + +180 deg altddio_out SDRAM_CLK
set vram_clks [get_clocks -nowarn {emu|pll_vram_inst|*|divclk}]
if {[get_collection_size $vram_clks] > 0} {
    create_generated_clock -name sdram_clk_pin \
        -source [get_pins -compatibility_mode {emu|pll_vram_inst|altera_pll_i|*[1].*|divclk}] \
        [get_ports {SDRAM_CLK}]

    set_clock_groups -asynchronous -group [get_clocks {sdram_clk_pin emu|pll_vram_inst|*|divclk}]

    set_output_delay -max  1.75 -clock [get_clocks {sdram_clk_pin}] [get_ports {SDRAM_A[*] SDRAM_BA[*] SDRAM_DQ[*] SDRAM_DQML SDRAM_DQMH SDRAM_CKE SDRAM_nCS SDRAM_nRAS SDRAM_nCAS SDRAM_nWE}]
    set_output_delay -min -1.05 -clock [get_clocks {sdram_clk_pin}] [get_ports {SDRAM_A[*] SDRAM_BA[*] SDRAM_DQ[*] SDRAM_DQML SDRAM_DQMH SDRAM_CKE SDRAM_nCS SDRAM_nRAS SDRAM_nCAS SDRAM_nWE}]

    set_input_delay -max 6.35 -clock [get_clocks {sdram_clk_pin}] [get_ports {SDRAM_DQ[*]}]
    set_input_delay -min 2.95 -clock [get_clocks {sdram_clk_pin}] [get_ports {SDRAM_DQ[*]}]
    set_multicycle_path -from [get_clocks {sdram_clk_pin}] -to [get_clocks {emu|pll_vram_inst|altera_pll_i|*[0].*|divclk}] -setup -end 2

    set_false_path -to [get_ports {SDRAM_CLK}]

    if {[info exists ::TimeQuestInfo(nameofexecutable)] && $::TimeQuestInfo(nameofexecutable) eq "quartus_fit"} {
        set_clock_uncertainty -add -setup 0.350 \
            -from [get_clocks {emu|pll_vram_inst|*|divclk}] \
            -to   [get_clocks {emu|pll_vram_inst|*|divclk}]
    }
}

# Tighten pll_hdmi, pll_vga, & pll_sys setup targets during Fitter placement/routing
# so 148.54 MHz / 108 MHz ascal M10K->DSP and 80.0 MHz CPU/SoC paths close across all 4 corners.
if {[info exists ::TimeQuestInfo(nameofexecutable)] && $::TimeQuestInfo(nameofexecutable) eq "quartus_fit"} {
    set_clock_uncertainty -add -setup 1.450 \
        -from [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}] \
        -to   [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}]
    set_clock_uncertainty -add -setup 0.450 \
        -from [get_clocks {emu|pll_vga_inst|*|divclk}] \
        -to   [get_clocks {emu|pll_vga_inst|*|divclk}]
    set_clock_uncertainty -add -setup 0.650 \
        -from [get_clocks {emu|pll_sys_inst|*|divclk}] \
        -to   [get_clocks {emu|pll_sys_inst|*|divclk}]
    set_clock_uncertainty -add -setup 0.350 \
        -from [get_clocks {emu|pll_aud_inst|*|divclk}] \
        -to   [get_clocks {emu|pll_aud_inst|*|divclk}]
}
