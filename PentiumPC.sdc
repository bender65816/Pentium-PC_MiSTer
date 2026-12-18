derive_pll_clocks
derive_clock_uncertainty

# Core PLLs are asynchronous to MiSTer framework clocks (pll_hdmi, pll_audio,
# spi_sck, hdmi_sck, h2f_user0_clk, FPGA_CLK*_50) and to each other.
# Single-group -asynchronous decouples each domain from every other clock.
set_clock_groups -asynchronous -group [get_clocks {emu|pll_sys_inst|*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pll_aud_inst|*|divclk}]
set_clock_groups -asynchronous -group [get_clocks {emu|pll_vga_inst|*|divclk}]

set_false_path -to [get_keepers {*_meta*}]

# Tighten pll_hdmi setup target during Fitter placement/routing so 148.54 MHz
# ascal DSP->LAB paths close across all corners in signoff TimeQuest STA.
if {[info exists ::TimeQuestInfo(nameofexecutable)] && $::TimeQuestInfo(nameofexecutable) eq "quartus_fit"} {
    set_clock_uncertainty -add -setup 0.460 \
        -from [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}] \
        -to   [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}]
}
