create_clock -name clk_cpu   -period 25.000 [get_ports {clk_cpu}]
create_clock -name clk_aud   -period 22.144 [get_ports {clk_aud}]
create_clock -name clk_sdram -period 11.072 [get_ports {clk_sdram}]
derive_clock_uncertainty
set_clock_groups -asynchronous \
    -group [get_clocks {clk_cpu}] \
    -group [get_clocks {clk_aud clk_sdram}]
set_false_path -to [get_keepers {*_meta*}]
set_false_path -from [get_ports {rst in_shift_en in_data[*] sdram_dq_i[*]}]
set_false_path -to   [get_ports {out_digest[*] out_aud_digest[*] out_sdr_digest[*]}]
