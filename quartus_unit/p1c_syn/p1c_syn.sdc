create_clock -name clk_cpu -period 25.000 [get_ports {clk_cpu}]
derive_clock_uncertainty
set_false_path -from [get_ports {rst in_shift_en in_data[*]}]
set_false_path -to   [get_ports {out_digest[*]}]
