create_clock -name clk_cpu  -period 9.523 [get_ports {clk_cpu}]
create_clock -name clk_vram -period 8.333 [get_ports {clk_vram}]
create_clock -name clk_vga  -period 9.259 [get_ports {clk_vga}]
derive_clock_uncertainty
set_clock_groups -asynchronous -group [get_clocks {clk_cpu}] -group [get_clocks {clk_vram}] -group [get_clocks {clk_vga}]
set_false_path -to [get_keepers {*_meta*}]
set_false_path -from [get_ports {rst in_shift_en in_data[*]}]
set_false_path -to   [get_ports {out_cpu_digest[*] out_vram_digest[*] out_vga_digest[*]}]
