package require ::quartus::sta
set proj_name "et6k_syn"
project_open $proj_name
create_timing_netlist
read_sdc
update_timing_netlist
report_timing -setup -npaths 20 -from_clock clk_cpu -to_clock clk_cpu -detail summary -file "output_files/crit_paths.txt"
project_close
