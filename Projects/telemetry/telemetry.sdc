derive_pll_clocks -create_base_clocks
create_clock -period 10 [get_ports clk_u59]
create_clock -period 10 [get_ports clk_pcie1]
set_false_path -to [get_ports {leds[*]}]
set_false_path -from [get_ports pcie1_perstn]
# clk_u59 only drives the heartbeat and the seconds counter sampled by pio_uptime: asynchronous to the PCIe clocks
set_clock_groups -asynchronous -group [get_clocks clk_u59]
set_false_path -from [get_ports {sda_ch2 scl_ch2}]
set_false_path -to [get_ports {sda_ch2 scl_ch2}]
set_false_path -from [get_ports {io_u22[*] io_j11[*]}]
set_false_path -to [get_ports {io_u22[*] oe_u22 dir_u22[*]}]
set_false_path -from [get_ports {sda_ch1 scl_ch1 modprsl}]
set_false_path -to [get_ports {sda_ch1 scl_ch1}]
