derive_pll_clocks -create_base_clocks
create_clock -period 10 [get_ports clk_u59]
create_clock -period 10 [get_ports clk_pcie1]
set_false_path -to [get_ports {leds[*]}]
set_false_path -from [get_ports pcie1_perstn]
# clk_u59 only drives the heartbeat and the seconds counter sampled by pio_uptime: asynchronous to the PCIe clocks
set_clock_groups -asynchronous -group [get_clocks clk_u59]
