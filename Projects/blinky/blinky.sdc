derive_pll_clocks -create_base_clocks
create_clock -period 10 [get_ports clk_u59]
set_false_path -to [get_ports {leds[*]}]
