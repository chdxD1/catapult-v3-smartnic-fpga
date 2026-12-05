derive_pll_clocks -create_base_clocks
create_clock -period 10 [get_ports clk_u59]
create_clock -period 10 [get_ports clk_pcie1]
create_clock -period 1.5515 [get_ports clk_y6]
set_false_path -to [get_ports {leds[*]}]
set_false_path -from [get_ports pcie1_perstn]
# single-group statements: each of these clocks is asynchronous to every other clock
set_clock_groups -asynchronous -group [get_clocks clk_u59]
set_clock_groups -asynchronous -group [get_clocks clk_y6]
# clock-domain crossings in niclisten.v all go through registers named sync_*; the capture RAMs are dual-clock
set_false_path -to [get_registers {*sync_*}]
# lock/ready status bits are asynchronous status sampled by a PIO
set_false_path -to [get_registers {*pio_lstat*}]
# each NIC lane's recovered clock domain is asynchronous to everything else (control bits are quasi-static or toggle-synchronised)
foreach i {0 1 2 3} { set_clock_groups -asynchronous -group [get_clocks "u_sys|phy|g_xcvr_native_insts\[$i\]|*"] }
# npor is generated on clk_u59 and released once, 5 ms after configuration
set_false_path -from [get_registers {por_cnt[19]}]
