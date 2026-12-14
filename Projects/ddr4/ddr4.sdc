derive_pll_clocks -create_base_clocks
create_clock -period 10 [get_ports clk_u59]
create_clock -period 10 [get_ports clk_pcie1]
set_false_path -to [get_ports {leds[*]}]
set_false_path -from [get_ports {pcie1_perstn sda_ch2 scl_ch2}]
set_false_path -to [get_ports {sda_ch2 scl_ch2}]
# single-group statements: each clock asynchronous to everything else
set_clock_groups -asynchronous -group [get_clocks clk_u59]
# every clock of an EMIF instance (reference, VCO, PHY and user clocks) forms one group: ddrtest crosses between the
# PCIe core clock and the user clock with synchronizers and registers that stand still while they are read
set_clock_groups -asynchronous -group [get_clocks {u_sys|emif_top*}]
set_clock_groups -asynchronous -group [get_clocks {u_sys|emif_bot*}]
set_false_path -from [get_registers {por_cnt[19]}]
