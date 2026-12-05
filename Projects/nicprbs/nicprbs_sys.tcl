# Platform Designer system for nicprbs: niclisten (raw 64-bit RX on the four ConnectX-4 Lx lanes) made duplex
# (same four channels, TX from an ATX PLL on Y6) so the FPGA can drive the NIC's receivers. Lane rate from the file
# nicprbs.rate (default 10312.5; 12890.625 for the NIC's native 4x12.89 mode). BAR0 register map:
#   0x0000 leds  0x0010 magic  0x0020 uptime  0x0030 scratch  0x0040 sysid (0xCA7A0008)  0x0050 pcie status
#   0x0060 lctl: [7:4] rx_set_locktoref, [11:8] rx_set_locktodata, [12] capture arm toggle, [13] capture-all,
#                [14] transceiver reset, [15] LEDs show locks, [17:16] TX pattern (0 PRBS31, 1 PRBS7, 2 1010 clock,
#                3 constant), [18] TX invert, [19] clear counters toggle, [23:20] serial loopback per lane, [24] RX checker pattern (0 PRBS31, 1 PRBS7), [25] RX expects the inverted sequence (ITU/Mellanox PRBS31)
#   0x0070 lstat: [3:0] lockedtoref, [7:4] lockedtodata, [11:8] tx_ready, [15:12] rx_ready, [19:16] rx_cal_busy,
#                [23:20] capture done, [27:24] rx data valid, [28] pll_locked, [29] pll_cal_busy
#   0x0080..B0 rx_clkout frequency per lane, 0x00C0..F0 PRBS error bits per lane, 0x0100..130 64-bit words per lane (both saturate at 2^32-1)
#   0x10000 + n*0x4000 capture RAM lane n (1024 x 128 bit)
# Build: tools/build.sh nicprbs (qsys-script + qsys-generate + quartus_sh)
package require -exact qsys 25.1
set rate 10312.5
if {[file exists nicprbs.rate]} { set fh [open nicprbs.rate]; set rate [string trim [read $fh]]; close $fh }
set raw 1
puts "NIC lane rate: $rate Mbps"
create_system nicprbs_sys
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AX115N4F40E3SG
set_project_property HIDE_FROM_IP_CATALOG true

add_instance hip altera_pcie_a10_hip
set_instance_parameter_value hip interface_type_hwtcl {Avalon-MM}
set_instance_parameter_value hip wrala_hwtcl 2
set_instance_parameter_value hip enable_hip_status_for_avmm_hwtcl 1
set_instance_parameter_value hip port_type_hwtcl {Native endpoint}
set_instance_parameter_value hip pcie_spec_version_hwtcl {3.0}
set_instance_parameter_value hip pll_refclk_freq_hwtcl {100 MHz}
set_instance_parameter_value hip vendor_id_hwtcl 4466
set_instance_parameter_value hip device_id_hwtcl 51834
set_instance_parameter_value hip revision_id_hwtcl 1
set_instance_parameter_value hip subsystem_vendor_id_hwtcl 4466
set_instance_parameter_value hip subsystem_device_id_hwtcl 8
set_instance_parameter_value hip class_code_hwtcl 16711680
set_instance_parameter_value hip bar0_type_hwtcl {32-bit non-prefetchable memory}
set_instance_parameter_value hip bar0_address_width_hwtcl 17
set_instance_parameter_value hip bar2_type_hwtcl {Disabled}
set_instance_parameter_value hip msi_multi_message_capable_hwtcl 1
set_instance_parameter_value hip cg_impl_cra_av_slave_port_hwtcl 0
set_instance_parameter_value hip maximum_payload_size_hwtcl 256
set_instance_parameter_value hip enable_example_design_qii_hwtcl 0
set_instance_parameter_value hip enable_example_design_sim_hwtcl 0
set_instance_parameter_value hip enable_example_design_synth_hwtcl 0
set_instance_parameter_value hip enable_example_design_tb_hwtcl 0

foreach {n dir w rv} {pio_leds Output 9 85  pio_magic Input 32 0  pio_uptime Input 32 0  pio_scratch Output 32 0
                      pio_status Input 32 0  pio_lctl Output 32 0  pio_lstat Input 32 0
                      pio_freq0 Input 32 0  pio_freq1 Input 32 0  pio_freq2 Input 32 0  pio_freq3 Input 32 0
                      pio_err0 Input 32 0  pio_err1 Input 32 0  pio_err2 Input 32 0  pio_err3 Input 32 0
                      pio_wrd0 Input 32 0  pio_wrd1 Input 32 0  pio_wrd2 Input 32 0  pio_wrd3 Input 32 0} {
    add_instance $n altera_avalon_pio
    set_instance_parameter_value $n direction $dir
    set_instance_parameter_value $n width $w
    set_instance_parameter_value $n resetValue $rv
}
add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993032

# capture RAMs: 1024 x 128 bit, dual port dual clock; s1 read by the host, s2 written in the lane's rx_clkout domain
foreach n {cap0 cap1 cap2 cap3} {
    add_instance $n altera_avalon_onchip_memory2
    set_instance_parameter_value $n memorySize 16384
    set_instance_parameter_value $n dataWidth 128
    set_instance_parameter_value $n dualPort 1
    set_instance_parameter_value $n singleClockOperation 0
    set_instance_parameter_value $n writable 1
    set_instance_parameter_value $n initMemContent 0
}

# Native PHY: 4 RX simplex channels, CDR refclk 644.53125 MHz
add_instance phy altera_xcvr_native_a10
set_instance_parameter_value phy protocol_mode basic_enh
set_instance_parameter_value phy duplex_mode duplex
set_instance_parameter_value phy channels 4
set_instance_parameter_value phy set_data_rate $rate
set_instance_parameter_value phy set_cdr_refclk_freq 644.53125
set_instance_parameter_value phy rx_ppm_detect_threshold 1000
set_instance_parameter_value phy enh_pcs_pma_width 64
set_instance_parameter_value phy enh_pld_pcs_width [expr {$raw ? 64 : 66}]
set_instance_parameter_value phy enh_rx_blksync_enable [expr {$raw ? 0 : 1}]
set_instance_parameter_value phy enable_port_rx_enh_blk_lock 1
set_instance_parameter_value phy enh_rx_descram_enable 0
set_instance_parameter_value phy enh_rx_64b66b_enable 0
set_instance_parameter_value phy enh_tx_64b66b_enable 0
set_instance_parameter_value phy enh_tx_scram_enable 0
set_instance_parameter_value phy enh_txfifo_mode {Phase compensation}
set_instance_parameter_value phy enh_rxfifo_mode {Phase compensation}
set_instance_parameter_value phy enable_port_rx_seriallpbken 1
# above 12.5 Gb/s the PMA model requires the 1.12 V VCCR/VCCT_GXB setting (the board runs its lanes at 12.89 / 25.78)
if {$rate > 12500} { set_instance_parameter_value phy anlg_voltage 1_1V }
set_instance_parameter_value phy enable_port_rx_enh_data_valid 1
set_instance_parameter_value phy enable_port_rx_is_lockedtodata 1
set_instance_parameter_value phy enable_port_rx_is_lockedtoref 1
set_instance_parameter_value phy enable_ports_rx_manual_cdr_mode 1
set_instance_parameter_value phy enable_simple_interface 0

# 128-bit pipelined bridge directly behind the hard IP (qsfp40am lesson: without it the hip -> register/capture-RAM
# read mux misses coreclkout timing and the endpoint can hang)
add_instance front altera_avalon_mm_bridge
set_instance_parameter_value front DATA_WIDTH 128
set_instance_parameter_value front ADDRESS_WIDTH 17
set_instance_parameter_value front USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value front MAX_BURST_SIZE 1
set_instance_parameter_value front MAX_PENDING_RESPONSES 4
set_instance_parameter_value front PIPELINE_COMMAND 1
set_instance_parameter_value front PIPELINE_RESPONSE 1
add_connection hip.coreclkout_hip front.clk
add_connection hip.app_nreset_status front.reset
add_connection hip.rxm_bar0 front.s0
set_connection_parameter_value hip.rxm_bar0/front.s0 baseAddress 0x00000
# 32-bit clock-crossing bridge: PIOs and sysid live in the 100 MHz clk_u59 domain (qsfp40am lesson: a 20-slave decoder
# behind the 250 MHz bridge misses setup, -0.57 ns here); the capture RAMs stay on the 128-bit front bridge.
add_instance bridge altera_avalon_mm_clock_crossing_bridge
set_instance_parameter_value bridge DATA_WIDTH 32
set_instance_parameter_value bridge ADDRESS_WIDTH 12
set_instance_parameter_value bridge USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value bridge MAX_BURST_SIZE 1
set_instance_parameter_value bridge COMMAND_FIFO_DEPTH 4
set_instance_parameter_value bridge RESPONSE_FIFO_DEPTH 4
set_instance_parameter_value bridge MASTER_SYNC_DEPTH 2
set_instance_parameter_value bridge SLAVE_SYNC_DEPTH 2
add_instance slow_clk clock_source
set_instance_parameter_value slow_clk clockFrequency 100000000
set_instance_parameter_value slow_clk resetSynchronousEdges {DEASSERT}
add_connection hip.coreclkout_hip bridge.s0_clk
add_connection hip.app_nreset_status bridge.s0_reset
add_connection slow_clk.clk bridge.m0_clk
add_connection slow_clk.clk_reset bridge.m0_reset
add_connection front.m0 bridge.s0
set_connection_parameter_value front.m0/bridge.s0 baseAddress 0x00000
# the NIC lanes are full duplex channels (TX_CHn and RX_CHn share one transceiver channel); one ATX PLL (refclk Y6) for TX
add_instance pll altera_xcvr_atx_pll_a10
set_instance_parameter_value pll set_output_clock_frequency [expr {$rate / 2.0}]
set_instance_parameter_value pll set_auto_reference_clock_frequency 644.53125
set_instance_parameter_value pll enable_pld_atx_cal_busy_port 1
foreach i {0 1 2 3} { add_connection pll.tx_serial_clk phy.tx_serial_clk0_ch$i }
add_instance rst altera_xcvr_reset_control
set_instance_parameter_value rst CHANNELS 4
set_instance_parameter_value rst RX_ENABLE 1
set_instance_parameter_value rst TX_ENABLE 1
set_instance_parameter_value rst TX_PLL_ENABLE 1
set_instance_parameter_value rst RX_PER_CHANNEL 1
set_instance_parameter_value rst TX_PER_CHANNEL 1
set_instance_parameter_value rst SYS_CLK_IN_MHZ 100
set_instance_parameter_value rst gui_rx_auto_reset 1
set_instance_parameter_value rst gui_pll_cal_busy 1

set slaves {pio_leds pio_magic pio_uptime pio_scratch pio_status pio_lctl pio_lstat pio_freq0 pio_freq1 pio_freq2 pio_freq3 pio_err0 pio_err1 pio_err2 pio_err3 pio_wrd0 pio_wrd1 pio_wrd2 pio_wrd3 sysid}
foreach m $slaves {
    add_connection slow_clk.clk $m.clk
    add_connection slow_clk.clk_reset $m.reset
}
foreach m {cap0 cap1 cap2 cap3} {
    add_connection hip.coreclkout_hip $m.clk1
    add_connection hip.app_nreset_status $m.reset1
}
foreach {m port base} {pio_leds s1 0x00000  pio_magic s1 0x00010  pio_uptime s1 0x00020  pio_scratch s1 0x00030
                       sysid control_slave 0x00040  pio_status s1 0x00050  pio_lctl s1 0x00060  pio_lstat s1 0x00070
                       pio_freq0 s1 0x00080  pio_freq1 s1 0x00090  pio_freq2 s1 0x000A0  pio_freq3 s1 0x000B0
                       pio_err0 s1 0x000C0  pio_err1 s1 0x000D0  pio_err2 s1 0x000E0  pio_err3 s1 0x000F0
                       pio_wrd0 s1 0x00100  pio_wrd1 s1 0x00110  pio_wrd2 s1 0x00120  pio_wrd3 s1 0x00130} {
    add_connection bridge.m0 $m.$port
    set_connection_parameter_value bridge.m0/$m.$port baseAddress $base
}
foreach {m port base} {cap0 s1 0x10000  cap1 s1 0x14000  cap2 s1 0x18000  cap3 s1 0x1C000} {
    add_connection front.m0 $m.$port
    set_connection_parameter_value front.m0/$m.$port baseAddress $base
}

# exports
proc export_if {name src type} { eval add_interface $name $type; set_interface_property $name EXPORT_OF $src }
export_if pcie_refclk hip.refclk {clock sink}
export_if pcie_npor hip.npor {conduit end}
export_if pcie_serial hip.hip_serial {conduit end}
export_if pcie_ctrl hip.hip_ctrl {conduit end}
export_if pcie_status hip.hip_status {conduit end}
export_if pcie_speed hip.currentspeed {conduit end}
export_if slow_clk slow_clk.clk_in {clock sink}
export_if slow_reset slow_clk.clk_in_reset {reset sink}
foreach p {leds magic uptime scratch status lctl lstat freq0 freq1 freq2 freq3 err0 err1 err2 err3 wrd0 wrd1 wrd2 wrd3} { export_if $p pio_$p.external_connection {conduit end} }
foreach n {cap0 cap1 cap2 cap3} {
    export_if ${n}_clk2 $n.clk2 {clock sink}
    export_if ${n}_reset2 $n.reset2 {reset sink}
    export_if ${n}_s2 $n.s2 {avalon slave}
}
# every interface of the PHY and the reset controller goes to the top level; wiring is done in niclisten.v
foreach inst {phy pll rst} {
    foreach i [get_instance_interfaces $inst] {
        if {[string equal $inst "pll"] && [string equal $i "tx_serial_clk"]} continue
        if {[string equal $inst "phy"] && [string match "tx_serial_clk0_*" $i]} continue
        switch [get_instance_interface_property $inst $i CLASS_NAME] {
            clock_sink   { set t {clock sink} }
            clock_source { set t {clock source} }
            reset_sink   { set t {reset sink} }
            default      { set t {conduit end} }
        }
        export_if ${inst}_$i $inst.$i $t
    }
}
save_system nicprbs_sys.qsys
