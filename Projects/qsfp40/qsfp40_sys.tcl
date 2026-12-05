# Platform Designer system for qsfp40: PCIe endpoint (as pcie_leds) + 4 duplex 10GBASE-R channels on the QSFP lanes
# (qsfp_rx/tx[3:0] through the DS250DF810 retimer), ATX PLL + CDR reference Y5 644.53125 MHz, 10.3125 Gb/s per lane
# = 40GbE lane rate. TX sends XGMII idles (or test frames); RX gives XGMII + block lock / hi-BER per lane.
# Also carries the bus 1 I2C master (retimer 0x22, QSFP module 0x50) so one bitstream can program the retimer.
# BAR0 (128 KiB):
#   0x00000 pio_leds, 0x00010 pio_magic, 0x00020 pio_uptime, 0x00030 pio_scratch, 0x00040 sysid (0xCA7A0005), 0x00050 pio_status
#   0x00060 pio_lctl  (rw): [7:4] rx_set_locktoref, [11:8] rx_set_locktodata, [12] arm toggle, [13] capture every cycle,
#                           [14] transceiver reset (level), [15] LEDs show locks, [16] tx: 0 idles / 1 test frames,
#                           [17] clear counters toggle, [21:18] serial loopback per lane, [25:22] tx_enh_data_valid? (unused)
#   0x00070 pio_lstat (ro): [3:0] lockedtoref, [7:4] lockedtodata, [11:8] blk_lock, [15:12] rx_ready, [19:16] hi_ber,
#                           [23:20] capture done, [27:24] tx_ready, [28] pll_locked, [29] pll_cal_busy, [30] QSFP ModPrsL
#   0x00080/90/A0/B0 pio_freq0..3 (ro): rx_clkout frequency per lane (Hz; 156.25 MHz expected)
#   0x000C0/D0/E0/F0 pio_sop0..3  (ro): XGMII start characters seen (= frames) per lane
#   0x00100/110/120/130 pio_err0..3 (ro): XGMII error characters (0xFE) per lane
#   0x00140/150/160/170 pio_idle0..3 (ro): all-idle XGMII words per lane
#   0x00200 i2c1 (Avalon I2C master, bus 1: DS250DF810 0x22, QSFP 0x50)
#   0x10000/0x14000/0x18000/0x1C000 cap0..3: 1024 x 128-bit captured words per lane ([63:0] data, [71:64] XGMII control,
#                           [72] blk_lock, [73] hi_ber, [74] data_valid, [95:76] raw rx_control)
package require -exact qsys 25.1
create_system qsfp40_sys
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
set_instance_parameter_value hip subsystem_device_id_hwtcl 5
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

# 128-bit pipelined bridge directly behind the hard IP: decouples the hip's read-data path from the slave mux
# (without it the hip -> capture RAM / register mux path misses timing at 250 MHz and the endpoint hangs)
add_instance front altera_avalon_mm_bridge
set_instance_parameter_value front DATA_WIDTH 128
set_instance_parameter_value front ADDRESS_WIDTH 17
set_instance_parameter_value front USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value front MAX_BURST_SIZE 1
set_instance_parameter_value front MAX_PENDING_RESPONSES 4
set_instance_parameter_value front PIPELINE_COMMAND 1
set_instance_parameter_value front PIPELINE_RESPONSE 1
# 32-bit bridge in front of the PIOs and the I2C core (the I2C CSR needs single 32-bit accesses)
add_instance bridge altera_avalon_mm_bridge
set_instance_parameter_value bridge DATA_WIDTH 32
set_instance_parameter_value bridge ADDRESS_WIDTH 12
set_instance_parameter_value bridge USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value bridge MAX_BURST_SIZE 1
set_instance_parameter_value bridge MAX_PENDING_RESPONSES 1

set pios {pio_leds Output 9 85  pio_magic Input 32 0  pio_uptime Input 32 0  pio_scratch Output 32 0  pio_status Input 32 0
          pio_lctl Output 32 0  pio_lstat Input 32 0}
foreach n {freq sop err idle} { foreach i {0 1 2 3} { lappend pios pio_$n$i Input 32 0 } }
foreach {n dir w rv} $pios {
    add_instance $n altera_avalon_pio
    set_instance_parameter_value $n direction $dir
    set_instance_parameter_value $n width $w
    set_instance_parameter_value $n resetValue $rv
}
add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993029
add_instance i2c1 altera_avalon_i2c
set_instance_parameter_value i2c1 FIFO_DEPTH 16

foreach n {cap0 cap1 cap2 cap3} {
    add_instance $n altera_avalon_onchip_memory2
    set_instance_parameter_value $n memorySize 16384
    set_instance_parameter_value $n dataWidth 128
    set_instance_parameter_value $n dualPort 1
    set_instance_parameter_value $n singleClockOperation 0
    set_instance_parameter_value $n writable 1
    set_instance_parameter_value $n initMemContent 0
}

# transceivers: ATX PLL (TX serial clock 5156.25 MHz = 10.3125 Gb/s) + 4 duplex 10GBASE-R channels + reset controller
add_instance pll altera_xcvr_atx_pll_a10
set_instance_parameter_value pll set_output_clock_frequency 5156.25
set_instance_parameter_value pll set_auto_reference_clock_frequency 644.53125
set_instance_parameter_value pll enable_pld_atx_cal_busy_port 1

add_instance phy altera_xcvr_native_a10
set_instance_parameter_value phy protocol_mode teng_baser_mode
set_instance_parameter_value phy duplex_mode duplex
set_instance_parameter_value phy channels 4
set_instance_parameter_value phy set_data_rate 10312.5
set_instance_parameter_value phy set_cdr_refclk_freq 644.53125
set_instance_parameter_value phy rx_ppm_detect_threshold 1000
set_instance_parameter_value phy enable_simple_interface 0
set_instance_parameter_value phy enh_pcs_pma_width 40
set_instance_parameter_value phy enh_pld_pcs_width 66
set_instance_parameter_value phy enh_tx_scram_seed 288230376151711743
set_instance_parameter_value phy enh_tx_64b66b_enable 1
set_instance_parameter_value phy enh_rx_64b66b_enable 1
set_instance_parameter_value phy enh_tx_scram_enable 1
set_instance_parameter_value phy enh_rx_descram_enable 1
set_instance_parameter_value phy enh_rx_blksync_enable 1
set_instance_parameter_value phy enh_txfifo_mode {Phase compensation}
set_instance_parameter_value phy enh_rxfifo_mode 10GBase-R
set_instance_parameter_value phy enable_port_rx_enh_blk_lock 1
set_instance_parameter_value phy enable_port_rx_enh_highber 1
set_instance_parameter_value phy enable_port_rx_enh_data_valid 1
set_instance_parameter_value phy enable_port_rx_is_lockedtodata 1
set_instance_parameter_value phy enable_port_rx_is_lockedtoref 1
set_instance_parameter_value phy enable_ports_rx_manual_cdr_mode 1
set_instance_parameter_value phy enable_port_rx_seriallpbken 1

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

foreach i {0 1 2 3} { add_connection pll.tx_serial_clk phy.tx_serial_clk0_ch$i }

# clocks / resets / fabric
add_connection hip.coreclkout_hip front.clk
add_connection hip.app_nreset_status front.reset
add_connection hip.rxm_bar0 front.s0
set_connection_parameter_value hip.rxm_bar0/front.s0 baseAddress 0x00000
add_connection hip.coreclkout_hip bridge.clk
add_connection hip.app_nreset_status bridge.reset
add_connection front.m0 bridge.s0
set_connection_parameter_value front.m0/bridge.s0 baseAddress 0x00000
set slaves {sysid}
foreach {n dir w rv} $pios { lappend slaves $n }
foreach m $slaves {
    add_connection hip.coreclkout_hip $m.clk
    add_connection hip.app_nreset_status $m.reset
}
add_connection hip.coreclkout_hip i2c1.clock
add_connection hip.app_nreset_status i2c1.reset_sink
set base 0
foreach {n dir w rv} $pios {
    add_connection bridge.m0 $n.s1
    set_connection_parameter_value bridge.m0/$n.s1 baseAddress [format 0x%05x $base]
    incr base 16
    if {[string equal $n "pio_scratch"]} { set base 0x50 }
}
add_connection bridge.m0 sysid.control_slave
set_connection_parameter_value bridge.m0/sysid.control_slave baseAddress 0x00040
add_connection bridge.m0 i2c1.csr
set_connection_parameter_value bridge.m0/i2c1.csr baseAddress 0x00200
foreach {m b} {cap0 0x10000 cap1 0x14000 cap2 0x18000 cap3 0x1C000} {
    add_connection hip.coreclkout_hip $m.clk1
    add_connection hip.app_nreset_status $m.reset1
    add_connection front.m0 $m.s1
    set_connection_parameter_value front.m0/$m.s1 baseAddress $b
}

proc export_if {name src type} { eval add_interface $name $type; set_interface_property $name EXPORT_OF $src }
export_if pcie_refclk hip.refclk {clock sink}
export_if pcie_npor hip.npor {conduit end}
export_if pcie_serial hip.hip_serial {conduit end}
export_if pcie_ctrl hip.hip_ctrl {conduit end}
export_if pcie_status hip.hip_status {conduit end}
export_if pcie_speed hip.currentspeed {conduit end}
foreach {n dir w rv} $pios { export_if [string range $n 4 end] $n.external_connection {conduit end} }
export_if i2c1 i2c1.i2c_serial {conduit end}
foreach n {cap0 cap1 cap2 cap3} {
    export_if ${n}_clk2 $n.clk2 {clock sink}
    export_if ${n}_reset2 $n.reset2 {reset sink}
    export_if ${n}_s2 $n.s2 {avalon slave}
}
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
save_system qsfp40_sys.qsys
