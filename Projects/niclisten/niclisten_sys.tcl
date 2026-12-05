# Platform Designer system for niclisten: PCIe endpoint (as pcie_leds) + 4 RX-only transceiver channels on the
# NIC-facing lanes (mell_rx[3:0], refclk Y6 644.53125 MHz) to find out what the ConnectX-4 Lx transmits.
# Enhanced PCS, 66-bit interface (block synchronizer on, 64b/66b decoder and descrambler OFF -> software does it).
# BAR0 (128 KiB):
#   0x00000 pio_leds, 0x00010 pio_magic, 0x00020 pio_uptime, 0x00030 pio_scratch, 0x00040 sysid, 0x00050 pio_status (PCIe)
#   0x00060 pio_lctl  (rw): [3:0] unused, [7:4] rx_set_locktoref, [11:8] rx_set_locktodata, [12] arm toggle,
#                           [13] capture every cycle (ignore data_valid), [14] transceiver reset (level), [15] LEDs show locks
#   0x00070 pio_lstat (ro): [3:0] lockedtoref, [7:4] lockedtodata, [11:8] blk_lock, [15:12] rx_ready, [19:16] cal_busy,
#                           [23:20] capture done, [27:24] data_valid (sampled)
#   0x00080/90/A0/B0 pio_freq0..3 (ro): rx_clkout frequency of lane n in Hz (edges of rx_clkout/1024 per second x 1024)
#   0x10000/0x14000/0x18000/0x1C000 cap0..3: 1024 x 128-bit captured rx_parallel_data words per lane
# Rate: set NIC_RATE (Mbps) in the environment before qsys-script; default 10312.5 (40GbE lane). 12890.625 = x20.
# Mode: file niclisten.mode containing "blocksync" (66-bit interface, block synchronizer, sysid 0xCA7A0003) or "raw"
# (64-bit pass-through, no block sync, every PMA word reaches the fabric; sysid 0xCA7A0004); default blocksync.
# (A file, not an environment variable: qsys-script's Jacl does not see the environment.) The host tool reads the sysid.
package require -exact qsys 25.1
set rate [expr {[info exists ::env(NIC_RATE)] ? $::env(NIC_RATE) : 10312.5}]
set mode "blocksync"
if {[file exists niclisten.mode]} { set fh [open niclisten.mode]; set mode [string trim [read $fh]]; close $fh }
set raw [string equal $mode "raw"]
puts "NIC lane rate: $rate Mbps, PCS mode: $mode"
create_system niclisten_sys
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
set_instance_parameter_value hip subsystem_device_id_hwtcl 1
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
                      pio_freq0 Input 32 0  pio_freq1 Input 32 0  pio_freq2 Input 32 0  pio_freq3 Input 32 0} {
    add_instance $n altera_avalon_pio
    set_instance_parameter_value $n direction $dir
    set_instance_parameter_value $n width $w
    set_instance_parameter_value $n resetValue $rv
}
add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id [expr {$raw ? 3396993028 : 3396993027}]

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
set_instance_parameter_value phy duplex_mode rx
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
set_instance_parameter_value phy enable_port_rx_enh_data_valid 1
set_instance_parameter_value phy enable_port_rx_is_lockedtodata 1
set_instance_parameter_value phy enable_port_rx_is_lockedtoref 1
set_instance_parameter_value phy enable_ports_rx_manual_cdr_mode 1
set_instance_parameter_value phy enable_simple_interface 0

add_instance rst altera_xcvr_reset_control
set_instance_parameter_value rst CHANNELS 4
set_instance_parameter_value rst RX_ENABLE 1
set_instance_parameter_value rst TX_ENABLE 0
set_instance_parameter_value rst TX_PLL_ENABLE 0
set_instance_parameter_value rst RX_PER_CHANNEL 1
set_instance_parameter_value rst SYS_CLK_IN_MHZ 100
set_instance_parameter_value rst gui_rx_auto_reset 1

set slaves {pio_leds pio_magic pio_uptime pio_scratch pio_status pio_lctl pio_lstat pio_freq0 pio_freq1 pio_freq2 pio_freq3 sysid}
foreach m $slaves {
    add_connection hip.coreclkout_hip $m.clk
    add_connection hip.app_nreset_status $m.reset
}
foreach m {cap0 cap1 cap2 cap3} {
    add_connection hip.coreclkout_hip $m.clk1
    add_connection hip.app_nreset_status $m.reset1
}
foreach {m port base} {pio_leds s1 0x00000  pio_magic s1 0x00010  pio_uptime s1 0x00020  pio_scratch s1 0x00030
                       sysid control_slave 0x00040  pio_status s1 0x00050  pio_lctl s1 0x00060  pio_lstat s1 0x00070
                       pio_freq0 s1 0x00080  pio_freq1 s1 0x00090  pio_freq2 s1 0x000A0  pio_freq3 s1 0x000B0
                       cap0 s1 0x10000  cap1 s1 0x14000  cap2 s1 0x18000  cap3 s1 0x1C000} {
    add_connection hip.rxm_bar0 $m.$port
    set_connection_parameter_value hip.rxm_bar0/$m.$port baseAddress $base
}

# exports
proc export_if {name src type} { eval add_interface $name $type; set_interface_property $name EXPORT_OF $src }
export_if pcie_refclk hip.refclk {clock sink}
export_if pcie_npor hip.npor {conduit end}
export_if pcie_serial hip.hip_serial {conduit end}
export_if pcie_ctrl hip.hip_ctrl {conduit end}
export_if pcie_status hip.hip_status {conduit end}
export_if pcie_speed hip.currentspeed {conduit end}
foreach p {leds magic uptime scratch status lctl lstat freq0 freq1 freq2 freq3} { export_if $p pio_$p.external_connection {conduit end} }
foreach n {cap0 cap1 cap2 cap3} {
    export_if ${n}_clk2 $n.clk2 {clock sink}
    export_if ${n}_reset2 $n.reset2 {reset sink}
    export_if ${n}_s2 $n.s2 {avalon slave}
}
# every interface of the PHY and the reset controller goes to the top level; wiring is done in niclisten.v
foreach inst {phy rst} {
    foreach i [get_instance_interfaces $inst] {
        switch [get_instance_interface_property $inst $i CLASS_NAME] {
            clock_sink   { set t {clock sink} }
            clock_source { set t {clock source} }
            reset_sink   { set t {reset sink} }
            default      { set t {conduit end} }
        }
        export_if ${inst}_$i $inst.$i $t
    }
}
save_system niclisten_sys.qsys
