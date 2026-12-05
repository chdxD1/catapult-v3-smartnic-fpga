# Platform Designer system for pcie_leds: Arria 10 PCIe hard IP (Avalon-MM, Gen3 x8) -> BAR0 register map
#   0x0000 pio_leds    (rw, 9 bits, reset 0x055)
#   0x0010 pio_magic   (ro, 0xCA7A0001 from top level)
#   0x0020 pio_uptime  (ro, seconds since configuration, counted on the 100 MHz oscillator)
#   0x0030 pio_scratch (rw, 32 bits)
#   0x0040 sysid       (ro: id 0xCA7A0001, build timestamp)
#   0x0050 pio_status  (ro: [1:0] currentspeed, [5:2] lane_act, [10:6] ltssmstate, [11] dlup, [12] derr_rpl, [13] derr_cor_ext_rpl, [14] derr_cor_ext_rcv)
# Build:  qsys-script --script=pcie_leds_sys.tcl ; qsys-generate pcie_leds_sys.qsys --synthesis=VERILOG --part=10AX115N4F40E3SG
package require -exact qsys 25.1
create_system pcie_leds_sys
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AX115N4F40E3SG
set_project_property HIDE_FROM_IP_CATALOG true

add_instance hip altera_pcie_a10_hip
set_instance_parameter_value hip interface_type_hwtcl {Avalon-MM}
# wrala_hwtcl selects width/rate/datapath together. Plain Avalon-MM allows 2..17 only:
#   2 = Gen3 x4 128-bit 250 MHz (this design), 7 = Gen2 x8 128-bit 250 MHz (reference design).
#   Gen3 x8 (0/1) needs interface_type_hwtcl {Avalon-MM with DMA}.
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
set_instance_parameter_value hip bar0_address_width_hwtcl 16
set_instance_parameter_value hip bar2_type_hwtcl {Disabled}
set_instance_parameter_value hip msi_multi_message_capable_hwtcl 1
set_instance_parameter_value hip cg_impl_cra_av_slave_port_hwtcl 0
set_instance_parameter_value hip maximum_payload_size_hwtcl 256
set_instance_parameter_value hip enable_example_design_qii_hwtcl 0
set_instance_parameter_value hip enable_example_design_sim_hwtcl 0
set_instance_parameter_value hip enable_example_design_synth_hwtcl 0
set_instance_parameter_value hip enable_example_design_tb_hwtcl 0

add_instance pio_leds altera_avalon_pio
set_instance_parameter_value pio_leds direction {Output}
set_instance_parameter_value pio_leds width 9
set_instance_parameter_value pio_leds resetValue 85

add_instance pio_magic altera_avalon_pio
set_instance_parameter_value pio_magic direction {Input}
set_instance_parameter_value pio_magic width 32

add_instance pio_uptime altera_avalon_pio
set_instance_parameter_value pio_uptime direction {Input}
set_instance_parameter_value pio_uptime width 32

add_instance pio_scratch altera_avalon_pio
set_instance_parameter_value pio_scratch direction {Output}
set_instance_parameter_value pio_scratch width 32

add_instance pio_status altera_avalon_pio
set_instance_parameter_value pio_status direction {Input}
set_instance_parameter_value pio_status width 32

add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993025

# clocks: everything on the hard IP's coreclkout_hip; resets from app_nreset_status
foreach m {pio_leds pio_magic pio_uptime pio_scratch pio_status sysid} {
    add_connection hip.coreclkout_hip $m.clk
    add_connection hip.app_nreset_status $m.reset
}
add_connection hip.rxm_bar0 pio_leds.s1
set_connection_parameter_value hip.rxm_bar0/pio_leds.s1 baseAddress 0x0000
add_connection hip.rxm_bar0 pio_magic.s1
set_connection_parameter_value hip.rxm_bar0/pio_magic.s1 baseAddress 0x0010
add_connection hip.rxm_bar0 pio_uptime.s1
set_connection_parameter_value hip.rxm_bar0/pio_uptime.s1 baseAddress 0x0020
add_connection hip.rxm_bar0 pio_scratch.s1
set_connection_parameter_value hip.rxm_bar0/pio_scratch.s1 baseAddress 0x0030
add_connection hip.rxm_bar0 sysid.control_slave
set_connection_parameter_value hip.rxm_bar0/sysid.control_slave baseAddress 0x0040
add_connection hip.rxm_bar0 pio_status.s1
set_connection_parameter_value hip.rxm_bar0/pio_status.s1 baseAddress 0x0050

# exports
add_interface pcie_refclk clock sink
set_interface_property pcie_refclk EXPORT_OF hip.refclk
add_interface pcie_npor conduit end
set_interface_property pcie_npor EXPORT_OF hip.npor
add_interface pcie_serial conduit end
set_interface_property pcie_serial EXPORT_OF hip.hip_serial
add_interface pcie_ctrl conduit end
set_interface_property pcie_ctrl EXPORT_OF hip.hip_ctrl
add_interface pcie_status conduit end
set_interface_property pcie_status EXPORT_OF hip.hip_status
add_interface pcie_speed conduit end
set_interface_property pcie_speed EXPORT_OF hip.currentspeed
add_interface status conduit end
set_interface_property status EXPORT_OF pio_status.external_connection
add_interface scratch conduit end
set_interface_property scratch EXPORT_OF pio_scratch.external_connection
add_interface leds conduit end
set_interface_property leds EXPORT_OF pio_leds.external_connection
add_interface magic conduit end
set_interface_property magic EXPORT_OF pio_magic.external_connection
add_interface uptime conduit end
set_interface_property uptime EXPORT_OF pio_uptime.external_connection

save_system pcie_leds_sys.qsys
