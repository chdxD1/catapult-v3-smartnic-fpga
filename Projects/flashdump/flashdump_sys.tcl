# Platform Designer system for flashdump: Arria 10 PCIe hard IP (Avalon-MM, Gen3 x8) -> BAR0 register map
#   0x0000 pio_leds    (rw, 9 bits, reset 0x055)
#   0x0010 pio_magic   (ro, 0xCA7A0001 from top level)
#   0x0020 pio_uptime  (ro, seconds since configuration, counted on the 100 MHz oscillator)
#   0x0030 pio_scratch (rw, 32 bits)
#   0x0040 sysid       (ro: id 0xCA7A0001, build timestamp)
#   0x0050 pio_status  (ro: PCIe link status, as in pcie_leds)
#   0x0060 pio_faddr   (rw: flash byte address for the next block read)
#   0x0070 pio_fctl    (rw: [13:0] length-1 in bytes (<= 16 KiB), [16] start toggle, [17] enable 4-byte addressing first, [21:19] sce pins)
#   0x0080 pio_fstat   (ro: [0] fsm busy, [1] done, [2] asmi busy, [7:4] fsm state, [15:8] rdid, [31:16] bytes received)
#   0x4000 buffer      (ro: 16 KiB on-chip RAM filled by the flash read FSM)
#   0x0050 pio_status  (ro: [1:0] currentspeed, [5:2] lane_act, [10:6] ltssmstate, [11] dlup, [12] derr_rpl, [13] derr_cor_ext_rpl, [14] derr_cor_ext_rcv)
# Build:  qsys-script --script=flashdump_sys.tcl ; qsys-generate flashdump_sys.qsys --synthesis=VERILOG --part=10AX115N4F40E3SG
package require -exact qsys 25.1
create_system flashdump_sys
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
set_instance_parameter_value hip bar0_address_width_hwtcl 15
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

add_instance pio_faddr altera_avalon_pio
set_instance_parameter_value pio_faddr direction {Output}
set_instance_parameter_value pio_faddr width 32

add_instance pio_fctl altera_avalon_pio
set_instance_parameter_value pio_fctl direction {Output}
set_instance_parameter_value pio_fctl width 22
set_instance_parameter_value pio_fctl resetValue 3145728

add_instance pio_fstat altera_avalon_pio
set_instance_parameter_value pio_fstat direction {Input}
set_instance_parameter_value pio_fstat width 32

# 16 KiB dual-port, dual-clock buffer: s1 read by the host over PCIe, s2 written by the flash FSM (25 MHz)
add_instance fbuf altera_avalon_onchip_memory2
set_instance_parameter_value fbuf memorySize 16384
set_instance_parameter_value fbuf dataWidth 32
set_instance_parameter_value fbuf dualPort 1
set_instance_parameter_value fbuf singleClockOperation 0
set_instance_parameter_value fbuf writable 1
set_instance_parameter_value fbuf initMemContent 0

# ASMI Parallel on the dedicated active-serial pins: Micron N25Q00AA = EPCQ-L1024 (1 Gbit, 4-byte addresses)
add_instance asmi altera_asmi_parallel
set_instance_parameter_value asmi EPCS_TYPE EPCQL1024
set_instance_parameter_value asmi DATA_WIDTH STANDARD
set_instance_parameter_value asmi USE_ASMIBLOCK ON
set_instance_parameter_value asmi PORT_EN4B_ADDR PORT_USED

add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993025

# clocks: everything on the hard IP's coreclkout_hip; resets from app_nreset_status
foreach m {pio_leds pio_magic pio_uptime pio_scratch pio_status pio_faddr pio_fctl pio_fstat sysid} {
    add_connection hip.coreclkout_hip $m.clk
    add_connection hip.app_nreset_status $m.reset
}
add_connection hip.coreclkout_hip fbuf.clk1
add_connection hip.app_nreset_status fbuf.reset1
foreach m {} {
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
add_connection hip.rxm_bar0 pio_faddr.s1
set_connection_parameter_value hip.rxm_bar0/pio_faddr.s1 baseAddress 0x0060
add_connection hip.rxm_bar0 pio_fctl.s1
set_connection_parameter_value hip.rxm_bar0/pio_fctl.s1 baseAddress 0x0070
add_connection hip.rxm_bar0 pio_fstat.s1
set_connection_parameter_value hip.rxm_bar0/pio_fstat.s1 baseAddress 0x0080
add_connection hip.rxm_bar0 fbuf.s1
set_connection_parameter_value hip.rxm_bar0/fbuf.s1 baseAddress 0x4000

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
add_interface faddr conduit end
set_interface_property faddr EXPORT_OF pio_faddr.external_connection
add_interface fctl conduit end
set_interface_property fctl EXPORT_OF pio_fctl.external_connection
add_interface fstat conduit end
set_interface_property fstat EXPORT_OF pio_fstat.external_connection
add_interface buf_clk2 clock sink
set_interface_property buf_clk2 EXPORT_OF fbuf.clk2
add_interface buf_reset2 reset sink
set_interface_property buf_reset2 EXPORT_OF fbuf.reset2
add_interface buf_s2 avalon slave
set_interface_property buf_s2 EXPORT_OF fbuf.s2
foreach i [get_instance_interfaces asmi] {
    add_interface asmi_$i conduit end
    set_interface_property asmi_$i EXPORT_OF asmi.$i
}
add_interface scratch conduit end
set_interface_property scratch EXPORT_OF pio_scratch.external_connection
add_interface leds conduit end
set_interface_property leds EXPORT_OF pio_leds.external_connection
add_interface magic conduit end
set_interface_property magic EXPORT_OF pio_magic.external_connection
add_interface uptime conduit end
set_interface_property uptime EXPORT_OF pio_uptime.external_connection

save_system flashdump_sys.qsys
