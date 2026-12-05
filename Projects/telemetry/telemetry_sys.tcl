# Platform Designer system for telemetry: Arria 10 PCIe hard IP (Avalon-MM, Gen3 x4) -> BAR0 register map
#   0x0000 pio_leds    (rw, 9 bits, reset 0x055)
#   0x0010 pio_magic   (ro, 0xCA7A0001 from top level)
#   0x0020 pio_uptime  (ro, seconds since configuration, counted on the 100 MHz oscillator)
#   0x0030 pio_scratch (rw, 32 bits)
#   0x0040 sysid       (ro: id 0xCA7A0001, build timestamp)
#   0x0060 pio_temp    (ro: [9:0] Arria 10 TSD tempout, [15:10] 0, [31:16] eoc pulse count)
#   0x0100 i2c         (Avalon I2C master CSR, 16 regs; bus 2 of the card: TMP411 0x4C, LM25066 0x42, MP2958 0x40 ...)
#   0x0070 pio_pins    (ro: [0] sda2, [1] scl2, [2] core2 sda_oe, [3] core2 scl_oe, [4] sda1, [5] scl1, [6] core1 sda_oe, [7] core1 scl_oe, [8] QSFP ModPrsL)
#   0x0200 i2c1        (second Avalon I2C master: bus 1 of the card: DS250DF810 retimer 0x22, QSFP module 0x50)
#   0x0080 pio_bb      (rw: [0] force sda low, [1] force scl low; host bit-bang, ORed with the core)
#   0x0090 pio_u22_out (rw: [0] oe_u22 pin, [3:1] dir_u22, [7:4] io_u22 drive value, [11:8] io_u22 output enable)
#   0x00A0 pio_u22_in  (ro: [3:0] io_u22 levels, [6:4] io_j11 header)
#   0x0050 pio_status  (ro: [1:0] currentspeed, [5:2] lane_act, [10:6] ltssmstate, [11] dlup, [12] derr_rpl, [13] derr_cor_ext_rpl, [14] derr_cor_ext_rcv)
# Build:  qsys-script --script=telemetry_sys.tcl ; qsys-generate telemetry_sys.qsys --synthesis=VERILOG --part=10AX115N4F40E3SG
package require -exact qsys 25.1
create_system telemetry_sys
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
set_instance_parameter_value hip subsystem_device_id_hwtcl 2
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

# 32-bit bridge: the hard IP's 128-bit master adapted straight to byteenable-less 32-bit slaves
# delivers one host write as several slave writes (3x for 32-bit, 4x for 16-bit). Adapt once here.
add_instance bridge altera_avalon_mm_bridge
set_instance_parameter_value bridge DATA_WIDTH 32
set_instance_parameter_value bridge SYMBOL_WIDTH 8
set_instance_parameter_value bridge ADDRESS_WIDTH 10
set_instance_parameter_value bridge USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value bridge MAX_BURST_SIZE 1
set_instance_parameter_value bridge PIPELINE_COMMAND 1
set_instance_parameter_value bridge PIPELINE_RESPONSE 1
add_connection hip.coreclkout_hip bridge.clk
add_connection hip.app_nreset_status bridge.reset
add_connection hip.rxm_bar0 bridge.s0
set_connection_parameter_value hip.rxm_bar0/bridge.s0 baseAddress 0x0000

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

add_instance pio_temp altera_avalon_pio
set_instance_parameter_value pio_temp direction {Input}
set_instance_parameter_value pio_temp width 32

add_instance pio_pins altera_avalon_pio
set_instance_parameter_value pio_pins direction {Input}
set_instance_parameter_value pio_pins width 9

add_instance pio_bb altera_avalon_pio
set_instance_parameter_value pio_bb direction {Output}
set_instance_parameter_value pio_bb width 4

add_instance pio_u22_out altera_avalon_pio
set_instance_parameter_value pio_u22_out direction {Output}
set_instance_parameter_value pio_u22_out width 12
set_instance_parameter_value pio_u22_out resetValue 1

add_instance pio_u22_in altera_avalon_pio
set_instance_parameter_value pio_u22_in direction {Input}
set_instance_parameter_value pio_u22_in width 7

add_instance i2c altera_avalon_i2c
set_instance_parameter_value i2c FIFO_DEPTH 16
add_instance i2c1 altera_avalon_i2c
set_instance_parameter_value i2c1 FIFO_DEPTH 16

add_instance tsd altera_temp_sense

add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993026

# clocks: everything on the hard IP's coreclkout_hip; resets from app_nreset_status
foreach m {pio_leds pio_magic pio_uptime pio_scratch pio_status pio_temp pio_pins pio_bb pio_u22_out pio_u22_in sysid} {
    add_connection hip.coreclkout_hip $m.clk
    add_connection hip.app_nreset_status $m.reset
}
add_connection bridge.m0 pio_leds.s1
set_connection_parameter_value bridge.m0/pio_leds.s1 baseAddress 0x0000
add_connection bridge.m0 pio_magic.s1
set_connection_parameter_value bridge.m0/pio_magic.s1 baseAddress 0x0010
add_connection bridge.m0 pio_uptime.s1
set_connection_parameter_value bridge.m0/pio_uptime.s1 baseAddress 0x0020
add_connection bridge.m0 pio_scratch.s1
set_connection_parameter_value bridge.m0/pio_scratch.s1 baseAddress 0x0030
add_connection bridge.m0 sysid.control_slave
set_connection_parameter_value bridge.m0/sysid.control_slave baseAddress 0x0040
add_connection bridge.m0 pio_status.s1
set_connection_parameter_value bridge.m0/pio_status.s1 baseAddress 0x0050
add_connection bridge.m0 pio_temp.s1
set_connection_parameter_value bridge.m0/pio_temp.s1 baseAddress 0x0060
add_connection bridge.m0 pio_pins.s1
set_connection_parameter_value bridge.m0/pio_pins.s1 baseAddress 0x0070
add_connection bridge.m0 pio_bb.s1
set_connection_parameter_value bridge.m0/pio_bb.s1 baseAddress 0x0080
add_connection bridge.m0 pio_u22_out.s1
set_connection_parameter_value bridge.m0/pio_u22_out.s1 baseAddress 0x0090
add_connection bridge.m0 pio_u22_in.s1
set_connection_parameter_value bridge.m0/pio_u22_in.s1 baseAddress 0x00A0
add_connection hip.coreclkout_hip i2c.clock
add_connection hip.app_nreset_status i2c.reset_sink
add_connection bridge.m0 i2c.csr
set_connection_parameter_value bridge.m0/i2c.csr baseAddress 0x0100
add_connection hip.coreclkout_hip i2c1.clock
add_connection hip.app_nreset_status i2c1.reset_sink
add_connection bridge.m0 i2c1.csr
set_connection_parameter_value bridge.m0/i2c1.csr baseAddress 0x0200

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
add_interface temp conduit end
set_interface_property temp EXPORT_OF pio_temp.external_connection
add_interface pins conduit end
set_interface_property pins EXPORT_OF pio_pins.external_connection
add_interface bb conduit end
set_interface_property bb EXPORT_OF pio_bb.external_connection
add_interface u22_out conduit end
set_interface_property u22_out EXPORT_OF pio_u22_out.external_connection
add_interface u22_in conduit end
set_interface_property u22_in EXPORT_OF pio_u22_in.external_connection
add_interface i2c conduit end
set_interface_property i2c EXPORT_OF i2c.i2c_serial
add_interface i2c1 conduit end
set_interface_property i2c1 EXPORT_OF i2c1.i2c_serial
add_interface tsd_ctl conduit end
set_interface_property tsd_ctl EXPORT_OF tsd.corectl
add_interface tsd_eoc conduit end
set_interface_property tsd_eoc EXPORT_OF tsd.eoc
add_interface tsd_rst conduit end
set_interface_property tsd_rst EXPORT_OF tsd.reset
add_interface tsd_temp conduit end
set_interface_property tsd_temp EXPORT_OF tsd.tempout
add_interface scratch conduit end
set_interface_property scratch EXPORT_OF pio_scratch.external_connection
add_interface leds conduit end
set_interface_property leds EXPORT_OF pio_leds.external_connection
add_interface magic conduit end
set_interface_property magic EXPORT_OF pio_magic.external_connection
add_interface uptime conduit end
set_interface_property uptime EXPORT_OF pio_uptime.external_connection

save_system telemetry_sys.qsys
