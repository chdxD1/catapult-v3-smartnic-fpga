# Platform Designer system for ddr4: Arria 10 PCIe hard IP (Avalon-MM, Gen3 x4) + both on-board DDR4 channels.
# The two EMIF instances have no connection inside this system: memory pins, reference clock, reset, status and
# the controller's Avalon-MM port are all exported and wired to ddrtest.v in the top level.
# BAR0 register map (32-bit accesses only):
#   0x0000 pio_leds    (rw, 9 bits; only [7:6] reach LEDs, the others show DDR4 status, see ddr4.v)
#   0x0010 pio_magic   (ro, 0xCA7A0001 from top level)
#   0x0020 pio_uptime  (ro, seconds since configuration, counted on the 100 MHz oscillator)
#   0x0030 pio_scratch (rw, 32 bits)
#   0x0040 sysid       (ro: id 0xCA7A0030, build timestamp)
#   0x0050 pio_status  (ro: [1:0] currentspeed, [5:2] lane_act, [10:6] ltssmstate, [11] dlup, [12] derr_rpl, [13] derr_cor_ext_rpl, [14] derr_cor_ext_rcv)
#   0x0060 pio_temp    (ro: [9:0] Arria 10 TSD tempout, [15:10] 0, [31:16] eoc pulse count)
#   0x0070 pio_ddrctl  (rw: [0] hold both EMIFs in reset (release = recalibrate); they share one I/O column and
#                           its calibration processor, so they cannot be reset separately)
#   0x0080 pio_ddrstat (ro: top channel in [7:0], bottom channel in [15:8]:
#                           [0] local_cal_success, [1] local_cal_fail, [3] user reset released,
#                           [4] user clock alive (toggles seen in the last 1.3 ms))
#   0x0100 i2c         (Avalon I2C master CSR; bus 2 of the card: TMP411 0x4C, LM25066 0x42, MP2958 0x40 ...)
#   0x1000 ddrtest top channel    (register map in ddrtest.v)
#   0x1800 ddrtest bottom channel
# Build:  qsys-script --script=ddr4_sys.tcl ; qsys-generate ddr4_sys.qsys --synthesis=VERILOG --part=10AX115N2F40E2SG
package require -exact qsys 25.1
create_system ddr4_sys
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AX115N2F40E2SG
set_project_property HIDE_FROM_IP_CATALOG true

add_instance hip altera_pcie_a10_hip
set_instance_parameter_value hip interface_type_hwtcl {Avalon-MM}
# wrala_hwtcl 2 = Gen3 x4 128-bit 250 MHz (see pcie_leds_sys.tcl)
set_instance_parameter_value hip wrala_hwtcl 2
set_instance_parameter_value hip enable_hip_status_for_avmm_hwtcl 1
set_instance_parameter_value hip port_type_hwtcl {Native endpoint}
set_instance_parameter_value hip pcie_spec_version_hwtcl {3.0}
set_instance_parameter_value hip pll_refclk_freq_hwtcl {100 MHz}
set_instance_parameter_value hip vendor_id_hwtcl 4466
set_instance_parameter_value hip device_id_hwtcl 51834
set_instance_parameter_value hip revision_id_hwtcl 1
set_instance_parameter_value hip subsystem_vendor_id_hwtcl 4466
set_instance_parameter_value hip subsystem_device_id_hwtcl 48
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
# delivers one host write as several slave writes. Adapt once here.
add_instance bridge altera_avalon_mm_bridge
set_instance_parameter_value bridge DATA_WIDTH 32
set_instance_parameter_value bridge SYMBOL_WIDTH 8
set_instance_parameter_value bridge ADDRESS_WIDTH 14
set_instance_parameter_value bridge USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value bridge MAX_BURST_SIZE 1
set_instance_parameter_value bridge PIPELINE_COMMAND 1
set_instance_parameter_value bridge PIPELINE_RESPONSE 1
add_connection hip.coreclkout_hip bridge.clk
add_connection hip.app_nreset_status bridge.reset
add_connection hip.rxm_bar0 bridge.s0
set_connection_parameter_value hip.rxm_bar0/bridge.s0 baseAddress 0x0000

# registers of both ddrtest instances: one exported Avalon-MM master, address bit 11 selects the channel
add_instance csr altera_avalon_mm_bridge
set_instance_parameter_value csr DATA_WIDTH 32
set_instance_parameter_value csr SYMBOL_WIDTH 8
set_instance_parameter_value csr ADDRESS_WIDTH 12
set_instance_parameter_value csr USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value csr MAX_BURST_SIZE 1
set_instance_parameter_value csr PIPELINE_COMMAND 1
set_instance_parameter_value csr PIPELINE_RESPONSE 1
add_connection hip.coreclkout_hip csr.clk
add_connection hip.app_nreset_status csr.reset
add_connection bridge.m0 csr.s0
set_connection_parameter_value bridge.m0/csr.s0 baseAddress 0x1000

# name, direction, width, reset value, base address
set pios {
    {pio_leds    Output  9 0 0x0000}
    {pio_magic   Input  32 0 0x0010}
    {pio_uptime  Input  32 0 0x0020}
    {pio_scratch Output 32 0 0x0030}
    {pio_status  Input  32 0 0x0050}
    {pio_temp    Input  32 0 0x0060}
    {pio_ddrctl  Output  8 0 0x0070}
    {pio_ddrstat Input  16 0 0x0080}
}
foreach p $pios {
    set n [lindex $p 0]
    add_instance $n altera_avalon_pio
    set_instance_parameter_value $n direction [lindex $p 1]
    set_instance_parameter_value $n width [lindex $p 2]
    if {[lindex $p 1] == "Output"} { set_instance_parameter_value $n resetValue [lindex $p 3] }
    add_connection hip.coreclkout_hip $n.clk
    add_connection hip.app_nreset_status $n.reset
    add_connection bridge.m0 $n.s1
    set_connection_parameter_value bridge.m0/$n.s1 baseAddress [lindex $p 4]
}

add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993072
add_connection hip.coreclkout_hip sysid.clk
add_connection hip.app_nreset_status sysid.reset
add_connection bridge.m0 sysid.control_slave
set_connection_parameter_value bridge.m0/sysid.control_slave baseAddress 0x0040

add_instance i2c altera_avalon_i2c
set_instance_parameter_value i2c FIFO_DEPTH 16
add_connection hip.coreclkout_hip i2c.clock
add_connection hip.app_nreset_status i2c.reset_sink
add_connection bridge.m0 i2c.csr
set_connection_parameter_value bridge.m0/i2c.csr baseAddress 0x0100

add_instance tsd altera_temp_sense

# coreclkout and its reset for the logic in the top level
add_instance cclk altera_clock_bridge
add_connection hip.coreclkout_hip cclk.in_clk
add_instance crst altera_reset_bridge
set_instance_parameter_value crst ACTIVE_LOW_RESET 1
set_instance_parameter_value crst SYNCHRONOUS_EDGES {deassert}
add_connection hip.coreclkout_hip crst.clk
add_connection hip.app_nreset_status crst.in_reset

# DDR4: per channel 5 x SK hynix H5AN4G6NAFR-UHC (4 Gbit x16: 15 row, 10 column, 2 bank, 1 bank group bits), 72 DQ
# wired (9 byte lanes, the fifth chip contributes one lane). Hard controller, quarter rate, DDR4-2133 timing at
# 1066.667 MHz from the 266.667 MHz oscillators Y4 (top) / Y3 (bottom); parameters as in the tested reference
# project (tow3rs/catapult-v3-smartnic-re, Projects/DDR4), except: no ECC, so the Avalon-MM port carries all 72
# data lines (8 x 72 = 576 bits per word), and no calibration debug port (EMIF toolkit needs a Quartus JTAG cable).
foreach e {emif_top emif_bot} {
    add_instance $e altera_emif
    set_instance_parameter_value $e PROTOCOL_ENUM {PROTOCOL_DDR4}
    set_instance_parameter_value $e SHORT_QSYS_INTERFACE_NAMES 1
    set_instance_parameter_value $e PHY_DDR4_CONFIG_ENUM {CONFIG_PHY_AND_HARD_CTRL}
    set_instance_parameter_value $e PHY_DDR4_MEM_CLK_FREQ_MHZ 1066.667
    set_instance_parameter_value $e PHY_DDR4_DEFAULT_REF_CLK_FREQ 0
    set_instance_parameter_value $e PHY_DDR4_USER_REF_CLK_FREQ_MHZ 266.667
    set_instance_parameter_value $e PHY_DDR4_RATE_ENUM {RATE_QUARTER}
    set_instance_parameter_value $e MEM_DDR4_FORMAT_ENUM {MEM_FORMAT_DISCRETE}
    set_instance_parameter_value $e MEM_DDR4_DQ_WIDTH 72
    set_instance_parameter_value $e MEM_DDR4_DQ_PER_DQS 8
    set_instance_parameter_value $e MEM_DDR4_DISCRETE_CS_WIDTH 1
    set_instance_parameter_value $e MEM_DDR4_ROW_ADDR_WIDTH 15
    set_instance_parameter_value $e MEM_DDR4_COL_ADDR_WIDTH 10
    set_instance_parameter_value $e MEM_DDR4_BANK_ADDR_WIDTH 2
    set_instance_parameter_value $e MEM_DDR4_BANK_GROUP_WIDTH 1
    set_instance_parameter_value $e MEM_DDR4_DM_EN 1
    set_instance_parameter_value $e MEM_DDR4_READ_DBI 1
    set_instance_parameter_value $e MEM_DDR4_ALERT_PAR_EN 1
    set_instance_parameter_value $e MEM_DDR4_SPEEDBIN_ENUM {DDR4_SPEEDBIN_2133}
    set_instance_parameter_value $e MEM_DDR4_TCL 15
    set_instance_parameter_value $e MEM_DDR4_WTCL 12
    set_instance_parameter_value $e MEM_DDR4_TDQSCK_PS 180
    set_instance_parameter_value $e MEM_DDR4_TDVWP_UI 0.69
    set_instance_parameter_value $e MEM_DDR4_TFAW_NS 30.0
    set_instance_parameter_value $e MEM_DDR4_TRAS_NS 33.0
    set_instance_parameter_value $e MEM_DDR4_TRCD_NS 14.06
    set_instance_parameter_value $e MEM_DDR4_TRP_NS 14.06
    set_instance_parameter_value $e MEM_DDR4_TRRD_L_CYC 7
    set_instance_parameter_value $e MEM_DDR4_TRRD_S_CYC 6
    set_instance_parameter_value $e MEM_DDR4_TWLH_PS 125.0
    set_instance_parameter_value $e MEM_DDR4_TWLS_PS 125.0
    set_instance_parameter_value $e MEM_DDR4_TWTR_L_CYC 8
    set_instance_parameter_value $e CTRL_DDR4_ECC_EN 0
    set_instance_parameter_value $e DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE {CAL_DEBUG_EXPORT_MODE_DISABLED}
    set_instance_parameter_value $e DIAG_DDR4_EX_DESIGN_ISSP_EN 0
}

# exports
proc export_if {name src type} { eval add_interface $name $type; set_interface_property $name EXPORT_OF $src }
export_if pcie_refclk hip.refclk {clock sink}
export_if pcie_npor hip.npor {conduit end}
export_if pcie_serial hip.hip_serial {conduit end}
export_if pcie_ctrl hip.hip_ctrl {conduit end}
export_if pcie_status hip.hip_status {conduit end}
export_if pcie_speed hip.currentspeed {conduit end}
export_if cclk cclk.out_clk {clock source}
export_if crst crst.out_reset {reset source}
export_if csr csr.m0 {avalon master}
foreach n {leds magic uptime scratch status temp ddrctl ddrstat} { export_if $n pio_$n.external_connection {conduit end} }
export_if i2c i2c.i2c_serial {conduit end}
export_if tsd_ctl tsd.corectl {conduit end}
export_if tsd_eoc tsd.eoc {conduit end}
export_if tsd_rst tsd.reset {conduit end}
export_if tsd_temp tsd.tempout {conduit end}
foreach c {top bot} {
    export_if ${c}_ref emif_$c.pll_ref_clk {clock sink}
    export_if ${c}_grst emif_$c.global_reset_n {reset sink}
    export_if ${c}_mem emif_$c.mem {conduit end}
    export_if ${c}_oct emif_$c.oct {conduit end}
    export_if ${c}_cal emif_$c.status {conduit end}
    export_if ${c}_uclk emif_$c.emif_usr_clk {clock source}
    export_if ${c}_urst emif_$c.emif_usr_reset_n {reset source}
    export_if ${c}_amm emif_$c.ctrl_amm_0 {avalon slave}
}

save_system ddr4_sys.qsys
