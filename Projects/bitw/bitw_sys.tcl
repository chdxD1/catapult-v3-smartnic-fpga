# Platform Designer system for bitw (bump-in-the-wire): PCIe Gen3 x4 endpoint (1172:ca7a, subsystem 000A, BAR0 256 KB),
# two 4-channel Native PHYs (phyn = ConnectX-4 Lx lanes at 12.890625 Gb/s, ATX PLL on Y6; phyq = QSFP lanes at
# 10.3125 Gb/s, ATX PLL on Y5), sensors as qsfp40am. Register map (32-bit registers, 16-byte stride):
#   0x0000 leds  0x0010 magic  0x0020 uptime  0x0030 scratch  0x0040 sysid (0xCA7A0014)  0x0050 pcie status
#   0x0060 / 0x0070 punt rate limit side N / Q {[31:16] burst, [15:0] tokens added every 65536 cycles of the side's RX clock; 0 = off}
#   0x00C0 gateway MAC low 32 bits, 0x00D0 gateway MAC high 16 bits (anycast gateway / router MAC = control VF MAC)
#   0x00E0 control {[20] ESP engines (AES-256-GCM), [19] mirroring, [18] ARP/ND responder (anycast gateway), [17] forwarding enable (tables), [16] punt/inject enable, [14:12] pcp, [11:0] control VLAN id}
#   0x00F0..0x0120 hairpin FIFO (NIC side): frames in, drops, level, frames out
#   0x0130 local VTEP IP   0x0140 table write address {[31:28] table, [15:0] index}   0x0150,0x0160,0x0170,0x0190 table write data D0..D3
#   0x01A0 table write go (bit 0 toggles -> one write into both sides' copies). Tables (see fwd.v for entry layouts):
#     0 VLAN (index vid)  1/2 MAC way 0/1 (crc32 of key)  3/4 VNI way 0/1  5 VTEP  6 routes {len-8, slot}  7 default route (vrf)  8 next hop
#     9 IPv6 route low 128 bits (prefix, held)  10 IPv6 route high 32 bits {nh, valid, len, vrf} at {length index, slot} = commit  11 IPv6 default (vrf)
#     12 flood list (4096 x {[81] last, [80] valid, [79:32] underlay MAC, [31:0] VTEP IP}; fabric TX clock, read by fw_repl)
#     13 ACL (16 rules x 6 words, index {rule[7:3], word[2:0]}; layout in fwd.v: action mirror/encrypt)  14 mirror sessions (16 x 4 words, index {session[5:2], word[1:0]}: IPv4 or IPv6 GRE carrier; fabric TX clock, layout in edit.v)
#     15 ESP SAs (256 x items, index {sa[12:5], item[4:0]}, written into both fabric clock domains): items 0..14 AES-256 round keys (wire order, byte 0 first),
#        16 {salt[127:96], spi[95:64], seq[63:0]} (editor: IV/sequence source), 17..20 GHASH H^1..H^4 (GCM bit order), 21 {salt[127:96], spi[95:64], valid[63]} (decryption SA by SPI low bits)
#   0x01B0 activity word address {[7] 0 = MAC slots {way, index} (words 0..127) / 1 = /32 route slots (words 128..143), /128 slots (144..159)}
#   0x01C0 activity control {[1] learn FIFO pop toggle, [0] capture toggle: latch the addressed word into 0x01D0 and clear it}
#   0x01D0 captured activity word   0x01E0 learn FIFO head high {[31] valid, [27:16] vid, [15:0] mac[47:32]}   0x01F0 learn head low mac[31:0]
#   0x0180 pio_temp (TSD)  0x0200 i2c1 (bus 1 retimer/QSFP)  0x0300 i2c (bus 2 sensors)
#   side N (NIC lanes) at 0x400, side Q (QSFP lanes) at 0x800, each:
#     +0x000 lctl: [3:0] TX polarity invert per lane, [7:4] rx_set_locktoref, [11:8] rx_set_locktodata, [12] capture arm
#            toggle, [13] capture-all, [14] transceiver reset, [16] no alignment markers, [17] clear counters toggle,
#            [21:18] serial loopback per lane, [22] capture triggers on a marker, [26] RX header swap, [31:28] RX polarity invert
#     +0x010 lstat: [3:0] lockedtoref, [7:4] lockedtodata, [11:8] block lock, [15:12] rx_ready, [23:20] capture done,
#            [27:24] tx_ready, [28] pll_locked, [29] pll_cal_busy, [30] lanes aligned, [31] QSFP ModPrsL (side Q)
#     +0x020..050 rx_clkout Hz per lane, +0x060..090 markers [27:0] + last lane id [31:28], +0x0A0..0D0 bad headers,
#     +0x0E0..110 blocks, +0x120 {lanemap[31:24], alignment losses[23:0]}, +0x130 marker groups,
#     +0x140 rx_mac frames, +0x150 rx CRC errors, +0x160 rx MAC-control frames dropped, +0x170 rx runts,
#     +0x180 FIFO (fed by this RX) frames in, +0x190 FIFO drops, +0x1A0 FIFO level (words), +0x1B0 FIFO frames out,
#     +0x1C0 tx_mac frames sent, +0x1D0 PAUSE frames sent, +0x1E0 groups sent by this side's pcs_tx
#            lctl[23] = enable PAUSE generation (off after reset)
#     +0x1F0 fwd: L2 forwarded, +0x200 dropped, +0x210 routed, +0x220 decapsulated to a VLAN, +0x230 table misses (VLAN/VNI)
#     +0x240 tx_mac debug {hold_q[15:0], 8'b0, gv, inframe, pz_act, pz_pend, blocked, holding, st[1:0]}
#     +0x260 punted frames, +0x270 injected frames, +0x280 flooded frames
#     +0x250 fifo debug {wused[12:0], 3'b0, wfull, tfull, rempty, tempty, 8'b0, inframe, tok_wait[2:0]} (FIFO fed by this RX)
#     +0x290 editor (this TX) frames, +0x2A0 dropped, +0x2B0 encapsulated, +0x2C0 decapsulated, +0x2D0 fwd debug {underflows[15:0], learn FIFO drops[7:0], rf_w, rf_r}
#     +0x2E0 BUM replicator (side Q only): copies sent, +0x2F0 {frames too long[31:16], empty flood lists[15:0]} dropped
#     +0x300 ARP requests / neighbour solicitations answered by the card, +0x310 punts dropped by the rate limit
#     +0x320 frames mirrored (ACL hits), +0x330 mirror FIFO frames in, +0x340 mirror FIFO drops
#     +0x350 ESP frames encrypted (side Q TX), +0x360 ESP frames decrypted (side Q RX), +0x370 bad ICV, +0x380 decryption input overflows
#   capture RAMs (1024 x 128 bit per lane): side N lanes at 0x10000 + n*0x4000, side Q at 0x20000 + n*0x4000
package require -exact qsys 25.1
create_system bitw_sys
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AX115N2F40E2SG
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
set_instance_parameter_value hip subsystem_device_id_hwtcl 10
set_instance_parameter_value hip class_code_hwtcl 16711680
set_instance_parameter_value hip bar0_type_hwtcl {32-bit non-prefetchable memory}
set_instance_parameter_value hip bar0_address_width_hwtcl 18
set_instance_parameter_value hip bar2_type_hwtcl {Disabled}
set_instance_parameter_value hip msi_multi_message_capable_hwtcl 1
set_instance_parameter_value hip cg_impl_cra_av_slave_port_hwtcl 0
set_instance_parameter_value hip maximum_payload_size_hwtcl 256
set_instance_parameter_value hip enable_example_design_qii_hwtcl 0
set_instance_parameter_value hip enable_example_design_sim_hwtcl 0
set_instance_parameter_value hip enable_example_design_synth_hwtcl 0
set_instance_parameter_value hip enable_example_design_tb_hwtcl 0


add_instance front altera_avalon_mm_bridge
set_instance_parameter_value front DATA_WIDTH 128
set_instance_parameter_value front ADDRESS_WIDTH 18
set_instance_parameter_value front USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value front MAX_BURST_SIZE 1
set_instance_parameter_value front MAX_PENDING_RESPONSES 4
set_instance_parameter_value front PIPELINE_COMMAND 1
set_instance_parameter_value front PIPELINE_RESPONSE 1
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

# PIOs: {name dir width reset base}
set pios {pio_leds Output 9 85 0x000  pio_magic Input 32 0 0x010  pio_uptime Input 32 0 0x020  pio_scratch Output 32 0 0x030
          pio_status Input 32 0 0x050  pio_temp Input 32 0 0x180  pio_plimn Output 32 0 0x060  pio_plimq Output 32 0 0x070
          pio_gwmaclo Output 32 0 0x0C0  pio_gwmachi Output 32 0 0x0D0  pio_ctl Output 32 0 0x0E0
          pio_hin Input 32 0 0x0F0  pio_hdrop Input 32 0 0x100  pio_hlvl Input 32 0 0x110  pio_hout Input 32 0 0x120
          pio_myip Output 32 0 0x130  pio_twaddr Output 32 0 0x140  pio_twd0 Output 32 0 0x150  pio_twd1 Output 32 0 0x160
          pio_twd2 Output 32 0 0x170  pio_twd3 Output 32 0 0x190  pio_twgo Output 32 0 0x1A0
          pio_actaddr Output 32 0 0x1B0  pio_actctl Output 32 0 0x1C0  pio_actq Input 32 0 0x1D0  pio_learnhi Input 32 0 0x1E0  pio_learnlo Input 32 0 0x1F0}
set sidebase(n) 0x400
set sidebase(q) 0x800
set sideregs {lctl lstat freq0 freq1 freq2 freq3 am0 am1 am2 am3 bad0 bad1 bad2 bad3 blk0 blk1 blk2 blk3 align amg rxf rxcrc rxctrl rxshort fin fdrop flvl fout txf txpz txg fl2 fdrp fl3 fdcp fmiss txdbg ffdbg punt inject flood ef edrop eenc edec fdbg rcop rdrop resp rlim mir min mdrop etx erx ebad eovf}
foreach s {n q} {
    set off 0
    foreach r $sideregs {
        set dir [expr {[string equal $r "lctl"] ? "Output" : "Input"}]
        lappend pios pio_$s$r $dir 32 0 [format 0x%03x [expr {$sidebase($s) + $off}]]
        incr off 16
    }
}
foreach {n dir w rv b} $pios {
    add_instance $n altera_avalon_pio
    set_instance_parameter_value $n direction $dir
    set_instance_parameter_value $n width $w
    set_instance_parameter_value $n resetValue $rv
}
add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993044
add_instance i2c1 altera_avalon_i2c
set_instance_parameter_value i2c1 FIFO_DEPTH 16
add_instance i2c altera_avalon_i2c
set_instance_parameter_value i2c FIFO_DEPTH 16
add_instance tsd altera_temp_sense
foreach n {capn0 capn1 capn2 capn3 capq0 capq1 capq2 capq3} {
    add_instance $n altera_avalon_onchip_memory2
    set_instance_parameter_value $n memorySize 16384
    set_instance_parameter_value $n dataWidth 128
    set_instance_parameter_value $n dualPort 1
    set_instance_parameter_value $n singleClockOperation 0
    set_instance_parameter_value $n writable 1
    set_instance_parameter_value $n initMemContent 0
}
# transceivers: side N (NIC, 12.890625) and side Q (QSFP, 10.3125), one ATX PLL and one reset controller each
foreach {p rate volt} {n 12890.625 1 q 10312.5 0} {
    add_instance pll$p altera_xcvr_atx_pll_a10
    set_instance_parameter_value pll$p set_output_clock_frequency [expr {$rate / 2.0}]
    set_instance_parameter_value pll$p set_auto_reference_clock_frequency 644.53125
    set_instance_parameter_value pll$p enable_pld_atx_cal_busy_port 1
    add_instance phy$p altera_xcvr_native_a10
    set_instance_parameter_value phy$p protocol_mode basic_enh
    set_instance_parameter_value phy$p duplex_mode duplex
    set_instance_parameter_value phy$p channels 4
    set_instance_parameter_value phy$p set_data_rate $rate
    set_instance_parameter_value phy$p set_cdr_refclk_freq 644.53125
    set_instance_parameter_value phy$p rx_ppm_detect_threshold 1000
    set_instance_parameter_value phy$p enable_simple_interface 0
    set_instance_parameter_value phy$p enh_pcs_pma_width 64
    set_instance_parameter_value phy$p enh_pld_pcs_width 64
    set_instance_parameter_value phy$p enh_tx_64b66b_enable 0
    set_instance_parameter_value phy$p enh_rx_64b66b_enable 0
    set_instance_parameter_value phy$p enh_tx_scram_enable 0
    set_instance_parameter_value phy$p enh_rx_descram_enable 0
    set_instance_parameter_value phy$p enh_rx_blksync_enable 0
    set_instance_parameter_value phy$p enh_txfifo_mode {Phase compensation}
    set_instance_parameter_value phy$p enh_rxfifo_mode {Phase compensation}
    set_instance_parameter_value phy$p enable_port_rx_enh_data_valid 1
    set_instance_parameter_value phy$p enable_port_rx_is_lockedtodata 1
    set_instance_parameter_value phy$p enable_port_rx_is_lockedtoref 1
    set_instance_parameter_value phy$p enable_ports_rx_manual_cdr_mode 1
    set_instance_parameter_value phy$p enable_port_rx_seriallpbken 1
    if {$volt} { set_instance_parameter_value phy$p anlg_voltage 1_1V }
    add_instance rst$p altera_xcvr_reset_control
    set_instance_parameter_value rst$p CHANNELS 4
    set_instance_parameter_value rst$p RX_ENABLE 1
    set_instance_parameter_value rst$p TX_ENABLE 1
    set_instance_parameter_value rst$p TX_PLL_ENABLE 1
    set_instance_parameter_value rst$p RX_PER_CHANNEL 1
    set_instance_parameter_value rst$p TX_PER_CHANNEL 1
    set_instance_parameter_value rst$p SYS_CLK_IN_MHZ 100
    set_instance_parameter_value rst$p gui_rx_auto_reset 1
    set_instance_parameter_value rst$p gui_pll_cal_busy 1
    foreach i {0 1 2 3} { add_connection pll$p.tx_serial_clk phy$p.tx_serial_clk0_ch$i }
}

# clocks / resets / fabric
add_connection hip.coreclkout_hip front.clk
add_connection hip.app_nreset_status front.reset
add_connection hip.rxm_bar0 front.s0
set_connection_parameter_value hip.rxm_bar0/front.s0 baseAddress 0x00000
add_connection hip.coreclkout_hip bridge.s0_clk
add_connection hip.app_nreset_status bridge.s0_reset
add_connection slow_clk.clk bridge.m0_clk
add_connection slow_clk.clk_reset bridge.m0_reset
add_connection front.m0 bridge.s0
set_connection_parameter_value front.m0/bridge.s0 baseAddress 0x00000
set slaves {sysid}
foreach {n dir w rv b} $pios { lappend slaves $n }
foreach m $slaves {
    add_connection slow_clk.clk $m.clk
    add_connection slow_clk.clk_reset $m.reset
}
add_connection slow_clk.clk i2c1.clock
add_connection slow_clk.clk_reset i2c1.reset_sink
add_connection slow_clk.clk i2c.clock
add_connection slow_clk.clk_reset i2c.reset_sink
foreach {n dir w rv b} $pios {
    add_connection bridge.m0 $n.s1
    set_connection_parameter_value bridge.m0/$n.s1 baseAddress $b
}
add_connection bridge.m0 sysid.control_slave
set_connection_parameter_value bridge.m0/sysid.control_slave baseAddress 0x00040
add_connection bridge.m0 i2c1.csr
set_connection_parameter_value bridge.m0/i2c1.csr baseAddress 0x00200
add_connection bridge.m0 i2c.csr
set_connection_parameter_value bridge.m0/i2c.csr baseAddress 0x00300
# one more pipelined 128-bit bridge per side in front of its four capture RAMs (RAM -> response register missed
# coreclkout setup by 0.36 ns with eight RAMs on one mux)
foreach {cb cbase} {capbn 0x10000 capbq 0x20000} {
    add_instance $cb altera_avalon_mm_bridge
    set_instance_parameter_value $cb DATA_WIDTH 128
    set_instance_parameter_value $cb ADDRESS_WIDTH 16
    set_instance_parameter_value $cb USE_AUTO_ADDRESS_WIDTH 0
    set_instance_parameter_value $cb MAX_BURST_SIZE 1
    set_instance_parameter_value $cb MAX_PENDING_RESPONSES 4
    set_instance_parameter_value $cb PIPELINE_COMMAND 1
    set_instance_parameter_value $cb PIPELINE_RESPONSE 1
    add_connection hip.coreclkout_hip $cb.clk
    add_connection hip.app_nreset_status $cb.reset
    add_connection front.m0 $cb.s0
    set_connection_parameter_value front.m0/$cb.s0 baseAddress $cbase
}
foreach {m cb b} {capn0 capbn 0x0000 capn1 capbn 0x4000 capn2 capbn 0x8000 capn3 capbn 0xC000 capq0 capbq 0x0000 capq1 capbq 0x4000 capq2 capbq 0x8000 capq3 capbq 0xC000} {
    add_connection hip.coreclkout_hip $m.clk1
    add_connection hip.app_nreset_status $m.reset1
    add_connection $cb.m0 $m.s1
    set_connection_parameter_value $cb.m0/$m.s1 baseAddress $b
}

proc export_if {name src type} { eval add_interface $name $type; set_interface_property $name EXPORT_OF $src }
export_if pcie_refclk hip.refclk {clock sink}
export_if slow_clk slow_clk.clk_in {clock sink}
export_if slow_reset slow_clk.clk_in_reset {reset sink}
export_if pcie_npor hip.npor {conduit end}
export_if pcie_serial hip.hip_serial {conduit end}
export_if pcie_ctrl hip.hip_ctrl {conduit end}
export_if pcie_status hip.hip_status {conduit end}
export_if pcie_speed hip.currentspeed {conduit end}
foreach {n dir w rv b} $pios { export_if [string range $n 4 end] $n.external_connection {conduit end} }
export_if i2c1 i2c1.i2c_serial {conduit end}
export_if i2c i2c.i2c_serial {conduit end}
export_if tsd_ctl tsd.corectl {conduit end}
export_if tsd_eoc tsd.eoc {conduit end}
export_if tsd_rst tsd.reset {conduit end}
export_if tsd_temp tsd.tempout {conduit end}
foreach n {capn0 capn1 capn2 capn3 capq0 capq1 capq2 capq3} {
    export_if ${n}_clk2 $n.clk2 {clock sink}
    export_if ${n}_reset2 $n.reset2 {reset sink}
    export_if ${n}_s2 $n.s2 {avalon slave}
}
foreach inst {phyn phyq plln pllq rstn rstq} {
    foreach i [get_instance_interfaces $inst] {
        if {[string match "pll*" $inst] && [string equal $i "tx_serial_clk"]} continue
        if {[string match "phy*" $inst] && [string match "tx_serial_clk0_*" $i]} continue
        switch [get_instance_interface_property $inst $i CLASS_NAME] {
            clock_sink   { set t {clock sink} }
            clock_source { set t {clock source} }
            reset_sink   { set t {reset sink} }
            default      { set t {conduit end} }
        }
        export_if ${inst}_$i $inst.$i $t
    }
}
save_system bitw_sys.qsys
