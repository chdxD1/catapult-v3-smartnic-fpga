// Milestone 3: board telemetry over PCIe Gen3 x4: Arria 10 die temperature sensor + I2C master on the
// card's bus 2 (TMP411, LM25066, MP2958, PCA9535, EEPROM), driven from the host through BAR0. (Avalon-MM hard IP) exposing LEDs and ID registers on BAR0.
// PCI IDs 1172:ca7a, subsystem 1172:0001. Register map in telemetry_sys.tcl.
module telemetry (
    input  wire       clk_u59,       // 100 MHz
    input  wire       clk_pcie1,     // 100 MHz PCIe refclk, interface #1 (edge lanes 1-8)
    input  wire       pcie1_perstn,
    input  wire [3:0] pcie1_rx,     // lanes 0-3 of PCIe interface #1
    output wire [3:0] pcie1_tx,
    output wire [8:0] leds,
    inout  wire       sda_ch2,       // I2C bus 2, PIN_K21
    inout  wire       scl_ch2,       // I2C bus 2, PIN_J23
    inout  wire       sda_ch1,       // I2C bus 1 (retimer, QSFP), PIN_L20
    inout  wire       scl_ch1,       // I2C bus 1, PIN_K20
    input  wire       modprsl,       // QSFP module present (low = present), PIN_AG15
    output wire       oe_u22,        // U22 SN74AVC4T774 transceiver (FPGA <-> NIC / PCA9535), PIN_AV27, reset: 1 = disabled
    output wire [2:0] dir_u22,       // PIN_J20 J18 J21
    inout  wire [3:0] io_u22,        // PIN_H21 H22 L19 AV24
    input  wire [2:0] io_j11         // header J11, PIN_A24 A25 A26
);
    wire [11:0] u22_out;
    assign oe_u22  = u22_out[0];
    assign dir_u22 = u22_out[3:1];
    genvar gi;
    generate for (gi = 0; gi < 4; gi = gi + 1) begin : g_u22
        assign io_u22[gi] = u22_out[8 + gi] ? u22_out[4 + gi] : 1'bz;
    end endgenerate
    wire [6:0] u22_in = {io_j11, io_u22};
    // I2C open-drain
    wire sda_oe, scl_oe, sda1_oe, scl1_oe;   // from the I2C cores (bus 2, bus 1)
    wire [3:0] bb;                // host bit-bang override: [0] sda2 low, [1] scl2 low, [2] sda1 low, [3] scl1 low
    assign sda_ch2 = (sda_oe  | bb[0]) ? 1'b0 : 1'bz;
    assign scl_ch2 = (scl_oe  | bb[1]) ? 1'b0 : 1'bz;
    assign sda_ch1 = (sda1_oe | bb[2]) ? 1'b0 : 1'bz;
    assign scl_ch1 = (scl1_oe | bb[3]) ? 1'b0 : 1'bz;
    wire [8:0] pins = {modprsl, scl1_oe, sda1_oe, scl_ch1, sda_ch1, scl_oe, sda_oe, scl_ch2, sda_ch2};

    // Arria 10 temperature sensing diode: eoc is asynchronous, latch tempout on its rising edge
    wire        tsd_eoc;
    wire [9:0]  tsd_tempout;
    reg  [2:0]  eoc_sync = 3'b000;
    reg  [9:0]  temp_q   = 10'd0;
    reg  [15:0] eoc_cnt  = 16'd0;
    always @(posedge clk_u59) begin
        eoc_sync <= {eoc_sync[1:0], tsd_eoc};
        if (eoc_sync[1] & ~eoc_sync[2]) begin
            temp_q  <= tsd_tempout;
            eoc_cnt <= eoc_cnt + 16'd1;
        end
    end
    wire [31:0] temp_word = {eoc_cnt, 6'd0, temp_q};
    wire [8:0]  leds_pio;
    wire [31:0] scratch_unused;
    wire [1:0]  currentspeed;
    wire [3:0]  lane_act;
    wire [4:0]  ltssmstate;
    wire        dlup, derr_rpl, derr_cor_ext_rpl, derr_cor_ext_rcv;
    wire [31:0] status = {17'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};
    reg  [31:0] uptime  = 32'd0;     // seconds since configuration
    reg  [26:0] prescale = 27'd0;    // 100e6 cycles = 1 s
    reg  [26:0] hb = 27'd0;          // heartbeat on the 100 MHz oscillator
    // Power-on reset for the PCIe hard IP: after a JTAG reconfiguration PERST stays high, so nothing
    // else resets the IP's application side. Hold npor low for 2^19 cycles (5.2 ms) after configuration.
    reg  [19:0] por_cnt = 20'd0;
    wire        npor = por_cnt[19];
    always @(posedge clk_u59) if (!por_cnt[19]) por_cnt <= por_cnt + 20'd1;

    always @(posedge clk_u59) begin
        hb <= hb + 27'd1;
        if (prescale == 27'd99_999_999) begin
            prescale <= 27'd0;
            uptime   <= uptime + 32'd1;
        end else
            prescale <= prescale + 27'd1;
    end

    // LED[8] = heartbeat (FPGA alive even without PCIe), LED[7:0] = host-controlled
    assign leds = {hb[26], leds_pio[7:0]};

    telemetry_sys u_sys (
        .pcie_refclk_clk      (clk_pcie1),
        .pcie_npor_npor       (npor),
        .pcie_npor_pin_perst  (pcie1_perstn),
        .pcie_serial_rx_in0   (pcie1_rx[0]),
        .pcie_serial_rx_in1   (pcie1_rx[1]),
        .pcie_serial_rx_in2   (pcie1_rx[2]),
        .pcie_serial_rx_in3   (pcie1_rx[3]),
        .pcie_serial_tx_out0  (pcie1_tx[0]),
        .pcie_serial_tx_out1  (pcie1_tx[1]),
        .pcie_serial_tx_out2  (pcie1_tx[2]),
        .pcie_serial_tx_out3  (pcie1_tx[3]),
        .pcie_ctrl_test_in    (32'h0000_0000),
        .pcie_ctrl_simu_mode_pipe (1'b0),
        .scratch_export       (scratch_unused),
        .temp_export          (temp_word),
        .pins_export          (pins),
        .u22_out_export       (u22_out),
        .u22_in_export        (u22_in),
        .bb_export            (bb),
        .i2c_sda_in           (sda_ch2),
        .i2c_scl_in           (scl_ch2),
        .i2c_sda_oe           (sda_oe),
        .i2c_scl_oe           (scl_oe),
        .i2c1_sda_in          (sda_ch1),
        .i2c1_scl_in          (scl_ch1),
        .i2c1_sda_oe          (sda1_oe),
        .i2c1_scl_oe          (scl1_oe),
        .tsd_ctl_corectl      (1'b1),
        .tsd_rst_reset        (1'b0),
        .tsd_eoc_eoc          (tsd_eoc),
        .tsd_temp_tempout     (tsd_tempout),
        .status_export        (status),
        .pcie_speed_currentspeed     (currentspeed),
        .pcie_status_lane_act        (lane_act),
        .pcie_status_ltssmstate      (ltssmstate),
        .pcie_status_dlup            (dlup),
        .pcie_status_derr_rpl        (derr_rpl),
        .pcie_status_derr_cor_ext_rpl(derr_cor_ext_rpl),
        .pcie_status_derr_cor_ext_rcv(derr_cor_ext_rcv),
        .leds_export          (leds_pio),
        .magic_export         (32'hCA7A0001),
        .uptime_export        (uptime)
    );
endmodule
