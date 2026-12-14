// =====================================================================================================================
// ddr4.v - top level of the DDR4 bring-up design: PCIe endpoint + both on-board DDR4 channels
// =====================================================================================================================
//
// The card carries two independent DDR4 channels of five SK hynix H5AN4G6NAFR-UHC chips (4 Gbit, x16) each. 72 of
// the 80 data lines of a channel reach the FPGA, so a channel stores 2^28 x 72 bits = 2.25 GiB. Each channel has its
// own 266.667 MHz oscillator: Y4 for the chips on the top side of the board, Y3 for the bottom side.
//
//   host --PCIe Gen3 x4--> hard IP --BAR0--> registers, I2C bus 2, die temperature       (ddr4_sys, Platform Designer)
//                                     |
//                                     +--> ddrtest "top" (0x1000) --> EMIF top    --> DDR4 top    (DDR4-2133, 72 bit)
//                                     +--> ddrtest "bot" (0x1800) --> EMIF bottom --> DDR4 bottom
//
// The EMIF instances (hard memory controller, quarter rate, no ECC) calibrate on their own after configuration; the
// host can hold them in reset through ddrctl, releasing it starts a new calibration. Both interfaces sit in the same
// I/O column and share its calibration processor (IO_AUX), which requires one common reset. Memory is reached only
// through ddrtest: a pattern tester that runs at full speed in the FPGA and single-word peek/poke.
// The sensors on I2C bus 2 and the die temperature are kept so that the host's fan control keeps working.
//
// LEDs: [0] top calibrated, [1] top calibration failed, [2] bottom calibrated, [3] bottom calibration failed,
//       [4] top test running, [5] bottom test running, [7:6] host (pio_leds[7:6]), [8] heartbeat
// PCI IDs 1172:ca7a, subsystem 1172:0030, sysid 0xCA7A0030. Register map in ddr4_sys.tcl and ddrtest.v.
// =====================================================================================================================
module ddr4 (
    input  wire        clk_u59,           // 100 MHz
    output wire [8:0]  leds,

    // PCIe interface #1, lanes 0-3 of the edge connector
    input  wire        clk_pcie1,         // 100 MHz reference clock
    input  wire        pcie1_perstn,
    input  wire [3:0]  pcie1_rx,
    output wire [3:0]  pcie1_tx,

    // I2C bus 2: board sensors
    inout  wire        sda_ch2,
    inout  wire        scl_ch2,

    // DDR4 channel "top" (reference clock y4, 266.667 MHz)
    input  wire        clk_y4,
    input  wire        ddr_top_rzq,       // 240 ohm reference resistor
    output wire        ddr_top_ck,
    output wire        ddr_top_ck_n,
    output wire        ddr_top_cke,
    output wire        ddr_top_cs_n,
    output wire        ddr_top_act_n,
    output wire [16:0] ddr_top_a,
    output wire [1:0]  ddr_top_ba,
    output wire        ddr_top_bg,
    output wire        ddr_top_par,
    input  wire        ddr_top_alert_n,
    output wire        ddr_top_odt,
    output wire        ddr_top_reset_n,
    inout  wire [8:0]  ddr_top_dqs,
    inout  wire [8:0]  ddr_top_dqs_n,
    inout  wire [8:0]  ddr_top_dbi_n,
    inout  wire [71:0] ddr_top_dq,

    // DDR4 channel "bot" (reference clock y3, 266.667 MHz)
    input  wire        clk_y3,
    input  wire        ddr_bot_rzq,       // 240 ohm reference resistor
    output wire        ddr_bot_ck,
    output wire        ddr_bot_ck_n,
    output wire        ddr_bot_cke,
    output wire        ddr_bot_cs_n,
    output wire        ddr_bot_act_n,
    output wire [16:0] ddr_bot_a,
    output wire [1:0]  ddr_bot_ba,
    output wire        ddr_bot_bg,
    output wire        ddr_bot_par,
    input  wire        ddr_bot_alert_n,
    output wire        ddr_bot_odt,
    output wire        ddr_bot_reset_n,
    inout  wire [8:0]  ddr_bot_dqs,
    inout  wire [8:0]  ddr_bot_dqs_n,
    inout  wire [8:0]  ddr_bot_dbi_n,
    inout  wire [71:0] ddr_bot_dq
);
    // -----------------------------------------------------------------------------------------------------------------
    // housekeeping on the 100 MHz oscillator: power-on reset, heartbeat, uptime, die temperature
    // -----------------------------------------------------------------------------------------------------------------
    // After a JTAG reconfiguration PERST stays high, so nothing else resets the hard IP's application side:
    // hold npor low for 2^19 cycles (5.2 ms) after configuration. The EMIFs use the same reset.
    reg  [19:0] por_cnt = 20'd0;
    wire        npor = por_cnt[19];
    always @(posedge clk_u59)
        if (!por_cnt[19])
            por_cnt <= por_cnt + 20'd1;

    reg  [31:0] uptime   = 32'd0;         // seconds since configuration
    reg  [26:0] prescale = 27'd0;         // 100e6 cycles = 1 s
    reg  [26:0] hb       = 27'd0;         // heartbeat
    always @(posedge clk_u59) begin
        hb <= hb + 27'd1;
        if (prescale == 27'd99_999_999) begin
            prescale <= 27'd0;
            uptime   <= uptime + 32'd1;
        end else
            prescale <= prescale + 27'd1;
    end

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

    // I2C open-drain pins
    wire        sda_oe, scl_oe;
    assign sda_ch2 = sda_oe ? 1'b0 : 1'bz;
    assign scl_ch2 = scl_oe ? 1'b0 : 1'bz;

    // PCIe link status for pio_status
    wire [1:0]  currentspeed;
    wire [3:0]  lane_act;
    wire [4:0]  ltssmstate;
    wire        dlup, derr_rpl, derr_cor_ext_rpl, derr_cor_ext_rcv;
    wire [31:0] status = {17'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};

    // -----------------------------------------------------------------------------------------------------------------
    // the two memory testers; address bit 11 of the exported register port selects the channel
    // -----------------------------------------------------------------------------------------------------------------
    wire         cclk, crst_n;            // PCIe core clock (250 MHz) and its reset
    wire [11:0]  csr_address;
    wire         csr_read, csr_write;
    wire [31:0]  csr_writedata;
    wire [8:0]   leds_pio;
    wire [7:0]   ddrctl;                  // [0] hold both EMIFs in reset
    wire         emif_rst_n = npor & ~ddrctl[0];

    wire         top_uclk, top_urst_n, top_cal_ok, top_cal_fail;
    wire         top_amm_ready, top_amm_read, top_amm_write, top_amm_rvalid;
    wire [24:0]  top_amm_addr;
    wire [575:0] top_amm_rdata, top_amm_wdata;
    wire [6:0]   top_amm_burst;
    wire [71:0]  top_amm_be;
    wire [31:0]  top_rdata;
    wire         top_rvalid, top_running;
    wire [4:0]   top_stat;

    wire         bot_uclk, bot_urst_n, bot_cal_ok, bot_cal_fail;
    wire         bot_amm_ready, bot_amm_read, bot_amm_write, bot_amm_rvalid;
    wire [24:0]  bot_amm_addr;
    wire [575:0] bot_amm_rdata, bot_amm_wdata;
    wire [6:0]   bot_amm_burst;
    wire [71:0]  bot_amm_be;
    wire [31:0]  bot_rdata;
    wire         bot_rvalid, bot_running;
    wire [4:0]   bot_stat;

    ddrtest u_top (
        .cclk              (cclk),
        .crst_n            (crst_n),
        .csr_addr          (csr_address[10:2]),
        .csr_read          (csr_read  & ~csr_address[11]),
        .csr_write         (csr_write & ~csr_address[11]),
        .csr_wdata         (csr_writedata),
        .csr_rdata         (top_rdata),
        .csr_rvalid        (top_rvalid),
        .stat              (top_stat),
        .running           (top_running),
        .cal_success       (top_cal_ok),
        .cal_fail          (top_cal_fail),
        .uclk              (top_uclk),
        .urst_n            (top_urst_n),
        .amm_ready         (top_amm_ready),
        .amm_read          (top_amm_read),
        .amm_write         (top_amm_write),
        .amm_address       (top_amm_addr),
        .amm_readdata      (top_amm_rdata),
        .amm_writedata     (top_amm_wdata),
        .amm_burstcount    (top_amm_burst),
        .amm_byteenable    (top_amm_be),
        .amm_readdatavalid (top_amm_rvalid)
    );

    ddrtest u_bot (
        .cclk              (cclk),
        .crst_n            (crst_n),
        .csr_addr          (csr_address[10:2]),
        .csr_read          (csr_read  &  csr_address[11]),
        .csr_write         (csr_write &  csr_address[11]),
        .csr_wdata         (csr_writedata),
        .csr_rdata         (bot_rdata),
        .csr_rvalid        (bot_rvalid),
        .stat              (bot_stat),
        .running           (bot_running),
        .cal_success       (bot_cal_ok),
        .cal_fail          (bot_cal_fail),
        .uclk              (bot_uclk),
        .urst_n            (bot_urst_n),
        .amm_ready         (bot_amm_ready),
        .amm_read          (bot_amm_read),
        .amm_write         (bot_amm_write),
        .amm_address       (bot_amm_addr),
        .amm_readdata      (bot_amm_rdata),
        .amm_writedata     (bot_amm_wdata),
        .amm_burstcount    (bot_amm_burst),
        .amm_byteenable    (bot_amm_be),
        .amm_readdatavalid (bot_amm_rvalid)
    );

    assign leds = {hb[26], leds_pio[7:6], bot_running, top_running, bot_stat[1], bot_stat[0], top_stat[1], top_stat[0]};

    // -----------------------------------------------------------------------------------------------------------------
    // Platform Designer system: PCIe hard IP, registers, I2C, temperature sensor, both EMIFs
    // -----------------------------------------------------------------------------------------------------------------
    ddr4_sys u_sys (
        .pcie_refclk_clk             (clk_pcie1),
        .pcie_npor_npor              (npor),
        .pcie_npor_pin_perst         (pcie1_perstn),
        .pcie_serial_rx_in0          (pcie1_rx[0]),
        .pcie_serial_rx_in1          (pcie1_rx[1]),
        .pcie_serial_rx_in2          (pcie1_rx[2]),
        .pcie_serial_rx_in3          (pcie1_rx[3]),
        .pcie_serial_tx_out0         (pcie1_tx[0]),
        .pcie_serial_tx_out1         (pcie1_tx[1]),
        .pcie_serial_tx_out2         (pcie1_tx[2]),
        .pcie_serial_tx_out3         (pcie1_tx[3]),
        .pcie_ctrl_test_in           (32'h0000_0000),
        .pcie_ctrl_simu_mode_pipe    (1'b0),
        .pcie_speed_currentspeed     (currentspeed),
        .pcie_status_lane_act        (lane_act),
        .pcie_status_ltssmstate      (ltssmstate),
        .pcie_status_dlup            (dlup),
        .pcie_status_derr_rpl        (derr_rpl),
        .pcie_status_derr_cor_ext_rpl(derr_cor_ext_rpl),
        .pcie_status_derr_cor_ext_rcv(derr_cor_ext_rcv),
        .cclk_clk                    (cclk),
        .crst_reset_n                (crst_n),
        .csr_waitrequest             (1'b0),
        .csr_readdata                (top_rvalid ? top_rdata : bot_rdata),
        .csr_readdatavalid           (top_rvalid | bot_rvalid),
        .csr_burstcount              (),
        .csr_writedata               (csr_writedata),
        .csr_address                 (csr_address),
        .csr_write                   (csr_write),
        .csr_read                    (csr_read),
        .csr_byteenable              (),
        .csr_debugaccess             (),
        .leds_export                 (leds_pio),
        .magic_export                (32'hCA7A0001),
        .uptime_export               (uptime),
        .scratch_export              (),
        .status_export               (status),
        .temp_export                 (temp_word),
        .ddrctl_export               (ddrctl),
        .ddrstat_export              ({3'd0, bot_stat, 3'd0, top_stat}),
        .i2c_sda_in                  (sda_ch2),
        .i2c_scl_in                  (scl_ch2),
        .i2c_sda_oe                  (sda_oe),
        .i2c_scl_oe                  (scl_oe),
        .tsd_ctl_corectl             (1'b1),
        .tsd_rst_reset               (1'b0),
        .tsd_eoc_eoc                 (tsd_eoc),

        .top_ref_clk                 (clk_y4),
        .top_grst_reset_n            (emif_rst_n),
        .top_oct_oct_rzqin           (ddr_top_rzq),
        .top_mem_mem_ck              (ddr_top_ck),
        .top_mem_mem_ck_n            (ddr_top_ck_n),
        .top_mem_mem_cke             (ddr_top_cke),
        .top_mem_mem_cs_n            (ddr_top_cs_n),
        .top_mem_mem_act_n           (ddr_top_act_n),
        .top_mem_mem_a               (ddr_top_a),
        .top_mem_mem_ba              (ddr_top_ba),
        .top_mem_mem_bg              (ddr_top_bg),
        .top_mem_mem_par             (ddr_top_par),
        .top_mem_mem_alert_n         (ddr_top_alert_n),
        .top_mem_mem_odt             (ddr_top_odt),
        .top_mem_mem_reset_n         (ddr_top_reset_n),
        .top_mem_mem_dqs             (ddr_top_dqs),
        .top_mem_mem_dqs_n           (ddr_top_dqs_n),
        .top_mem_mem_dbi_n           (ddr_top_dbi_n),
        .top_mem_mem_dq              (ddr_top_dq),
        .top_cal_local_cal_success   (top_cal_ok),
        .top_cal_local_cal_fail      (top_cal_fail),
        .top_uclk_clk                (top_uclk),
        .top_urst_reset_n            (top_urst_n),
        .top_amm_waitrequest_n       (top_amm_ready),
        .top_amm_read                (top_amm_read),
        .top_amm_write               (top_amm_write),
        .top_amm_address             (top_amm_addr),
        .top_amm_readdata            (top_amm_rdata),
        .top_amm_writedata           (top_amm_wdata),
        .top_amm_burstcount          (top_amm_burst),
        .top_amm_byteenable          (top_amm_be),
        .top_amm_readdatavalid       (top_amm_rvalid),

        .bot_ref_clk                 (clk_y3),
        .bot_grst_reset_n            (emif_rst_n),
        .bot_oct_oct_rzqin           (ddr_bot_rzq),
        .bot_mem_mem_ck              (ddr_bot_ck),
        .bot_mem_mem_ck_n            (ddr_bot_ck_n),
        .bot_mem_mem_cke             (ddr_bot_cke),
        .bot_mem_mem_cs_n            (ddr_bot_cs_n),
        .bot_mem_mem_act_n           (ddr_bot_act_n),
        .bot_mem_mem_a               (ddr_bot_a),
        .bot_mem_mem_ba              (ddr_bot_ba),
        .bot_mem_mem_bg              (ddr_bot_bg),
        .bot_mem_mem_par             (ddr_bot_par),
        .bot_mem_mem_alert_n         (ddr_bot_alert_n),
        .bot_mem_mem_odt             (ddr_bot_odt),
        .bot_mem_mem_reset_n         (ddr_bot_reset_n),
        .bot_mem_mem_dqs             (ddr_bot_dqs),
        .bot_mem_mem_dqs_n           (ddr_bot_dqs_n),
        .bot_mem_mem_dbi_n           (ddr_bot_dbi_n),
        .bot_mem_mem_dq              (ddr_bot_dq),
        .bot_cal_local_cal_success   (bot_cal_ok),
        .bot_cal_local_cal_fail      (bot_cal_fail),
        .bot_uclk_clk                (bot_uclk),
        .bot_urst_reset_n            (bot_urst_n),
        .bot_amm_waitrequest_n       (bot_amm_ready),
        .bot_amm_read                (bot_amm_read),
        .bot_amm_write               (bot_amm_write),
        .bot_amm_address             (bot_amm_addr),
        .bot_amm_readdata            (bot_amm_rdata),
        .bot_amm_writedata           (bot_amm_wdata),
        .bot_amm_burstcount          (bot_amm_burst),
        .bot_amm_byteenable          (bot_amm_be),
        .bot_amm_readdatavalid       (bot_amm_rvalid),
        .tsd_temp_tempout            (tsd_tempout)
    );
endmodule
