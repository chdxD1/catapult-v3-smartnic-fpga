// qsfp40: PCIe Gen3 x4 endpoint (1172:ca7a) + four duplex 10GBASE-R channels on the QSFP lanes (through the
// DS250DF810 retimer, which must be set to 10.3125 Gb/s over I2C bus 1 first). TX sends XGMII idles; RX exposes
// block lock / hi-BER / lock status, XGMII statistics counters, rx_clkout frequency and a 1024-word capture per lane.
// Serial loopback per lane (lctl[21:18]) closes TX->RX inside the transceiver for a cable-less self test.
// Register map in qsfp40_sys.tcl.
module qsfp40 (
    input  wire       clk_u59,       // 100 MHz
    input  wire       clk_pcie1,     // 100 MHz PCIe refclk, interface #1
    input  wire       pcie1_perstn,
    input  wire [3:0] pcie1_rx,
    output wire [3:0] pcie1_tx,
    input  wire       clk_y5,        // 644.53125 MHz, QSFP-side transceiver reference
    input  wire [3:0] qsfp_rx,       // from the retimer
    output wire [3:0] qsfp_tx,       // to the retimer
    inout  wire       sda_ch1,       // I2C bus 1: retimer 0x22, QSFP 0x50 (PIN_L20)
    inout  wire       scl_ch1,       // PIN_K20
    input  wire       modprsl,       // QSFP module present, low = present (PIN_AG15)
    output wire [8:0] leds
);
    wire [8:0]  leds_pio;
    wire [31:0] scratch_unused;
    wire [1:0]  currentspeed;
    wire [3:0]  lane_act;
    wire [4:0]  ltssmstate;
    wire        dlup, derr_rpl, derr_cor_ext_rpl, derr_cor_ext_rcv;
    wire [31:0] status = {17'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};
    reg  [31:0] uptime  = 32'd0;
    reg  [26:0] prescale = 27'd0;
    reg         sec_tick = 1'b0;
    reg  [26:0] hb = 27'd0;
    reg  [19:0] por_cnt = 20'd0;
    wire        npor = por_cnt[19];
    always @(posedge clk_u59) if (!por_cnt[19]) por_cnt <= por_cnt + 20'd1;
    always @(posedge clk_u59) begin
        hb <= hb + 27'd1;
        sec_tick <= (prescale == 27'd99_999_999);
        if (prescale == 27'd99_999_999) begin prescale <= 27'd0; uptime <= uptime + 32'd1; end
        else prescale <= prescale + 27'd1;
    end

    // I2C bus 1 open-drain
    wire sda1_oe, scl1_oe;
    assign sda_ch1 = sda1_oe ? 1'b0 : 1'bz;
    assign scl_ch1 = scl1_oe ? 1'b0 : 1'bz;

    // ---- control / status ----
    wire [31:0]  lctl;
    wire [3:0]   ltr, ltd, blk, rxrdy, txrdy, hiber, dvalid, arst, drst, tarst, tdrst, rx_calbusy, tx_calbusy;
    wire         pll_locked, pll_cal_busy, pll_powerdown;
    wire [3:0]   rxclk, txclk;
    wire [127:0] rxd [0:3];
    wire [19:0]  rxc [0:3];
    wire [3:0]   cap_done;
    wire [31:0]  freq [0:3], cnt_sop [0:3], cnt_err [0:3], cnt_idle [0:3];
    reg  [1:0]   sync_xrst = 2'b00;
    always @(posedge clk_u59) sync_xrst <= {sync_xrst[0], lctl[14]};
    wire         xcvr_reset = ~npor | sync_xrst[1];
    wire [31:0]  lstat = {1'b0, modprsl, pll_cal_busy, pll_locked, txrdy, cap_done, hiber, rxrdy, blk, ltd, ltr};
    assign leds = {hb[26], lctl[15] ? {ltd, blk} : leds_pio[7:0]};

    // ---- per lane ----
    wire [9:0]   cap_addr [0:3];
    wire [127:0] cap_data [0:3];
    wire [3:0]   cap_wr;
    wire [127:0] txd [0:3];
    wire [17:0]  txc [0:3];
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : lane
        // TX: XGMII idles (0x07 with control=1 on all 8 bytes); lctl[16] reserved for a frame generator
        assign txd[i] = {64'd0, 64'h0707_0707_0707_0707};
        assign txc[i] = {10'd0, 8'hFF};

        // RX: capture + statistics in the lane's rx_clkout domain
        reg [2:0]   sync_arm = 3'd0, sync_clr = 3'd0;
        reg         capturing = 1'b0, done = 1'b0, wr = 1'b0;
        reg [9:0]   waddr = 10'd0, wa_q = 10'd0;
        reg [127:0] wdata = 128'd0;
        reg [9:0]   fdiv = 10'd0;
        reg [31:0]  sop = 32'd0, err = 32'd0, idle = 32'd0;
        // pipeline: register the XGMII word, then the per-byte matches, then count (257.8 MHz rx_clkout)
        reg [63:0] d = 64'd0;
        reg [7:0]  c = 8'd0;
        reg        dv_q = 1'b0;
        reg [7:0]  m_sop = 8'd0, m_err = 8'd0;
        reg        is_idle = 1'b0, dv_q2 = 1'b0;
        integer k;
        reg [3:0] nsop, nerr;
        always @(posedge rxclk[i]) begin
            d <= rxd[i][63:0]; c <= rxc[i][7:0]; dv_q <= dvalid[i];
            for (k = 0; k < 8; k = k + 1) begin
                m_sop[k] <= c[k] && d[8*k +: 8] == 8'hFB;
                m_err[k] <= c[k] && d[8*k +: 8] == 8'hFE;
            end
            is_idle <= (c == 8'hFF && d == 64'h0707_0707_0707_0707);
            dv_q2 <= dv_q;
        end
        always @* begin
            nsop = 0; nerr = 0;
            for (k = 0; k < 8; k = k + 1) begin nsop = nsop + m_sop[k]; nerr = nerr + m_err[k]; end
        end
        always @(posedge rxclk[i]) begin
            sync_arm <= {sync_arm[1:0], lctl[12]};
            sync_clr <= {sync_clr[1:0], lctl[17]};
            fdiv <= fdiv + 10'd1;
            wr <= 1'b0;
            if (sync_arm[1] ^ sync_arm[2]) begin
                capturing <= 1'b1; waddr <= 10'd0; done <= 1'b0;
            end else if (capturing && (dvalid[i] || lctl[13])) begin
                wr <= 1'b1; wa_q <= waddr; waddr <= waddr + 10'd1;
                wdata <= {32'd0, rxc[i], 1'b0, dvalid[i], hiber[i], blk[i], c, d};
                if (&waddr) begin capturing <= 1'b0; done <= 1'b1; end
            end
            if (sync_clr[1] ^ sync_clr[2]) begin sop <= 0; err <= 0; idle <= 0; end
            else if (dv_q2) begin
                sop <= sop + nsop; err <= err + nerr;
                if (is_idle) idle <= idle + 32'd1;
            end
        end
        assign cap_wr[i] = wr; assign cap_addr[i] = wa_q; assign cap_data[i] = wdata; assign cap_done[i] = done;
        assign cnt_sop[i] = sop; assign cnt_err[i] = err; assign cnt_idle[i] = idle;

        reg [2:0]  sync_f = 3'd0;
        reg [21:0] fcnt = 22'd0;
        reg [31:0] fval = 32'd0;
        always @(posedge clk_u59) begin
            sync_f <= {sync_f[1:0], fdiv[9]};
            if (sec_tick) begin fval <= {fcnt, 10'd0}; fcnt <= 22'd0; end
            else if (sync_f[1] & ~sync_f[2]) fcnt <= fcnt + 22'd1;
        end
        assign freq[i] = fval;
    end endgenerate

    qsfp40_sys u_sys (
        .pcie_refclk_clk      (clk_pcie1),
        .pcie_npor_npor       (npor),
        .pcie_npor_pin_perst  (pcie1_perstn),
        .pcie_serial_rx_in0   (pcie1_rx[0]), .pcie_serial_rx_in1 (pcie1_rx[1]),
        .pcie_serial_rx_in2   (pcie1_rx[2]), .pcie_serial_rx_in3 (pcie1_rx[3]),
        .pcie_serial_tx_out0  (pcie1_tx[0]), .pcie_serial_tx_out1 (pcie1_tx[1]),
        .pcie_serial_tx_out2  (pcie1_tx[2]), .pcie_serial_tx_out3 (pcie1_tx[3]),
        .pcie_ctrl_test_in    (32'h0000_0000),
        .pcie_ctrl_simu_mode_pipe (1'b0),
        .pcie_speed_currentspeed     (currentspeed),
        .pcie_status_lane_act        (lane_act),
        .pcie_status_ltssmstate      (ltssmstate),
        .pcie_status_dlup            (dlup),
        .pcie_status_derr_rpl        (derr_rpl),
        .pcie_status_derr_cor_ext_rpl(derr_cor_ext_rpl),
        .pcie_status_derr_cor_ext_rcv(derr_cor_ext_rcv),
        .leds_export (leds_pio), .magic_export (32'hCA7A0001), .uptime_export (uptime), .scratch_export (scratch_unused),
        .status_export (status), .lctl_export (lctl), .lstat_export (lstat),
        .freq0_export (freq[0]), .sop0_export (cnt_sop[0]), .err0_export (cnt_err[0]), .idle0_export (cnt_idle[0]),
        .freq1_export (freq[1]), .sop1_export (cnt_sop[1]), .err1_export (cnt_err[1]), .idle1_export (cnt_idle[1]),
        .freq2_export (freq[2]), .sop2_export (cnt_sop[2]), .err2_export (cnt_err[2]), .idle2_export (cnt_idle[2]),
        .freq3_export (freq[3]), .sop3_export (cnt_sop[3]), .err3_export (cnt_err[3]), .idle3_export (cnt_idle[3]),
        .i2c1_sda_in (sda_ch1), .i2c1_scl_in (scl_ch1), .i2c1_sda_oe (sda1_oe), .i2c1_scl_oe (scl1_oe),
        .cap0_clk2_clk (rxclk[0]), .cap0_reset2_reset (1'b0), .cap0_reset2_reset_req (1'b0),
        .cap0_s2_address (cap_addr[0]), .cap0_s2_chipselect (cap_wr[0]), .cap0_s2_clken (1'b1), .cap0_s2_write (cap_wr[0]),
        .cap0_s2_writedata (cap_data[0]), .cap0_s2_byteenable (16'hFFFF), .cap0_s2_readdata (),
        .cap1_clk2_clk (rxclk[1]), .cap1_reset2_reset (1'b0), .cap1_reset2_reset_req (1'b0),
        .cap1_s2_address (cap_addr[1]), .cap1_s2_chipselect (cap_wr[1]), .cap1_s2_clken (1'b1), .cap1_s2_write (cap_wr[1]),
        .cap1_s2_writedata (cap_data[1]), .cap1_s2_byteenable (16'hFFFF), .cap1_s2_readdata (),
        .cap2_clk2_clk (rxclk[2]), .cap2_reset2_reset (1'b0), .cap2_reset2_reset_req (1'b0),
        .cap2_s2_address (cap_addr[2]), .cap2_s2_chipselect (cap_wr[2]), .cap2_s2_clken (1'b1), .cap2_s2_write (cap_wr[2]),
        .cap2_s2_writedata (cap_data[2]), .cap2_s2_byteenable (16'hFFFF), .cap2_s2_readdata (),
        .cap3_clk2_clk (rxclk[3]), .cap3_reset2_reset (1'b0), .cap3_reset2_reset_req (1'b0),
        .cap3_s2_address (cap_addr[3]), .cap3_s2_chipselect (cap_wr[3]), .cap3_s2_clken (1'b1), .cap3_s2_write (cap_wr[3]),
        .cap3_s2_writedata (cap_data[3]), .cap3_s2_byteenable (16'hFFFF), .cap3_s2_readdata (),
        // ATX PLL
        .pll_pll_refclk0_clk (clk_y5), .pll_pll_powerdown_pll_powerdown (pll_powerdown),
        .pll_pll_locked_pll_locked (pll_locked), .pll_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        // reset controller
        .rst_clock_clk (clk_u59), .rst_reset_reset (xcvr_reset), .rst_pll_select_pll_select (4'd0),
        .rst_pll_powerdown_pll_powerdown (pll_powerdown), .rst_pll_locked_pll_locked (pll_locked), .rst_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rst_rx_analogreset_rx_analogreset (arst), .rst_rx_digitalreset_rx_digitalreset (drst),
        .rst_rx_cal_busy_rx_cal_busy (rx_calbusy), .rst_rx_is_lockedtodata_rx_is_lockedtodata (ltd), .rst_rx_ready_rx_ready (rxrdy),
        .rst_tx_analogreset_tx_analogreset (tarst), .rst_tx_digitalreset_tx_digitalreset (tdrst),
        .rst_tx_cal_busy_tx_cal_busy (tx_calbusy), .rst_tx_ready_tx_ready (txrdy),
        // native PHY
        .phy_rx_cdr_refclk0_clk (clk_y5),
        .phy_rx_serial_data_ch0_rx_serial_data (qsfp_rx[0]), .phy_tx_serial_data_ch0_tx_serial_data (qsfp_tx[0]),
        .phy_rx_clkout_ch0_clk (rxclk[0]), .phy_rx_coreclkin_ch0_clk (rxclk[0]),
        .phy_tx_clkout_ch0_clk (txclk[0]), .phy_tx_coreclkin_ch0_clk (txclk[0]),
        .phy_rx_analogreset_ch0_rx_analogreset (arst[0]), .phy_rx_digitalreset_ch0_rx_digitalreset (drst[0]),
        .phy_tx_analogreset_ch0_tx_analogreset (tarst[0]), .phy_tx_digitalreset_ch0_tx_digitalreset (tdrst[0]),
        .phy_rx_cal_busy_ch0_rx_cal_busy (rx_calbusy[0]), .phy_tx_cal_busy_ch0_tx_cal_busy (tx_calbusy[0]),
        .phy_rx_is_lockedtodata_ch0_rx_is_lockedtodata (ltd[0]), .phy_rx_is_lockedtoref_ch0_rx_is_lockedtoref (ltr[0]),
        .phy_rx_enh_blk_lock_ch0_rx_enh_blk_lock (blk[0]), .phy_rx_enh_highber_ch0_rx_enh_highber (hiber[0]),
        .phy_rx_enh_data_valid_ch0_rx_enh_data_valid (dvalid[0]),
        .phy_rx_parallel_data_ch0_rx_parallel_data (rxd[0]), .phy_rx_control_ch0_rx_control (rxc[0]),
        .phy_tx_parallel_data_ch0_tx_parallel_data (txd[0]), .phy_tx_control_ch0_tx_control (txc[0]),
        .phy_tx_enh_data_valid_ch0_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch0_rx_set_locktodata (lctl[8 + 0]), .phy_rx_set_locktoref_ch0_rx_set_locktoref (lctl[4 + 0]),
        .phy_rx_seriallpbken_ch0_rx_seriallpbken (lctl[18 + 0]),
        .phy_rx_serial_data_ch1_rx_serial_data (qsfp_rx[1]), .phy_tx_serial_data_ch1_tx_serial_data (qsfp_tx[1]),
        .phy_rx_clkout_ch1_clk (rxclk[1]), .phy_rx_coreclkin_ch1_clk (rxclk[1]),
        .phy_tx_clkout_ch1_clk (txclk[1]), .phy_tx_coreclkin_ch1_clk (txclk[1]),
        .phy_rx_analogreset_ch1_rx_analogreset (arst[1]), .phy_rx_digitalreset_ch1_rx_digitalreset (drst[1]),
        .phy_tx_analogreset_ch1_tx_analogreset (tarst[1]), .phy_tx_digitalreset_ch1_tx_digitalreset (tdrst[1]),
        .phy_rx_cal_busy_ch1_rx_cal_busy (rx_calbusy[1]), .phy_tx_cal_busy_ch1_tx_cal_busy (tx_calbusy[1]),
        .phy_rx_is_lockedtodata_ch1_rx_is_lockedtodata (ltd[1]), .phy_rx_is_lockedtoref_ch1_rx_is_lockedtoref (ltr[1]),
        .phy_rx_enh_blk_lock_ch1_rx_enh_blk_lock (blk[1]), .phy_rx_enh_highber_ch1_rx_enh_highber (hiber[1]),
        .phy_rx_enh_data_valid_ch1_rx_enh_data_valid (dvalid[1]),
        .phy_rx_parallel_data_ch1_rx_parallel_data (rxd[1]), .phy_rx_control_ch1_rx_control (rxc[1]),
        .phy_tx_parallel_data_ch1_tx_parallel_data (txd[1]), .phy_tx_control_ch1_tx_control (txc[1]),
        .phy_tx_enh_data_valid_ch1_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch1_rx_set_locktodata (lctl[8 + 1]), .phy_rx_set_locktoref_ch1_rx_set_locktoref (lctl[4 + 1]),
        .phy_rx_seriallpbken_ch1_rx_seriallpbken (lctl[18 + 1]),
        .phy_rx_serial_data_ch2_rx_serial_data (qsfp_rx[2]), .phy_tx_serial_data_ch2_tx_serial_data (qsfp_tx[2]),
        .phy_rx_clkout_ch2_clk (rxclk[2]), .phy_rx_coreclkin_ch2_clk (rxclk[2]),
        .phy_tx_clkout_ch2_clk (txclk[2]), .phy_tx_coreclkin_ch2_clk (txclk[2]),
        .phy_rx_analogreset_ch2_rx_analogreset (arst[2]), .phy_rx_digitalreset_ch2_rx_digitalreset (drst[2]),
        .phy_tx_analogreset_ch2_tx_analogreset (tarst[2]), .phy_tx_digitalreset_ch2_tx_digitalreset (tdrst[2]),
        .phy_rx_cal_busy_ch2_rx_cal_busy (rx_calbusy[2]), .phy_tx_cal_busy_ch2_tx_cal_busy (tx_calbusy[2]),
        .phy_rx_is_lockedtodata_ch2_rx_is_lockedtodata (ltd[2]), .phy_rx_is_lockedtoref_ch2_rx_is_lockedtoref (ltr[2]),
        .phy_rx_enh_blk_lock_ch2_rx_enh_blk_lock (blk[2]), .phy_rx_enh_highber_ch2_rx_enh_highber (hiber[2]),
        .phy_rx_enh_data_valid_ch2_rx_enh_data_valid (dvalid[2]),
        .phy_rx_parallel_data_ch2_rx_parallel_data (rxd[2]), .phy_rx_control_ch2_rx_control (rxc[2]),
        .phy_tx_parallel_data_ch2_tx_parallel_data (txd[2]), .phy_tx_control_ch2_tx_control (txc[2]),
        .phy_tx_enh_data_valid_ch2_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch2_rx_set_locktodata (lctl[8 + 2]), .phy_rx_set_locktoref_ch2_rx_set_locktoref (lctl[4 + 2]),
        .phy_rx_seriallpbken_ch2_rx_seriallpbken (lctl[18 + 2]),
        .phy_rx_serial_data_ch3_rx_serial_data (qsfp_rx[3]), .phy_tx_serial_data_ch3_tx_serial_data (qsfp_tx[3]),
        .phy_rx_clkout_ch3_clk (rxclk[3]), .phy_rx_coreclkin_ch3_clk (rxclk[3]),
        .phy_tx_clkout_ch3_clk (txclk[3]), .phy_tx_coreclkin_ch3_clk (txclk[3]),
        .phy_rx_analogreset_ch3_rx_analogreset (arst[3]), .phy_rx_digitalreset_ch3_rx_digitalreset (drst[3]),
        .phy_tx_analogreset_ch3_tx_analogreset (tarst[3]), .phy_tx_digitalreset_ch3_tx_digitalreset (tdrst[3]),
        .phy_rx_cal_busy_ch3_rx_cal_busy (rx_calbusy[3]), .phy_tx_cal_busy_ch3_tx_cal_busy (tx_calbusy[3]),
        .phy_rx_is_lockedtodata_ch3_rx_is_lockedtodata (ltd[3]), .phy_rx_is_lockedtoref_ch3_rx_is_lockedtoref (ltr[3]),
        .phy_rx_enh_blk_lock_ch3_rx_enh_blk_lock (blk[3]), .phy_rx_enh_highber_ch3_rx_enh_highber (hiber[3]),
        .phy_rx_enh_data_valid_ch3_rx_enh_data_valid (dvalid[3]),
        .phy_rx_parallel_data_ch3_rx_parallel_data (rxd[3]), .phy_rx_control_ch3_rx_control (rxc[3]),
        .phy_tx_parallel_data_ch3_tx_parallel_data (txd[3]), .phy_tx_control_ch3_tx_control (txc[3]),
        .phy_tx_enh_data_valid_ch3_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch3_rx_set_locktodata (lctl[8 + 3]), .phy_rx_set_locktoref_ch3_rx_set_locktoref (lctl[4 + 3]),
        .phy_rx_seriallpbken_ch3_rx_seriallpbken (lctl[18 + 3])
    );
endmodule
