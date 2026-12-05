// niclisten: PCIe Gen3 x4 endpoint (1172:ca7a, as pcie_leds) plus four RX-only transceiver channels on the lanes
// that come from the ConnectX-4 Lx (mell_rx[3:0], CDR reference Y6 = 644.53125 MHz). Per lane the host can read
// CDR lock / block-lock status, the rx_clkout frequency (= recovered line rate / 64) and a capture of 1024
// consecutive 66-bit blocks (Enhanced PCS, block synchronizer on, decoder/descrambler off). Register map in niclisten_sys.tcl.
module niclisten (
    input  wire       clk_u59,       // 100 MHz
    input  wire       clk_pcie1,     // 100 MHz PCIe refclk, interface #1
    input  wire       pcie1_perstn,
    input  wire [3:0] pcie1_rx,
    output wire [3:0] pcie1_tx,
    input  wire       clk_y6,        // 644.53125 MHz, CDR reference for the NIC lanes
    input  wire [3:0] mell_rx,       // NIC TX -> FPGA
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

    // ---- listener control / status ----
    wire [31:0] lctl;                        // coreclk domain, quasi-static
    wire [3:0]  ltr, ltd, blk, rdy, calbusy, dvalid, arst, drst;
    wire [3:0]  rxclk;
    wire [127:0] rxd0, rxd1, rxd2, rxd3;
    wire [3:0]  cap_done;
    wire [31:0] freq [0:3];
    reg  [1:0]  sync_xrst = 2'b00;           // host-requested transceiver reset -> clk_u59
    always @(posedge clk_u59) sync_xrst <= {sync_xrst[0], lctl[14]};
    wire        xcvr_reset = ~npor | sync_xrst[1];
    wire [31:0] lstat = {4'd0, dvalid, cap_done, calbusy, rdy, blk, ltd, ltr};
    assign leds = {hb[26], lctl[15] ? {ltd, blk} : leds_pio[7:0]};

    // ---- per-lane capture (rx_clkout domain) and rx_clkout frequency counter (clk_u59 domain) ----
    wire [9:0]   cap_addr [0:3];
    wire [127:0] cap_data [0:3];
    wire [3:0]   cap_wr;
    wire [127:0] rxd [0:3];
    assign rxd[0] = rxd0; assign rxd[1] = rxd1; assign rxd[2] = rxd2; assign rxd[3] = rxd3;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : lane
        reg [2:0]   sync_arm = 3'd0;
        reg         capturing = 1'b0, done = 1'b0, wr = 1'b0;
        reg [9:0]   waddr = 10'd0, wa_q = 10'd0;
        reg [127:0] wdata = 128'd0;
        reg [9:0]   fdiv = 10'd0;            // rx_clkout / 1024 -> slow toggle crossing into clk_u59
        always @(posedge rxclk[i]) begin
            sync_arm <= {sync_arm[1:0], lctl[12]};
            fdiv <= fdiv + 10'd1;
            wr <= 1'b0;
            if (sync_arm[1] ^ sync_arm[2]) begin
                capturing <= 1'b1; waddr <= 10'd0; done <= 1'b0;
            end else if (capturing && (dvalid[i] || lctl[13])) begin
                wr <= 1'b1; wdata <= rxd[i]; wa_q <= waddr; waddr <= waddr + 10'd1;
                if (&waddr) begin capturing <= 1'b0; done <= 1'b1; end
            end
        end
        assign cap_wr[i] = wr; assign cap_addr[i] = wa_q; assign cap_data[i] = wdata; assign cap_done[i] = done;

        reg [2:0]  sync_f = 3'd0;
        reg [21:0] fcnt = 22'd0;
        reg [31:0] fval = 32'd0;
        always @(posedge clk_u59) begin
            sync_f <= {sync_f[1:0], fdiv[9]};
            if (sec_tick) begin fval <= {fcnt, 10'd0}; fcnt <= 22'd0; end       // edges x 1024 = Hz
            else if (sync_f[1] & ~sync_f[2]) fcnt <= fcnt + 22'd1;
        end
        assign freq[i] = fval;
    end endgenerate

    niclisten_sys u_sys (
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
        .leds_export          (leds_pio),
        .magic_export         (32'hCA7A0001),
        .uptime_export        (uptime),
        .scratch_export       (scratch_unused),
        .status_export        (status),
        .lctl_export          (lctl),
        .lstat_export         (lstat),
        .freq0_export         (freq[0]), .freq1_export (freq[1]), .freq2_export (freq[2]), .freq3_export (freq[3]),
        // capture RAM write ports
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
        // transceiver reset controller
        .rst_clock_clk (clk_u59), .rst_reset_reset (xcvr_reset),
        .rst_rx_analogreset_rx_analogreset (arst), .rst_rx_digitalreset_rx_digitalreset (drst),
        .rst_rx_cal_busy_rx_cal_busy (calbusy), .rst_rx_is_lockedtodata_rx_is_lockedtodata (ltd),
        .rst_rx_ready_rx_ready (rdy),
        // native PHY, 4 RX channels
        .phy_rx_cdr_refclk0_clk (clk_y6),
        .phy_rx_serial_data_ch0_rx_serial_data (mell_rx[0]), .phy_rx_serial_data_ch1_rx_serial_data (mell_rx[1]),
        .phy_rx_serial_data_ch2_rx_serial_data (mell_rx[2]), .phy_rx_serial_data_ch3_rx_serial_data (mell_rx[3]),
        .phy_rx_clkout_ch0_clk (rxclk[0]), .phy_rx_clkout_ch1_clk (rxclk[1]), .phy_rx_clkout_ch2_clk (rxclk[2]), .phy_rx_clkout_ch3_clk (rxclk[3]),
        .phy_rx_coreclkin_ch0_clk (rxclk[0]), .phy_rx_coreclkin_ch1_clk (rxclk[1]), .phy_rx_coreclkin_ch2_clk (rxclk[2]), .phy_rx_coreclkin_ch3_clk (rxclk[3]),
        .phy_rx_analogreset_ch0_rx_analogreset (arst[0]), .phy_rx_analogreset_ch1_rx_analogreset (arst[1]),
        .phy_rx_analogreset_ch2_rx_analogreset (arst[2]), .phy_rx_analogreset_ch3_rx_analogreset (arst[3]),
        .phy_rx_digitalreset_ch0_rx_digitalreset (drst[0]), .phy_rx_digitalreset_ch1_rx_digitalreset (drst[1]),
        .phy_rx_digitalreset_ch2_rx_digitalreset (drst[2]), .phy_rx_digitalreset_ch3_rx_digitalreset (drst[3]),
        .phy_rx_cal_busy_ch0_rx_cal_busy (calbusy[0]), .phy_rx_cal_busy_ch1_rx_cal_busy (calbusy[1]),
        .phy_rx_cal_busy_ch2_rx_cal_busy (calbusy[2]), .phy_rx_cal_busy_ch3_rx_cal_busy (calbusy[3]),
        .phy_rx_is_lockedtodata_ch0_rx_is_lockedtodata (ltd[0]), .phy_rx_is_lockedtodata_ch1_rx_is_lockedtodata (ltd[1]),
        .phy_rx_is_lockedtodata_ch2_rx_is_lockedtodata (ltd[2]), .phy_rx_is_lockedtodata_ch3_rx_is_lockedtodata (ltd[3]),
        .phy_rx_is_lockedtoref_ch0_rx_is_lockedtoref (ltr[0]), .phy_rx_is_lockedtoref_ch1_rx_is_lockedtoref (ltr[1]),
        .phy_rx_is_lockedtoref_ch2_rx_is_lockedtoref (ltr[2]), .phy_rx_is_lockedtoref_ch3_rx_is_lockedtoref (ltr[3]),
        .phy_rx_enh_blk_lock_ch0_rx_enh_blk_lock (blk[0]), .phy_rx_enh_blk_lock_ch1_rx_enh_blk_lock (blk[1]),
        .phy_rx_enh_blk_lock_ch2_rx_enh_blk_lock (blk[2]), .phy_rx_enh_blk_lock_ch3_rx_enh_blk_lock (blk[3]),
        .phy_rx_enh_data_valid_ch0_rx_enh_data_valid (dvalid[0]), .phy_rx_enh_data_valid_ch1_rx_enh_data_valid (dvalid[1]),
        .phy_rx_enh_data_valid_ch2_rx_enh_data_valid (dvalid[2]), .phy_rx_enh_data_valid_ch3_rx_enh_data_valid (dvalid[3]),
        .phy_rx_parallel_data_ch0_rx_parallel_data (rxd0), .phy_rx_parallel_data_ch1_rx_parallel_data (rxd1),
        .phy_rx_parallel_data_ch2_rx_parallel_data (rxd2), .phy_rx_parallel_data_ch3_rx_parallel_data (rxd3),
        .phy_rx_control_ch0_rx_control (), .phy_rx_control_ch1_rx_control (), .phy_rx_control_ch2_rx_control (), .phy_rx_control_ch3_rx_control (),
        .phy_rx_set_locktodata_ch0_rx_set_locktodata (lctl[8]), .phy_rx_set_locktodata_ch1_rx_set_locktodata (lctl[9]),
        .phy_rx_set_locktodata_ch2_rx_set_locktodata (lctl[10]), .phy_rx_set_locktodata_ch3_rx_set_locktodata (lctl[11]),
        .phy_rx_set_locktoref_ch0_rx_set_locktoref (lctl[4]), .phy_rx_set_locktoref_ch1_rx_set_locktoref (lctl[5]),
        .phy_rx_set_locktoref_ch2_rx_set_locktoref (lctl[6]), .phy_rx_set_locktoref_ch3_rx_set_locktoref (lctl[7])
    );
endmodule
