// nicprbs: niclisten (raw 64-bit RX on the four ConnectX-4 Lx lanes) with the same channels made duplex, TX driving the NIC's receivers
// with a fabric PRBS31 / PRBS7 / clock pattern, and per-lane PRBS recurrence checkers with error counters on RX.
// Serial order: bit 0 of each 64-bit word first (matches what the NIC sends). Register map in nicprbs_sys.tcl.
module nicprbs (
    input  wire       clk_u59,       // 100 MHz
    input  wire       clk_pcie1,     // 100 MHz PCIe refclk, interface #1
    input  wire       pcie1_perstn,
    input  wire [3:0] pcie1_rx,
    output wire [3:0] pcie1_tx,
    input  wire       clk_y6,        // 644.53125 MHz: CDR reference and ATX PLL reference for the NIC lanes
    input  wire [3:0] mell_rx,       // NIC TX -> FPGA
    output wire [3:0] mell_tx,       // FPGA -> NIC RX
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

    // ---- control / status ----
    wire [31:0]  lctl;                       // coreclk domain, quasi-static (toggles are synchronised per lane)
    wire [3:0]   ltr, ltd, rxrdy, txrdy, dvalid, arst, drst, tarst, tdrst, rx_calbusy, tx_calbusy;
    wire         pll_locked, pll_cal_busy, pll_powerdown;
    wire [3:0]   rxclk, txclk;
    wire [127:0] rxd [0:3];
    wire [19:0]  rxc [0:3];
    wire [127:0] txd [0:3];
    wire [17:0]  txc [0:3];
    wire [3:0]   cap_done;
    wire [31:0]  freq [0:3], errc [0:3], wrdc [0:3];
    reg  [1:0]   sync_xrst = 2'b00;
    always @(posedge clk_u59) sync_xrst <= {sync_xrst[0], lctl[14]};
    wire         xcvr_reset = ~npor | sync_xrst[1];
    wire [31:0]  lstat = {2'd0, pll_cal_busy, pll_locked, dvalid, cap_done, rx_calbusy, rxrdy, txrdy, ltd, ltr};
    assign leds = {hb[26], lctl[15] ? {ltd, txrdy} : leds_pio[7:0]};

    // ---- TX pattern generators (tx_clkout of channel 0 clocks all four channels, same PLL) ----
    wire tclk = txclk[0];
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : tx
        reg  [30:0] s31 = 31'h7FFF_FFFF;     // x^31 + x^28 + 1, s31[0] = most recent bit
        reg  [6:0]  s7  = 7'h7F;             // x^7 + x^6 + 1
        reg  [63:0] out = 64'd0;
        reg  [63:0] n31, n7;
        reg  [30:0] t31;
        reg  [6:0]  t7;
        integer k;
        always @* begin
            t31 = s31; t7 = s7;
            for (k = 0; k < 64; k = k + 1) begin
                n31[k] = t31[30] ^ t31[27]; t31 = {t31[29:0], n31[k]};
                n7[k]  = t7[6] ^ t7[5];     t7  = {t7[5:0], n7[k]};
            end
        end
        always @(posedge tclk) begin
            s31 <= t31; s7 <= t7;
            case (lctl[17:16])
                2'd0:    out <= n31 ^ {64{lctl[18]}};
                2'd1:    out <= n7  ^ {64{lctl[18]}};
                2'd2:    out <= 64'hAAAA_AAAA_AAAA_AAAA ^ {64{lctl[18]}};
                default: out <= {64{lctl[18]}};
            endcase
        end
        assign txd[i] = {64'd0, out};
        assign txc[i] = 18'd0;
    end endgenerate

    // ---- RX: PRBS recurrence checkers + capture + rx_clkout frequency counters ----
    wire [9:0]   cap_addr [0:3];
    wire [127:0] cap_data [0:3];
    wire [3:0]   cap_wr;
    generate for (i = 0; i < 4; i = i + 1) begin : lane
        // checker: seq = {64 new bits, 31 previous bits}, time-ordered oldest..newest
        wire [63:0] w = rxd[i][63:0];
        reg  [30:0] hist = 31'd0;
        wire [94:0] seq = {w, hist};
        reg  [63:0] e, e_q = 64'd0;
        reg  [6:0]  pc, pc_q = 7'd0;
        reg  [31:0] ecnt = 32'd0, wcnt = 32'd0;
        reg  [2:0]  sync_clr = 3'd0;
        integer k, m;
        always @* begin
            for (k = 0; k < 64; k = k + 1)
                e[k] = lctl[25] ^ (lctl[24] ? (seq[31 + k] ^ seq[31 + k - 6] ^ seq[31 + k - 7])
                                            : (seq[31 + k] ^ seq[31 + k - 28] ^ seq[31 + k - 31]));
            pc = 7'd0;
            for (m = 0; m < 64; m = m + 1) pc = pc + {6'd0, e_q[m]};
        end
        always @(posedge rxclk[i]) begin
            hist <= w[63:33];
            e_q <= e; pc_q <= pc;
            sync_clr <= {sync_clr[1:0], lctl[19]};
            if (sync_clr[1] ^ sync_clr[2]) begin ecnt <= 32'd0; wcnt <= 32'd0; end
            else if (~&wcnt) begin                                  // saturate instead of wrapping
                ecnt <= (&ecnt[31:7]) ? 32'hFFFF_FFFF : ecnt + {25'd0, pc_q};
                wcnt <= wcnt + 32'd1;
            end
        end
        assign errc[i] = ecnt; assign wrdc[i] = wcnt;

        // capture (as niclisten)
        reg [2:0]   sync_arm = 3'd0;
        reg         capturing = 1'b0, done = 1'b0, wr = 1'b0;
        reg [9:0]   waddr = 10'd0, wa_q = 10'd0;
        reg [127:0] wdata = 128'd0;
        reg [9:0]   fdiv = 10'd0;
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
            if (sec_tick) begin fval <= {fcnt, 10'd0}; fcnt <= 22'd0; end
            else if (sync_f[1] & ~sync_f[2]) fcnt <= fcnt + 22'd1;
        end
        assign freq[i] = fval;
    end endgenerate

    nicprbs_sys u_sys (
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
        .slow_clk_clk         (clk_u59), .slow_reset_reset_n (npor),
        .leds_export          (leds_pio),
        .magic_export         (32'hCA7A0001),
        .uptime_export        (uptime),
        .scratch_export       (scratch_unused),
        .status_export        (status),
        .lctl_export          (lctl),
        .lstat_export         (lstat),
        .freq0_export (freq[0]), .freq1_export (freq[1]), .freq2_export (freq[2]), .freq3_export (freq[3]),
        .err0_export  (errc[0]), .err1_export  (errc[1]), .err2_export  (errc[2]), .err3_export  (errc[3]),
        .wrd0_export  (wrdc[0]), .wrd1_export  (wrdc[1]), .wrd2_export  (wrdc[2]), .wrd3_export  (wrdc[3]),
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
        // ATX PLL + reset controller
        .pll_pll_refclk0_clk (clk_y6), .pll_pll_powerdown_pll_powerdown (pll_powerdown),
        .pll_pll_locked_pll_locked (pll_locked), .pll_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rst_clock_clk (clk_u59), .rst_reset_reset (xcvr_reset), .rst_pll_select_pll_select (4'd0),
        .rst_pll_powerdown_pll_powerdown (pll_powerdown), .rst_pll_locked_pll_locked (pll_locked), .rst_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rst_rx_analogreset_rx_analogreset (arst), .rst_rx_digitalreset_rx_digitalreset (drst),
        .rst_rx_cal_busy_rx_cal_busy (rx_calbusy), .rst_rx_is_lockedtodata_rx_is_lockedtodata (ltd), .rst_rx_ready_rx_ready (rxrdy),
        .rst_tx_analogreset_tx_analogreset (tarst), .rst_tx_digitalreset_tx_digitalreset (tdrst),
        .rst_tx_cal_busy_tx_cal_busy (tx_calbusy), .rst_tx_ready_tx_ready (txrdy),
        // RX-only PHY (as niclisten raw)
        .phy_rx_cdr_refclk0_clk (clk_y6),
        .phy_rx_serial_data_ch0_rx_serial_data (mell_rx[0]), .phy_rx_serial_data_ch1_rx_serial_data (mell_rx[1]),
        .phy_rx_serial_data_ch2_rx_serial_data (mell_rx[2]), .phy_rx_serial_data_ch3_rx_serial_data (mell_rx[3]),
        .phy_rx_clkout_ch0_clk (rxclk[0]), .phy_rx_clkout_ch1_clk (rxclk[1]), .phy_rx_clkout_ch2_clk (rxclk[2]), .phy_rx_clkout_ch3_clk (rxclk[3]),
        .phy_rx_coreclkin_ch0_clk (rxclk[0]), .phy_rx_coreclkin_ch1_clk (rxclk[1]), .phy_rx_coreclkin_ch2_clk (rxclk[2]), .phy_rx_coreclkin_ch3_clk (rxclk[3]),
        .phy_rx_analogreset_ch0_rx_analogreset (arst[0]), .phy_rx_analogreset_ch1_rx_analogreset (arst[1]),
        .phy_rx_analogreset_ch2_rx_analogreset (arst[2]), .phy_rx_analogreset_ch3_rx_analogreset (arst[3]),
        .phy_rx_digitalreset_ch0_rx_digitalreset (drst[0]), .phy_rx_digitalreset_ch1_rx_digitalreset (drst[1]),
        .phy_rx_digitalreset_ch2_rx_digitalreset (drst[2]), .phy_rx_digitalreset_ch3_rx_digitalreset (drst[3]),
        .phy_rx_cal_busy_ch0_rx_cal_busy (rx_calbusy[0]), .phy_rx_cal_busy_ch1_rx_cal_busy (rx_calbusy[1]),
        .phy_rx_cal_busy_ch2_rx_cal_busy (rx_calbusy[2]), .phy_rx_cal_busy_ch3_rx_cal_busy (rx_calbusy[3]),
        .phy_rx_is_lockedtodata_ch0_rx_is_lockedtodata (ltd[0]), .phy_rx_is_lockedtodata_ch1_rx_is_lockedtodata (ltd[1]),
        .phy_rx_is_lockedtodata_ch2_rx_is_lockedtodata (ltd[2]), .phy_rx_is_lockedtodata_ch3_rx_is_lockedtodata (ltd[3]),
        .phy_rx_is_lockedtoref_ch0_rx_is_lockedtoref (ltr[0]), .phy_rx_is_lockedtoref_ch1_rx_is_lockedtoref (ltr[1]),
        .phy_rx_is_lockedtoref_ch2_rx_is_lockedtoref (ltr[2]), .phy_rx_is_lockedtoref_ch3_rx_is_lockedtoref (ltr[3]),
        .phy_rx_enh_blk_lock_ch0_rx_enh_blk_lock (), .phy_rx_enh_blk_lock_ch1_rx_enh_blk_lock (),
        .phy_rx_enh_blk_lock_ch2_rx_enh_blk_lock (), .phy_rx_enh_blk_lock_ch3_rx_enh_blk_lock (),
        .phy_rx_enh_data_valid_ch0_rx_enh_data_valid (dvalid[0]), .phy_rx_enh_data_valid_ch1_rx_enh_data_valid (dvalid[1]),
        .phy_rx_enh_data_valid_ch2_rx_enh_data_valid (dvalid[2]), .phy_rx_enh_data_valid_ch3_rx_enh_data_valid (dvalid[3]),
        .phy_rx_parallel_data_ch0_rx_parallel_data (rxd[0]), .phy_rx_parallel_data_ch1_rx_parallel_data (rxd[1]),
        .phy_rx_parallel_data_ch2_rx_parallel_data (rxd[2]), .phy_rx_parallel_data_ch3_rx_parallel_data (rxd[3]),
        .phy_rx_control_ch0_rx_control (rxc[0]), .phy_rx_control_ch1_rx_control (rxc[1]), .phy_rx_control_ch2_rx_control (rxc[2]), .phy_rx_control_ch3_rx_control (rxc[3]),
        .phy_rx_set_locktodata_ch0_rx_set_locktodata (lctl[8]), .phy_rx_set_locktodata_ch1_rx_set_locktodata (lctl[9]),
        .phy_rx_set_locktodata_ch2_rx_set_locktodata (lctl[10]), .phy_rx_set_locktodata_ch3_rx_set_locktodata (lctl[11]),
        .phy_rx_set_locktoref_ch0_rx_set_locktoref (lctl[4]), .phy_rx_set_locktoref_ch1_rx_set_locktoref (lctl[5]),
        .phy_rx_set_locktoref_ch2_rx_set_locktoref (lctl[6]), .phy_rx_set_locktoref_ch3_rx_set_locktoref (lctl[7]),
        .phy_rx_seriallpbken_ch0_rx_seriallpbken (lctl[20]), .phy_rx_seriallpbken_ch1_rx_seriallpbken (lctl[21]),
        .phy_rx_seriallpbken_ch2_rx_seriallpbken (lctl[22]), .phy_rx_seriallpbken_ch3_rx_seriallpbken (lctl[23]),
        // TX side of the same channels
        .phy_tx_serial_data_ch0_tx_serial_data (mell_tx[0]), .phy_tx_serial_data_ch1_tx_serial_data (mell_tx[1]),
        .phy_tx_serial_data_ch2_tx_serial_data (mell_tx[2]), .phy_tx_serial_data_ch3_tx_serial_data (mell_tx[3]),
        .phy_tx_clkout_ch0_clk (txclk[0]), .phy_tx_clkout_ch1_clk (txclk[1]), .phy_tx_clkout_ch2_clk (txclk[2]), .phy_tx_clkout_ch3_clk (txclk[3]),
        .phy_tx_coreclkin_ch0_clk (tclk), .phy_tx_coreclkin_ch1_clk (tclk), .phy_tx_coreclkin_ch2_clk (tclk), .phy_tx_coreclkin_ch3_clk (tclk),
        .phy_tx_analogreset_ch0_tx_analogreset (tarst[0]), .phy_tx_analogreset_ch1_tx_analogreset (tarst[1]),
        .phy_tx_analogreset_ch2_tx_analogreset (tarst[2]), .phy_tx_analogreset_ch3_tx_analogreset (tarst[3]),
        .phy_tx_digitalreset_ch0_tx_digitalreset (tdrst[0]), .phy_tx_digitalreset_ch1_tx_digitalreset (tdrst[1]),
        .phy_tx_digitalreset_ch2_tx_digitalreset (tdrst[2]), .phy_tx_digitalreset_ch3_tx_digitalreset (tdrst[3]),
        .phy_tx_cal_busy_ch0_tx_cal_busy (tx_calbusy[0]), .phy_tx_cal_busy_ch1_tx_cal_busy (tx_calbusy[1]),
        .phy_tx_cal_busy_ch2_tx_cal_busy (tx_calbusy[2]), .phy_tx_cal_busy_ch3_tx_cal_busy (tx_calbusy[3]),
        .phy_tx_parallel_data_ch0_tx_parallel_data (txd[0]), .phy_tx_parallel_data_ch1_tx_parallel_data (txd[1]),
        .phy_tx_parallel_data_ch2_tx_parallel_data (txd[2]), .phy_tx_parallel_data_ch3_tx_parallel_data (txd[3]),
        .phy_tx_control_ch0_tx_control (txc[0]), .phy_tx_control_ch1_tx_control (txc[1]), .phy_tx_control_ch2_tx_control (txc[2]), .phy_tx_control_ch3_tx_control (txc[3]),
        .phy_tx_enh_data_valid_ch0_tx_enh_data_valid (1'b1), .phy_tx_enh_data_valid_ch1_tx_enh_data_valid (1'b1),
        .phy_tx_enh_data_valid_ch2_tx_enh_data_valid (1'b1), .phy_tx_enh_data_valid_ch3_tx_enh_data_valid (1'b1)
    );
endmodule
