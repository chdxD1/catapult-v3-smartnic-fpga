// qsfp40am: PCIe Gen3 x4 endpoint (1172:ca7a, subsystem 0006) + four duplex transceiver channels on the QSFP lanes
// using the Enhanced PCS as a plain 64-bit pipe. TX = soft 40GBASE-R PCS (incl. the 66:64 gearbox) for an idle stream: one 64b/66b idle block
// generator, ONE scrambler over the merged stream, round-robin distribution to 4 lanes, alignment markers with BIP
// every 16384 blocks per lane (IEEE 802.3 Clause 82). RX = hardware block sync, marker detection, counters and a
// 1024-block capture per lane (optionally triggered by a marker); merging/descrambling is done by the host tool.
// Register map in qsfp40am_sys.tcl.
module qsfp40am (
    input  wire       clk_u59,
    input  wire       clk_pcie1,
    input  wire       pcie1_perstn,
    input  wire [3:0] pcie1_rx,
    output wire [3:0] pcie1_tx,
    input  wire       clk_y5,        // 644.53125 MHz
    input  wire [3:0] qsfp_rx,
    output wire [3:0] qsfp_tx,
    inout  wire       sda_ch1,
    inout  wire       scl_ch1,
    inout  wire       sda_ch2,       // I2C bus 2 (TMP411 ...), PIN_K21
    inout  wire       scl_ch2,       // PIN_J23
    input  wire       modprsl,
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
    wire sda1_oe, scl1_oe, sda2_oe, scl2_oe;
    assign sda_ch1 = sda1_oe ? 1'b0 : 1'bz;
    assign scl_ch1 = scl1_oe ? 1'b0 : 1'bz;
    assign sda_ch2 = sda2_oe ? 1'b0 : 1'bz;
    assign scl_ch2 = scl2_oe ? 1'b0 : 1'bz;

    // Arria 10 temperature sensing diode (as in telemetry): eoc is asynchronous, latch tempout on its rising edge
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

    // ---- control / status ----
    wire [31:0]  lctl;
    wire [3:0]   ltr, ltd, rxrdy, txrdy, dvalid, arst, drst, tarst, tdrst, rx_calbusy, tx_calbusy;
    wire         pll_locked, pll_cal_busy, pll_powerdown;
    wire [3:0]   rxclk, txclk;
    wire [127:0] rxd [0:3];
    wire [19:0]  rxc [0:3];
    wire [3:0]   cap_done;
    wire [31:0]  freq [0:3], cnt_am [0:3], cnt_bad [0:3], cnt_blk [0:3];
    reg  [1:0]   sync_xrst = 2'b00;
    always @(posedge clk_u59) sync_xrst <= {sync_xrst[0], lctl[14]};
    wire         xcvr_reset = ~npor | sync_xrst[1];
    wire [31:0]  lstat = {1'b0, modprsl, pll_cal_busy, pll_locked, txrdy, cap_done, 4'd0, rxrdy, blk, ltd, ltr};
    assign leds = {hb[26], lctl[15] ? {ltd, blk} : leds_pio[7:0]};

    // ================= soft 40GBASE-R TX (all four channels clocked from tx_clkout of channel 0) =================
    // PHY runs 64:64. A soft gearbox per lane packs 66-bit blocks into the 64-bit words; it asks for a new block
    // ("need") in 32 of every 33 cycles, which paces the block generator, the scrambler and the marker counter.
    wire        tclk = txclk[0];
    reg  [1:0]  sync_noam = 2'b00, sync_swaph = 2'b00, sync_revp = 2'b00;
    always @(posedge tclk) begin sync_noam <= {sync_noam[0], lctl[16]}; sync_swaph <= {sync_swaph[0], lctl[24]}; sync_revp <= {sync_revp[0], lctl[25]}; end
    wire        no_am = sync_noam[1], swap_hdr = sync_swaph[1], rev_payload = sync_revp[1];
    reg  [7:0]  gcnt = 8'd0;                       // bits buffered in the gearboxes (all lanes in step)
    wire        need = (gcnt < 8'd64);             // room for a block this cycle

    // scrambler x^58 + x^39 + 1 over the merged stream: 4 payloads (lane 0 first, bit 0 first) per block cycle
    reg  [57:0] scr = 58'h3FF_FFFF_FFFF_FFFF;      // st[0] = most recent output bit
    wire [255:0] plain = {4{64'h0000_0000_0000_001E}};   // idle control block payload (block type 0x1E, C0..C6 = 0)
    reg  [255:0] sdata;
    reg  [57:0]  st;
    reg          y;
    integer      n;
    always @* begin
        st = scr;
        for (n = 0; n < 256; n = n + 1) begin
            y = plain[n] ^ st[38] ^ st[57];
            sdata[n] = y;
            st = {st[56:0], y};
        end
    end
    reg  [13:0] amcnt = 14'd0;                     // blocks since the last alignment marker
    wire        am_now = (amcnt == 14'd0) && !no_am;
    always @(posedge tclk) if (need) begin
        amcnt <= amcnt + 14'd1;
        if (!am_now) scr <= st;                   // the scrambler does not advance while a marker is inserted
    end
    always @(posedge tclk) gcnt <= need ? gcnt + 8'd2 : gcnt - 8'd64;   // +66-64 per block, -64 on a skip cycle
    // lane markers (802.3 Table 82-2, 40GBASE-R): M0 M1 M2
    function [23:0] marker; input [1:0] l;
        case (l) 2'd0: marker = 24'h47_76_90; 2'd1: marker = 24'hE6_C4_F0; 2'd2: marker = 24'h9B_65_C5; default: marker = 24'h3D_79_A2; endcase
    endfunction
    // BIP_3 over a 66-bit block in transmission order (bit 0 first, bits 0/1 = sync header), 802.3 Table 82-4
    function [7:0] bip66; input [65:0] b; integer j; reg [7:0] r;
        begin
            r = 8'd0;
            for (j = 0; j < 8; j = j + 1) begin
                r[0] = r[0] ^ b[2 + 8*j]; r[1] = r[1] ^ b[3 + 8*j]; r[2] = r[2] ^ b[4 + 8*j];
                r[3] = r[3] ^ b[5 + 8*j]; r[4] = r[4] ^ b[6 + 8*j]; r[5] = r[5] ^ b[7 + 8*j];
                r[6] = r[6] ^ b[8 + 8*j]; r[7] = r[7] ^ b[9 + 8*j];
            end
            r[3] = r[3] ^ b[0]; r[4] = r[4] ^ b[1];
            bip66 = r;
        end
    endfunction
    function [63:0] rev64; input [63:0] x; integer k; begin for (k = 0; k < 64; k = k + 1) rev64[k] = x[63 - k]; end endfunction

    wire [127:0] txd [0:3];
    wire [17:0]  txc [0:3];
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : txl
        reg  [7:0]   bip = 8'd0;                   // running BIP since (and including) the last marker
        wire [63:0]  idle_pl = sdata[64*i +: 64];
        wire [63:0]  am_pl   = {~bip, ~marker(i), bip, marker(i)};
        wire [63:0]  pl      = rev_payload ? rev64(am_now ? am_pl : idle_pl) : (am_now ? am_pl : idle_pl);
        // block in transmission order: bit 0 = first header bit (1 for control), bit 1 = second (0), then payload bit 0..63
        wire [65:0]  blk_ser = swap_hdr ? {pl, 1'b1, 1'b0} : {pl, 1'b0, 1'b1};
        reg  [191:0] gb = 192'd0;                  // gearbox bit buffer, bit 0 = next bit to transmit
        always @(posedge tclk) begin
            if (need) begin
                gb  <= ({126'd0, blk_ser} << gcnt) | (gb >> 64);
                bip <= am_now ? bip66(blk_ser) : (bip ^ bip66(blk_ser));
            end else
                gb  <= gb >> 64;
        end
        assign txd[i] = {64'd0, gb[63:0] ^ {64{lctl[i]}}};   // per-lane TX polarity inversion
        assign txc[i] = 18'd0;
    end endgenerate

    // ================= per-lane RX (rx_clkout domains): soft 64:66 gearbox + block synchroniser =================
    wire [9:0]   cap_addr [0:3];
    wire [127:0] cap_data [0:3];
    wire [3:0]   cap_wr;
    wire [3:0]   blk;                              // soft block lock per lane
    generate for (i = 0; i < 4; i = i + 1) begin : lane
        reg [2:0]   sync_arm = 3'd0, sync_clr = 3'd0;
        reg [1:0]   sync_trig = 2'd0, sync_capall = 2'd0, sync_rxswap = 2'd0;
        reg         capturing = 1'b0, waiting = 1'b0, done = 1'b0, wr = 1'b0;
        reg [9:0]   waddr = 10'd0, wa_q = 10'd0;
        reg [127:0] wdata = 128'd0;
        reg [9:0]   fdiv = 10'd0;
        reg [27:0]  n_am = 28'd0;
        reg [31:0]  n_bad = 32'd0, n_blk = 32'd0;
        reg [3:0]   am_id = 4'hF;
        // gearbox: collect raw 64-bit words, emit 66-bit blocks; a slip consumes one extra bit
        reg [191:0] acc = 192'd0;
        reg [7:0]   acnt = 8'd0;
        reg [63:0]  w_q = 64'd0;
        reg [65:0]  blk_ser = 66'd0;
        reg         bval = 1'b0;
        reg         lock = 1'b0, slip = 1'b0;
        reg [6:0]   good = 7'd0;
        reg [5:0]   win = 6'd0;
        reg [4:0]   badw = 5'd0;
        wire        have = (acnt >= (slip ? 8'd67 : 8'd66));
        always @(posedge rxclk[i]) begin
            sync_arm <= {sync_arm[1:0], lctl[12]}; sync_clr <= {sync_clr[1:0], lctl[17]};
            sync_trig <= {sync_trig[0], lctl[22]}; sync_capall <= {sync_capall[0], lctl[13]}; sync_rxswap <= {sync_rxswap[0], lctl[26]};
            fdiv <= fdiv + 10'd1;
            w_q <= rxd[i][63:0] ^ {64{lctl[28 + i]}};        // per-lane RX polarity inversion
            // stage 1: append the word, emit a block if enough bits are buffered
            bval <= have;
            if (have) begin
                blk_ser <= slip ? acc[66:1] : acc[65:0];
                acc  <= (acc >> (slip ? 67 : 66)) | ({128'd0, w_q} << (acnt - (slip ? 8'd67 : 8'd66)));
                acnt <= acnt - (slip ? 8'd67 : 8'd66) + 8'd64;
            end else begin
                acc  <= acc | ({128'd0, w_q} << acnt);
                acnt <= acnt + 8'd64;
            end
            // stage 2: block lock state machine (802.3 49.2.13 style: 64 good headers to lock, 16 bad in 64 to unlock)
            slip <= 1'b0;
            if (bval) begin
                if (!lock) begin
                    if (blk_ser[0] ^ blk_ser[1]) begin
                        if (good == 7'd63) begin lock <= 1'b1; good <= 7'd0; win <= 6'd0; badw <= 5'd0; end
                        else good <= good + 7'd1;
                    end else begin good <= 7'd0; slip <= 1'b1; end
                end else begin
                    win <= win + 6'd1;
                    if (!(blk_ser[0] ^ blk_ser[1])) begin
                        if (badw == 5'd15) begin lock <= 1'b0; badw <= 5'd0; good <= 7'd0; end
                        else badw <= badw + 5'd1;
                    end
                    if (win == 6'd63) badw <= 5'd0;
                end
            end
        end
        assign blk[i] = lock;
        // stage 3: classify (host convention: [65:64] = {first, second} header bit, [63:0] payload bit 0 first)
        wire [1:0]  h = sync_rxswap[1] ? {blk_ser[1], blk_ser[0]} : {blk_ser[0], blk_ser[1]};
        wire [63:0] pl = blk_ser[65:2];
        wire [65:0] b2 = {h, pl};
        wire [23:0] m = pl[23:0];
        wire        mcomp = (pl[55:32] == ~pl[23:0]);
        wire        is_am = bval && (h == 2'b10) && mcomp && (m == marker(0) || m == marker(1) || m == marker(2) || m == marker(3));
        wire [3:0]  am_lane = (m == marker(0)) ? 4'd0 : (m == marker(1)) ? 4'd1 : (m == marker(2)) ? 4'd2 : (m == marker(3)) ? 4'd3 : 4'hF;
        always @(posedge rxclk[i]) begin
            wr <= 1'b0;
            if (sync_arm[1] ^ sync_arm[2]) begin
                capturing <= !sync_trig[1]; waiting <= sync_trig[1]; waddr <= 10'd0; done <= 1'b0;
            end else begin
                if (waiting && is_am) begin waiting <= 1'b0; capturing <= 1'b1; end
                if ((capturing || (waiting && is_am)) && (bval || sync_capall[1])) begin
                    wr <= 1'b1; wa_q <= waddr; waddr <= waddr + 10'd1;
                    wdata <= {52'd0, am_lane, is_am, bval, lock, b2};
                    if (&waddr) begin capturing <= 1'b0; done <= 1'b1; end
                end
            end
            if (sync_clr[1] ^ sync_clr[2]) begin n_am <= 0; n_bad <= 0; n_blk <= 0; am_id <= 4'hF; end
            else if (bval) begin
                n_blk <= n_blk + 32'd1;
                if (!(blk_ser[0] ^ blk_ser[1])) n_bad <= n_bad + 32'd1;
                if (is_am) begin n_am <= n_am + 28'd1; am_id <= am_lane; end
            end
        end
        assign cap_wr[i] = wr; assign cap_addr[i] = wa_q; assign cap_data[i] = wdata; assign cap_done[i] = done;
        assign cnt_am[i] = {am_id, n_am}; assign cnt_bad[i] = n_bad; assign cnt_blk[i] = n_blk;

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

    qsfp40am_sys u_sys (
        .pcie_refclk_clk      (clk_pcie1),
        .slow_clk_clk         (clk_u59), .slow_reset_reset_n (npor),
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
        .freq0_export (freq[0]), .sop0_export (cnt_am[0]), .err0_export (cnt_bad[0]), .idle0_export (cnt_blk[0]),
        .freq1_export (freq[1]), .sop1_export (cnt_am[1]), .err1_export (cnt_bad[1]), .idle1_export (cnt_blk[1]),
        .freq2_export (freq[2]), .sop2_export (cnt_am[2]), .err2_export (cnt_bad[2]), .idle2_export (cnt_blk[2]),
        .freq3_export (freq[3]), .sop3_export (cnt_am[3]), .err3_export (cnt_bad[3]), .idle3_export (cnt_blk[3]),
        .i2c1_sda_in (sda_ch1), .i2c1_scl_in (scl_ch1), .i2c1_sda_oe (sda1_oe), .i2c1_scl_oe (scl1_oe),
        .i2c_sda_in (sda_ch2), .i2c_scl_in (scl_ch2), .i2c_sda_oe (sda2_oe), .i2c_scl_oe (scl2_oe),
        .temp_export (temp_word), .tsd_ctl_corectl (1'b1), .tsd_rst_reset (1'b0), .tsd_eoc_eoc (tsd_eoc), .tsd_temp_tempout (tsd_tempout),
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
        .pll_pll_refclk0_clk (clk_y5), .pll_pll_powerdown_pll_powerdown (pll_powerdown),
        .pll_pll_locked_pll_locked (pll_locked), .pll_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rst_clock_clk (clk_u59), .rst_reset_reset (xcvr_reset), .rst_pll_select_pll_select (4'd0),
        .rst_pll_powerdown_pll_powerdown (pll_powerdown), .rst_pll_locked_pll_locked (pll_locked), .rst_pll_cal_busy_pll_cal_busy (pll_cal_busy),
        .rst_rx_analogreset_rx_analogreset (arst), .rst_rx_digitalreset_rx_digitalreset (drst),
        .rst_rx_cal_busy_rx_cal_busy (rx_calbusy), .rst_rx_is_lockedtodata_rx_is_lockedtodata (ltd), .rst_rx_ready_rx_ready (rxrdy),
        .rst_tx_analogreset_tx_analogreset (tarst), .rst_tx_digitalreset_tx_digitalreset (tdrst),
        .rst_tx_cal_busy_tx_cal_busy (tx_calbusy), .rst_tx_ready_tx_ready (txrdy),
        .phy_rx_cdr_refclk0_clk (clk_y5),
        .phy_rx_serial_data_ch0_rx_serial_data (qsfp_rx[0]), .phy_tx_serial_data_ch0_tx_serial_data (qsfp_tx[0]),
        .phy_rx_clkout_ch0_clk (rxclk[0]), .phy_rx_coreclkin_ch0_clk (rxclk[0]),
        .phy_tx_clkout_ch0_clk (txclk[0]), .phy_tx_coreclkin_ch0_clk (tclk),
        .phy_rx_analogreset_ch0_rx_analogreset (arst[0]), .phy_rx_digitalreset_ch0_rx_digitalreset (drst[0]),
        .phy_tx_analogreset_ch0_tx_analogreset (tarst[0]), .phy_tx_digitalreset_ch0_tx_digitalreset (tdrst[0]),
        .phy_rx_cal_busy_ch0_rx_cal_busy (rx_calbusy[0]), .phy_tx_cal_busy_ch0_tx_cal_busy (tx_calbusy[0]),
        .phy_rx_is_lockedtodata_ch0_rx_is_lockedtodata (ltd[0]), .phy_rx_is_lockedtoref_ch0_rx_is_lockedtoref (ltr[0]),
        .phy_rx_enh_data_valid_ch0_rx_enh_data_valid (dvalid[0]),
        .phy_rx_parallel_data_ch0_rx_parallel_data (rxd[0]), .phy_rx_control_ch0_rx_control (rxc[0]),
        .phy_tx_parallel_data_ch0_tx_parallel_data (txd[0]), .phy_tx_control_ch0_tx_control (txc[0]),
        .phy_tx_enh_data_valid_ch0_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch0_rx_set_locktodata (lctl[8 + 0]), .phy_rx_set_locktoref_ch0_rx_set_locktoref (lctl[4 + 0]),
        .phy_rx_seriallpbken_ch0_rx_seriallpbken (lctl[18 + 0]),
        .phy_rx_serial_data_ch1_rx_serial_data (qsfp_rx[1]), .phy_tx_serial_data_ch1_tx_serial_data (qsfp_tx[1]),
        .phy_rx_clkout_ch1_clk (rxclk[1]), .phy_rx_coreclkin_ch1_clk (rxclk[1]),
        .phy_tx_clkout_ch1_clk (txclk[1]), .phy_tx_coreclkin_ch1_clk (tclk),
        .phy_rx_analogreset_ch1_rx_analogreset (arst[1]), .phy_rx_digitalreset_ch1_rx_digitalreset (drst[1]),
        .phy_tx_analogreset_ch1_tx_analogreset (tarst[1]), .phy_tx_digitalreset_ch1_tx_digitalreset (tdrst[1]),
        .phy_rx_cal_busy_ch1_rx_cal_busy (rx_calbusy[1]), .phy_tx_cal_busy_ch1_tx_cal_busy (tx_calbusy[1]),
        .phy_rx_is_lockedtodata_ch1_rx_is_lockedtodata (ltd[1]), .phy_rx_is_lockedtoref_ch1_rx_is_lockedtoref (ltr[1]),
        .phy_rx_enh_data_valid_ch1_rx_enh_data_valid (dvalid[1]),
        .phy_rx_parallel_data_ch1_rx_parallel_data (rxd[1]), .phy_rx_control_ch1_rx_control (rxc[1]),
        .phy_tx_parallel_data_ch1_tx_parallel_data (txd[1]), .phy_tx_control_ch1_tx_control (txc[1]),
        .phy_tx_enh_data_valid_ch1_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch1_rx_set_locktodata (lctl[8 + 1]), .phy_rx_set_locktoref_ch1_rx_set_locktoref (lctl[4 + 1]),
        .phy_rx_seriallpbken_ch1_rx_seriallpbken (lctl[18 + 1]),
        .phy_rx_serial_data_ch2_rx_serial_data (qsfp_rx[2]), .phy_tx_serial_data_ch2_tx_serial_data (qsfp_tx[2]),
        .phy_rx_clkout_ch2_clk (rxclk[2]), .phy_rx_coreclkin_ch2_clk (rxclk[2]),
        .phy_tx_clkout_ch2_clk (txclk[2]), .phy_tx_coreclkin_ch2_clk (tclk),
        .phy_rx_analogreset_ch2_rx_analogreset (arst[2]), .phy_rx_digitalreset_ch2_rx_digitalreset (drst[2]),
        .phy_tx_analogreset_ch2_tx_analogreset (tarst[2]), .phy_tx_digitalreset_ch2_tx_digitalreset (tdrst[2]),
        .phy_rx_cal_busy_ch2_rx_cal_busy (rx_calbusy[2]), .phy_tx_cal_busy_ch2_tx_cal_busy (tx_calbusy[2]),
        .phy_rx_is_lockedtodata_ch2_rx_is_lockedtodata (ltd[2]), .phy_rx_is_lockedtoref_ch2_rx_is_lockedtoref (ltr[2]),
        .phy_rx_enh_data_valid_ch2_rx_enh_data_valid (dvalid[2]),
        .phy_rx_parallel_data_ch2_rx_parallel_data (rxd[2]), .phy_rx_control_ch2_rx_control (rxc[2]),
        .phy_tx_parallel_data_ch2_tx_parallel_data (txd[2]), .phy_tx_control_ch2_tx_control (txc[2]),
        .phy_tx_enh_data_valid_ch2_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch2_rx_set_locktodata (lctl[8 + 2]), .phy_rx_set_locktoref_ch2_rx_set_locktoref (lctl[4 + 2]),
        .phy_rx_seriallpbken_ch2_rx_seriallpbken (lctl[18 + 2]),
        .phy_rx_serial_data_ch3_rx_serial_data (qsfp_rx[3]), .phy_tx_serial_data_ch3_tx_serial_data (qsfp_tx[3]),
        .phy_rx_clkout_ch3_clk (rxclk[3]), .phy_rx_coreclkin_ch3_clk (rxclk[3]),
        .phy_tx_clkout_ch3_clk (txclk[3]), .phy_tx_coreclkin_ch3_clk (tclk),
        .phy_rx_analogreset_ch3_rx_analogreset (arst[3]), .phy_rx_digitalreset_ch3_rx_digitalreset (drst[3]),
        .phy_tx_analogreset_ch3_tx_analogreset (tarst[3]), .phy_tx_digitalreset_ch3_tx_digitalreset (tdrst[3]),
        .phy_rx_cal_busy_ch3_rx_cal_busy (rx_calbusy[3]), .phy_tx_cal_busy_ch3_tx_cal_busy (tx_calbusy[3]),
        .phy_rx_is_lockedtodata_ch3_rx_is_lockedtodata (ltd[3]), .phy_rx_is_lockedtoref_ch3_rx_is_lockedtoref (ltr[3]),
        .phy_rx_enh_data_valid_ch3_rx_enh_data_valid (dvalid[3]),
        .phy_rx_parallel_data_ch3_rx_parallel_data (rxd[3]), .phy_rx_control_ch3_rx_control (rxc[3]),
        .phy_tx_parallel_data_ch3_tx_parallel_data (txd[3]), .phy_tx_control_ch3_tx_control (txc[3]),
        .phy_tx_enh_data_valid_ch3_tx_enh_data_valid (1'b1),
        .phy_rx_set_locktodata_ch3_rx_set_locktodata (lctl[8 + 3]), .phy_rx_set_locktoref_ch3_rx_set_locktoref (lctl[4 + 3]),
        .phy_rx_seriallpbken_ch3_rx_seriallpbken (lctl[18 + 3])
    );
endmodule
