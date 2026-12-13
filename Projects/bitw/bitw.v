// =====================================================================================================================
// bitw.v - top level of the VXLAN EVPN leaf data plane ("bump in the wire")
// =====================================================================================================================
//
// The design sits between two 4-lane serial links and bridges them with a full MAC layer, a forwarding engine and a
// frame editor per direction:
//
//   side N ("NIC")   = the ConnectX-4 Lx lanes at 12.890625 Gb/s (Mellanox 50GBASE-KR4 = 40GBASE-R PCS at 12.89):
//                      workloads and the control VF of the host live behind it
//   side Q ("QSFP")  = the QSFP+ lanes at 10.3125 Gb/s (40GBASE-R): fabric / VXLAN underlay
//
// Per side (s = 0 for N, 1 for Q) the data path is
//
//   pcs_rx_lane x4 -> pcs_rx_align -> rx_mac -> [gcm_rx, Q only] -> fwd -> fw_fifo x / h / m
//                                                                            |     |     |
//        x = across to the other side's transmitter  <-----------------------+     |     |
//        h = hairpin back to this side (N only: punt/inject/local routing) <-------+     |
//        m = mirror copy to the fabric transmitter  <-----------------------------------+
//
//   fw_arb (N) / fw_repl + fw_arb (Q) -> frame_edit -> [gcm_tx, Q only] -> tx_mac -> pcs_tx
//
// Frames travel as 256-bit words ("fw" stream: v, sop, eop, err, lb = valid bytes in the last word, d) with a 199-bit
// descriptor per frame that the forwarding engine writes and the editor executes (layouts: fwd.v, edit.v, repl.v).
// Idles, alignment markers and faults are regenerated locally; the links are otherwise transparent.
//
// Clock domains: every lane has its own recovered clock (rxclk[s][i], ~201/161 MHz for 64 bits per cycle per lane);
// lane 0's clock runs the receive side of a side, txclk[s][0] the transmit side. clk_u59 (100 MHz) is the housekeeping
// and PCIe application clock. Frames cross between the domains only in fw_fifo (dcfifo).
//
// Control: PCIe Gen3 x4 endpoint (1172:ca7a) with a Platform Designer system (bitw_sys, built from bitw_sys.tcl) that
// exposes PIO registers (control words, counters) and capture RAMs; the register map lives in bitw_sys.tcl and
// tools/bitw.py. Tables are written through a 4-word window (tw_addr/tw_d0..3/tw_go, see tbl_writer in tables.v).
//
// Register bit assignments decoded in this file:
//
//   lctl[s] (per-side link control)             ctl_reg (global control)
//     [3:0]   TX lane polarity invert              [11:0]  control VLAN id (punt/inject tag, 4000)
//     [7:4]   rx_set_locktoref per lane            [14:12] control VLAN PCP
//     [11:8]  rx_set_locktodata per lane           [16]    punt enable
//     [12]    capture arm (toggle)                 [17]    forwarding enable (off = transparent pass-through)
//     [13]    capture all (also invalid blocks)    [18]    ARP/ND responder enable
//     [14]    transceiver reset                    [19]    mirroring enable
//     [16]    TX without alignment markers         [20]    ESP engines enable (off = bypass)
//     [17]    clear counters (toggle)
//     [21:18] serial loopback per lane            act_ctl: [0] activity capture toggle, [1] learn FIFO pop toggle
//     [22]    capture: wait for an alignment      tw_addr: [31:28] table, [15:0] index; table 15 (SA) index =
//             marker before capturing                      {sa[7:0], word[4:0]}: 0..14 round keys, 16 editor
//     [23]    PAUSE generation towards the link            salt/SPI/seq, 17..20 H^1..H^4, 21 rx salt/SPI/valid,
//             partner when the x FIFO fills               22..25 H^5..H^8
//     [26]    swap the two 32-bit halves of rx data
//     [31:28] RX lane polarity invert
//
//   lstat[s] = {modprsl (Q only), aligned, pll_cal_busy, pll_locked, txrdy[3:0], cap_done[3:0], 4'd0, rxrdy[3:0],
//               block lock[3:0], lockedtodata[3:0], lockedtoref[3:0]}
// =====================================================================================================================
module bitw (
    input  wire       clk_u59,          // 100 MHz housekeeping / PCIe application clock
    input  wire       clk_pcie1,        // PCIe reference clock
    input  wire       pcie1_perstn,     // PCIe fundamental reset (active low)
    input  wire [3:0] pcie1_rx,
    output wire [3:0] pcie1_tx,
    input  wire       clk_y5,           // 644.53125 MHz transceiver reference, QSFP side
    input  wire [3:0] qsfp_rx,
    output wire [3:0] qsfp_tx,
    input  wire       clk_y6,           // 644.53125 MHz transceiver reference, NIC side
    input  wire [3:0] mell_rx,
    output wire [3:0] mell_tx,
    inout  wire       sda_ch1,          // I2C bus 1: QSFP cage, retimer (open drain)
    inout  wire       scl_ch1,
    inout  wire       sda_ch2,          // I2C bus 2: board sensors
    inout  wire       scl_ch2,
    input  wire       modprsl,          // QSFP module present (active low)
    output wire [8:0] leds
);
    // ------------------------------------------------------------------
    // Housekeeping (identical to qsfp40am): PCIe status word, uptime,
    // heartbeat, power-on reset, I2C open-drain drivers, die temperature
    // ------------------------------------------------------------------
    wire [8:0]  leds_pio;
    wire [31:0] scratch_unused;
    wire [1:0]  currentspeed;
    wire [3:0]  lane_act;
    wire [4:0]  ltssmstate;
    wire        dlup, derr_rpl, derr_cor_ext_rpl, derr_cor_ext_rcv;
    wire [31:0] status = {17'd0, derr_cor_ext_rcv, derr_cor_ext_rpl, derr_rpl, dlup, ltssmstate, lane_act, currentspeed};
    reg  [31:0] uptime  = 32'd0;        // seconds since configuration
    reg  [26:0] prescale = 27'd0;       // 100 MHz -> 1 Hz
    reg         sec_tick = 1'b0;        // one-cycle pulse per second (frequency counters below)
    reg  [26:0] hb = 27'd0;             // heartbeat counter for the LED
    reg  [19:0] por_cnt = 20'd0;        // power-on reset: npor released after 2^19 cycles (~5 ms)
    wire        npor = por_cnt[19];
    always @(posedge clk_u59) if (!por_cnt[19]) por_cnt <= por_cnt + 20'd1;
    always @(posedge clk_u59) begin
        hb <= hb + 27'd1;
        sec_tick <= (prescale == 27'd99_999_999);
        if (prescale == 27'd99_999_999) begin
            prescale <= 27'd0;
            uptime <= uptime + 32'd1;
        end else begin
            prescale <= prescale + 27'd1;
        end
    end
    // I2C: the masters in bitw_sys drive "output enable" only; the pin is pulled low or left floating
    wire sda1_oe, scl1_oe, sda2_oe, scl2_oe;
    assign sda_ch1 = sda1_oe ? 1'b0 : 1'bz;
    assign scl_ch1 = scl1_oe ? 1'b0 : 1'bz;
    assign sda_ch2 = sda2_oe ? 1'b0 : 1'bz;
    assign scl_ch2 = scl2_oe ? 1'b0 : 1'bz;
    // temperature sensing diode: latch the reading on every end-of-conversion edge, count conversions
    wire        tsd_eoc;
    wire [9:0]  tsd_tempout;
    reg  [2:0]  eoc_sync = 3'b000;
    reg  [9:0]  temp_q   = 10'd0;
    reg  [15:0] eoc_cnt  = 16'd0;
    always @(posedge clk_u59) begin
        eoc_sync <= {eoc_sync[1:0], tsd_eoc};
        if (eoc_sync[1] & ~eoc_sync[2]) begin
            temp_q <= tsd_tempout;
            eoc_cnt <= eoc_cnt + 16'd1;
        end
    end
    wire [31:0] temp_word = {eoc_cnt, 6'd0, temp_q};

    // ------------------------------------------------------------------
    // Per-side signals (index 0 = N/NIC, 1 = Q/QSFP)
    // ------------------------------------------------------------------
    // transceiver control and status
    wire [31:0]  lctl   [0:1];                       // link control register of side s (bits: see header)
    wire [3:0]   ltr [0:1], ltd [0:1], rxrdy [0:1], txrdy [0:1], dvalid [0:1], arst [0:1], drst [0:1], tarst [0:1], tdrst [0:1], rx_calbusy [0:1], tx_calbusy [0:1];
    wire         pll_locked [0:1], pll_cal_busy [0:1], pll_powerdown [0:1];
    wire [3:0]   rxclk [0:1], txclk [0:1];           // per-lane recovered / transmit clocks
    wire [127:0] rxd [0:1][0:3];                     // PHY parallel data (64 bits used per lane)
    wire [19:0]  rxc [0:1][0:3];
    wire [63:0]  txd [0:1][0:3];
    // lane capture RAMs (debug: raw 66-bit blocks per lane, 1024 entries)
    wire [3:0]   cap_done [0:1];
    wire [31:0]  freq [0:1][0:3], cnt_am [0:1][0:3], cnt_bad [0:1][0:3], cnt_blk [0:1][0:3];   // per lane: rx clock frequency, markers, bad headers, blocks
    wire [9:0]   cap_addr [0:1][0:3];
    wire [127:0] cap_data [0:1][0:3];
    wire [3:0]   cap_wr [0:1];
    wire [3:0]   blk [0:1];                          // block lock per lane
    wire         aligned [0:1];                      // all four lanes deskewed and reordered
    wire [7:0]   lanemap [0:1];                      // physical -> logical lane map (2 bits per lane)
    wire [31:0]  n_loss [0:1], n_amg [0:1], n_txg [0:1];
    // counters, by producing module (all 32 bit, cleared with lctl[17])
    wire [31:0]  rx_f [0:1], rx_crc [0:1], rx_ctrl [0:1], rx_short [0:1];   // rx_mac of side s: frames, CRC errors, MAC control frames, runts
    wire [31:0]  f_in [0:1], f_drop [0:1], f_lvl [0:1], f_out [0:1];        // fw_fifo x written by side s's RX (read by the other side's TX)
    wire [31:0]  tx_f [0:1], tx_pz [0:1];                                    // tx_mac of side s: frames, PAUSE frames sent
    wire [31:0]  fw_l2 [0:1], fw_drop [0:1], fw_l3 [0:1], fw_dcp [0:1], fw_miss [0:1], fw_dbg [0:1], fw_resp [0:1], fw_rlim [0:1], fw_mir [0:1];   // fwd of side s
    wire [31:0]  m_in [0:1], m_drop [0:1];           // mirror FIFO of side s (read by the fabric transmitter)
    wire [31:0]  c_etx [0:1], c_erx [0:1], c_ebad [0:1], c_eovf [0:1];   // ESP engines: encrypted, decrypted, bad ICV, decrypt input overflows (fabric side only)
    // mirror copies: output of each side's mirror FIFO (fabric TX clock)
    wire         mv [0:1], msop [0:1], meop [0:1], merr [0:1], mrdy [0:1];
    wire [5:0]   mlb [0:1];
    wire [255:0] md [0:1];
    wire [198:0] mdesc [0:1];
    wire [31:0]  plim [0:1];                         // punt rate limit per side {burst, tokens per 65536 cycles}
    wire [31:0]  ed_f [0:1], ed_drop [0:1], ed_enc [0:1], ed_dec [0:1];  // frame_edit of side s's TX: frames, dropped, encapsulated, decapsulated
    wire [31:0]  tx_dbg [0:1], ff_dbg [0:1];
    wire [31:0]  rp_cop [0:1], rp_drop [0:1];                              // BUM replicator (fabric TX only): copies, drops
    assign rp_cop[0] = 32'd0;
    assign rp_drop[0] = 32'd0;
    wire [31:0]  cl_punt [0:1], cl_inject [0:1], cl_flood [0:1];           // fwd of side s: punted, injected, flooded
    wire [31:0]  h_in, h_drop, h_lvl, h_out;                               // hairpin FIFO (NIC side)
    // hairpin FIFO output (NIC TX clock)
    wire         hov, hosop, hoeop, hoerr, hordy;
    wire [5:0]   holb;
    wire [255:0] hod;
    wire [198:0] hodesc;
    // host registers
    wire [31:0]  gwmac_lo, gwmac_hi, ctl_reg;        // gateway MAC (anycast gateway / router MAC), global control (bits: see header)
    wire [31:0]  act_addr, act_ctl, act_q;           // activity bitmaps: word address, {[1] learn pop toggle, [0] capture toggle}, captured word
    wire [63:0]  learn_q;                            // learn FIFO head {valid, 3'b0, vid, mac}
    wire [31:0]  fw_actq [0:1];                      // per side; only the NIC side has activity/learn logic
    wire [63:0]  fw_learn [0:1];
    assign act_q = fw_actq[0];
    assign learn_q = fw_learn[0];
    wire [31:0]  my_ip, tw_addr, tw_d0, tw_d1, tw_d2, tw_d3, tw_go;   // VTEP IP; table write window
    wire [47:0]  gw_mac = {gwmac_hi[15:0], gwmac_lo};
    reg  [1:0]   sync_xrst [0:1];
    wire         xcvr_reset [0:1];
    wire [31:0]  lstat [0:1];
    // PCS groups (4 x 66-bit blocks) and frame words between the modules of a side
    wire         gv [0:1];                           // aligned receive group of side s
    wire [263:0] gd [0:1];
    wire         sv [0:1];                           // transmit group of side s (tx_mac -> pcs_tx)
    wire [263:0] sd [0:1];
    wire         sp [0:1];
    wire         fv [0:1], fsop [0:1], feop [0:1], ferr [0:1];       // rx_mac output of side s
    wire [5:0]   flb [0:1];
    wire [255:0] fd [0:1];
    wire         ov [0:1], osop [0:1], oeop [0:1], oerr [0:1], ordy [0:1];   // output of the x FIFO feeding side s's TX (written by the other side)
    wire [5:0]   olb [0:1];
    wire [255:0] od [0:1];
    wire [198:0] odesc [0:1];
    // PAUSE: generated towards the partner (pz_*), received from the partner (rxpz_*), applied to our transmitter (hold_*)
    wire         pz_req [0:1], hold_req [0:1], rxpz_v [0:1];
    wire [15:0]  pz_q [0:1], hold_q [0:1], rxpz_q [0:1];

    genvar s, i;
    generate for (s = 0; s < 2; s = s + 1) begin : side
        // ------------------------------------------------------------------
        // Transceiver reset and link status word
        // ------------------------------------------------------------------
        initial sync_xrst[s] = 2'b00;
        always @(posedge clk_u59) sync_xrst[s] <= {sync_xrst[s][0], lctl[s][14]};
        assign xcvr_reset[s] = ~npor | sync_xrst[s][1];
        assign lstat[s] = {(s == 1) ? modprsl : 1'b0, aligned[s], pll_cal_busy[s], pll_locked[s], txrdy[s], cap_done[s], 4'd0, rxrdy[s], blk[s], ltd[s], ltr[s]};

        // ------------------------------------------------------------------
        // Transmit path of side s (txclk[s][0]):
        //   frame sources -> arbiter -> frame_edit -> [gcm_tx] -> tx_mac -> pcs_tx
        // ------------------------------------------------------------------
        pcs_tx tx (.clk(txclk[s][0]), .no_am(lctl[s][16]), .txinv(lctl[s][3:0]), .src_valid(sv[s]), .src_data(sd[s]), .src_pop(sp[s]),
                   .txd0(txd[s][0]), .txd1(txd[s][1]), .txd2(txd[s][2]), .txd3(txd[s][3]), .n_groups(n_txg[s]));
        // arbiter output = the editor's input
        wire         av, asop, aeop, aerr, ardy;
        wire [5:0]   alb;
        wire [255:0] ad;
        wire [198:0] adesc;
        // table writes in this TX clock domain (the editor's session table and the SA table, side Q only)
        wire         etwe;
        wire [3:0]   etws;
        wire [15:0]  etwa;
        wire [127:0] etwd;
        if (s == 0) begin : arb
            // NIC side: frames from the fabric (x FIFO of side Q) and the hairpin FIFO; hairpin has priority between frames
            assign etwe = 1'b0;
            assign etws = 4'd0;
            assign etwa = 16'd0;
            assign etwd = 128'd0;
            fw_arb ar (.clk(txclk[0][0]), .v0(ov[0]), .sop0(osop[0]), .eop0(oeop[0]), .err0(oerr[0]), .lb0(olb[0]), .d0(od[0]), .desc0(odesc[0]), .rdy0(ordy[0]),
                       .v1(hov), .sop1(hosop), .eop1(hoeop), .err1(hoerr), .lb1(holb), .d1(hod), .desc1(hodesc), .rdy1(hordy),
                       .ov(av), .osop(asop), .oeop(aeop), .oerr(aerr), .olb(alb), .od(ad), .odesc(adesc), .ordy(ardy));
        end else begin : repl
            // Fabric side: frames from the NIC (x FIFO of side N) pass through the BUM replicator - flood frames are
            // stored and sent once per VTEP of their flood list - and then share the editor with the mirror copies of
            // both sides (strict priority to the main traffic)
            wire         rwe;
            wire [3:0]   rws;
            wire [15:0]  rwa;
            wire [127:0] rwd;
            tbl_writer twr (.clk(txclk[1][0]), .tw_addr(tw_addr), .tw_data({tw_d3, tw_d2, tw_d1, tw_d0}), .tw_go(tw_go[0]), .we(rwe), .sel(rws), .addr(rwa), .data(rwd));
            assign etwe = rwe;
            assign etws = rws;
            assign etwa = rwa;
            assign etwd = rwd;
            wire         rv, rsop, reop, rerr, rrdy;
            wire [5:0]   rlb;
            wire [255:0] rd;
            wire [198:0] rdesc;
            fw_repl rp (.clk(txclk[1][0]), .clr(lctl[1][17]), .tw_we(rwe), .tw_sel(rws), .tw_addr(rwa), .tw_data(rwd),
                        .iv(ov[1]), .isop(osop[1]), .ieop(oeop[1]), .ierr(oerr[1]), .ilb(olb[1]), .id(od[1]), .idesc(odesc[1]), .irdy(ordy[1]),
                        .ov(rv), .osop(rsop), .oeop(reop), .oerr(rerr), .olb(rlb), .od(rd), .odesc(rdesc), .ordy(rrdy), .n_copies(rp_cop[1]), .n_drop(rp_drop[1]));
            // mirror copies of both sides, merged first (N over Q), then behind the main traffic
            wire         m2v, m2sop, m2eop, m2err, m2rdy;
            wire [5:0]   m2lb;
            wire [255:0] m2d;
            wire [198:0] m2desc;
            fw_arb am0 (.clk(txclk[1][0]), .v0(mv[0]), .sop0(msop[0]), .eop0(meop[0]), .err0(merr[0]), .lb0(mlb[0]), .d0(md[0]), .desc0(mdesc[0]), .rdy0(mrdy[0]),
                        .v1(mv[1]), .sop1(msop[1]), .eop1(meop[1]), .err1(merr[1]), .lb1(mlb[1]), .d1(md[1]), .desc1(mdesc[1]), .rdy1(mrdy[1]),
                        .ov(m2v), .osop(m2sop), .oeop(m2eop), .oerr(m2err), .olb(m2lb), .od(m2d), .odesc(m2desc), .ordy(m2rdy));
            fw_arb am1 (.clk(txclk[1][0]), .v0(m2v), .sop0(m2sop), .eop0(m2eop), .err0(m2err), .lb0(m2lb), .d0(m2d), .desc0(m2desc), .rdy0(m2rdy),
                        .v1(rv), .sop1(rsop), .eop1(reop), .err1(rerr), .lb1(rlb), .d1(rd), .desc1(rdesc), .rdy1(rrdy),
                        .ov(av), .osop(asop), .oeop(aeop), .oerr(aerr), .olb(alb), .od(ad), .odesc(adesc), .ordy(ardy));
        end
        // Frame editor: executes the descriptor (tag operations, VXLAN encap/decap, routing rewrite, ESP header, ARP/ND
        // reply, mirror encapsulation) on the way to tx_mac. my_mac = 02:ca:7a:00:00:01 (N) / :02 (Q) is the source MAC
        // of frames the card originates itself (PAUSE, GRE carriers); rt_mac = the anycast gateway MAC.
        wire         ev, esop, eeop, eerr, erdy;
        wire [5:0]   elb;
        wire [255:0] ed;
        // ESP command for gcm_tx, valid with the frame: SA, payload offset/length, next header, sequence number, SPI, salt
        wire         oc_esp;
        wire [7:0]   oc_sa, oc_nh;
        wire [13:0]  oc_p, oc_len;
        wire [63:0]  oc_seq;
        wire [31:0]  oc_spi, oc_salt;
        frame_edit fe (.clk(txclk[s][0]), .clr(lctl[s][17]), .iv(av), .isop(asop), .ieop(aeop), .ierr(aerr), .ilb(alb), .id(ad), .idesc(adesc[185:0]), .irdy(ardy),
                       .my_mac(48'h02CA7A000000 | (s + 1)), .rt_mac(gw_mac), .my_ip(my_ip), .ctl_vid(ctl_reg[11:0]), .ctl_pcp(ctl_reg[14:12]),
                       .tw_we(etwe), .tw_sel(etws), .tw_addr(etwa), .tw_data(etwd),
                       .ov(ev), .osop(esop), .oeop(eeop), .oerr(eerr), .olb(elb), .od(ed), .ordy(erdy),
                       .oc_esp(oc_esp), .oc_sa(oc_sa), .oc_nh(oc_nh), .oc_p(oc_p), .oc_len(oc_len), .oc_seq(oc_seq), .oc_spi(oc_spi), .oc_salt(oc_salt),
                       .n_frames(ed_f[s]), .n_drop(ed_drop[s]), .n_encap(ed_enc[s]), .n_decap(ed_dec[s]));
        // Fabric side only: the ESP encryption engine between the editor and the transmit MAC. Its key material comes
        // from table 15 written in this clock domain: words 0..14 of an SA are the AES round keys (rk_*), words 17..20
        // and 22..25 the GHASH key powers H^1..H^8 (sa_ws 1..8; word 21 is the receive engine's and is skipped here).
        wire         tv_, tsop, teop, terr, trdy;
        wire [5:0]   tlb;
        wire [255:0] td;
        if (s == 1) begin : esptx
            gcm_tx gtx (.clk(txclk[1][0]), .rk_we(etwe && etws == 4'd15 && etwa[4:0] < 5'd15), .rk_sa(etwa[12:5]), .rk_st(etwa[3:0]), .rk_d(etwd),
                        .sa_we(etwe && etws == 4'd15 && etwa[4:0] >= 5'd17 && etwa[4:0] <= 5'd25 && etwa[4:0] != 5'd21), .sa_wa(etwa[12:5]), .sa_ws(etwa[4:0] >= 5'd22 ? etwa[3:0] - 4'd1 : etwa[3:0]), .sa_wd(etwd),
                        .iv(ev), .isop(esop), .ieop(eeop), .ierr(eerr), .ilb(elb), .id(ed), .irdy(erdy),
                        .ic_esp(oc_esp && ctl_reg[20]), .ic_sa(oc_sa), .ic_p(oc_p), .ic_len(oc_len), .ic_nh(oc_nh), .ic_seq(oc_seq), .ic_spi(oc_spi), .ic_salt(oc_salt),
                        .ov(tv_), .osop(tsop), .oeop(teop), .oerr(terr), .olb(tlb), .od(td), .ordy(trdy), .n_frames(), .n_esp(c_etx[1]), .dbg());
        end else begin : noesptx
            assign tv_ = ev;
            assign tsop = esop;
            assign teop = eeop;
            assign terr = eerr;
            assign tlb = elb;
            assign td = ed;
            assign erdy = trdy;
            assign c_etx[0] = 32'd0;
        end
        // Transmit MAC: preamble, FCS, PCS blocks; sends PAUSE frames on pz_req and honours received PAUSE via hold_req.
        // quantum_cycles = 2: one pause quantum (512 bit times) is 2 cycles at 4 lanes x 64 bits per cycle.
        tx_mac txm (.clk(txclk[s][0]), .iv(tv_), .isop(tsop), .ieop(teop), .ierr(terr), .ilb(tlb), .id(td), .irdy(trdy),
                    .pause_req(pz_req[s]), .pause_quanta(pz_q[s]), .src_mac(48'h02CA7A000000 | (s + 1)),
                    .hold_req(hold_req[s]), .hold_quanta(hold_q[s]), .quantum_cycles(4'd2),
                    .gv(sv[s]), .gd(sd[s]), .gpop(sp[s]), .clr(lctl[s][17]), .n_frames(tx_f[s]), .n_pause(tx_pz[s]), .dbg(tx_dbg[s]));

        // ------------------------------------------------------------------
        // Receive lanes of side s: per-lane block sync + capture RAM, then
        // lane alignment into 4-block groups
        // ------------------------------------------------------------------
        wire [3:0]   lval, lam, llock;               // per lane: block valid, block is an alignment marker, block lock
        wire [263:0] lblk;                           // the four 66-bit blocks
        wire [7:0]   lml;                            // lane number carried by each lane's marker (2 bits per lane)
        for (i = 0; i < 4; i = i + 1) begin : lane
            pcs_rx_lane rl (.clk(rxclk[s][i]), .rxd(rxd[s][i][63:0]), .rxinv(lctl[s][28 + i]), .rxswap(lctl[s][26]), .clr(lctl[s][17]),
                            .bval(lval[i]), .blk(lblk[66*i +: 66]), .is_am(lam[i]), .am_lane(lml[2*i +: 2]), .lock(llock[i]),
                            .cnt_am(cnt_am[s][i]), .cnt_bad(cnt_bad[s][i]), .cnt_blk(cnt_blk[s][i]));
            // Lane capture (debug): on an arm toggle (lctl[12]) record 1024 blocks into the lane's capture RAM, either at
            // once or - with lctl[22] - starting at the next alignment marker; lctl[13] also records invalid blocks.
            // Entry: {52'd0, 2'b00, marker lane, is_am, valid, lock, block[65:0]}
            reg [2:0]   sync_arm = 3'd0;
            reg [1:0]   sync_trig = 2'd0, sync_capall = 2'd0;
            reg         capturing = 1'b0, waiting = 1'b0, done = 1'b0, wr = 1'b0;
            reg [9:0]   waddr = 10'd0, wa_q = 10'd0;
            reg [127:0] wdata = 128'd0;
            reg [9:0]   fdiv = 10'd0;                // rx clock / 1024, counted below in clk_u59 for the frequency readout
            always @(posedge rxclk[s][i]) begin
                sync_arm <= {sync_arm[1:0], lctl[s][12]};
                sync_trig <= {sync_trig[0], lctl[s][22]};
                sync_capall <= {sync_capall[0], lctl[s][13]};
                fdiv <= fdiv + 10'd1;
                wr <= 1'b0;
                if (sync_arm[1] ^ sync_arm[2]) begin
                    capturing <= !sync_trig[1];
                    waiting <= sync_trig[1];
                    waddr <= 10'd0;
                    done <= 1'b0;
                end else begin
                    if (waiting && lam[i]) begin
                        waiting <= 1'b0;
                        capturing <= 1'b1;
                    end
                    if ((capturing || (waiting && lam[i])) && (lval[i] || sync_capall[1])) begin
                        wr <= 1'b1;
                        wa_q <= waddr;
                        waddr <= waddr + 10'd1;
                        wdata <= {52'd0, 2'b00, lml[2*i +: 2], lam[i], lval[i], llock[i], lblk[66*i +: 66]};
                        if (&waddr) begin
                            capturing <= 1'b0;
                            done <= 1'b1;
                        end
                    end
                end
            end
            assign cap_wr[s][i] = wr;
            assign cap_addr[s][i] = wa_q;
            assign cap_data[s][i] = wdata;
            assign cap_done[s][i] = done;
            // recovered-clock frequency: count fdiv[9] edges per second (x1024 = Hz)
            reg [2:0]  sync_f = 3'd0;
            reg [21:0] fcnt = 22'd0;
            reg [31:0] fval = 32'd0;
            always @(posedge clk_u59) begin
                sync_f <= {sync_f[1:0], fdiv[9]};
                if (sec_tick) begin
                    fval <= {fcnt, 10'd0};
                    fcnt <= 22'd0;
                end else if (sync_f[1] & ~sync_f[2]) begin
                    fcnt <= fcnt + 22'd1;
                end
            end
            assign freq[s][i] = fval;
        end
        assign blk[s] = llock;
        pcs_rx_align al (.clk(rxclk[s][0]), .lclk(rxclk[s]), .lval(lval), .lblk(lblk), .lam(lam), .lamlane(lml), .llock(llock), .clr(lctl[s][17]),
                         .gvalid(gv[s]), .gdata(gd[s]), .aligned(aligned[s]), .lanemap(lanemap[s]), .n_align_loss(n_loss[s]), .n_amgroups(n_amg[s]));

        // ------------------------------------------------------------------
        // Receive path of side s (rxclk[s][0]):
        //   rx_mac -> [gcm_rx] -> fwd -> fw_fifo x / h / m
        // ------------------------------------------------------------------
        rx_mac rxm (.clk(rxclk[s][0]), .gvalid(gv[s]), .gdata(gd[s]), .clr(lctl[s][17]), .fv(fv[s]), .fd(fd[s]), .fsop(fsop[s]), .feop(feop[s]), .ferr(ferr[s]), .flb(flb[s]),
                    .n_frames(rx_f[s]), .n_crc_err(rx_crc[s]), .n_ctrl(rx_ctrl[s]), .n_short(rx_short[s]), .pz_valid(rxpz_v[s]), .pz_quanta(rxpz_q[s]));
        // A received PAUSE frame (rx clock) must stop this side's transmitter (tx clock): toggle + quanta register.
        // The quanta register is written with the toggle and read two cycles later in the other domain, so it is stable.
        reg         rxpz_tog = 1'b0;
        reg  [15:0] rxpz_hold = 16'd0;
        always @(posedge rxclk[s][0]) if (rxpz_v[s]) begin
            rxpz_tog <= ~rxpz_tog;
            rxpz_hold <= rxpz_q[s];
        end
        reg  [2:0]  sync_pz = 3'b000;
        always @(posedge txclk[s][0]) sync_pz <= {sync_pz[1:0], rxpz_tog};
        assign hold_req[s] = sync_pz[1] ^ sync_pz[2];
        assign hold_q[s]   = rxpz_hold;
        // table writes in this RX clock domain (the forwarding tables and, on side Q, the receive SA table)
        wire         twe;
        wire [3:0]   tws;
        wire [15:0]  twa;
        wire [127:0] twd;
        tbl_writer tw (.clk(rxclk[s][0]), .tw_addr(tw_addr), .tw_data({tw_d3, tw_d2, tw_d1, tw_d0}), .tw_go(tw_go[0]), .we(twe), .sel(tws), .addr(twa), .data(twd));
        // forwarding engine output: the frame words plus one descriptor per destination FIFO and its enable
        wire         cv, csop, ceop, cerr, en_x, en_h, en_m;
        wire [5:0]   clb;
        wire [255:0] cd;
        wire [198:0] desc_x, desc_h, desc_m;
        // Fabric side only: the ESP decryption engine between the receive MAC and the forwarding engine. It finds the SA
        // by SPI (table 15 word 21 = salt/SPI/valid -> sa_ws 0, words 17..20/22..25 = H^1..H^8 -> sa_ws 1..8), decrypts
        // in place, strips the ICV and tells fwd with the last word whether the frame was ESP and whether the tag was
        // good (sb_* sideband: next header, padding length, SA).
        wire         xv, xsop, xeop, xerr, sb_esp, sb_ok;
        wire [5:0]   xlb;
        wire [255:0] xd;
        wire [7:0]   sb_nh;
        wire [1:0]   sb_pad;
        wire [7:0]   sb_sa;
        if (s == 1) begin : esprx
            gcm_rx grx (.clk(rxclk[1][0]), .rk_we(twe && tws == 4'd15 && twa[4:0] < 5'd15), .rk_sa(twa[12:5]), .rk_st(twa[3:0]), .rk_d(twd),
                        .sa_we(twe && tws == 4'd15 && twa[4:0] >= 5'd17 && twa[4:0] <= 5'd25), .sa_wa(twa[12:5]), .sa_ws(twa[4:0] == 5'd21 ? 4'd0 : twa[4:0] >= 5'd22 ? twa[3:0] - 4'd1 : twa[3:0]), .sa_wd(twd),
                        .iv(fv[1] && ctl_reg[20]), .isop(fsop[1]), .ieop(feop[1]), .ierr(ferr[1]), .ilb(flb[1]), .id(fd[1]), .irdy(),
                        .ov(xv), .osop(xsop), .oeop(xeop), .oerr(xerr), .olb(xlb), .od(xd), .sb_esp(sb_esp), .sb_ok(sb_ok), .sb_nh(sb_nh), .sb_pad(sb_pad), .sb_sa(sb_sa), .ordy(1'b1),
                        .n_frames(), .n_esp(c_erx[1]), .n_bad(c_ebad[1]), .n_ovf(c_eovf[1]), .dbg());
            // with the engines disabled (ctl_reg[20] = 0) the MAC output bypasses the engine
            wire bypass = !ctl_reg[20];
            wire fv_in = bypass ? fv[1] : xv, fsop_in = bypass ? fsop[1] : xsop, feop_in = bypass ? feop[1] : xeop, ferr_in = bypass ? ferr[1] : xerr;
            wire [5:0] flb_in = bypass ? flb[1] : xlb;
            wire [255:0] fd_in = bypass ? fd[1] : xd;
        end else begin : noesprx
            wire fv_in = fv[0], fsop_in = fsop[0], feop_in = feop[0], ferr_in = ferr[0];
            wire [5:0] flb_in = flb[0];
            wire [255:0] fd_in = fd[0];
            assign sb_esp = 1'b0;
            assign sb_ok = 1'b0;
            assign sb_nh = 8'd0;
            assign sb_pad = 2'd0;
            assign sb_sa = 8'd0;
            assign c_erx[0] = 32'd0;
            assign c_ebad[0] = 32'd0;
            assign c_eovf[0] = 32'd0;
        end
        // the forwarding engine's input: the (possibly decrypted) frame stream
        wire         fv_i = (s == 1) ? esprx.fv_in : noesprx.fv_in;
        wire         fsop_i = (s == 1) ? esprx.fsop_in : noesprx.fsop_in, feop_i = (s == 1) ? esprx.feop_in : noesprx.feop_in, ferr_i = (s == 1) ? esprx.ferr_in : noesprx.ferr_in;
        wire [5:0]   flb_i = (s == 1) ? esprx.flb_in : noesprx.flb_in;
        wire [255:0] fd_i = (s == 1) ? esprx.fd_in : noesprx.fd_in;
        // Forwarding engine: lookups and the descriptors. Frames go across (x) to the other side and, on the NIC side,
        // back to the NIC (h = hairpin: punted frames to the control VF, injected frames to the workload VLANs, locally
        // routed frames, ARP/ND replies); mirror copies (m) go to the fabric transmitter from either side.
        fwd #(.SIDE_N(s == 0)) fw (.clk(rxclk[s][0]), .clr(lctl[s][17]), .fwd_en(ctl_reg[17]), .punt_en(ctl_reg[16]), .resp_en(ctl_reg[18]), .mirror_en(ctl_reg[19]), .crypto_en(ctl_reg[20]),
                 .isb_esp(sb_esp && sb_ok), .isb_nh(sb_nh), .isb_pad(sb_pad), .plim(plim[s]), .gw_mac(gw_mac), .my_ip(my_ip),
                 .ctl_vid(ctl_reg[11:0]), .ctl_pcp(ctl_reg[14:12]), .tw_we(twe), .tw_sel(tws), .tw_addr(twa), .tw_data(twd),
                 .iv(fv_i), .isop(fsop_i), .ieop(feop_i), .ierr(ferr_i), .ilb(flb_i), .id(fd_i),
                 .ov(cv), .osop(csop), .oeop(ceop), .oerr(cerr), .olb(clb), .od(cd), .en_x(en_x), .en_h(en_h), .desc_x(desc_x), .desc_h(desc_h), .en_m(en_m), .desc_m(desc_m),
                 .act_addr(act_addr[7:0]), .act_cap(act_ctl[0]), .learn_pop(act_ctl[1]), .act_q(fw_actq[s]), .learn_q(fw_learn[s]),
                 .n_punt(cl_punt[s]), .n_inject(cl_inject[s]), .n_flood(cl_flood[s]), .n_l2(fw_l2[s]), .n_l3(fw_l3[s]), .n_drop(fw_drop[s]), .n_dcp(fw_dcp[s]), .n_miss(fw_miss[s]),
                 .n_resp(fw_resp[s]), .n_rlim(fw_rlim[s]), .n_mirror(fw_mir[s]), .dbg(fw_dbg[s]));
        // Store-and-forward FIFOs (clock crossing happens here). arst clears a FIFO while its lanes are not aligned or
        // the transceiver is in reset: the write clock is the recovered clock and is not trustworthy before lock.
        // m: mirror copies -> the fabric transmitter (side Q's TX clock), 1024 words
        fw_fifo #(.DEPTH(1024)) fm (.wclk(rxclk[s][0]), .wclr(lctl[s][17]), .arst(!aligned[s] || xcvr_reset[s]), .iv(cv && en_m), .isop(csop), .ieop(ceop), .ierr(cerr), .ilb(clb), .id(cd), .idesc(desc_m),
                    .n_in(m_in[s]), .n_drop(m_drop[s]), .n_level(),
                    .rclk(txclk[1][0]), .rclr(lctl[1][17]), .ov(mv[s]), .osop(msop[s]), .oeop(meop[s]), .oerr(merr[s]), .olb(mlb[s]), .od(md[s]), .odesc(mdesc[s]), .ordy(mrdy[s]), .n_out(), .dbg());
        // h: hairpin back to the NIC (NIC side only), 8192 words
        if (s == 0) begin : hp
            fw_fifo fh (.wclk(rxclk[0][0]), .wclr(lctl[0][17]), .arst(!aligned[0] || xcvr_reset[0]), .iv(cv && en_h), .isop(csop), .ieop(ceop), .ierr(cerr), .ilb(clb), .id(cd), .idesc(desc_h),
                        .n_in(h_in), .n_drop(h_drop), .n_level(h_lvl),
                        .rclk(txclk[0][0]), .rclr(lctl[0][17]), .ov(hov), .osop(hosop), .oeop(hoeop), .oerr(hoerr), .olb(holb), .od(hod), .odesc(hodesc), .ordy(hordy), .n_out(h_out), .dbg());
        end
        // x: across to the other side's transmitter, 8192 words
        fw_fifo ff (.wclk(rxclk[s][0]), .wclr(lctl[s][17]), .arst(!aligned[s] || xcvr_reset[s]), .iv(cv && en_x), .isop(csop), .ieop(ceop), .ierr(cerr), .ilb(clb), .id(cd), .idesc(desc_x),
                    .n_in(f_in[s]), .n_drop(f_drop[s]), .n_level(f_lvl[s]),
                    .rclk(txclk[1 - s][0]), .rclr(lctl[1 - s][17]), .ov(ov[1 - s]), .osop(osop[1 - s]), .oeop(oeop[1 - s]), .oerr(oerr[1 - s]), .olb(olb[1 - s]), .od(od[1 - s]), .odesc(odesc[1 - s]),
                    .ordy(ordy[1 - s]), .n_out(f_out[s]), .dbg(ff_dbg[s]));

        // ------------------------------------------------------------------
        // PAUSE towards this side's link partner when the x FIFO it feeds
        // runs full (lctl[23] enables; off by default). XOFF (quanta 0xFFFF)
        // above 4096 words, repeated every 65536 tx cycles (~330 us) while
        // above; XON (quanta 0) once the level is back below 2048.
        // ------------------------------------------------------------------
        reg         lvl_hi = 1'b0, lvl_lo = 1'b1;                 // rxclk domain
        always @(posedge rxclk[s][0]) begin
            lvl_hi <= (f_lvl[s] > 32'd4096);
            lvl_lo <= (f_lvl[s] < 32'd2048);
        end
        reg  [1:0]  sync_hi = 2'b00, sync_lo = 2'b11;             // -> txclk domain
        reg         xoff = 1'b0, req = 1'b0;
        reg  [15:0] quanta = 16'd0;
        reg  [15:0] ptimer = 16'd0;                                // resend XOFF every 65536 tx cycles while above
        always @(posedge txclk[s][0]) begin
            sync_hi <= {sync_hi[0], lvl_hi};
            sync_lo <= {sync_lo[0], lvl_lo};
            req <= 1'b0;
            ptimer <= ptimer + 16'd1;
            if (!lctl[s][23]) begin
                xoff <= 1'b0;
            end else if (sync_hi[1] && (!xoff || ptimer == 16'd0)) begin
                req <= 1'b1;
                quanta <= 16'hFFFF;
                xoff <= 1'b1;
            end else if (xoff && sync_lo[1]) begin
                req <= 1'b1;
                quanta <= 16'd0;
                xoff <= 1'b0;
            end
        end
        assign pz_req[s] = req;
        assign pz_q[s] = quanta;
    end endgenerate

    // LEDs: heartbeat, alignment per side, block lock per side, lock-to-data per side, PLL lock per side
    assign leds = {hb[26], aligned[1], aligned[0], &blk[1], &blk[0], &ltd[1], &ltd[0], pll_locked[1], pll_locked[0]};

    // ------------------------------------------------------------------
    // Platform Designer system: PCIe endpoint, PIO registers, capture
    // RAMs, I2C masters, temperature sensor, transceiver PLLs, reset
    // controllers and the two 4-lane PHYs
    // ------------------------------------------------------------------
    bitw_sys u_sys (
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
        // global registers
        .leds_export (leds_pio), .magic_export (32'hCA7A0001), .uptime_export (uptime), .scratch_export (scratch_unused), .status_export (status),
        .temp_export (temp_word),
        .gwmaclo_export (gwmac_lo), .gwmachi_export (gwmac_hi), .ctl_export (ctl_reg),
        .hin_export (h_in), .hdrop_export (h_drop), .hlvl_export (h_lvl), .hout_export (h_out),
        .myip_export (my_ip), .plimn_export (plim[0]), .plimq_export (plim[1]), .twaddr_export (tw_addr), .twd0_export (tw_d0), .twd1_export (tw_d1), .twd2_export (tw_d2), .twd3_export (tw_d3), .twgo_export (tw_go),
        .actaddr_export (act_addr), .actctl_export (act_ctl), .actq_export (act_q), .learnhi_export (learn_q[63:32]), .learnlo_export (learn_q[31:0]),
        // I2C masters and temperature sensor
        .i2c1_sda_in (sda_ch1), .i2c1_scl_in (scl_ch1), .i2c1_sda_oe (sda1_oe), .i2c1_scl_oe (scl1_oe),
        .i2c_sda_in (sda_ch2), .i2c_scl_in (scl_ch2), .i2c_sda_oe (sda2_oe), .i2c_scl_oe (scl2_oe),
        .tsd_ctl_corectl (1'b1), .tsd_rst_reset (1'b0), .tsd_eoc_eoc (tsd_eoc), .tsd_temp_tempout (tsd_tempout),
        // side N registers (link control/status, lane counters, MAC/FIFO/fwd/editor counters)
        .nlctl_export (lctl[0]), .nlstat_export (lstat[0]),
        .nfreq0_export (freq[0][0]), .nfreq1_export (freq[0][1]), .nfreq2_export (freq[0][2]), .nfreq3_export (freq[0][3]),
        .nam0_export (cnt_am[0][0]), .nam1_export (cnt_am[0][1]), .nam2_export (cnt_am[0][2]), .nam3_export (cnt_am[0][3]),
        .nbad0_export (cnt_bad[0][0]), .nbad1_export (cnt_bad[0][1]), .nbad2_export (cnt_bad[0][2]), .nbad3_export (cnt_bad[0][3]),
        .nblk0_export (cnt_blk[0][0]), .nblk1_export (cnt_blk[0][1]), .nblk2_export (cnt_blk[0][2]), .nblk3_export (cnt_blk[0][3]),
        .nalign_export ({lanemap[0], n_loss[0][23:0]}), .namg_export (n_amg[0]),
        .nrxf_export (rx_f[0]), .nrxcrc_export (rx_crc[0]), .nrxctrl_export (rx_ctrl[0]), .nrxshort_export (rx_short[0]),
        .nfin_export (f_in[0]), .nfdrop_export (f_drop[0]), .nflvl_export (f_lvl[0]), .nfout_export (f_out[0]), .ntxf_export (tx_f[0]), .ntxpz_export (tx_pz[0]), .ntxg_export (n_txg[0]),
        .nfl2_export (fw_l2[0]), .nfdrp_export (fw_drop[0]), .nfl3_export (fw_l3[0]), .nfdcp_export (fw_dcp[0]), .nfmiss_export (fw_miss[0]),
        .ntxdbg_export (tx_dbg[0]), .nffdbg_export (ff_dbg[0]), .npunt_export (cl_punt[0]), .ninject_export (cl_inject[0]), .nflood_export (cl_flood[0]),
        .nef_export (ed_f[0]), .nedrop_export (ed_drop[0]), .neenc_export (ed_enc[0]), .nedec_export (ed_dec[0]), .nfdbg_export (fw_dbg[0]),
        .nrcop_export (rp_cop[0]), .nrdrop_export (rp_drop[0]), .nresp_export (fw_resp[0]), .nrlim_export (fw_rlim[0]), .nmir_export (fw_mir[0]),
        .nmin_export (m_in[0]), .nmdrop_export (m_drop[0]), .netx_export (c_etx[0]), .nerx_export (c_erx[0]), .nebad_export (c_ebad[0]), .neovf_export (c_eovf[0]),
        // side Q registers (same layout)
        .qlctl_export (lctl[1]), .qlstat_export (lstat[1]),
        .qfreq0_export (freq[1][0]), .qfreq1_export (freq[1][1]), .qfreq2_export (freq[1][2]), .qfreq3_export (freq[1][3]),
        .qam0_export (cnt_am[1][0]), .qam1_export (cnt_am[1][1]), .qam2_export (cnt_am[1][2]), .qam3_export (cnt_am[1][3]),
        .qbad0_export (cnt_bad[1][0]), .qbad1_export (cnt_bad[1][1]), .qbad2_export (cnt_bad[1][2]), .qbad3_export (cnt_bad[1][3]),
        .qblk0_export (cnt_blk[1][0]), .qblk1_export (cnt_blk[1][1]), .qblk2_export (cnt_blk[1][2]), .qblk3_export (cnt_blk[1][3]),
        .qalign_export ({lanemap[1], n_loss[1][23:0]}), .qamg_export (n_amg[1]),
        .qrxf_export (rx_f[1]), .qrxcrc_export (rx_crc[1]), .qrxctrl_export (rx_ctrl[1]), .qrxshort_export (rx_short[1]),
        .qfin_export (f_in[1]), .qfdrop_export (f_drop[1]), .qflvl_export (f_lvl[1]), .qfout_export (f_out[1]), .qtxf_export (tx_f[1]), .qtxpz_export (tx_pz[1]), .qtxg_export (n_txg[1]),
        .qfl2_export (fw_l2[1]), .qfdrp_export (fw_drop[1]), .qfl3_export (fw_l3[1]), .qfdcp_export (fw_dcp[1]), .qfmiss_export (fw_miss[1]),
        .qtxdbg_export (tx_dbg[1]), .qffdbg_export (ff_dbg[1]), .qpunt_export (cl_punt[1]), .qinject_export (cl_inject[1]), .qflood_export (cl_flood[1]),
        .qef_export (ed_f[1]), .qedrop_export (ed_drop[1]), .qeenc_export (ed_enc[1]), .qedec_export (ed_dec[1]), .qfdbg_export (fw_dbg[1]),
        .qrcop_export (rp_cop[1]), .qrdrop_export (rp_drop[1]), .qresp_export (fw_resp[1]), .qrlim_export (fw_rlim[1]), .qmir_export (fw_mir[1]),
        .qmin_export (m_in[1]), .qmdrop_export (m_drop[1]), .qetx_export (c_etx[1]), .qerx_export (c_erx[1]), .qebad_export (c_ebad[1]), .qeovf_export (c_eovf[1]),
        // capture RAMs (one 1024 x 128 dual-port RAM per lane, written in the lane's clock)
        .capn0_clk2_clk (rxclk[0][0]), .capn0_reset2_reset (1'b0), .capn0_reset2_reset_req (1'b0), .capn0_s2_address (cap_addr[0][0]), .capn0_s2_chipselect (cap_wr[0][0]), .capn0_s2_clken (1'b1), .capn0_s2_write (cap_wr[0][0]), .capn0_s2_writedata (cap_data[0][0]), .capn0_s2_byteenable (16'hFFFF), .capn0_s2_readdata (),
        .capn1_clk2_clk (rxclk[0][1]), .capn1_reset2_reset (1'b0), .capn1_reset2_reset_req (1'b0), .capn1_s2_address (cap_addr[0][1]), .capn1_s2_chipselect (cap_wr[0][1]), .capn1_s2_clken (1'b1), .capn1_s2_write (cap_wr[0][1]), .capn1_s2_writedata (cap_data[0][1]), .capn1_s2_byteenable (16'hFFFF), .capn1_s2_readdata (),
        .capn2_clk2_clk (rxclk[0][2]), .capn2_reset2_reset (1'b0), .capn2_reset2_reset_req (1'b0), .capn2_s2_address (cap_addr[0][2]), .capn2_s2_chipselect (cap_wr[0][2]), .capn2_s2_clken (1'b1), .capn2_s2_write (cap_wr[0][2]), .capn2_s2_writedata (cap_data[0][2]), .capn2_s2_byteenable (16'hFFFF), .capn2_s2_readdata (),
        .capn3_clk2_clk (rxclk[0][3]), .capn3_reset2_reset (1'b0), .capn3_reset2_reset_req (1'b0), .capn3_s2_address (cap_addr[0][3]), .capn3_s2_chipselect (cap_wr[0][3]), .capn3_s2_clken (1'b1), .capn3_s2_write (cap_wr[0][3]), .capn3_s2_writedata (cap_data[0][3]), .capn3_s2_byteenable (16'hFFFF), .capn3_s2_readdata (),
        .capq0_clk2_clk (rxclk[1][0]), .capq0_reset2_reset (1'b0), .capq0_reset2_reset_req (1'b0), .capq0_s2_address (cap_addr[1][0]), .capq0_s2_chipselect (cap_wr[1][0]), .capq0_s2_clken (1'b1), .capq0_s2_write (cap_wr[1][0]), .capq0_s2_writedata (cap_data[1][0]), .capq0_s2_byteenable (16'hFFFF), .capq0_s2_readdata (),
        .capq1_clk2_clk (rxclk[1][1]), .capq1_reset2_reset (1'b0), .capq1_reset2_reset_req (1'b0), .capq1_s2_address (cap_addr[1][1]), .capq1_s2_chipselect (cap_wr[1][1]), .capq1_s2_clken (1'b1), .capq1_s2_write (cap_wr[1][1]), .capq1_s2_writedata (cap_data[1][1]), .capq1_s2_byteenable (16'hFFFF), .capq1_s2_readdata (),
        .capq2_clk2_clk (rxclk[1][2]), .capq2_reset2_reset (1'b0), .capq2_reset2_reset_req (1'b0), .capq2_s2_address (cap_addr[1][2]), .capq2_s2_chipselect (cap_wr[1][2]), .capq2_s2_clken (1'b1), .capq2_s2_write (cap_wr[1][2]), .capq2_s2_writedata (cap_data[1][2]), .capq2_s2_byteenable (16'hFFFF), .capq2_s2_readdata (),
        .capq3_clk2_clk (rxclk[1][3]), .capq3_reset2_reset (1'b0), .capq3_reset2_reset_req (1'b0), .capq3_s2_address (cap_addr[1][3]), .capq3_s2_chipselect (cap_wr[1][3]), .capq3_s2_clken (1'b1), .capq3_s2_write (cap_wr[1][3]), .capq3_s2_writedata (cap_data[1][3]), .capq3_s2_byteenable (16'hFFFF), .capq3_s2_readdata (),
        // transceiver PLLs (one ATX PLL per side) and reset controllers
        .plln_pll_refclk0_clk (clk_y6), .plln_pll_powerdown_pll_powerdown (pll_powerdown[0]), .plln_pll_locked_pll_locked (pll_locked[0]), .plln_pll_cal_busy_pll_cal_busy (pll_cal_busy[0]),
        .pllq_pll_refclk0_clk (clk_y5), .pllq_pll_powerdown_pll_powerdown (pll_powerdown[1]), .pllq_pll_locked_pll_locked (pll_locked[1]), .pllq_pll_cal_busy_pll_cal_busy (pll_cal_busy[1]),
        .rstn_clock_clk (clk_u59), .rstn_reset_reset (xcvr_reset[0]), .rstn_pll_select_pll_select (4'd0),
        .rstn_pll_powerdown_pll_powerdown (pll_powerdown[0]), .rstn_pll_locked_pll_locked (pll_locked[0]), .rstn_pll_cal_busy_pll_cal_busy (pll_cal_busy[0]),
        .rstn_rx_analogreset_rx_analogreset (arst[0]), .rstn_rx_digitalreset_rx_digitalreset (drst[0]), .rstn_rx_cal_busy_rx_cal_busy (rx_calbusy[0]),
        .rstn_rx_is_lockedtodata_rx_is_lockedtodata (ltd[0]), .rstn_rx_ready_rx_ready (rxrdy[0]),
        .rstn_tx_analogreset_tx_analogreset (tarst[0]), .rstn_tx_digitalreset_tx_digitalreset (tdrst[0]), .rstn_tx_cal_busy_tx_cal_busy (tx_calbusy[0]), .rstn_tx_ready_tx_ready (txrdy[0]),
        .rstq_clock_clk (clk_u59), .rstq_reset_reset (xcvr_reset[1]), .rstq_pll_select_pll_select (4'd0),
        .rstq_pll_powerdown_pll_powerdown (pll_powerdown[1]), .rstq_pll_locked_pll_locked (pll_locked[1]), .rstq_pll_cal_busy_pll_cal_busy (pll_cal_busy[1]),
        .rstq_rx_analogreset_rx_analogreset (arst[1]), .rstq_rx_digitalreset_rx_digitalreset (drst[1]), .rstq_rx_cal_busy_rx_cal_busy (rx_calbusy[1]),
        .rstq_rx_is_lockedtodata_rx_is_lockedtodata (ltd[1]), .rstq_rx_ready_rx_ready (rxrdy[1]),
        .rstq_tx_analogreset_tx_analogreset (tarst[1]), .rstq_tx_digitalreset_tx_digitalreset (tdrst[1]), .rstq_tx_cal_busy_tx_cal_busy (tx_calbusy[1]), .rstq_tx_ready_tx_ready (txrdy[1]),
        // The two 4-lane native PHYs (N = NIC lanes, Q = QSFP lanes) have identical port lists: PHYPORTS(prefix, side,
        // rx pins, tx pins) expands them. Per lane: serial data, recovered/transmit clocks (the TX core clock of every
        // lane is lane 0's), resets and calibration status from the reset controller, lock indications, 64-bit
        // parallel data in the upper half of the 128-bit port, lock-to-ref/data and serial loopback from lctl.
        .phyn_rx_cdr_refclk0_clk (clk_y6),
        `define PHYPORTS(P, S, RXS, TXS) \
        .P``_rx_serial_data_ch0_rx_serial_data (RXS[0]), .P``_rx_serial_data_ch1_rx_serial_data (RXS[1]), .P``_rx_serial_data_ch2_rx_serial_data (RXS[2]), .P``_rx_serial_data_ch3_rx_serial_data (RXS[3]), \
        .P``_tx_serial_data_ch0_tx_serial_data (TXS[0]), .P``_tx_serial_data_ch1_tx_serial_data (TXS[1]), .P``_tx_serial_data_ch2_tx_serial_data (TXS[2]), .P``_tx_serial_data_ch3_tx_serial_data (TXS[3]), \
        .P``_rx_clkout_ch0_clk (rxclk[S][0]), .P``_rx_clkout_ch1_clk (rxclk[S][1]), .P``_rx_clkout_ch2_clk (rxclk[S][2]), .P``_rx_clkout_ch3_clk (rxclk[S][3]), \
        .P``_rx_coreclkin_ch0_clk (rxclk[S][0]), .P``_rx_coreclkin_ch1_clk (rxclk[S][1]), .P``_rx_coreclkin_ch2_clk (rxclk[S][2]), .P``_rx_coreclkin_ch3_clk (rxclk[S][3]), \
        .P``_tx_clkout_ch0_clk (txclk[S][0]), .P``_tx_clkout_ch1_clk (txclk[S][1]), .P``_tx_clkout_ch2_clk (txclk[S][2]), .P``_tx_clkout_ch3_clk (txclk[S][3]), \
        .P``_tx_coreclkin_ch0_clk (txclk[S][0]), .P``_tx_coreclkin_ch1_clk (txclk[S][0]), .P``_tx_coreclkin_ch2_clk (txclk[S][0]), .P``_tx_coreclkin_ch3_clk (txclk[S][0]), \
        .P``_rx_analogreset_ch0_rx_analogreset (arst[S][0]), .P``_rx_analogreset_ch1_rx_analogreset (arst[S][1]), .P``_rx_analogreset_ch2_rx_analogreset (arst[S][2]), .P``_rx_analogreset_ch3_rx_analogreset (arst[S][3]), \
        .P``_rx_digitalreset_ch0_rx_digitalreset (drst[S][0]), .P``_rx_digitalreset_ch1_rx_digitalreset (drst[S][1]), .P``_rx_digitalreset_ch2_rx_digitalreset (drst[S][2]), .P``_rx_digitalreset_ch3_rx_digitalreset (drst[S][3]), \
        .P``_tx_analogreset_ch0_tx_analogreset (tarst[S][0]), .P``_tx_analogreset_ch1_tx_analogreset (tarst[S][1]), .P``_tx_analogreset_ch2_tx_analogreset (tarst[S][2]), .P``_tx_analogreset_ch3_tx_analogreset (tarst[S][3]), \
        .P``_tx_digitalreset_ch0_tx_digitalreset (tdrst[S][0]), .P``_tx_digitalreset_ch1_tx_digitalreset (tdrst[S][1]), .P``_tx_digitalreset_ch2_tx_digitalreset (tdrst[S][2]), .P``_tx_digitalreset_ch3_tx_digitalreset (tdrst[S][3]), \
        .P``_rx_cal_busy_ch0_rx_cal_busy (rx_calbusy[S][0]), .P``_rx_cal_busy_ch1_rx_cal_busy (rx_calbusy[S][1]), .P``_rx_cal_busy_ch2_rx_cal_busy (rx_calbusy[S][2]), .P``_rx_cal_busy_ch3_rx_cal_busy (rx_calbusy[S][3]), \
        .P``_tx_cal_busy_ch0_tx_cal_busy (tx_calbusy[S][0]), .P``_tx_cal_busy_ch1_tx_cal_busy (tx_calbusy[S][1]), .P``_tx_cal_busy_ch2_tx_cal_busy (tx_calbusy[S][2]), .P``_tx_cal_busy_ch3_tx_cal_busy (tx_calbusy[S][3]), \
        .P``_rx_is_lockedtodata_ch0_rx_is_lockedtodata (ltd[S][0]), .P``_rx_is_lockedtodata_ch1_rx_is_lockedtodata (ltd[S][1]), .P``_rx_is_lockedtodata_ch2_rx_is_lockedtodata (ltd[S][2]), .P``_rx_is_lockedtodata_ch3_rx_is_lockedtodata (ltd[S][3]), \
        .P``_rx_is_lockedtoref_ch0_rx_is_lockedtoref (ltr[S][0]), .P``_rx_is_lockedtoref_ch1_rx_is_lockedtoref (ltr[S][1]), .P``_rx_is_lockedtoref_ch2_rx_is_lockedtoref (ltr[S][2]), .P``_rx_is_lockedtoref_ch3_rx_is_lockedtoref (ltr[S][3]), \
        .P``_rx_enh_data_valid_ch0_rx_enh_data_valid (dvalid[S][0]), .P``_rx_enh_data_valid_ch1_rx_enh_data_valid (dvalid[S][1]), .P``_rx_enh_data_valid_ch2_rx_enh_data_valid (dvalid[S][2]), .P``_rx_enh_data_valid_ch3_rx_enh_data_valid (dvalid[S][3]), \
        .P``_rx_parallel_data_ch0_rx_parallel_data (rxd[S][0]), .P``_rx_parallel_data_ch1_rx_parallel_data (rxd[S][1]), .P``_rx_parallel_data_ch2_rx_parallel_data (rxd[S][2]), .P``_rx_parallel_data_ch3_rx_parallel_data (rxd[S][3]), \
        .P``_rx_control_ch0_rx_control (rxc[S][0]), .P``_rx_control_ch1_rx_control (rxc[S][1]), .P``_rx_control_ch2_rx_control (rxc[S][2]), .P``_rx_control_ch3_rx_control (rxc[S][3]), \
        .P``_tx_parallel_data_ch0_tx_parallel_data ({64'd0, txd[S][0]}), .P``_tx_parallel_data_ch1_tx_parallel_data ({64'd0, txd[S][1]}), .P``_tx_parallel_data_ch2_tx_parallel_data ({64'd0, txd[S][2]}), .P``_tx_parallel_data_ch3_tx_parallel_data ({64'd0, txd[S][3]}), \
        .P``_tx_control_ch0_tx_control (18'd0), .P``_tx_control_ch1_tx_control (18'd0), .P``_tx_control_ch2_tx_control (18'd0), .P``_tx_control_ch3_tx_control (18'd0), \
        .P``_tx_enh_data_valid_ch0_tx_enh_data_valid (1'b1), .P``_tx_enh_data_valid_ch1_tx_enh_data_valid (1'b1), .P``_tx_enh_data_valid_ch2_tx_enh_data_valid (1'b1), .P``_tx_enh_data_valid_ch3_tx_enh_data_valid (1'b1), \
        .P``_rx_set_locktodata_ch0_rx_set_locktodata (lctl[S][8]), .P``_rx_set_locktodata_ch1_rx_set_locktodata (lctl[S][9]), .P``_rx_set_locktodata_ch2_rx_set_locktodata (lctl[S][10]), .P``_rx_set_locktodata_ch3_rx_set_locktodata (lctl[S][11]), \
        .P``_rx_set_locktoref_ch0_rx_set_locktoref (lctl[S][4]), .P``_rx_set_locktoref_ch1_rx_set_locktoref (lctl[S][5]), .P``_rx_set_locktoref_ch2_rx_set_locktoref (lctl[S][6]), .P``_rx_set_locktoref_ch3_rx_set_locktoref (lctl[S][7]), \
        .P``_rx_seriallpbken_ch0_rx_seriallpbken (lctl[S][18]), .P``_rx_seriallpbken_ch1_rx_seriallpbken (lctl[S][19]), .P``_rx_seriallpbken_ch2_rx_seriallpbken (lctl[S][20]), .P``_rx_seriallpbken_ch3_rx_seriallpbken (lctl[S][21])
        `PHYPORTS(phyn, 0, mell_rx, mell_tx),
        .phyq_rx_cdr_refclk0_clk (clk_y5),
        `PHYPORTS(phyq, 1, qsfp_rx, qsfp_tx)
    );
endmodule
