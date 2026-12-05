// Soft 40GBASE-R PCS building blocks (4 lanes, 64b/66b, Clause 82 alignment markers), used on both links of the
// Catapult card: QSFP lanes at 10.3125 Gb/s and ConnectX-4 Lx lanes at 12.890625 Gb/s (Mellanox "50GBASE-KR4").
// Conventions: a block is {h[1:0], pl[63:0]} with h = {first, second} sync-header bit (2'b10 control, 2'b01 data),
// pl bit 0 transmitted first. A "group" is four blocks, logical lane 0 in bits [65:0] .. lane 3 in [263:198];
// the 256 payload bits of a group are scrambled/descrambled as one stream (lane 0 first, bit 0 first).

// ---------------------------------------------------------------------------------------------------------------
// TX: group source -> scrambler -> alignment markers -> per-lane 66:64 gearbox -> 64-bit words for the PHY
module pcs_tx (
    input  wire         clk,            // tx_clkout of channel 0 (all four channels run from the same PLL)
    input  wire         no_am,          // debug: suppress alignment markers
    input  wire [3:0]   txinv,          // per-lane polarity inversion
    input  wire         src_valid,      // a group is available
    input  wire [263:0] src_data,
    output wire         src_pop,        // the group in src_data is consumed this cycle
    output wire [63:0]  txd0, txd1, txd2, txd3,
    output wire [31:0]  n_groups        // groups taken from the source
);
    // Three pipeline stages so that FIFO read, scrambler chain and gearbox barrel shift are separate paths:
    //   A: pacing (gearbox fill counter), marker schedule, source select/pop
    //   B: scrambler over the 256 payload bits (state advances per group, holds for a marker group)
    //   C: marker payload with the running BIP, per-lane 66:64 gearbox
    reg  [7:0]  gcnt = 8'd0;                       // bits buffered in the gearboxes (all lanes in step)
    wire        need = (gcnt < 8'd64);
    reg  [13:0] amcnt = 14'd0;
    wire        am_now = (amcnt == 14'd0) && !no_am;
    wire        take = need && !am_now && src_valid;
    assign src_pop = take;
    wire [263:0] idle = {4{2'b10, 64'h0000_0000_0000_001E}};
    reg          vA = 1'b0, amA = 1'b0;
    reg  [7:0]   gcntA = 8'd0;
    reg  [263:0] grpA = {4{2'b10, 64'h0000_0000_0000_001E}};
    reg  [31:0]  ngrp = 32'd0;
    always @(posedge clk) begin
        vA <= need; amA <= am_now; gcntA <= gcnt;
        grpA <= take ? src_data : idle;
        if (need) begin
            amcnt <= amcnt + 14'd1;
            if (take) ngrp <= ngrp + 32'd1;
        end
        gcnt <= need ? gcnt + 8'd2 : gcnt - 8'd64;
    end
    assign n_groups = ngrp;
    // stage B: scrambler x^58 + x^39 + 1 over the four payloads
    reg  [57:0]  scr = 58'h3FF_FFFF_FFFF_FFFF;
    wire [255:0] plain = {grpA[198 +: 64], grpA[132 +: 64], grpA[66 +: 64], grpA[0 +: 64]};
    reg  [255:0] sdata;
    reg  [57:0]  st;
    reg          y;
    integer      n;
    always_comb begin
        st = scr;
        for (n = 0; n < 256; n = n + 1) begin
            y = plain[n] ^ st[38] ^ st[57];
            sdata[n] = y;
            st = {st[56:0], y};
        end
    end
    reg          vB = 1'b0, amB = 1'b0;
    reg  [7:0]   gcntB = 8'd0;
    reg  [65:0]  blkB [0:3];
    integer      q;
    initial for (q = 0; q < 4; q = q + 1) blkB[q] = 66'd0;
    always @(posedge clk) begin
        vB <= vA; amB <= amA; gcntB <= gcntA;
        if (vA && !amA) scr <= st;
        for (q = 0; q < 4; q = q + 1)
            blkB[q] <= {sdata[64*q +: 64], grpA[66*q + 64], grpA[66*q + 65]};   // {payload, first header bit = h[1], second = h[0]}
    end
    function [23:0] marker; input [1:0] l;
        case (l) 2'd0: marker = 24'h47_76_90; 2'd1: marker = 24'hE6_C4_F0; 2'd2: marker = 24'h9B_65_C5; default: marker = 24'h3D_79_A2; endcase
    endfunction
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
    // stage C: markers + gearboxes
    wire [63:0] txd [0:3];
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : l
        reg  [7:0]   bip = 8'd0;
        wire [65:0]  blk_ser = amB ? {~bip, ~marker(i), bip, marker(i), 1'b0, 1'b1} : blkB[i];
        reg  [191:0] gb = 192'd0;
        always @(posedge clk) begin
            if (vB) begin
                gb  <= ({126'd0, blk_ser} << gcntB) | (gb >> 64);
                bip <= amB ? bip66(blk_ser) : (bip ^ bip66(blk_ser));
            end else
                gb  <= gb >> 64;
        end
        assign txd[i] = gb[63:0] ^ {64{txinv[i]}};
    end endgenerate
    assign txd0 = txd[0]; assign txd1 = txd[1]; assign txd2 = txd[2]; assign txd3 = txd[3];
endmodule

// ---------------------------------------------------------------------------------------------------------------
// RX lane: 64-bit PHY words -> soft 64:66 gearbox -> block lock -> blocks with marker detection (lane's own clock)
module pcs_rx_lane (
    input  wire        clk,
    input  wire [63:0] rxd,
    input  wire        rxinv,
    input  wire        rxswap,          // debug: swap header bits
    input  wire        clr,             // counter clear (toggle, synchronised inside)
    output reg         bval = 1'b0,     // a block is output this cycle
    output wire [65:0] blk,             // {h, pl}
    output wire        is_am,
    output wire [1:0]  am_lane,
    output reg         lock = 1'b0,
    output wire [31:0] cnt_am, cnt_bad, cnt_blk
);
    function [23:0] marker; input [1:0] l;
        case (l) 2'd0: marker = 24'h47_76_90; 2'd1: marker = 24'hE6_C4_F0; 2'd2: marker = 24'h9B_65_C5; default: marker = 24'h3D_79_A2; endcase
    endfunction
    reg [2:0]   sync_clr = 3'd0;
    reg [1:0]   sync_swap = 2'd0;
    reg [191:0] acc = 192'd0;
    reg [7:0]   acnt = 8'd0;
    reg [63:0]  w_q = 64'd0;
    reg [65:0]  blk_ser = 66'd0;
    reg         slip = 1'b0;
    reg [6:0]   good = 7'd0;
    reg [5:0]   win = 6'd0;
    reg [4:0]   badw = 5'd0;
    reg [27:0]  n_am = 28'd0;
    reg [31:0]  n_bad = 32'd0, n_blk = 32'd0;
    reg [3:0]   am_id = 4'hF;
    wire        have = (acnt >= (slip ? 8'd67 : 8'd66));
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr}; sync_swap <= {sync_swap[0], rxswap};
        w_q <= rxd ^ {64{rxinv}};
        bval <= have;
        if (have) begin
            blk_ser <= slip ? acc[66:1] : acc[65:0];
            acc  <= (acc >> (slip ? 67 : 66)) | ({128'd0, w_q} << (acnt - (slip ? 8'd67 : 8'd66)));
            acnt <= acnt - (slip ? 8'd67 : 8'd66) + 8'd64;
        end else begin
            acc  <= acc | ({128'd0, w_q} << acnt);
            acnt <= acnt + 8'd64;
        end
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
    wire [1:0]  h  = sync_swap[1] ? {blk_ser[1], blk_ser[0]} : {blk_ser[0], blk_ser[1]};
    wire [63:0] pl = blk_ser[65:2];
    assign blk = {h, pl};
    wire [23:0] m = pl[23:0];
    wire        mcomp = (pl[55:32] == ~pl[23:0]);
    assign is_am = bval && (h == 2'b10) && mcomp && (m == marker(0) || m == marker(1) || m == marker(2) || m == marker(3));
    assign am_lane = (m == marker(0)) ? 2'd0 : (m == marker(1)) ? 2'd1 : (m == marker(2)) ? 2'd2 : 2'd3;
    always @(posedge clk) begin
        if (sync_clr[1] ^ sync_clr[2]) begin n_am <= 0; n_bad <= 0; n_blk <= 0; am_id <= 4'hF; end
        else if (bval) begin
            n_blk <= n_blk + 32'd1;
            if (!(blk_ser[0] ^ blk_ser[1])) n_bad <= n_bad + 32'd1;
            if (is_am) begin n_am <= n_am + 28'd1; am_id <= {2'b00, am_lane}; end
        end
    end
    assign cnt_am = {am_id, n_am}; assign cnt_bad = n_bad; assign cnt_blk = n_blk;
endmodule

// ---------------------------------------------------------------------------------------------------------------
// RX align: four lanes (own clocks) -> deskew FIFOs -> lane reorder -> marker removal -> descrambler -> groups (clk)
module pcs_rx_align (
    input  wire         clk,            // output clock (lane 0's recovered clock)
    input  wire [3:0]   lclk,           // lane clocks
    input  wire [3:0]   lval,
    input  wire [263:0] lblk,           // 4 x 66
    input  wire [3:0]   lam,
    input  wire [7:0]   lamlane,        // 4 x 2
    input  wire [3:0]   llock,
    input  wire         clr,
    output reg          gvalid = 1'b0,
    output reg  [263:0] gdata = 264'd0, // descrambled group, logical lane order
    output reg          aligned = 1'b0,
    output reg  [7:0]   lanemap = 8'd0, // logical lane of physical lane n in bits [2n+1:2n]
    output wire [31:0]  n_align_loss, n_amgroups
);
    wire [3:0]   empty, full;
    wire [68:0]  q [0:3];
    reg  [3:0]   rd;
    wire         locked = &llock;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : f
        dcfifo #(.lpm_width(69), .lpm_numwords(64), .lpm_widthu(6), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
                 .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
        fifo (.data({lam[i], lamlane[2*i +: 2], lblk[66*i +: 66]}), .wrreq(lval[i] && llock[i]), .wrclk(lclk[i]),
              .rdreq(rd[i]), .rdclk(clk), .q(q[i]), .rdempty(empty[i]), .wrfull(full[i]), .aclr(1'b0), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());
    end endgenerate
    wire [3:0] head_am = {q[3][68], q[2][68], q[1][68], q[0][68]};
    wire       all = ~|empty;
    reg [31:0] loss = 32'd0, amg = 32'd0;
    reg [2:0]  sync_clr = 3'd0;
    // logical-order group (before descrambling) from the heads
    reg [263:0] ordered;
    reg [65:0]  hb [0:3];
    integer k, j;
    always_comb begin
        for (k = 0; k < 4; k = k + 1) hb[k] = q[k][65:0];
        ordered = 264'd0;
        for (k = 0; k < 4; k = k + 1)                   // physical lane k carries logical lane lanemap[k]
            for (j = 0; j < 4; j = j + 1)
                if (lanemap[2*k +: 2] == j[1:0]) ordered[66*j +: 66] = hb[k];
    end
    // self-synchronising descrambler over the 256 payload bits (state = last 58 scrambled bits)
    reg  [57:0]  dst = 58'd0;
    wire [255:0] sin = {ordered[198 +: 64], ordered[132 +: 64], ordered[66 +: 64], ordered[0 +: 64]};
    reg  [255:0] sout;
    reg  [57:0]  s;
    integer      n;
    always_comb begin
        s = dst;
        for (n = 0; n < 256; n = n + 1) begin
            sout[n] = sin[n] ^ s[38] ^ s[57];
            s = {s[56:0], sin[n]};
        end
    end
    reg  warm = 1'b0;                              // first group after alignment only primes the descrambler
    always_comb begin
        rd = 4'b0000;
        if (!locked) rd = ~empty;                       // drain while unlocked
        else if (!aligned) begin
            if (all && (&head_am)) rd = 4'b1111;        // marker group found on all lanes: consume, align
            else rd = ~empty & ~head_am;                // pop non-marker heads until markers line up
        end else if (all) rd = 4'b1111;
    end
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        gvalid <= 1'b0;
        if (!locked) aligned <= 1'b0;
        else if (!aligned) begin
            if (all && (&head_am)) begin
                aligned <= 1'b1; warm <= 1'b0;
                lanemap <= {q[3][67:66], q[2][67:66], q[1][67:66], q[0][67:66]};
            end
        end else if (all) begin
            if (&head_am) begin
                amg <= amg + 32'd1;
                if ({q[3][67:66], q[2][67:66], q[1][67:66], q[0][67:66]} != lanemap) begin aligned <= 1'b0; loss <= loss + 32'd1; end
            end else if (|head_am) begin
                aligned <= 1'b0; loss <= loss + 32'd1;   // markers out of step
            end else begin
                warm   <= 1'b1;
                gvalid <= warm;
                gdata  <= {ordered[262 +: 2], sout[192 +: 64], ordered[196 +: 2], sout[128 +: 64],
                           ordered[130 +: 2], sout[64 +: 64],  ordered[64 +: 2],  sout[0 +: 64]};
                dst    <= s;
            end
        end
        if (sync_clr[1] ^ sync_clr[2]) begin loss <= 32'd0; amg <= 32'd0; end
    end
    assign n_align_loss = loss; assign n_amgroups = amg;
endmodule

// ---------------------------------------------------------------------------------------------------------------
// Relay: keep only groups that carry frame blocks (S0 .. T), store-and-forward through a dual-clock FIFO (8192 groups =
// 256 KB: a 50G NIC burst into the 40G link fills 64 KB in ~45 us), feed a pcs_tx on the other link. Frames are counted with a token FIFO so a frame is only started once it is complete.
module relay (
    input  wire         wclk,
    input  wire         gvalid,
    input  wire [263:0] gdata,
    input  wire         wclr,
    output wire [31:0]  n_in_frames, n_drops, n_level,
    input  wire         rclk,
    input  wire         rclr,
    output wire         src_valid,
    output wire [263:0] src_data,
    input  wire         src_pop,
    output wire [31:0]  n_out_frames
);
    // ---- write side: frame tracking over the 4 blocks of a group ----
    function is_s; input [65:0] b; is_s = (b[65:64] == 2'b10) && (b[7:0] == 8'h78); endfunction
    function is_t; input [65:0] b; reg [7:0] t;
        begin t = b[7:0]; is_t = (b[65:64] == 2'b10) && (t == 8'h87 || t == 8'h99 || t == 8'hAA || t == 8'hB4 || t == 8'hCC || t == 8'hD2 || t == 8'hE1 || t == 8'hFF); end
    endfunction
    reg         inf = 1'b0;                 // inside a frame at the group boundary
    reg         drop = 1'b0;                // the frame in progress is being discarded
    reg [31:0]  nin = 32'd0, ndrop = 32'd0;
    reg [2:0]   sync_wclr = 3'd0;
    wire        wfull, tfull;
    wire [12:0] wused;
    wire        room = (wused < 13'd7800);  // space for a complete maximum-size frame (~10 KB = 320 groups)
    reg         keep, cur;
    reg [2:0]   tcnt, dcnt;
    reg         f;
    reg [263:0] wgrp;
    integer     k;
    // frames are admitted whole: a frame that starts while the FIFO is nearly full is dropped completely and its
    // blocks blanked to idles, so the FIFO never holds a partial frame
    always_comb begin
        f = inf; cur = drop; keep = 1'b0; tcnt = 3'd0; dcnt = 3'd0; wgrp = gdata;
        for (k = 0; k < 4; k = k + 1) begin
            if (is_s(gdata[66*k +: 66])) begin f = 1'b1; cur = !room; end
            if (f && !cur) keep = 1'b1;
            if (cur) wgrp[66*k +: 66] = {2'b10, 64'h1E};
            if (is_t(gdata[66*k +: 66])) begin
                f = 1'b0;
                if (cur) dcnt = dcnt + 3'd1; else tcnt = tcnt + 3'd1;
                cur = 1'b0;
            end
        end
    end
    wire wr = gvalid && keep && !wfull && !tfull;
    always @(posedge wclk) begin
        sync_wclr <= {sync_wclr[1:0], wclr};
        if (gvalid) begin
            inf <= f; drop <= cur;
            ndrop <= ndrop + {29'd0, dcnt} + ((keep && (wfull || tfull)) ? 32'd1 : 32'd0);
            if (wr) nin <= nin + {29'd0, tcnt};
        end
        if (sync_wclr[1] ^ sync_wclr[2]) begin nin <= 32'd0; ndrop <= 32'd0; end
    end
    wire        rempty, tempty;
    wire [2:0]  tq;
    wire [263:0] rq;
    reg         rpop_tok;
    dcfifo #(.lpm_width(264), .lpm_numwords(8192), .lpm_widthu(13), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    dfifo (.data(wgrp), .wrreq(wr), .wrclk(wclk), .rdreq(src_pop), .rdclk(rclk), .q(rq), .rdempty(rempty), .wrfull(wfull),
           .wrusedw(wused), .aclr(1'b0), .eccstatus(), .rdfull(), .rdusedw(), .wrempty());
    dcfifo #(.lpm_width(3), .lpm_numwords(1024), .lpm_widthu(10), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    tfifo (.data(tcnt), .wrreq(wr && tcnt != 3'd0), .wrclk(wclk), .rdreq(rpop_tok), .rdclk(rclk), .q(tq), .rdempty(tempty), .wrfull(tfull),
           .aclr(1'b0), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());
    assign n_in_frames = nin; assign n_drops = ndrop; assign n_level = {19'd0, wused};
    // ---- read side: start a frame only with credit; one idle group after every group that ends a frame ----
    reg  [7:0]  credit = 8'd0;
    reg         gap = 1'b0;
    reg [31:0]  nout = 32'd0;
    reg [2:0]   sync_rclr = 3'd0;
    reg [2:0]   rtcnt;
    reg         ropen;                      // a frame is still open at the end of the group (S after the last T)
    always_comb begin
        rtcnt = 3'd0; ropen = 1'b0;
        for (k = 0; k < 4; k = k + 1) begin
            if (is_s(rq[66*k +: 66])) ropen = 1'b1;
            if (is_t(rq[66*k +: 66])) begin rtcnt = rtcnt + 3'd1; ropen = 1'b0; end
        end
    end
    // a token may become visible a few cycles before the last group of its frame (two independent dual-clock
    // FIFOs): delay the credit so the data is guaranteed to be there before the frame is started
    reg  [7:0]  tok_dly [0:7];
    integer     d;
    initial for (d = 0; d < 8; d = d + 1) tok_dly[d] = 8'd0;
    always_comb rpop_tok = !tempty && (credit < 8'd200);
    assign src_valid = !rempty && (credit != 8'd0) && !gap;
    assign src_data  = rq;
    always @(posedge rclk) begin
        sync_rclr <= {sync_rclr[1:0], rclr};
        gap <= src_pop && (rtcnt != 3'd0) && !ropen;
        tok_dly[0] <= rpop_tok ? {5'd0, tq} : 8'd0;
        for (d = 1; d < 8; d = d + 1) tok_dly[d] <= tok_dly[d-1];
        credit <= credit + tok_dly[7] - (src_pop ? {5'd0, rtcnt} : 8'd0);
        if (src_pop) nout <= nout + {29'd0, rtcnt};
        if (sync_rclr[1] ^ sync_rclr[2]) nout <= 32'd0;
    end
    assign n_out_frames = nout;
endmodule
