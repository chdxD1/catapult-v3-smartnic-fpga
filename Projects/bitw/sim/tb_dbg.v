`timescale 1ns/1ps
// Two links back to back: frames -> pcs_tx A -> (4 lanes, skewed) -> rx lanes -> align -> relay -> pcs_tx B -> rx -> align -> check
module tb;
    reg clk_a = 0, clk_b = 0;           // 201.4 MHz (NIC side) and 161.1 MHz (QSFP side)
    always #2.482 clk_a = ~clk_a;
    always #3.103 clk_b = ~clk_b;
    // ---------------- frame source (clk_a) ----------------
    reg          sv = 0;
    reg          go = 0;               // start frames once link B is aligned
    reg  [263:0] sd = 0;
    wire         spop;
    integer      fr_len = 0, fr_pos = 0, nsent = 0, frame_no = 0;
    reg  [7:0]   expq [0:(1<<21)-1];    // expected payload bytes in order (ring)
    integer      eq_w = 0, eq_r = 0;
    integer      blk_i, byte_i;
    reg  [65:0]  nb [0:3];
    reg  [63:0]  pl;
    reg  [7:0]   bt;
    integer      state = 0;             // 0 idle gap, 1 in frame
    integer      gapcnt = 0;
    function [7:0] tbyte; input integer n; case (n) 0: tbyte = 8'h87; 1: tbyte = 8'h99; 2: tbyte = 8'hAA; 3: tbyte = 8'hB4; 4: tbyte = 8'hCC; 5: tbyte = 8'hD2; 6: tbyte = 8'hE1; default: tbyte = 8'hFF; endcase endfunction
    // build the next group whenever the TX pops the current one (or initially)
    task build_group;
        integer k, rem, m;
        begin
            for (k = 0; k < 4; k = k + 1) begin
                if (state == 0) begin
                    if (gapcnt > 0 || !go) begin nb[k] = {2'b10, 64'h1E}; if (gapcnt > 0) gapcnt = gapcnt - 1; end
                    else begin
                        // start a frame: payload length 60..1500 bytes (data after the preamble block)
                        fr_len = 60 + (($random & 32'h7fffffff) % 1441); fr_pos = 0; frame_no = frame_no + 1;
                        nb[k] = {2'b10, 8'hD5, 8'h55, 8'h55, 8'h55, 8'h55, 8'h55, 8'h55, 8'h78};
                        state = 1;
                    end
                end else begin
                    rem = fr_len - fr_pos;
                    if (rem >= 8) begin
                        pl = 64'd0;
                        for (m = 0; m < 8; m = m + 1) begin pl[8*m +: 8] = (fr_pos + m + frame_no) & 8'hFF; expq[eq_w & ((1<<21)-1)] = (fr_pos + m + frame_no) & 8'hFF; eq_w = eq_w + 1; end
                        nb[k] = {2'b01, pl}; fr_pos = fr_pos + 8;
                        if (fr_pos == fr_len) begin end   // T0 follows
                    end else begin
                        // terminate block with rem (0..7) data bytes
                        pl = 64'd0; pl[7:0] = tbyte(rem);
                        for (m = 0; m < rem; m = m + 1) begin pl[8*(m+1) +: 8] = (fr_pos + m + frame_no) & 8'hFF; expq[eq_w & ((1<<21)-1)] = (fr_pos + m + frame_no) & 8'hFF; eq_w = eq_w + 1; end
                        expq[eq_w & ((1<<21)-1)] = 8'hEE; eq_w = eq_w + 1;   // end-of-frame mark
                        nb[k] = {2'b10, pl}; state = 0; gapcnt = fr_len / 16 + 2; nsent = nsent + 1;   // ~33 Gb/s offered load
                    end
                end
            end
            sd = {nb[3], nb[2], nb[1], nb[0]};
        end
    endtask
    initial begin build_group; sv = 1; end
    always @(posedge clk_a) if (spop) build_group;
    integer dx = 0;
    always @(posedge clk_a) if (dx < 3 && (^txa.blkB[0] === 1'bx || ^txa.l[0].bip === 1'bx)) begin dx = dx + 1;
        $display("t=%0t X: blkB0 %h bip %h grpA[65:0] %h sdata[63:0] %h scr %h vA %b amA %b src_data[65:0] %h take %b", $time, txa.blkB[0], txa.l[0].bip, txa.grpA[65:0], txa.sdata[63:0], txa.scr, txa.vA, txa.amA, sd[65:0], txa.take); end
    integer dam = 0;
    always @(posedge clk_a) if (txa.vB && txa.amB && dam < 3) begin dam = dam + 1; $display("t=%0t TX AM lane0 blk %h gcntB %0d", $time, txa.l[0].blk_ser, txa.gcntB); end
    integer dbl = 0;
    always @(posedge clk_a) if (ra[1].u.bval && ra[1].u.blk[65:64] == 2'b10 && ra[1].u.blk[7:0] != 8'h1e && dbl < 6) begin dbl = dbl + 1; $display("t=%0t RX phys1 non-idle ctrl blk %h is_am %b", $time, ra[1].u.blk, ra[1].u.is_am); end
    // ---------------- link A ----------------
    wire [63:0] a0, a1, a2, a3;
    pcs_tx txa (.clk(clk_a), .no_am(1'b0), .txinv(4'b0), .src_valid(sv), .src_data(sd), .src_pop(spop), .txd0(a0), .txd1(a1), .txd2(a2), .txd3(a3), .n_groups());
    // lane skew: delay lanes by 0,1,2,3 words
    reg [63:0] d1 = 0, d2a = 0, d2b = 0, d3a = 0, d3b = 0, d3c = 0;
    always @(posedge clk_a) begin d1 <= a1; d2a <= a2; d2b <= d2a; d3a <= a3; d3b <= d3a; d3c <= d3b; end
    wire [63:0] la [0:3]; assign la[0] = a0; assign la[1] = d1; assign la[2] = d2b; assign la[3] = d3c;
    // physical lane order scrambled on purpose: physical 0<-logical 2, 1<-0, 2<-3, 3<-1
    wire [63:0] pa [0:3]; assign pa[0] = la[2]; assign pa[1] = la[0]; assign pa[2] = la[3]; assign pa[3] = la[1];
    wire [3:0] av, aam, alk; wire [263:0] ablk; wire [7:0] aml;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : ra
        pcs_rx_lane u (.clk(clk_a), .rxd(pa[i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(av[i]), .blk(ablk[66*i +: 66]), .is_am(aam[i]), .am_lane(aml[2*i +: 2]), .lock(alk[i]), .cnt_am(), .cnt_bad(), .cnt_blk());
    end endgenerate
    wire agv; wire [263:0] agd; wire aal; wire [7:0] amap;
    pcs_rx_align ala (.clk(clk_a), .lclk({4{clk_a}}), .lval(av), .lblk(ablk), .lam(aam), .lamlane(aml), .llock(alk), .clr(1'b0), .gvalid(agv), .gdata(agd), .aligned(aal), .lanemap(amap), .n_align_loss(), .n_amgroups());
    // ---------------- relay A -> B ----------------
    wire bv; wire [263:0] bd; wire bpop; wire [31:0] nin, ndrop, nlev, nout;
    relay rl (.wclk(clk_a), .gvalid(agv), .gdata(agd), .wclr(1'b0), .n_in_frames(nin), .n_drops(ndrop), .n_level(nlev), .rclk(clk_b), .rclr(1'b0), .src_valid(bv), .src_data(bd), .src_pop(bpop), .n_out_frames(nout));
    // ---------------- link B ----------------
    wire [63:0] b0, b1, b2, b3;
    pcs_tx txb (.clk(clk_b), .no_am(1'b0), .txinv(4'b0), .src_valid(bv), .src_data(bd), .src_pop(bpop), .txd0(b0), .txd1(b1), .txd2(b2), .txd3(b3), .n_groups());
    wire [63:0] pb [0:3]; assign pb[0] = b0; assign pb[1] = b1; assign pb[2] = b2; assign pb[3] = b3;
    wire [3:0] bvv, bam, blk; wire [263:0] bblk; wire [7:0] bml;
    generate for (i = 0; i < 4; i = i + 1) begin : rb
        pcs_rx_lane u (.clk(clk_b), .rxd(pb[i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(bvv[i]), .blk(bblk[66*i +: 66]), .is_am(bam[i]), .am_lane(bml[2*i +: 2]), .lock(blk[i]), .cnt_am(), .cnt_bad(), .cnt_blk());
    end endgenerate
    wire bgv; wire [263:0] bgd; wire bal;
    pcs_rx_align alb (.clk(clk_b), .lclk({4{clk_b}}), .lval(bvv), .lblk(bblk), .lam(bam), .lamlane(bml), .llock(blk), .clr(1'b0), .gvalid(bgv), .gdata(bgd), .aligned(bal), .lanemap(), .n_align_loss(), .n_amgroups());
    always @(posedge clk_b) if (bal) go <= 1;
    // ---------------- checker at B ----------------
    integer nrecv = 0, nerr = 0, k2, m2, cstate = 0, rem2;
    reg [65:0] cb; reg [7:0] cbt;
    always @(posedge clk_b) if (bgv) begin
        for (k2 = 0; k2 < 4; k2 = k2 + 1) begin
            cb = bgd[66*k2 +: 66];
            if (cstate == 0) begin
                if (cb[65:64] == 2'b10 && cb[7:0] == 8'h78) cstate = 1;
                else if (!(cb[65:64] == 2'b10 && cb[7:0] == 8'h1E)) begin nerr = nerr + 1; $display("t=%0t unexpected block outside frame: %h", $time, cb); end
            end else begin
                if (cb[65:64] == 2'b01) begin
                    for (m2 = 0; m2 < 8; m2 = m2 + 1) begin if (cb[8*m2 +: 8] !== expq[eq_r & ((1<<21)-1)]) begin nerr = nerr + 1; if (nerr < 10) $display("data mismatch at byte %0d: got %h exp %h", eq_r, cb[8*m2 +: 8], expq[eq_r & ((1<<21)-1)]); end eq_r = eq_r + 1; end
                end else if (cb[65:64] == 2'b10) begin
                    cbt = cb[7:0];
                    rem2 = (cbt == 8'h87) ? 0 : (cbt == 8'h99) ? 1 : (cbt == 8'hAA) ? 2 : (cbt == 8'hB4) ? 3 : (cbt == 8'hCC) ? 4 : (cbt == 8'hD2) ? 5 : (cbt == 8'hE1) ? 6 : (cbt == 8'hFF) ? 7 : -1;
                    if (rem2 < 0) begin nerr = nerr + 1; $display("bad control block inside frame: %h", cb); end
                    else begin
                        for (m2 = 0; m2 < rem2; m2 = m2 + 1) begin if (cb[8*(m2+1) +: 8] !== expq[eq_r & ((1<<21)-1)]) begin nerr = nerr + 1; end eq_r = eq_r + 1; end
                        if (expq[eq_r & ((1<<21)-1)] !== 8'hEE) begin nerr = nerr + 1; if (nerr < 10) $display("frame end mismatch at %0d", eq_r); end
                        eq_r = eq_r + 1; nrecv = nrecv + 1; cstate = 0;
                    end
                end else begin nerr = nerr + 1; end
            end
        end
    end
    initial begin
        #200000;   // 200 us
        $display("A: lanemap %b aligned %b   B aligned %b", amap, aal, bal);
        $display("A lane locks %b  markers seen lane0 %0d bad %0d blocks %0d  | txa gcnt %0d amcnt %0d vA %b vB %b", alk, ra[0].u.n_am, ra[0].u.n_bad, ra[0].u.n_blk, txa.gcnt, txa.amcnt, txa.vA, txa.vB);
        $display("sent %0d frames, relay in %0d out %0d drops %0d level %0d, received %0d frames, errors %0d", nsent, nin, nout, ndrop, nlev, nrecv, nerr);
        if (nerr == 0 && nrecv > 100 && nrecv == nout) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
