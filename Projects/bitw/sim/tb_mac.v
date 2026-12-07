`timescale 1ns/1ps
// frames -> tx_mac A -> pcs_tx A -> skewed/reordered lanes -> rx lanes -> align -> rx_mac A -> fw_fifo -> tx_mac B -> pcs_tx B
//        -> lanes -> align -> rx_mac B -> checker (payload bytes, err flags, counters)
module tb_mac;
    reg clk_a = 0, clk_b = 0;
    always #2.482 clk_a = ~clk_a;
    always #3.103 clk_b = ~clk_b;
    // ---------------- frame source (clk_a) ----------------
    reg          sv = 0, ssop = 0, seop = 0, serr = 0; reg [5:0] slb = 32; reg [255:0] sd = 0;
    wire         srdy;
    integer      fr_len = 0, fr_pos = 0, nsent = 0, frame_no = 0, gapcnt = 20;
    reg  [7:0]   expq [0:(1<<21)-1];                 // expected: payload bytes, then 8'hEE + err flag byte
    integer      eq_w = 0, eq_r = 0;
    reg          go = 0, cur_err = 0;
    integer      m;
    task next_word;                                  // build the next source word (called when the previous was taken)
        begin
            if (fr_pos == 0 && !go) begin sv = 0; end
            else if (fr_pos == 0) begin
                if (gapcnt > 0) begin gapcnt = gapcnt - 1; sv = 0; end
                else begin
                    fr_len = 60 + (($random & 32'h7fffffff) % 1455); frame_no = frame_no + 1; cur_err = (($random & 31) == 0);
                    fr_pos = 0; sv = 1; ssop = 1; seop = (fr_len <= 32); slb = (fr_len <= 32) ? fr_len : 32; serr = cur_err;
                    for (m = 0; m < 32; m = m + 1) begin sd[8*m +: 8] = (m < fr_len) ? ((m + frame_no) & 8'hFF) : 8'h00; if (m < fr_len) begin expq[eq_w & ((1<<21)-1)] = (m + frame_no) & 8'hFF; eq_w = eq_w + 1; end end
                    fr_pos = (fr_len <= 32) ? 0 : 32;
                    if (fr_len <= 32) begin expq[eq_w & ((1<<21)-1)] = 8'hEE; eq_w = eq_w + 1; expq[eq_w & ((1<<21)-1)] = cur_err; eq_w = eq_w + 1; nsent = nsent + 1; gapcnt = fr_len / 96 + 2; end
                end
            end else begin
                sv = 1; ssop = 0; seop = (fr_len - fr_pos <= 32); slb = seop ? fr_len - fr_pos : 32; serr = cur_err;
                for (m = 0; m < 32; m = m + 1) begin sd[8*m +: 8] = (fr_pos + m < fr_len) ? ((fr_pos + m + frame_no) & 8'hFF) : 8'h00; if (fr_pos + m < fr_len) begin expq[eq_w & ((1<<21)-1)] = (fr_pos + m + frame_no) & 8'hFF; eq_w = eq_w + 1; end end
                if (seop) begin fr_pos = 0; expq[eq_w & ((1<<21)-1)] = 8'hEE; eq_w = eq_w + 1; expq[eq_w & ((1<<21)-1)] = cur_err; eq_w = eq_w + 1; nsent = nsent + 1; gapcnt = fr_len / 96 + 2; end
                else fr_pos = fr_pos + 32;
            end
        end
    endtask
    always @(posedge clk_a) if (!sv || srdy) next_word;
    // ---------------- link A ----------------
    wire ga_v; wire [263:0] ga_d; wire ga_pop; wire [31:0] txa_nf, txa_np;
    tx_mac txa (.clk(clk_a), .iv(sv), .isop(ssop), .ieop(seop), .ierr(serr), .ilb(slb), .id(sd), .irdy(srdy), .pause_req(1'b0), .pause_quanta(16'd0), .hold_req(1'b0), .hold_quanta(16'd0), .quantum_cycles(4'd2), .src_mac(48'h02CA7A000001),
                .gv(ga_v), .gd(ga_d), .gpop(ga_pop), .clr(1'b0), .n_frames(txa_nf), .n_pause(txa_np), .dbg());
    wire [63:0] a0, a1, a2, a3;
    pcs_tx pa (.clk(clk_a), .no_am(1'b0), .txinv(4'b0), .src_valid(ga_v), .src_data(ga_d), .src_pop(ga_pop), .txd0(a0), .txd1(a1), .txd2(a2), .txd3(a3), .n_groups());
    reg [63:0] d1 = 0, d2a = 0, d2b = 0, d3a = 0, d3b = 0, d3c = 0;
    always @(posedge clk_a) begin d1 <= a1; d2a <= a2; d2b <= d2a; d3a <= a3; d3b <= d3a; d3c <= d3b; end
    wire [63:0] la [0:3]; assign la[0] = a0; assign la[1] = d1; assign la[2] = d2b; assign la[3] = d3c;
    wire [63:0] pa_ [0:3]; assign pa_[0] = la[2]; assign pa_[1] = la[0]; assign pa_[2] = la[3]; assign pa_[3] = la[1];
    wire [3:0] av, aam, alk; wire [263:0] ablk; wire [7:0] aml;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : ra
        pcs_rx_lane u (.clk(clk_a), .rxd(pa_[i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(av[i]), .blk(ablk[66*i +: 66]), .is_am(aam[i]), .am_lane(aml[2*i +: 2]), .lock(alk[i]), .cnt_am(), .cnt_bad(), .cnt_blk());
    end endgenerate
    wire agv; wire [263:0] agd; wire aal;
    pcs_rx_align ala (.clk(clk_a), .lclk({4{clk_a}}), .lval(av), .lblk(ablk), .lam(aam), .lamlane(aml), .llock(alk), .clr(1'b0), .gvalid(agv), .gdata(agd), .aligned(aal), .lanemap(), .n_align_loss(), .n_amgroups());
    wire fa_v, fa_sop, fa_eop, fa_err; wire [5:0] fa_lb; wire [255:0] fa_d; wire [31:0] rxa_nf, rxa_ncrc, rxa_nctrl, rxa_nshort;
    rx_mac rxa (.clk(clk_a), .gvalid(agv), .gdata(agd), .clr(1'b0), .fv(fa_v), .fd(fa_d), .fsop(fa_sop), .feop(fa_eop), .ferr(fa_err), .flb(fa_lb),
                .n_frames(rxa_nf), .n_crc_err(rxa_ncrc), .n_ctrl(rxa_nctrl), .n_short(rxa_nshort), .pz_valid(), .pz_quanta());
    // ---------------- FIFO A -> B ----------------
    wire fb_v, fb_sop, fb_eop, fb_err, fb_rdy; wire [5:0] fb_lb; wire [255:0] fb_d; wire [31:0] ff_in, ff_drop, ff_lvl, ff_out;
    fw_fifo ff (.wclk(clk_a), .wclr(1'b0), .arst(1'b0), .iv(fa_v), .isop(fa_sop), .ieop(fa_eop), .ierr(fa_err), .ilb(fa_lb), .id(fa_d), .n_in(ff_in), .n_drop(ff_drop), .n_level(ff_lvl),
                .rclk(clk_b), .rclr(1'b0), .ov(fb_v), .osop(fb_sop), .oeop(fb_eop), .oerr(fb_err), .olb(fb_lb), .od(fb_d), .ordy(fb_rdy), .n_out(ff_out), .dbg());
    // ---------------- link B (with a PAUSE injected every so often) ----------------
    reg pz = 0; integer pzc = 0;
    always @(posedge clk_b) begin pz <= 0; pzc <= pzc + 1; if (pzc % 20000 == 19999) pz <= 1; end
    wire gb_v; wire [263:0] gb_d; wire gb_pop; wire [31:0] txb_nf, txb_np;
    tx_mac txb (.clk(clk_b), .iv(fb_v), .isop(fb_sop), .ieop(fb_eop), .ierr(fb_err), .ilb(fb_lb), .id(fb_d), .irdy(fb_rdy), .pause_req(pz), .pause_quanta(16'hFFFF), .hold_req(1'b0), .hold_quanta(16'd0), .quantum_cycles(4'd2), .src_mac(48'h02CA7A000002),
                .gv(gb_v), .gd(gb_d), .gpop(gb_pop), .clr(1'b0), .n_frames(txb_nf), .n_pause(txb_np), .dbg());
    wire [63:0] b0, b1, b2, b3;
    pcs_tx pb (.clk(clk_b), .no_am(1'b0), .txinv(4'b0), .src_valid(gb_v), .src_data(gb_d), .src_pop(gb_pop), .txd0(b0), .txd1(b1), .txd2(b2), .txd3(b3), .n_groups());
    wire [63:0] pb_ [0:3]; assign pb_[0] = b0; assign pb_[1] = b1; assign pb_[2] = b2; assign pb_[3] = b3;
    wire [3:0] bvv, bam, blk; wire [263:0] bblk; wire [7:0] bml;
    generate for (i = 0; i < 4; i = i + 1) begin : rb
        pcs_rx_lane u (.clk(clk_b), .rxd(pb_[i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(bvv[i]), .blk(bblk[66*i +: 66]), .is_am(bam[i]), .am_lane(bml[2*i +: 2]), .lock(blk[i]), .cnt_am(), .cnt_bad(), .cnt_blk());
    end endgenerate
    wire bgv; wire [263:0] bgd; wire bal;
    pcs_rx_align alb (.clk(clk_b), .lclk({4{clk_b}}), .lval(bvv), .lblk(bblk), .lam(bam), .lamlane(bml), .llock(blk), .clr(1'b0), .gvalid(bgv), .gdata(bgd), .aligned(bal), .lanemap(), .n_align_loss(), .n_amgroups());
    wire rxb_pzv; wire [15:0] rxb_pzq; integer npz = 0;
    wire fc_v, fc_sop, fc_eop, fc_err; wire [5:0] fc_lb; wire [255:0] fc_d; wire [31:0] rxb_nf, rxb_ncrc, rxb_nctrl, rxb_nshort;
    rx_mac rxb (.clk(clk_b), .gvalid(bgv), .gdata(bgd), .clr(1'b0), .fv(fc_v), .fd(fc_d), .fsop(fc_sop), .feop(fc_eop), .ferr(fc_err), .flb(fc_lb),
                .n_frames(rxb_nf), .n_crc_err(rxb_ncrc), .n_ctrl(rxb_nctrl), .n_short(rxb_nshort), .pz_valid(rxb_pzv), .pz_quanta(rxb_pzq));
    always @(posedge clk_b) if (bal) go <= 1;
    // ---------------- checker ----------------
    integer nrecv = 0, nerr = 0, k2, inf = 0, nerrflag = 0, nctrlbad = 0;
    always @(posedge clk_b) if (rxb.fin_v) begin end
    always @(posedge clk_b) if (rxb.d2v && rxb.d2eop && (rxb.d2sop ? rxb.is_ctrl : rxb.skip) && rxb.bad_q) nctrlbad = nctrlbad + 1;
    integer dpz = 0;
    always @(posedge clk_b) if (txb.adv && txb.s_v && txb.take_pz && dpz < 4) begin dpz = dpz + 1; $display("t=%0t txB pause word sop %b eop %b lb %0d data %064h", $time, txb.s_sop, txb.s_eop, txb.s_lb, txb.s_d); end
    always @(posedge clk_b) if (rxb_pzv) begin npz = npz + 1; if (rxb_pzq !== 16'hFFFF) begin nerr = nerr + 1; $display("pause quanta wrong: %h", rxb_pzq); end end
    always @(posedge clk_b) if (fc_v) begin
        if (fc_sop && inf) begin nerr = nerr + 1; $display("t=%0t sop inside frame", $time); end
        if (!fc_sop && !inf) begin nerr = nerr + 1; $display("t=%0t word outside frame", $time); end
        inf = !fc_eop;
        for (k2 = 0; k2 < 32; k2 = k2 + 1) if (!fc_eop || k2 < fc_lb) begin
            if (fc_d[8*k2 +: 8] !== expq[eq_r & ((1<<21)-1)]) begin nerr = nerr + 1; if (nerr < 8) $display("t=%0t byte mismatch at %0d: got %h exp %h (lb %0d eop %b)", $time, eq_r, fc_d[8*k2 +: 8], expq[eq_r & ((1<<21)-1)], fc_lb, fc_eop); end
            eq_r = eq_r + 1;
        end
        if (fc_eop) begin
            if (expq[eq_r & ((1<<21)-1)] !== 8'hEE) begin nerr = nerr + 1; if (nerr < 8) $display("t=%0t frame length mismatch at %0d", $time, eq_r); end
            eq_r = eq_r + 1;
            if (fc_err !== expq[eq_r & ((1<<21)-1)][0]) begin nerr = nerr + 1; if (nerr < 8) $display("t=%0t err flag mismatch: got %b exp %b", $time, fc_err, expq[eq_r & ((1<<21)-1)][0]); end
            if (fc_err) nerrflag = nerrflag + 1;
            eq_r = eq_r + 1; nrecv = nrecv + 1;
        end
    end
    initial begin
        #400000;
        $display("A aligned %b B aligned %b | sent %0d  rxA frames %0d crc %0d ctrl %0d short %0d | fifo in %0d out %0d drop %0d lvl %0d | txB frames %0d pause %0d | rxB frames %0d crc %0d ctrl %0d short %0d | received %0d (err-flagged %0d) errors %0d ctrl-with-bad-crc %0d",
                 aal, bal, nsent, rxa_nf, rxa_ncrc, rxa_nctrl, rxa_nshort, ff_in, ff_out, ff_drop, ff_lvl, txb_nf, txb_np, rxb_nf, rxb_ncrc, rxb_nctrl, rxb_nshort, nrecv, nerrflag, nerr, nctrlbad);
        if (nerr == 0 && nrecv > 200 && nrecv == rxb_nf && rxb_nctrl == txb_np && txb_np > 0 && npz == txb_np) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
