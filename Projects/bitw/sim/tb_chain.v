`timescale 1ns/1ps
// NIC-side chain under load: frames -> fwd(N) -> x FIFO + hairpin FIFO -> fw_arb -> frame_edit -> tx_mac -> pcs_tx -> lanes ->
// pcs_rx -> rx_mac -> checker (frame count, FCS, and a length histogram per expected transformation)
module tb_chain;
    `include "hash32.v"
    reg clk_a = 0, clk_b = 0;
    always #2.482 clk_a = ~clk_a;      // rx side (fwd, FIFO write)
    always #3.103 clk_b = ~clk_b;      // tx side (arb, editor, MAC)
    localparam [47:0] GW = 48'h02CA7A000010, MA1 = 48'h0000000000A1, MB1 = 48'h0000000000B1, MC2 = 48'h0000000000C2, VTM = 48'h7CFE90B4B580;
    localparam [31:0] MYIP = 32'hC0A85A01, VTIP = 32'hC0A85A02, SVI100 = 32'hC0A85101;
    reg tw_we = 0; reg [3:0] tw_sel = 0; reg [15:0] tw_addr = 0; reg [127:0] tw_data = 0;
    task tw; input [3:0] sel; input [15:0] addr; input [127:0] data; begin @(negedge clk_a); tw_we = 1; tw_sel = sel; tw_addr = addr; tw_data = data; @(negedge clk_a); tw_we = 0; end endtask
    // source
    reg sv = 0, ssop = 0, seop = 0; reg [5:0] slb = 32; reg [255:0] sd = 0;
    wire cv, csop, ceop, cerr, en_x, en_h; wire [5:0] clb; wire [255:0] cd; wire [198:0] dx, dh; wire [31:0] cn [0:8];
    fwd #(.SIDE_N(1)) fw (.clk(clk_a), .clr(1'b0), .fwd_en(1'b1), .punt_en(1'b1), .resp_en(1'b1), .mirror_en(1'b0), .plim(32'd0), .gw_mac(GW), .my_ip(MYIP), .ctl_vid(12'd4000), .ctl_pcp(3'd0),
        .tw_we(tw_we), .tw_sel(tw_sel), .tw_addr(tw_addr), .tw_data(tw_data), .iv(sv), .isop(ssop), .ieop(seop), .ierr(1'b0), .ilb(slb), .id(sd),
        .ov(cv), .osop(csop), .oeop(ceop), .oerr(cerr), .olb(clb), .od(cd), .en_x(en_x), .en_h(en_h), .desc_x(dx), .desc_h(dh),
        .n_punt(cn[0]), .n_inject(cn[1]), .n_flood(cn[2]), .n_l2(cn[3]), .n_l3(cn[4]), .n_drop(cn[5]), .n_dcp(cn[6]), .n_miss(cn[7]), .n_resp(), .n_rlim(), .n_mirror(), .en_m(), .desc_m(), .dbg(cn[8]));
    wire xv, xsop, xeop, xerr, xrdy; wire [5:0] xlb; wire [255:0] xd; wire [198:0] xdesc; wire [31:0] x_in, x_drop, x_lvl, x_out;
    wire hv, hsop, heop, herr, hrdy; wire [5:0] hlb; wire [255:0] hd; wire [198:0] hdesc; wire [31:0] h_in, h_drop, h_lvl, h_out;
    fw_fifo fx (.wclk(clk_a), .wclr(1'b0), .arst(1'b0), .iv(cv && en_x), .isop(csop), .ieop(ceop), .ierr(cerr), .ilb(clb), .id(cd), .idesc(dx), .n_in(x_in), .n_drop(x_drop), .n_level(x_lvl),
                .rclk(clk_b), .rclr(1'b0), .ov(xv), .osop(xsop), .oeop(xeop), .oerr(xerr), .olb(xlb), .od(xd), .odesc(xdesc), .ordy(xrdy), .n_out(x_out), .dbg());
    fw_fifo fh (.wclk(clk_a), .wclr(1'b0), .arst(1'b0), .iv(cv && en_h), .isop(csop), .ieop(ceop), .ierr(cerr), .ilb(clb), .id(cd), .idesc(dh), .n_in(h_in), .n_drop(h_drop), .n_level(h_lvl),
                .rclk(clk_b), .rclr(1'b0), .ov(hv), .osop(hsop), .oeop(heop), .oerr(herr), .olb(hlb), .od(hd), .odesc(hdesc), .ordy(hrdy), .n_out(h_out), .dbg());
    // BUM replicator between the x FIFO and the arbiter (in hardware it sits in front of the fabric-side editor; here it shares the editor)
    reg twb_we = 0; reg [3:0] twb_sel = 0; reg [15:0] twb_addr = 0; reg [127:0] twb_data = 0;
    task twb; input [3:0] sel; input [15:0] addr; input [127:0] data; begin @(negedge clk_b); twb_we = 1; twb_sel = sel; twb_addr = addr; twb_data = data; @(negedge clk_b); twb_we = 0; end endtask
    wire rv, rsop, reop, rerr, rrdy; wire [5:0] rlb; wire [255:0] rd; wire [198:0] rdesc; wire [31:0] r_cop, r_drop;
    fw_repl rp (.clk(clk_b), .clr(1'b0), .tw_we(twb_we), .tw_sel(twb_sel), .tw_addr(twb_addr), .tw_data(twb_data),
                .iv(xv), .isop(xsop), .ieop(xeop), .ierr(xerr), .ilb(xlb), .id(xd), .idesc(xdesc), .irdy(xrdy),
                .ov(rv), .osop(rsop), .oeop(reop), .oerr(rerr), .olb(rlb), .od(rd), .odesc(rdesc), .ordy(rrdy), .n_copies(r_cop), .n_drop(r_drop));
    wire av, asop, aeop, aerr, ardy; wire [5:0] alb; wire [255:0] ad; wire [198:0] adesc;
    fw_arb ar (.clk(clk_b), .v0(rv), .sop0(rsop), .eop0(reop), .err0(rerr), .lb0(rlb), .d0(rd), .desc0(rdesc), .rdy0(rrdy),
               .v1(hv), .sop1(hsop), .eop1(heop), .err1(herr), .lb1(hlb), .d1(hd), .desc1(hdesc), .rdy1(hrdy),
               .ov(av), .osop(asop), .oeop(aeop), .oerr(aerr), .olb(alb), .od(ad), .odesc(adesc), .ordy(ardy));
    wire ev, esop, eeop, eerr, erdy; wire [5:0] elb; wire [255:0] ed; wire [31:0] e_f, e_drop, e_enc, e_dec;
    frame_edit fe (.clk(clk_b), .clr(1'b0), .iv(av), .isop(asop), .ieop(aeop), .ierr(aerr), .ilb(alb), .id(ad), .idesc(adesc[185:0]), .irdy(ardy),
                   .my_mac(48'h02CA7A000001), .rt_mac(GW), .my_ip(MYIP), .ctl_vid(12'd4000), .ctl_pcp(3'd0), .tw_we(1'b0), .tw_sel(4'd0), .tw_addr(16'd0), .tw_data(128'd0),
                   .ov(ev), .osop(esop), .oeop(eeop), .oerr(eerr), .olb(elb), .od(ed), .ordy(erdy), .n_frames(e_f), .n_drop(e_drop), .n_encap(e_enc), .n_decap(e_dec));
    wire gb_v; wire [263:0] gb_d; wire gb_pop; wire [31:0] txb_nf;
    tx_mac txb (.clk(clk_b), .iv(ev), .isop(esop), .ieop(eeop), .ierr(eerr), .ilb(elb), .id(ed), .irdy(erdy), .pause_req(1'b0), .pause_quanta(16'd0), .hold_req(1'b0), .hold_quanta(16'd0), .quantum_cycles(4'd2), .src_mac(48'h02CA7A000001),
                .gv(gb_v), .gd(gb_d), .gpop(gb_pop), .clr(1'b0), .n_frames(txb_nf), .n_pause(), .dbg());
    wire [63:0] b0, b1, b2, b3;
    pcs_tx pb (.clk(clk_b), .no_am(1'b0), .txinv(4'b0), .src_valid(gb_v), .src_data(gb_d), .src_pop(gb_pop), .txd0(b0), .txd1(b1), .txd2(b2), .txd3(b3), .n_groups());
    wire [63:0] pb_ [0:3]; assign pb_[0] = b0; assign pb_[1] = b1; assign pb_[2] = b2; assign pb_[3] = b3;
    wire [3:0] bvv, bam, blk; wire [263:0] bblk; wire [7:0] bml;
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin : rb
        pcs_rx_lane u (.clk(clk_b), .rxd(pb_[i]), .rxinv(1'b0), .rxswap(1'b0), .clr(1'b0), .bval(bvv[i]), .blk(bblk[66*i +: 66]), .is_am(bam[i]), .am_lane(bml[2*i +: 2]), .lock(blk[i]), .cnt_am(), .cnt_bad(), .cnt_blk());
    end endgenerate
    wire bgv; wire [263:0] bgd; wire bal;
    pcs_rx_align alb_ (.clk(clk_b), .lclk({4{clk_b}}), .lval(bvv), .lblk(bblk), .lam(bam), .lamlane(bml), .llock(blk), .clr(1'b0), .gvalid(bgv), .gdata(bgd), .aligned(bal), .lanemap(), .n_align_loss(), .n_amgroups());
    wire fc_v, fc_sop, fc_eop, fc_err; wire [5:0] fc_lb; wire [255:0] fc_d; wire [31:0] rxb_nf, rxb_ncrc, rxb_nctrl, rxb_nshort;
    rx_mac rxb (.clk(clk_b), .gvalid(bgv), .gdata(bgd), .clr(1'b0), .fv(fc_v), .fd(fc_d), .fsop(fc_sop), .feop(fc_eop), .ferr(fc_err), .flb(fc_lb),
                .n_frames(rxb_nf), .n_crc_err(rxb_ncrc), .n_ctrl(rxb_nctrl), .n_short(rxb_nshort), .pz_valid(), .pz_quanta());
    // ---- expected length histogram (received frames include 4 FCS bytes, so lengths compare after -4) ----
    integer exp_hist [0:2047]; integer got_hist [0:2047]; integer k;
    initial for (k = 0; k < 2048; k = k + 1) begin exp_hist[k] = 0; got_hist[k] = 0; end
    integer nexp = 0, nrecv = 0, nerr = 0, inf = 0, wcount = 0;
    always @(posedge clk_b) if (fc_v) begin
        if (fc_sop) wcount = 0;
        wcount = wcount + 1;
        if (fc_eop) begin
            k = (wcount - 1) * 32 + fc_lb;                     // rx_mac strips the FCS
            if (k >= 0 && k < 2048) got_hist[k] = got_hist[k] + 1;
            if (fc_err) nerr = nerr + 1;
            nrecv = nrecv + 1;
        end
    end
    // ---- frame source ----
    reg [7:0] fb [0:2047]; integer flen;
    task send; integer pos, m; begin
        pos = 0; @(negedge clk_a);
        while (pos < flen) begin
            sv = 1; ssop = (pos == 0); seop = (flen - pos <= 32); slb = seop ? flen - pos : 32;
            for (m = 0; m < 32; m = m + 1) sd[8*m +: 8] = (pos + m < flen) ? fb[pos + m] : 8'h00;
            @(negedge clk_a); pos = pos + 32;
        end
        sv = 0;
    end endtask
    task mk; input [47:0] dst; input [11:0] vid; input [15:0] et; input [31:0] dip; input integer len; integer m; begin
        for (m = 0; m < len; m = m + 1) fb[m] = $random;
        for (m = 0; m < 6; m = m + 1) begin fb[m] = dst[8*(5-m) +: 8]; fb[6+m] = MB1[8*(5-m) +: 8]; end
        fb[12] = 8'h81; fb[13] = 0; fb[14] = vid[11:8]; fb[15] = vid[7:0]; fb[16] = et[15:8]; fb[17] = et[7:0];
        fb[18] = 8'h45; fb[26] = 64; fb[27] = 6; for (m = 0; m < 4; m = m + 1) fb[34+m] = dip[8*(3-m) +: 8];
        flen = len;
    end endtask
    integer t, len, c, outlen, dbgn = 0;
    always @(posedge clk_b) if (av && asop && ardy && dbgn < 0) begin dbgn = dbgn + 1; $display("t=%0t edit in: act %0d vid %0d dcp %b len %0d dmac %h", $time, adesc[3:0], adesc[15:4], adesc[171], adesc[185:172], adesc[90:43]); end
    always @(posedge clk_b) if (fc_v && fc_eop && dbgn < 0) $display("t=%0t rx frame words %0d lb %0d", $time, wcount, fc_lb);
    initial begin
        repeat (3) @(negedge clk_a);
        tw(0, 100, {48'd0, SVI100, 24'd10100, 8'd1, 12'd16, 1'b1, 1'b0, 1'b1, 1'b1});       // VLAN 100: valid l3 flood list at 16 vrf1
        tw(0, 200, {48'd0, 32'hC0A85201, 24'd10200, 8'd1, 12'd0, 1'b0, 1'b0, 1'b1, 1'b1});
        twb(12, 16, {46'd0, 1'b0, 1'b1, VTM, VTIP}); twb(12, 17, {46'd0, 1'b1, 1'b1, 48'h7CFE90B4B581, 32'hC0A85A03});   // two flood VTEPs
        tw(5, 0, {48'd0, VTM, VTIP});
        begin : macs reg [63:0] key; reg [31:0] h;
            key = {MA1, 4'd0, 12'd100}; h = crc32_8b(key); tw(1, {5'd0, h[10:0]}, {36'd0, 12'd0, 8'd0, 6'd0, 1'b1, 1'b1, key});
        end
        tw(8, 1, {32'd0, 24'd0, 8'd0, MC2, 12'd200, 2'd0, 2'd1});                                 // nh 1: local vid 200
        begin : rts reg [31:0] h;
            h = crc32_8b({16'd0, 8'd24, 8'd1, 32'hC0A85200}); tw(6, {2'd0, 5'd16, h[8:0]}, {64'd0, 12'd1, 3'd0, 1'b1, 8'd24, 8'd1, 32'hC0A85200});
        end
        repeat (4) @(negedge clk_a);
        wait (bal);
        repeat (50) @(negedge clk_a);
        for (t = 0; t < 1500; t = t + 1) begin
            len = 64 + (($random & 32'h7fffffff) % 1400); c = ($random & 32'h7fffffff) % 4;
            case (c)
                0: begin mk(MA1, 100, 16'h0800, 32'h0A000001, len); outlen = len - 4 + 50; exp_hist[outlen] = exp_hist[outlen] + 1; nexp = nexp + 1; end                 // encap (tag stripped)
                1: begin mk(48'hFFFFFFFFFFFF, 100, 16'h0806, 32'd0, len); exp_hist[len - 4 + 50] = exp_hist[len - 4 + 50] + 2; exp_hist[len + 4] = exp_hist[len + 4] + 1; nexp = nexp + 3; end   // 2 flood copies + punt
                2: begin mk(GW, 100, 16'h0800, 32'hC0A85205, len); exp_hist[len] = exp_hist[len] + 1; nexp = nexp + 1; end                                                 // route local (same length, tag kept)
                3: begin mk(GW, 100, 16'h0800, SVI100, len); exp_hist[len + 4] = exp_hist[len + 4] + 1; nexp = nexp + 1; end                                             // punt
            endcase
            send;
            repeat (len / 16 + 4) @(negedge clk_a);               // keep the (slower, up to tripled) transmit side below saturation
        end
        repeat (400) @(negedge clk_b);
        while (xv || hv || rv || av || ev || fw.rf_w != fw.rf_r) @(negedge clk_b);
        repeat (3000) @(negedge clk_b);
        for (k = 0; k < 2048; k = k + 1) if (exp_hist[k] != got_hist[k]) begin nerr = nerr + 1; if (nerr < 10) $display("len %0d: expected %0d got %0d", k, exp_hist[k], got_hist[k]); end
        $display("expected %0d received %0d rx crc errors %0d errors %0d | fwd punt %0d flood %0d l2 %0d l3 %0d drop %0d under %0d | x fifo in %0d drop %0d out %0d | h fifo in %0d drop %0d out %0d | repl copies %0d drops %0d | edit %0d drop %0d enc %0d | tx %0d",
                 nexp, nrecv, rxb_ncrc, nerr, cn[0], cn[2], cn[3], cn[4], cn[5], cn[8] >> 16, x_in, x_drop, x_out, h_in, h_drop, h_out, r_cop, r_drop, e_f, e_drop, e_enc, txb_nf);
        if (nerr == 0 && nrecv == nexp && rxb_ncrc == 0 && x_drop == 0 && h_drop == 0 && r_cop == 2 * cn[2] && r_drop == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
