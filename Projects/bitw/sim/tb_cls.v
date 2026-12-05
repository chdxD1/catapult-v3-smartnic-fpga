`timescale 1ns/1ps
// classify + two vlan_mod (x = across, h = hairpin) on the NIC side: directed frames, check which destination gets what.
module tb_cls;
    reg clk = 0; always #2.5 clk = ~clk;
    reg iv = 0, isop = 0, ieop = 0; reg [5:0] ilb = 32; reg [255:0] id = 0;
    wire [11:0] t_addr; reg [31:0] t_q = 0; reg [31:0] table_mem [0:4095];
    always @(posedge clk) t_q <= table_mem[t_addr];
    wire cv, csop, ceop, cerr, en_x, en_h; wire [5:0] clb; wire [255:0] cd; wire [3:0] act_x, act_h; wire [11:0] vid_x, vid_h; wire [2:0] pcp_x, pcp_h; wire [31:0] npunt, ninj, nfl;
    classify #(.SIDE_N(1)) cl (.clk(clk), .clr(1'b0), .punt_en(1'b1), .gw_mac(48'h02CA7A000010), .ctl_vid(12'd4000), .ctl_pcp(3'd0),
        .iv(iv), .isop(isop), .ieop(ieop), .ierr(1'b0), .ilb(ilb), .id(id), .t_addr(t_addr), .t_q(t_q),
        .ov(cv), .osop(csop), .oeop(ceop), .oerr(cerr), .olb(clb), .od(cd), .en_x(en_x), .en_h(en_h), .act_x(act_x), .act_h(act_h), .vid_x(vid_x), .vid_h(vid_h), .pcp_x(pcp_x), .pcp_h(pcp_h),
        .n_punt(npunt), .n_inject(ninj), .n_flood(nfl));
    wire xv, xsop, xeop, xerr; wire [5:0] xlb; wire [255:0] xd;
    wire hv, hsop, heop, herr; wire [5:0] hlb; wire [255:0] hd;
    vlan_mod mx (.clk(clk), .clr(1'b0), .bypass(1'b0), .iv(cv), .isop(csop), .ieop(ceop), .ierr(cerr), .ien(en_x), .iact(act_x), .ivid(vid_x), .ipcp(pcp_x), .ilb(clb), .id(cd),
                 .ov(xv), .osop(xsop), .oeop(xeop), .oerr(xerr), .olb(xlb), .od(xd), .n_pass(), .n_drop(), .n_swap(), .n_push(), .n_pop());
    vlan_mod mh (.clk(clk), .clr(1'b0), .bypass(1'b0), .iv(cv), .isop(csop), .ieop(ceop), .ierr(cerr), .ien(en_h), .iact(act_h), .ivid(vid_h), .ipcp(pcp_h), .ilb(clb), .id(cd),
                 .ov(hv), .osop(hsop), .oeop(heop), .oerr(herr), .olb(hlb), .od(hd), .n_pass(), .n_drop(), .n_swap(), .n_push(), .n_pop());
    // collect frames per destination: count, first 20 bytes of the last frame, its length
    integer xn = 0, hn = 0, xlen = 0, hlen = 0, k; reg [8*20-1:0] xhead, hhead; integer xpos = 0, hpos = 0;
    always @(posedge clk) if (xv) begin if (xsop) begin xpos = 0; xhead = xd[159:0]; end xpos = xpos + (xeop ? xlb : 32); if (xeop) begin xn = xn + 1; xlen = xpos; end end
    always @(posedge clk) if (hv) begin if (hsop) begin hpos = 0; hhead = hd[159:0]; end hpos = hpos + (heop ? hlb : 32); if (heop) begin hn = hn + 1; hlen = hpos; end end
    reg [7:0] fb [0:255];
    task send; input [47:0] dst; input integer outer; input integer inner; input integer len; integer m, pos, p;
        begin
            for (m = 0; m < len; m = m + 1) fb[m] = (m * 7) & 8'hFF;
            for (m = 0; m < 6; m = m + 1) fb[m] = dst[8*(5-m) +: 8];
            p = 12;
            if (outer >= 0) begin fb[p] = 8'h81; fb[p+1] = 0; fb[p+2] = (outer >> 8) & 15; fb[p+3] = outer & 255; p = p + 4; end
            if (inner >= 0) begin fb[p] = 8'h81; fb[p+1] = 0; fb[p+2] = (inner >> 8) & 15; fb[p+3] = inner & 255; p = p + 4; end
            fb[p] = 8'h08; fb[p+1] = 8'h00;
            pos = 0;
            while (pos < len) begin @(negedge clk); iv = 1; isop = (pos == 0); ieop = (len - pos <= 32); ilb = ieop ? len - pos : 32; for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < len) ? fb[pos + m] : 0; @(posedge clk); pos = pos + 32; end
            @(negedge clk); iv = 0; repeat (12) @(posedge clk);
        end
    endtask
    integer fails = 0;
    task check; input integer ex, eh; input [255:0] what; begin
        if (xn != ex || hn != eh) begin fails = fails + 1; $display("FAIL %0s: across %0d (exp %0d) hairpin %0d (exp %0d)", what, xn, ex, hn, eh); end
        else $display("ok   %0s: across %0d hairpin %0d  | last x head %040h len %0d | last h head %040h len %0d", what, xn, hn, xhead, xlen, hhead, hlen);
        xn = 0; hn = 0;
    end endtask
    integer i;
    initial begin
        for (i = 0; i < 4096; i = i + 1) table_mem[i] = 0;
        table_mem[200] = 32'h0008_0000;                 // vid 200: punt all
        repeat (5) @(posedge clk);
        send(48'h7cfe90b4b580, 100, -1, 80);  check(1, 0, "unicast vid100 -> across unchanged");
        send(48'h02CA7A000010, 100, -1, 80);  check(0, 1, "to gw mac vid100 -> hairpin with ctl tag pushed");
        send(48'hffffffffffff, 100, -1, 64);  check(1, 1, "broadcast vid100 -> flood across + punt hairpin");
        send(48'h7cfe90b4b580, 200, -1, 80);  check(0, 1, "unicast vid200 (punt-all) -> hairpin only");
        send(48'h7cfe90b4b580, 4000, 100, 80); check(0, 1, "inject ctl+inner100 -> hairpin, ctl tag popped");
        send(48'h7cfe90b4b580, 4000, -1, 80); check(1, 0, "inject ctl only -> across (underlay), ctl tag popped");
        send(48'h7cfe90b4b580, -1, -1, 80);   check(1, 0, "untagged unicast -> across");
        if (fails == 0) $display("PASS"); else $display("FAIL %0d", fails);
        $finish;
    end
endmodule
