`timescale 1ns/1ps
// frame_edit against a byte-level reference for all actions, random lengths/tags/IPv4+IPv6/encapsulated inputs, random backpressure
module tb_edit;
    reg clk = 0; always #2.5 clk = ~clk;
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 32; reg [255:0] id = 0; reg [185:0] idesc = 0;
    wire irdy; reg ordy = 1;
    reg tw_we = 0; reg [3:0] tw_sel = 0; reg [15:0] tw_addr = 0; reg [127:0] tw_data = 0;
    task tw; input [3:0] sel; input [15:0] addr; input [127:0] data; begin @(negedge clk); tw_we = 1; tw_sel = sel; tw_addr = addr; tw_data = data; @(negedge clk); tw_we = 0; end endtask
    reg [31:0] s_gdip [0:15], s_gsip [0:15], s_vip [0:15]; reg [23:0] s_vni [0:15]; reg [47:0] s_rmac [0:15], s_vmac [0:15];   // mirror sessions (table 14)
    wire ov, osop, oeop, oerr; wire [5:0] olb; wire [255:0] od; wire [31:0] nf, nd, ne, nx;
    localparam [47:0] MYMAC = 48'h02CA7A000010, RTMAC = 48'h02CA7A0000AA;
    localparam [31:0] MYIP = 32'hC0A85A01;
    localparam [11:0] CVID = 12'd4000; localparam [2:0] CPCP = 3'd0;
    frame_edit dut (.clk(clk), .clr(1'b0), .iv(iv), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id), .idesc(idesc), .irdy(irdy),
                    .my_mac(MYMAC), .rt_mac(RTMAC), .my_ip(MYIP), .ctl_vid(CVID), .ctl_pcp(CPCP), .tw_we(tw_we), .tw_sel(tw_sel), .tw_addr(tw_addr), .tw_data(tw_data),
                    .ov(ov), .osop(osop), .oeop(oeop), .oerr(oerr), .olb(olb), .od(od), .ordy(ordy), .n_frames(nf), .n_drop(nd), .n_encap(ne), .n_decap(nx));
    always @(posedge clk) ordy <= ($random & 3) != 0;
    reg acc = 0; always @(posedge clk) acc <= iv && irdy;
    reg [7:0] fb [0:2047]; reg [7:0] ob [0:2047]; integer olen;
    reg [7:0] expq [0:(1<<22)-1]; integer eq_w = 0, eq_r = 0;
    function [15:0] csum16; input integer off; input integer n; integer i; reg [31:0] s; begin s = 0; for (i = 0; i < n; i = i + 2) s = s + {ob[off+i], ob[off+i+1]}; while (s > 32'hFFFF) s = (s & 32'hFFFF) + (s >> 16); csum16 = ~s[15:0]; end endfunction
    function [15:0] csum16f; input integer off; input integer n; integer i; reg [31:0] s; begin s = 0; for (i = 0; i < n; i = i + 2) s = s + {fb[off+i], fb[off+i+1]}; while (s > 32'hFFFF) s = (s & 32'hFFFF) + (s >> 16); csum16f = ~s[15:0]; end endfunction
    function [15:0] csum_na; input integer at; integer i; reg [31:0] s; begin   // ICMPv6 checksum of the NA at ob[at] = IPv6 header (pseudo header + 32-byte body)
        s = 32 + 58; for (i = 8; i < 72; i = i + 2) s = s + {ob[at+i], ob[at+i+1]}; while (s > 32'hFFFF) s = (s & 32'hFFFF) + (s >> 16); csum_na = ~s[15:0]; end endfunction
    integer nsent = 0, nexp = 0;
    task put_vxh; input integer at; input integer inner; input [31:0] rip; input [47:0] rmac; input [23:0] vni; integer ipl, udl, i; reg [15:0] ck;
        begin
            ipl = inner + 36; udl = inner + 16;
            for (i = 0; i < 6; i = i + 1) ob[at+i] = rmac[8*(5-i) +: 8];
            for (i = 0; i < 6; i = i + 1) ob[at+6+i] = MYMAC[8*(5-i) +: 8];
            ob[at+12] = 8'h08; ob[at+13] = 8'h00;
            ob[at+14] = 8'h45; ob[at+15] = 0; ob[at+16] = ipl >> 8; ob[at+17] = ipl & 255; ob[at+18] = 0; ob[at+19] = 0; ob[at+20] = 8'h40; ob[at+21] = 0; ob[at+22] = 64; ob[at+23] = 17; ob[at+24] = 0; ob[at+25] = 0;
            for (i = 0; i < 4; i = i + 1) ob[at+26+i] = MYIP[8*(3-i) +: 8];
            for (i = 0; i < 4; i = i + 1) ob[at+30+i] = rip[8*(3-i) +: 8];
            ck = csum16(at+14, 20); ob[at+24] = ck[15:8]; ob[at+25] = ck[7:0];
            ob[at+34] = 8'hC0 | vni[11:8]; ob[at+35] = vni[7:0]; ob[at+36] = 8'h12; ob[at+37] = 8'hB5; ob[at+38] = udl >> 8; ob[at+39] = udl & 255; ob[at+40] = 0; ob[at+41] = 0;
            ob[at+42] = 8'h08; ob[at+43] = 0; ob[at+44] = 0; ob[at+45] = 0; ob[at+46] = vni[23:16]; ob[at+47] = vni[15:8]; ob[at+48] = vni[7:0]; ob[at+49] = 0;
        end
    endtask
    task send; input integer len; input integer istag; input integer v6; input integer dcp; input integer act; input integer vid; input integer pcp; input [31:0] rip; input [47:0] rmac; input [23:0] vni; input [47:0] dmac; input integer err;
        integer m, pos, k, l3, ipl, inner, a, wd, ss; reg [15:0] ck;
        begin
            for (m = 0; m < len; m = m + 1) fb[m] = $random;
            if (dcp) istag = 0;
            ss = vid & 15;
            l3 = dcp ? 64 : (istag ? 18 : 14);
            if (istag) begin fb[12] = 8'h81; fb[13] = 0; fb[14] = 8'h60 | ((100 >> 8) & 15); fb[15] = 100; end
            if (v6) begin fb[l3-2] = 8'h86; fb[l3-1] = 8'hDD; fb[l3] = 8'h60; fb[l3+7] = 8'd64; ipl = 40; end
            else begin fb[l3-2] = 8'h08; fb[l3-1] = 8'h00; fb[l3] = 8'h45; fb[l3+8] = 8'd64; fb[l3+10] = 0; fb[l3+11] = 0; ck = csum16f(l3, 20); fb[l3+10] = ck[15:8]; fb[l3+11] = ck[7:0]; ipl = 20; end
            if (act == 10 && !v6) begin fb[l3-2] = 8'h08; fb[l3-1] = 8'h06; end
            if (!istag && !dcp) begin fb[12] = fb[l3-2]; fb[13] = fb[l3-1]; end
            inner = len - (istag ? 4 : 0); k = istag ? 16 : 12;
            olen = 0;
            case (act)
                1: olen = 0;
                2: begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[m]; ob[12] = 8'h81; ob[13] = 0; ob[14] = (pcp << 5) | (vid >> 8); ob[15] = vid & 255; for (m = k; m < len; m = m + 1) ob[16 + m - k] = fb[m]; olen = 16 + len - k; end
                3: begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[m]; ob[12] = 8'h81; ob[13] = 0; ob[14] = (pcp << 5) | (vid >> 8); ob[15] = vid & 255; for (m = 12; m < len; m = m + 1) ob[4 + m] = fb[m]; olen = len + 4; end
                4: begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[m]; for (m = k; m < len; m = m + 1) ob[12 + m - k] = fb[m]; olen = 12 + len - k; end
                5: begin put_vxh(0, inner, rip, rmac, vni); for (m = 0; m < 12; m = m + 1) ob[50 + m] = fb[m]; for (m = k; m < len; m = m + 1) ob[62 + m - k] = fb[m]; olen = 62 + len - k; end
                6: begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[50 + m]; ob[12] = 8'h81; ob[13] = 0; ob[14] = (pcp << 5) | (vid >> 8); ob[15] = vid & 255; for (m = 62; m < len; m = m + 1) ob[16 + m - 62] = fb[m]; olen = 16 + len - 62; end
                9: begin for (m = 0; m < 12; m = m + 1) ob[m] = fb[50 + m]; ob[12] = 8'h81; ob[13] = 0; ob[14] = (CPCP << 5) | (CVID >> 8); ob[15] = CVID & 255;
                         ob[16] = 8'h81; ob[17] = 0; ob[18] = (pcp << 5) | (vid >> 8); ob[19] = vid & 255; for (m = 62; m < len; m = m + 1) ob[20 + m - 62] = fb[m]; olen = 20 + len - 62; end
                7, 8: begin
                    a = (act == 8) ? 50 : 0;
                    if (act == 8) put_vxh(0, len - l3 + 14, rip, rmac, vni);
                    for (m = 0; m < 6; m = m + 1) ob[a+m] = dmac[8*(5-m) +: 8];
                    for (m = 0; m < 6; m = m + 1) ob[a+6+m] = RTMAC[8*(5-m) +: 8];
                    pos = a + 12;
                    if (act == 7 && vid != 0) begin ob[pos] = 8'h81; ob[pos+1] = 0; ob[pos+2] = (pcp << 5) | (vid >> 8); ob[pos+3] = vid & 255; pos = pos + 4; end
                    ob[pos] = fb[l3-2]; ob[pos+1] = fb[l3-1]; pos = pos + 2;
                    for (m = 0; m < ipl; m = m + 1) ob[pos+m] = fb[l3+m];
                    if (v6) ob[pos+7] = fb[l3+7] - 1; else begin ob[pos+8] = fb[l3+8] - 1; ob[pos+10] = 0; ob[pos+11] = 0; ck = csum16(pos, 20); ob[pos+10] = ck[15:8]; ob[pos+11] = ck[7:0]; end
                    pos = pos + ipl;
                    for (m = l3 + ipl; m < len; m = m + 1) ob[pos + m - l3 - ipl] = fb[m];
                    olen = pos + len - l3 - ipl;
                end
                11: begin
                    k = dcp ? 50 : 0; inner = len - k + 38;
                    put_vxh(0, inner, s_vip[ss], s_vmac[ss], s_vni[ss]);
                    for (m = 0; m < 6; m = m + 1) begin ob[50+m] = s_rmac[ss][8*(5-m) +: 8]; ob[56+m] = RTMAC[8*(5-m) +: 8]; end
                    ob[62] = 8'h08; ob[63] = 8'h00;
                    ob[64] = 8'h45; ob[65] = 0; ob[66] = (inner - 14) >> 8; ob[67] = (inner - 14) & 255; ob[68] = 0; ob[69] = 0; ob[70] = 8'h40; ob[71] = 0; ob[72] = 64; ob[73] = 47; ob[74] = 0; ob[75] = 0;
                    for (m = 0; m < 4; m = m + 1) begin ob[76+m] = s_gsip[ss][8*(3-m) +: 8]; ob[80+m] = s_gdip[ss][8*(3-m) +: 8]; end
                    ck = csum16(64, 20); ob[74] = ck[15:8]; ob[75] = ck[7:0];
                    ob[84] = 0; ob[85] = 0; ob[86] = 8'h65; ob[87] = 8'h58;
                    for (m = k; m < len; m = m + 1) ob[88 + m - k] = fb[m];
                    olen = 88 + len - k;
                end
                10: begin
                    for (m = 0; m < 6; m = m + 1) begin ob[m] = fb[6+m]; ob[6+m] = RTMAC[8*(5-m) +: 8]; end
                    pos = 12;
                    if (istag) begin ob[12] = 8'h81; ob[13] = 0; ob[14] = (pcp << 5) | (vid >> 8); ob[15] = vid & 255; pos = 16; end
                    if (v6) begin
                        ob[pos] = 8'h86; ob[pos+1] = 8'hDD; pos = pos + 2;
                        ob[pos] = 8'h60; ob[pos+1] = 0; ob[pos+2] = 0; ob[pos+3] = 0; ob[pos+4] = 0; ob[pos+5] = 32; ob[pos+6] = 58; ob[pos+7] = 255;
                        for (m = 0; m < 16; m = m + 1) begin ob[pos+8+m] = fb[l3+48+m]; ob[pos+24+m] = fb[l3+8+m]; ob[pos+48+m] = fb[l3+48+m]; end
                        ob[pos+40] = 8'h88; ob[pos+41] = 0; ob[pos+42] = 0; ob[pos+43] = 0; ob[pos+44] = 8'hE0; ob[pos+45] = 0; ob[pos+46] = 0; ob[pos+47] = 0;
                        ob[pos+64] = 2; ob[pos+65] = 1; for (m = 0; m < 6; m = m + 1) ob[pos+66+m] = RTMAC[8*(5-m) +: 8];
                        ck = csum_na(pos); ob[pos+42] = ck[15:8]; ob[pos+43] = ck[7:0];
                        olen = pos + 72;
                    end else begin
                        ob[pos] = 8'h08; ob[pos+1] = 8'h06; pos = pos + 2;
                        ob[pos] = 0; ob[pos+1] = 1; ob[pos+2] = 8; ob[pos+3] = 0; ob[pos+4] = 6; ob[pos+5] = 4; ob[pos+6] = 0; ob[pos+7] = 2;
                        for (m = 0; m < 6; m = m + 1) begin ob[pos+8+m] = RTMAC[8*(5-m) +: 8]; ob[pos+18+m] = fb[l3+8+m]; end
                        for (m = 0; m < 4; m = m + 1) begin ob[pos+14+m] = fb[l3+24+m]; ob[pos+24+m] = fb[l3+14+m]; end
                        olen = pos + 28;
                    end
                end
                default: begin for (m = 0; m < len; m = m + 1) ob[m] = fb[m]; olen = len; end
            endcase
            if (olen > 0) begin for (m = 0; m < olen; m = m + 1) begin expq[eq_w] = ob[m]; eq_w = eq_w + 1; end expq[eq_w] = 8'hEE; eq_w = eq_w + 1; expq[eq_w] = err; eq_w = eq_w + 1; nexp = nexp + 1; end
            pos = 0; @(negedge clk);
            while (pos < len) begin
                iv = 1; isop = (pos == 0); ieop = (len - pos <= 32); ilb = ieop ? len - pos : 32; ierr = err;
                idesc = {len[13:0], dcp[0], rmac, rip, dmac, vni, pcp[2:0], vid[11:0], act[3:0]};
                for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < len) ? fb[pos + m] : 8'h00;
                wd = 0;
                @(negedge clk); while (!acc) begin wd = wd + 1; if (wd > 3000) begin
                    $display("STUCK frame %0d len %0d act %0d istag %0d v6 %0d dcp %0d at pos %0d | active %b in_cnt %0d in_base %0d in_done %b a_ready %b out_pos %0d out_len %0d alen %0d k %0d emit %b ov %b ordy %b",
                        nsent, len, act, istag, v6, dcp, pos, dut.active, dut.in_cnt, dut.in_base, dut.in_done, dut.a_ready, dut.out_pos, dut.out_len, dut.alen, dut.kskip, dut.emit, ov, ordy);
                    $finish; end @(negedge clk); end
                pos = pos + 32;
            end
            iv = 0; nsent = nsent + 1;
        end
    endtask
    integer nrecv = 0, nerr = 0, k2, inf = 0; integer fl [0:4095]; integer fa [0:4095]; integer ft [0:4095]; integer f6 [0:4095]; integer fdc [0:4095]; integer fi = 0;
    always @(posedge clk) if (ov && ordy) begin
        if (osop && inf) begin nerr = nerr + 1; $display("sop inside frame"); end
        if (!osop && !inf) begin nerr = nerr + 1; $display("word outside frame"); end
        inf = !oeop;
        for (k2 = 0; k2 < 32; k2 = k2 + 1) if (!oeop || k2 < olb) begin
            if (od[8*k2 +: 8] !== expq[eq_r]) begin nerr = nerr + 1; if (nerr < 8) $display("t=%0t byte %0d: got %h exp %h (frame %0d: len %0d act %0d istag %0d v6 %0d dcp %0d)", $time, eq_r, od[8*k2 +: 8], expq[eq_r], nrecv, fl[nrecv], fa[nrecv], ft[nrecv], f6[nrecv], fdc[nrecv]); end
            eq_r = eq_r + 1;
        end
        if (oeop) begin
            if (expq[eq_r] !== 8'hEE) begin nerr = nerr + 1; if (nerr < 8) $display("t=%0t length mismatch frame %0d (len %0d act %0d istag %0d v6 %0d dcp %0d lb %0d)", $time, nrecv, fl[nrecv], fa[nrecv], ft[nrecv], f6[nrecv], fdc[nrecv], olb); end
            eq_r = eq_r + 1;
            if (oerr !== expq[eq_r][0]) begin nerr = nerr + 1; if (nerr < 8) $display("err mismatch frame %0d", nrecv); end
            eq_r = eq_r + 1; nrecv = nrecv + 1;
        end
    end
    integer t, len, tg, v6, act, gap, dcp;
    initial begin
        repeat (3) @(posedge clk);
        for (t = 0; t < 16; t = t + 1) begin
            s_gdip[t] = $random; s_gsip[t] = $random; s_vip[t] = $random; s_vni[t] = $random; s_rmac[t] = {$random, $random}; s_vmac[t] = {$random, $random};
            tw(14, {t[14:0], 1'b0}, {s_gdip[t], s_gsip[t], s_vip[t], s_vni[t], 8'd0}); tw(14, {t[14:0], 1'b1}, {s_rmac[t], s_vmac[t], 32'd0});
        end
        for (t = 0; t < 1200; t = t + 1) begin
            len = 64 + (($random & 32'h7fffffff) % 1451); tg = $random & 1; v6 = $random & 1; act = ($random & 32'h7fffffff) % 12; dcp = 0;
            if (act == 10 && len < 90) len = 90;
            if ((act == 7 || act == 8 || act == 11) && ($random & 1)) begin dcp = 1; if (len < 110) len = 110; end
            if ((act == 6 || act == 9) && len < 70) len = 70;
            if (act != 1) begin fl[fi] = len; fa[fi] = act; ft[fi] = tg; f6[fi] = v6; fdc[fi] = dcp; fi = fi + 1; end
            send(len, tg, v6, dcp, act, ($random & 1) ? (($random & 32'h7fffffff) % 4094 + 1) : 0, $random & 7, $random, {$random, $random}, $random & 24'hFFFFFF, {$random, $random} & 48'hFEFFFFFFFFFF, (($random & 31) == 0));
            gap = $random & 3; repeat (gap) @(posedge clk);
        end
        repeat (100) @(posedge clk);
        $display("sent %0d expected %0d received %0d errors %0d | frames %0d drop %0d encap %0d decap %0d", nsent, nexp, nrecv, nerr, nf, nd, ne, nx);
        if (nerr == 0 && nrecv == nexp) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
