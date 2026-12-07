`timescale 1ns/1ps
// frame_edit against a byte-level reference for all actions, random lengths/tags/IPv4+IPv6/encapsulated inputs, random backpressure
module tb_edit;
    reg clk = 0; always #2.5 clk = ~clk;
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 32; reg [255:0] id = 0; reg [185:0] idesc = 0;
    wire irdy; reg ordy = 1;
    reg tw_we = 0; reg [3:0] tw_sel = 0; reg [15:0] tw_addr = 0; reg [127:0] tw_data = 0;
    task tw; input [3:0] sel; input [15:0] addr; input [127:0] data; begin @(negedge clk); tw_we = 1; tw_sel = sel; tw_addr = addr; tw_data = data; @(negedge clk); tw_we = 0; end endtask
    reg [31:0] s_gdip [0:15], s_gsip [0:15], s_vip [0:15]; reg [23:0] s_vni [0:15]; reg [47:0] s_rmac [0:15], s_vmac [0:15];   // mirror sessions (table 14)
    reg s_v6 [0:15]; reg [127:0] s_gsip6 [0:15], s_gdip6 [0:15]; reg s_enc [0:15]; reg [7:0] s_sa [0:15];
    reg [31:0] e_spi [0:15], e_salt [0:15]; reg [63:0] e_seq [0:15];                                                     // ESP SAs (table 15 item 16), seq tracked here
    reg [175:0] ocq [0:4095]; integer oc_w = 0, oc_r = 0; reg [7:0] oc_sa8, oc_nh8; reg [13:0] oc_p14, oc_l14;
    reg t_enc = 0, t_pop = 0; reg [7:0] t_pnh = 0; reg [1:0] t_ppad = 0;                                                  // ESP controls for the next send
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
    function [15:0] fold16; input [319:0] h; integer i; begin fold16 = 16'd0; for (i = 0; i < 20; i = i + 1) fold16 = fold16 ^ h[16*i +: 16]; end endfunction
    function [15:0] sport_of; input integer l3; integer i; reg [319:0] h4, h6; reg [15:0] e; begin   // from fb[] like the editor: v4 src/dst/ports, v6 src/dst/ports
        h4 = 0; h6 = 0;
        for (i = 0; i < 4; i = i + 1) begin h4[8*i +: 8] = fb[l3+12+i]; h4[32 + 8*i +: 8] = fb[l3+20+i]; h6[256 + 8*i +: 8] = fb[l3+40+i]; end
        for (i = 0; i < 32; i = i + 1) h6[8*i +: 8] = fb[l3+8+i];
        e = fold16((fb[l3] >> 4 == 6) ? h6 : h4);
        sport_of = 16'hC000 | {2'd0, e[13:0] ^ {2'd0, e[15:14], 10'd0}};
    end endfunction
    reg [15:0] exp_sport;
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
            ob[at+34] = exp_sport[15:8]; ob[at+35] = exp_sport[7:0]; ob[at+36] = 8'h12; ob[at+37] = 8'hB5; ob[at+38] = udl >> 8; ob[at+39] = udl & 255; ob[at+40] = 0; ob[at+41] = 0;
            ob[at+42] = 8'h08; ob[at+43] = 0; ob[at+44] = 0; ob[at+45] = 0; ob[at+46] = vni[23:16]; ob[at+47] = vni[15:8]; ob[at+48] = vni[7:0]; ob[at+49] = 0;
        end
    endtask
    task send; input integer len; input integer istag; input integer v6; input integer dcp; input integer act; input integer vid; input integer pcp; input [31:0] rip; input [47:0] rmac; input [23:0] vni; input [47:0] dmac; input integer err;
        integer m, pos, k, l3, ipl, inner, a, wd, ss, pay, pad, extra, sa; reg [15:0] ck, ipl16; reg [63:0] sq;
        begin
            for (m = 0; m < len; m = m + 1) fb[m] = $random;
            if (dcp) istag = 0;
            ss = vid & 15; sa = vid & 15;
            if (act == 8) vid = t_enc ? ((vid & 12'h00F) | 12'h800) : (vid & 12'h7FF);
            if (act == 6 || act == 9) dmac = t_pop ? {dmac[47:11], 1'b1, t_pnh, t_ppad} : {dmac[47:11], 11'd0};
            if (act == 7) rip = t_pop ? {rip[31:11], 1'b1, t_pnh, t_ppad} : {rip[31:11], 11'd0};
            if (t_enc && act == 8) sq = e_seq[sa];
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
                5: begin exp_sport = sport_of(l3); put_vxh(0, inner, rip, rmac, vni); for (m = 0; m < 12; m = m + 1) ob[50 + m] = fb[m]; for (m = k; m < len; m = m + 1) ob[62 + m - k] = fb[m]; olen = 62 + len - k; end
                6, 9: begin
                    for (m = 0; m < 12; m = m + 1) ob[m] = fb[50 + m]; pos = 12;
                    if (act == 9) begin ob[pos] = 8'h81; ob[pos+1] = 0; ob[pos+2] = (CPCP << 5) | (CVID >> 8); ob[pos+3] = CVID & 255; pos = pos + 4; end
                    ob[pos] = 8'h81; ob[pos+1] = 0; ob[pos+2] = (pcp << 5) | (vid >> 8); ob[pos+3] = vid & 255; pos = pos + 4;
                    if (!t_pop) begin for (m = 62; m < len; m = m + 1) ob[pos + m - 62] = fb[m]; olen = pos + len - 62; end
                    else begin                                                     // ESP pop: inner header restored, 16 bytes after it and the trailer gone
                        ob[pos] = fb[62]; ob[pos+1] = fb[63]; pos = pos + 2; ipl = (fb[64] >> 4 == 6) ? 40 : 20;
                        for (m = 0; m < ipl; m = m + 1) ob[pos+m] = fb[64+m];
                        if (ipl == 40) begin ipl16 = {fb[68], fb[69]} - 34 - t_ppad; ob[pos+4] = ipl16[15:8]; ob[pos+5] = ipl16[7:0]; ob[pos+6] = t_pnh; end
                        else begin ipl16 = {fb[66], fb[67]} - 34 - t_ppad; ob[pos+2] = ipl16[15:8]; ob[pos+3] = ipl16[7:0]; ob[pos+9] = t_pnh; ob[pos+10] = 0; ob[pos+11] = 0; ck = csum16(pos, 20); ob[pos+10] = ck[15:8]; ob[pos+11] = ck[7:0]; end
                        pos = pos + ipl;
                        for (m = 80 + ipl; m < len - t_ppad - 2; m = m + 1) ob[pos + m - 80 - ipl] = fb[m];
                        olen = pos + len - t_ppad - 2 - 80 - ipl;
                    end
                end
                7, 8: begin
                    a = (act == 8) ? 50 : 0;
                    pay = len - l3 - ipl; pad = (4 - ((pay + 2) % 4)) % 4; extra = (act == 8 && t_enc) ? pad + 34 : 0;
                    if (act == 8) begin exp_sport = sport_of(l3); put_vxh(0, len - l3 + 14 + extra, rip, rmac, vni); end
                    for (m = 0; m < 6; m = m + 1) ob[a+m] = dmac[8*(5-m) +: 8];
                    for (m = 0; m < 6; m = m + 1) ob[a+6+m] = RTMAC[8*(5-m) +: 8];
                    pos = a + 12;
                    if (act == 7 && vid != 0) begin ob[pos] = 8'h81; ob[pos+1] = 0; ob[pos+2] = (pcp << 5) | (vid >> 8); ob[pos+3] = vid & 255; pos = pos + 4; end
                    ob[pos] = fb[l3-2]; ob[pos+1] = fb[l3-1]; pos = pos + 2;
                    for (m = 0; m < ipl; m = m + 1) ob[pos+m] = fb[l3+m];
                    if (v6) ob[pos+7] = fb[l3+7] - 1; else ob[pos+8] = fb[l3+8] - 1;
                    if (act == 8 && t_enc) begin                                  // ESP push: protocol 50, length grows by header, IV, trailer and ICV
                        if (v6) begin ipl16 = {fb[l3+4], fb[l3+5]} + extra; ob[pos+4] = ipl16[15:8]; ob[pos+5] = ipl16[7:0]; ob[pos+6] = 50; end
                        else begin ipl16 = {fb[l3+2], fb[l3+3]} + extra; ob[pos+2] = ipl16[15:8]; ob[pos+3] = ipl16[7:0]; ob[pos+9] = 50; end
                    end
                    if (act == 7 && t_pop) begin
                        if (v6) begin ipl16 = {fb[l3+4], fb[l3+5]} - 34 - t_ppad; ob[pos+4] = ipl16[15:8]; ob[pos+5] = ipl16[7:0]; ob[pos+6] = t_pnh; end
                        else begin ipl16 = {fb[l3+2], fb[l3+3]} - 34 - t_ppad; ob[pos+2] = ipl16[15:8]; ob[pos+3] = ipl16[7:0]; ob[pos+9] = t_pnh; end
                    end
                    if (!v6) begin ob[pos+10] = 0; ob[pos+11] = 0; ck = csum16(pos, 20); ob[pos+10] = ck[15:8]; ob[pos+11] = ck[7:0]; end
                    pos = pos + ipl;
                    if (act == 8 && t_enc) begin                                  // ESP header: SPI, seq32, IV = seq64
                        for (m = 0; m < 4; m = m + 1) begin ob[pos+m] = e_spi[sa][8*(3-m) +: 8]; ob[pos+4+m] = sq[8*(3-m) +: 8]; end
                        for (m = 0; m < 8; m = m + 1) ob[pos+8+m] = sq[8*(7-m) +: 8];
                        pos = pos + 16;
                    end
                    k = l3 + ipl + ((act == 7 && t_pop) ? 16 : 0);
                    for (m = k; m < len - ((act == 7 && t_pop) ? t_ppad + 2 : 0); m = m + 1) ob[pos + m - k] = fb[m];
                    olen = pos + len - k - ((act == 7 && t_pop) ? t_ppad + 2 : 0);
                end
                11: begin
                    k = dcp ? 50 : 0; pay = len - k + 4; pad = (4 - ((pay + 2) % 4)) % 4; extra = s_enc[ss] ? pad + 34 : 0;
                    if (s_enc[ss]) begin sa = s_sa[ss]; sq = e_seq[sa]; end
                    inner = len - k + (s_v6[ss] ? 58 : 38) + extra;
                    exp_sport = sport_of(dcp ? 64 : (istag ? 18 : 14)); put_vxh(0, inner, s_vip[ss], s_vmac[ss], s_vni[ss]);
                    for (m = 0; m < 6; m = m + 1) begin ob[50+m] = s_rmac[ss][8*(5-m) +: 8]; ob[56+m] = RTMAC[8*(5-m) +: 8]; end
                    if (!s_v6[ss]) begin
                        ob[62] = 8'h08; ob[63] = 8'h00;
                        ob[64] = 8'h45; ob[65] = 0; ob[66] = (inner - 14) >> 8; ob[67] = (inner - 14) & 255; ob[68] = 0; ob[69] = 0; ob[70] = 8'h40; ob[71] = 0; ob[72] = 64; ob[73] = s_enc[ss] ? 50 : 47; ob[74] = 0; ob[75] = 0;
                        for (m = 0; m < 4; m = m + 1) begin ob[76+m] = s_gsip[ss][8*(3-m) +: 8]; ob[80+m] = s_gdip[ss][8*(3-m) +: 8]; end
                        ck = csum16(64, 20); ob[74] = ck[15:8]; ob[75] = ck[7:0];
                        pos = 84;
                    end else begin
                        ob[62] = 8'h86; ob[63] = 8'hDD;
                        ob[64] = 8'h60; ob[65] = 0; ob[66] = 0; ob[67] = 0; ob[68] = (len - k + 4 + extra) >> 8; ob[69] = (len - k + 4 + extra) & 255; ob[70] = s_enc[ss] ? 50 : 47; ob[71] = 64;
                        for (m = 0; m < 16; m = m + 1) begin ob[72+m] = s_gsip6[ss][8*(15-m) +: 8]; ob[88+m] = s_gdip6[ss][8*(15-m) +: 8]; end
                        pos = 104;
                    end
                    if (s_enc[ss]) begin                                           // ESP header + IV from the session's SA
                        for (m = 0; m < 4; m = m + 1) begin ob[pos+m] = e_spi[sa][8*(3-m) +: 8]; ob[pos+4+m] = sq[8*(3-m) +: 8]; end
                        for (m = 0; m < 8; m = m + 1) ob[pos+8+m] = sq[8*(7-m) +: 8];
                        pos = pos + 16;
                    end
                    ob[pos] = 0; ob[pos+1] = 0; ob[pos+2] = 8'h65; ob[pos+3] = 8'h58; pos = pos + 4;
                    for (m = k; m < len; m = m + 1) ob[pos + m - k] = fb[m];
                    olen = pos + len - k;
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
            if (olen > 0) begin for (m = 0; m < olen; m = m + 1) begin expq[eq_w] = ob[m]; eq_w = eq_w + 1; end expq[eq_w] = 8'hEE; eq_w = eq_w + 1; expq[eq_w] = err; eq_w = eq_w + 1; nexp = nexp + 1;
                if (act == 8 && t_enc) begin oc_sa8 = sa; oc_nh8 = v6 ? fb[l3+6] : fb[l3+9]; oc_p14 = 80 + ipl; oc_l14 = olen;
                    ocq[oc_w] = {3'd0, 1'b1, oc_sa8, oc_p14, oc_l14, oc_nh8, sq, e_spi[sa], e_salt[sa]}; e_seq[sa] = sq + 1; end
                else if (act == 11 && s_enc[ss]) begin oc_sa8 = sa; oc_p14 = 80 + (s_v6[ss] ? 40 : 20); oc_l14 = olen;
                    ocq[oc_w] = {3'd0, 1'b1, oc_sa8, oc_p14, oc_l14, 8'd47, sq, e_spi[sa], e_salt[sa]}; e_seq[sa] = sq + 1; end
                else ocq[oc_w] = 176'd0;
                oc_w = oc_w + 1;
            end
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
    // expected command with the first output word of every frame
    always @(posedge clk) if (ov && ordy && osop) begin
        if (oc_r < oc_w && {dut.oc_esp, dut.oc_sa, dut.oc_p, dut.oc_len, dut.oc_nh, dut.oc_seq, dut.oc_spi, dut.oc_salt} !== ocq[oc_r][172:0] && (ocq[oc_r][172] || dut.oc_esp))
            begin nerr = nerr + 1; if (nerr < 8) $display("t=%0t frame %0d: command %h exp %h", $time, oc_r, {dut.oc_esp, dut.oc_sa, dut.oc_p, dut.oc_len, dut.oc_nh, dut.oc_seq, dut.oc_spi, dut.oc_salt}, ocq[oc_r]); end
        oc_r = oc_r + 1;
    end
    integer t, len, tg, v6, act, gap, dcp;
    initial begin
        repeat (3) @(posedge clk);
        for (t = 0; t < 16; t = t + 1) begin
            s_gdip[t] = $random; s_gsip[t] = $random; s_vip[t] = $random; s_vni[t] = $random; s_rmac[t] = {$random, $random}; s_vmac[t] = {$random, $random};
            s_v6[t] = t[0]; s_gsip6[t] = {$random, $random, $random, $random}; s_gdip6[t] = {$random, $random, $random, $random};
            s_enc[t] = (t % 3 != 1); s_sa[t] = 15 - t;                                           // encrypted mirrors use SA 15-t
            tw(14, {t[13:0], 2'd0}, {s_gdip[t], s_gsip[t], s_vip[t], s_vni[t], 7'd0, s_v6[t]}); tw(14, {t[13:0], 2'd1}, {s_rmac[t], s_vmac[t], 23'd0, s_sa[t], s_enc[t]});
            tw(14, {t[13:0], 2'd2}, s_gsip6[t]); tw(14, {t[13:0], 2'd3}, s_gdip6[t]);
            e_spi[t] = $random; e_salt[t] = $random; e_seq[t] = {$random, $random} & 64'h0000FFFF_FFFFFFFF;
            tw(15, {3'd0, t[7:0], 5'd16}, {e_salt[t], e_spi[t], e_seq[t]});
        end
        for (t = 0; t < 1200; t = t + 1) begin
            len = 64 + (($random & 32'h7fffffff) % 1451); tg = $random & 1; v6 = $random & 1; act = ($random & 32'h7fffffff) % 12; dcp = 0;
            if (act == 10 && len < 90) len = 90;
            if ((act == 7 || act == 8 || act == 11) && ($random & 1)) begin dcp = 1; if (len < 110) len = 110; end
            t_enc = (act == 8) && ($random & 1); t_pop = (act == 6 || act == 7 || act == 9) && (($random & 3) == 0); t_pnh = $random; t_ppad = $random;
            if (t_pop) begin dcp = 1; if (len < 136) len = 136; end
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
