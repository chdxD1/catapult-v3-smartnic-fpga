`timescale 1ns/1ps
module tb_fwd;
    `include "hash32.v"
    reg clk = 0; always #2.5 clk = ~clk;
    reg fwd_en = 1, punt_en = 1;
    localparam [47:0] GW = 48'h02CA7A000010, MA1 = 48'h0000000000A1, MB1 = 48'h0000000000B1, MC2 = 48'h0000000000C2, MDD = 48'h0000000000DD, VTM = 48'h7CFE90B4B580;
    localparam [31:0] MYIP = 32'hC0A85A01, VTIP = 32'hC0A85A02, SVI100 = 32'hC0A85101, SVI200 = 32'hC0A85201;
    reg tw_we = 0; reg [3:0] tw_sel = 0; reg [15:0] tw_addr = 0; reg [127:0] tw_data = 0;
    reg iv = 0, isop = 0, ieop = 0, ierr = 0; reg [5:0] ilb = 0; reg [255:0] id = 0; reg cur_side = 1;
    wire iv_n = iv && cur_side, iv_q = iv && !cur_side;
    wire ovn, osopn, oeopn, oerrn; wire [5:0] olbn; wire [255:0] odn; wire enxn, enhn, emn; wire [198:0] dxn, dhn, dmn;
    wire ovq, osopq, oeopq, oerrq; wire [5:0] olbq; wire [255:0] odq; wire enxq, enhq, emq; wire [198:0] dxq, dhq, dmq;
    wire [31:0] cn [0:11]; wire [31:0] cq [0:11];
    reg resp_en = 1, mirror_en = 1; reg [31:0] plim = 0;
    reg sb_esp = 0; reg [7:0] sb_nh = 0; reg [1:0] sb_pad = 0;                     // decryption sideband driven with the eop word (Q side)
    reg t_sb = 0;
    reg [7:0] act_addr = 0; reg act_cap = 0, learn_pop = 0; wire [31:0] act_q; wire [63:0] learn_q;
    fwd #(.SIDE_N(1), .TB(8)) n (.clk(clk), .clr(1'b0), .fwd_en(fwd_en), .punt_en(punt_en), .resp_en(resp_en), .mirror_en(mirror_en), .crypto_en(1'b1), .isb_esp(1'b0), .isb_nh(8'd0), .isb_pad(2'd0), .plim(plim), .gw_mac(GW), .my_ip(MYIP), .ctl_vid(12'd4000), .ctl_pcp(3'd0),
        .en_m(emn), .desc_m(dmn), .n_mirror(cn[11]),
        .tw_we(tw_we), .tw_sel(tw_sel), .tw_addr(tw_addr), .tw_data(tw_data), .iv(iv_n), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id),
        .ov(ovn), .osop(osopn), .oeop(oeopn), .oerr(oerrn), .olb(olbn), .od(odn), .en_x(enxn), .en_h(enhn), .desc_x(dxn), .desc_h(dhn),
        .act_addr(act_addr), .act_cap(act_cap), .learn_pop(learn_pop), .act_q(act_q), .learn_q(learn_q),
        .n_punt(cn[0]), .n_inject(cn[1]), .n_flood(cn[2]), .n_l2(cn[3]), .n_l3(cn[4]), .n_drop(cn[5]), .n_dcp(cn[6]), .n_miss(cn[7]), .n_resp(cn[9]), .n_rlim(cn[10]), .dbg(cn[8]));
    fwd #(.SIDE_N(0), .TB(8)) q (.clk(clk), .clr(1'b0), .fwd_en(fwd_en), .punt_en(punt_en), .resp_en(resp_en), .mirror_en(mirror_en), .crypto_en(1'b1), .isb_esp(sb_esp), .isb_nh(sb_nh), .isb_pad(sb_pad), .plim(plim), .gw_mac(GW), .my_ip(MYIP), .ctl_vid(12'd4000), .ctl_pcp(3'd0),
        .en_m(emq), .desc_m(dmq), .n_mirror(cq[11]),
        .tw_we(tw_we), .tw_sel(tw_sel), .tw_addr(tw_addr), .tw_data(tw_data), .iv(iv_q), .isop(isop), .ieop(ieop), .ierr(ierr), .ilb(ilb), .id(id),
        .ov(ovq), .osop(osopq), .oeop(oeopq), .oerr(oerrq), .olb(olbq), .od(odq), .en_x(enxq), .en_h(enhq), .desc_x(dxq), .desc_h(dhq),
        .act_addr(8'd0), .act_cap(1'b0), .learn_pop(1'b0), .act_q(), .learn_q(),
        .n_punt(cq[0]), .n_inject(cq[1]), .n_flood(cq[2]), .n_l2(cq[3]), .n_l3(cq[4]), .n_drop(cq[5]), .n_dcp(cq[6]), .n_miss(cq[7]), .n_resp(cq[9]), .n_rlim(cq[10]), .dbg(cq[8]));
    task tw; input [3:0] sel; input [15:0] addr; input [127:0] data; begin @(negedge clk); tw_we = 1; tw_sel = sel; tw_addr = addr; tw_data = data; @(negedge clk); tw_we = 0; end endtask
    // table helpers (same layouts as the host tool)
    task set_vlan; input [11:0] vid; input l3; input punt; input floodv; input [11:0] fstart; input [7:0] vrf; input [23:0] l2vni; input [31:0] svi;
        tw(0, vid, {48'd0, svi, l2vni, vrf, fstart, floodv, punt, l3, 1'b1}); endtask
    task set_mac; input [11:0] bd; input [47:0] mac; input remote; input [7:0] vtep; input [11:0] vid; reg [63:0] key; reg [31:0] h;
        begin key = {mac, 4'd0, bd}; h = crc32_8b(key); tw(1, {5'd0, h[10:0]}, {36'd0, vid, vtep, 6'd0, remote, 1'b1, key}); end endtask
    task set_vni; input [23:0] vni; input l3; input [11:0] vid; input [7:0] vrf; reg [31:0] h;
        begin h = crc32_4b({8'd0, vni}); tw(3, {7'd0, h[8:0]}, {80'd0, vrf, vid, 2'd0, l3, 1'b1, vni}); end endtask
    task set_vtep; input [7:0] idx; input [31:0] ip; input [47:0] mac; tw(5, idx, {48'd0, mac, ip}); endtask
    task set_route; input [7:0] vrf; input [31:0] pfx; input [7:0] len; input [11:0] nh; reg [31:0] h;
        begin h = crc32_8b({16'd0, len, vrf, pfx}); tw(6, {2'd0, len - 8'd8, h[8:0]}, {64'd0, nh, 3'd0, 1'b1, len, vrf, pfx}); end endtask
    task set_def; input [7:0] vrf; input [11:0] nh; tw(7, vrf, {112'd0, nh, 3'd0, 1'b1}); endtask
    localparam [127:0] L6 = {8'd128, 8'd127, 8'd124, 8'd120, 8'd112, 8'd96, 8'd80, 8'd64, 8'd60, 8'd56, 8'd52, 8'd48, 8'd44, 8'd40, 8'd36, 8'd32};
    function [63:0] key6; input [7:0] len; input [7:0] vrf; input [127:0] p; reg [63:0] f; begin f = p[127:64] ^ p[63:0]; key6 = {len, vrf, f[47:0] ^ {f[63:48], 32'd0}}; end endfunction
    task set_route6; input [7:0] vrf; input [127:0] pfx; input [7:0] len; input [11:0] nh; reg [31:0] h; integer g, gi;
        begin gi = -1; for (g = 0; g < 16; g = g + 1) if (L6[8*g +: 8] == len) gi = g;
              if (gi < 0) begin $display("unsupported v6 length %0d", len); $finish; end
              h = crc32_8b(key6(len, vrf, pfx)); tw(9, 0, pfx); tw(10, {2'd0, gi[4:0], h[8:0]}, {96'd0, nh, 3'd0, 1'b1, len, vrf}); end endtask
    task set_def6; input [7:0] vrf; input [11:0] nh; tw(11, vrf, {112'd0, nh, 3'd0, 1'b1}); endtask
    task set_acl; input [4:0] rule; input [2:0] sides; input [1:0] ver; input [127:0] sv; input [127:0] sm; input [127:0] dv; input [127:0] dm;
                  input [7:0] pv; input [7:0] pm; input [15:0] spv; input [15:0] spm; input [15:0] dpv; input [15:0] dpm; input [23:0] vv; input [23:0] vm; input [1:0] action; input [7:0] idx; begin
        tw(13, {8'd0, rule, 3'd0}, sv); tw(13, {8'd0, rule, 3'd1}, sm); tw(13, {8'd0, rule, 3'd2}, dv); tw(13, {8'd0, rule, 3'd3}, dm);
        tw(13, {8'd0, rule, 3'd4}, {pv, pm, spv, spm, dpv, dpm, vv, vm}); tw(13, {8'd0, rule, 3'd5}, {102'd0, action, idx, 10'd0, ver, 1'b0, sides[2:1], 1'b1});
    end endtask
    task set_nh; input [11:0] idx; input [2:0] typ; input [11:0] vid; input [47:0] dmac; input [7:0] vtep; input [23:0] vni; tw(8, idx, {32'd0, vni, vtep, dmac, vid, 1'b0, typ}); endtask   // typ 4 = self
    // frames
    reg [7:0] fb [0:255]; integer flen;
    task eth; input [47:0] dst; input [47:0] src; input [11:0] vid; input [15:0] et; integer i; begin
        for (i = 0; i < 6; i = i + 1) begin fb[i] = dst[8*(5-i) +: 8]; fb[6+i] = src[8*(5-i) +: 8]; end
        flen = 12;
        if (vid != 0) begin fb[12] = 8'h81; fb[13] = 0; fb[14] = vid[11:8]; fb[15] = vid[7:0]; flen = 16; end
        fb[flen] = et[15:8]; fb[flen+1] = et[7:0]; flen = flen + 2;
    end endtask
    task ip4; input [31:0] dst; input [7:0] ttl; input [7:0] proto; input [15:0] plen; integer i; begin
        for (i = 0; i < 20; i = i + 1) fb[flen+i] = 0;
        fb[flen] = 8'h45; fb[flen+2] = (plen + 20) >> 8; fb[flen+3] = (plen + 20) & 255; fb[flen+8] = ttl; fb[flen+9] = proto;
        fb[flen+12] = 8'hC0; fb[flen+13] = 8'hA8; fb[flen+14] = 8'h51; fb[flen+15] = 8'h0A;
        for (i = 0; i < 4; i = i + 1) fb[flen+16+i] = dst[8*(3-i) +: 8];
        flen = flen + 20;
    end endtask
    task ip6; input [127:0] dst; input [7:0] hop; input [7:0] nxt; input [15:0] plen; integer i; begin
        for (i = 0; i < 40; i = i + 1) fb[flen+i] = 0;
        fb[flen] = 8'h60; fb[flen+4] = plen >> 8; fb[flen+5] = plen & 255; fb[flen+6] = nxt; fb[flen+7] = hop;
        fb[flen+8] = 8'h20; fb[flen+9] = 8'h01; fb[flen+10] = 8'h0D; fb[flen+11] = 8'hB8; fb[flen+12] = 8'h00; fb[flen+13] = 8'h81; fb[flen+23] = 8'h10;   // src 2001:db8:81::10
        for (i = 0; i < 16; i = i + 1) fb[flen+24+i] = dst[8*(15-i) +: 8];
        flen = flen + 40;
    end endtask
    task pad; input integer total; begin while (flen < total) begin fb[flen] = flen; flen = flen + 1; end end endtask
    task l4; input [15:0] sp; input [15:0] dp; begin fb[flen] = sp[15:8]; fb[flen+1] = sp[7:0]; fb[flen+2] = dp[15:8]; fb[flen+3] = dp[7:0]; flen = flen + 20; end endtask
    task arp; input [15:0] op; input [47:0] sha; input [31:0] spa; input [31:0] tpa; integer i; begin   // 28-byte ARP body (tha zero)
        fb[flen] = 0; fb[flen+1] = 1; fb[flen+2] = 8; fb[flen+3] = 0; fb[flen+4] = 6; fb[flen+5] = 4; fb[flen+6] = op[15:8]; fb[flen+7] = op[7:0];
        for (i = 0; i < 6; i = i + 1) begin fb[flen+8+i] = sha[8*(5-i) +: 8]; fb[flen+18+i] = 0; end
        for (i = 0; i < 4; i = i + 1) begin fb[flen+14+i] = spa[8*(3-i) +: 8]; fb[flen+24+i] = tpa[8*(3-i) +: 8]; end
        flen = flen + 28;
    end endtask
    task ns; input [127:0] tgt; integer i; begin                                                        // 32-byte neighbour solicitation
        for (i = 0; i < 8; i = i + 1) fb[flen+i] = 0;
        fb[flen] = 8'd135;
        for (i = 0; i < 16; i = i + 1) fb[flen+8+i] = tgt[8*(15-i) +: 8];
        fb[flen+24] = 1; fb[flen+25] = 1; for (i = 0; i < 6; i = i + 1) fb[flen+26+i] = MB1[8*(5-i) +: 8];
        flen = flen + 32;
    end endtask
    task vxlan; input [31:0] odst; input [15:0] dport; input [23:0] vni; input [47:0] idst; input [15:0] iet; integer i; begin
        eth(VTM, 48'h7CFE90B4B580, 0, 16'h0800); ip4(odst, 64, 17, 200);
        fb[flen] = 8'hC0; fb[flen+1] = 0; fb[flen+2] = dport[15:8]; fb[flen+3] = dport[7:0]; fb[flen+4] = 0; fb[flen+5] = 200; fb[flen+6] = 0; fb[flen+7] = 0; flen = flen + 8;
        fb[flen] = 8'h08; fb[flen+1] = 0; fb[flen+2] = 0; fb[flen+3] = 0; fb[flen+4] = vni[23:16]; fb[flen+5] = vni[15:8]; fb[flen+6] = vni[7:0]; fb[flen+7] = 0; flen = flen + 8;
        for (i = 0; i < 6; i = i + 1) begin fb[flen+i] = idst[8*(5-i) +: 8]; fb[flen+6+i] = 8'h11; end
        fb[flen+12] = iet[15:8]; fb[flen+13] = iet[7:0]; flen = flen + 14;
    end endtask
    // expectation queue: fx(13) = {flood list start, replicate} of the x copy, side, en_x, en_h, dx(172), dh(172) (len checked against flen)
    reg [5+13+1+1+1+172+172+16-1:0] expq [0:255]; integer eqw = 0, eqr_n = 0, eqr_q = 0; integer nerr = 0, nchk = 0;
    reg [12:0] xfx = 13'd0;                                                                       // expected fx of the next frame
    reg xm = 1'b0; reg [3:0] xsess = 4'd0;                                                        // expected mirror copy of the next frame
    function [171:0] D; input [3:0] act; input [11:0] vid; input [2:0] pcp; input [23:0] vni; input [47:0] dmac; input [31:0] rip; input [47:0] rmac; input dcp;
        D = {dcp, rmac, rip, dmac, vni, pcp, vid, act}; endfunction
    localparam [171:0] NONE = 172'd0;
    localparam [171:0] FLOOD = {1'b0, 48'd0, 32'd0, 48'd0, 24'd10100, 3'd0, 12'd0, 4'd5};        // VTEP IP/MAC come from the flood list (fw_repl)
    task send; input side; input ex; input eh; input [171:0] dx; input [171:0] dh; integer pos, m; begin
        pad(flen < 64 ? 64 : flen);
        expq[eqw] = {xm, xsess, xfx, side, ex, eh, dx, dh, flen[15:0]}; eqw = eqw + 1; xfx = 13'd0; xm = 1'b0; xsess = 4'd0;
        pos = 0; @(negedge clk); cur_side = side;
        while (pos < flen) begin
            iv = 1; isop = (pos == 0); ieop = (flen - pos <= 32); ilb = ieop ? flen - pos : 32; sb_esp = t_sb && ieop && !side;
            for (m = 0; m < 32; m = m + 1) id[8*m +: 8] = (pos + m < flen) ? fb[pos + m] : 8'h00;
            @(negedge clk); pos = pos + 32;
        end
        iv = 0; sb_esp = 0; repeat ($random & 3) @(negedge clk);
    end endtask
    integer ei;
    task check; input side; input ex; input eh; input [198:0] dx; input [198:0] dh; input [13:0] len; input em; input [198:0] dm; reg [5+13+1+1+1+172+172+16-1:0] e; begin
        // find the next expectation for this side
        ei = side ? eqr_n : eqr_q;
        while (ei < eqw && expq[ei][362] != side) ei = ei + 1;
        if (ei >= eqw) begin $display("unexpected frame on side %0d", side); nerr = nerr + 1; end
        else begin
            e = expq[ei]; nchk = nchk + 1;
            if (ex !== e[361] || eh !== e[360]) begin nerr = nerr + 1; $display("case %0d side %s: en_x %b/%b en_h %b/%b", ei, side ? "N" : "Q", ex, e[361], eh, e[360]); end
            if (ex && dx[171:0] !== e[359:188]) begin nerr = nerr + 1; $display("case %0d side %s: desc_x %h\n                    exp %h", ei, side ? "N" : "Q", dx[171:0], e[359:188]); end
            if (ex && dx[198:186] !== e[375:363]) begin nerr = nerr + 1; $display("case %0d side %s: fx %h exp %h", ei, side ? "N" : "Q", dx[198:186], e[375:363]); end
            if (eh && dh[171:0] !== e[187:16]) begin nerr = nerr + 1; $display("case %0d side %s: desc_h %h\n                    exp %h", ei, side ? "N" : "Q", dh[171:0], e[187:16]); end
            if ((ex || eh) && dx[185:172] !== e[13:0]) begin nerr = nerr + 1; $display("case %0d: len %0d exp %0d", ei, dx[185:172], e[15:0]); end
            if (em !== e[380]) begin nerr = nerr + 1; $display("case %0d side %s: en_m %b/%b", ei, side ? "N" : "Q", em, e[380]); end
            if (em && (dm[3:0] !== 4'd11 || dm[15:4] !== {8'd0, e[379:376]} || dm[171] !== !side || dm[185:172] !== e[13:0]))
                begin nerr = nerr + 1; $display("case %0d side %s: desc_m %h (sess exp %0d)", ei, side ? "N" : "Q", dm[185:0], e[379:376]); end
            if (side) eqr_n = ei + 1; else eqr_q = ei + 1;
        end
    end endtask
    always @(posedge clk) begin
        if (ovn && oeopn) check(1, enxn, enhn, dxn, dhn, dxn[185:172], emn, dmn);
        if (ovq && oeopq) check(0, enxq, enhq, dxq, dhq, dxq[185:172], emq, dmq);
    end
    initial begin
        repeat (3) @(negedge clk);
        set_vlan(100, 1, 0, 1, 12'd16, 1, 24'd10100, SVI100);                                  // flood list at 16
        set_vlan(200, 1, 0, 1, 0, 1, 24'd10200, SVI200);
        set_vtep(0, VTIP, VTM);
        set_mac(100, MA1, 1, 0, 0); set_mac(100, MB1, 0, 0, 100);
        set_nh(0, 0, 0, 0, 0, 0); set_nh(1, 1, 200, MC2, 0, 0); set_nh(2, 2, 0, MDD, 0, 24'd20001); set_nh(3, 3, 0, 0, 0, 0);
        set_route(1, 32'hC0A85200, 24, 1); set_route(1, 32'h0A000000, 8, 2); set_route(1, 32'h0A010000, 16, 3); set_def(1, 0);
        set_route(1, 32'hC0A8510A, 32, 1);   // the neighbour /32 of the test frames' source IP (activity)
        set_vni(24'd10100, 0, 100, 0); set_vni(24'd20001, 1, 0, 1);
        set_route6(1, 128'h20010DB8_00820000_00000000_00000000, 64, 1); set_route6(1, 128'h20010DB8_00050000_00000000_00000000, 48, 2);
        set_nh(4, 4, 0, 0, 0, 0);                                                                 // self: a local address of the SVI
        set_route6(1, 128'h20010DB8_00070000_00000000_00000000, 48, 3); set_route6(1, 128'h20010DB8_00810000_00000000_00000001, 128, 4);
        set_route6(1, 128'h20010DB8_00810000_00000000_00000010, 128, 1); set_def6(1, 0);
        repeat (4) @(negedge clk);
        // ---- N side (the Q instance sees the same frames but its expectations are queued separately: side bit) ----
        eth(MA1, MB1, 100, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40);           send(1, 1, 0, D(5, 0, 0, 24'd10100, 0, VTIP, VTM, 0), NONE);   // 0 L2 remote
        eth(MB1, MA1, 100, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40);           send(1, 0, 1, NONE, D(0, 0, 0, 0, 0, 0, 0, 0));                 // 1 L2 local reflect
        eth(48'h000000000099, MB1, 100, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40); xfx = {12'd16, 1'b1}; send(1, 1, 0, FLOOD, NONE);                 // 2 unknown -> flood (replicated)
        eth(48'hFFFFFFFFFFFF, MB1, 100, 16'h0806); pad(64);                   xfx = {12'd16, 1'b1}; send(1, 1, 1, FLOOD, D(3, 4000, 0, 0, 0, 0, 0, 0)); // 3 bcast
        eth(GW, MB1, 100, 16'h0800); ip4(32'hC0A85205, 64, 6, 40);            send(1, 0, 1, NONE, D(7, 200, 0, 0, MC2, 0, 0, 0));             // 4 route local
        eth(GW, MB1, 100, 16'h0800); ip4(32'h0A050505, 64, 6, 40);            send(1, 1, 0, D(8, 0, 0, 24'd20001, MDD, VTIP, VTM, 0), NONE);  // 5 route L3VNI
        eth(GW, MB1, 100, 16'h0800); ip4(32'h0A010203, 64, 6, 40);            send(1, 0, 0, NONE, NONE);                                       // 6 route drop
        eth(GW, MB1, 100, 16'h0800); ip4(SVI100, 64, 6, 40);                  send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));              // 7 to SVI -> punt
        eth(GW, MB1, 100, 16'h0800); ip4(32'h08080808, 64, 6, 40);            send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));              // 8 default -> punt
        eth(GW, MB1, 100, 16'h0800); ip4(32'hC0A85205, 1, 6, 40);             send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));              // 9 ttl 1
        eth(GW, MB1, 100, 16'h0806); pad(64);                                 send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));              // 10 ARP to gw
        eth(MB1, GW, 4000, 16'h8100); fb[flen] = 0; fb[flen+1] = 100; fb[flen+2] = 8; fb[flen+3] = 0; flen = flen + 4; pad(64);
                                                                              send(1, 0, 1, NONE, D(4, 0, 0, 0, 0, 0, 0, 0));                 // 11 inject inner
        eth(VTM, GW, 4000, 16'h0806); pad(64);                                send(1, 1, 0, D(4, 0, 0, 0, 0, 0, 0, 0), NONE);                 // 12 inject underlay
        eth(MA1, MB1, 300, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40);           send(1, 0, 0, NONE, NONE);                                       // 13 no VLAN
        eth(MA1, 48'h0000000000E5, 100, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40); send(1, 1, 0, D(5, 0, 0, 24'd10100, 0, VTIP, VTM, 0), NONE); // 13a unknown source -> learn
        eth(MA1, 48'h0000000000E5, 100, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40); send(1, 1, 0, D(5, 0, 0, 24'd10100, 0, VTIP, VTM, 0), NONE); // 13b same again -> filtered
        set_vlan(200, 1, 0, 0, 12'd0, 1, 24'd10200, SVI200);                                                                                  // VLAN 200 without flood list
        eth(48'h000000000099, MB1, 200, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40); send(1, 0, 0, NONE, NONE);                                  // 13j unknown, no flood -> dropped
        eth(48'hFFFFFFFFFFFF, MB1, 200, 16'h0806); pad(64);                      send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));          // 13k bcast, no flood -> punt copy only
        repeat (40) @(negedge clk); set_vlan(200, 1, 0, 1, 12'd0, 1, 24'd10200, SVI200);                                                    // after the lookups of 13j/13k
        // ---- IPv6 on the N side ----
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00820000_00000000_00000005, 64, 6, 40); send(1, 0, 1, NONE, D(7, 200, 0, 0, MC2, 0, 0, 0));  // 13c v6 route local (/64)
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00050000_00000000_00000005, 64, 6, 40); send(1, 1, 0, D(8, 0, 0, 24'd20001, MDD, VTIP, VTM, 0), NONE); // 13d v6 into the L3VNI (/48)
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00070000_00000000_00000005, 64, 6, 40); send(1, 0, 0, NONE, NONE);                            // 13e v6 route drop
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00810000_00000000_00000001, 64, 6, 40); send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 13f v6 to the SVI (/128 punt route)
        eth(GW, MB1, 100, 16'h86DD); ip6(128'hFE800000_00000000_00000000_00000001, 64, 6, 40); send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 13g v6 link-local -> punt
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00990000_00000000_00000001, 64, 6, 40); send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 13h v6 default -> punt
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00820000_00000000_00000005, 1, 6, 40);  send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 13i hop limit 1
        // ---- ARP / ND responder (N side) ----
        eth(48'hFFFFFFFFFFFF, MB1, 100, 16'h0806); arp(1, MB1, 32'hC0A8510A, SVI100);          send(1, 0, 1, NONE, D(10, 100, 0, 0, 0, 0, 0, 0));                   // 24 ARP request for the SVI -> answered
        eth(GW, MB1, 100, 16'h0806); arp(1, MB1, 32'hC0A8510A, SVI100);                        send(1, 0, 1, NONE, D(10, 100, 0, 0, 0, 0, 0, 0));                   // 25 unicast request (probe) -> answered
        eth(48'hFFFFFFFFFFFF, MB1, 100, 16'h0806); arp(1, MB1, 32'hC0A8510A, 32'hC0A85105);    xfx = {12'd16, 1'b1}; send(1, 1, 1, FLOOD, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 26 for another host -> flood + punt
        eth(48'hFFFFFFFFFFFF, MB1, 100, 16'h0806); arp(2, MB1, SVI100, SVI100);                xfx = {12'd16, 1'b1}; send(1, 1, 1, FLOOD, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 27 a reply, not a request
        eth(48'h3333FF000001, MB1, 100, 16'h86DD); ip6(128'hFF020000_00000000_00000001_FF000001, 255, 58, 32); ns(128'h20010DB8_00810000_00000000_00000001);
                                                                                                send(1, 0, 1, NONE, D(10, 100, 0, 0, 0, 0, 0, 0));                   // 28 NS for the SVI (self route) -> answered
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00810000_00000000_00000001, 255, 58, 32); ns(128'h20010DB8_00810000_00000000_00000001);
                                                                                                send(1, 0, 1, NONE, D(10, 100, 0, 0, 0, 0, 0, 0));                   // 29 unicast NS (NUD) -> answered
        eth(48'h3333FF000010, MB1, 100, 16'h86DD); ip6(128'hFF020000_00000000_00000001_FF000010, 255, 58, 32); ns(128'h20010DB8_00810000_00000000_00000010);
                                                                           xfx = {12'd16, 1'b1}; send(1, 1, 1, FLOOD, D(3, 4000, 0, 0, 0, 0, 0, 0));                 // 30 NS for a host (local route) -> flood + punt
        eth(48'h3333FF000001, MB1, 100, 16'h86DD); ip6(128'hFF020000_00000000_00000001_FF000001, 255, 58, 32); ns(128'h20010DB8_00810000_00000000_00000001);
        begin : dad integer i; for (i = 0; i < 16; i = i + 1) fb[18+8+i] = 0; end             xfx = {12'd16, 1'b1}; send(1, 1, 1, FLOOD, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 31 DAD (source ::) -> not answered
        repeat (40) @(negedge clk); resp_en = 0;                                                                                        // after the decisions of 28..31
        eth(48'hFFFFFFFFFFFF, MB1, 100, 16'h0806); arp(1, MB1, 32'hC0A8510A, SVI100);          xfx = {12'd16, 1'b1}; send(1, 1, 1, FLOOD, D(3, 4000, 0, 0, 0, 0, 0, 0));   // 32 responder off
        repeat (40) @(negedge clk); resp_en = 1;
        // ---- punt rate limit: bucket of 2, one token per 256 cycles (TB = 8) ----
        plim = {16'd2, 16'd1}; @(negedge clk); while (n.tick != 8'd8) @(negedge clk); repeat (512) @(negedge clk);                            // two refills: 2 tokens, next one ~240 cycles away
        eth(GW, MB1, 100, 16'h0800); ip4(SVI100, 64, 6, 40);                  send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));              // 33 punt (token)
        eth(GW, MB1, 100, 16'h0800); ip4(SVI100, 64, 6, 40);                  send(1, 0, 1, NONE, D(3, 4000, 0, 0, 0, 0, 0, 0));              // 34 punt (token)
        eth(GW, MB1, 100, 16'h0800); ip4(SVI100, 64, 6, 40);                  send(1, 0, 0, NONE, NONE);                                       // 35 bucket empty -> dropped
        eth(48'hFFFFFFFFFFFF, MB1, 100, 16'h0806); pad(64);                   xfx = {12'd16, 1'b1}; send(1, 1, 0, FLOOD, NONE);               // 36 BUM: flood copy stays, punt copy dropped
        repeat (40) @(negedge clk); plim = 0;
        // ---- Q side ----
        vxlan(MYIP, 4789, 24'd10100, MB1, 16'h0800); ip4(32'hC0A85105, 64, 6, 40); send(0, 1, 0, D(6, 100, 0, 0, 0, 0, 0, 0), NONE);          // 14 decap to vlan
        vxlan(MYIP, 4789, 24'd10100, MA1, 16'h0800); ip4(32'hC0A85105, 64, 6, 40); send(0, 0, 0, NONE, NONE);                                 // 15 split horizon
        vxlan(MYIP, 4789, 24'd10100, GW, 16'h0800); ip4(32'hC0A85205, 64, 6, 40);  send(0, 1, 0, D(7, 200, 0, 0, MC2, 0, 0, 1), NONE);        // 16 decap+route
        vxlan(MYIP, 4789, 24'd10100, GW, 16'h0800); ip4(SVI100, 64, 6, 40);        send(0, 1, 0, D(9, 100, 0, 0, 0, 0, 0, 0), NONE);          // 17 to SVI
        vxlan(MYIP, 4789, 24'd20001, GW, 16'h0800); ip4(32'hC0A85207, 64, 6, 40);  send(0, 1, 0, D(7, 200, 0, 0, MC2, 0, 0, 1), NONE);        // 18 L3VNI local
        vxlan(MYIP, 4789, 24'd20001, GW, 16'h0800); ip4(32'h0A050505, 64, 6, 40);  send(0, 1, 0, D(3, 4000, 0, 0, 0, 0, 0, 0), NONE);         // 19 L3VNI remote -> raw punt
        vxlan(MYIP, 4789, 24'd99, MB1, 16'h0800); ip4(32'hC0A85105, 64, 6, 40);    send(0, 0, 0, NONE, NONE);                                 // 20 unknown VNI
        eth(48'hFFFFFFFFFFFF, VTM, 0, 16'h0806); pad(64);                          send(0, 1, 0, D(3, 4000, 0, 0, 0, 0, 0, 0), NONE);         // 21 ARP underlay
        vxlan(32'hC0A85A09, 4789, 24'd10100, MB1, 16'h0800); ip4(32'hC0A85105, 64, 6, 40); send(0, 1, 0, D(3, 4000, 0, 0, 0, 0, 0, 0), NONE); // 22 other VTEP
        vxlan(MYIP, 4789, 24'd10100, 48'hFFFFFFFFFFFF, 16'h0806); pad(100);       send(0, 1, 0, D(6, 100, 0, 0, 0, 0, 0, 0), NONE);           // 23 bcast from fabric
        vxlan(MYIP, 4789, 24'd10100, MB1, 16'h0806); arp(2, 48'h0000000000F2, 32'hC0A85102, 32'hC0A8510A);  send(0, 1, 0, D(6, 100, 0, 0, 0, 0, 0, 0), NONE);   // 23z 92-byte ARP reply from fabric (3 words, launch at eop)
        vxlan(MYIP, 4789, 24'd20001, GW, 16'h86DD); ip6(128'h20010DB8_00820000_00000000_00000007, 64, 6, 40); send(0, 1, 0, D(7, 200, 0, 0, MC2, 0, 0, 1), NONE); // 23a L3VNI v6 local
        vxlan(MYIP, 4789, 24'd20001, GW, 16'h86DD); ip6(128'h20010DB8_00050000_00000000_00000005, 64, 6, 40); send(0, 1, 0, D(3, 4000, 0, 0, 0, 0, 0, 0), NONE);  // 23b L3VNI v6 remote -> raw punt
        vxlan(MYIP, 4789, 24'd10100, GW, 16'h86DD); ip6(128'h20010DB8_00820000_00000000_00000005, 64, 6, 40); send(0, 1, 0, D(7, 200, 0, 0, MC2, 0, 0, 1), NONE); // 23c L2VNI inner v6 to gw -> route
        vxlan(MYIP, 4789, 24'd10100, GW, 16'h86DD); ip6(128'h20010DB8_00810000_00000000_00000001, 64, 6, 40); send(0, 1, 0, D(9, 100, 0, 0, 0, 0, 0, 0), NONE);   // 23d L2VNI inner v6 to the SVI -> act 9 punt
        // ---- mirror ACL: rules written late so that the earlier cases are unaffected ----
        set_acl(0, 3'b010, 2'd0, 0, 0, {96'd0, 32'hC0A85200}, {96'd0, 32'hFFFFFF00}, 8'd6, 8'hFF, 0, 0, 16'd5201, 16'hFFFF, 24'd100, 24'hFFFFFF, 2'd0, 8'd3);     // from the NIC, VLAN 100, TCP to 192.168.82.0/24:5201 -> mirror 3
        set_acl(1, 3'b100, 2'd1, {96'd0, 32'hC0A85100}, {96'd0, 32'hFFFFFF00}, 0, 0, 0, 0, 0, 0, 0, 0, 24'd10100, 24'hFFFFFF, 2'd0, 8'd5);                        // from the fabric, VNI 10100, inner IPv4 from 192.168.81.0/24 -> mirror 5
        set_acl(2, 3'b010, 2'd2, 0, 0, 128'h20010DB8_00050000_00000000_00000000, 128'hFFFFFFFF_FFFF0000_00000000_00000000, 0, 0, 0, 0, 0, 0, 0, 0, 2'd0, 8'd7);   // from the NIC, IPv6 to 2001:db8:5::/48 -> mirror 7
        set_acl(3, 3'b010, 2'd1, 0, 0, {96'd0, 32'h0A050000}, {96'd0, 32'hFFFF0000}, 0, 0, 0, 0, 0, 0, 0, 0, 2'd1, 8'd9);                                          // from the NIC, IPv4 to 10.5.0.0/16 -> encrypt with SA 9
        repeat (4) @(negedge clk);
        eth(GW, MB1, 100, 16'h0800); ip4(32'hC0A85205, 64, 6, 40); l4(16'd1234, 16'd5201); xm = 1; xsess = 3; send(1, 0, 1, NONE, D(7, 200, 0, 0, MC2, 0, 0, 0));   // 37 routed + mirrored
        eth(GW, MB1, 100, 16'h0800); ip4(32'hC0A85205, 64, 6, 40); l4(16'd1234, 16'd80);                   send(1, 0, 1, NONE, D(7, 200, 0, 0, MC2, 0, 0, 0));   // 38 other port: not mirrored
        eth(GW, MB1, 100, 16'h86DD); ip6(128'h20010DB8_00050000_00000000_00000005, 64, 6, 40); l4(1, 2); xm = 1; xsess = 7; send(1, 1, 0, D(8, 0, 0, 24'd20001, MDD, VTIP, VTM, 0), NONE);  // 39 v6 into the L3VNI + mirrored
        eth(MA1, MB1, 100, 16'h0800); ip4(32'hC0A85205, 64, 17, 40); l4(16'd1, 16'd5201);                  send(1, 1, 0, D(5, 0, 0, 24'd10100, 0, VTIP, VTM, 0), NONE);   // 40 UDP: not mirrored
        vxlan(MYIP, 4789, 24'd10100, MB1, 16'h0800); ip4(32'hC0A85105, 64, 6, 40); xm = 1; xsess = 5;     send(0, 1, 0, D(6, 100, 0, 0, 0, 0, 0, 0), NONE);              // 41 fabric: decap + mirrored (dcp)
        eth(GW, MB1, 100, 16'h0800); ip4(32'h0A050505, 64, 6, 40);                                       send(1, 1, 0, D(8, 12'h809, 0, 24'd20001, MDD, VTIP, VTM, 0), NONE);   // 42 route into the L3VNI, encrypt with SA 9
        t_sb = 1; sb_nh = 8'd6; sb_pad = 2'd3;
        vxlan(MYIP, 4789, 24'd10100, 48'h000000000077, 16'h0800); ip4(32'hC0A85105, 64, 50, 40); xm = 1; xsess = 5; send(0, 1, 0, D(6, 100, 0, 0, {37'd0, 1'b1, 8'd6, 2'd3}, 0, 0, 0), NONE);   // 43 decrypted frame: pop fields in dmac (inner src .81.10 -> rule 1 mirrors it too)
        vxlan(MYIP, 4789, 24'd20001, GW, 16'h0800); ip4(32'hC0A85207, 64, 50, 40);                       send(0, 1, 0, D(7, 200, 0, 0, MC2, {21'd0, 1'b1, 8'd6, 2'd3}, 0, 1), NONE);  // 44 decrypted, routed locally: pop fields in rip
        t_sb = 0;
        repeat (60) @(negedge clk);
        fwd_en = 0; eth(MA1, MB1, 100, 16'h0800); ip4(32'h0A0A0A0A, 64, 6, 40); send(1, 1, 0, D(0, 0, 0, 0, 0, 0, 0, 0), NONE); send(0, 1, 0, D(0, 0, 0, 0, 0, 0, 0, 0), NONE);
        repeat (60) @(negedge clk);
        // ---- activity bitmaps and learn FIFO (N side) ----
        begin : act
            reg [31:0] h; reg [11:0] slot; reg [8:0] islot;
            h = crc32_8b({MB1, 4'd0, 12'd100}); slot = {1'b0, h[10:0]};
            act_addr = slot[11:5]; @(negedge clk); act_cap = ~act_cap; repeat (6) @(negedge clk);
            if (act_q !== (32'd1 << slot[4:0])) begin nerr = nerr + 1; $display("MAC activity word %h exp bit %0d", act_q, slot[4:0]); end
            act_cap = ~act_cap; repeat (6) @(negedge clk);
            if (act_q !== 32'd0) begin nerr = nerr + 1; $display("MAC activity not cleared: %h", act_q); end
            h = crc32_8b({16'd0, 8'd32, 8'd1, 32'hC0A8510A}); islot = h[8:0];
            act_addr = 8'd128 | islot[8:5]; @(negedge clk); act_cap = ~act_cap; repeat (6) @(negedge clk);
            if (act_q !== (32'd1 << islot[4:0])) begin nerr = nerr + 1; $display("IP activity word %h exp bit %0d", act_q, islot[4:0]); end
            h = crc32_8b(key6(8'd128, 8'd1, 128'h20010DB8_00810000_00000000_00000010)); islot = h[8:0];
            act_addr = 8'd144 | islot[8:5]; @(negedge clk); act_cap = ~act_cap; repeat (6) @(negedge clk);
            if (act_q !== (32'd1 << islot[4:0])) begin nerr = nerr + 1; $display("IPv6 activity word %h exp bit %0d", act_q, islot[4:0]); end
            if (learn_q !== {1'b1, 3'd0, 12'd100, MA1}) begin nerr = nerr + 1; $display("learn 1: %h", learn_q); end
            learn_pop = ~learn_pop; repeat (6) @(negedge clk);
            if (learn_q !== {1'b1, 3'd0, 12'd100, 48'h0000000000E5}) begin nerr = nerr + 1; $display("learn 2: %h", learn_q); end
            learn_pop = ~learn_pop; repeat (6) @(negedge clk);
            if (learn_q !== {1'b1, 3'd0, 12'd200, MB1}) begin nerr = nerr + 1; $display("learn 3: %h", learn_q); end             // MB1 is unknown in VLAN 200 (13j/13k)
            learn_pop = ~learn_pop; repeat (6) @(negedge clk);
            if (learn_q[63] !== 1'b0) begin nerr = nerr + 1; $display("learn FIFO not empty: %h", learn_q); end
            if (cn[8][15:8] !== 8'd0) begin nerr = nerr + 1; $display("learn drops %0d", cn[8][15:8]); end
            if (cn[9] !== 32'd4) begin nerr = nerr + 1; $display("answered %0d (exp 4)", cn[9]); end
            if (cn[10] !== 32'd2) begin nerr = nerr + 1; $display("rate limited %0d (exp 2)", cn[10]); end
            if (cn[11] !== 32'd2 || cq[11] !== 32'd2) begin nerr = nerr + 1; $display("mirrored N %0d Q %0d (exp 2 / 2)", cn[11], cq[11]); end
        end
        $display("checked %0d errors %0d | N: punt %0d inject %0d flood %0d l2 %0d l3 %0d drop %0d dcp %0d miss %0d under %0d", nchk, nerr, cn[0], cn[1], cn[2], cn[3], cn[4], cn[5], cn[6], cn[7], cn[8] >> 16);
        $display("Q: punt %0d inject %0d flood %0d l2 %0d l3 %0d drop %0d dcp %0d miss %0d under %0d", cq[0], cq[1], cq[2], cq[3], cq[4], cq[5], cq[6], cq[7], cq[8] >> 16);
        if (nerr == 0 && nchk == 63) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
