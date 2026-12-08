// Frame editor on the transmit side: output = A ++ input[k:], where A (up to 128 bytes) is built from the frame's first
// words and the descriptor, per action. Input words are pulled (irdy) only when needed and output words are offered
// with a valid/ready handshake, so the editor stalls instead of overflowing. The frame length is known in advance from
// the descriptor, which makes the length fields and IP checksum of a VXLAN header possible in the first output word.
// Actions:
//   0 pass            1 drop             2 swap outer TCI (untagged: push)      3 push tag       4 pop tag (untagged: pass)
//   5 VXLAN encap (outer tag stripped; VNI, remote IP and outer dst MAC from the descriptor)
//   6 VXLAN decap + push tag vid                 9 VXLAN decap + push control tag + tag vid (punt of a decapsulated frame)
//   7 route to a local VLAN: dst MAC := dmac, src MAC := rt_mac, TTL/hop limit - 1, IPv4 checksum fixed, tag vid (0 = none)
//   8 route into an L3VNI: same rewrite, no tag, then VXLAN encap (vni, rip, rmac)
//   10 answer the ARP request / neighbour solicitation in the frame: ARP reply (sender rt_mac / requested IP) or neighbour
//      advertisement (from the target, R+S+O, target link-layer option) to the requester; nothing of the input is kept
//   ESP (RFC 4106 transport mode inside the L3VNI): action 8 with vid[11] set (vid[7:0] = SA) inserts the ESP header {SPI,
//      seq} and the 8-byte IV (= 64-bit seq) after the inner IP header, sets protocol 50 and the IP length for trailer and ICV,
//      and hands the encryption engine behind the editor its command with the first output word (oc_*: SA, plaintext offset,
//      frame length, next header, seq, SPI, salt); the per-SA {salt, spi, seq} live in table 15 item 16, seq increments here.
//      Actions 6, 7, 9 with the pop fields set ({pop, nh[7:0], pad[1:0]} in dmac[10:0], for 7 in rip[10:0]) remove the 16
//      bytes after the inner IP header and the pad+2 trailer bytes (the ICV was already stripped by the decryption engine),
//      restore the protocol and fix the length and checksum.
//   11 mirror: VXLAN (session's VTEP, mirror L3VNI) + Ethernet (session's router MAC, from rt_mac) + IPv4 or IPv6 (session's
//      GRE addresses, proto / next header 47) + GRE 0x6558 in front of the frame (dcp: in front of the decapsulated inner
//      frame). The session (descriptor vid[3:0]) comes from table 14 (4 words per session, index {session[5:2], word[1:0]}):
//      word 0 {GRE dst IPv4[127:96], GRE src IPv4[95:64], VTEP IP[63:32], VNI[31:8], [0] IPv6 carrier}, word 1 {router
//      MAC[127:80], VTEP MAC[79:32], [8:1] SA, [0] encrypt}, word 2 GRE src IPv6, word 3 GRE dst IPv6; written in this clock
//      domain (tw_*). With the encrypt flag the carrier gets protocol 50 and an ESP header + IV (the session's SA) between the
//      IP header and GRE, and the encryption engine behind the editor protects GRE + frame (next header 47).
// dcp: the input frame is VXLAN-encapsulated (inner Ethernet at 50, inner IP header at 64) - for actions 7 and 8.
// Descriptor (valid with the sop word): {len, dcp, rmac, rip, dmac, vni, pcp, vid, act}.
module frame_edit (
    input  wire         clk, clr,
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    input  wire [185:0] idesc,
    output wire         irdy,
    input  wire [47:0]  my_mac,                     // outer source MAC (underlay)
    input  wire [47:0]  rt_mac,                     // router MAC written as source of routed frames (anycast gateway MAC)
    input  wire [31:0]  my_ip,                      // local VTEP IP
    input  wire [11:0]  ctl_vid,
    input  wire [2:0]   ctl_pcp,
    input  wire         tw_we,                      // mirror session table (table 14)
    input  wire [3:0]   tw_sel,
    input  wire [15:0]  tw_addr,
    input  wire [127:0] tw_data,
    output reg          ov = 1'b0, osop = 1'b0, oeop = 1'b0, oerr = 1'b0,
    output reg  [5:0]   olb = 6'd0,
    output reg  [255:0] od = 256'd0,
    input  wire         ordy,
    output reg          oc_esp = 1'b0,              // command for the encryption engine, valid with the first output word
    output reg  [7:0]   oc_sa = 8'd0, oc_nh = 8'd0,
    output reg  [13:0]  oc_p = 14'd0, oc_len = 14'd0,
    output reg  [63:0]  oc_seq = 64'd0,
    output reg  [31:0]  oc_spi = 32'd0, oc_salt = 32'd0,
    output wire [31:0]  n_frames, n_drop, n_encap, n_decap
);
    // ---------------- descriptor ----------------
    wire [3:0]  d_act  = idesc[3:0];
    wire [11:0] d_vid  = idesc[15:4];
    wire [2:0]  d_pcp  = idesc[18:16];
    wire [23:0] d_vni  = idesc[42:19];
    wire [47:0] d_dmac = idesc[90:43];
    wire [31:0] d_rip  = idesc[122:91];
    wire [47:0] d_rmac = idesc[170:123];
    wire        d_dcp  = idesc[171];
    wire [13:0] d_len  = idesc[185:172];
    // ---------------- input side: 4-word ring buffer indexed by absolute input word number ----------------
    reg  [255:0] buf0 = 0, buf1 = 0, buf2 = 0, buf3 = 0;
    reg  [15:0]  in_cnt = 16'd0;                     // words of this frame pulled so far (= index of the next word)
    reg          in_done = 1'b0, in_err = 1'b0;
    reg  [15:0]  in_len = 16'd0;
    reg  [3:0]   act = 4'd0;
    reg  [11:0]  vid = 12'd0;
    reg  [2:0]   pcp = 3'd0;
    reg  [23:0]  vni = 24'd0;
    reg  [47:0]  dmac = 48'd0, rmac = 48'd0;
    reg  [31:0]  rip = 32'd0;
    reg          dcp = 1'b0;
    reg          active = 1'b0;
    reg  [15:0]  out_pos = 16'd0;                    // byte offset in the output stream of the next output word
    reg  [15:0]  in_base = 16'd0;                    // lowest absolute input word still needed
    reg  [15:0]  in_lim = 16'd4;                     // = in_base + 4: the ring holds words in_base .. in_lim-1
    reg          in_lt = 1'b1;                       // registered: in_cnt < in_lim
    reg  [7:0]   alen = 8'd0;                        // bytes in A
    reg  [7:0]   kskip = 8'd0;                       // input bytes skipped
    reg  [1023:0] A = 1024'd0;
    reg          a_ready = 1'b0;
    reg  [31:0]  cf = 0, cd = 0, ce = 0, cx = 0;
    reg  [2:0]   sync_clr = 3'd0;
    // ---------------- output window control (all registered; updated when A is built and on every fire) ----------------
    reg  [15:0]  out_len = 16'd0;
    reg signed [17:0] b_lo = 18'sd0;                 // input byte offset of output byte out_pos
    reg signed [17:0] w_hi = 18'sd0;                 // highest input word needed for the current output word
    reg          is_last = 1'b0;
    reg  [31:0]  amask = 32'd0;                      // output bytes taken from A
    wire [5:0]   last_lb = out_len[4:0] == 5'd0 ? 6'd32 : {1'b0, out_len[4:0]};
    wire signed [17:0] w_lo = b_lo >>> 5;
    wire               need_in = (b_lo + 18'sd31 >= 0);
    wire               have_in = !need_in || in_done || ($signed({2'b0, in_cnt}) > w_hi);
    wire   want_more = active && !in_done && ((act == 4'd1 || act == 4'd10) || (in_lt && (a_ready || in_cnt < 16'd4)));   // drop / answer: sink the input
    assign irdy = !active ? 1'b1 : want_more;
    function [31:0] mask_at; input [15:0] pos; input [7:0] al; integer j; begin for (j = 0; j < 32; j = j + 1) mask_at[j] = (pos + j < {8'd0, al}); end endfunction
    // ---------------- window selection ----------------
    wire [4:0]   sh = b_lo[4:0];
    wire [1:0]   wa_slot = w_lo[1:0], wb_slot = w_lo[1:0] + 2'd1;
    wire [255:0] wa = (w_lo < 0) ? 256'd0 : (wa_slot == 2'd0 ? buf0 : wa_slot == 2'd1 ? buf1 : wa_slot == 2'd2 ? buf2 : buf3);
    wire [255:0] wb = (wb_slot == 2'd0 ? buf0 : wb_slot == 2'd1 ? buf1 : wb_slot == 2'd2 ? buf2 : buf3);
    wire [511:0] win = {wb, wa};
    wire [255:0] shifted = win[8*sh +: 256];
    wire [255:0] Aw = A[256*out_pos[6:5] +: 256];
    reg  [255:0] outw;
    integer j;
    always @* for (j = 0; j < 32; j = j + 1) outw[8*j +: 8] = amask[j] ? Aw[8*j +: 8] : shifted[8*j +: 8];
    // ---------------- head builder: three pipelined stages once the needed words are in ----------------
    wire [1023:0] H = {buf3, buf2, buf1, buf0};
    wire         tag0 = (buf0[8*12 +: 16] == 16'h0081);
    wire [31:0]  tag  = {vid[7:0], pcp, 1'b0, vid[11:8], 8'h00, 8'h81};
    wire [31:0]  ctag = {ctl_vid[7:0], ctl_pcp, 1'b0, ctl_vid[11:8], 8'h00, 8'h81};
    // ESP: encrypt (act 8, vid[11]) / pop (acts 6, 7, 9 with the pop fields set)
    wire         enc = (act == 4'd8) && vid[11];
    wire [10:0]  popf = (act == 4'd7) ? rip[10:0] : dmac[10:0];
    wire         pop = (act == 4'd6 || act == 4'd7 || act == 4'd9) && popf[10];
    wire [7:0]   pnh = popf[9:2]; wire [1:0] ppad = popf[1:0];
    wire [127:0] q_esa;                              // per-SA {salt[127:96], spi[95:64], seq[63:0]}, read with the frame's SA from its start
    wire         esa_wb;                             // seq write-back
    reg  [31:0]  esalt_r = 0, espi_r = 0; reg [63:0] eseq_r = 0;
    wire         esa_hw = tw_we && tw_sel == 4'd15 && tw_addr[4:0] == 5'd16;
    wire [7:0]   l3_off = (dcp || pop) ? 8'd64 : (tag0 ? 8'd18 : 8'd14);     // input offset of the IP header for routing actions
    wire [15:0]  etype  = H[8*(l3_off - 8'd2) +: 16];
    wire         is_v6  = (etype == 16'hDD86);
    wire [319:0] iph_in = H[8*l3_off +: 320];
    wire [7:0]   iplen = is_v6 ? 8'd40 : 8'd20;
    // words needed before the head is built: the VXLAN source-port entropy reads the encapsulated L4 ports (word 1, or words 2/3
    // behind a decapsulated frame), so encapsulating actions wait for them (every frame has at least two words)
    wire [2:0]   need_words = pop ? 3'd4 : (act <= 4'd4) ? 3'd1 : (act == 4'd5) ? 3'd2 : (act == 4'd11) ? (dcp ? 3'd4 : 3'd2) : (act == 4'd6 || act == 4'd9) ? 3'd2 : (act == 4'd10) ? (is_v6 ? 3'd3 : 3'd2) : dcp ? (is_v6 ? 3'd4 : 3'd3) : 3'd2;
    wire [15:0]  pay = in_len - {8'd0, l3_off} - {8'd0, iplen};                       // bytes after the IP header
    wire [1:0]   epad = 2'd0 - (pay[1:0] + 2'd2);                                      // ESP pad so that payload + pad + 2 is a multiple of 4
    wire [15:0]  esp_extra = {14'd0, epad} + 16'd34;                                   // ESP header + IV, trailer, ICV
    wire [15:0]  pay11 = in_len - (dcp ? 16'd50 : 16'd0) + 16'd4;                      // encrypted mirror: GRE + frame
    wire [1:0]   epad11 = 2'd0 - (pay11[1:0] + 2'd2);
    wire [15:0]  esp_extra11 = {14'd0, epad11} + 16'd34;
    // mirror session table, read by the descriptor's session from the frame start on (q valid from H1)
    wire [127:0] q_s0, q_s1, q_s2, q_s3;
    sdp_ram #(128, 4) r_s0 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd0), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s0));
    sdp_ram #(128, 4) r_s1 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd1), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s1));
    sdp_ram #(128, 4) r_s2 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd2), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s2));
    sdp_ram #(128, 4) r_s3 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd3), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s3));
    wire [31:0]  s_gdip = q_s0[127:96], s_gsip = q_s0[95:64], s_vtep_ip = q_s0[63:32]; wire [23:0] s_vni = q_s0[31:8]; wire s_v6 = q_s0[0];
    wire [47:0]  s_rmac = q_s1[127:80], s_vtep_mac = q_s1[79:32]; wire [7:0] s_sa = q_s1[8:1]; wire s_enc = q_s1[0];
    wire [127:0] s_gsip6 = q_s2, s_gdip6 = q_s3;
    wire         enc11 = (act == 4'd11) && s_enc;                     // encrypted mirror (valid from the cycle after the frame start)
    reg          enc11_r = 0; reg [7:0] gsa_r = 0;                    // registered at H1
    wire [7:0]   esa_rd = (act == 4'd11) ? s_sa : vid[7:0];
    sdp_ram #(128, 8) r_esa (.clk(clk), .we(esa_hw || esa_wb), .waddr(esa_hw ? tw_addr[12:5] : (enc11_r ? gsa_r : vid[7:0])), .wdata(esa_hw ? tw_data : {esalt_r, espi_r, eseq_r + 64'd1}), .raddr(esa_rd), .q(q_esa));
    wire [31:0]  rip_e = (act == 4'd11) ? s_vtep_ip : rip;             // outer destination used by the checksum at H2
    wire         head_words_in = in_done || (in_cnt >= {13'd0, need_words});
    // H1
    reg          h1 = 1'b0, h2 = 1'b0, h2b = 1'b0, h3 = 1'b0;
    reg          tag0_r = 0, v6_r = 0; reg [7:0] l3_r = 0, iplen_r = 0; reg [15:0] etype_r = 0; reg [319:0] iph_r = 0;
    reg  [127:0] ns_tgt_r = 0;                       // ICMPv6 target of a neighbour solicitation (IP header + 48)
    reg  [15:0]  inner_len_r = 0, esp_extra_r = 0; reg [15:0] ietype_r = 0; reg [7:0] onh_r = 0;
    reg  [95:0]  eth_r = 0, inner_macs_r = 0;
    wire [15:0]  inner_len = (act == 4'd5) ? in_len - (tag0 ? 16'd4 : 16'd0) : (act == 4'd11) ? in_len - (dcp ? 16'd50 : 16'd0) + (s_v6 ? 16'd58 : 16'd38) + (s_enc ? esp_extra11 : 16'd0) : in_len - {8'd0, l3_off} + 16'd14 + (enc ? esp_extra : 16'd0);
    // H2: the inner length from the fields registered at H1 (buf0 -> tag -> IP offset -> adders was the longest NIC-side path);
    // the header checksums that need it move to H2b
    wire [15:0]  pay_h2 = in_len - {8'd0, l3_r} - {8'd0, iplen_r};
    wire [1:0]   epad_h2 = 2'd0 - (pay_h2[1:0] + 2'd2);
    wire [15:0]  inner_len_h2 = (act == 4'd5) ? in_len - (tag0_r ? 16'd4 : 16'd0) : (act == 4'd11) ? in_len - (dcp ? 16'd50 : 16'd0) + (s_v6 ? 16'd58 : 16'd38) + (s_enc ? esp_extra11 : 16'd0) : in_len - {8'd0, l3_r} + 16'd14 + (enc ? {14'd0, epad_h2} + 16'd34 : 16'd0);
    // H2 (+ H2b for the neighbour advertisement checksum: partial sums, then their total, folded in H3)
    reg  [15:0]  ip_len_r = 0, udp_len_r = 0; reg [19:0] csum1_r = 0; reg [19:0] hsum_r = 0; reg [319:0] iph_out_r = 0;
    function [19:0] hsum; input [319:0] h; integer i; begin hsum = 20'd0; for (i = 0; i < 10; i = i + 1) if (i != 5) hsum = hsum + {h[16*i +: 8], h[16*i+8 +: 8]}; end endfunction   // IPv4 header words, checksum field excluded
    reg  [19:0]  s_tgt_r = 0, s_src_r = 0; reg [20:0] tot_r = 0;
    reg  [19:0]  csumg1_r = 0; reg [15:0] totg_r = 0; reg [31:0] gsip_r = 0, gdip_r = 0; reg [47:0] rmac_g_r = 0;   // GRE carrier (act 11)
    reg          gv6_r = 0; reg [127:0] gsip6_r = 0, gdip6_r = 0;                                                        // IPv6 carrier
    function [127:0] rev16; input [127:0] x; integer i; begin for (i = 0; i < 16; i = i + 1) rev16[8*i +: 8] = x[8*(15-i) +: 8]; end endfunction
    function [19:0] sum8w; input [127:0] f; integer i; begin sum8w = 20'd0; for (i = 0; i < 8; i = i + 1) sum8w = sum8w + {f[16*i +: 8], f[16*i+8 +: 8]}; end endfunction
    wire [19:0]  s_mc = rt_mac[47:32] + rt_mac[31:16] + rt_mac[15:0] + 20'h16A5B;     // option MAC + constants: 0x0020 len, 0x003A next, 0x8800 type, 0xE000 flags, 0x0201 option
    // H3 wires
    wire [16:0]  csum2 = csum1_r[15:0] + csum1_r[19:16];
    wire [15:0]  csum  = ~(csum2[15:0] + csum2[16]);
    // VXLAN source port = 0xC000 | 14-bit fold of the encapsulated frame's IP addresses and L4 ports (RFC 7348: flow entropy
    // for ECMP and receive-side scaling); registered at H1 from the frame words (l3_off = the encapsulated IP header)
    reg  [15:0]  sport = 16'hC000;
    function [15:0] fold16; input [319:0] h; integer i; begin fold16 = 16'd0; for (i = 0; i < 20; i = i + 1) fold16 = fold16 ^ h[16*i +: 16]; end endfunction
    wire [319:0] ent_v4 = {256'd0, H[8*(l3_off + 8'd20) +: 32], H[8*(l3_off + 8'd12) +: 32]};                       // src, dst, ports
    wire [319:0] ent_v6 = {H[8*(l3_off + 8'd40) +: 32], 32'd0, H[8*(l3_off + 8'd8) +: 256]};
    wire [15:0]  ent = fold16(is_v6 ? ent_v6 : ent_v4);
    wire [399:0] vxh = {8'd0, vni[7:0], vni[15:8], vni[23:16], 8'd0, 8'd0, 8'd0, 8'h08,
                        16'd0, udp_len_r[7:0], udp_len_r[15:8], 8'hB5, 8'h12, sport[7:0], sport[15:8],
                        rip[7:0], rip[15:8], rip[23:16], rip[31:24], my_ip[7:0], my_ip[15:8], my_ip[23:16], my_ip[31:24],
                        csum[7:0], csum[15:8], 8'h11, 8'd64, 8'h00, 8'h40, 8'h00, 8'h00, ip_len_r[7:0], ip_len_r[15:8], 8'h00, 8'h45,
                        8'h00, 8'h08, my_mac[7:0], my_mac[15:8], my_mac[23:16], my_mac[31:24], my_mac[39:32], my_mac[47:40],
                        rmac[7:0], rmac[15:8], rmac[23:16], rmac[31:24], rmac[39:32], rmac[47:40]};
    wire [47:0]  rt_mac_w = {rt_mac[7:0], rt_mac[15:8], rt_mac[23:16], rt_mac[31:24], rt_mac[39:32], rt_mac[47:40]};
    // mirror: inner Ethernet to the target's leaf, IPv4 carrier, GRE transparent Ethernet bridging
    wire [16:0]  csumg2 = csumg1_r[15:0] + csumg1_r[19:16];
    wire [15:0]  csumg  = ~(csumg2[15:0] + csumg2[16]);
    wire [7:0]   gproto = enc11_r ? 8'd50 : 8'd47;                   // carrier protocol: ESP when the mirror is encrypted
    wire [111:0] eth_g = {8'h00, 8'h08, rt_mac_w, rmac_g_r[7:0], rmac_g_r[15:8], rmac_g_r[23:16], rmac_g_r[31:24], rmac_g_r[39:32], rmac_g_r[47:40]};
    wire [159:0] iph_g = {gdip_r[7:0], gdip_r[15:8], gdip_r[23:16], gdip_r[31:24], gsip_r[7:0], gsip_r[15:8], gsip_r[23:16], gsip_r[31:24],
                          csumg[7:0], csumg[15:8], gproto, 8'd64, 8'h00, 8'h40, 8'h00, 8'h00, totg_r[7:0], totg_r[15:8], 8'h00, 8'h45};
    wire [31:0]  gre = {8'h58, 8'h65, 8'h00, 8'h00};
    wire [111:0] eth_g6 = {8'hDD, 8'h86, eth_g[95:0]};
    wire [319:0] iph_g6 = {rev16(gdip6_r), rev16(gsip6_r), 8'd64, gproto, totg_r[7:0], totg_r[15:8], 8'h00, 8'h00, 8'h00, 8'h60};   // payload length in totg_r
    wire [95:0]  rt_macs = {rt_mac_w, dmac[7:0], dmac[15:8], dmac[23:16], dmac[31:24], dmac[39:32], dmac[47:40]};
    // ARP reply / neighbour advertisement to the requester (its source MAC), from rt_mac
    wire [95:0]  rp_macs = {rt_mac_w, eth_r[95:48]};
    reg  [319:0] iph_mod; reg [15:0] ipl4, ipl6;
    always @* begin
        iph_mod = iph_r;
        if (act == 4'd7 || act == 4'd8) begin if (v6_r) iph_mod[8*7 +: 8] = iph_r[8*7 +: 8] - 8'd1; else iph_mod[8*8 +: 8] = iph_r[8*8 +: 8] - 8'd1; end
        ipl4 = {iph_r[8*2 +: 8], iph_r[8*3 +: 8]}; ipl6 = {iph_r[8*4 +: 8], iph_r[8*5 +: 8]};
        if (enc) begin
            ipl4 = ipl4 + esp_extra_r; ipl6 = ipl6 + esp_extra_r;
            if (v6_r) iph_mod[8*6 +: 8] = 8'd50; else iph_mod[8*9 +: 8] = 8'd50;
        end
        if (pop) begin
            ipl4 = ipl4 - 16'd34 - {14'd0, ppad}; ipl6 = ipl6 - 16'd34 - {14'd0, ppad};
            if (v6_r) iph_mod[8*6 +: 8] = pnh; else iph_mod[8*9 +: 8] = pnh;
        end
        if (v6_r) begin iph_mod[8*4 +: 8] = ipl6[15:8]; iph_mod[8*5 +: 8] = ipl6[7:0]; end
        else begin iph_mod[8*2 +: 8] = ipl4[15:8]; iph_mod[8*3 +: 8] = ipl4[7:0]; end
    end
    wire [223:0] arp_body = {iph_r[8*14 +: 32], iph_r[8*8 +: 48], iph_r[8*24 +: 32], rt_mac_w, 8'h02, 8'h00, 8'h04, 8'h06, 8'h00, 8'h08, 8'h01, 8'h00};   // tpa=spa tha=sha spa=tpa sha=rt_mac, reply
    wire [16:0]  naf = {1'b0, tot_r[15:0]} + {12'd0, tot_r[20:16]};
    wire [15:0]  na_csum = ~(naf[15:0] + {15'd0, naf[16]});
    wire [575:0] na_body = {rt_mac_w, 8'h01, 8'h02, ns_tgt_r, 8'h00, 8'h00, 8'h00, 8'hE0, na_csum[7:0], na_csum[15:8], 8'h00, 8'h88,              // ICMPv6 NA, R+S+O, option 2
                            iph_r[8*8 +: 128], ns_tgt_r, 8'hFF, 8'h3A, 8'h20, 8'h00, 8'h00, 8'h00, 8'h00, 8'h60};                                   // IPv6: dst = solicitor, src = target, hop limit 255
    wire         l3_tagged = (vid != 12'd0);
    wire [16:0]  hf = {1'b0, hsum_r[15:0]} + {13'd0, hsum_r[19:16]};
    wire [15:0]  ck_out = ~(hf[15:0] + {15'd0, hf[16]});
    reg  [319:0] iph_fin;                            // modified IP header with the IPv4 checksum recomputed
    always @* begin iph_fin = iph_out_r; if (!v6_r) begin iph_fin[8*10 +: 8] = ck_out[15:8]; iph_fin[8*11 +: 8] = ck_out[7:0]; end end
    wire [127:0] esp_hdr = {eseq_r[7:0], eseq_r[15:8], eseq_r[23:16], eseq_r[31:24], eseq_r[39:32], eseq_r[47:40], eseq_r[55:48], eseq_r[63:56],   // IV = seq (8 bytes)
                            eseq_r[7:0], eseq_r[15:8], eseq_r[23:16], eseq_r[31:24], espi_r[7:0], espi_r[15:8], espi_r[23:16], espi_r[31:24]};     // seq32, SPI
    wire [7:0]   k_pop = pop ? 8'd16 : 8'd0;         // ESP header + IV skipped on the pop paths
    reg  [1023:0] n_A; reg [7:0] n_alen, n_k;
    always @* begin
        n_A = 1024'd0; n_alen = 8'd0; n_k = 8'd0;
        case (act)
            4'd2: begin n_A = {928'd0, tag, eth_r}; n_alen = 8'd16; n_k = tag0_r ? 8'd16 : 8'd12; end
            4'd3: begin n_A = {928'd0, tag, eth_r}; n_alen = 8'd16; n_k = 8'd12; end
            4'd4: begin n_A = {928'd0, eth_r}; n_alen = 8'd12; n_k = tag0_r ? 8'd16 : 8'd12; end
            4'd5: begin n_A = {528'd0, eth_r, vxh}; n_alen = 8'd62; n_k = tag0_r ? 8'd16 : 8'd12; end
            4'd6: if (!pop) begin n_A = {896'd0, tag, inner_macs_r}; n_alen = 8'd16; n_k = 8'd62; end
                  else if (v6_r) begin n_A = {560'd0, iph_fin, ietype_r, tag, inner_macs_r}; n_alen = 8'd58; n_k = 8'd120; end
                  else           begin n_A = {720'd0, iph_fin[159:0], ietype_r, tag, inner_macs_r}; n_alen = 8'd38; n_k = 8'd100; end
            4'd9: if (!pop) begin n_A = {864'd0, tag, ctag, inner_macs_r}; n_alen = 8'd20; n_k = 8'd62; end
                  else if (v6_r) begin n_A = {528'd0, iph_fin, ietype_r, tag, ctag, inner_macs_r}; n_alen = 8'd62; n_k = 8'd120; end
                  else           begin n_A = {688'd0, iph_fin[159:0], ietype_r, tag, ctag, inner_macs_r}; n_alen = 8'd42; n_k = 8'd100; end
            4'd7: begin
                if (l3_tagged) begin n_A = {560'd0, iph_fin, etype_r, tag, rt_macs}; n_alen = 8'd18 + iplen_r; end
                else           begin n_A = {592'd0, iph_fin, etype_r, rt_macs};      n_alen = 8'd14 + iplen_r; end
                n_k = l3_r + iplen_r + k_pop;
            end
            4'd8: if (!enc) begin n_A = {192'd0, iph_fin, etype_r, rt_macs, vxh}; n_alen = 8'd64 + iplen_r; n_k = l3_r + iplen_r; end
                  else if (v6_r) begin n_A = {64'd0, esp_hdr, iph_fin, etype_r, rt_macs, vxh}; n_alen = 8'd120; n_k = l3_r + 8'd40; end
                  else           begin n_A = {224'd0, esp_hdr, iph_fin[159:0], etype_r, rt_macs, vxh}; n_alen = 8'd100; n_k = l3_r + 8'd20; end
            4'd11: begin
                n_k = dcp ? 8'd50 : 8'd0;
                case ({gv6_r, enc11_r})
                    2'b00: begin n_A = {320'd0, gre, iph_g, eth_g, vxh}; n_alen = 8'd88; end
                    2'b01: begin n_A = {192'd0, gre, esp_hdr, iph_g, eth_g, vxh}; n_alen = 8'd104; end
                    2'b10: begin n_A = {160'd0, gre, iph_g6, eth_g6, vxh}; n_alen = 8'd108; end
                    default: begin n_A = {32'd0, gre, esp_hdr, iph_g6, eth_g6, vxh}; n_alen = 8'd124; end
                endcase
            end
            4'd10: begin
                if (v6_r) begin
                    if (tag0_r) begin n_A = {304'd0, na_body, 8'hDD, 8'h86, tag, rp_macs}; n_alen = 8'd90; end
                    else        begin n_A = {336'd0, na_body, 8'hDD, 8'h86, rp_macs};      n_alen = 8'd86; end
                end else begin
                    if (tag0_r) begin n_A = {656'd0, arp_body, 8'h06, 8'h08, tag, rp_macs}; n_alen = 8'd46; end
                    else        begin n_A = {688'd0, arp_body, 8'h06, 8'h08, rp_macs};      n_alen = 8'd42; end
                end
            end
            default: ;
        endcase
    end
    wire [16:0]  n_out_len = (act == 4'd10) ? {9'd0, n_alen} : {9'd0, n_alen} + {1'b0, in_len} - {9'd0, n_k} - (pop ? {15'd0, ppad} + 17'd2 : 17'd0);   // the answer is A alone; pop drops the trailer
    wire signed [17:0] n_b_lo = (act == 4'd10) ? -18'sd4096 : $signed({10'd0, n_k}) - $signed({10'd0, n_alen});    // no input byte is ever needed
    wire signed [17:0] b_lo_n = b_lo + 18'sd32;
    // ---------------- control ----------------
    wire emit = active && a_ready && have_in && (!is_last || in_done) && (act != 4'd1);
    wire fire = emit && (!ov || ordy);
    wire start = iv && irdy && !active;             // a new frame's first word is being accepted this cycle
    // next values of in_cnt and in_lim, so that the compare feeding irdy is registered (irdy -> FIFO read pointer is a short path)
    wire        base_adv = fire && (w_lo > 0) && (w_lo[15:0] > in_base);
    wire [15:0] in_cnt_n = start ? 16'd1 : (iv && irdy && active) ? in_cnt + 16'd1 : in_cnt;
    wire [15:0] in_lim_n = start ? 16'd4 : base_adv ? w_lo[15:0] + 16'd4 : in_lim;
    always @(posedge clk) begin
        in_lim <= in_lim_n; in_lt <= (in_cnt_n < in_lim_n);
        sync_clr <= {sync_clr[1:0], clr};
        if (ov && ordy) ov <= 1'b0;
        if (iv && irdy) begin
            case (active ? in_cnt[1:0] : 2'd0) 2'd0: buf0 <= id; 2'd1: buf1 <= id; 2'd2: buf2 <= id; default: buf3 <= id; endcase
            if (!active) begin
                active <= 1'b1; in_cnt <= 16'd1; in_done <= ieop; in_err <= ierr; in_len <= {2'd0, d_len};
                act <= d_act; vid <= d_vid; pcp <= d_pcp; vni <= d_vni; dmac <= d_dmac; rip <= d_rip; rmac <= d_rmac; dcp <= d_dcp;
                out_pos <= 16'd0; in_base <= 16'd0; a_ready <= 1'b0; h1 <= 1'b0; h2 <= 1'b0; h3 <= 1'b0;
                if (d_act == 4'd1) cd <= cd + 32'd1;
            end else begin
                in_cnt <= in_cnt + 16'd1; if (ieop) in_done <= 1'b1; if (ierr) in_err <= 1'b1;
            end
        end
        // head build pipeline: H1 (field extraction) -> H2 (sums) -> H3 (assembly)
        h1 <= active && !a_ready && !h1 && !h2 && !h2b && !h3 && head_words_in && (act != 4'd1);
        if (h1 && !start) begin
            tag0_r <= tag0; v6_r <= is_v6; l3_r <= l3_off; iplen_r <= iplen; etype_r <= etype; iph_r <= iph_in;
            eth_r <= buf0[95:0]; inner_macs_r <= H[8*50 +: 96]; ns_tgt_r <= H[8*(l3_off + 8'd48) +: 128];
            esp_extra_r <= esp_extra; ietype_r <= H[8*62 +: 16]; onh_r <= is_v6 ? iph_in[8*6 +: 8] : iph_in[8*9 +: 8];
            if (act != 4'd11) begin esalt_r <= q_esa[127:96]; espi_r <= q_esa[95:64]; eseq_r <= q_esa[63:0]; end
            enc11_r <= enc11; gsa_r <= s_sa;
            sport <= 16'hC000 | {2'd0, ent[13:0] ^ {2'd0, ent[15:14], 10'd0}};
        end
        h2 <= h1 && active && !a_ready && !start;
        if (h2 && !start) begin
            s_tgt_r <= sum8w(ns_tgt_r); s_src_r <= sum8w(iph_r[8*8 +: 128]);
            inner_len_r <= inner_len_h2; ip_len_r <= inner_len_h2 + 16'd36; udp_len_r <= inner_len_h2 + 16'd16;
            if (act == 4'd11) begin                                    // outer from the session; GRE carrier header and its checksum
                rip <= s_vtep_ip; rmac <= s_vtep_mac; vni <= s_vni; gsip_r <= s_gsip; gdip_r <= s_gdip; rmac_g_r <= s_rmac;
                gv6_r <= s_v6; gsip6_r <= s_gsip6; gdip6_r <= s_gdip6;
                totg_r <= s_v6 ? inner_len_h2 - 16'd54 : inner_len_h2 - 16'd14;      // IPv6: payload length (GRE + frame); IPv4: total length
                esalt_r <= q_esa[127:96]; espi_r <= q_esa[95:64]; eseq_r <= q_esa[63:0];   // the session's SA (read address known since H1)
            end
            iph_out_r <= iph_mod;
        end
        h2b <= h2 && active && !a_ready && !start;
        if (h2b && !start) begin
            tot_r <= {s_tgt_r, 1'b0} + {1'b0, s_src_r} + {1'b0, s_mc}; hsum_r <= hsum(iph_out_r);                       // the target is in the pseudo header and the body
            csum1_r <= 20'h4500 + ip_len_r + 20'h4000 + 20'h4011 + my_ip[31:16] + my_ip[15:0] + rip_e[31:16] + rip_e[15:0];
            csumg1_r <= 20'h4500 + (inner_len_r - 16'd14) + 20'h4000 + {12'h40, gproto} + gsip_r[31:16] + gsip_r[15:0] + gdip_r[31:16] + gdip_r[15:0];
        end
        h3 <= h2b && active && !a_ready && !start;
        if (h3 && !start) begin
            A <= n_A; alen <= n_alen; kskip <= n_k; a_ready <= 1'b1;
            out_len <= n_out_len[15:0]; b_lo <= n_b_lo; w_hi <= (n_b_lo + 18'sd31) >>> 5;
            is_last <= (16'd32 >= n_out_len[15:0]); amask <= mask_at(16'd0, n_alen);
        end
        if (fire) begin
            ov <= 1'b1; osop <= (out_pos == 16'd0); oeop <= is_last; olb <= is_last ? last_lb : 6'd32; od <= outw; oerr <= in_err;
            if (out_pos == 16'd0) begin
                oc_esp <= enc || enc11_r; oc_sa <= enc11_r ? gsa_r : vid[7:0]; oc_p <= 14'd80 + (enc11_r ? (gv6_r ? 14'd40 : 14'd20) : {6'd0, iplen_r});
                oc_len <= out_len[13:0]; oc_nh <= enc11_r ? 8'd47 : onh_r; oc_seq <= eseq_r; oc_spi <= espi_r; oc_salt <= esalt_r;
            end
            out_pos <= out_pos + 16'd32; b_lo <= b_lo_n; w_hi <= (b_lo_n + 18'sd31) >>> 5;
            is_last <= (out_pos + 16'd64 >= out_len); amask <= mask_at(out_pos + 16'd32, alen);
            if (base_adv) in_base <= w_lo[15:0];
            if (is_last) begin
                active <= 1'b0; cf <= cf + 32'd1;
                if (act == 4'd5 || act == 4'd8 || act == 4'd11) ce <= ce + 32'd1;
                if (act == 4'd6 || act == 4'd9) cx <= cx + 32'd1;
            end
        end
        if (active && act == 4'd1 && in_done) active <= 1'b0;
        if (start) begin h1 <= 1'b0; h2 <= 1'b0; h2b <= 1'b0; h3 <= 1'b0; end
        if (sync_clr[1] ^ sync_clr[2]) begin cf <= 0; cd <= 0; ce <= 0; cx <= 0; end
    end
    assign esa_wb = fire && (out_pos == 16'd0) && (enc || enc11_r);    // the SA's sequence number advances with every encrypted frame
    assign n_frames = cf; assign n_drop = cd; assign n_encap = ce; assign n_decap = cx;
endmodule
