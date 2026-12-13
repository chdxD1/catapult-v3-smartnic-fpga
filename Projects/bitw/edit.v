// ====================================================================================================================
// edit.v - frame_edit: the frame editor on the transmit side of each port.
//
// Position in the datapath (bitw.v, TX clock of the side):
//     NIC side:     fw_arb (fabric->NIC FIFO + hairpin FIFO)                 -->  frame_edit N  -->  tx_mac N
//     fabric side:  fw_arb (mirror copies, fw_repl output)  -->  frame_edit Q  -->  gcm_tx  -->  tx_mac Q
//
// What it does
// ------------
// For every frame the forwarding engine (fwd.v) has attached a descriptor that names an action and the fields the
// action needs. The editor rewrites the frame head accordingly:
//
//     output frame = A ++ input[kskip:]
//
// where A (up to 128 bytes, built from the frame's first words and the descriptor) replaces the first kskip bytes of
// the input frame. Everything behind kskip is copied unchanged, re-aligned to the new head length. Input words are
// pulled (irdy) only when they are needed and output words are offered with a valid/ready handshake, so the editor
// stalls instead of overflowing. The frame length is known in advance from the descriptor (len), which makes the IP
// and UDP length fields and the IPv4 header checksum of a VXLAN header possible in the first output word.
//
// Stream convention: 256-bit words, byte i of a word at bits [8i+7:8i] (= first on the wire), lb = valid bytes in the
// last word, err = bad frame (the MAC then inverts the FCS). All multi-byte constants below are therefore written
// byte-reversed: e.g. the ethertype 0x8100 appears as 16'h0081, 0x86DD as 16'hDD86, UDP port 4789 = 0x12B5 as
// {8'hB5, 8'h12}.
//
// Descriptor (idesc, 186 bits, valid with the sop word; produced by fwd.v, bits [198:186] are consumed by fw_repl):
//     [3:0]     act    action code (below)
//     [15:4]    vid    VLAN id for tag operations; act 8/11: ESP flag and SA (see below); act 11: [3:0] mirror session
//     [18:16]   pcp    priority of a pushed/swapped tag
//     [42:19]   vni    VXLAN network identifier for encapsulation
//     [90:43]   dmac   destination MAC written by the routing actions; acts 6/9: ESP pop fields in [10:0] (below)
//     [122:91]  rip    remote VTEP IP (outer destination) for encapsulation; act 7: ESP pop fields in [10:0]
//     [170:123] rmac   outer destination MAC (underlay next hop) for encapsulation
//     [171]     dcp    the input frame is VXLAN-encapsulated: outer Ethernet 14 + IPv4 20 + UDP 8 + VXLAN 8 = 50 bytes,
//                      inner Ethernet at 50, inner ethertype at 62, inner IP header at 64 (actions 7, 8, 11)
//     [185:172] len    input frame length in bytes (without FCS)
//
// Actions (act) and what they do to the head (byte offsets are input offsets; "macs" = dst MAC + src MAC = 12 bytes)
//     0  pass            A empty, kskip 0.
//     1  drop            nothing is emitted; the input is sunk (counted in n_drop).
//     2  swap outer TCI  A = macs ++ tag(vid, pcp); kskip 16 if the input is tagged (replaces the tag) else 12 (push).
//     3  push tag        A = macs ++ tag; kskip 12.
//     4  pop tag         A = macs; kskip 16 if tagged (removes the tag), else 12 (= pass).
//     5  VXLAN encap     A = outer Ethernet (rmac, my_mac, 0x0800) ++ IPv4 (my_ip -> rip, UDP, DF, TTL 64) ++ UDP
//                        (entropy source port, dport 4789) ++ VXLAN (vni) = 50 bytes, then macs; kskip 12 / 16 (an
//                        outer tag is stripped). The flood (replicate) variant of this action is handled in front, by
//                        fw_repl.
//     6  VXLAN decap     A = inner macs ++ tag(vid); kskip 62: the inner ethertype and everything behind it follow.
//        + push tag      With the ESP pop fields set (dmac[10:0]): the 16 bytes ESP header + IV behind the inner IP
//                        header and the pad+2 trailer bytes are removed as well (the ICV was already stripped by the
//                        decryption engine), the IP header gets its protocol / next header and length restored and the
//                        IPv4 checksum recomputed: A = inner macs ++ tag ++ inner ethertype ++ fixed IP header,
//                        kskip 100 (IPv4) / 120 (IPv6) = 50 + 14 + IP header + 16.
//     7  route locally   dst MAC := dmac, src MAC := rt_mac (the anycast gateway MAC), TTL / hop limit - 1, IPv4 header
//                        checksum fixed, tag(vid) pushed if vid != 0: A = macs ++ [tag] ++ ethertype ++ fixed IP
//                        header; kskip = IP header offset + IP header length (+16 with the ESP pop fields in rip[10:0]).
//     8  route into      the same rewrite without a tag, then the VXLAN encapsulation of action 5 in front (vni, rip,
//        an L3VNI        rmac): A = vxlan(50) ++ macs ++ ethertype ++ fixed IP header, kskip = IP offset + IP length.
//                        ESP (vid[11] set, vid[7:0] = SA): the ESP header {SPI, seq32} + 8-byte IV (= seq64) is
//                        inserted behind the IP header, the IP protocol / next header becomes 50 and the IP length grows
//                        by header + IV + trailer + ICV (esp_extra = 34 + pad); the encryption engine behind the editor
//                        gets its command with the first output word (oc_*).
//     9  VXLAN decap     action 6 with the control tag (ctl_vid, ctl_pcp) pushed in front of the vid tag: the punt of a
//        + control tag   decapsulated frame to the control plane.
//     10 answer          nothing of the input is kept: the frame is an ARP request or an ICMPv6 neighbour solicitation
//                        and the output is the ARP reply (sender rt_mac / the requested IP, to the requester) or the
//                        neighbour advertisement (from the target address, flags R+S+O, target link-layer option) to
//                        the solicitor, with the input's outer tag kept if present. The ICMPv6 checksum is computed
//                        here.
//     11 mirror          the frame (dcp: the decapsulated inner frame) is wrapped for a collector: VXLAN (session VTEP,
//                        mirror L3VNI) ++ Ethernet (session router MAC, from rt_mac) ++ IPv4 or IPv6 carrier (session
//                        GRE addresses, protocol 47) ++ GRE (type 0x6558, transparent Ethernet bridging); kskip 0 / 50.
//                        With the session's encrypt flag the carrier gets protocol 50 and an ESP header + IV (the
//                        session's SA) between the IP header and GRE, and the engine protects GRE + frame (next
//                        header 47).
//
// Tables (written in this clock domain through tw_*, see tables.v):
//     table 14  mirror sessions, 16 x 4 words, tw_addr = {session[5:2], word[1:0]}:
//         word 0  {GRE dst IPv4[127:96], GRE src IPv4[95:64], VTEP IP[63:32], VNI[31:8], [0] IPv6 carrier}
//         word 1  {router MAC[127:80], VTEP MAC[79:32], [8:1] SA, [0] encrypt}
//         word 2  GRE source IPv6          word 3  GRE destination IPv6
//     table 15  SA table (shared layout with gcm.v, 32 words per SA, tw_addr = {SA[12:5], word[4:0]}); the editor
//               owns word 16 = {salt[127:96], SPI[95:64], seq[63:0]} and increments seq with every encrypted frame.
//
// Head-build pipeline (per frame, after the words it needs are in the ring buffer):
//     H1   field extraction from the first words (tag present, ethertype, IP header, L4 ports for the entropy, SA state)
//     H2   inner length and the modified IP header (TTL, protocol, length); session fields for the mirror
//     H2b  checksum partial sums (outer IPv4, GRE carrier, IPv4 header, ICMPv6 pseudo header)
//     H3   assembly of A, alen, kskip, out_len and the first output window
//     The inner length is computed in H2 from fields registered in H1 (buf0 -> tag -> IP offset -> adders was the
//     longest path on the NIC side) and the checksums that need it one stage later, in H2b.
//
// Encryption-engine command (oc_*, valid with the first output word of the frame): esp flag, SA, plaintext offset
// (50 + 14 + IP header + 16 = 80 + IP header length), frame length, next header, 64-bit sequence number, SPI, salt.
//
// Counters: n_frames (frames emitted), n_drop (action 1), n_encap (actions 5, 8, 11), n_decap (actions 6, 9).
// Note: the editor does not pad; a frame that becomes shorter than 60 bytes (e.g. after a pop) is zero-padded by
// tx_mac.
// ====================================================================================================================
module frame_edit (
    input  wire         clk, clr,                   // clr: toggle -> counters cleared
    // ---- input stream (from the arbiter) ----
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    input  wire [185:0] idesc,                      // descriptor, valid with the sop word
    output wire         irdy,
    // ---- configuration ----
    input  wire [47:0]  my_mac,                     // outer source MAC (underlay)
    input  wire [47:0]  rt_mac,                     // router MAC written as source of routed frames (anycast gateway MAC)
    input  wire [31:0]  my_ip,                      // local VTEP IP
    input  wire [11:0]  ctl_vid,                    // control VLAN (action 9)
    input  wire [2:0]   ctl_pcp,
    // ---- table writes (tbl_writer, this clock): mirror session table (14) and SA table (15) ----
    input  wire         tw_we,
    input  wire [3:0]   tw_sel,
    input  wire [15:0]  tw_addr,
    input  wire [127:0] tw_data,
    // ---- output stream (to gcm_tx / tx_mac) ----
    output reg          ov = 1'b0, osop = 1'b0, oeop = 1'b0, oerr = 1'b0,
    output reg  [5:0]   olb = 6'd0,
    output reg  [255:0] od = 256'd0,
    input  wire         ordy,
    // ---- command for the encryption engine, valid with the first output word ----
    output reg          oc_esp = 1'b0,              // encrypt this frame
    output reg  [7:0]   oc_sa = 8'd0, oc_nh = 8'd0, // SA number, next header (protocol of the plaintext)
    output reg  [13:0]  oc_p = 14'd0, oc_len = 14'd0,   // plaintext offset in the frame, frame length
    output reg  [63:0]  oc_seq = 64'd0,             // 64-bit sequence number (IV)
    output reg  [31:0]  oc_spi = 32'd0, oc_salt = 32'd0,
    // ---- counters ----
    output wire [31:0]  n_frames, n_drop, n_encap, n_decap
);
    // ------------------------------------------------------------------
    // Descriptor fields
    // ------------------------------------------------------------------
    wire [3:0]  d_act  = idesc[3:0];
    wire [11:0] d_vid  = idesc[15:4];
    wire [2:0]  d_pcp  = idesc[18:16];
    wire [23:0] d_vni  = idesc[42:19];
    wire [47:0] d_dmac = idesc[90:43];
    wire [31:0] d_rip  = idesc[122:91];
    wire [47:0] d_rmac = idesc[170:123];
    wire        d_dcp  = idesc[171];
    wire [13:0] d_len  = idesc[185:172];

    // ------------------------------------------------------------------
    // Input side: 4-word ring buffer indexed by the absolute input word number (mod 4), plus the frame state
    // ------------------------------------------------------------------
    reg  [255:0] buf0 = 0, buf1 = 0, buf2 = 0, buf3 = 0;
    reg  [15:0]  in_cnt = 16'd0;                     // words of this frame pulled so far (= index of the next word)
    reg          in_done = 1'b0,                     // eop seen on the input
                 in_err = 1'b0;                      // err seen on the input
    reg  [15:0]  in_len = 16'd0;                     // frame length from the descriptor
    reg  [3:0]   act = 4'd0;                         // descriptor fields, registered with the sop word
    reg  [11:0]  vid = 12'd0;
    reg  [2:0]   pcp = 3'd0;
    reg  [23:0]  vni = 24'd0;
    reg  [47:0]  dmac = 48'd0, rmac = 48'd0;
    reg  [31:0]  rip = 32'd0;
    reg          dcp = 1'b0;
    reg          active = 1'b0;                      // a frame is being edited
    reg  [15:0]  out_pos = 16'd0;                    // byte offset in the output stream of the next output word
    reg  [15:0]  in_base = 16'd0;                    // lowest absolute input word still needed
    reg  [15:0]  in_lim = 16'd4;                     // = in_base + 4: the ring holds words in_base .. in_lim-1
    reg          in_lt = 1'b1;                       // registered: in_cnt < in_lim (room in the ring)
    reg  [7:0]   alen = 8'd0;                        // bytes in A
    reg  [7:0]   kskip = 8'd0;                       // input bytes replaced by A
    reg  [1023:0] A = 1024'd0;                       // the new head, byte i at [8i+7:8i]
    reg          a_ready = 1'b0;                     // A is built
    reg  [31:0]  cf = 0,                             // counter: frames emitted
                 cd = 0,                             // counter: dropped (action 1)
                 ce = 0,                             // counter: encapsulated (actions 5, 8, 11)
                 cx = 0;                             // counter: decapsulated (actions 6, 9)
    reg  [2:0]   sync_clr = 3'd0;

    // ------------------------------------------------------------------
    // Output window control (all registered; updated when A is built and on every fire)
    // ------------------------------------------------------------------
    reg  [15:0]  out_len = 16'd0;                    // output frame length
    reg signed [17:0] b_lo = 18'sd0;                 // input byte offset of output byte out_pos (negative while inside A)
    reg signed [17:0] w_hi = 18'sd0;                 // highest input word needed for the current output word
    reg          is_last = 1'b0;                     // the next output word is the frame's last
    reg  [31:0]  amask = 32'd0;                      // output bytes taken from A (the rest from the shifted input)
    wire [5:0]   last_lb = out_len[4:0] == 5'd0 ? 6'd32 : {1'b0, out_len[4:0]};
    wire signed [17:0] w_lo = b_lo >>> 5;            // input word holding output byte out_pos
    wire               need_in = (b_lo + 18'sd31 >= 0);                   // the output word contains input bytes
    wire               have_in = !need_in || in_done || ($signed({2'b0, in_cnt}) > w_hi);   // ... and they have arrived
    // pull input while there is room in the ring; before A is built only the first four words.
    // Drop / answer (acts 1, 10): sink the input.
    wire   want_more = active && !in_done &&
                       ((act == 4'd1 || act == 4'd10) || (in_lt && (a_ready || in_cnt < 16'd4)));
    assign irdy = !active ? 1'b1 : want_more;

    // bit j set when output byte pos + j lies inside A (al = bytes in A)
    function [31:0] mask_at;
        input [15:0] pos;
        input [7:0]  al;
        integer j;
        begin
            for (j = 0; j < 32; j = j + 1) mask_at[j] = (pos + j < {8'd0, al});
        end
    endfunction

    // ------------------------------------------------------------------
    // Window selection: the output word = A bytes (per amask) merged with a 32-byte window of the input stream that
    // starts at input byte b_lo (two ring words wa/wb, shifted by sh)
    // ------------------------------------------------------------------
    wire [4:0]   sh = b_lo[4:0];
    wire [1:0]   wa_slot = w_lo[1:0], wb_slot = w_lo[1:0] + 2'd1;
    wire [255:0] wa = (w_lo < 0) ? 256'd0 :
                      (wa_slot == 2'd0 ? buf0 : wa_slot == 2'd1 ? buf1 : wa_slot == 2'd2 ? buf2 : buf3);
    wire [255:0] wb = (wb_slot == 2'd0 ? buf0 : wb_slot == 2'd1 ? buf1 : wb_slot == 2'd2 ? buf2 : buf3);
    wire [511:0] win = {wb, wa};
    wire [255:0] shifted = win[8*sh +: 256];
    wire [255:0] Aw = A[256*out_pos[6:5] +: 256];    // the 32 bytes of A at the current output position
    reg  [255:0] outw;
    integer j;
    always @* for (j = 0; j < 32; j = j + 1) outw[8*j +: 8] = amask[j] ? Aw[8*j +: 8] : shifted[8*j +: 8];

    // ------------------------------------------------------------------
    // Head builder: field extraction from the first 128 input bytes (H = words 0..3)
    // ------------------------------------------------------------------
    wire [1023:0] H = {buf3, buf2, buf1, buf0};
    wire         tag0 = (buf0[8*12 +: 16] == 16'h0081);          // outer 802.1Q tag present (ethertype 0x8100 at byte 12)
    wire [31:0]  tag  = {vid[7:0], pcp, 1'b0, vid[11:8], 8'h00, 8'h81};             // 0x8100, TCI = {pcp, dei 0, vid}
    wire [31:0]  ctag = {ctl_vid[7:0], ctl_pcp, 1'b0, ctl_vid[11:8], 8'h00, 8'h81}; // the control tag (action 9)

    // ESP: encrypt (act 8 with vid[11]) / pop (acts 6, 7, 9 with the pop fields {pop, nh[7:0], pad[1:0]} set)
    wire         enc = (act == 4'd8) && vid[11];
    wire [10:0]  popf = (act == 4'd7) ? rip[10:0] : dmac[10:0];
    wire         pop = (act == 4'd6 || act == 4'd7 || act == 4'd9) && popf[10];
    wire [7:0]   pnh = popf[9:2];                    // next header to restore
    wire [1:0]   ppad = popf[1:0];                   // pad length of the trailer
    wire [127:0] q_esa;                              // per-SA {salt[127:96], spi[95:64], seq[63:0]}, read with the frame's SA
    wire         esa_wb;                             // seq write-back
    reg  [31:0]  esalt_r = 0,                        // the frame's SA state: salt
                 espi_r = 0;                         //   SPI
    reg  [63:0]  eseq_r = 0;                         //   sequence number
    wire         esa_hw = tw_we && tw_sel == 4'd15 && tw_addr[4:0] == 5'd16;       // host write of SA word 16

    // where the (inner) IP header starts: behind a VXLAN encapsulation 50 + 14 = 64, else behind the Ethernet header
    wire [7:0]   l3_off = (dcp || pop) ? 8'd64 : (tag0 ? 8'd18 : 8'd14);
    wire [15:0]  etype  = H[8*(l3_off - 8'd2) +: 16];                                // ethertype in front of it
    wire         is_v6  = (etype == 16'hDD86);                                        // 0x86DD
    wire [319:0] iph_in = H[8*l3_off +: 320];                                        // 40 bytes from the IP header on
    wire [7:0]   iplen = is_v6 ? 8'd40 : 8'd20;                                       // IP header length

    // words needed before the head is built: the VXLAN source-port entropy reads the encapsulated L4 ports (word 1, or
    // words 2/3 behind a decapsulated frame), so encapsulating actions wait for them (every frame has at least two words)
    wire [2:0]   need_words = pop ? 3'd4 :
                              (act <= 4'd4) ? 3'd1 :
                              (act == 4'd5) ? 3'd2 :
                              (act == 4'd11) ? (dcp ? 3'd4 : 3'd2) :
                              (act == 4'd6 || act == 4'd9) ? 3'd2 :
                              (act == 4'd10) ? (is_v6 ? 3'd3 : 3'd2) :
                              dcp ? (is_v6 ? 3'd4 : 3'd3) : 3'd2;

    // ESP size arithmetic (RFC 4303: payload + pad + 2 trailer bytes must be a multiple of 4;
    // header 8 + IV 8 + trailer 2 + ICV 16 = 34 bytes of overhead plus the pad)
    wire [15:0]  pay = in_len - {8'd0, l3_off} - {8'd0, iplen};          // bytes after the IP header
    wire [1:0]   epad = 2'd0 - (pay[1:0] + 2'd2);                         // pad so that payload + pad + 2 is a multiple of 4
    wire [15:0]  esp_extra = {14'd0, epad} + 16'd34;                      // ESP header + IV, trailer, ICV
    wire [15:0]  pay11 = in_len - (dcp ? 16'd50 : 16'd0) + 16'd4;         // encrypted mirror: GRE + frame
    wire [1:0]   epad11 = 2'd0 - (pay11[1:0] + 2'd2);
    wire [15:0]  esp_extra11 = {14'd0, epad11} + 16'd34;

    // mirror session table (table 14), read by the descriptor's session from the frame start on (q valid from H1)
    wire [127:0] q_s0, q_s1, q_s2, q_s3;
    sdp_ram #(128, 4) r_s0 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd0), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s0));
    sdp_ram #(128, 4) r_s1 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd1), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s1));
    sdp_ram #(128, 4) r_s2 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd2), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s2));
    sdp_ram #(128, 4) r_s3 (.clk(clk), .we(tw_we && tw_sel == 4'd14 && tw_addr[1:0] == 2'd3), .waddr(tw_addr[5:2]), .wdata(tw_data), .raddr(vid[3:0]), .q(q_s3));
    // session word 0: GRE dst / src IPv4, VTEP IP, VNI, IPv6-carrier flag
    wire [31:0]  s_gdip = q_s0[127:96],
                 s_gsip = q_s0[95:64],
                 s_vtep_ip = q_s0[63:32];
    wire [23:0]  s_vni = q_s0[31:8];
    wire         s_v6 = q_s0[0];
    // session word 1: router MAC, VTEP MAC, SA, encrypt flag
    wire [47:0]  s_rmac = q_s1[127:80],
                 s_vtep_mac = q_s1[79:32];
    wire [7:0]   s_sa = q_s1[8:1];
    wire         s_enc = q_s1[0];
    // session words 2, 3: GRE source / destination IPv6
    wire [127:0] s_gsip6 = q_s2, s_gdip6 = q_s3;
    wire         enc11 = (act == 4'd11) && s_enc;    // encrypted mirror (valid from the cycle after the frame start)
    reg          enc11_r = 0;                        // registered at H1
    reg  [7:0]   gsa_r = 0;                          // the session's SA, registered at H1

    // SA state RAM (table 15 word 16): host writes, or the seq write-back of the frame just started
    wire [7:0]   esa_rd = (act == 4'd11) ? s_sa : vid[7:0];
    sdp_ram #(128, 8) r_esa (.clk(clk), .we(esa_hw || esa_wb),
                             .waddr(esa_hw ? tw_addr[12:5] : (enc11_r ? gsa_r : vid[7:0])),
                             .wdata(esa_hw ? tw_data : {esalt_r, espi_r, eseq_r + 64'd1}),
                             .raddr(esa_rd), .q(q_esa));
    wire [31:0]  rip_e = (act == 4'd11) ? s_vtep_ip : rip;             // outer destination used by the checksum at H2
    wire         head_words_in = in_done || (in_cnt >= {13'd0, need_words});

    // ------------------------------------------------------------------
    // H1 registers: fields extracted from the input words
    // ------------------------------------------------------------------
    reg          h1 = 1'b0, h2 = 1'b0, h2b = 1'b0, h3 = 1'b0;         // stage valid flags
    reg          tag0_r = 0,                         // outer tag present
                 v6_r = 0;                           // IPv6
    reg  [7:0]   l3_r = 0,                           // IP header offset
                 iplen_r = 0;                        // IP header length
    reg  [15:0]  etype_r = 0;                        // ethertype in front of the IP header
    reg  [319:0] iph_r = 0;                          // the IP header (action 10: the ARP packet / ICMPv6 message)
    reg  [127:0] ns_tgt_r = 0;                       // ICMPv6 target of a neighbour solicitation (IP header + 48)
    reg  [15:0]  inner_len_r = 0,                    // length of the encapsulated / rewritten frame
                 esp_extra_r = 0;                    // ESP overhead
    reg  [15:0]  ietype_r = 0;                       // inner ethertype (byte 62)
    reg  [7:0]   onh_r = 0;                          // original protocol / next header
    reg  [95:0]  eth_r = 0,                          // outer macs (bytes 0..11)
                 inner_macs_r = 0;                   // inner macs (bytes 50..61)
    // length of the encapsulated / rewritten frame (computed again in H2 from registered fields; this version is unused)
    wire [15:0]  inner_len = (act == 4'd5) ? in_len - (tag0 ? 16'd4 : 16'd0) :
                             (act == 4'd11) ? in_len - (dcp ? 16'd50 : 16'd0) + (s_v6 ? 16'd58 : 16'd38)
                                              + (s_enc ? esp_extra11 : 16'd0) :
                             in_len - {8'd0, l3_off} + 16'd14 + (enc ? esp_extra : 16'd0);

    // ------------------------------------------------------------------
    // H2: the inner length from the fields registered at H1 (buf0 -> tag -> IP offset -> adders was the longest
    // NIC-side path); the header checksums that need it move to H2b.
    //   act 5:  the frame without its outer tag
    //   act 11: (inner) frame + GRE carrier (Ethernet 14 + IPv4 20 + GRE 4 = 38, IPv6: 58) + ESP overhead if encrypted
    //   else:   new Ethernet header 14 + everything from the IP header on (+ ESP overhead if encrypted)
    // ------------------------------------------------------------------
    wire [15:0]  pay_h2 = in_len - {8'd0, l3_r} - {8'd0, iplen_r};
    wire [1:0]   epad_h2 = 2'd0 - (pay_h2[1:0] + 2'd2);
    wire [15:0]  inner_len_h2 = (act == 4'd5) ? in_len - (tag0_r ? 16'd4 : 16'd0) :
                                (act == 4'd11) ? in_len - (dcp ? 16'd50 : 16'd0) + (s_v6 ? 16'd58 : 16'd38)
                                                 + (s_enc ? esp_extra11 : 16'd0) :
                                in_len - {8'd0, l3_r} + 16'd14 + (enc ? {14'd0, epad_h2} + 16'd34 : 16'd0);

    // H2 / H2b registers (the neighbour advertisement checksum: partial sums in H2, their total in H2b, folded in H3)
    reg  [15:0]  ip_len_r = 0,                       // outer IPv4 total length
                 udp_len_r = 0;                      // UDP length of the VXLAN header
    reg  [19:0]  csum1_r = 0;                        // outer IPv4 header checksum, unfolded sum
    reg  [19:0]  hsum_r = 0;                         // (inner) IPv4 header checksum, unfolded sum
    reg  [319:0] iph_out_r = 0;                      // the modified IP header (before the checksum fix)

    // sum of the IPv4 header's 16-bit words, checksum field (word 5) excluded
    function [19:0] hsum;
        input [319:0] h;
        integer i;
        begin
            hsum = 20'd0;
            for (i = 0; i < 10; i = i + 1) if (i != 5) hsum = hsum + {h[16*i +: 8], h[16*i+8 +: 8]};
        end
    endfunction

    reg  [19:0]  s_tgt_r = 0,                        // ICMPv6 checksum: sum of the target address
                 s_src_r = 0;                        //   sum of the solicitor's address
    reg  [20:0]  tot_r = 0;                          //   total
    reg  [19:0]  csumg1_r = 0;                       // GRE carrier (act 11): IPv4 header checksum, unfolded sum
    reg  [15:0]  totg_r = 0;                         //   IPv4 total length / IPv6 payload length
    reg  [31:0]  gsip_r = 0, gdip_r = 0;             //   GRE source / destination IPv4
    reg  [47:0]  rmac_g_r = 0;                       //   destination MAC (session router MAC)
    reg          gv6_r = 0;                          //   IPv6 carrier
    reg  [127:0] gsip6_r = 0, gdip6_r = 0;           //   GRE source / destination IPv6

    // byte-reverse a 16-byte value (IPv6 addresses are stored big-endian in the tables, the stream wants wire order)
    function [127:0] rev16;
        input [127:0] x;
        integer i;
        begin
            for (i = 0; i < 16; i = i + 1) rev16[8*i +: 8] = x[8*(15-i) +: 8];
        end
    endfunction

    // ones'-complement sum of the eight 16-bit words of a 128-bit field in wire order
    function [19:0] sum8w;
        input [127:0] f;
        integer i;
        begin
            sum8w = 20'd0;
            for (i = 0; i < 8; i = i + 1) sum8w = sum8w + {f[16*i +: 8], f[16*i+8 +: 8]};
        end
    endfunction

    // NA checksum constants: option MAC + 0x0020 payload length + 0x003A next header + 0x8800 type/code
    // + 0xE000 flags + 0x0201 option type/length = 0x16A5B
    wire [19:0]  s_mc = rt_mac[47:32] + rt_mac[31:16] + rt_mac[15:0] + 20'h16A5B;

    // ------------------------------------------------------------------
    // H3 wires: header fields assembled from the H2/H2b registers
    // ------------------------------------------------------------------
    wire [16:0]  csum2 = csum1_r[15:0] + csum1_r[19:16];               // fold the outer IPv4 checksum
    wire [15:0]  csum  = ~(csum2[15:0] + csum2[16]);

    // VXLAN source port = 0xC000 | 14-bit fold of the encapsulated frame's IP addresses and L4 ports (RFC 7348: flow
    // entropy for ECMP and receive-side scaling); registered at H1 from the frame words (l3_off = the encapsulated
    // IP header)
    reg  [15:0]  sport = 16'hC000;
    function [15:0] fold16;
        input [319:0] h;
        integer i;
        begin
            fold16 = 16'd0;
            for (i = 0; i < 20; i = i + 1) fold16 = fold16 ^ h[16*i +: 16];
        end
    endfunction
    // IPv4: src + dst (header bytes 12..19) and the L4 ports (20..23); IPv6: src + dst (8..39) and the ports (40..43)
    wire [319:0] ent_v4 = {256'd0, H[8*(l3_off + 8'd20) +: 32], H[8*(l3_off + 8'd12) +: 32]};
    wire [319:0] ent_v6 = {H[8*(l3_off + 8'd40) +: 32], 32'd0, H[8*(l3_off + 8'd8) +: 256]};
    wire [15:0]  ent = fold16(is_v6 ? ent_v6 : ent_v4);

    // VXLAN encapsulation, 50 bytes in wire order (first byte at the bottom):
    wire [399:0] vxh = {
        // VXLAN: flags 0x08, 3 reserved bytes, VNI (24 bits), reserved
        8'd0, vni[7:0], vni[15:8], vni[23:16], 8'd0, 8'd0, 8'd0, 8'h08,
        // UDP: sport (entropy), dport 4789 (0x12B5), length, checksum 0
        16'd0, udp_len_r[7:0], udp_len_r[15:8], 8'hB5, 8'h12, sport[7:0], sport[15:8],
        // IPv4 addresses: dst rip, src my_ip
        rip[7:0], rip[15:8], rip[23:16], rip[31:24], my_ip[7:0], my_ip[15:8], my_ip[23:16], my_ip[31:24],
        // IPv4: checksum, protocol 17 (UDP), TTL 64, flags/frag 0x4000 (DF), id 0, total length, 45 00
        csum[7:0], csum[15:8], 8'h11, 8'd64, 8'h00, 8'h40, 8'h00, 8'h00, ip_len_r[7:0], ip_len_r[15:8], 8'h00, 8'h45,
        // Ethernet: type 0x0800, src my_mac
        8'h00, 8'h08, my_mac[7:0], my_mac[15:8], my_mac[23:16], my_mac[31:24], my_mac[39:32], my_mac[47:40],
        // Ethernet: dst rmac
        rmac[7:0], rmac[15:8], rmac[23:16], rmac[31:24], rmac[39:32], rmac[47:40]};
    // rt_mac in wire order
    wire [47:0]  rt_mac_w = {rt_mac[7:0], rt_mac[15:8], rt_mac[23:16], rt_mac[31:24], rt_mac[39:32], rt_mac[47:40]};

    // mirror (act 11): Ethernet to the collector's leaf (dst = session router MAC, src = rt_mac), IPv4 or IPv6 carrier
    // (GRE source/destination of the session, protocol 47 or 50, TTL 64), GRE header 0x0000 + protocol 0x6558
    wire [16:0]  csumg2 = csumg1_r[15:0] + csumg1_r[19:16];
    wire [15:0]  csumg  = ~(csumg2[15:0] + csumg2[16]);
    wire [7:0]   gproto = enc11_r ? 8'd50 : 8'd47;                   // carrier protocol: ESP when the mirror is encrypted
    wire [111:0] eth_g = {
        // type 0x0800, src rt_mac
        8'h00, 8'h08, rt_mac_w,
        // dst: the session's router MAC
        rmac_g_r[7:0], rmac_g_r[15:8], rmac_g_r[23:16], rmac_g_r[31:24], rmac_g_r[39:32], rmac_g_r[47:40]};
    wire [159:0] iph_g = {
        // dst, src addresses
        gdip_r[7:0], gdip_r[15:8], gdip_r[23:16], gdip_r[31:24], gsip_r[7:0], gsip_r[15:8], gsip_r[23:16], gsip_r[31:24],
        // checksum, protocol, TTL 64, flags/frag 0x4000 (DF), id 0, total length, 45 00
        csumg[7:0], csumg[15:8], gproto, 8'd64, 8'h00, 8'h40, 8'h00, 8'h00, totg_r[7:0], totg_r[15:8], 8'h00, 8'h45};
    wire [31:0]  gre = {8'h58, 8'h65, 8'h00, 8'h00};                 // GRE: flags/version 0, protocol 0x6558 (TEB)
    wire [111:0] eth_g6 = {8'hDD, 8'h86, eth_g[95:0]};               // the same Ethernet header with type 0x86DD
    wire [319:0] iph_g6 = {
        // dst, src addresses (tables hold them big-endian)
        rev16(gdip6_r), rev16(gsip6_r),
        // hop limit 64, next header, payload length (in totg_r), flow label 0, traffic class 0, version 6
        8'd64, gproto, totg_r[7:0], totg_r[15:8], 8'h00, 8'h00, 8'h00, 8'h60};
    // routed frames: dst dmac, src rt_mac
    wire [95:0]  rt_macs = {rt_mac_w,
                            dmac[7:0], dmac[15:8], dmac[23:16], dmac[31:24], dmac[39:32], dmac[47:40]};

    // ARP reply / neighbour advertisement to the requester (its source MAC), from rt_mac
    wire [95:0]  rp_macs = {rt_mac_w, eth_r[95:48]};

    // the modified (inner) IP header: TTL / hop limit - 1 for the routing actions, length and protocol / next header for
    // ESP insertion (enc) and removal (pop). IPv4: total length bytes 2..3, TTL byte 8, protocol byte 9;
    // IPv6: payload length bytes 4..5, next header byte 6, hop limit byte 7.
    reg  [319:0] iph_mod;
    reg  [15:0]  ipl4, ipl6;                         // the new IPv4 total length / IPv6 payload length
    always @* begin
        iph_mod = iph_r;
        if (act == 4'd7 || act == 4'd8) begin
            if (v6_r) iph_mod[8*7 +: 8] = iph_r[8*7 +: 8] - 8'd1;
            else iph_mod[8*8 +: 8] = iph_r[8*8 +: 8] - 8'd1;
        end
        ipl4 = {iph_r[8*2 +: 8], iph_r[8*3 +: 8]};
        ipl6 = {iph_r[8*4 +: 8], iph_r[8*5 +: 8]};
        if (enc) begin
            ipl4 = ipl4 + esp_extra_r;
            ipl6 = ipl6 + esp_extra_r;
            if (v6_r) iph_mod[8*6 +: 8] = 8'd50;
            else iph_mod[8*9 +: 8] = 8'd50;
        end
        if (pop) begin
            ipl4 = ipl4 - 16'd34 - {14'd0, ppad};
            ipl6 = ipl6 - 16'd34 - {14'd0, ppad};
            if (v6_r) iph_mod[8*6 +: 8] = pnh;
            else iph_mod[8*9 +: 8] = pnh;
        end
        if (v6_r) begin
            iph_mod[8*4 +: 8] = ipl6[15:8];
            iph_mod[8*5 +: 8] = ipl6[7:0];
        end
        else begin
            iph_mod[8*2 +: 8] = ipl4[15:8];
            iph_mod[8*3 +: 8] = ipl4[7:0];
        end
    end

    // ARP reply (28 bytes). For action 10 iph_r holds the ARP packet of the request.
    wire [223:0] arp_body = {
        // tpa = request's spa (bytes 14..17), tha = request's sha (bytes 8..13), spa = request's tpa (bytes 24..27)
        iph_r[8*14 +: 32], iph_r[8*8 +: 48], iph_r[8*24 +: 32],
        // sha = rt_mac
        rt_mac_w,
        // op 2 (reply), plen 4, hlen 6, ptype 0x0800, htype 1
        8'h02, 8'h00, 8'h04, 8'h06, 8'h00, 8'h08, 8'h01, 8'h00};
    // neighbour advertisement: IPv6 header + ICMPv6 (72 bytes)
    wire [16:0]  naf = {1'b0, tot_r[15:0]} + {12'd0, tot_r[20:16]};
    wire [15:0]  na_csum = ~(naf[15:0] + {15'd0, naf[16]});
    wire [575:0] na_body = {
        // option: target link-layer address (type 2, length 1), rt_mac
        rt_mac_w, 8'h01, 8'h02,
        // target address, flags R+S+O (0xE0) + reserved, checksum, code 0, type 136 (0x88)
        ns_tgt_r, 8'h00, 8'h00, 8'h00, 8'hE0, na_csum[7:0], na_csum[15:8], 8'h00, 8'h88,
        // IPv6: dst = solicitor (its source), src = target
        iph_r[8*8 +: 128], ns_tgt_r,
        // hop limit 255, next header 58 (ICMPv6), payload length 32, flow label / traffic class 0, version 6
        8'hFF, 8'h3A, 8'h20, 8'h00, 8'h00, 8'h00, 8'h00, 8'h60};
    wire         l3_tagged = (vid != 12'd0);          // action 7: push a tag unless vid is 0
    wire [16:0]  hf = {1'b0, hsum_r[15:0]} + {13'd0, hsum_r[19:16]};
    wire [15:0]  ck_out = ~(hf[15:0] + {15'd0, hf[16]});
    reg  [319:0] iph_fin;                            // modified IP header with the IPv4 checksum (bytes 10..11) recomputed
    always @* begin
        iph_fin = iph_out_r;
        if (!v6_r) begin
            iph_fin[8*10 +: 8] = ck_out[15:8];
            iph_fin[8*11 +: 8] = ck_out[7:0];
        end
    end
    // ESP header + IV (16 bytes): SPI, seq[31:0] (big-endian), IV = the 64-bit seq (big-endian)
    wire [127:0] esp_hdr = {
        // IV = seq64
        eseq_r[7:0], eseq_r[15:8], eseq_r[23:16], eseq_r[31:24], eseq_r[39:32], eseq_r[47:40], eseq_r[55:48], eseq_r[63:56],
        // seq32
        eseq_r[7:0], eseq_r[15:8], eseq_r[23:16], eseq_r[31:24],
        // SPI
        espi_r[7:0], espi_r[15:8], espi_r[23:16], espi_r[31:24]};
    wire [7:0]   k_pop = pop ? 8'd16 : 8'd0;         // ESP header + IV skipped on the pop paths

    // ------------------------------------------------------------------
    // A assembly per action (combinational, registered in H3): n_A = the new head, n_alen = its length, n_k = input
    // bytes it replaces. Concatenations are in wire order, first byte at the right.
    // ------------------------------------------------------------------
    reg  [1023:0] n_A;
    reg  [7:0]   n_alen, n_k;
    always @* begin
        n_A = 1024'd0;
        n_alen = 8'd0;
        n_k = 8'd0;
        case (act)
            // tag operations on the outer header
            4'd2: begin
                n_A = {928'd0, tag, eth_r};
                n_alen = 8'd16;
                n_k = tag0_r ? 8'd16 : 8'd12;
            end
            4'd3: begin
                n_A = {928'd0, tag, eth_r};
                n_alen = 8'd16;
                n_k = 8'd12;
            end
            4'd4: begin
                n_A = {928'd0, eth_r};
                n_alen = 8'd12;
                n_k = tag0_r ? 8'd16 : 8'd12;
            end
            // VXLAN encapsulation: 50-byte header, then the frame without its outer tag
            4'd5: begin
                n_A = {528'd0, eth_r, vxh};
                n_alen = 8'd62;
                n_k = tag0_r ? 8'd16 : 8'd12;
            end
            // decapsulation (+ control tag for 9): inner macs + tag(s), then the inner ethertype on (62); with the ESP
            // pop the rewritten inner IP header too, skipping the 16 ESP bytes behind it
            // (100 = 50 + 14 + 20 + 16, 120 = 50 + 14 + 40 + 16)
            4'd6: if (!pop) begin
                      n_A = {896'd0, tag, inner_macs_r};
                      n_alen = 8'd16;
                      n_k = 8'd62;
                  end
                  else if (v6_r) begin
                      n_A = {560'd0, iph_fin, ietype_r, tag, inner_macs_r};
                      n_alen = 8'd58;
                      n_k = 8'd120;
                  end
                  else begin
                      n_A = {720'd0, iph_fin[159:0], ietype_r, tag, inner_macs_r};
                      n_alen = 8'd38;
                      n_k = 8'd100;
                  end
            4'd9: if (!pop) begin
                      n_A = {864'd0, tag, ctag, inner_macs_r};
                      n_alen = 8'd20;
                      n_k = 8'd62;
                  end
                  else if (v6_r) begin
                      n_A = {528'd0, iph_fin, ietype_r, tag, ctag, inner_macs_r};
                      n_alen = 8'd62;
                      n_k = 8'd120;
                  end
                  else begin
                      n_A = {688'd0, iph_fin[159:0], ietype_r, tag, ctag, inner_macs_r};
                      n_alen = 8'd42;
                      n_k = 8'd100;
                  end
            // routing to a local VLAN: new macs, optional tag, ethertype, rewritten IP header
            4'd7: begin
                if (l3_tagged) begin
                    n_A = {560'd0, iph_fin, etype_r, tag, rt_macs};
                    n_alen = 8'd18 + iplen_r;
                end
                else begin
                    n_A = {592'd0, iph_fin, etype_r, rt_macs};
                    n_alen = 8'd14 + iplen_r;
                end
                n_k = l3_r + iplen_r + k_pop;
            end
            // routing into the L3VNI: VXLAN header, new macs, ethertype, rewritten IP header, [ESP header + IV]
            4'd8: if (!enc) begin
                      n_A = {192'd0, iph_fin, etype_r, rt_macs, vxh};
                      n_alen = 8'd64 + iplen_r;
                      n_k = l3_r + iplen_r;
                  end
                  else if (v6_r) begin
                      n_A = {64'd0, esp_hdr, iph_fin, etype_r, rt_macs, vxh};
                      n_alen = 8'd120;
                      n_k = l3_r + 8'd40;
                  end
                  else begin
                      n_A = {224'd0, esp_hdr, iph_fin[159:0], etype_r, rt_macs, vxh};
                      n_alen = 8'd100;
                      n_k = l3_r + 8'd20;
                  end
            // mirror: VXLAN + Ethernet + IPv4/IPv6 carrier + [ESP] + GRE in front of the (inner) frame
            4'd11: begin
                n_k = dcp ? 8'd50 : 8'd0;
                case ({gv6_r, enc11_r})
                    2'b00: begin                                 // 50 + 14 + 20 + 4
                        n_A = {320'd0, gre, iph_g, eth_g, vxh};
                        n_alen = 8'd88;
                    end
                    2'b01: begin                                 // + 16 ESP
                        n_A = {192'd0, gre, esp_hdr, iph_g, eth_g, vxh};
                        n_alen = 8'd104;
                    end
                    2'b10: begin                                 // 50 + 14 + 40 + 4
                        n_A = {160'd0, gre, iph_g6, eth_g6, vxh};
                        n_alen = 8'd108;
                    end
                    default: begin                               // + 16 ESP
                        n_A = {32'd0, gre, esp_hdr, iph_g6, eth_g6, vxh};
                        n_alen = 8'd124;
                    end
                endcase
            end
            // answer: the whole output is A (macs, optional tag, ethertype, ARP reply 28 / NA 72 bytes)
            4'd10: begin
                if (v6_r) begin
                    if (tag0_r) begin
                        n_A = {304'd0, na_body, 8'hDD, 8'h86, tag, rp_macs};
                        n_alen = 8'd90;
                    end
                    else begin
                        n_A = {336'd0, na_body, 8'hDD, 8'h86, rp_macs};
                        n_alen = 8'd86;
                    end
                end else begin
                    if (tag0_r) begin
                        n_A = {656'd0, arp_body, 8'h06, 8'h08, tag, rp_macs};
                        n_alen = 8'd46;
                    end
                    else begin
                        n_A = {688'd0, arp_body, 8'h06, 8'h08, rp_macs};
                        n_alen = 8'd42;
                    end
                end
            end
            default: ;
        endcase
    end
    // output length: the answer is A alone; otherwise A + the input behind kskip (the pop also drops the trailer)
    wire [16:0]  n_out_len = (act == 4'd10) ? {9'd0, n_alen} :
                             {9'd0, n_alen} + {1'b0, in_len} - {9'd0, n_k} - (pop ? {15'd0, ppad} + 17'd2 : 17'd0);
    // input byte offset of output byte 0 (negative: inside A); the answer never needs an input byte
    wire signed [17:0] n_b_lo = (act == 4'd10) ? -18'sd4096 : $signed({10'd0, n_k}) - $signed({10'd0, n_alen});
    wire signed [17:0] b_lo_n = b_lo + 18'sd32;

    // ------------------------------------------------------------------
    // Control
    // ------------------------------------------------------------------
    wire emit = active && a_ready && have_in && (!is_last || in_done) && (act != 4'd1);   // an output word can be formed
    wire fire = emit && (!ov || ordy);                                                     // ... and is accepted
    wire start = iv && irdy && !active;             // a new frame's first word is being accepted this cycle
    // next values of in_cnt and in_lim, so that the compare feeding irdy is registered (irdy -> FIFO read pointer is a
    // short path)
    wire        base_adv = fire && (w_lo > 0) && (w_lo[15:0] > in_base);      // the ring can release words below w_lo
    wire [15:0] in_cnt_n = start ? 16'd1 : (iv && irdy && active) ? in_cnt + 16'd1 : in_cnt;
    wire [15:0] in_lim_n = start ? 16'd4 : base_adv ? w_lo[15:0] + 16'd4 : in_lim;

    always @(posedge clk) begin
        in_lim <= in_lim_n;
        in_lt <= (in_cnt_n < in_lim_n);
        sync_clr <= {sync_clr[1:0], clr};
        if (ov && ordy) ov <= 1'b0;

        // ---- input: store the word in the ring; the sop word also loads the descriptor and resets the frame state ----
        if (iv && irdy) begin
            case (active ? in_cnt[1:0] : 2'd0)
                2'd0: buf0 <= id;
                2'd1: buf1 <= id;
                2'd2: buf2 <= id;
                default: buf3 <= id;
            endcase
            if (!active) begin
                active <= 1'b1;
                in_cnt <= 16'd1;
                in_done <= ieop;
                in_err <= ierr;
                in_len <= {2'd0, d_len};
                act <= d_act;
                vid <= d_vid;
                pcp <= d_pcp;
                vni <= d_vni;
                dmac <= d_dmac;
                rip <= d_rip;
                rmac <= d_rmac;
                dcp <= d_dcp;
                out_pos <= 16'd0;
                in_base <= 16'd0;
                a_ready <= 1'b0;
                h1 <= 1'b0;
                h2 <= 1'b0;
                h3 <= 1'b0;
                if (d_act == 4'd1) cd <= cd + 32'd1;
            end else begin
                in_cnt <= in_cnt + 16'd1;
                if (ieop) in_done <= 1'b1;
                if (ierr) in_err <= 1'b1;
            end
        end

        // ---- head build pipeline: H1 (field extraction) -> H2 (sums) -> H2b (totals) -> H3 (assembly) ----
        h1 <= active && !a_ready && !h1 && !h2 && !h2b && !h3 && head_words_in && (act != 4'd1);
        if (h1 && !start) begin
            tag0_r <= tag0;
            v6_r <= is_v6;
            l3_r <= l3_off;
            iplen_r <= iplen;
            etype_r <= etype;
            iph_r <= iph_in;
            eth_r <= buf0[95:0];
            inner_macs_r <= H[8*50 +: 96];
            ns_tgt_r <= H[8*(l3_off + 8'd48) +: 128];
            esp_extra_r <= esp_extra;
            ietype_r <= H[8*62 +: 16];
            onh_r <= is_v6 ? iph_in[8*6 +: 8] : iph_in[8*9 +: 8];
            if (act != 4'd11) begin
                esalt_r <= q_esa[127:96];
                espi_r <= q_esa[95:64];
                eseq_r <= q_esa[63:0];
            end
            enc11_r <= enc11;
            gsa_r <= s_sa;
            // 0xC000 | 14-bit fold of the entropy hash (the two top bits of the fold are xored into bits 13:12)
            sport <= 16'hC000 | {2'd0, ent[13:0] ^ {2'd0, ent[15:14], 10'd0}};
        end
        h2 <= h1 && active && !a_ready && !start;
        if (h2 && !start) begin
            s_tgt_r <= sum8w(ns_tgt_r);
            s_src_r <= sum8w(iph_r[8*8 +: 128]);
            // outer IPv4 total length = inner + 20 + 8 + 8, UDP length = inner + 8 + 8
            inner_len_r <= inner_len_h2;
            ip_len_r <= inner_len_h2 + 16'd36;
            udp_len_r <= inner_len_h2 + 16'd16;
            if (act == 4'd11) begin                  // outer from the session; GRE carrier header and its checksum
                rip <= s_vtep_ip;
                rmac <= s_vtep_mac;
                vni <= s_vni;
                gsip_r <= s_gsip;
                gdip_r <= s_gdip;
                rmac_g_r <= s_rmac;
                gv6_r <= s_v6;
                gsip6_r <= s_gsip6;
                gdip6_r <= s_gdip6;
                // IPv6: payload length (GRE + frame); IPv4: total length
                totg_r <= s_v6 ? inner_len_h2 - 16'd54 : inner_len_h2 - 16'd14;
                // the session's SA (read address known since H1)
                esalt_r <= q_esa[127:96];
                espi_r <= q_esa[95:64];
                eseq_r <= q_esa[63:0];
            end
            iph_out_r <= iph_mod;
        end
        h2b <= h2 && active && !a_ready && !start;
        if (h2b && !start) begin
            // NA: the target is in the pseudo header (source) and in the body, hence twice
            tot_r <= {s_tgt_r, 1'b0} + {1'b0, s_src_r} + {1'b0, s_mc};
            hsum_r <= hsum(iph_out_r);
            // outer IPv4 header: 0x4500, length, 0x4000 (DF), 0x4011 (TTL 64, UDP), addresses
            csum1_r <= 20'h4500 + ip_len_r + 20'h4000 + 20'h4011 + my_ip[31:16] + my_ip[15:0] + rip_e[31:16] + rip_e[15:0];
            // GRE carrier IPv4 header: total length = inner - 14 (Ethernet replaced), TTL 64, protocol 47/50
            csumg1_r <= 20'h4500 + (inner_len_r - 16'd14) + 20'h4000 + {12'h40, gproto}
                        + gsip_r[31:16] + gsip_r[15:0] + gdip_r[31:16] + gdip_r[15:0];
        end
        h3 <= h2b && active && !a_ready && !start;
        if (h3 && !start) begin
            A <= n_A;
            alen <= n_alen;
            kskip <= n_k;
            a_ready <= 1'b1;
            out_len <= n_out_len[15:0];
            b_lo <= n_b_lo;
            w_hi <= (n_b_lo + 18'sd31) >>> 5;
            is_last <= (16'd32 >= n_out_len[15:0]);
            amask <= mask_at(16'd0, n_alen);
        end

        // ---- output: one word per fire, window advanced by 32 bytes ----
        if (fire) begin
            ov <= 1'b1;
            osop <= (out_pos == 16'd0);
            oeop <= is_last;
            olb <= is_last ? last_lb : 6'd32;
            od <= outw;
            oerr <= in_err;
            if (out_pos == 16'd0) begin
                // engine command: plaintext starts behind VXLAN 50 + Ethernet 14 + IP header + ESP header/IV 16
                oc_esp <= enc || enc11_r;
                oc_sa <= enc11_r ? gsa_r : vid[7:0];
                oc_p <= 14'd80 + (enc11_r ? (gv6_r ? 14'd40 : 14'd20) : {6'd0, iplen_r});
                oc_len <= out_len[13:0];
                oc_nh <= enc11_r ? 8'd47 : onh_r;
                oc_seq <= eseq_r;
                oc_spi <= espi_r;
                oc_salt <= esalt_r;
            end
            out_pos <= out_pos + 16'd32;
            b_lo <= b_lo_n;
            w_hi <= (b_lo_n + 18'sd31) >>> 5;
            is_last <= (out_pos + 16'd64 >= out_len);
            amask <= mask_at(out_pos + 16'd32, alen);
            if (base_adv) in_base <= w_lo[15:0];
            if (is_last) begin
                active <= 1'b0;
                cf <= cf + 32'd1;
                if (act == 4'd5 || act == 4'd8 || act == 4'd11) ce <= ce + 32'd1;
                if (act == 4'd6 || act == 4'd9) cx <= cx + 32'd1;
            end
        end
        if (active && act == 4'd1 && in_done) active <= 1'b0;                      // drop: done once the input is sunk
        if (start) begin
            h1 <= 1'b0;
            h2 <= 1'b0;
            h2b <= 1'b0;
            h3 <= 1'b0;
        end
        if (sync_clr[1] ^ sync_clr[2]) begin
            cf <= 0;
            cd <= 0;
            ce <= 0;
            cx <= 0;
        end
    end
    // the SA's sequence number advances with every encrypted frame
    assign esa_wb = fire && (out_pos == 16'd0) && (enc || enc11_r);
    assign n_frames = cf;
    assign n_drop = cd;
    assign n_encap = ce;
    assign n_decap = cx;
endmodule
