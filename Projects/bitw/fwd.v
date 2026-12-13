// =====================================================================================================================
// fwd.v - forwarding engine of one side (the "lookup" half of the EVPN leaf)
// =====================================================================================================================
//
// Position in the datapath (one instance per side, in that side's receive clock domain):
//
//     rx_mac --> [gcm_rx, fabric side only] --> fwd --> fw_fifo x / h / m --> (other side's) fw_arb / fw_repl -> frame_edit
//
// fwd does not modify frames. It looks at the first four 256-bit words of every frame, runs a fixed-latency lookup
// pipeline over host-written tables and produces a *descriptor* per frame that tells the frame editor on the transmit
// side what to do (tag operations, VXLAN encap/decap, routing rewrite, ...). The frame itself is delayed by DLY cycles
// in a shift register so that its words leave together with the decision:
//   - en_x / en_h / en_m say which of the three output FIFOs the frame goes into (valid from the delayed sop word on),
//   - desc_x / desc_h / desc_m carry the descriptor incl. the frame length (valid with the delayed eop word, which is
//     exactly when fw_fifo samples it).
// Destinations:  x = across to the other side,  h = hairpin back towards this side's own link partner (NIC side only:
// punts to the control VF, injected frames to the workload VLANs, locally routed frames, ARP/ND answers),
// m = a mirror copy towards the fabric transmitter.
//
// Frame-word stream convention ("fw"): iv/isop/ieop/ierr, 256-bit words, ilb = valid bytes in the last word (1..32).
// Byte i of a word is bits [8i+7:8i] and is the first on the wire, so multi-byte header fields are assembled
// explicitly from single bytes below (e.g. {Fx[8*12 +: 8], Fx[8*13 +: 8]} is the big-endian ethertype).
//
// Parameters:  SIDE_N = 1: this is the NIC side (frames from the workloads and the control VF); 0: fabric side.
//              DLY    = frame delay in cycles (must cover the lookup pipeline + result FIFO; checked by sim/tb_fwd.v).
//              TB     = token-bucket refill period is 2^TB cycles.      NR = number of mirror/encrypt ACL rules.
//
// ---------------------------------------------------------------------------------------------------------------------
// Forwarding rules (fwd_en; with fwd_en = 0 everything goes across unchanged, act 0)
// ---------------------------------------------------------------------------------------------------------------------
//  NIC side   control-VLAN frame (inject, punt_en): pop the tag; inner tag -> h (workload VLAN), none -> x (underlay)
//             VLAN entry missing -> drop;  punt_all -> punt (push control tag, h)
//             dst = gateway MAC: IPv4/IPv6 with routing enabled, not to the SVI address, TTL > 1 -> route in the VLAN's
//               VRF (next hop local -> h act 7; remote -> x act 8 into the L3VNI; punt/miss -> punt); else -> punt
//             ARP request for the SVI address / neighbour solicitation for an address with a "self" route (resp_en):
//               answered by the card (h act 10: the editor builds the reply from the request); not punted, not flooded
//             broadcast/multicast -> VXLAN flood (x, replicated on the fabric TX side to every VTEP of the VLAN's flood
//               list by fw_repl) + punt copy (h)
//             unicast: MAC hit remote -> x act 5 (L2VNI); hit local -> h pass; miss -> flood (no punt copy)
//             IPv6 is routed the same way (16 hash tables for the prefix lengths in L6 + default); link-local and
//               multicast destinations and the SVI's own addresses (/128 punt routes from the host) are punted
//  Fabric     IPv4 to my VTEP IP, UDP 4789: VNI miss -> drop
//             L2VNI: inner dst = gateway MAC -> route (local next hop -> x act 7 on the decapsulated frame, else punt
//               act 9 = decap + control tag + VLAN tag); otherwise deliver to the VLAN (x act 6; a remote MAC hit is
//               dropped = split horizon)
//             L3VNI: route in the VNI's VRF: local -> x act 7; else raw punt (x act 3)
//             anything else from the fabric (ARP, IPv6, BGP, ICMP, LLDP, ...) -> punt raw (x act 3)
//
// Action codes (interpreted by frame_edit, edit.v):
//   0 pass / hairpin   1 drop   2 swap outer TCI   3 push (control) tag = punt   4 pop tag = inject
//   5 VXLAN encap (L2VNI, VTEP from the descriptor; with the replicate flag: flood, VTEPs from the flood list)
//   6 VXLAN decap + push VLAN tag   7 route to a local VLAN (MAC rewrite, TTL-1, checksum)   8 route into an L3VNI
//   9 VXLAN decap + control tag + VLAN tag (punt of a decapsulated frame)   10 ARP reply / neighbour advertisement
//   11 mirror copy (GRE over VXLAN to the session's collector)
//
// ---------------------------------------------------------------------------------------------------------------------
// Descriptor (199 bits, same layout for desc_x / desc_h / desc_m)
// ---------------------------------------------------------------------------------------------------------------------
//   [198:187] flood list start index (table 12)     [186] replicate (fw_repl stores the frame and replays it per VTEP)
//   [185:172] len   frame length in bytes (14 bits, from the delayed stream)
//   [171]     dcp   the frame is VXLAN encapsulated (inner Ethernet at byte 50, inner IP at 64) - for acts 7, 8, 11
//   [170:123] rmac  outer destination MAC for an encapsulation (VTEP's underlay MAC)
//   [122:91]  rip   outer destination IP (VTEP IP); for act 7 on the fabric side [10:0] carry the ESP pop fields
//   [90:43]   dmac  new inner destination MAC (routing); for acts 6/9 on the fabric side [10:0] carry the pop fields
//   [42:19]   vni   VNI for an encapsulation
//   [18:16]   pcp   PCP of a pushed tag
//   [15:4]    vid   VLAN id of a pushed tag; act 8: [11] = encrypt, [7:0] = SA; act 11: [3:0] = mirror session
//   [3:0]     act   action code (see above)
//   ESP pop fields = {1'b1 pop, next header[7:0], pad length[1:0]} (from the decryption engine, isb_*).
//
// ---------------------------------------------------------------------------------------------------------------------
// Tables (host writes through tbl_writer: tw_sel = table number, tw_addr = index, tw_data = 128-bit word)
// ---------------------------------------------------------------------------------------------------------------------
//   0  VLAN     4096 x 80   [0] valid [1] l3_en [2] punt_all [3] flood_v [15:4] flood list start [23:16] vrf
//                           [47:24] l2vni [79:48] svi_ip        (index = VLAN id / bridge domain)
//   1,2 MAC     2 ways x 2048 x 92   [63:0] key = {mac, 4'b0, bd} [64] valid [65] remote [79:72] vtep [91:80] vid
//                           (way k of hash crc32_8b(key): way 0 at h[10:0], way 1 at h[26:16])
//   3,4 VNI     2 ways x 512 x 48    [23:0] vni [24] valid [25] l3 (L3VNI) [39:28] vid [47:40] vrf   (fabric side)
//   5  VTEP     256 x 80    [31:0] ip [79:32] underlay mac
//   6  routes   25 tables (prefix length 8..32, tw_addr[13:9] = length - 8) x 512 x 64
//                           [31:0] prefix [39:32] vrf [47:40] len [48] valid [63:52] next-hop index
//   7  default4 256 x 16    per VRF: [0] valid [15:4] next-hop index
//   8  next hop 4096 x 96   [1:0] type (0 punt 1 local 2 remote 3 drop) [2] self (an address of the SVI: ND answered)
//                           [15:4] vid [63:16] dmac [71:64] vtep [95:72] vni
//   9  IPv6 route low half  the low 128 bits of an IPv6 route entry are held here and committed by the table-10 write
//   10 routes6  16 tables (lengths in L6, tw_addr[13:9] = table) x 512 x 160
//                           [127:0] prefix [135:128] vrf [143:136] len [144] valid [159:148] next-hop index
//   11 default6 256 x 16    per VRF, as table 7
//   12 flood lists          read by fw_repl (repl.v), not here
//   13 mirror/encrypt ACL   NR rules x 6 words (index {rule[7:3], word[2:0]}):
//                           0 src IP value  1 src IP mask  2 dst IP value  3 dst IP mask  (IPv4 in the low 32 bits)
//                           4 {proto value[127:120], proto mask[119:112], sport value[111:96], mask[95:80],
//                              dport value[79:64], mask[63:48], VNI value[47:24], VNI mask[23:0]}
//                           5 {[0] valid, [1] match frames from the NIC, [2] from the fabric, [5:4] IP version
//                              (0 any, 1 v4, 2 v6), [23:16] index, [25:24] action}
//                           action 0 = mirror (index = session, act 11 copy towards the fabric), 1 = encrypt (index = SA;
//                           crypto_en): a frame routed into an L3VNI (act 8) gets vid[11] set and the SA in vid[7:0]
//   14, 15 editor session table / SA table: written in the transmit clock domains, not here
//
// ---------------------------------------------------------------------------------------------------------------------
// Side features
// ---------------------------------------------------------------------------------------------------------------------
// Activity / learning (NIC side): the source MAC of every workload frame is looked up too (own copy of the MAC table);
//   a hit on a local entry sets the entry's activity bit, a miss (or a hit on a remote entry = MAC move) queues
//   {vid, mac} in the learn FIFO for the host. The source IP is looked up in a copy of the /32 route table of the VLAN's
//   VRF (the sender IP for ARP): a hit sets that slot's activity bit (= the neighbour is alive); the same for IPv6 /128.
//   The host reads the bitmaps word by word with clear-on-capture (act_addr, act_cap toggle -> act_q) and pops the learn
//   FIFO (learn_q, learn_pop toggle).
// Punt rate limit (both sides): a token bucket admits punts; plim = {burst[31:16], tokens added every 2^TB cycles[15:0]},
//   rate 0 = unlimited. A punt without a token is dropped (counted in n_rlim); the flood copy of a BUM frame still goes.
// Mirroring (mirror_en): the NR ACL rules are matched at launch against {VNI (fabric side: the VXLAN VNI, NIC side: the
//   VLAN id), IP version, source IP, destination IP, protocol, source port, destination port} of the frame (inner headers
//   on the fabric side). The lowest matching rule adds a copy of the frame towards the fabric transmitter (en_m, act 11
//   with the rule's mirror session); the editor there wraps it in VXLAN + Ethernet + IP + GRE to the session's target.
// Fabric side ESP: the decryption engine ahead of this engine reports with the eop word that the frame was ESP (isb_*);
//   the next header and pad length go into the descriptor's pop fields (dmac[10:0] for acts 6/9, rip[10:0] for act 7)
//   when the descriptor is read out.
//
// Counters (clear with a toggle on clr): n_punt n_inject n_flood n_l2 n_l3 n_drop n_dcp n_miss n_resp n_rlim n_mirror.
// =====================================================================================================================
module fwd #(parameter SIDE_N = 1, DLY = 30, TB = 16, NR = 16) (
    input  wire         clk, clr,                   // clr: toggle clears the counters (comes from the host clock domain)
    input  wire         fwd_en,                     // 0: pass-through (everything across, act 0)
    input  wire         punt_en,                    // control VLAN inject / punt copies of floods enabled
    input  wire         resp_en,                    // ARP/ND responder enabled
    input  wire         mirror_en,                  // mirror ACL actions enabled
    input  wire         crypto_en,                  // encrypt ACL actions enabled
    input  wire         isb_esp,                    // with ieop: the frame carried ESP and was decrypted (fabric side)
    input  wire [7:0]   isb_nh,                     //   its ESP next header
    input  wire [1:0]   isb_pad,                    //   its ESP pad length
    input  wire [31:0]  plim,                       // punt rate limit {burst, tokens per 2^TB cycles}, 0 = unlimited
    input  wire [47:0]  gw_mac,                     // anycast gateway MAC (routing trigger)
    input  wire [31:0]  my_ip,                      // my VTEP IP (VXLAN termination)
    input  wire [11:0]  ctl_vid,                    // control VLAN id (punt / inject)
    input  wire [2:0]   ctl_pcp,
    // ---- table writes (this clock domain) ----
    input  wire         tw_we,
    input  wire [3:0]   tw_sel,
    input  wire [15:0]  tw_addr,
    input  wire [127:0] tw_data,
    // ---- frame in ----
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    // ---- delayed frame out + destinations ----
    // (registered together: the result-FIFO head mux must not feed the FIFO write ports directly)
    output reg          ov = 1'b0, osop = 1'b0, oeop = 1'b0, oerr = 1'b0,
    output reg  [5:0]   olb = 6'd0,
    output reg  [255:0] od = 256'd0,
    output reg          en_x = 1'b0, en_h = 1'b0, en_m = 1'b0,                 // destination enables, valid from sop
    output reg  [198:0] desc_x = 199'd0, desc_h = 199'd0, desc_m = 199'd0,   // descriptors (layout in the header), valid with eop
    // ---- activity bitmaps and learn FIFO (NIC side; toggles come from the host clock domain) ----
    input  wire [7:0]   act_addr,                   // 32-bit word: 0..127 MAC slots {way, index}, 128..143 /32 route slots,
                                                    //   144..159 /128 route slots
    input  wire         act_cap,                    // toggle: capture act_addr's word into act_q and clear it
    input  wire         learn_pop,                  // toggle: pop the learn FIFO head
    output reg  [31:0]  act_q = 32'd0,
    output wire [63:0]  learn_q,                    // {valid, 3'b0, vid[11:0], mac[47:0]}
    // ---- counters ----
    output wire [31:0]  n_punt, n_inject, n_flood, n_l2, n_l3, n_drop, n_dcp, n_miss, n_resp, n_rlim, n_mirror, dbg
);
    `include "hash32.v"

    // The small per-stage pipelines stay flops: inferred into MLAB shift registers they absorb the register after a
    // compare or mux and the MLAB write-data setup then fails timing (RAM q -> 64-bit compare -> MLAB).
    `define NOSR (* altera_attribute = "-name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)

    // ------------------------------------------------------------------------------------------------------------------
    // Launch: capture the first words of the frame; the lookup starts ("launches") when word 3 arrives or the frame
    // ends earlier (a frame of 1..3 words launches with its eop word).
    // ------------------------------------------------------------------------------------------------------------------
    reg [255:0] w0 = 0, w1 = 0, w2 = 0;             // words 0..2 of the current frame
    reg [15:0]  widx = 16'd0;                       // index of the next word
    reg         inframe = 1'b0;
    wire        launch = iv && ((inframe && widx == 16'd3) || (ieop && (isop || widx == 16'd1 || widx == 16'd2)));
    // words 0..3 of the frame at launch (missing words read as zero); word 3 is needed for an inner IPv6 destination
    wire [1023:0] Fx = isop ? {768'd0, id} :
                       (widx == 16'd1 ? {512'd0, id, w0} : (widx == 16'd2 ? {256'd0, id, w1, w0} : {id, w2, w1, w0}));
    always @(posedge clk) if (iv) begin
        if (isop) begin
            w0 <= id;
            widx <= 16'd1;
            inframe <= !ieop;
        end else begin
            if (widx == 16'd1) w1 <= id;
            if (widx == 16'd2) w2 <= id;
            widx <= widx + 16'd1;
            if (ieop) inframe <= 1'b0;
        end
    end

    // be16(f, off): the 16 bytes at byte offset off of the launch window as a big-endian 128-bit number (IPv6 address)
    function [127:0] be16;
        input [1023:0] f;
        input [7:0] off;
        integer i;
        begin
            for (i = 0; i < 16; i = i + 1) be16[8*(15-i) +: 8] = f[8*(off+i) +: 8];
        end
    endfunction

    // ------------------------------------------------------------------------------------------------------------------
    // Header field extraction from the launch window (wire byte order). Outer Ethernet header: dst 0..5, src 6..11,
    // ethertype 12..13 (or 802.1Q tag 12..15 and ethertype 16..17); l3 = offset of the IP header.
    // ------------------------------------------------------------------------------------------------------------------
    wire [47:0] dmac  = {Fx[7:0], Fx[15:8], Fx[23:16], Fx[31:24], Fx[39:32], Fx[47:40]};
    wire        bcast = Fx[0];                                              // group bit of the destination MAC
    wire        tag0  = (Fx[8*12 +: 16] == 16'h0081);                       // ethertype 0x8100 (bytes 0x81 0x00)
    wire [11:0] vid0  = {Fx[8*14 +: 4], Fx[8*15 +: 8]};
    wire [2:0]  pcp0  = Fx[8*14+5 +: 3];
    wire [15:0] etype = tag0 ? {Fx[8*16 +: 8], Fx[8*17 +: 8]} : {Fx[8*12 +: 8], Fx[8*13 +: 8]};
    wire        inner_tag = (Fx[8*16 +: 16] == 16'h0081);                   // a second tag behind the control tag
    wire [7:0]  l3 = tag0 ? 8'd18 : 8'd14;
    wire        is_ip4 = (etype == 16'h0800) && (Fx[8*l3 + 4 +: 4] == 4'd4);   // ethertype IPv4 and version nibble 4
    wire        is_ip6 = (etype == 16'h86DD) && (Fx[8*l3 + 4 +: 4] == 4'd6);
    wire [127:0] dip6  = be16(Fx, l3 + 8'd24), sip6 = be16(Fx, l3 + 8'd8);   // IPv6 dst at +24, src at +8
    wire [7:0]  ttl_x  = is_ip6 ? Fx[8*(l3 + 7) +: 8] : Fx[8*(l3 + 8) +: 8];   // TTL (IPv4 +8) or hop limit (IPv6 +7)
    wire        is_arp = (etype == 16'h0806);
    wire [7:0]  ttl    = Fx[8*(l3 + 8) +: 8];
    wire [7:0]  proto  = Fx[8*(l3 + 9) +: 8];                              // IPv4 protocol
    wire [31:0] dip    = {Fx[8*(l3+16) +: 8], Fx[8*(l3+17) +: 8], Fx[8*(l3+18) +: 8], Fx[8*(l3+19) +: 8]};
    wire [15:0] dport  = {Fx[8*(l3+22) +: 8], Fx[8*(l3+23) +: 8]};        // UDP destination port (+20 header, +2)
    // VXLAN to me: untagged IPv4, UDP 4789, my VTEP IP. Then: VXLAN header at 42 (VNI at 46..48), inner Ethernet at 50,
    // inner ethertype at 62..63, inner IP header at 64.
    wire        is_vx  = is_ip4 && !tag0 && (proto == 8'd17) && (dport == 16'd4789) && (dip == my_ip);
    wire [23:0] vni    = {Fx[8*46 +: 8], Fx[8*47 +: 8], Fx[8*48 +: 8]};
    wire [47:0] i_dmac = {Fx[8*50 +: 8], Fx[8*51 +: 8], Fx[8*52 +: 8], Fx[8*53 +: 8], Fx[8*54 +: 8], Fx[8*55 +: 8]};
    wire        i_bcast = Fx[8*50];
    wire [15:0] i_etype = {Fx[8*62 +: 8], Fx[8*63 +: 8]};
    wire        i_is_ip4 = (i_etype == 16'h0800) && (Fx[8*64 + 4 +: 4] == 4'd4);
    wire        i_is_ip6 = (i_etype == 16'h86DD) && (Fx[8*64 + 4 +: 4] == 4'd6);
    wire [127:0] i_dip6 = be16(Fx, 8'd88);                                  // 64 + 24
    wire [7:0]  i_ttl_x = i_is_ip6 ? Fx[8*71 +: 8] : Fx[8*72 +: 8];
    wire [7:0]  i_ttl  = Fx[8*72 +: 8];
    wire [31:0] i_dip  = {Fx[8*80 +: 8], Fx[8*81 +: 8], Fx[8*82 +: 8], Fx[8*83 +: 8]};   // 64 + 16
    wire        is_ctl = tag0 && (vid0 == ctl_vid);                        // frame on the control VLAN (inject)
    wire [47:0] smac  = {Fx[8*6 +: 8], Fx[8*7 +: 8], Fx[8*8 +: 8], Fx[8*9 +: 8], Fx[8*10 +: 8], Fx[8*11 +: 8]};
    wire [31:0] sip   = {Fx[8*(l3+12) +: 8], Fx[8*(l3+13) +: 8], Fx[8*(l3+14) +: 8], Fx[8*(l3+15) +: 8]};
    // ARP request / neighbour solicitation: the target takes the place of the destination IP in the context (so its
    // route is what gets looked up) and the ARP sender IP that of the source IP (activity).
    // ARP packet (after the 14/18-byte Ethernet header): opcode at +6..7, sender IP at +14..17, target IP at +24..27.
    // NS: IPv6 next header at +6 = 58 (ICMPv6), ICMPv6 type at +40 = 135, target address at +48.
    wire        is_arpreq = is_arp && (Fx[8*(l3+6) +: 16] == 16'h0100);                                   // opcode 1
    wire [31:0] arp_spa = {Fx[8*(l3+14) +: 8], Fx[8*(l3+15) +: 8], Fx[8*(l3+16) +: 8], Fx[8*(l3+17) +: 8]};
    wire [31:0] arp_tpa = {Fx[8*(l3+24) +: 8], Fx[8*(l3+25) +: 8], Fx[8*(l3+26) +: 8], Fx[8*(l3+27) +: 8]};
    wire        is_ns   = is_ip6 && (Fx[8*(l3+6) +: 8] == 8'd58) && (Fx[8*(l3+40) +: 8] == 8'd135);      // ICMPv6 type 135
    wire [127:0] ns_tgt = be16(Fx, l3 + 8'd48);
    wire [31:0] dip_c = is_arp ? arp_tpa : dip, sip_c = is_arp ? arp_spa : sip;
    wire [127:0] dip6_c = is_ns ? ns_tgt : dip6;

    // ------------------------------------------------------------------------------------------------------------------
    // Mirror / encrypt ACL: key at launch (P0), per-field compares at P1, rule select at P2, {hit, action, index} is then
    // carried in a side pipeline to the decision stage. On the fabric side the inner headers are matched (a_l3 = 64).
    // ------------------------------------------------------------------------------------------------------------------
    wire [7:0]   a_l3   = SIDE_N[0] ? l3 : 8'd64;
    wire         a_ip4  = SIDE_N[0] ? is_ip4 : i_is_ip4, a_ip6 = SIDE_N[0] ? is_ip6 : i_is_ip6;
    wire [7:0]   a_l4   = a_l3 + (a_ip6 ? 8'd40 : 8'd20);                  // L4 header offset (no IPv4 options, no v6 ext.)
    wire [7:0]   a_pr   = a_ip6 ? Fx[8*(a_l3+6) +: 8] : Fx[8*(a_l3+9) +: 8];
    wire [15:0]  a_sp   = {Fx[8*a_l4 +: 8], Fx[8*(a_l4+1) +: 8]}, a_dp = {Fx[8*(a_l4+2) +: 8], Fx[8*(a_l4+3) +: 8]};
    wire [31:0]  i_sip  = {Fx[8*76 +: 8], Fx[8*77 +: 8], Fx[8*78 +: 8], Fx[8*79 +: 8]};   // inner IPv4 src (64 + 12)
    wire [127:0] i_sip6 = be16(Fx, 8'd72);                                                   // inner IPv6 src (64 + 8)
    wire [127:0] a_sip  = a_ip6 ? (SIDE_N[0] ? sip6 : i_sip6) : a_ip4 ? {96'd0, SIDE_N[0] ? sip : i_sip} : 128'd0;
    wire [127:0] a_dip  = a_ip6 ? (SIDE_N[0] ? dip6 : i_dip6) : a_ip4 ? {96'd0, SIDE_N[0] ? dip : i_dip} : 128'd0;
    wire [23:0]  a_vni  = SIDE_N[0] ? {12'd0, vid0} : vni;
    wire [1:0]   a_ver  = a_ip4 ? 2'd1 : a_ip6 ? 2'd2 : 2'd0;
    // P0 -> P1: the ACL key registered
    `NOSR reg [127:0] ak_sip = 0, ak_dip = 0;
    `NOSR reg [23:0]  ak_vni = 0;
    `NOSR reg [7:0]   ak_pr = 0;
    `NOSR reg [15:0]  ak_sp = 0, ak_dp = 0;
    `NOSR reg [1:0]   ak_ver = 0;
    always @(posedge clk) begin
        ak_sip <= a_sip;
        ak_dip <= a_dip;
        ak_vni <= a_vni;
        ak_pr <= a_pr;
        ak_sp <= a_sp;
        ak_dp <= a_dp;
        ak_ver <= a_ver;
    end
    // rule storage (table 13): value / mask per field
    reg  [127:0] r_sv [0:NR-1], r_sm [0:NR-1], r_dv [0:NR-1], r_dm [0:NR-1];   // source / destination IP value, mask
    reg  [7:0]   r_pv [0:NR-1], r_pm [0:NR-1];                                 // protocol
    reg  [15:0]  r_spv [0:NR-1], r_spm [0:NR-1], r_dpv [0:NR-1], r_dpm [0:NR-1];   // source / destination port
    reg  [23:0]  r_vv [0:NR-1], r_vm [0:NR-1];                                 // VNI (or VLAN id)
    reg  [25:0]  r_fl [0:NR-1];                      // flags word 5: {action[25:24], idx[23:16], 4'b0, 2'b0, ver[5:4], 1'b0,
                                                     //   from fabric[2], from NIC[1], valid[0]}
    reg  [6:0]   r_m [0:NR-1];                       // P1: per-field matches {hdr, vni, dp, sp, pr, dip, sip}
    integer r;
    initial for (r = 0; r < NR; r = r + 1) begin
        r_sv[r] = 0; r_sm[r] = 0; r_dv[r] = 0; r_dm[r] = 0;
        r_pv[r] = 0; r_pm[r] = 0;
        r_spv[r] = 0; r_spm[r] = 0; r_dpv[r] = 0; r_dpm[r] = 0;
        r_vv[r] = 0; r_vm[r] = 0;
        r_fl[r] = 0; r_m[r] = 0;
    end
    wire we_acl = tw_we && tw_sel == 4'd13;
    always @(posedge clk) begin
        if (we_acl) case (tw_addr[2:0])                             // word within the rule; rule = tw_addr[7:3]
            3'd0: r_sv[tw_addr[7:3]] <= tw_data;
            3'd1: r_sm[tw_addr[7:3]] <= tw_data;
            3'd2: r_dv[tw_addr[7:3]] <= tw_data;
            3'd3: r_dm[tw_addr[7:3]] <= tw_data;
            3'd4: begin
                r_pv[tw_addr[7:3]] <= tw_data[127:120];
                r_pm[tw_addr[7:3]] <= tw_data[119:112];
                r_spv[tw_addr[7:3]] <= tw_data[111:96];
                r_spm[tw_addr[7:3]] <= tw_data[95:80];
                r_dpv[tw_addr[7:3]] <= tw_data[79:64];
                r_dpm[tw_addr[7:3]] <= tw_data[63:48];
                r_vv[tw_addr[7:3]] <= tw_data[47:24];
                r_vm[tw_addr[7:3]] <= tw_data[23:0];
            end
            3'd5: r_fl[tw_addr[7:3]] <= tw_data[25:0];
            default: ;
        endcase
        // P1: one match bit per field and rule (a masked compare: (key ^ value) & mask == 0)
        for (r = 0; r < NR; r = r + 1)
            r_m[r] <= {r_fl[r][0] && r_fl[r][SIDE_N[0] ? 1 : 2] && (r_fl[r][5:4] == 2'd0 || r_fl[r][5:4] == ak_ver),
                       ((ak_vni ^ r_vv[r]) & r_vm[r]) == 24'd0,
                       ((ak_dp ^ r_dpv[r]) & r_dpm[r]) == 16'd0,
                       ((ak_sp ^ r_spv[r]) & r_spm[r]) == 16'd0,
                       ((ak_pr ^ r_pv[r]) & r_pm[r]) == 8'd0,
                       ((ak_dip ^ r_dv[r]) & r_dm[r]) == 128'd0,
                       ((ak_sip ^ r_sv[r]) & r_sm[r]) == 128'd0};
    end
    // P2: rule select, lowest matching rule wins
    reg        acl_hit2 = 0;
    reg [1:0]  acl_act2 = 0;
    reg [7:0]  acl_idx2 = 0;
    always @(posedge clk) begin
        acl_hit2 <= 1'b0;
        acl_act2 <= 2'd0;
        acl_idx2 <= 8'd0;
        for (r = NR - 1; r >= 0; r = r - 1) if (&r_m[r]) begin   // iterated downwards: the lowest index assigns last
            acl_hit2 <= 1'b1;
            acl_act2 <= r_fl[r][25:24];
            acl_idx2 <= r_fl[r][23:16];
        end
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Context: everything the decision stage needs from the headers, packed into one vector that travels down the
    // pipeline (field accessors `C_* below; the bit positions follow from the concatenation order).
    // ------------------------------------------------------------------------------------------------------------------
    localparam CW = 1+1+12+3+1+1+8+32+1+1+1+24+48+1+1+8+32 + 2 + 48+48+32 + 1+128+128+1+128;
    wire [CW-1:0] ctx_in = {bcast, tag0, vid0, pcp0, is_ip4, is_arp, ttl_x, dip_c, inner_tag, is_ctl, is_vx, vni,
                            i_dmac, i_bcast, i_is_ip4, i_ttl_x, i_dip, is_ns, is_arpreq,
                            dmac, smac, sip_c, is_ip6, dip6_c, sip6, i_is_ip6, i_dip6};

    // ------------------------------------------------------------------------------------------------------------------
    // Table write enables (tw_sel = table number, see the header)
    // ------------------------------------------------------------------------------------------------------------------
    wire we_vlan = tw_we && tw_sel == 4'd0, we_mac0 = tw_we && tw_sel == 4'd1, we_mac1 = tw_we && tw_sel == 4'd2;
    wire we_vni0 = tw_we && tw_sel == 4'd3, we_vni1 = tw_we && tw_sel == 4'd4, we_vtep = tw_we && tw_sel == 4'd5;
    wire we_rt = tw_we && tw_sel == 4'd6, we_def = tw_we && tw_sel == 4'd7, we_nh = tw_we && tw_sel == 4'd8;
    wire we_rt6 = tw_we && tw_sel == 4'd10, we_def6 = tw_we && tw_sel == 4'd11;
    reg  [127:0] hold6 = 0;                          // low half of an IPv6 route entry (table 9), committed by the table-10 write
    always @(posedge clk) if (tw_we && tw_sel == 4'd9) hold6 <= tw_data;

    // ------------------------------------------------------------------------------------------------------------------
    // Lookup pipeline. Stage Pk holds the frame launched k cycles ago; pv[k] = a frame is at stage k, pc[k] = its context.
    //   P0  launch registered           P1  VNI hash -> address       P2  VNI RAM q + compare
    //   P3  VNI result -> VLAN address  P4  VLAN address registered   P5  VLAN RAM q
    //   P6  VLAN entry E, lookup keys -> hashes                       P7  hashes registered
    //   P8  MAC / route RAM addresses   P9  RAM q                     P10 compares (the wide ones split in two)
    //   P11 hits                        P12 longest match -> next-hop address        P13 NH address registered
    //   P14 NH RAM q                    P15 NH entry, VTEP index select               P16 VTEP address registered
    //   P17 VTEP RAM q                  P18 VTEP entry, decision -> result FIFO
    // (hash registers and split compares keep the RAM address / compare paths within the 201 MHz cycle)
    // ------------------------------------------------------------------------------------------------------------------
    localparam NP = 18;
    reg           pv [0:NP];
    // first context stage as flops: the field-extraction cone must not end at an MLAB write
    `NOSR reg [CW-1:0] pc0 = {CW{1'b0}};
    reg [CW-1:0]  pc [1:NP];
    integer k;
    initial for (k = 0; k <= NP; k = k + 1) pv[k] = 1'b0;
    initial for (k = 1; k <= NP; k = k + 1) pc[k] = {CW{1'b0}};
    always @(posedge clk) begin
        pv[0] <= launch;
        pc0 <= ctx_in;
        pc[1] <= pc0;
        for (k = 1; k <= NP; k = k + 1) pv[k] <= pv[k-1];
        for (k = 2; k <= NP; k = k + 1) pc[k] <= pc[k-1];
    end
    // ACL result {hit, action[1:0], idx[7:0]} from P2 to the decision stage
    `NOSR reg [10:0] acl_p [3:NP];
    initial for (k = 3; k <= NP; k = k + 1) acl_p[k] = 11'd0;
    always @(posedge clk) begin
        acl_p[3] <= {acl_hit2, acl_act2, acl_idx2};
        for (k = 4; k <= NP; k = k + 1) acl_p[k] <= acl_p[k-1];
    end
    // context field accessors (positions follow ctx_in; the first group is addressed from the top, the rest from bit 0)
    `define C_BCAST(c)  c[CW-1]
    `define C_TAG0(c)   c[CW-2]
    `define C_VID0(c)   c[CW-14 +: 12]
    `define C_PCP0(c)   c[CW-17 +: 3]
    `define C_IP4(c)    c[CW-18]
    `define C_ARP(c)    c[CW-19]
    `define C_TTL(c)    c[CW-27 +: 8]
    `define C_DIP(c)    c[CW-59 +: 32]
    `define C_INTAG(c)  c[CW-60]
    `define C_CTL(c)    c[CW-61]
    `define C_VX(c)     c[CW-62]
    `define C_VNI(c)    c[CW-86 +: 24]
    `define C_IDMAC(c)  c[CW-134 +: 48]
    `define C_IBCAST(c) c[CW-135]
    `define C_IIP4(c)   c[CW-136]
    `define C_ITTL(c)   c[CW-144 +: 8]
    `define C_IDIP(c)   c[CW-176 +: 32]
    `define C_NS(c)     c[515]
    `define C_ARPREQ(c) c[514]
    `define C_DMAC(c)   c[513:466]
    `define C_SMAC(c)   c[465:418]
    `define C_SIP(c)    c[417:386]
    `define C_IP6(c)    c[385]
    `define C_DIP6(c)   c[384:257]
    `define C_SIP6(c)   c[256:129]
    `define C_IIP6(c)   c[128]
    `define C_IDIP6(c)  c[127:0]

    // ------------------------------------------------------------------------------------------------------------------
    // VNI lookup (fabric side only): tables 3/4, 2 ways x 512 x 48 ([23:0] vni, [24] valid, [25] l3, [39:28] vid, [47:40] vrf)
    // ------------------------------------------------------------------------------------------------------------------
    wire [31:0] h_vni = crc32_4b({8'd0, `C_VNI(pc0)});
    reg  [8:0]  a_vni0 = 0, a_vni1 = 0;                                 // P1 addresses (way 0: h[8:0], way 1: h[24:16])
    wire [47:0] q_vni0, q_vni1;                                         // P2
    always @(posedge clk) begin
        a_vni0 <= h_vni[8:0];
        a_vni1 <= h_vni[24:16];
    end
    sdp_ram #(48, 9) r_vni0 (.clk(clk), .we(we_vni0), .waddr(tw_addr[8:0]), .wdata(tw_data[47:0]), .raddr(a_vni0), .q(q_vni0));
    sdp_ram #(48, 9) r_vni1 (.clk(clk), .we(we_vni1), .waddr(tw_addr[8:0]), .wdata(tw_data[47:0]), .raddr(a_vni1), .q(q_vni1));
    wire hit_vni0 = q_vni0[24] && (q_vni0[23:0] == `C_VNI(pc[2]));
    wire hit_vni1 = q_vni1[24] && (q_vni1[23:0] == `C_VNI(pc[2]));
    // P3: VNI result
    reg         vni_hit = 0, vni_l3 = 0;
    reg [11:0]  vni_vid = 0;
    reg [7:0]   vni_vrf = 0;
    always @(posedge clk) begin
        vni_hit <= SIDE_N[0] ? 1'b0 : (hit_vni0 || hit_vni1);
        vni_l3  <= hit_vni0 ? q_vni0[25] : q_vni1[25];
        vni_vid <= hit_vni0 ? q_vni0[39:28] : q_vni1[39:28];
        vni_vrf <= hit_vni0 ? q_vni0[47:40] : q_vni1[47:40];
    end
    // pipeline copies of the VNI result for the later stages: x_p[k] is the value at stage k (k >= 4)
    `NOSR reg vni_hit_p [4:NP];
    `NOSR reg vni_l3_p [4:NP];
    `NOSR reg [11:0] vni_vid_p [4:NP];
    `NOSR reg [7:0] vni_vrf_p [4:NP];
    initial for (k = 4; k <= NP; k = k + 1) begin
        vni_hit_p[k] = 0; vni_l3_p[k] = 0; vni_vid_p[k] = 0; vni_vrf_p[k] = 0;
    end
    always @(posedge clk) begin
        vni_hit_p[4] <= vni_hit;
        vni_l3_p[4] <= vni_l3;
        vni_vid_p[4] <= vni_vid;
        vni_vrf_p[4] <= vni_vrf;
        for (k = 5; k <= NP; k = k + 1) begin
            vni_hit_p[k] <= vni_hit_p[k-1];
            vni_l3_p[k] <= vni_l3_p[k-1];
            vni_vid_p[k] <= vni_vid_p[k-1];
            vni_vrf_p[k] <= vni_vrf_p[k-1];
        end
    end

    // ------------------------------------------------------------------------------------------------------------------
    // VLAN lookup: table 0, 4096 x 80 ([0] valid [1] l3_en [2] punt_all [3] flood_v [15:4] flood list start (table 12)
    // [23:16] vrf [47:24] l2vni [79:48] svi_ip). Bridge domain = VLAN id (NIC side) or the VNI entry's vid (fabric side).
    // ------------------------------------------------------------------------------------------------------------------
    wire [11:0] bd3 = SIDE_N[0] ? `C_VID0(pc[3]) : vni_vid;
    reg  [11:0] a_vlan = 0;                                                 // P4
    wire [79:0] q_vlan;                                                     // P5
    always @(posedge clk) a_vlan <= bd3;
    sdp_ram #(80, 12) r_vlan (.clk(clk), .we(we_vlan), .waddr(tw_addr[11:0]), .wdata(tw_data[79:0]), .raddr(a_vlan), .q(q_vlan));
    reg  [79:0] E = 0;                                                      // P6: the VLAN entry
    always @(posedge clk) E <= q_vlan;
    reg  [79:0] E_p [7:NP];                                                 // carried to the decision
    initial for (k = 7; k <= NP; k = k + 1) E_p[k] = 0;
    always @(posedge clk) begin
        E_p[7] <= E;
        for (k = 8; k <= NP; k = k + 1) E_p[k] <= E_p[k-1];
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Lookup keys at P6: bridge domain, VRF (the VNI's for an L3VNI, else the VLAN entry's), destination MAC / IP
    // ------------------------------------------------------------------------------------------------------------------
    wire [11:0] bd5   = SIDE_N[0] ? `C_VID0(pc[6]) : vni_vid_p[6];
    wire [7:0]  vrf5  = (!SIDE_N[0] && vni_l3_p[6]) ? vni_vrf_p[6] : E[23:16];
    wire [47:0] kmac5 = SIDE_N[0] ? `C_DMAC(pc[6]) : `C_IDMAC(pc[6]);
    wire [31:0] kip5  = SIDE_N[0] ? `C_DIP(pc[6]) : `C_IDIP(pc[6]);
    wire [127:0] kip6_5 = SIDE_N[0] ? `C_DIP6(pc[6]) : `C_IDIP6(pc[6]);
    // key6(len, vrf, prefix): IPv6 prefixes are folded to 48 bits before the 64-bit hash: {len, vrf, fold}
    function [63:0] key6;
        input [7:0] len;
        input [7:0] vrf;
        input [127:0] p;
        reg [63:0] f;
        begin
            f = p[127:64] ^ p[63:0];
            key6 = {len, vrf, f[47:0] ^ {f[63:48], 32'd0}};
        end
    endfunction

    // ------------------------------------------------------------------------------------------------------------------
    // MAC lookup: tables 1/2, 2 ways x 2048 x 92 ([63:0] key = {mac, 4'b0, bd}, [64] valid, [65] remote, [79:72] vtep,
    // [91:80] vid). Hash crc32_8b of the key; way 0 at h[10:0], way 1 at h[26:16].
    // ------------------------------------------------------------------------------------------------------------------
    wire [63:0] kmac64 = {kmac5, 4'd0, bd5};
    wire [31:0] h_mac = crc32_8b(kmac64);
    reg  [31:0] h_mac_r = 0;                                                // P7
    reg  [10:0] a_mac0 = 0, a_mac1 = 0;                                     // P8
    reg  [63:0] kmac_q7 = 0, kmac_q8 = 0, kmac_q = 0;                       // key delayed to P9 (compare operand)
    wire [91:0] q_mac0, q_mac1;                                             // P9
    always @(posedge clk) begin
        h_mac_r <= h_mac;
        a_mac0 <= h_mac_r[10:0];
        a_mac1 <= h_mac_r[26:16];
        kmac_q7 <= kmac64;
        kmac_q8 <= kmac_q7;
        kmac_q <= kmac_q8;
    end
    sdp_ram #(92, 11) r_mac0 (.clk(clk), .we(we_mac0), .waddr(tw_addr[10:0]), .wdata(tw_data[91:0]), .raddr(a_mac0), .q(q_mac0));
    sdp_ram #(92, 11) r_mac1 (.clk(clk), .we(we_mac1), .waddr(tw_addr[10:0]), .wdata(tw_data[91:0]), .raddr(a_mac1), .q(q_mac1));
    wire hit_mac0 = q_mac0[64] && (q_mac0[63:0] == kmac_q);
    wire hit_mac1 = q_mac1[64] && (q_mac1[63:0] == kmac_q);
    // P10: MAC result
    reg         mac_hit = 0, mac_rem = 0;
    reg [7:0]   mac_vtep = 0;
    reg [11:0]  mac_vid = 0;
    always @(posedge clk) begin
        mac_hit <= hit_mac0 || hit_mac1;
        mac_rem <= hit_mac0 ? q_mac0[65] : q_mac1[65];
        mac_vtep <= hit_mac0 ? q_mac0[79:72] : q_mac1[79:72];
        mac_vid <= hit_mac0 ? q_mac0[91:80] : q_mac1[91:80];
    end
    `NOSR reg mac_hit_p [11:NP];
    `NOSR reg mac_rem_p [11:NP];
    `NOSR reg [7:0] mac_vtep_p [11:NP];
    `NOSR reg [11:0] mac_vid_p [11:NP];
    initial for (k = 11; k <= NP; k = k + 1) begin
        mac_hit_p[k] = 0; mac_rem_p[k] = 0; mac_vtep_p[k] = 0; mac_vid_p[k] = 0;
    end
    always @(posedge clk) begin
        mac_hit_p[11] <= mac_hit;
        mac_rem_p[11] <= mac_rem;
        mac_vtep_p[11] <= mac_vtep;
        mac_vid_p[11] <= mac_vid;
        for (k = 12; k <= NP; k = k + 1) begin
            mac_hit_p[k] <= mac_hit_p[k-1];
            mac_rem_p[k] <= mac_rem_p[k-1];
            mac_vtep_p[k] <= mac_vtep_p[k-1];
            mac_vid_p[k] <= mac_vid_p[k-1];
        end
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Source lookups (NIC side only, for activity + learning): source MAC in own copies of both MAC ways (hit -> slot
    // {way, index} at P11), source IPv4 in a copy of the /32 route table, source IPv6 in a copy of the /128 table.
    // The copies are written by the same table writes as the originals (tables 1/2, 6 length 32, 10 table 15).
    // ------------------------------------------------------------------------------------------------------------------
    reg         s_hit = 0, s_rem = 0;
    reg [11:0]  s_slot = 0;
    reg         i_hit = 0;
    reg [8:0]   i_slot = 0;
    reg         i6_hit = 0;
    reg [8:0]   i6_slot = 0;
    generate if (SIDE_N) begin : src
        // --- source MAC ---
        wire [63:0] ksmac64 = {`C_SMAC(pc[6]), 4'd0, bd5};
        wire [31:0] h_smac = crc32_8b(ksmac64);
        reg  [31:0] h_smac_r = 0;
        reg  [10:0] a_s0 = 0, a_s1 = 0, a_s0q = 0, a_s1q = 0;
        reg  [63:0] ks7 = 0, ks8 = 0, ks9 = 0;
        wire [91:0] q_s0, q_s1;
        always @(posedge clk) begin
            h_smac_r <= h_smac;
            a_s0 <= h_smac_r[10:0];
            a_s1 <= h_smac_r[26:16];
            a_s0q <= a_s0;
            a_s1q <= a_s1;
            ks7 <= ksmac64;
            ks8 <= ks7;
            ks9 <= ks8;
        end
        sdp_ram #(92, 11) r_s0 (.clk(clk), .we(we_mac0), .waddr(tw_addr[10:0]), .wdata(tw_data[91:0]), .raddr(a_s0), .q(q_s0));
        sdp_ram #(92, 11) r_s1 (.clk(clk), .we(we_mac1), .waddr(tw_addr[10:0]), .wdata(tw_data[91:0]), .raddr(a_s1), .q(q_s1));
        wire hit_s0 = q_s0[64] && (q_s0[63:0] == ks9);
        wire hit_s1 = q_s1[64] && (q_s1[63:0] == ks9);
        reg hs0 = 0, hs1 = 0, rem0 = 0, rem1 = 0;                           // P10: compares registered before the way select
        reg [10:0] sl0 = 0, sl1 = 0;
        always @(posedge clk) begin
            hs0 <= hit_s0;
            hs1 <= hit_s1;
            rem0 <= q_s0[65];
            rem1 <= q_s1[65];
            sl0 <= a_s0q;
            sl1 <= a_s1q;
            // P11
            s_hit <= hs0 || hs1;
            s_rem <= hs0 ? rem0 : rem1;
            s_slot <= hs0 ? {1'b0, sl0} : {1'b1, sl1};
        end
        // --- source IPv4 in the /32 table of the VLAN's VRF ---
        wire [31:0] h_sip = crc32_8b({16'd0, 8'd32, vrf5, `C_SIP(pc[6])});
        reg  [31:0] h_sip_r = 0;
        reg  [8:0]  a_i = 0, a_iq = 0;
        reg  [7:0]  vrf_i = 0, vrf_i8 = 0, vrf_iq = 0;
        reg  [31:0] sip7 = 0, sip8 = 0, sip9 = 0;
        wire [63:0] q_i;
        always @(posedge clk) begin
            h_sip_r <= h_sip;
            a_i <= h_sip_r[8:0];
            a_iq <= a_i;
            vrf_i <= vrf5;
            vrf_i8 <= vrf_i;
            vrf_iq <= vrf_i8;
            sip7 <= `C_SIP(pc[6]);
            sip8 <= sip7;
            sip9 <= sip8;
        end
        sdp_ram #(64, 9) r_i (.clk(clk), .we(we_rt && tw_addr[13:9] == 5'd24), .waddr(tw_addr[8:0]), .wdata(tw_data[63:0]),
                              .raddr(a_i), .q(q_i));
        reg i_hit1 = 0;
        reg [8:0] i_slot1 = 0;
        always @(posedge clk) begin
            // P10
            i_hit1 <= q_i[48] && (q_i[47:40] == 8'd32) && (q_i[39:32] == vrf_iq) && (q_i[31:0] == sip9);
            i_slot1 <= a_iq;
            // P11
            i_hit <= i_hit1;
            i_slot <= i_slot1;
        end
        // --- source IPv6 in the /128 table of the VLAN's VRF ---
        wire [31:0] h_sip6 = crc32_8b(key6(8'd128, vrf5, `C_SIP6(pc[6])));
        reg  [31:0] h_sip6_r = 0;
        reg  [8:0]  a_j = 0, a_jq = 0;
        reg  [127:0] sip67 = 0, sip68 = 0, sip69 = 0;
        wire [159:0] q_j;
        always @(posedge clk) begin
            h_sip6_r <= h_sip6;
            a_j <= h_sip6_r[8:0];
            a_jq <= a_j;
            sip67 <= `C_SIP6(pc[6]);
            sip68 <= sip67;
            sip69 <= sip68;
        end
        sdp_ram #(160, 9) r_j (.clk(clk), .we(we_rt6 && tw_addr[13:9] == 5'd15), .waddr(tw_addr[8:0]), .wdata({tw_data[31:0], hold6}),
                               .raddr(a_j), .q(q_j));
        reg j_v = 0, j_lo = 0, j_hi = 0;                                    // P10: 128-bit compare split in two
        reg [8:0] j_slot = 0;
        always @(posedge clk) begin
            j_v <= q_j[144] && (q_j[143:136] == 8'd128) && (q_j[135:128] == vrf_iq);
            j_lo <= (q_j[63:0] == sip69[63:0]);
            j_hi <= (q_j[127:64] == sip69[127:64]);
            j_slot <= a_jq;
            // P11
            i6_hit <= j_v && j_lo && j_hi;
            i6_slot <= j_slot;
        end
    end endgenerate
    // source results carried to the decision stage
    `NOSR reg s_hit_p [12:NP];
    `NOSR reg s_rem_p [12:NP];
    `NOSR reg [11:0] s_slot_p [12:NP];
    `NOSR reg i_hit_p [12:NP];
    `NOSR reg [8:0] i_slot_p [12:NP];
    `NOSR reg i6_hit_p [12:NP];
    `NOSR reg [8:0] i6_slot_p [12:NP];
    initial for (k = 12; k <= NP; k = k + 1) begin
        s_hit_p[k] = 0; s_rem_p[k] = 0; s_slot_p[k] = 0;
        i_hit_p[k] = 0; i_slot_p[k] = 0;
        i6_hit_p[k] = 0; i6_slot_p[k] = 0;
    end
    always @(posedge clk) begin
        s_hit_p[12] <= s_hit;
        s_rem_p[12] <= s_rem;
        s_slot_p[12] <= s_slot;
        i_hit_p[12] <= i_hit;
        i_slot_p[12] <= i_slot;
        i6_hit_p[12] <= i6_hit;
        i6_slot_p[12] <= i6_slot;
        for (k = 13; k <= NP; k = k + 1) begin
            s_hit_p[k] <= s_hit_p[k-1];
            s_rem_p[k] <= s_rem_p[k-1];
            s_slot_p[k] <= s_slot_p[k-1];
            i_hit_p[k] <= i_hit_p[k-1];
            i_slot_p[k] <= i_slot_p[k-1];
            i6_hit_p[k] <= i6_hit_p[k-1];
            i6_slot_p[k] <= i6_slot_p[k-1];
        end
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Route lookups. Keys one stage earlier (P5) for the per-table key registers: every lookup unit hashes from its
    // own copy, so the shared context register does not fan out into 40 XOR networks.
    // ------------------------------------------------------------------------------------------------------------------
    wire [31:0]  kip_at5  = SIDE_N[0] ? `C_DIP(pc[5]) : `C_IDIP(pc[5]);
    wire [127:0] kip6_at5 = SIDE_N[0] ? `C_DIP6(pc[5]) : `C_IDIP6(pc[5]);
    wire [7:0]   vrf_at5  = (!SIDE_N[0] && vni_l3_p[5]) ? vni_vrf_p[5] : q_vlan[23:16];

    // --- IPv4 routes: table 6, one hash table per prefix length 8..32 (unit g = length g + 8), 512 x 64
    //     ([31:0] prefix [39:32] vrf [47:40] len [48] valid [63:52] nh) ---
    wire [24:0]  rt_hit;
    wire [11:0]  rt_nh [0:24];
    reg  [7:0]   vrf_q7 = 0, vrf_q8 = 0, vrf_q = 0;                         // compare operands delayed to P9
    reg  [31:0]  kip_q7 = 0, kip_q8 = 0, kip_q = 0;
    always @(posedge clk) begin
        vrf_q7 <= vrf5;
        kip_q7 <= kip5;
        vrf_q8 <= vrf_q7;
        kip_q8 <= kip_q7;
        vrf_q <= vrf_q8;
        kip_q <= kip_q8;
    end
    genvar g;
    generate for (g = 0; g < 25; g = g + 1) begin : rt
        localparam [7:0] LEN = g + 8;
        localparam [31:0] MASK = ~(32'hFFFFFFFF >> LEN);
        (* preserve *) reg [31:0] pfx = 0;                                  // P6: this unit's key copy
        (* preserve *) reg [7:0] vrfk = 0;
        always @(posedge clk) begin
            pfx <= kip_at5 & MASK;
            vrfk <= vrf_at5;
        end
        wire [31:0] h = crc32_8b({16'd0, LEN, vrfk, pfx});
        reg  [31:0] h_r = 0;                                                // P7
        reg  [8:0]  a = 0;                                                  // P8
        wire [63:0] q;                                                      // P9
        always @(posedge clk) begin
            h_r <= h;
            a <= h_r[8:0];
        end
        sdp_ram #(64, 9) r (.clk(clk), .we(we_rt && tw_addr[13:9] == g), .waddr(tw_addr[8:0]), .wdata(tw_data[63:0]),
                            .raddr(a), .q(q));
        reg v = 0, eq = 0;                                                  // P10: entry valid for {len, vrf} / prefix equal
        reg [11:0] nh1 = 0;
        reg hit = 0;                                                        // P11
        reg [11:0] nh = 0;
        always @(posedge clk) begin
            v <= q[48] && (q[47:40] == LEN) && (q[39:32] == vrf_q);
            eq <= (q[31:0] == (kip_q & MASK));
            nh1 <= q[63:52];
            hit <= v && eq;
            nh <= nh1;
        end
        assign rt_hit[g] = hit;
        assign rt_nh[g] = nh;
    end endgenerate
    // --- IPv4 default route per VRF: table 7, 256 x 16 ([0] valid [15:4] nh) ---
    reg  [7:0]  a_def7 = 0, a_def = 0;                                      // P7, P8
    wire [15:0] q_def;
    always @(posedge clk) begin
        a_def7 <= vrf5;
        a_def <= a_def7;
    end
    sdp_ram #(16, 8) r_def (.clk(clk), .we(we_def), .waddr(tw_addr[7:0]), .wdata(tw_data[15:0]), .raddr(a_def), .q(q_def));
    reg def_hit1 = 0, def_hit = 0;                                          // P10, P11
    reg [11:0] def_nh1 = 0, def_nh = 0;
    always @(posedge clk) begin
        def_hit1 <= q_def[0];
        def_nh1 <= q_def[15:4];
        def_hit <= def_hit1;
        def_nh <= def_nh1;
    end

    // --- IPv6 routes: table 10, 16 hash tables for the prefix lengths in L6 (unit g = L6[g]), 512 x 160
    //     ([127:0] prefix [135:128] vrf [143:136] len [144] valid [159:148] nh); an entry is written in two steps:
    //     table 9 = low 128 bits (held in hold6), table 10 = high 32 bits + commit ---
    localparam [127:0] L6 = {8'd128, 8'd127, 8'd124, 8'd120, 8'd112, 8'd96, 8'd80, 8'd64,
                             8'd60, 8'd56, 8'd52, 8'd48, 8'd44, 8'd40, 8'd36, 8'd32};
    wire [15:0]  rt6_hit;
    wire [11:0]  rt6_nh [0:15];
    reg  [127:0] kip6_q7 = 0, kip6_q8 = 0, kip6_q = 0;                      // compare operand delayed to P9
    always @(posedge clk) begin
        kip6_q7 <= kip6_5;
        kip6_q8 <= kip6_q7;
        kip6_q <= kip6_q8;
    end
    generate for (g = 0; g < 16; g = g + 1) begin : rt6
        localparam [7:0] LEN = L6[8*g +: 8];
        localparam [127:0] MASK = ~(128'hFFFFFFFF_FFFFFFFF_FFFFFFFF_FFFFFFFF >> LEN);
        (* preserve *) reg [127:0] pfx6 = 0;                                // P6: this unit's key copy
        (* preserve *) reg [7:0] vrfk = 0;
        always @(posedge clk) begin
            pfx6 <= kip6_at5 & MASK;
            vrfk <= vrf_at5;
        end
        wire [31:0] h = crc32_8b(key6(LEN, vrfk, pfx6));
        reg  [31:0] h_r = 0;                                                // P7
        reg  [8:0]  a = 0;                                                  // P8
        wire [159:0] q;                                                     // P9
        always @(posedge clk) begin
            h_r <= h;
            a <= h_r[8:0];
        end
        sdp_ram #(160, 9) r (.clk(clk), .we(we_rt6 && tw_addr[13:9] == g), .waddr(tw_addr[8:0]), .wdata({tw_data[31:0], hold6}),
                             .raddr(a), .q(q));
        wire [127:0] kp = kip6_q & MASK;
        reg v = 0, eq_lo = 0, eq_hi = 0;                                    // P10: 128-bit compare split in two
        reg [11:0] nh1 = 0;
        reg hit = 0;                                                        // P11
        reg [11:0] nh = 0;
        always @(posedge clk) begin
            v <= q[144] && (q[143:136] == LEN) && (q[135:128] == vrf_q);
            eq_lo <= (q[63:0] == kp[63:0]);
            eq_hi <= (q[127:64] == kp[127:64]);
            nh1 <= q[159:148];
            hit <= v && eq_lo && eq_hi;
            nh <= nh1;
        end
        assign rt6_hit[g] = hit;
        assign rt6_nh[g] = nh;
    end endgenerate
    // --- IPv6 default route per VRF: table 11 (same address pipeline as table 7) ---
    wire [15:0] q_def6;
    sdp_ram #(16, 8) r_def6 (.clk(clk), .we(we_def6), .waddr(tw_addr[7:0]), .wdata(tw_data[15:0]), .raddr(a_def), .q(q_def6));
    reg def6_hit1 = 0, def6_hit = 0;                                        // P10, P11
    reg [11:0] def6_nh1 = 0, def6_nh = 0;
    always @(posedge clk) begin
        def6_hit1 <= q_def6[0];
        def6_nh1 <= q_def6[15:4];
        def6_hit <= def6_hit1;
        def6_nh <= def6_nh1;
    end

    // ------------------------------------------------------------------------------------------------------------------
    // P12: longest prefix match (IPv4 or IPv6 tables by the frame's family) -> next-hop index
    // ------------------------------------------------------------------------------------------------------------------
    reg         l3_hit = 0;
    reg [11:0]  nh_idx = 0;
    integer m;
    reg         f_hit, f_hit6;
    reg [11:0]  f_nh, f_nh6;
    always @* begin
        f_hit = def_hit;
        f_nh = def_nh;
        for (m = 0; m < 25; m = m + 1) if (rt_hit[m]) begin             // highest index = longest prefix wins
            f_hit = 1'b1;
            f_nh = rt_nh[m];
        end
        f_hit6 = def6_hit;
        f_nh6 = def6_nh;
        for (m = 0; m < 16; m = m + 1) if (rt6_hit[m]) begin
            f_hit6 = 1'b1;
            f_nh6 = rt6_nh[m];
        end
    end
    wire v6_11 = SIDE_N[0] ? `C_IP6(pc[11]) : `C_IIP6(pc[11]);
    always @(posedge clk) begin
        l3_hit <= v6_11 ? f_hit6 : f_hit;
        nh_idx <= v6_11 ? f_nh6 : f_nh;
    end
    `NOSR reg l3_hit_p [13:NP];
    initial for (k = 13; k <= NP; k = k + 1) l3_hit_p[k] = 0;
    always @(posedge clk) begin
        l3_hit_p[13] <= l3_hit;
        for (k = 14; k <= NP; k = k + 1) l3_hit_p[k] <= l3_hit_p[k-1];
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Next hop: table 8, 4096 x 96 ([1:0] type 0 punt 1 local 2 remote 3 drop, [2] self (a local address of the SVI:
    // ND answered), [15:4] vid, [63:16] dmac, [71:64] vtep, [95:72] vni)
    // ------------------------------------------------------------------------------------------------------------------
    reg  [11:0] a_nh = 0;
    wire [95:0] q_nh;
    always @(posedge clk) a_nh <= nh_idx;                                   // P13 address (from P12)
    sdp_ram #(96, 12) r_nh (.clk(clk), .we(we_nh), .waddr(tw_addr[11:0]), .wdata(tw_data[95:0]), .raddr(a_nh), .q(q_nh));
    reg  [95:0] NH = 0;                                                     // P15: the next-hop entry
    always @(posedge clk) NH <= q_nh;
    `NOSR reg  [95:0] NH_p [16:NP];
    initial for (k = 16; k <= NP; k = k + 1) NH_p[k] = 0;
    always @(posedge clk) begin
        NH_p[16] <= NH;
        for (k = 17; k <= NP; k = k + 1) NH_p[k] <= NH_p[k-1];
    end

    // ------------------------------------------------------------------------------------------------------------------
    // VTEP: table 5, 256 x 80 ([31:0] ip [79:32] mac). The index is chosen at P15: the next hop's for routed frames,
    // else the MAC entry's (floods take theirs from the flood list in fw_repl).
    // ------------------------------------------------------------------------------------------------------------------
    wire [CW-1:0] c15 = pc[15];
    wire        l3path15 = SIDE_N[0] ? (`C_DMAC(c15) == gw_mac) && (`C_IP4(c15) || `C_IP6(c15))
                                     : (`C_VX(c15) && (vni_l3_p[15] || (`C_IDMAC(c15) == gw_mac)) && (`C_IIP4(c15) || `C_IIP6(c15)));
    wire [7:0]  vtep_sel = l3path15 ? NH[71:64] : mac_vtep_p[15];
    reg  [7:0]  a_vtep = 0;
    wire [79:0] q_vtep;
    always @(posedge clk) a_vtep <= vtep_sel;                               // P16 address
    sdp_ram #(80, 8) r_vtep (.clk(clk), .we(we_vtep), .waddr(tw_addr[7:0]), .wdata(tw_data[79:0]), .raddr(a_vtep), .q(q_vtep));
    reg  [79:0] VT = 0;                                                     // P18: the VTEP entry
    always @(posedge clk) VT <= q_vtep;

    // ------------------------------------------------------------------------------------------------------------------
    // Decision at P18: context c, VLAN entry e, next hop nh, VTEP entry VT -> destinations and descriptors
    // ------------------------------------------------------------------------------------------------------------------
    wire [CW-1:0] c = pc[18];
    wire [79:0] e = E_p[18];
    wire [95:0] nh = NH_p[18];
    wire        e_valid = e[0], e_l3 = e[1], e_punt = e[2], e_flood = e[3];
    wire [23:0] e_l2vni = e[47:24];
    wire [31:0] e_svi = e[79:48];
    wire [1:0]  nh_type = nh[1:0];
    wire        nh_self = nh[2];
    wire [11:0] nh_vid = nh[15:4];
    wire [47:0] nh_dmac = nh[63:16];
    wire [23:0] nh_vni = nh[95:72];
    wire [31:0] vt_ip = VT[31:0];
    wire [47:0] vt_mac = VT[79:32];
    // D(...): descriptor builder for the 172 bits below len: {dcp, rmac, rip, dmac, vni, pcp, vid, act}
    function [171:0] D;
        input [3:0] act;
        input [11:0] vid;
        input [2:0] pcp;
        input [23:0] vni;
        input [47:0] dmac;
        input [31:0] rip;
        input [47:0] rmac;
        input dcp;
        D = {dcp, rmac, rip, dmac, vni, pcp, vid, act};
    endfunction
    reg          r_en_x, r_en_h;                     // decision outputs (combinational)
    reg  [171:0] r_dx, r_dh;
    reg  [12:0]  r_fx;                               // x copy: {flood list start, replicate}
    reg  [2:0]   r_cnt;                              // counter select: 0 none 1 punt 2 inject 3 flood 4 l2 5 l3 6 drop 7 dcp
    reg          r_miss, r_resp;
    wire         ns_c    = `C_NS(c);
    wire         ip_n    = `C_IP4(c) || `C_IP6(c);                          // routable families (outer / inner)
    wire         ip_i    = `C_IIP4(c) || `C_IIP6(c);
    // addressed to the SVI itself (IPv4; the IPv6 SVI addresses are /128 punt routes)
    wire         to_me   = SIDE_N[0] ? (`C_IP4(c) && `C_DIP(c) == e_svi) : (`C_IIP4(c) && `C_IDIP(c) == e_svi);
    wire [127:0] d6      = SIDE_N[0] ? `C_DIP6(c) : `C_IDIP6(c);
    // fe80::/10 link-local / ff00::/8 multicast destinations: never routed
    wire         nort6   = (SIDE_N[0] ? `C_IP6(c) : `C_IIP6(c)) && (d6[127:118] == 10'h3FA || d6[127:120] == 8'hFF);
    wire [7:0]   ttl_eff = SIDE_N[0] ? `C_TTL(c) : `C_ITTL(c);
    // routable: routing enabled on the VLAN, not addressed to the SVI, TTL > 1, a route with a local or remote next hop
    wire         l3ok    = e_l3 && !to_me && !nort6 && !ns_c && (ttl_eff > 8'd1) && l3_hit_p[18] &&
                           (nh_type == 2'd1 || nh_type == 2'd2);
    // answered by the card: ARP request for the SVI address, NS (not DAD, i.e. source != ::) for an address with a self route
    wire         answer  = resp_en && e_l3 && ((`C_ARPREQ(c) && e_svi != 32'd0 && `C_DIP(c) == e_svi) ||
                                              (ns_c && l3_hit_p[18] && nh_self && `C_SIP6(c) != 128'd0));
    // ready-made descriptors: punt (push the control tag), VXLAN encap to the MAC entry's VTEP, flood (the VTEP IP/MAC
    // are filled in per copy by fw_repl; FLOOD_FX = {flood list start, replicate})
    wire [171:0] PUNT_H  = D(4'd3, ctl_vid, ctl_pcp, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
    wire [171:0] ENCAP_X = D(4'd5, 12'd0, 3'd0, e_l2vni, 48'd0, vt_ip, vt_mac, 1'b0);
    wire [171:0] FLOOD_X = D(4'd5, 12'd0, 3'd0, e_l2vni, 48'd0, 32'd0, 48'd0, 1'b0);
    wire [12:0]  FLOOD_FX = {e[15:4], 1'b1};
    always @* begin
        r_en_x = 1'b0;
        r_en_h = 1'b0;
        r_dx = 172'd0;
        r_dh = 172'd0;
        r_fx = 13'd0;
        r_cnt = 3'd0;
        r_miss = 1'b0;
        r_resp = 1'b0;
        if (!fwd_en) begin
            // pass-through: everything across unchanged
            r_en_x = 1'b1;
            r_dx = D(4'd0, 12'd0, 3'd0, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
        end else if (SIDE_N[0]) begin
            // ---- NIC side ----
            if (`C_CTL(c) && punt_en) begin
                // inject from the control VF: pop the control tag; an inner tag selects a workload VLAN (h), none = underlay (x)
                r_en_h = `C_INTAG(c);
                r_en_x = !`C_INTAG(c);
                r_dx = D(4'd4, 12'd0, 3'd0, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                r_dh = r_dx;
                r_cnt = 3'd2;
            end else if (!e_valid) begin
                // unknown VLAN
                r_cnt = 3'd6;
                r_miss = 1'b1;
            end else if (e_punt) begin
                // punt_all VLAN
                r_en_h = 1'b1;
                r_dh = PUNT_H;
                r_cnt = 3'd1;
            end else if (answer) begin
                // ARP / ND answered by the card (act 10 on the hairpin)
                r_en_h = 1'b1;
                r_dh = D(4'd10, `C_VID0(c), `C_PCP0(c), 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                r_resp = 1'b1;
            end else if (`C_DMAC(c) == gw_mac) begin
                // for the gateway: route or punt
                if (ip_n && l3ok) begin
                    if (nh_type == 2'd1) begin
                        // local next hop: rewrite and hairpin into the target VLAN
                        r_en_h = 1'b1;
                        r_dh = D(4'd7, nh_vid, 3'd0, 24'd0, nh_dmac, 32'd0, 48'd0, 1'b0);
                        r_cnt = 3'd5;
                    end else begin
                        // remote next hop: rewrite and encapsulate into the L3VNI
                        r_en_x = 1'b1;
                        r_dx = D(4'd8, 12'd0, 3'd0, nh_vni, nh_dmac, vt_ip, vt_mac, 1'b0);
                        r_cnt = 3'd5;
                    end
                end else if (ip_n && e_l3 && l3_hit_p[18] && nh_type == 2'd3 && !to_me && !nort6 && !ns_c) begin
                    r_cnt = 3'd6;                                           // route says drop
                end else begin
                    r_en_h = 1'b1;                                          // to the SVI itself, no route, TTL expired, ...
                    r_dh = PUNT_H;
                    r_cnt = 3'd1;
                end
            end else if (`C_BCAST(c)) begin
                // broadcast / multicast: flood into the L2VNI (replicated per VTEP) + punt copy
                r_en_x = e_flood;
                r_dx = FLOOD_X;
                r_fx = FLOOD_FX;
                r_en_h = punt_en;
                r_dh = PUNT_H;
                r_cnt = 3'd3;
            end else if (mac_hit_p[18] && mac_rem_p[18]) begin
                // known remote MAC: VXLAN encap to its VTEP
                r_en_x = 1'b1;
                r_dx = ENCAP_X;
                r_cnt = 3'd4;
            end else if (mac_hit_p[18]) begin
                // known local MAC: hairpin back to the NIC unchanged
                r_en_h = 1'b1;
                r_dh = D(4'd0, 12'd0, 3'd0, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                r_cnt = 3'd4;
            end else begin
                // unknown unicast: flood (no punt copy)
                r_en_x = e_flood;
                r_dx = FLOOD_X;
                r_fx = FLOOD_FX;
                r_cnt = e_flood ? 3'd3 : 3'd6;
            end
        end else begin
            // ---- fabric side ----
            if (!`C_VX(c)) begin
                // not VXLAN to me (ARP, BGP, ICMP, LLDP, ...): raw punt across with the control tag
                r_en_x = 1'b1;
                r_dx = D(4'd3, ctl_vid, ctl_pcp, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                r_cnt = 3'd1;
            end else if (!vni_hit_p[18]) begin
                // unknown VNI
                r_cnt = 3'd6;
                r_miss = 1'b1;
            end else if (vni_l3_p[18]) begin
                // L3VNI: route in the VNI's VRF
                if (ip_i && !nort6 && l3_hit_p[18] && nh_type == 2'd1 && (ttl_eff > 8'd1)) begin
                    r_en_x = 1'b1;                                          // local next hop: decap + rewrite + tag
                    r_dx = D(4'd7, nh_vid, 3'd0, 24'd0, nh_dmac, 32'd0, 48'd0, 1'b1);
                    r_cnt = 3'd5;
                end else if (ip_i && !nort6 && l3_hit_p[18] && nh_type == 2'd3) begin
                    r_cnt = 3'd6;                                           // route says drop
                end else begin
                    r_en_x = 1'b1;                                          // raw punt
                    r_dx = D(4'd3, ctl_vid, ctl_pcp, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                    r_cnt = 3'd1;
                end
            end else begin
                // L2VNI
                if (`C_IDMAC(c) == gw_mac) begin
                    // inner frame for the gateway: route locally or punt the decapsulated frame (act 9)
                    if (ip_i && e_valid && l3ok && nh_type == 2'd1) begin
                        r_en_x = 1'b1;
                        r_dx = D(4'd7, nh_vid, 3'd0, 24'd0, nh_dmac, 32'd0, 48'd0, 1'b1);
                        r_cnt = 3'd5;
                    end else begin
                        r_en_x = 1'b1;
                        r_dx = D(4'd9, vni_vid_p[18], 3'd0, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                        r_cnt = 3'd1;
                    end
                end else if (mac_hit_p[18] && mac_rem_p[18]) begin
                    r_cnt = 3'd6;                                           // split horizon: a remote MAC never goes back out
                end else begin
                    // deliver into the VLAN: decap + push the VLAN tag
                    r_en_x = 1'b1;
                    r_dx = D(4'd6, vni_vid_p[18], 3'd0, 24'd0, 48'd0, 32'd0, 48'd0, 1'b0);
                    r_cnt = 3'd7;
                end
            end
        end
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Punt rate limit: token bucket, plim[15:0] tokens added every 2^TB cycles up to the burst plim[31:16]
    // ------------------------------------------------------------------------------------------------------------------
    reg  [15:0]  tok = 16'd0;
    reg  [TB-1:0] tick = {TB{1'b0}};
    wire         lim_on  = (plim[15:0] != 16'd0);
    // NIC side: every punt is act 3 towards h; fabric side: raw (act 3) / decapsulated (act 9) punt towards x
    wire         punt_h  = SIDE_N[0] && r_en_h && (r_dh[3:0] == 4'd3);
    wire         punt_x  = !SIDE_N[0] && r_en_x && (r_dx[3:0] == 4'd3 || r_dx[3:0] == 4'd9);
    wire         lim_hit = lim_on && (tok == 16'd0) && (punt_h || punt_x);
    wire         w_en_h  = r_en_h && !(lim_hit && punt_h);
    wire         w_en_x  = r_en_x && !(lim_hit && punt_x);
    wire [16:0]  tok_add = {1'b0, tok} + {1'b0, plim[15:0]};
    always @(posedge clk) begin
        tick <= tick + 1'b1;
        if (!lim_on) tok <= 16'd0;
        else if (&tick) tok <= (tok_add > {1'b0, plim[31:16]}) ? plim[31:16] : tok_add[15:0];
        else if (pv[NP] && (punt_h || punt_x) && tok != 16'd0) tok <= tok - 16'd1;
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Result FIFO: written once per frame at P18 (+1 register), read by the delayed stream at its eop.
    // Entry: {en_m[363], sess[362:359], en_x[358], en_h[357], fx[356:344], dx[343:172], dh[171:0]}
    // ------------------------------------------------------------------------------------------------------------------
    (* ramstyle = "logic" *) reg [363:0] rf [0:15];
    reg  [3:0]   rf_w = 0, rf_r = 0;
    initial for (k = 0; k < 16; k = k + 1) rf[k] = 0;
    wire [363:0] rf_head = rf[rf_r];
    // ACL result at the decision stage: mirror copy and/or encrypt flag
    wire         acl_hit = acl_p[NP][10];
    wire [1:0]   acl_act = acl_p[NP][9:8];
    wire [7:0]   acl_idx = acl_p[NP][7:0];
    wire         mir = fwd_en && mirror_en && acl_hit && (acl_act == 2'd0);
    // encrypt: only a frame routed into the L3VNI (act 8); its descriptor gets vid := {1'b1 encrypt, 3'b0, SA}
    wire         enc = fwd_en && crypto_en && acl_hit && (acl_act == 2'd1) && r_en_x && (r_dx[3:0] == 4'd8);
    wire [171:0] r_dx_e = enc ? {r_dx[171:16], 4'b1000, acl_idx, r_dx[3:0]} : r_dx;

    // ------------------------------------------------------------------------------------------------------------------
    // Frame delay line (DLY stages) incl. the decryption engine's side-band {esp, next header, pad}
    // ------------------------------------------------------------------------------------------------------------------
    reg          dv [0:DLY-1];
    reg          dsop [0:DLY-1];
    reg          deop [0:DLY-1];
    reg          derr [0:DLY-1];
    reg [5:0]    dlb [0:DLY-1];
    reg [255:0]  dd [0:DLY-1];
    reg [10:0]   dsb [0:DLY-1];
    initial for (k = 0; k < DLY; k = k + 1) begin
        dv[k] = 0; dsop[k] = 0; deop[k] = 0; derr[k] = 0; dlb[k] = 0; dd[k] = 0; dsb[k] = 0;
    end
    always @(posedge clk) begin
        dv[0] <= iv;
        dsop[0] <= isop;
        deop[0] <= ieop;
        derr[0] <= ierr;
        dlb[0] <= ilb;
        dd[0] <= id;
        dsb[0] <= {isb_esp, isb_nh, isb_pad};
        for (k = 1; k < DLY; k = k + 1) begin
            dv[k] <= dv[k-1];
            dsop[k] <= dsop[k-1];
            deop[k] <= deop[k-1];
            derr[k] <= derr[k-1];
            dlb[k] <= dlb[k-1];
            dd[k] <= dd[k-1];
            dsb[k] <= dsb[k-1];
        end
    end
    // ESP pop fields for the editor (fabric side): {1, next header, pad} into dmac[10:0] (acts 6, 9) or rip[10:0] (act 7)
    wire [10:0]  sb_eop = dsb[DLY-1];
    wire         eop_d  = deop[DLY-1];
    wire [171:0] hx_raw = rf_head[343:172];
    wire [3:0]   hx_act = hx_raw[3:0];
    wire         hx_pop = !SIDE_N[0] && sb_eop[10] && eop_d;
    wire [171:0] hx_dx  = (hx_pop && (hx_act == 4'd6 || hx_act == 4'd9)) ? {hx_raw[171:54], sb_eop, hx_raw[42:0]} :
                          (hx_pop && hx_act == 4'd7) ? {hx_raw[171:102], sb_eop, hx_raw[90:0]} : hx_raw;
    wire        ov_i = dv[DLY-1], osop_i = dsop[DLY-1], oeop_i = deop[DLY-1];
    // frame length: words before the current one x 32 + valid bytes of the last word
    reg  [8:0]  wcnt = 9'd0;                        // words of the delayed frame before the current one
    wire [13:0] len = {wcnt, 5'd0} + {8'd0, dlb[DLY-1]};
    always @(posedge clk) if (ov_i) wcnt <= osop_i ? 9'd1 : wcnt + 9'd1;
    wire        pop = ov_i && oeop_i;                // the delayed frame ends: its result entry is consumed

    // ------------------------------------------------------------------------------------------------------------------
    // Result FIFO write + counters. The decision is registered once more before the FIFO write (the FIFO's write data
    // comes from flops, not from the decision mux).
    // ------------------------------------------------------------------------------------------------------------------
    reg  [15:0] rf_under = 16'd0;                    // frames that arrived at the output before their result (must stay 0)
    reg  [31:0] c_punt = 0, c_inject = 0, c_flood = 0, c_l2 = 0, c_l3 = 0, c_drop = 0, c_dcp = 0,
                c_miss = 0, c_resp = 0, c_rlim = 0, c_mir = 0;
    reg  [2:0]  sync_clr = 0;
    reg          rr_v = 0, rr_en_x = 0, rr_en_h = 0, rr_miss = 0, rr_resp = 0, rr_lim = 0, rr_m = 0;
    reg  [12:0]  rr_fx = 0;
    reg  [171:0] rr_dx = 0, rr_dh = 0;
    reg  [2:0]   rr_cnt = 0;
    reg  [3:0]   rr_sess = 0;
    always @(posedge clk) begin
        rr_v <= pv[NP];
        rr_en_x <= w_en_x;
        rr_en_h <= w_en_h;
        rr_fx <= r_fx;
        rr_dx <= r_dx_e;
        rr_dh <= r_dh;
        rr_cnt <= r_cnt;
        rr_miss <= r_miss;
        rr_resp <= r_resp;
        rr_lim <= lim_hit;
        rr_m <= mir;
        rr_sess <= acl_idx[3:0];
        sync_clr <= {sync_clr[1:0], clr};
        if (rr_v) begin
            rf[rf_w] <= {rr_m, rr_sess, rr_en_x, rr_en_h, rr_fx, rr_dx, rr_dh};
            rf_w <= rf_w + 4'd1;
            if (rr_m) c_mir <= c_mir + 1;
            case (rr_cnt)
                3'd1: if (!rr_lim) c_punt <= c_punt + 1;
                3'd2: c_inject <= c_inject + 1;
                3'd3: c_flood <= c_flood + 1;
                3'd4: c_l2 <= c_l2 + 1;
                3'd5: c_l3 <= c_l3 + 1;
                3'd6: c_drop <= c_drop + 1;
                3'd7: c_dcp <= c_dcp + 1;
                default: ;
            endcase
            if (rr_miss) c_miss <= c_miss + 1;
            if (rr_resp) c_resp <= c_resp + 1;
            if (rr_lim) c_rlim <= c_rlim + 1;
        end
        if (pop) rf_r <= rf_r + 4'd1;
        if (ov_i && osop_i && rf_w == rf_r) rf_under <= rf_under + 16'd1;
        if (sync_clr[1] ^ sync_clr[2]) begin
            c_punt <= 0; c_inject <= 0; c_flood <= 0; c_l2 <= 0; c_l3 <= 0; c_drop <= 0; c_dcp <= 0;
            c_miss <= 0; c_resp <= 0; c_rlim <= 0; c_mir <= 0;
        end
    end

    // ------------------------------------------------------------------------------------------------------------------
    // Activity bitmaps and learn FIFO (NIC side). act_mac: one bit per MAC slot {way, index} (4096), act_ip / act_ip6:
    // one bit per /32 and /128 route slot (512 each). The learn FIFO holds 16 {vid, mac} keys; the last four learned
    // keys are remembered so a burst from one new source queues it once.
    // ------------------------------------------------------------------------------------------------------------------
    reg  [4095:0] act_mac = 0;
    reg  [511:0]  act_ip = 0, act_ip6 = 0;
    reg  [59:0]   lq [0:15];                         // learn FIFO: {vid, mac}
    reg  [4:0]    lw = 0, lr = 0;
    reg  [59:0]   recent0 = 0, recent1 = 0, recent2 = 0, recent3 = 0;
    reg  [7:0]    c_ldrop = 0;                       // learn keys dropped (FIFO full)
    reg  [2:0]    sync_cap = 0, sync_pop = 0;
    // set requests registered: the bitmap decoders start at flops
    reg           set_m = 0, set_i = 0, set_i6 = 0;
    reg [11:0]    set_ms = 0;
    reg [8:0]     set_is = 0, set_i6s = 0;
    initial for (k = 0; k < 16; k = k + 1) lq[k] = 0;
    wire [47:0]   c_smac = `C_SMAC(c);
    // a learnable source: a workload frame (not control VLAN) with a unicast source MAC that is not the gateway's
    wire          src_ok = SIDE_N[0] && pv[NP] && fwd_en && e_valid && !`C_CTL(c) && !c_smac[40] && (c_smac != gw_mac);
    wire [59:0]   lkey = {`C_VID0(c), c_smac};
    // learn: unknown source MAC or a MAC known as remote (= it moved here), not one of the last four learned keys
    wire          learn = src_ok && (!s_hit_p[18] || s_rem_p[18]) &&
                          (lkey != recent0) && (lkey != recent1) && (lkey != recent2) && (lkey != recent3);
    // the word the host addresses: act_addr[7] = 0 MAC bitmap, else act_addr[4] selects /128 (1) or /32 (0)
    wire [31:0]   act_word = !act_addr[7] ? act_mac[32 * act_addr[6:0] +: 32] :
                             act_addr[4] ? act_ip6[32 * act_addr[3:0] +: 32] : act_ip[32 * act_addr[3:0] +: 32];
    always @(posedge clk) begin
        sync_cap <= {sync_cap[1:0], act_cap};
        sync_pop <= {sync_pop[1:0], learn_pop};
        if (sync_cap[1] ^ sync_cap[2]) begin                      // capture + clear one word (a set in the same cycle wins)
            act_q <= act_word;
            if (!act_addr[7]) act_mac[32 * act_addr[6:0] +: 32] <= 32'd0;
            else if (act_addr[4]) act_ip6[32 * act_addr[3:0] +: 32] <= 32'd0;
            else act_ip[32 * act_addr[3:0] +: 32] <= 32'd0;
        end
        set_m <= src_ok && s_hit_p[18] && !s_rem_p[18];
        set_ms <= s_slot_p[18];
        set_i <= src_ok && i_hit_p[18] && (`C_IP4(c) || `C_ARP(c));
        set_is <= i_slot_p[18];
        set_i6 <= src_ok && i6_hit_p[18] && `C_IP6(c);
        set_i6s <= i6_slot_p[18];
        if (set_m) act_mac[set_ms] <= 1'b1;
        if (set_i) act_ip[set_is] <= 1'b1;
        if (set_i6) act_ip6[set_i6s] <= 1'b1;
        if (learn) begin
            if (lw - lr != 5'd16) begin
                lq[lw[3:0]] <= lkey;
                lw <= lw + 5'd1;
            end else c_ldrop <= c_ldrop + 8'd1;
            recent0 <= lkey;
            recent1 <= recent0;
            recent2 <= recent1;
            recent3 <= recent2;
        end
        if ((sync_pop[1] ^ sync_pop[2]) && lw != lr) lr <= lr + 5'd1;
        if (sync_clr[1] ^ sync_clr[2]) begin
            lw <= 0; lr <= 0; c_ldrop <= 0;
            recent0 <= 0; recent1 <= 0; recent2 <= 0; recent3 <= 0;
        end
    end
    assign learn_q = {lw != lr, 3'd0, lq[lr[3:0]]};

    // ------------------------------------------------------------------------------------------------------------------
    // Output stage (one cycle after the delay line; DLY counts up to here minus one)
    // ------------------------------------------------------------------------------------------------------------------
    always @(posedge clk) begin
        ov <= ov_i;
        osop <= osop_i;
        oeop <= oeop_i;
        oerr <= derr[DLY-1];
        olb <= dlb[DLY-1];
        od <= dd[DLY-1];
        en_x <= rf_head[358];
        en_h <= rf_head[357];
        en_m <= rf_head[363];
        desc_x <= {rf_head[356:344], len, hx_dx};
        desc_h <= {13'd0, len, rf_head[171:0]};
        // mirror copy: act 11, session in vid[3:0], dcp set on the fabric side (the copy is of a VXLAN frame)
        desc_m <= {13'd0, len, D(4'd11, {8'd0, rf_head[362:359]}, 3'd0, 24'd0, 48'd0, 32'd0, 48'd0, !SIDE_N[0])};
    end
    assign dbg = {rf_under, c_ldrop, rf_w, rf_r};
    assign n_punt = c_punt;
    assign n_inject = c_inject;
    assign n_flood = c_flood;
    assign n_l2 = c_l2;
    assign n_l3 = c_l3;
    assign n_drop = c_drop;
    assign n_dcp = c_dcp;
    assign n_miss = c_miss;
    assign n_resp = c_resp;
    assign n_rlim = c_rlim;
    assign n_mirror = c_mir;
endmodule
