// Classifier: VLAN table lookup + punt/inject decision for one side. Produces the (two-cycle delayed) frame stream with
// an action per destination attached to the sop word, for two vlan_mod instances: "x" = towards the other side (cross),
// "h" = back towards this side's own link partner (hairpin; only the NIC side has that path).
// Table entry: [3:0] vlan action, [15:4] vid, [18:16] pcp, [19] punt everything in this VLAN.
// Model (towards VXLAN EVPN): the fabric side is the underlay port; the NIC side carries workload VLANs (future VNIs).
// The control plane (FRR in a container) hangs on the NIC's control VF behind a control VLAN: its base interface is the
// underlay-facing interface, its inner-tagged subinterfaces are the workload VLANs.
// Rules (punt_en): a frame tagged with ctl_vid is an injected control frame: the control tag is popped; with an inner
// tag it goes back to the NIC side (workload VLAN), without one to the fabric (underlay). A frame to gw_mac, a
// broadcast/multicast, or one from a punt-all VLAN is punted: the control tag is pushed and it goes to the hairpin on
// the NIC side (SIDE_N) or across on the fabric side (so it reaches the NIC's control VF); NIC-side broadcasts are
// additionally forwarded across with the table action (flood placeholder until BUM goes into VXLAN). Everything else:
// table action, across.
module classify #(parameter SIDE_N = 1) (
    input  wire         clk, clr,
    input  wire         punt_en,
    input  wire [47:0]  gw_mac,
    input  wire [11:0]  ctl_vid,
    input  wire [2:0]   ctl_pcp,
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    output reg  [11:0]  t_addr = 12'd0,
    input  wire [31:0]  t_q,
    output reg          ov = 1'b0, osop = 1'b0, oeop = 1'b0, oerr = 1'b0,
    output reg  [5:0]   olb = 6'd0,
    output reg  [255:0] od = 256'd0,
    output reg          en_x = 1'b0, en_h = 1'b0,
    output reg  [3:0]   act_x = 4'd0, act_h = 4'd0,
    output reg  [11:0]  vid_x = 12'd0, vid_h = 12'd0,
    output reg  [2:0]   pcp_x = 3'd0, pcp_h = 3'd0,
    output wire [31:0]  n_punt, n_inject, n_flood
);
    wire        is_tagged = (id[8*12 +: 16] == 16'h0081);
    wire [11:0] vid = is_tagged ? {id[8*14 +: 4], id[8*15 +: 8]} : 12'd0;
    always @(posedge clk) if (iv && isop) t_addr <= vid;
    reg          v0 = 0, sop0 = 0, eop0 = 0, err0 = 0; reg [5:0] lb0 = 0; reg [255:0] d0 = 0;
    reg          v1 = 0, sop1 = 0, eop1 = 0, err1 = 0; reg [5:0] lb1 = 0; reg [255:0] d1 = 0;
    always @(posedge clk) begin
        v0 <= iv; sop0 <= isop; eop0 <= ieop; err0 <= ierr; lb0 <= ilb; d0 <= id;
        v1 <= v0; sop1 <= sop0; eop1 <= eop0; err1 <= err0; lb1 <= lb0; d1 <= d0;
    end
    // decision on the stage-1 word: t_addr was registered when it entered, the RAM output is on t_q now
    wire [31:0] ent = t_q;
    wire        tag1 = (d1[8*12 +: 16] == 16'h0081);
    wire [11:0] vid1 = tag1 ? {d1[8*14 +: 4], d1[8*15 +: 8]} : 12'd0;
    wire [47:0] dst1 = {d1[7:0], d1[15:8], d1[23:16], d1[31:24], d1[39:32], d1[47:40]};
    wire        bcast = d1[0];                                   // group bit of the first byte
    wire        inner1 = (d1[8*16 +: 16] == 16'h0081);          // a second tag behind the control tag
    wire        inject = punt_en && tag1 && (vid1 == ctl_vid);
    wire        punt   = punt_en && !inject && (ent[19] || bcast || (dst1 == gw_mac));
    reg  [31:0] c_punt = 0, c_inject = 0, c_flood = 0;
    reg  [2:0]  sync_clr = 0;
    always @(posedge clk) begin
        ov <= v1; osop <= sop1; oeop <= eop1; oerr <= err1; olb <= lb1; od <= d1;
        sync_clr <= {sync_clr[1:0], clr};
        if (v1 && sop1) begin
            // defaults: table action across, nothing on the hairpin
            en_x <= 1'b1; act_x <= ent[3:0]; vid_x <= ent[15:4]; pcp_x <= ent[18:16];
            en_h <= 1'b0; act_h <= 4'd0; vid_h <= 12'd0; pcp_h <= 3'd0;
            if (inject) begin
                act_x <= 4'd4; act_h <= 4'd4;                                   // pop the control tag
                en_x <= !inner1 || !SIDE_N[0]; en_h <= SIDE_N[0] && inner1;    // inner tag -> workloads, none -> underlay
                c_inject <= c_inject + 32'd1;
            end else if (punt) begin
                if (SIDE_N) begin
                    en_h <= 1'b1; act_h <= 4'd3; vid_h <= ctl_vid; pcp_h <= ctl_pcp;   // push control tag, hairpin
                    en_x <= bcast && !ent[19];                                          // flood copy across
                    if (bcast && !ent[19]) c_flood <= c_flood + 32'd1;
                end else begin
                    en_x <= 1'b1; act_x <= 4'd3; vid_x <= ctl_vid; pcp_x <= ctl_pcp;   // push control tag, across to the NIC
                end
                c_punt <= c_punt + 32'd1;
            end
        end
        if (sync_clr[1] ^ sync_clr[2]) begin c_punt <= 0; c_inject <= 0; c_flood <= 0; end
    end
    assign n_punt = c_punt; assign n_inject = c_inject; assign n_flood = c_flood;
endmodule

// Two frame sources into one transmitter: strict priority for source 1 (control / hairpin), switching only between frames.
module fw_arb (
    input  wire         clk,
    input  wire         v0, sop0, eop0, err0, input wire [5:0] lb0, input wire [255:0] d0, output wire rdy0,
    input  wire         v1, sop1, eop1, err1, input wire [5:0] lb1, input wire [255:0] d1, output wire rdy1,
    output wire         ov, osop, oeop, oerr, output wire [5:0] olb, output wire [255:0] od, input wire ordy
);
    reg sel = 1'b0, busy = 1'b0;
    wire pick1 = busy ? sel : v1;              // between frames: source 1 if it has something
    wire pick0 = busy ? !sel : (!v1 && v0);
    assign ov = pick1 ? v1 : (pick0 ? v0 : 1'b0);
    assign osop = pick1 ? sop1 : sop0; assign oeop = pick1 ? eop1 : eop0; assign oerr = pick1 ? err1 : err0;
    assign olb = pick1 ? lb1 : lb0; assign od = pick1 ? d1 : d0;
    assign rdy1 = pick1 && ordy; assign rdy0 = pick0 && ordy;
    always @(posedge clk) if (ov && ordy) begin
        if (!busy) begin busy <= !oeop; sel <= pick1; end
        else if (oeop) busy <= 1'b0;
    end
endmodule
