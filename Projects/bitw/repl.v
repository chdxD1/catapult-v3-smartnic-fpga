// ====================================================================================================================
// repl.v - fw_repl: BUM (broadcast / unknown unicast / multicast) ingress replication on the fabric transmit side.
//
// Position in the datapath (bitw.v, side Q TX clock):
//     fw_fifo x (NIC -> fabric)  -->  fw_repl  -->  fw_arb (behind the mirror copies)  -->  frame_edit Q  -->  gcm_tx
//
// Frames whose descriptor carries the replicate flag are not forwarded as they arrive but stored (whole frame, up to
// DEPTH words) and then emitted once per entry of their flood list - a run of FLOOD-table entries starting at the
// descriptor's list index - each copy with the entry's VTEP IP / underlay MAC patched into the descriptor, so that the
// editor's action 5 (VXLAN encap) sends one copy to every remote VTEP of the bridge domain. All other frames pass
// through unchanged (combinational pass-through, no added latency).
//
// Back-pressure: the upstream FIFO is not popped (irdy low) while a stored frame is being replayed, so replication
// simply slows the stream down; the FIFO in front drops whole frames when it fills, as for any oversubscription.
//
// Descriptor (199 bits, as produced by fwd.v):
//     [185:0]    as the editor sees it: {len, dcp, rmac, rip, dmac, vni, pcp, vid, act}
//                  [170:123] rmac (outer dst MAC)   [122:91] rip (remote VTEP IP)   [90:0] dmac, vni, pcp, vid, act
//     [186]      replicate flag (this module consumes it and clears it in the copies)
//     [198:187]  flood list index (first FLOOD-table entry)
// FLOOD table (table 12, 4096 x 82 bits, written in this clock domain through tw_*):
//     [31:0] VTEP IP   [79:32] underlay MAC   [80] entry valid   [81] last entry of the list
// An empty list (first entry invalid) drops the frame, a frame longer than the buffer is dropped too; both are counted
// in n_drop ({long[15:0], empty[15:0]}).
// ====================================================================================================================
module fw_repl #(parameter DEPTH = 512) (
    input  wire         clk, clr,                                // clr: toggle -> counters cleared
    // ---- table writes (tbl_writer, this clock) ----
    input  wire         tw_we,
    input  wire [3:0]   tw_sel,
    input  wire [15:0]  tw_addr,
    input  wire [127:0] tw_data,
    // ---- input stream (from the fw_fifo) ----
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    input  wire [198:0] idesc,
    output wire         irdy,
    // ---- output stream (to the arbiter / editor) ----
    output wire         ov, osop, oeop, oerr,
    output wire [5:0]   olb,
    output wire [255:0] od,
    output wire [198:0] odesc,
    input  wire         ordy,
    // ---- counters ----
    output wire [31:0]  n_copies, n_drop                         // copies emitted; {long frames dropped[15:0], empty lists[15:0]}
);
    localparam AW = $clog2(DEPTH);
    // main state: pass-through / storing a replicated frame / emitting its copies
    localparam [1:0] S_THRU = 2'd0, S_STORE = 2'd1, S_EMIT = 2'd2;
    // emit sub-state: present the list index / wait for the RAM / check the entry / replay the frame
    localparam [1:0] E_ADDR = 2'd0, E_READ = 2'd1, E_CHECK = 2'd2, E_RUN = 2'd3;

    // ------------------------------------------------------------------
    // Flood list table (table 12)
    // ------------------------------------------------------------------
    wire [81:0]  q_fl;
    reg  [11:0]  a_fl = 12'd0;
    sdp_ram #(82, 12) r_fl (.clk(clk), .we(tw_we && tw_sel == 4'd12), .waddr(tw_addr[11:0]), .wdata(tw_data[81:0]),
                            .raddr(a_fl), .q(q_fl));

    // ------------------------------------------------------------------
    // Frame buffer: one stored frame, {err, sop, eop, lb, data} per word
    // ------------------------------------------------------------------
    reg  [264:0] mem [0:DEPTH-1];
    reg  [264:0] q = 265'd0;                                     // RAM read data
    reg  [AW:0]  wc = {(AW+1){1'b0}};                            // words accepted of the frame being stored (saturates at DEPTH)
    reg  [AW:0]  nw = {(AW+1){1'b0}};                            // words of the stored frame
    reg  [AW-1:0] ra = {AW{1'b0}};                               // replay read address

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    reg  [1:0]   st = S_THRU, es = E_ADDR;
    reg          passing = 1'b0;                                 // a non-replicated frame is going through (do not start a store mid-frame)
    reg          ovf = 1'b0;                                     // the frame being stored does not fit
    reg  [198:0] dsc = 199'd0;                                   // descriptor of the stored frame
    reg  [11:0]  idx = 12'd0;                                    // current list entry
    reg  [81:0]  ent = 82'd0;                                    // the entry being replayed
    reg          first = 1'b1;                                   // no copy emitted yet for this frame (an empty list counts only then)
    reg  [31:0]  ncop = 32'd0; reg [15:0] nlong = 16'd0, nempty = 16'd0;
    reg  [2:0]   sync_clr = 3'd0;

    wire         begin_store = (st == S_THRU) && !passing && iv && isop && idesc[186];   // sop of a replicated frame
    wire         thru = (st == S_THRU) && !begin_store;
    wire         storing = (st == S_STORE) || begin_store;

    // Replay read side: the RAM has one cycle of latency, so up to two words are kept in flight / in a two-entry skid
    // (s0 = head, s1 = second) and the output runs at one word per cycle even under back-pressure.
    reg          rdq = 1'b0;                                     // a read was issued last cycle: q is valid now
    reg          done = 1'b0;                                    // every word of the copy has been read
    reg  [1:0]   cnt = 2'd0;                                     // words in the skid (0..2)
    reg  [264:0] s0 = 265'd0, s1 = 265'd0;
    wire         run = (st == S_EMIT) && (es == E_RUN);
    wire         r_v = run && (cnt != 2'd0);                     // replay output valid
    wire         pop = r_v && ordy;                              // replay word accepted
    wire [1:0]   occ = cnt + {1'b0, rdq};                        // words in the skid + the one arriving from the RAM
    wire         issue = run && !done && (occ < 2'd2 || pop);    // issue a read when there will be room for its result

    // ------------------------------------------------------------------
    // Outputs
    // ------------------------------------------------------------------
    assign irdy  = storing ? 1'b1 : (thru ? ordy : 1'b0);        // storing never stalls; replaying blocks the input
    assign ov    = thru ? iv : r_v;
    assign {oerr, osop, oeop, olb, od} = thru ? {ierr, isop, ieop, ilb, id} : s0;
    // copies: rmac/rip from the list entry, replicate flag and list index cleared
    assign odesc = thru ? idesc : {13'd0, dsc[185:171], ent[79:32], ent[31:0], dsc[90:0]};
    assign n_copies = ncop; assign n_drop = {nlong, nempty};

    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        if (thru && iv && ordy) passing <= !ieop;

        // ---- store: write every input word of the replicated frame ----
        if (storing && iv) begin
            if (begin_store) begin
                mem[0] <= {ierr, isop, ieop, ilb, id};
                wc <= 1;
                ovf <= 1'b0;
            end
            else if (!wc[AW]) begin                              // room left (wc < DEPTH)
                mem[wc[AW-1:0]] <= {ierr, isop, ieop, ilb, id};
                wc <= wc + 1'b1;
            end
            else ovf <= 1'b1;
            if (ieop) begin
                if (!begin_store && (ovf || wc[AW])) begin       // too long: drop it
                    st <= S_THRU;
                    nlong <= nlong + 16'd1;
                end
                else begin                                       // complete: go and emit
                    st <= S_EMIT;
                    es <= E_ADDR;
                    nw <= begin_store ? 1 : wc + 1'b1;
                    dsc <= idesc;
                    idx <= idesc[198:187];
                    first <= 1'b1;
                end
            end
            else st <= S_STORE;
        end

        // ---- emit: one copy per flood-list entry ----
        if (st == S_EMIT) case (es)
            E_ADDR:  begin a_fl <= idx; es <= E_READ; end
            E_READ:  es <= E_CHECK;                              // q_fl valid next cycle
            E_CHECK: begin
                ent <= q_fl;
                if (!q_fl[80]) begin                             // invalid entry: list ends (empty list = drop)
                    st <= S_THRU;
                    if (first) nempty <= nempty + 16'd1;
                end
                else begin
                    es <= E_RUN;
                    ra <= 0;
                    done <= 1'b0;
                    cnt <= 2'd0;
                    rdq <= 1'b0;
                end
            end
            E_RUN: begin
                rdq <= issue;
                if (issue) begin
                    q <= mem[ra];
                    ra <= ra + 1'b1;
                    if ({1'b0, ra} + 1'b1 == nw) done <= 1'b1;
                end
                // skid: words arrive in q (when rdq) and leave from s0 (when pop)
                case (cnt)
                    2'd0: if (rdq) begin s0 <= q; cnt <= 2'd1; end
                    2'd1: if (pop && rdq) s0 <= q;
                          else if (pop) cnt <= 2'd0;
                          else if (rdq) begin s1 <= q; cnt <= 2'd2; end
                    default: if (pop) begin s0 <= s1; cnt <= 2'd1; end
                endcase
                if (pop && s0[262]) begin                        // the copy's eop word was accepted
                    ncop <= ncop + 32'd1;
                    first <= 1'b0;
                    if (ent[81]) st <= S_THRU;                   // last entry of the list
                    else begin idx <= idx + 12'd1; es <= E_ADDR; end
                end
            end
        endcase

        if (sync_clr[1] ^ sync_clr[2]) begin ncop <= 32'd0; nlong <= 16'd0; nempty <= 16'd0; end
    end
endmodule
