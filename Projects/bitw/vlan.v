// VLAN modifier on the frame-word stream (see mac40.v for the fw format): applies the action that arrives with the
// sop word (from classify.v) to the frame:
//   action 0 pass, 1 drop, 2 swap (TCI := {pcp, 0, vid}), 3 push (insert a tag {pcp, 0, vid} before the existing
//   header), 4 pop (remove the outer tag).
module vlan_mod (
    input  wire         clk,
    input  wire         clr,
    input  wire         bypass,                     // table ignored, everything passes
    // input stream; action for the frame arrives with its sop word (en = 0: the frame is not for this destination)
    input  wire         iv, isop, ieop, ierr, ien,
    input  wire [3:0]   iact,
    input  wire [11:0]  ivid,
    input  wire [2:0]   ipcp,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    // output stream
    output reg          ov = 1'b0, osop = 1'b0, oeop = 1'b0, oerr = 1'b0,
    output reg  [5:0]   olb = 6'd0,
    output reg  [255:0] od = 256'd0,
    output wire [31:0]  n_pass, n_drop, n_swap, n_push, n_pop
);
    // ---- two-stage delay line (the modifier needs one word of lookahead for pop) ----
    reg          v1 = 0, sop1 = 0, eop1 = 0, err1 = 0, v2 = 0, sop2 = 0, eop2 = 0, err2 = 0;
    reg  [5:0]   lb1 = 0, lb2 = 0;
    reg  [255:0] d1 = 0, d2 = 0;
    reg  [3:0]   a1 = 0, a2 = 0;         // action travelling with the sop word (drop when not enabled)
    reg  [11:0]  nv1 = 0, nv2 = 0;
    reg  [2:0]   pc1 = 0, pc2 = 0;
    wire [3:0]   iact_eff = bypass ? 4'd0 : (ien ? iact : 4'd1);
    always @(posedge clk) begin
        v1 <= iv; sop1 <= isop; eop1 <= ieop; err1 <= ierr; lb1 <= ilb; d1 <= id; a1 <= iact_eff; nv1 <= ivid; pc1 <= ipcp;
        v2 <= v1; sop2 <= sop1; eop2 <= eop1; err2 <= err1; lb2 <= lb1; d2 <= d1; a2 <= a1; nv2 <= nv1; pc2 <= pc1;
    end
    reg  [3:0]  act = 4'd0;              // action for the frame in progress (latched at its sop)
    reg  [2:0]  pcp = 3'd0;
    reg  [11:0] nvid = 12'd0;
    wire [3:0]  act_now = sop2 ? a2 : act;
    wire [2:0]  pcp_now = sop2 ? pc2 : pcp;
    wire [11:0] vid_now = sop2 ? nv2 : nvid;
    always @(posedge clk) if (v2 && sop2) begin act <= a2; pcp <= pc2; nvid <= nv2; end
    // stage 2 -> transformed words (up to two per input word at a frame end), into a small dual-push FIFO
    wire [15:0] newtag_tci = {pcp_now, 1'b0, vid_now[11:8], vid_now[7:0]};          // bytes 14,15 as they appear in the word
    wire [31:0] newtag = {vid_now[7:0], pcp_now, 1'b0, vid_now[11:8], 8'h00, 8'h81};  // bytes 12..15 = 81 00 TCI_hi TCI_lo
    reg  [31:0]  carry = 32'd0;          // push: the 4 bytes shifted out of the previous word
    reg  [255:0] pend = 256'd0;          // pop: previous word waiting for the next word's first 4 bytes
    reg          pend_sop = 1'b0;
    reg          a_v, a_sop, a_eop, a_err, b_v, b_sop, b_eop, b_err;
    reg  [5:0]   a_lb, b_lb;
    reg  [255:0] a_d, b_d;
    reg          n_pend_v; reg [255:0] n_pend; reg n_pend_sop; reg [31:0] n_carry;
    reg          pend_v = 1'b0;
    reg  [31:0]  c_pass = 0, c_drop = 0, c_swap = 0, c_push = 0, c_pop = 0;
    reg  [2:0]   sync_clr = 3'd0;
    always_comb begin
        a_v = 1'b0; a_sop = 1'b0; a_eop = 1'b0; a_err = 1'b0; a_lb = 6'd32; a_d = d2;
        b_v = 1'b0; b_sop = 1'b0; b_eop = 1'b0; b_err = 1'b0; b_lb = 6'd32; b_d = 256'd0;
        n_pend_v = pend_v; n_pend = pend; n_pend_sop = pend_sop; n_carry = carry;
        if (v2) case (act_now)
            4'd1: begin end                                                 // drop
            4'd2: begin                                                     // swap: rewrite TCI in the sop word
                a_v = 1'b1; a_sop = sop2; a_eop = eop2; a_err = err2; a_lb = lb2; a_d = d2;
                if (sop2 && (d2[8*12 +: 16] == 16'h0081)) begin a_d[8*14 +: 8] = newtag_tci[15:8]; a_d[8*15 +: 8] = newtag_tci[7:0]; end
            end
            4'd3: begin                                                     // push: insert 4 bytes at offset 12
                a_v = 1'b1; a_sop = sop2; a_err = err2;
                if (sop2) begin a_d = {d2[8*28-1:8*12], newtag, d2[8*12-1:0]}; n_carry = d2[255:224]; end
                else      begin a_d = {d2[8*28-1:0], carry};                n_carry = d2[255:224]; end
                if (eop2) begin
                    if (lb2 <= 6'd28) begin a_eop = 1'b1; a_lb = lb2 + 6'd4; end
                    else begin a_lb = 6'd32; b_v = 1'b1; b_eop = 1'b1; b_err = err2; b_lb = lb2 - 6'd28; b_d = {224'd0, d2[255:224]}; end
                end
            end
            4'd4: begin                                                     // pop: remove bytes 12..15 (needs the next word)
                if (sop2) begin
                    if (!(d2[8*12 +: 16] == 16'h0081)) begin                // untagged after all: pass through
                        a_v = 1'b1; a_sop = 1'b1; a_eop = eop2; a_err = err2; a_lb = lb2; a_d = d2;
                    end else if (eop2) begin                                // single-word frame (runt): 28 bytes max
                        a_v = 1'b1; a_sop = 1'b1; a_eop = 1'b1; a_err = err2; a_lb = lb2 - 6'd4; a_d = {32'd0, d2[255:128], d2[8*12-1:0]};
                    end else begin n_pend_v = 1'b1; n_pend = {32'd0, d2[255:128], d2[8*12-1:0]}; n_pend_sop = 1'b1; end   // bytes 0..27 of the output word
                end else if (pend_v) begin
                    // output word = pend bytes 0..27 + this word's bytes 0..3
                    a_v = 1'b1; a_sop = pend_sop; a_err = err2; a_d = {d2[31:0], pend[223:0]};
                    if (eop2) begin
                        if (lb2 <= 6'd4) begin a_eop = 1'b1; a_lb = 6'd28 + lb2; n_pend_v = 1'b0; end
                        else begin b_v = 1'b1; b_eop = 1'b1; b_err = err2; b_lb = lb2 - 6'd4; b_d = {32'd0, d2[255:32]}; n_pend_v = 1'b0; end
                    end else begin n_pend = {32'd0, d2[255:32]}; n_pend_sop = 1'b0; end
                end else begin                                              // pop state lost (should not happen): pass
                    a_v = 1'b1; a_eop = eop2; a_err = err2; a_lb = lb2; a_d = d2;
                end
            end
            default: begin a_v = 1'b1; a_sop = sop2; a_eop = eop2; a_err = err2; a_lb = lb2; a_d = d2; end   // pass
        endcase
    end
    always @(posedge clk) begin
        pend_v <= n_pend_v; pend <= n_pend; pend_sop <= n_pend_sop; carry <= n_carry;
        sync_clr <= {sync_clr[1:0], clr};
        if (v2 && eop2) case (act_now)
            4'd1: c_drop <= c_drop + 1; 4'd2: c_swap <= c_swap + 1; 4'd3: c_push <= c_push + 1; 4'd4: c_pop <= c_pop + 1; default: c_pass <= c_pass + 1;
        endcase
        if (sync_clr[1] ^ sync_clr[2]) begin c_pass <= 0; c_drop <= 0; c_swap <= 0; c_push <= 0; c_pop <= 0; end
    end
    assign n_pass = c_pass; assign n_drop = c_drop; assign n_swap = c_swap; assign n_push = c_push; assign n_pop = c_pop;
    // ---- dual-push / single-pop FIFO (8 deep) ----
    reg  [264:0] q [0:7];
    reg  [3:0]   wp = 4'd0, rp = 4'd0;
    wire [3:0]   lvl = wp - rp;
    integer      qi;
    initial for (qi = 0; qi < 8; qi = qi + 1) q[qi] = 265'd0;
    always @(posedge clk) begin
        if (a_v) q[wp[2:0]] <= {a_err, a_sop, a_eop, a_lb, a_d};
        if (b_v) q[(wp + {3'd0, a_v}) & 4'h7] <= {b_err, b_sop, b_eop, b_lb, b_d};
        wp <= wp + {3'd0, a_v} + {3'd0, b_v};
        ov <= 1'b0;
        if (lvl != 4'd0) begin
            rp <= rp + 4'd1;
            {oerr, osop, oeop, olb, od} <= q[rp[2:0]]; ov <= 1'b1;
        end
    end
endmodule
