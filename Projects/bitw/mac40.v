// MAC layer on top of pcs40.v: frames as 256-bit words ("fw": valid, data, sop, eop, lb = valid bytes in the last word
// 1..32, err). rx_mac turns aligned 4-block groups into frame words (realigned so frame byte 0 is at bit 0), checks and
// strips the FCS, drops MAC control (PAUSE) frames. tx_mac does the reverse: preamble/S0, FCS generation, T block, IPG,
// and can inject PAUSE frames. fw_fifo is the dual-clock store-and-forward FIFO between the two clock domains.
// Byte i of a word is bits [8i+7:8i] (first on the wire); a group's lane k block occupies bytes 8k..8k+7.

// ---------------------------------------------------------------------------------------------------------------
module rx_mac (
    input  wire         clk,
    input  wire         gvalid,
    input  wire [263:0] gdata,
    input  wire         clr,
    output reg          fv = 1'b0,
    output reg  [255:0] fd = 256'd0,
    output reg          fsop = 1'b0, feop = 1'b0, ferr = 1'b0,
    output reg  [5:0]   flb = 6'd0,
    output wire [31:0]  n_frames, n_crc_err, n_ctrl, n_short,
    output reg          pz_valid = 1'b0,            // a PAUSE frame (opcode 1) was received: pulse
    output reg  [15:0]  pz_quanta = 16'd0
);
    function is_s; input [65:0] b; is_s = (b[65:64] == 2'b10) && (b[7:0] == 8'h78); endfunction
    function [3:0] t_len; input [65:0] b; reg [7:0] t;   // 0..7 data bytes, 8 = not a T block
        begin t = b[7:0];
            t_len = (b[65:64] != 2'b10) ? 4'd8 : (t == 8'h87) ? 4'd0 : (t == 8'h99) ? 4'd1 : (t == 8'hAA) ? 4'd2 : (t == 8'hB4) ? 4'd3 :
                    (t == 8'hCC) ? 4'd4 : (t == 8'hD2) ? 4'd5 : (t == 8'hE1) ? 4'd6 : (t == 8'hFF) ? 4'd7 : 4'd8; end
    endfunction
    // ================= stage 1: realignment, up to two words per cycle (old frame's last + new frame's first) =================
    reg  [263:0] gp = 264'd0;
    reg          inf = 1'b0;                         // current frame open
    reg          first = 1'b0;                       // its next word is the first
    reg  [2:0]   sh = 3'd1;                          // offset of its first data block in the window (1..4)
    reg          ending = 1'b0;                      // previous frame: T seen in the last group beyond that cycle's word
    reg  [2:0]   endsh = 3'd1, endq = 3'd0;
    reg  [3:0]   endn = 4'd0;
    reg          endfirst = 1'b0;
    // window payloads; a T block's data bytes follow its type byte, so they are shifted down by one byte here
    reg  [3:0]   gp_tm = 4'd0;                       // which blocks of gp are T blocks
    wire [3:0]   gd_tm = {t_len(gdata[198 +: 66]) != 4'd8, t_len(gdata[132 +: 66]) != 4'd8, t_len(gdata[66 +: 66]) != 4'd8, t_len(gdata[0 +: 66]) != 4'd8};
    function [63:0] pay; input [63:0] b; input t; pay = t ? {8'd0, b[63:8]} : b; endfunction
    wire [511:0] win = {pay(gdata[198 +: 64], gd_tm[3]), pay(gdata[132 +: 64], gd_tm[2]), pay(gdata[66 +: 64], gd_tm[1]), pay(gdata[0 +: 64], gd_tm[0]),
                        pay(gp[198 +: 64], gp_tm[3]), pay(gp[132 +: 64], gp_tm[2]), pay(gp[66 +: 64], gp_tm[1]), pay(gp[0 +: 64], gp_tm[0])};
    wire [255:0] word  = win[64*sh +: 256];
    wire [255:0] wordE = win[64*endsh +: 256];
    reg  [3:0]  s_at, t_at, t_n; reg s_found, t_found;
    integer k;
    always_comb begin
        s_found = 1'b0; s_at = 4'd0; t_found = 1'b0; t_at = 4'd0; t_n = 4'd0;
        for (k = 3; k >= 0; k = k - 1) begin         // lowest index wins
            if (is_s(gdata[66*k +: 66])) begin s_found = 1'b1; s_at = k[3:0]; end
            if (t_len(gdata[66*k +: 66]) != 4'd8) begin t_found = 1'b1; t_at = k[3:0]; t_n = t_len(gdata[66*k +: 66]); end
        end
    end
    reg          a_v, a_sop, b_v, b_sop, b_eop, b_fe;  // A = ending frame's final word, B = current frame's word, b_fe = forced error (truncated)
    reg  [5:0]   a_lb, b_lb;
    reg          n_inf, n_first, n_ending, n_endfirst; reg [2:0] n_sh, n_endsh, n_endq; reg [3:0] n_endn;
    wire         s_after_t = s_found && (!t_found || s_at > t_at);
    always_comb begin
        a_v = 1'b0; a_sop = 1'b0; a_lb = 6'd0; b_v = 1'b0; b_sop = 1'b0; b_eop = 1'b0; b_fe = 1'b0; b_lb = 6'd32;
        n_inf = inf; n_first = first; n_sh = sh; n_ending = ending && !gvalid; n_endsh = endsh; n_endq = endq; n_endn = endn; n_endfirst = endfirst;   // hold across invalid (marker) cycles
        if (gvalid) begin
            if (ending) begin a_v = 1'b1; a_sop = endfirst; a_lb = {endq - endsh, 3'd0} + {2'd0, endn}; end
            if (inf) begin
                b_v = 1'b1; b_sop = first; n_first = 1'b0;
                if (t_found && ({1'b0, t_at[2:0]} < {1'b0, sh})) begin       // T inside this word
                    b_eop = 1'b1; b_lb = {3'd4 + t_at[2:0] - sh, 3'd0} + {2'd0, t_n}; n_inf = 1'b0;
                end else if (t_found) begin                                 // T beyond this word: final word next cycle
                    n_ending = 1'b1; n_endsh = sh; n_endq = t_at[2:0]; n_endn = t_n; n_endfirst = 1'b0; n_inf = 1'b0;
                end else if (s_found) begin                                 // a new frame starts before this one ended: truncated
                    b_eop = 1'b1; b_fe = 1'b1; n_inf = 1'b0;
                end
            end else if (s_found && t_found && t_at > s_at) begin          // frame starts and ends in this group
                n_ending = 1'b1; n_endsh = s_at[2:0] + 3'd1; n_endq = t_at[2:0]; n_endn = t_n; n_endfirst = 1'b1;
            end
            if (s_after_t && !(s_found && t_found && t_at > s_at && !inf)) begin
                n_inf = 1'b1; n_first = 1'b1; n_sh = s_at[2:0] + 3'd1;
            end
        end
    end
    always @(posedge clk) begin
        if (gvalid) begin gp <= gdata; gp_tm <= gd_tm; end
        inf <= n_inf; first <= n_first; sh <= n_sh; ending <= n_ending; endsh <= n_endsh; endq <= n_endq; endn <= n_endn; endfirst <= n_endfirst;
    end
    // ================= dual-push / single-pop word FIFO (16 deep) =================
    reg  [264:0] q [0:15];                           // {sop, eop, lb[5:0], data} = 1+1+6+256 = 264 -> use 265 for alignment
    reg  [4:0]   wp = 5'd0, rp = 5'd0;
    wire [4:0]   lvl = wp - rp;
    wire         q_empty = (lvl == 5'd0);
    integer      qi;
    initial for (qi = 0; qi < 16; qi = qi + 1) q[qi] = 265'd0;
    always @(posedge clk) begin
        if (a_v) q[wp[3:0]] <= {1'b0, a_sop, 1'b1, a_lb, wordE};
        if (b_v) q[(wp + {4'd0, a_v}) & 5'h0F] <= {b_fe, b_sop, b_eop, b_lb, word};
        wp <= wp + {4'd0, a_v} + {4'd0, b_v};
        if (!q_empty) rp <= rp + 5'd1;
    end
    reg          w_v = 1'b0;                         // FIFO output registered: the read mux is off the CRC path
    reg  [264:0] w = 265'd0;
    always @(posedge clk) begin w_v <= !q_empty; w <= q[rp[3:0]]; end
    wire         w_sop = w[263], w_eop = w[262], w_fe = w[264];
    wire [5:0]   w_lb  = w[261:256];
    wire [255:0] w_d   = w[255:0];
    // ================= stage 2: FCS strip with one pending word; CRC on the unstripped stream =================
    reg          pv = 1'b0, psop = 1'b0, pfinal = 1'b0, pfe = 1'b0, efe = 1'b0;
    reg  [5:0]   plb = 6'd32;
    reg  [255:0] pd = 256'd0;
    reg          ev = 1'b0, esop = 1'b0, eeop = 1'b0, eshort = 1'b0;
    reg  [5:0]   elb = 6'd32;
    reg  [255:0] ed = 256'd0;
    always @(posedge clk) begin
        ev <= 1'b0; esop <= 1'b0; eeop <= 1'b0; elb <= 6'd32; eshort <= 1'b0; efe <= 1'b0;
        if (pv && pfinal) begin                                 // flush a stored final word
            ev <= 1'b1; esop <= psop; eeop <= 1'b1; ed <= pd; elb <= plb; efe <= pfe; pv <= 1'b0; pfinal <= 1'b0;
            if (w_v) begin pv <= 1'b1; psop <= w_sop; pd <= w_d; plb <= w_eop ? w_lb - 6'd4 : 6'd32; pfinal <= w_eop; pfe <= w_fe; if (w_eop && w_lb <= 6'd4) begin pv <= 1'b0; pfinal <= 1'b0; eshort <= 1'b1; end end
        end else if (w_v) begin
            if (w_eop && !w_sop && pv && (w_lb <= 6'd4)) begin   // FCS reaches into the previous word
                ev <= 1'b1; esop <= psop; eeop <= 1'b1; ed <= pd; elb <= 6'd28 + w_lb; efe <= w_fe; pv <= 1'b0;
            end else begin
                if (pv) begin ev <= 1'b1; esop <= psop; ed <= pd; end
                if (w_eop && (w_lb <= 6'd4)) begin pv <= 1'b0; eshort <= 1'b1; end   // runt
                else begin pv <= 1'b1; psop <= w_sop; pd <= w_d; plb <= w_eop ? w_lb - 6'd4 : 6'd32; pfinal <= w_eop; pfe <= w_fe; end
            end
        end
    end
    // CRC in two steps: the data part (256 -> 32 XOR trees, invalid bytes zeroed) is computed one cycle ahead and registered;
    // the running CRC then only folds its own 32 -> 32 matrix with that register (the feedback loop is short)
    reg         w2_v = 1'b0, w2_sop = 1'b0, w2_eop = 1'b0;
    reg  [5:0]  w2_lb = 6'd32;
    reg  [31:0] dpart_q = 32'd0;
    wire [31:0] dpart, cpart;
    crc32_256_d u_crcd (.data(w_d), .nbytes(w_eop ? w_lb : 6'd32), .dpart(dpart));
    always @(posedge clk) begin w2_v <= w_v; w2_sop <= w_sop; w2_eop <= w_eop; w2_lb <= w_lb; dpart_q <= dpart; end
    reg  [31:0] crc = 32'hFFFF_FFFF, crc_q = 32'd0;
    reg  [5:0]  nb_q = 6'd32;
    reg         fin_v = 1'b0;
    wire [31:0] crc_out;
    crc32_256_c u_crcc (.crc_in(w2_sop ? 32'hFFFF_FFFF : crc), .cpart(cpart));
    wire [31:0] crc_full = cpart ^ dpart_q;
    crc32_fin u_fin (.crc_full(crc_q), .nbytes(nb_q), .crc_out(crc_out));
    reg        bad_q = 1'b0, fin_v2 = 1'b0;
    reg [31:0] fin_q = 32'd0;
    always @(posedge clk) begin
        fin_v <= w2_v && w2_eop; fin_v2 <= fin_v;
        if (w2_v) begin crc <= crc_full; crc_q <= crc_full; nb_q <= w2_eop ? w2_lb : 6'd32; end
        if (fin_v) fin_q <= crc_out;                                  // finalisation (33-way mux of XOR networks) registered,
        if (fin_v2) bad_q <= (fin_q != 32'hDEBB_20E3);                // compare one cycle later: bad_q is valid 4 cycles after the eop word
    end
    // three delay stages so that bad_q is settled when the (stripped) eop word comes out (it reaches stage 3 four cycles after w_eop)
    reg          d0v = 1'b0, d0sop = 1'b0, d0eop = 1'b0, d0fe = 1'b0;
    reg  [5:0]   d0lb = 6'd32;
    reg  [255:0] d0d = 256'd0;
    reg          d1v = 1'b0, d1sop = 1'b0, d1eop = 1'b0, d2v = 1'b0, d2sop = 1'b0, d2eop = 1'b0, d1fe = 1'b0, d2fe = 1'b0;
    reg  [5:0]   d1lb = 6'd32, d2lb = 6'd32;
    reg  [255:0] d1d = 256'd0, d2d = 256'd0;
    always @(posedge clk) begin
        d0v <= ev; d0sop <= esop; d0eop <= eeop; d0lb <= elb; d0d <= ed; d0fe <= efe;
        d1v <= d0v; d1sop <= d0sop; d1eop <= d0eop; d1lb <= d0lb; d1d <= d0d; d1fe <= d0fe;
        d2v <= d1v; d2sop <= d1sop; d2eop <= d1eop; d2lb <= d1lb; d2d <= d1d; d2fe <= d1fe;
    end
    // ================= stage 3: MAC-control filter, error flag, counters =================
    reg        skip = 1'b0;
    wire       is_ctrl = d2sop && (d2d[8*12 +: 16] == 16'h0888);      // ethertype 0x8808 = MAC control (PAUSE)
    reg [31:0] cnt_frames = 32'd0, cnt_crc = 32'd0, cnt_ctrl = 32'd0, cnt_short = 32'd0;
    reg [2:0]  sync_clr = 3'd0;
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        fv <= 1'b0; fsop <= 1'b0; feop <= 1'b0; ferr <= 1'b0;
        pz_valid <= 1'b0;
        if (d2v && d2sop && is_ctrl && (d2d[8*14 +: 16] == 16'h0100)) begin pz_valid <= 1'b1; pz_quanta <= {d2d[8*16 +: 8], d2d[8*17 +: 8]}; end
        if (d2v) begin
            if (d2sop) skip <= is_ctrl;
            if (!(d2sop ? is_ctrl : skip)) begin
                fv <= 1'b1; fsop <= d2sop; feop <= d2eop; fd <= d2d; flb <= d2lb; ferr <= d2eop && (bad_q || d2fe);
            end
            if (d2eop) begin
                if (d2sop ? is_ctrl : skip) cnt_ctrl <= cnt_ctrl + 32'd1;
                else begin cnt_frames <= cnt_frames + 32'd1; if (bad_q || d2fe) cnt_crc <= cnt_crc + 32'd1; end
            end
        end
        if (eshort) cnt_short <= cnt_short + 32'd1;
        if (sync_clr[1] ^ sync_clr[2]) begin cnt_frames <= 0; cnt_crc <= 0; cnt_ctrl <= 0; cnt_short <= 0; end
    end
    assign n_frames = cnt_frames; assign n_crc_err = cnt_crc; assign n_ctrl = cnt_ctrl; assign n_short = cnt_short;
endmodule

// ---------------------------------------------------------------------------------------------------------------
// Dual-clock frame-word FIFO, whole frames only (a frame starting with < 512 free words is dropped), tokens per frame.
// arst (write-clock domain, e.g. "lanes not aligned"): both FIFOs are cleared while it is high - the write clock is the
// transceiver's recovered clock and the pointers are not trustworthy before lock - and a frame the read side was in the
// middle of is terminated with one eop word flagged err, so the editor and MAC behind it finish instead of waiting forever.
module fw_fifo #(parameter DEPTH = 8192) (
    input  wire         wclk, wclr, arst,
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    input  wire [198:0] idesc,                      // frame descriptor, sampled with the eop word
    output wire [31:0]  n_in, n_drop, n_level,
    input  wire         rclk, rclr,
    output wire         ov, osop, oeop, oerr,
    output wire [5:0]   olb,
    output wire [255:0] od,
    output wire [198:0] odesc,                      // descriptor of the frame being read
    input  wire         ordy,                       // pop
    output wire [31:0]  n_out,
    output wire [31:0]  dbg
);
    // Whole-frame admission: a frame is written only when 512 words are free; its descriptor goes into the token FIFO with
    // the last word. The read side starts a frame only when its token is visible (a few cycles after it appears, so the
    // data words written before it are visible too) and pops the token with the frame's last word.
    localparam  AW = $clog2(DEPTH);
    wire        wfull, tfull, rempty, tempty;
    wire [AW-1:0] wused;
    reg         drop = 1'b0;
    reg  [31:0] nin = 32'd0, ndrop = 32'd0, nout = 32'd0;
    reg  [2:0]  sync_wclr = 3'd0, sync_rclr = 3'd0;
    reg         room = 1'b0;                        // registered (one word of margin): the used-count compare is off the write path
    always @(posedge wclk) room <= (wused < DEPTH - 513);                            // whole-frame admission: 512 words free
    reg  [1:0]  arst_rs = 2'b11;                    // arst seen from the read clock
    always @(posedge rclk) arst_rs <= {arst_rs[0], arst};
    wire        arst_r = arst_rs[1];
    wire        aclr = arst || arst_r;              // asserted at once, released only when both domains have seen it low
    wire        start_drop = iv && isop && (!room || wfull || tfull || arst);
    wire        wr = iv && !arst && !(isop ? (!room || wfull || tfull) : drop);
    always @(posedge wclk) begin
        sync_wclr <= {sync_wclr[1:0], wclr};
        if (iv && isop) drop <= start_drop;
        if (iv && ieop) begin if (wr) nin <= nin + 32'd1; else ndrop <= ndrop + 32'd1; end
        if (sync_wclr[1] ^ sync_wclr[2]) begin nin <= 32'd0; ndrop <= 32'd0; end
    end
    wire [264:0] rq;
    dcfifo #(.lpm_width(265), .lpm_numwords(DEPTH), .lpm_widthu(AW), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    dfifo (.data({ierr, isop, ieop, ilb, id}), .wrreq(wr), .wrclk(wclk), .rdreq(ordy && ov), .rdclk(rclk), .q(rq), .rdempty(rempty), .wrfull(wfull),
           .wrusedw(wused), .aclr(aclr), .eccstatus(), .rdfull(), .rdusedw(), .wrempty());
    wire [198:0] tq;
    wire         inframe_pop = ordy && ov && oeop;
    dcfifo #(.lpm_width(199), .lpm_numwords(1024), .lpm_widthu(10), .lpm_showahead("ON"), .intended_device_family("Arria 10"),
             .overflow_checking("ON"), .underflow_checking("ON"), .rdsync_delaypipe(4), .wrsync_delaypipe(4), .use_eab("ON"))
    tfifo (.data(idesc), .wrreq(wr && ieop), .wrclk(wclk), .rdreq(inframe_pop), .rdclk(rclk), .q(tq), .rdempty(tempty), .wrfull(tfull),
           .aclr(aclr), .eccstatus(), .rdfull(), .rdusedw(), .wrempty(), .wrusedw());
    assign n_in = nin; assign n_drop = ndrop; assign n_level = {{(32-AW){1'b0}}, wused};
    reg  [2:0] tok_wait = 3'd4;                   // cycles to wait after a token becomes the head before starting its frame
    reg        inframe = 1'b0, flush = 1'b0;      // flush: terminate the frame being read when the FIFO is cleared under it
    always @(posedge rclk) begin
        sync_rclr <= {sync_rclr[1:0], rclr};
        if (tempty || inframe_pop || arst_r) tok_wait <= 3'd4;
        else if (tok_wait != 3'd0) tok_wait <= tok_wait - 3'd1;
        if (ordy && ov) inframe <= !oeop;
        if (arst_r && inframe && !flush) flush <= 1'b1;
        if (flush && ordy) flush <= 1'b0;
        if (inframe_pop) nout <= nout + 32'd1;
        if (sync_rclr[1] ^ sync_rclr[2]) nout <= 32'd0;
    end
    assign ov = flush || (!arst_r && !rempty && !tempty && (inframe || tok_wait == 3'd0));
    assign {oerr, osop, oeop, olb, od} = flush ? {1'b1, 1'b0, 1'b1, 6'd32, 256'd0} : rq;
    // The token is registered once: it is stable for four cycles before its frame starts (tok_wait) and until its pop, and the
    // RAM read behind tq then no longer reaches the editor's descriptor registers directly (the path that missed timing).
    // (dcfifo's add_ram_output_register in show-ahead mode was tried instead and misbehaved on hardware: frames were edited
    // with another frame's descriptor.)
    reg  [198:0] tq_r = 199'd0;
    always @(posedge rclk) tq_r <= tq;
    assign odesc = tq_r;
    assign n_out = nout;
    wire [12:0] wused13 = wused;
    assign dbg = {wused13, 3'd0, wfull, tfull, rempty, tempty, 4'd0, 4'd0, inframe, tok_wait};
endmodule

// ---------------------------------------------------------------------------------------------------------------
// TX MAC: frame words -> 4-block groups for pcs_tx. Preamble/S0 in block 0 of a fresh group, FCS appended (inverted
// when the frame is flagged err), T block, one idle group after every frame. Can inject PAUSE frames between frames.
module tx_mac (
    input  wire         clk,
    input  wire         iv, isop, ieop, ierr,
    input  wire [5:0]   ilb,
    input  wire [255:0] id,
    output wire         irdy,
    input  wire         pause_req,                  // pulse: send one PAUSE frame with pause_quanta
    input  wire [15:0]  pause_quanta,
    input  wire         hold_req,                   // pulse: link partner asked us to pause for hold_quanta (512 bit times each)
    input  wire [15:0]  hold_quanta,
    input  wire [3:0]   quantum_cycles,             // tx clock cycles per pause quantum (2 for 4 x 12.89 or 4 x 10.3125 at 64 bit/cycle/lane)
    input  wire [47:0]  src_mac,
    output reg          gv = 1'b0,
    output reg  [263:0] gd = 264'd0,
    input  wire         gpop,
    input  wire         clr,
    output wire [31:0]  n_frames, n_pause,
    output wire [31:0]  dbg
);
    localparam [65:0] IDLE = {2'b10, 64'h0000_0000_0000_001E};
    localparam [65:0] SBLK = {2'b10, 8'hD5, 8'h55, 8'h55, 8'h55, 8'h55, 8'h55, 8'h55, 8'h78};
    function [7:0] tbyte; input [3:0] n; case (n) 0: tbyte = 8'h87; 1: tbyte = 8'h99; 2: tbyte = 8'hAA; 3: tbyte = 8'hB4; 4: tbyte = 8'hCC; 5: tbyte = 8'hD2; 6: tbyte = 8'hE1; default: tbyte = 8'hFF; endcase endfunction
    // make a block from up to 8 bytes: n = valid data bytes (0..8), term = this block terminates (T_n) else data/idle
    function [65:0] mkblk; input [63:0] bytes; input [3:0] n; input term;
        reg [63:0] p; integer i;
        begin
            if (n == 4'd8) mkblk = {2'b01, bytes};
            else if (!term) mkblk = IDLE;
            else begin
                p = 64'd0; p[7:0] = tbyte(n);
                for (i = 0; i < 7; i = i + 1) if (i < n) p[8*(i+1) +: 8] = bytes[8*i +: 8];
                mkblk = {2'b10, p};
            end
        end
    endfunction
    // ---- pause frame source (two words) ----
    reg        pz_pend = 1'b0, pz_act = 1'b0, pz_idx = 1'b0;
    reg [15:0] pz_q = 16'd0;
    wire [511:0] pz_frame = {176'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0, 16'd0,
                             pz_q[7:0], pz_q[15:8], 8'h01, 8'h00, 8'h08, 8'h88,
                             src_mac[7:0], src_mac[15:8], src_mac[23:16], src_mac[31:24], src_mac[39:32], src_mac[47:40],
                             8'h01, 8'h00, 8'h00, 8'hC2, 8'h80, 8'h01};   // 60 bytes: dst 01:80:C2:00:00:01, src, 8808, opcode 1, quanta, pad
    // ---- input mux / pipeline ----
    reg          inframe = 1'b0;                     // between sop and eop of the main input
    wire         adv;                                // pipeline advance (builder can take a word)
    wire         take_pz = pz_act;
    // pause timer: no new frame of the main stream is started while it runs (our own PAUSE frames still go out)
    reg  [15:0]  hold_q = 16'd0;
    reg  [3:0]   hold_sub = 4'd0;
    wire         holding = (hold_q != 16'd0);
    always @(posedge clk) begin
        if (hold_req) begin hold_q <= hold_quanta; hold_sub <= 4'd0; end
        else if (holding) begin
            if (hold_sub + 4'd1 >= quantum_cycles) begin hold_sub <= 4'd0; hold_q <= hold_q - 16'd1; end
            else hold_sub <= hold_sub + 4'd1;
        end
    end
    wire         blocked = holding && !inframe && !take_pz;   // between frames while paused
    wire         s_v   = take_pz ? 1'b1 : (iv && !blocked);
    wire         s_sop = take_pz ? (pz_idx == 1'b0) : isop;
    wire         s_eop = take_pz ? (pz_idx == 1'b1) : ieop;
    wire         s_err = take_pz ? 1'b0 : ierr;
    wire [5:0]   s_lb  = take_pz ? (pz_idx ? 6'd28 : 6'd32) : ilb;
    wire [255:0] s_d   = take_pz ? (pz_idx ? pz_frame[511:256] : pz_frame[255:0]) : id;
    assign irdy = adv && !take_pz && !blocked;
    always @(posedge clk) begin
        if (pause_req) begin pz_pend <= 1'b1; pz_q <= pause_quanta; end
        if (adv && s_v) begin
            if (!take_pz) inframe <= !s_eop;
            else begin pz_idx <= ~pz_idx; if (s_eop) begin pz_act <= 1'b0; pz_idx <= 1'b0; end end
        end
        if (pz_pend && !pz_act && !inframe && !(adv && iv && !ieop)) begin pz_act <= 1'b1; pz_pend <= 1'b0; end
    end
    // stage 0: register the (muxed) input word - the FIFO RAM output must not feed the CRC network directly.
    // Minimum frame size: a frame whose second word ends before byte 60 (e.g. after a VLAN pop) is zero-padded to 60
    // bytes here so the FCS covers the padding and the far MAC does not see a runt.
    reg          v0 = 1'b0, sop0 = 1'b0, eop0 = 1'b0, err0 = 1'b0; reg [5:0] lb0 = 6'd32; reg [255:0] d0 = 256'd0;
    reg          second = 1'b0;                      // the word being accepted is the frame's second word
    wire         pad   = s_eop && second && (s_lb < 6'd28);
    wire [5:0]   s_lbp = pad ? 6'd28 : s_lb;
    reg  [255:0] s_dp;
    integer      pb;
    always @* begin s_dp = s_d; for (pb = 0; pb < 32; pb = pb + 1) if (s_eop && pb >= s_lb) s_dp[8*pb +: 8] = 8'd0; end
    always @(posedge clk) if (adv) begin
        v0 <= s_v; sop0 <= s_sop; eop0 <= s_eop; err0 <= s_err; lb0 <= s_lbp; d0 <= s_dp;
        if (s_v) second <= s_sop;
    end
    // stage 1: CRC full
    reg          v1 = 1'b0, sop1 = 1'b0, eop1 = 1'b0, err1 = 1'b0; reg [5:0] lb1 = 6'd32; reg [255:0] d1 = 256'd0;
    reg  [31:0]  crc = 32'hFFFF_FFFF;
    wire [31:0]  crc_full;
    crc32_256 u_crc (.crc_in(sop0 ? 32'hFFFF_FFFF : crc), .data(d0), .nbytes(eop0 ? lb0 : 6'd32), .crc_full(crc_full));
    reg  [31:0]  cf1 = 32'd0;
    always @(posedge clk) if (adv) begin
        v1 <= v0; sop1 <= sop0; eop1 <= eop0; err1 <= err0; lb1 <= lb0; d1 <= d0; cf1 <= crc_full;
        if (v0) crc <= crc_full;
    end
    // stage 2: FCS
    wire [31:0]  crc_out;
    crc32_fin u_fin (.crc_full(cf1), .nbytes(eop1 ? lb1 : 6'd32), .crc_out(crc_out));
    reg          v2 = 1'b0, sop2 = 1'b0, eop2 = 1'b0; reg [5:0] lb2 = 6'd32; reg [255:0] d2 = 256'd0; reg [31:0] fcs2 = 32'd0;
    always @(posedge clk) if (adv) begin
        v2 <= v1; sop2 <= sop1; eop2 <= eop1; lb2 <= lb1; d2 <= d1; fcs2 <= ~crc_out ^ (err1 ? 32'hFFFF_FFFF : 32'd0);
    end
    // ---- builder ----
    reg  [1:0]   st = 2'd0;                          // 0 normal, 1 tail group, 2 idle group
    reg  [63:0]  carry = 64'd0;
    reg  [95:0]  rem = 96'd0;                        // bytes 24..35 of the extended final word
    reg  [5:0]   rtb = 6'd0;                         // of which valid (1..12)
    reg  [31:0]  cnt_f = 32'd0, cnt_p = 32'd0;
    reg          cur_pz = 1'b0;
    wire         free = !gv || gpop;
    assign adv = free && (st == 2'd0);
    reg  [287:0] ext;                                // final word with FCS appended (36 bytes)
    reg  [5:0]   tb;
    integer      b;
    always_comb begin
        ext = {32'd0, d2};
        for (b = 0; b < 36; b = b + 1) begin                      // FCS only after the last payload byte of the final word
            if (eop2 && b >= lb2 && b < lb2 + 4) ext[8*b +: 8] = fcs2[8*(b - lb2) +: 8];
            else if (eop2 && b >= lb2) ext[8*b +: 8] = 8'd0;
        end
        tb = eop2 ? lb2 + 6'd4 : 6'd32;
    end
    wire [65:0] blk0 = sop2 ? SBLK : {2'b01, carry};
    // blocks 1..3 from ext bytes 0..23 with tb valid bytes
    function [65:0] bl; input [287:0] e; input [5:0] t; input integer i;   // i = 1..3
        reg [5:0] lo; reg [3:0] n;
        begin
            lo = 8 * (i - 1);
            n = (t >= lo + 8) ? 4'd8 : (t > lo) ? (t - lo) : 4'd0;
            bl = mkblk(e[64*(i-1) +: 64], n, eop2 && (t >= lo) && (t < lo + 8));
        end
    endfunction
    reg [2:0] sync_clr = 3'd0;
    always @(posedge clk) begin
        sync_clr <= {sync_clr[1:0], clr};
        if (gpop) gv <= 1'b0;
        case (st)
            2'd0: if (free && v2) begin
                gv <= 1'b1;
                gd <= {bl(ext, tb, 3), bl(ext, tb, 2), bl(ext, tb, 1), blk0};
                carry <= ext[255:192];
                if (sop2) cur_pz <= (d2[8*12 +: 16] == 16'h0888) && (d2[47:0] == 48'h0100_00C2_8001);
                if (eop2) begin
                    if (tb >= 6'd24) begin st <= 2'd1; rem <= ext[287:192]; rtb <= tb - 6'd24; end   // tb == 24: T0 opens the next group
                    else st <= 2'd2;
                end
            end
            2'd1: if (free) begin
                gv <= 1'b1;
                // block 0: 8 data bytes if rtb >= 8 (then T at block 1), else T_rtb; block 1: T_(rtb-8) if rtb > 8, T0 if rtb == 8
                gd <= {IDLE, IDLE,
                       (rtb > 6'd8) ? mkblk({32'd0, rem[95:64]}, rtb[3:0] - 4'd8, 1'b1) : (rtb == 6'd8) ? mkblk(64'd0, 4'd0, 1'b1) : IDLE,
                       (rtb >= 6'd8) ? {2'b01, rem[63:0]} : mkblk(rem[63:0], rtb[3:0], 1'b1)};
                st <= 2'd2;
            end
            default: if (free) begin
                gv <= 1'b1; gd <= {IDLE, IDLE, IDLE, IDLE}; st <= 2'd0;
                if (cur_pz) cnt_p <= cnt_p + 32'd1; else cnt_f <= cnt_f + 32'd1;
            end
        endcase
        if (sync_clr[1] ^ sync_clr[2]) begin cnt_f <= 32'd0; cnt_p <= 32'd0; end
    end
    assign n_frames = cnt_f; assign n_pause = cnt_p;
    assign dbg = {hold_q, 8'd0, gv, inframe, pz_act, pz_pend, blocked, holding, st};
endmodule
